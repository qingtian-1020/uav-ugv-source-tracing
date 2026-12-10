#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""map_connect.py -- 把"标了 free 但机器人根本走不到"的格子改成 unknown。

为什么需要这一层
    上游 hxsdds/click_navigation 的 `build_world_navigation_grid.py` 只有三步：
    整片地面先全标 1(free) -> 碰撞体扫过的格子标 2 -> 0~0.15 m 的低矮面保守标 0。
    它**只对"地面被抬高"保守，对"空间被围住"完全不设防**：空壳建筑的墙围出
    一块没有碰撞体的内部，于是内部同样是 1(free)。

    上游的兜底是在线建图：`GridMap` 里 `blocked = inflate(states != 1)`，
    unknown(0) 也算阻挡，只有 1 能走 —— 现场跑到哪儿、观测到哪儿，未观测的
    地方就一直是 unknown。本工程喂的是**纯离线静态图**，没有这层兜底，
    于是 A* / 点击导航会把目标放进空壳建筑内部，机器人一进去就出不来。

    本文件补的就是这一步：**以机器人实际的出生点为种子，在"膨胀到规划半径
    之后仍然连通"的自由空间上做泛洪，泛洪之外的自由格一律改回 0(unknown)**。
    改完 `blocked = inflate(states != 1)` 会自动把它们当阻挡，
    `GridMap` 一行都不用动，`safety_guard` 也不用重算（但要在地图产出**之前**
    过滤，否则 guard 会落在已被改成 unknown 的格子上，验收的
    `guard_only_on_free` 会失败）。

为什么不能直接在裸 free 上泛洪
    裸 `states==1` 上几乎处处连通 —— 两面墙在拐角搭出 0.2 m 的缝、两根罐体
    之间留 0.4 m 的间隔，在 0.3 m 的栅格上都是"连通的",但狗（规划半径
    0.65 m）和无人机（0.95 m）都过不去。实测 v8：裸图只有 1 个连通分量，
    按规划半径膨胀后变成 4 个（狗）/ 9 个（机）。所以必须：
        ① 先按规划半径**腐蚀**自由空间 -> 得到"机器人真能待的地方"；
        ② 在腐蚀结果上从种子泛洪；
        ③ 再把泛洪结果按同一半径**膨胀**回去，与原始 free 取交。
    这样只删"整块够不着"的坑，不会把贴墙的自由格全删掉。

种子
    取 `map_registry.json` 里该场景的 `spawn`（机器人真正的出生点）：
      · 狗：地面层 `ground` 上的 (si, sj)；
      · 无人机：`states` 上 (si, sj, z_floor_index)，因为出生高度 0.45 m
        本来就在飞行走廊下沿之外（blocked 恒真），拿它当种子会一颗都泛不出来。
    另外允许 `--seed x,y,z` 显式覆盖。

安全阀
    如果泛洪只能保住不到一半的自由空间，说明种子选错了（比如出生点落到
    某个坑里），此时**报错而不是写图** —— 宁可建图失败，也不产出一张
    九成是 unknown 的地图。
"""
import numpy as np

FREE, OCC, UNKNOWN = 1, 2, 0

try:                                    # scipy 有就用，没有就退回 numpy 迭代
    from scipy import ndimage as _ndi
except ImportError:                     # pragma: no cover
    _ndi = None


# --------------------------------------------------------------------------- #
# 形态学（球半径、边界不强制封死 —— 边界封死由 GridMap.inflate 负责）
# --------------------------------------------------------------------------- #
def _offsets(radius, cell, dim, vertical_radius=None):
    steps = max(1, int(np.ceil(float(radius) / float(cell))))
    offs = []
    rng = range(-steps, steps + 1)
    for dx in rng:
        for dy in rng:
            for dz in (rng if dim == 3 else (0,)):
                if (dx * dx + dy * dy + dz * dz) * cell * cell > radius * radius + 1e-12:
                    continue
                if dim == 3 and vertical_radius is not None \
                        and abs(dz) * cell > vertical_radius + 1e-9:
                    continue
                offs.append((dx, dy, dz) if dim == 3 else (dx, dy))
    return offs


def _pair(off, shape):
    """把偏移量变成 (源切片, 目的切片)：out[目的] 读 mask[源]。"""
    src = tuple(slice(max(0, o), n - max(0, -o)) for o, n in zip(off, shape))
    dst = tuple(slice(max(0, -o), n - max(0, o)) for o, n in zip(off, shape))
    return src, dst


def _erode(free, offs):
    """free[p] 在**所有**偏移方向上都 free 才留下 —— 圆心扫过整颗球不碰障碍。"""
    out = np.array(free, dtype=bool, copy=True)
    for off in offs:
        if not any(off):
            continue
        src, dst = _pair(off, free.shape)
        out[dst] &= free[src]
    return out


def _dilate(mask, offs):
    out = np.array(mask, dtype=bool, copy=True)
    for off in offs:
        if not any(off):
            continue
        src, dst = _pair(off, mask.shape)
        out[dst] |= mask[src]
    return out


# --------------------------------------------------------------------------- #
# 泛洪
# --------------------------------------------------------------------------- #
def _flood(mask, seeds):
    """6 邻域（三维）/ 4 邻域（二维）泛洪，返回"从 seeds 可达"的掩膜。"""
    if _ndi is not None:
        structure = _ndi.generate_binary_structure(mask.ndim, 1)
        lab, _ = _ndi.label(mask, structure=structure)
        hit = np.unique(lab[seeds & mask])
        out = np.zeros_like(mask, dtype=bool)
        for value in hit:
            if value:
                out |= (lab == value)
        return out
    # numpy 兜底：整片同时向六个方向长，直到不再变化（最坏 O(路径长) 轮）
    out = np.array(seeds & mask, dtype=bool, copy=True)
    while True:
        grown = np.array(out, copy=True)
        for axis in range(mask.ndim):
            for step in (-1, 1):
                off = [0] * mask.ndim
                off[axis] = step
                src, dst = _pair(tuple(off), mask.shape)
                grown[dst] |= out[src]
        grown &= mask
        if grown.sum() == out.sum():
            return out
        out = grown


def _components(mask):
    """返回 (labels, n)。用于统计"删掉了几块坑"。"""
    if _ndi is not None:
        return _ndi.label(mask, structure=_ndi.generate_binary_structure(mask.ndim, 1))
    return None, 0


# --------------------------------------------------------------------------- #
# 顶层
# --------------------------------------------------------------------------- #
def keep_mask(free, seed, radius, cell, vertical_radius=None, min_keep_ratio=0.5,
              label=""):
    """在 free 上做"按半径腐蚀 -> 泛洪 -> 膨胀回填"，返回 (keep, stats)。

    free    : bool ndarray，原始自由空间（二维地面层或三维体素）
    seed    : bool ndarray（同形状）或一个索引元组
    radius  : 规划半径（狗 0.65 / 机 0.95）
    returns keep: bool ndarray，与 free 同形；free & ~keep 就是要改成 unknown 的格子
    """
    free = np.asarray(free, dtype=bool)
    if isinstance(seed, tuple):
        seeds = np.zeros_like(free)
        if not (all(0 <= i < n for i, n in zip(seed, free.shape)) and free[seed]):
            raise ValueError(f"{label}: 种子 {seed} 不在自由空间里，无法起洪")
        seeds[seed] = True
    else:
        seeds = np.asarray(seed, dtype=bool) & free
        if not seeds.any():
            raise ValueError(f"{label}: 没有落在自由空间里的种子")

    offs = _offsets(radius, cell, free.ndim, vertical_radius)
    core = _erode(free, offs)
    reached = _flood(core, seeds & core)
    if not reached.any():
        raise ValueError(f"{label}: 种子在按 {radius} m 膨胀后不可通行"
                         "（出生点贴墙或被围住了？）")
    keep = _dilate(reached, offs) & free

    total = int(free.sum())
    kept = int(keep.sum())
    stats = {"cells_free": total, "cells_kept": kept,
             "cells_dropped": total - kept,
             "dropped_pct": round(100.0 * (total - kept) / max(1, total), 2),
             "radius_m": float(radius),
             "kept_ratio": round(kept / max(1, total), 4)}
    if kept / max(1, total) < min_keep_ratio:
        raise ValueError(
            f"{label}: 泛洪只保住 {stats['kept_ratio'] * 100:.0f}% 的自由空间"
            f"（{kept}/{total}），种子多半选错了；"
            "确认 map_registry.json 的 spawn 或改用 --seed")

    dropped = free & ~keep
    lab, n = _components(dropped)
    stats["dropped_pockets"] = int(n)
    if lab is not None and n:
        sizes = np.bincount(lab.ravel())
        sizes[0] = 0
        top = np.argsort(sizes)[::-1][:5]
        stats["pockets"] = [{"cells": int(sizes[i])} for i in top if sizes[i]]
    return keep, stats


def apply_to_map(states, ground, *, spawn, origin, cell, dog_radius, uav_radius,
                 uav_layers=None, vertical_radius=None, seed=None,
                 min_keep_ratio=0.5, progress=print):
    """对一张地图做连通性过滤，返回 (states, ground, report)。

    states: (nx,ny,nz) uint8 0/1/2      ground: (nx,ny) uint8 或 None
    狗用 ground（地面通行带），机用 states（三维），两边**同一套判据**。
    `uav_layers` = (lo, hi) 是飞行走廊层索引，用来把无人机的种子抬到走廊下沿。
    """
    states = np.array(states, copy=True)
    ground = None if ground is None else np.array(ground, copy=True)
    origin = np.asarray(origin, float)
    sx, sy, sz = (float(v) for v in (seed if seed else spawn))
    si = int(np.floor((sx - origin[0]) / cell))
    sj = int(np.floor((sy - origin[1]) / cell))
    report = {}

    # ---- 狗：地面通行带（二维） ----
    if ground is not None:
        keep, stats = keep_mask(ground == FREE, (si, sj), dog_radius, cell,
                                vertical_radius=vertical_radius,
                                min_keep_ratio=min_keep_ratio,
                                label="狗/地面层")
        drop = (ground == FREE) & ~keep
        ground[drop] = UNKNOWN
        report["dog"] = stats
        progress(f"[connect] 狗  种子=({si},{sj}) free={stats['cells_free']} "
                 f"保留={stats['cells_kept']} 改 unknown={stats['cells_dropped']} "
                 f"({stats['dropped_pct']}%) 坑={stats['dropped_pockets']}")

    # ---- 无人机：三维体素 ----
    lo = int(uav_layers[0]) if uav_layers else 0
    k = max(lo, min(int(np.floor((sz - origin[2]) / cell)), states.shape[2] - 1))
    keep3, stats3 = keep_mask(states == FREE, (si, sj, k), uav_radius, cell,
                              min_keep_ratio=min_keep_ratio,
                              label=f"无人机/三维(种子层 k={k})")
    drop3 = (states == FREE) & ~keep3
    states[drop3] = UNKNOWN
    report["drone"] = dict(stats3, seed_layer=k)
    progress(f"[connect] 机  种子=({si},{sj},{k}) free={stats3['cells_free']} "
             f"保留={stats3['cells_kept']} 改 unknown={stats3['cells_dropped']} "
             f"({stats3['dropped_pct']}%) 坑={stats3['dropped_pockets']}")
    return states, ground, report
