#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""map_guard.py -- 栅格净空证明（有符号距离 Lipschitz 界 + 自适应细分）。

为什么需要这一层
    静态栅格是"体素中心在不在障碍里"的二元判断，再叠一次形态学膨胀。
    膨胀是逐体素 OR 出来的球近似：对角缝、圆柱切线、0.3 m 体素边界上，
    都可能留下"看着 free、实际车体会蹭"的格子。上游 hxsdds/click_navigation
    的做法不是调大半径，而是把这些格子**证明掉**：

      · 障碍的有符号距离是 1-Lipschitz 的，所以
            格子内任意点的净空 >= 中心净空 - 半格对角
        是一条可计算的**下界**；
      · 下界 < 物理半径  -> 手里有一个具体反例（点坐标 + 净空值），必须封死；
      · 下界 >= 物理半径 -> 整格被证明安全，可以放行；
      · 两者都不成立     -> 二/八分细分再判；细分到 --depth 还没证出来的，
                            按不通过处理（保守封死）。

    产物就是 safety_guard.npz：哪些格子"有反例"或"证不出来"。导航加载地图时
    把这些格子并入 blocked，于是地图不再是"看起来对"，而是"有证明"。

几何来源
    worlds/<scene>_geometry.json（scripts/v8/parse_world.py 解析 SDF 碰撞体的
    结果，与 Gazebo 物理几何同源）。只取 obstacles，decor 不参与。

与上游的两处差异（都是收紧，不是放松）
    1. 狗的地面剖面不做 16 点 z 采样，而是把"垂直带 [0.15,0.90] m 内到障碍的
       最近距离"解析求出（盒/圆柱取 z 间隙、球取 z 投影），因此没有 2.5 cm
       采样余量这层近似，下界更紧。
    2. 斜置圆柱（axis=x/y）退化成它的 AABB。AABB 包含圆柱 => 距离 <= 真值，
       属保守方向：只会多封格子，不会漏。world 文件里实际只有竖直罐体。
"""
import hashlib
import json
import math
from pathlib import Path

import numpy as np

FREE, OCC, UNKNOWN = 1, 2, 0


# --------------------------------------------------------------------------- #
# 几何规约
# --------------------------------------------------------------------------- #
def load_prims(geometry_path):
    """geometry.json -> (prims, info)。prims 是 dict 列表，c 为世界坐标中心。"""
    geo = json.loads(Path(geometry_path).read_text())
    prims = []
    for obs in geo.get("obstacles", []):
        for pr in obs.get("prims", []):
            if "c" in pr:
                prims.append(pr)
    info = {
        "world": geo.get("world"),
        "n_models": len(geo.get("obstacles", [])),
        "n_prims": len(prims),
        "prims_digest": prims_digest(prims),
    }
    return prims, info


def prims_digest(prims):
    """几何指纹：只跟碰撞体形状/位置有关，与 JSON 排版无关。"""
    rows = []
    for pr in prims:
        kind = str(pr.get("kind", "?"))
        c = [round(float(v), 6) for v in pr["c"]]
        if kind == "box":
            extra = [round(float(v), 6) for v in pr.get("size", (0, 0, 0))]
        elif kind == "cylinder":
            extra = [round(float(pr.get("radius", pr.get("r", 0))), 6),
                     round(float(pr.get("length", pr.get("l", 0))), 6),
                     str(pr.get("axis", "z")).lower()]
        elif kind == "sphere":
            extra = [round(float(pr.get("radius", pr.get("r", 0))), 6)]
        else:
            extra = [round(float(v), 6) for v in pr.get("bbox", ())]
        rows.append([kind, c, extra])
    rows.sort(key=lambda r: (r[0], r[1], [str(v) for v in r[2]]))
    return hashlib.sha256(json.dumps(rows, separators=(",", ":")).encode()).hexdigest()


def _geom(pr):
    """prim -> (kind, c[3], half[3], axis)。无法解析时 kind=None。

    两条兼容判据都是踩过坑的：
    · 圆柱：历史几何只写 size=[2r,2r,h]，按 radius 取会拿到 0 → 净空算成
      "到中心点"、罐体附近全判安全；这里退化到 size。
    · 旋转盒：这里只做净空近似，用 AABB 兜住（宁可多占，不许漏）。
    """
    c = np.asarray(pr.get("c", (0.0, 0.0, 0.0)), float)
    kind = str(pr.get("kind", "box"))
    if kind == "box":
        if "rot" in pr and "bbox" in pr:
            b = np.asarray(pr["bbox"], float)
            return "box", (b[:3] + b[3:]) / 2.0, (b[3:] - b[:3]) / 2.0, None
        return "box", c, np.asarray(pr["size"], float) / 2.0, None
    if kind == "cylinder":
        r = float(pr.get("radius", pr.get("r", 0.0)))
        ln = float(pr.get("length", pr.get("l", 0.0)))
        size = pr.get("size")
        if r <= 0 and size:
            r = min(float(size[0]), float(size[1])) / 2.0
        if ln <= 0 and size:
            ln = float(size[2])
        axis = str(pr.get("axis", "z")).lower()
        half = {"x": (0.5 * ln, r, r), "y": (r, 0.5 * ln, r)}.get(axis, (r, r, 0.5 * ln))
        return "cylinder", c, np.asarray(half, float), axis
    if kind == "sphere":
        r = float(pr.get("radius", pr.get("r", 0.0)))
        return "sphere", c, np.full(3, r), None
    # mesh / 未知几何：退化为 AABB（保守，宁可占住）
    if "bbox" in pr:
        b = np.asarray(pr["bbox"], float)
        return "box", (b[:3] + b[3:]) / 2.0, (b[3:] - b[:3]) / 2.0, None
    if "size" in pr:
        return "box", c, np.asarray(pr["size"], float) / 2.0, None
    return None, c, np.zeros(3), None


# --------------------------------------------------------------------------- #
# 距离场（二维整片 / 单层 / 任意点）
# --------------------------------------------------------------------------- #
def _band_gap(c2, h2, lo, hi):
    """垂直带 [lo,hi] 与 [c2-h2, c2+h2] 之间的间隙；相交时为 0。"""
    return max(0.0, lo - (c2 + h2), (c2 - h2) - hi)


def _accum_band(field, xs, ys, pr, lo, hi, margin):
    """狗：min over z in [lo,hi] 的无符号距离，就地取 min 进 field。"""
    kind, c, h, axis = _geom(pr)
    if kind is None:
        return
    # 完全低于通行带顶面的东西（地面板、路面、下沉罐基）不算障碍：
    # 狗本来就站在地面上，把"到地面的 0.15 m"记成净空会把整张图判成危险。
    if c[2] + h[2] <= lo + 1e-9:
        return
    gap = _band_gap(c[2], h[2], lo, hi)
    if gap > margin:
        return
    reach = math.sqrt(max((margin + (h[0] if kind == "sphere" else 0.0)) ** 2 - gap ** 2, 0.0))
    ix = np.flatnonzero(np.abs(xs - c[0]) <= h[0] + reach)
    iy = np.flatnonzero(np.abs(ys - c[1]) <= h[1] + reach)
    if not len(ix) or not len(iy):
        return
    X = xs[ix][:, None]
    Y = ys[iy][None, :]
    if kind == "sphere":
        d = np.sqrt((X - c[0]) ** 2 + (Y - c[1]) ** 2 + gap ** 2) - h[0]
    elif kind == "cylinder" and axis == "z":
        radial = np.maximum(np.hypot(X - c[0], Y - c[1]) - h[0], 0.0)
        d = np.sqrt(radial ** 2 + gap ** 2)
    else:
        dx = np.maximum(np.abs(X - c[0]) - h[0], 0.0)
        dy = np.maximum(np.abs(Y - c[1]) - h[1], 0.0)
        d = np.sqrt(dx * dx + dy * dy + gap * gap)
    sub = field[np.ix_(ix, iy)]
    np.minimum(sub, d, out=sub)
    field[np.ix_(ix, iy)] = sub


def _accum_layer(field, xs, ys, pr, z, margin):
    """无人机：z 切片上的有符号距离，就地取 min 进 field。"""
    kind, c, h, axis = _geom(pr)
    if kind is None:
        return
    dz = abs(z - c[2]) - h[2]
    if dz > margin:
        return
    reach = math.sqrt(max(margin ** 2 - max(dz, 0.0) ** 2, 0.0))
    ix = np.flatnonzero(np.abs(xs - c[0]) <= h[0] + reach)
    iy = np.flatnonzero(np.abs(ys - c[1]) <= h[1] + reach)
    if not len(ix) or not len(iy):
        return
    X = xs[ix][:, None]
    Y = ys[iy][None, :]
    if kind == "sphere":
        d = np.sqrt((X - c[0]) ** 2 + (Y - c[1]) ** 2 + dz ** 2) - h[0]
    elif kind == "cylinder" and axis == "z":
        radial = np.hypot(X - c[0], Y - c[1]) - h[0]
        d = (np.sqrt(np.maximum(radial, 0.0) ** 2 + np.maximum(dz, 0.0) ** 2)
             + np.minimum(np.maximum(radial, dz), 0.0))
    else:
        dx = np.abs(X - c[0]) - h[0]
        dy = np.abs(Y - c[1]) - h[1]
        d = (np.sqrt(np.maximum(dx, 0.0) ** 2 + np.maximum(dy, 0.0) ** 2
                     + np.maximum(dz, 0.0) ** 2)
             + np.minimum(np.maximum(np.maximum(dx, dy), dz), 0.0))
    sub = field[np.ix_(ix, iy)]
    np.minimum(sub, d, out=sub)
    field[np.ix_(ix, iy)] = sub


def _edge_2d(X, Y, xmin, xmax, ymin, ymax):
    # X 是 (nx,1)、Y 是 (1,ny)，逐对 np.minimum 靠广播凑出 (nx,ny)
    return np.minimum(np.minimum(X - xmin, xmax - X),
                      np.minimum(Y - ymin, ymax - Y))


def field_band(prims, xs, ys, lo, hi, margin):
    """整片二维净空场：min over z in [lo,hi] 到最近障碍的距离（含地图边界）。"""
    field = np.full((len(xs), len(ys)), np.inf, np.float32)
    for pr in prims:
        _accum_band(field, xs, ys, pr, lo, hi, margin)
    X = xs[:, None]
    Y = ys[None, :]
    edge = _edge_2d(X, Y, xs[0] - 0.5 * (xs[1] - xs[0]), xs[-1] + 0.5 * (xs[1] - xs[0]),
                    ys[0] - 0.5 * (ys[1] - ys[0]), ys[-1] + 0.5 * (ys[1] - ys[0]))
    return np.minimum(field, edge)


def field_layer(prims, xs, ys, z, margin, zmax):
    """单层净空场：z 平面内到最近障碍的有符号距离（含地图边界，z 取到地面/顶）。"""
    field = np.full((len(xs), len(ys)), np.inf, np.float32)
    for pr in prims:
        _accum_layer(field, xs, ys, pr, z, margin)
    X = xs[:, None]
    Y = ys[None, :]
    cell = xs[1] - xs[0]
    edge = np.minimum(np.minimum(np.minimum(X - (xs[0] - 0.5 * cell),
                                            (xs[-1] + 0.5 * cell) - X),
                                 np.minimum(Y - (ys[0] - 0.5 * cell),
                                            (ys[-1] + 0.5 * cell) - Y)),
                      np.minimum(np.full_like(X, z), np.full_like(X, zmax - z)))
    return np.minimum(field, edge)


def make_dist_fn(prims, band, is_dog, z=None, bounds=None):
    """任意点净空函数，供细分时使用（点数很少，直接循环 prim 向量化）。"""
    def fn(pts):
        pts = np.asarray(pts, float)
        d = np.full(len(pts), np.inf, np.float32)
        for pr in prims:
            kind, c, h, axis = _geom(pr)
            if kind is None:
                continue
            if is_dog:
                if c[2] + h[2] <= band[0] + 1e-9:
                    continue
                gap = _band_gap(c[2], h[2], band[0], band[1])
                if kind == "sphere":
                    v = np.sqrt((pts[:, 0] - c[0]) ** 2 + (pts[:, 1] - c[1]) ** 2 + gap ** 2) - h[0]
                elif kind == "cylinder" and axis == "z":
                    radial = np.maximum(np.hypot(pts[:, 0] - c[0], pts[:, 1] - c[1]) - h[0], 0.0)
                    v = np.sqrt(radial ** 2 + gap ** 2)
                else:
                    dx = np.maximum(np.abs(pts[:, 0] - c[0]) - h[0], 0.0)
                    dy = np.maximum(np.abs(pts[:, 1] - c[1]) - h[1], 0.0)
                    v = np.sqrt(dx * dx + dy * dy + gap * gap)
            else:
                dz = np.abs(pts[:, 2] - c[2]) - h[2]
                if kind == "sphere":
                    v = np.sqrt((pts[:, 0] - c[0]) ** 2 + (pts[:, 1] - c[1]) ** 2
                                + (pts[:, 2] - c[2]) ** 2) - h[0]
                elif kind == "cylinder" and axis == "z":
                    radial = np.hypot(pts[:, 0] - c[0], pts[:, 1] - c[1]) - h[0]
                    v = (np.sqrt(np.maximum(radial, 0.0) ** 2 + np.maximum(dz, 0.0) ** 2)
                         + np.minimum(np.maximum(radial, dz), 0.0))
                else:
                    dx = np.abs(pts[:, 0] - c[0]) - h[0]
                    dy = np.abs(pts[:, 1] - c[1]) - h[1]
                    v = (np.sqrt(np.maximum(dx, 0.0) ** 2 + np.maximum(dy, 0.0) ** 2
                                 + np.maximum(dz, 0.0) ** 2)
                         + np.minimum(np.maximum(np.maximum(dx, dy), dz), 0.0))
            np.minimum(d, v, out=d)
        if bounds is not None:
            xmin, xmax, ymin, ymax = bounds[:4]
            edge = np.minimum.reduce([pts[:, 0] - xmin, xmax - pts[:, 0],
                                      pts[:, 1] - ymin, ymax - pts[:, 1]])
            if not is_dog and bounds[4] is not None:
                edge = np.minimum(edge, np.minimum(pts[:, 2] - 0.0, bounds[4] - pts[:, 2]))
            np.minimum(d, edge, out=d)
        return d
    return fn


# --------------------------------------------------------------------------- #
# 判定 + 细分
# --------------------------------------------------------------------------- #
def audit(field, mask, radius, cell, depth, dist_fn, origin, dim=None, z=None, max_witness=6):
    """对 mask 内的格子做净空判定。

    field   : 该层/该平面的净空场（中心值），与 mask 同形
    mask    : 需要证明的格子（free）
    origin  : 该 field 左下角的世界坐标（2 或 3 元）
    dim     : 被证明的实体维数。地面二维=2；无人机单层切片=3（体素是立方体，
              只是这张掩膜只取了其中一层）。默认与 mask.ndim 相同。
    z       : dim=3 且 mask 是单层二维时，该层的中心高度。
    返回 (guard_mask, stats)
    """
    guard = np.zeros(mask.shape, np.uint8)
    dim = mask.ndim if dim is None else int(dim)
    idx = np.argwhere(mask)
    stats = {"cells": int(len(idx)), "dangerous": 0, "unproven": 0, "proved": 0,
             "witnesses": [], "min_clearance_m": None}
    if not len(idx):
        return guard, stats

    d0 = field[mask].astype(np.float64)
    stats["min_clearance_m"] = float(np.min(d0))
    half = cell / 2.0
    tol = 1e-9
    danger = d0 < radius - tol
    proven = (d0 - half * math.sqrt(dim)) >= radius - tol
    pending = ~danger & ~proven

    for row, d in zip(idx[danger], d0[danger]):
        if len(stats["witnesses"]) >= max_witness:
            break
        stats["witnesses"].append({"grid_index": [int(v) for v in row],
                                   "clearance_m": round(float(d), 4)})
    guard[tuple(idx[danger].T)] = 1
    stats["dangerous"] = int(danger.sum())

    pid = idx[pending]
    if len(pid) == 0:
        stats["proved"] = int(len(idx) - stats["dangerous"])
        return guard, stats

    centres = _centres(pid, cell, np.asarray(origin, float), dim, z)
    parent = np.arange(len(pid))
    half = cell / 2.0
    offsets = np.array(np.meshgrid(*([[-1.0, 1.0]] * dim), indexing="ij")).reshape(dim, -1).T
    risky = np.zeros(len(pid), bool)
    unresolved = np.zeros(len(pid), bool)

    for level in range(depth + 1):
        if not len(centres):
            break
        d = np.asarray(dist_fn(centres), float)
        danger = d < radius - tol
        for row, dd in zip(parent[danger], d[danger]):
            if len(stats["witnesses"]) >= max_witness:
                break
            stats["witnesses"].append({"grid_index": [int(v) for v in pid[row]],
                                       "clearance_m": round(float(dd), 4),
                                       "subdivision_level": level + 1})
        risky[parent[danger]] = True
        proven = (d - half * math.sqrt(dim)) >= radius - tol
        pending = ~danger & ~proven
        if level == depth:
            unresolved[parent[pending]] = True
            break
        centres = centres[pending]
        parent = parent[pending]
        half /= 2.0
        centres = (centres[:, None, :] + offsets[None, :, :] * half).reshape(-1, dim)
        parent = np.repeat(parent, len(offsets))

    unresolved &= ~risky
    stats["unproven"] = int(unresolved.sum())
    stats["proved"] = int(len(idx) - stats["dangerous"] - stats["unproven"])
    sel = pid[risky | unresolved]
    guard[tuple(sel.T)] = 1
    return guard, stats


_FIELD_ORIGIN = {}


def _centres(idx, cell, origin, dim, z=None):
    """idx (M,2) -> 格子中心的坐标（dim=2 给 (M,2)，dim=3 给 (M,3)）。"""
    xy = origin[:2] + (idx[:, :2] + 0.5) * cell
    if dim == 2:
        return xy
    zz = np.full((len(idx), 1), float(z))
    return np.column_stack((xy, zz))


# --------------------------------------------------------------------------- #
# 顶层：为一份地图生成 guard
# --------------------------------------------------------------------------- #
def build_guard(states, ground, prims, cell, origin, shape, ground_band,
                dog_radius, uav_radius, uav_layers, depth=3, progress=print):
    """states (nx,ny,nz) uint8, ground (nx,ny) uint8 or None。"""
    nx, ny, nz = shape
    xs = origin[0] + (np.arange(nx) + 0.5) * cell
    ys = origin[1] + (np.arange(ny) + 0.5) * cell
    bounds2d = (origin[0], origin[0] + nx * cell, origin[1], origin[1] + ny * cell)
    margin = max(dog_radius, uav_radius) + 2.0 * cell

    out = {}

    # ---- 狗：地面二维 ----
    if ground is not None:
        dog_mask = ground == FREE
    else:
        dog_mask = states[:, :, int(uav_layers[0])] == FREE
    f2 = field_band(prims, xs, ys, ground_band[0], ground_band[1], margin)
    fn2 = make_dist_fn(prims, ground_band, True,
                       bounds=(bounds2d[0], bounds2d[1], bounds2d[2], bounds2d[3]))
    dog_guard, dog_stats = audit(f2, dog_mask, dog_radius, cell, depth, fn2,
                                 origin=np.asarray([origin[0], origin[1]]), dim=2)
    out["dog"] = {"guard": dog_guard, "stats": dog_stats}
    progress(f"[guard] dog   cells={dog_stats['cells']} dangerous={dog_stats['dangerous']} "
             f"unproven={dog_stats['unproven']} proved={dog_stats['proved']}")

    # ---- 无人机：逐层三维 ----
    lo, hi = int(uav_layers[0]), int(uav_layers[1])
    drone_guard = np.zeros((nx, ny, nz), np.uint8)
    drone_stats = {"cells": 0, "dangerous": 0, "unproven": 0, "proved": 0,
                   "witnesses": [], "layers": {}}
    for k in range(lo, hi):
        z = origin[2] + (k + 0.5) * cell
        mask = states[:, :, k] == FREE
        if not mask.any():
            continue
        f3 = field_layer(prims, xs, ys, z, margin, nz * cell)
        fn3 = make_dist_fn(prims, None, False,
                           bounds=(bounds2d[0], bounds2d[1], bounds2d[2], bounds2d[3], nz * cell))
        g, st = audit(f3, mask, uav_radius, cell, depth, fn3,
                      origin=np.asarray([origin[0], origin[1]]), dim=3, z=z)
        drone_guard[:, :, k] = g
        for key in ("cells", "dangerous", "unproven", "proved"):
            drone_stats[key] += st[key]
        for w in st["witnesses"]:
            if len(drone_stats["witnesses"]) < 8:
                w = dict(w)
                w["k"] = k
                drone_stats["witnesses"].append(w)
        drone_stats["layers"][f"k{k}"] = {kk: st[kk] for kk in
                                          ("cells", "dangerous", "unproven", "proved")}
    out["drone"] = {"guard": drone_guard, "stats": drone_stats}
    progress(f"[guard] drone cells={drone_stats['cells']} dangerous={drone_stats['dangerous']} "
             f"unproven={drone_stats['unproven']} proved={drone_stats['proved']}")
    return out


def save_guard(path, built, meta_extra):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, dog=built["dog"]["guard"], drone=built["drone"]["guard"])
    doc = {
        "version": "map_guard_v1",
        "method": "signed-distance 1-Lipschitz lower bound + adaptive subdivision",
        "depth": meta_extra.get("depth"),
        "dog_radius_m": meta_extra.get("dog_radius"),
        "uav_radius_m": meta_extra.get("uav_radius"),
        "ground_band_m": meta_extra.get("ground_band"),
        "world_sha256": meta_extra.get("world_sha256"),
        "geometry_sha256": meta_extra.get("geometry_sha256"),
        "prims_digest": meta_extra.get("prims_digest"),
        "safety_guard_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "results": {k: v["stats"] for k, v in built.items()},
    }
    Path(str(path).replace(".npz", ".json")).write_text(json.dumps(doc, indent=2))
    return doc
