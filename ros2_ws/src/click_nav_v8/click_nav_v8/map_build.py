#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""map_build.py -- 任意 world 的几何 -> 冻结静态栅格（可参数化，无全局常量）。

原来的 build_static_map.py 把 v8 的 CELL/ORIGIN/SHAPE/FENCE 写成模块级常量，
只够服务一张图。本文件把它们全部变成参数，并提供 --auto-frame 从碰撞体
包围盒反推栅格范围，于是"换一张 world 建一张图"变成一条命令的事：

    python3 -m click_nav_v8.mapctl build --scene v8 \
        --world worlds/chemical_plant_v8.world --geometry worlds/v8_geometry.json
    # v4 同理；仓里只有 v4 / v8 两套 world 与 geometry（其余版本号未入库）。

几何数学与原 build_static_map.py 逐行一致（体素与形状"有交"而非"中心在内"，
z 方向按地面通行带裁剪），因此对 v8 重建出来的 bin 与原文件逐字节相同 ——
这条相等本身就是一次回归验证。
"""
import numpy as np

FREE, OCC, UNKNOWN = 1, 2, 0


def _clamp_box(lo, hi, origin, shape, cell):
    lo_i = np.maximum(np.floor((np.asarray(lo, float) - origin) / cell).astype(int), 0)
    hi_i = np.minimum(np.ceil((np.asarray(hi, float) - origin) / cell).astype(int),
                      np.array(shape))
    return lo_i, hi_i


def _cell_centers(lo_i, hi_i, origin, cell):
    xs = origin[0] + (np.arange(lo_i[0], hi_i[0]) + 0.5) * cell
    ys = origin[1] + (np.arange(lo_i[1], hi_i[1]) + 0.5) * cell
    zs = origin[2] + (np.arange(lo_i[2], hi_i[2]) + 0.5) * cell
    return np.meshgrid(xs, ys, zs, indexing="ij")


def _cyl_rl(pr):
    """圆柱的 (半径, 长度)：优先 radius/length，退化到历史 size = [2r, 2r, h]。

    早期 v8_geometry.json 只写 size，旧栅格化按 radius 取值拿到 0 → 罐体整根
    没画进图（v8 的 5 个 4.8 m 罐子当时全丢）。这里兜住这类旧文件。
    """
    r = float(pr.get("radius", pr.get("r", 0.0)))
    ln = float(pr.get("length", pr.get("l", 0.0)))
    size = pr.get("size")
    if r <= 0 and size:
        r = min(float(size[0]), float(size[1])) / 2.0
    if ln <= 0 and size:
        ln = float(size[2])
    return r, ln


def prim_hits_band(pr, lo, hi):
    c = np.asarray(pr["c"], float)
    kind = pr.get("kind", "?")
    if kind == "box":
        if "rot" in pr and pr.get("bbox"):        # 旋转盒：用 AABB 兜住（保守）
            z0, z1 = pr["bbox"][2], pr["bbox"][5]
        else:
            z0, z1 = c[2] - pr["size"][2] / 2, c[2] + pr["size"][2] / 2
    elif kind == "cylinder":
        r, ln = _cyl_rl(pr)
        half = ln / 2 if str(pr.get("axis", "z")).lower() == "z" else r
        z0, z1 = c[2] - half, c[2] + half
    elif kind == "sphere":
        r = float(pr.get("radius", pr.get("r", 0)))
        z0, z1 = c[2] - r, c[2] + r
    else:
        b = pr.get("bbox")
        if b:
            z0, z1 = b[2], b[5]
        else:
            return True
    return z1 > lo and z0 < hi


def _sat_box_hits(X, Y, Z, c, rot, size, half):
    """轴对齐体素 vs 任意朝向盒体：分离轴判定（有重叠即占据）。

    与上游 `intersects_box` 同构：6 个面法线 + 9 个叉积轴，任一轴分离即不相交。
    体素半边长用 `half`；面接触（零重叠）不算占据。
    """
    pts = np.stack([X.ravel() - c[0], Y.ravel() - c[1], Z.ravel() - c[2]], axis=1)
    ext = np.asarray(size, float) / 2.0
    vox = np.array([half, half, half], float)
    axes = [np.eye(3)[i] for i in range(3)] + [rot[:, i] for i in range(3)]
    axes += [np.cross(np.eye(3)[i], rot[:, j]) for i in range(3) for j in range(3)]
    hit = np.ones(len(pts), dtype=bool)
    for axis in axes:
        norm = np.linalg.norm(axis)
        if norm < 1e-18:
            continue
        axis = axis / norm
        ra = float(np.dot(np.abs(axis), vox))
        rb = float(np.dot(np.abs(rot.T @ axis), ext))
        hit &= np.abs(pts @ axis) < ra + rb - 1e-9
    return hit.reshape(X.shape)


def rasterize(prims, origin, shape, cell, report=None):
    """把 prim 列表烧进 bool 占据数组（体素与形状有交即占据）。"""
    report = {} if report is None else report
    occ = np.zeros(shape, dtype=bool)
    half = cell * 0.5
    for pr in prims:
        kind = pr.get("kind", "?")
        c = np.asarray(pr["c"], float)
        if kind == "box":
            size = np.asarray(pr["size"], float)
            if "rot" in pr and pr.get("bbox"):
                # 旋转盒：按 AABB 取候选体素，再用分离轴精确判定（对齐上游
                # build_world_navigation_grid.intersects_box 的做法）
                b = np.asarray(pr["bbox"], float)
                lo_i, hi_i = _clamp_box(b[:3], b[3:], origin, shape, cell)
                if np.any(hi_i <= lo_i):
                    continue
                X, Y, Z = _cell_centers(lo_i, hi_i, origin, cell)
                rot = np.asarray(pr["rot"], float).reshape(3, 3)
                inside = _sat_box_hits(X, Y, Z, c, rot, size, half)
                occ[lo_i[0]:hi_i[0], lo_i[1]:hi_i[1], lo_i[2]:hi_i[2]] |= inside
                continue
            lo_i, hi_i = _clamp_box(c - size / 2, c + size / 2, origin, shape, cell)
            if np.any(hi_i <= lo_i):
                continue
            X, Y, Z = _cell_centers(lo_i, hi_i, origin, cell)
            inside = ((np.abs(X - c[0]) <= size[0] / 2 + half) &
                      (np.abs(Y - c[1]) <= size[1] / 2 + half) &
                      (np.abs(Z - c[2]) <= size[2] / 2 + half))
            occ[lo_i[0]:hi_i[0], lo_i[1]:hi_i[1], lo_i[2]:hi_i[2]] |= inside
        elif kind == "cylinder":
            r, ln = _cyl_rl(pr)
            axis = str(pr.get("axis", "z")).lower()
            if axis == "x":
                lo, hi = c - [ln / 2, r, r], c + [ln / 2, r, r]
            elif axis == "y":
                lo, hi = c - [r, ln / 2, r], c + [r, ln / 2, r]
            else:
                lo, hi = c - [r, r, ln / 2], c + [r, r, ln / 2]
            lo_i, hi_i = _clamp_box(lo, hi, origin, shape, cell)
            if np.any(hi_i <= lo_i):
                continue
            X, Y, Z = _cell_centers(lo_i, hi_i, origin, cell)
            if axis == "x":
                d = np.hypot(Y - c[1], Z - c[2])
                along = np.abs(X - c[0]) <= ln / 2 + half
            elif axis == "y":
                d = np.hypot(X - c[0], Z - c[2])
                along = np.abs(Y - c[1]) <= ln / 2 + half
            else:
                d = np.hypot(X - c[0], Y - c[1])
                along = np.abs(Z - c[2]) <= ln / 2 + half
            occ[lo_i[0]:hi_i[0], lo_i[1]:hi_i[1], lo_i[2]:hi_i[2]] |= (d <= r + half) & along
        elif kind == "sphere":
            r = float(pr.get("radius", pr.get("r", 0.0)))
            lo_i, hi_i = _clamp_box(c - r, c + r, origin, shape, cell)
            if np.any(hi_i <= lo_i):
                continue
            X, Y, Z = _cell_centers(lo_i, hi_i, origin, cell)
            d = np.sqrt((X - c[0]) ** 2 + (Y - c[1]) ** 2 + (Z - c[2]) ** 2)
            occ[lo_i[0]:hi_i[0], lo_i[1]:hi_i[1], lo_i[2]:hi_i[2]] |= d <= r + half
        else:
            report["fallback"] = report.get("fallback", 0) + 1
            if "bbox" in pr:
                b = pr["bbox"]
                lo_i, hi_i = _clamp_box(b[:3], b[3:], origin, shape, cell)
            elif "size" in pr:
                size = np.asarray(pr["size"], float)
                lo_i, hi_i = _clamp_box(c - size / 2, c + size / 2, origin, shape, cell)
            else:
                continue
            if np.any(hi_i <= lo_i):
                continue
            occ[lo_i[0]:hi_i[0], lo_i[1]:hi_i[1], lo_i[2]:hi_i[2]] = True
    return occ


def build_arrays(prims, origin, shape, cell, fence, ground_band):
    """-> (states, ground, report)。fence = (x0, x1, y0, y1) 厂区范围。"""
    origin = np.asarray(origin, float)
    shape = tuple(int(v) for v in shape)
    cell = float(cell)
    report = {}

    states = np.zeros(shape, np.uint8)
    i0, i1 = _clamp_box([fence[0], fence[2], origin[2]],
                        [fence[1], fence[3], origin[2] + shape[2] * cell],
                        origin, shape, cell)
    states[i0[0]:i1[0], i0[1]:i1[1], i0[2]:i1[2]] = FREE

    occ = rasterize(prims, origin, shape, cell, report)
    states[occ] = OCC

    band_lo, band_hi = ground_band
    band_prims = [p for p in prims if prim_hits_band(p, band_lo, band_hi)]
    ground_occ = rasterize(band_prims, origin, shape, cell, report)[:, :, :3].any(axis=2)
    ground = np.zeros(shape[:2], np.uint8)
    gi0, gi1 = _clamp_box([fence[0], fence[2], 0.0], [fence[1], fence[3], 1.0],
                          origin, shape, cell)
    ground[gi0[0]:gi1[0], gi0[1]:gi1[1]] = FREE
    ground[ground_occ] = OCC
    return states, ground, report


def auto_frame(prims, cell, pad=1.0):
    """从碰撞体包围盒反推 (origin, shape, fence)。

    fence 取地面板（z 顶面 <= 0 的最大盒体）的 xy 范围；
    没有地面板时退化为全部碰撞体的 xy 范围。
    """
    boxes = []
    for pr in prims:
        c = np.asarray(pr["c"], float)
        kind = pr.get("kind", "box")
        if kind == "box":
            h = np.asarray(pr["size"], float) / 2
        elif kind == "cylinder":
            r = float(pr.get("radius", pr.get("r", 0)))
            ln = float(pr.get("length", pr.get("l", 0)))
            h = np.array([r, r, ln / 2]) if str(pr.get("axis", "z")).lower() == "z" else \
                (np.array([ln / 2, r, r]) if str(pr.get("axis", "z")).lower() == "x"
                 else np.array([r, ln / 2, r]))
        elif kind == "sphere":
            r = float(pr.get("radius", pr.get("r", 0)))
            h = np.array([r, r, r])
        else:
            b = pr.get("bbox")
            if not b:
                continue
            boxes.append((np.asarray(b[:3]), np.asarray(b[3:])))
            continue
        boxes.append((c - h, c + h))
    if not boxes:
        raise ValueError("geometry 里没有可解析的碰撞体")
    lo = np.min([b[0] for b in boxes], axis=0)
    hi = np.max([b[1] for b in boxes], axis=0)

    floors = [(a, b) for a, b in boxes if b[2] <= 1e-6 and (b[0] - a[0]) > 5 and (b[1] - a[1]) > 5]
    if floors:
        fx0 = min(a[0] for a, _ in floors)
        fx1 = max(b[0] for _, b in floors)
        fy0 = min(a[1] for a, _ in floors)
        fy1 = max(b[1] for _, b in floors)
    else:
        fx0, fx1, fy0, fy1 = lo[0], hi[0], lo[1], hi[1]
    fence = (float(fx0), float(fx1), float(fy0), float(fy1))

    ox = np.floor((min(lo[0], fx0) - pad) / cell) * cell
    oy = np.floor((min(lo[1], fy0) - pad) / cell) * cell
    nx = int(np.ceil((max(hi[0], fx1) + pad - ox) / cell))
    ny = int(np.ceil((max(hi[1], fy1) + pad - oy) / cell))
    nz = int(np.ceil((max(hi[2], 1.0) + pad) / cell))
    return [float(ox), float(oy), 0.0], [nx, ny, nz], fence
