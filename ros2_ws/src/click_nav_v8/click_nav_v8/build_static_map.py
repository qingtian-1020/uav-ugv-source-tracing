#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""build_static_map.py -- 从 v8 几何真值生成冻结静态三维栅格地图。

为什么不用 OctoMap
    click_navigation 原版用 OctoMap 0.15 m 建图再降采样到 0.3 m，
    因此地图里天然带有 unknown 体素（没扫到的房间）。本项目是纯仿真：
    worlds/v8_geometry.json 是 SDF 碰撞体的解析结果，与 Gazebo 里的
    物理几何逐字节一致。直接体素化得到的是"完美静态地图"，
    没有 unknown 空洞，也不需要跑建图链路。

栅格契约（与 click_nav_core.SHAPE / ORIGIN 必须一致）
    0 = unknown（未覆盖 / 厂区外）
    1 = observed free（可通行）
    2 = occupied（障碍）
    轴序 states[i, j, k] = (x, y, z)，x/y 为厂区西南角 ENU，单位 m。

输出
    maps/v8_known_0p3.bin   三维 uint8, 340*340*36
    maps/v8_ground_0p3.bin  二维 uint8, 340*340（0.15-0.90 m 地面通行带投影）
    config/static_navigation_map_v8.json   含每个文件的 sha256
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np

CELL = 0.3
ORIGIN = np.array([0.0, 0.0, 0.0])
SHAPE = (340, 340, 36)          # x 0-102, y 0-102, z 0-10.8
FENCE = (0.0, 100.0)            # 厂区围墙范围
GROUND_BAND = (0.15, 0.90)      # 狗的通行带（与 nav_core.ground_band 一致）

FREE, OCC, UNKNOWN = 1, 2, 0


def _cell_centers(lo_idx, hi_idx):
    """返回给定索引盒内所有体素中心的 (x, y, z) 网格。"""
    xs = ORIGIN[0] + (np.arange(lo_idx[0], hi_idx[0]) + 0.5) * CELL
    ys = ORIGIN[1] + (np.arange(lo_idx[1], hi_idx[1]) + 0.5) * CELL
    zs = ORIGIN[2] + (np.arange(lo_idx[2], hi_idx[2]) + 0.5) * CELL
    return np.meshgrid(xs, ys, zs, indexing="ij")


def _clamp_box(lo, hi):
    lo_i = np.maximum(np.floor((np.asarray(lo, float) - ORIGIN) / CELL).astype(int), 0)
    hi_i = np.minimum(np.ceil((np.asarray(hi, float) - ORIGIN) / CELL).astype(int),
                      np.array(SHAPE))
    return lo_i, hi_i


def rasterize(prims, shape, report):
    """把 prim 列表烧进一个 bool 占据数组。体内测试按几何种类精确做。"""
    occ = np.zeros(shape, dtype=bool)
    half = CELL * 0.5
    for pr in prims:
        kind = pr.get("kind", "?")
        c = np.asarray(pr["c"], float)
        if kind == "box":
            size = np.asarray(pr["size"], float)
            lo, hi = c - size / 2, c + size / 2
            lo_i, hi_i = _clamp_box(lo, hi)
            if np.any(hi_i <= lo_i):
                continue
            box = occ[lo_i[0]:hi_i[0], lo_i[1]:hi_i[1], lo_i[2]:hi_i[2]]
            X, Y, Z = _cell_centers(lo_i, hi_i)
            # 体素中心落在扩张半个体素后的盒内 —— 即"体素与盒有交"
            inside = ((np.abs(X - c[0]) <= size[0] / 2 + half) &
                      (np.abs(Y - c[1]) <= size[1] / 2 + half) &
                      (np.abs(Z - c[2]) <= size[2] / 2 + half))
            box |= inside
        elif kind == "cylinder":
            r = float(pr.get("radius", pr.get("r", 0.0)))
            length = float(pr.get("length", pr.get("l", 0.0)))
            axis = str(pr.get("axis", "z")).lower()
            # 轴向长度 -> AABB
            if axis == "x":
                lo, hi = c - [length / 2, r, r], c + [length / 2, r, r]
            elif axis == "y":
                lo, hi = c - [r, length / 2, r], c + [r, length / 2, r]
            else:
                lo, hi = c - [r, r, length / 2], c + [r, r, length / 2]
            lo_i, hi_i = _clamp_box(lo, hi)
            if np.any(hi_i <= lo_i):
                continue
            X, Y, Z = _cell_centers(lo_i, hi_i)
            if axis == "x":
                d = np.hypot(Y - c[1], Z - c[2])
                along = np.abs(X - c[0]) <= length / 2 + half
            elif axis == "y":
                d = np.hypot(X - c[0], Z - c[2])
                along = np.abs(Y - c[1]) <= length / 2 + half
            else:
                d = np.hypot(X - c[0], Y - c[1])
                along = np.abs(Z - c[2]) <= length / 2 + half
            occ[lo_i[0]:hi_i[0], lo_i[1]:hi_i[1], lo_i[2]:hi_i[2]] |= (d <= r + half) & along
        elif kind == "sphere":
            r = float(pr.get("radius", pr.get("r", 0.0)))
            lo, hi = c - r, c + r
            lo_i, hi_i = _clamp_box(lo, hi)
            if np.any(hi_i <= lo_i):
                continue
            X, Y, Z = _cell_centers(lo_i, hi_i)
            d = np.sqrt((X - c[0]) ** 2 + (Y - c[1]) ** 2 + (Z - c[2]) ** 2)
            occ[lo_i[0]:hi_i[0], lo_i[1]:hi_i[1], lo_i[2]:hi_i[2]] |= d <= r + half
        else:
            # mesh 等无法解析的几何：退化为 AABB（保守，宁可占住）
            report["fallback"] = report.get("fallback", 0) + 1
            if "bbox" in pr:
                b = pr["bbox"]
                lo_i, hi_i = _clamp_box(b[:3], b[3:])
            elif "size" in pr:
                size = np.asarray(pr["size"], float)
                lo_i, hi_i = _clamp_box(c - size / 2, c + size / 2)
            else:
                continue
            if np.any(hi_i <= lo_i):
                continue
            occ[lo_i[0]:hi_i[0], lo_i[1]:hi_i[1], lo_i[2]:hi_i[2]] = True
    return occ


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--geometry", default=str(Path.home() / "uav_dog_plume/worlds/v8_geometry.json"))
    ap.add_argument("--out", default=str(Path.home() / "uav_dog_plume/ros2_ws/src/click_nav_v8"))
    args = ap.parse_args()

    geo = json.loads(Path(args.geometry).read_text())
    out = Path(args.out)
    (out / "maps").mkdir(parents=True, exist_ok=True)
    (out / "config").mkdir(parents=True, exist_ok=True)

    # ---- 1. 厂区内部先全部标 free，厂区外保持 unknown ----
    states = np.zeros(SHAPE, dtype=np.uint8)
    i0, i1 = _clamp_box([FENCE[0], FENCE[0], 0.0], [FENCE[1], FENCE[1], SHAPE[2] * CELL])
    states[i0[0]:i1[0], i0[1]:i1[1], i0[2]:i1[2]] = FREE

    # ---- 2. 烧入所有障碍 ----
    prims = [p for o in geo["obstacles"] for p in o["prims"]]
    report = {}
    occ = rasterize(prims, SHAPE, report)
    states[occ] = OCC

    # ---- 3. 地面通行带投影（狗用）----
    band_lo, band_hi = GROUND_BAND
    band_prims = [p for p in prims if _prim_hits_band(p, band_lo, band_hi)]
    ground_occ = rasterize(band_prims, SHAPE, report)[:, :, :3].any(axis=2)
    ground = np.zeros(SHAPE[:2], dtype=np.uint8)
    gi0, gi1 = _clamp_box([FENCE[0], FENCE[0], 0.0], [FENCE[1], FENCE[1], 1.0])
    ground[gi0[0]:gi1[0], gi0[1]:gi1[1]] = FREE
    ground[ground_occ] = OCC

    # ---- 4. 写文件 ----
    known_path = out / "maps/v8_known_0p3.bin"
    ground_path = out / "maps/v8_ground_0p3.bin"
    known_path.write_bytes(states.tobytes())
    ground_path.write_bytes(ground.tobytes())

    meta = {
        "map_id": "chemical_plant_v8_static_" + hashlib.sha256(states.tobytes()).hexdigest()[:12],
        "version": "chemical_plant_v8_static1",
        "cell_m": CELL,
        "origin": ORIGIN.tolist(),
        "shape": list(SHAPE),
        "frame": "map",
        "world": geo.get("world", "chemical_plant"),
        "generator": "click_nav_v8/build_static_map.py",
        "source_geometry": str(args.geometry),
        "source_sha256": hashlib.sha256(Path(args.geometry).read_bytes()).hexdigest(),
        "ground_band_m": list(GROUND_BAND),
        "n_prims": len(prims),
        "known_grid": {"file": "maps/v8_known_0p3.bin",
                       "sha256": hashlib.sha256(known_path.read_bytes()).hexdigest()},
        "ground_grid": {"file": "maps/v8_ground_0p3.bin",
                        "sha256": hashlib.sha256(ground_path.read_bytes()).hexdigest()},
        "world_file": {"file": "worlds/chemical_plant_v8_gz.world",
                       "sha256": hashlib.sha256(
                           (Path.home() / "uav_dog_plume/worlds/chemical_plant_v8_gz.world")
                           .read_bytes()).hexdigest()},
    }
    (out / "config/static_navigation_map_v8.json").write_text(json.dumps(meta, indent=2))

    # ---- 5. 自检 ----
    flat = states.ravel()
    total = flat.size
    print(f"map_id      {meta['map_id']}")
    print(f"shape       {SHAPE}  cell {CELL} m  origin {ORIGIN.tolist()}")
    print(f"free        {np.count_nonzero(flat == FREE):>9} ({np.count_nonzero(flat == FREE)/total:6.1%})")
    print(f"occupied    {np.count_nonzero(flat == OCC):>9} ({np.count_nonzero(flat == OCC)/total:6.1%})")
    print(f"unknown     {np.count_nonzero(flat == UNKNOWN):>9} ({np.count_nonzero(flat == UNKNOWN)/total:6.1%})")
    print(f"ground free {np.count_nonzero(ground == FREE):>9} / {ground.size}")
    print(f"prims       {len(prims)}   fallback(mesh/unknown) {report.get('fallback', 0)}")

    # 已知点抽查：南门通道、S1 源旁、罐区、厂房中心
    probes = {
        "south_gate(43,3)": (43.0, 3.0, 0.5),
        "access_road(20,3)": (20.0, 3.0, 0.5),
        "west_lane(8,22.5)": (8.0, 22.5, 0.5),
        "S1_room(14,22.5)": (14.0, 22.5, 0.5),
        "plant_center(30,35)": (30.0, 35.0, 3.0),
        "yard_air(30,60,5)": (30.0, 60.0, 5.0),
        "tank_area(50,90)": (50.0, 90.0, 0.5),
        "outside(105,50)": (105.0, 50.0, 0.5),
    }
    print("-- probes (expect 1=free / 2=occupied / 0=unknown) --")
    for name, p in probes.items():
        idx = tuple(np.floor((np.array(p) - ORIGIN) / CELL).astype(int))
        ok = all(0 <= a < b for a, b in zip(idx, SHAPE))
        val = int(states[idx]) if ok else -1
        gidx = idx[:2]
        gval = int(ground[gidx]) if all(0 <= a < b for a, b in zip(gidx, SHAPE[:2])) else -1
        print(f"  {name:24} 3d={val:2d}  ground={gval:2d}")


def _prim_hits_band(pr, lo, hi):
    """prim 在 z 方向是否与地面通行带 [lo, hi] 有交。"""
    c = np.asarray(pr["c"], float)
    kind = pr.get("kind", "?")
    if kind == "box":
        z0, z1 = c[2] - pr["size"][2] / 2, c[2] + pr["size"][2] / 2
    elif kind == "cylinder":
        r = float(pr.get("radius", pr.get("r", 0)))
        length = float(pr.get("length", pr.get("l", 0)))
        axis = str(pr.get("axis", "z")).lower()
        half = length / 2 if axis == "z" else r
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


if __name__ == "__main__":
    main()
