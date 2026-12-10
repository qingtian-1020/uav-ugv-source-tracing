#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""world_prims.py -- 直接从 .world（SDF）提取碰撞几何，作为建图的唯一输入。

为什么要有这个模块
------------------
上游 hxsdds/click_navigation 的 ``scripts/navigation_map.py build <world>`` 是
**直接读 world 文件**的碰撞体来生成 0.30 m 静态栅格（``map_source:
gazebo_collision``），不是拿一张手工维护的几何 JSON。我们的 v8 走的正是这条路，
但 v4 早期用的是上游 OctoMap 二进制（``map_source: imported_binary``）——两张图
来源不同，改一处 world 就得手工同步，必然走样。本模块把「world -> prims」这段
补上，于是 v4/v8 用同一条命令、同一套判据建图。

上游 ``build_world_navigation_grid.py`` 的输入约束（这里照抄，不放松）：

* 世界层只有 **static** model，动态模型直接报错（否则会把机器人在的位置烧成墙）
* 不含 ``<include>`` / ``<frame>``，``<pose>`` 不带属性（``relative_to`` 需要额外解析）
* 碰撞体只有 ``box`` 和 **直立** ``cylinder``；倾斜圆柱、mesh 一律报错

不满足就 **fail-closed**：抛 ValueError、不产出地图。宁可建不出图，也不要用一张
"看起来对"的图把机器人送进罐子。

输出结构
--------
写成 ``worlds/<scene>_geometry.json``（与手写版本同构），因此 ``map_guard.load_prims``
与 ``map_build.rasterize`` 都不用改签名。差别只有两处增强：

* 圆柱同时给 ``radius``/``length`` **和** ``size``（历史文件只有 ``size``，
  下游按 ``radius`` 取半径 → 取到 0 → 罐体整根没画上，见 docs 说明）
* 带旋转的 box 额外带 ``rot``（3x3 行优先展平），栅格化用分离轴精确判定
"""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

IDENT = np.eye(4)


def _rpy(roll, pitch, yaw):
    """SDF 的 rpy -> 旋转矩阵（Rz * Ry * Rx，与 gz 一致）。"""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    return rz @ ry @ rx


def _pose(el):
    """元素上的 <pose> -> 4x4 齐次矩阵（缺省为单位阵）。"""
    pe = el.find("pose")
    if pe is None:
        return IDENT.copy()
    if pe.attrib:
        raise ValueError(f"<pose> 带属性 {dict(pe.attrib)}：需要显式解析 relative_to")
    vals = [float(v) for v in (pe.text or "").split()]
    if len(vals) == 3:
        xyz, rpy = vals, (0.0, 0.0, 0.0)
    elif len(vals) == 6:
        xyz, rpy = vals[:3], vals[3:]
    else:
        raise ValueError(f"<pose> 分量数 {len(vals)}（只支持 3 或 6）")
    m = IDENT.copy()
    m[:3, :3] = _rpy(*rpy)
    m[:3, 3] = xyz
    return m


def _static(el):
    return (el.findtext("static", "false") or "false").strip().lower() in ("true", "1")


def _shape(col, where):
    """collision -> (kind, params, 局部旋转)。只接受 box / 直立 cylinder。"""
    geo = col.find("geometry")
    if geo is None:
        raise ValueError(f"{where}: collision 没有 geometry")
    kids = [c for c in list(geo) if isinstance(c.tag, str)]
    if len(kids) != 1:
        raise ValueError(f"{where}: geometry 里应只有一种形状，实际 {[c.tag for c in kids]}")
    shape = kids[0]
    if shape.tag == "box":
        size = [float(v) for v in (shape.findtext("size") or "").split()]
        if len(size) != 3 or min(size) <= 0:
            raise ValueError(f"{where}: box size 非法 {size}")
        return "box", {"size": size}, None
    if shape.tag == "cylinder":
        radius = float(shape.findtext("radius") or 0.0)
        length = float(shape.findtext("length") or 0.0)
        if radius <= 0 or length <= 0:
            raise ValueError(f"{where}: cylinder 半径/长度非法 ({radius}, {length})")
        return "cylinder", {"radius": radius, "length": length}, None
    raise ValueError(f"{where}: 不支持的碰撞形状 {shape.tag}（只支持 box / cylinder）")


def _prim(kind, params, T, name):
    r3 = np.asarray(T[:3, :3], float)
    c = np.asarray(T[:3, 3], float)
    if kind == "box":
        size = np.asarray(params["size"], float)
        ext = np.abs(r3) @ (size / 2.0)
        pr = {"kind": "box", "c": [round(float(v), 6) for v in c],
              "size": [round(float(v), 6) for v in size]}
        if not np.allclose(r3, np.eye(3), atol=1e-9):
            pr["rot"] = [round(float(v), 9) for v in r3.reshape(-1)]
    else:
        # 只接受直立圆柱：SDF 的 cylinder 沿 z，绕 z 旋转不影响形状
        if not np.allclose(np.abs(r3[:, 2]), [0.0, 0.0, 1.0], atol=1e-8):
            raise ValueError(f"{name}: 倾斜圆柱不受支持")
        radius = float(params["radius"])
        length = float(params["length"])
        pr = {"kind": "cylinder", "c": [round(float(v), 6) for v in c],
              "radius": round(radius, 6), "length": round(length, 6), "axis": "z",
              # size 是历史字段：老下游只认 size，新下游优先 radius/length
              "size": [round(2 * radius, 6), round(2 * radius, 6), round(length, 6)]}
        ext = np.array([radius, radius, length / 2.0])
    lo = c - ext
    hi = c + ext
    pr["bbox"] = [round(float(v), 6) for v in (*lo, *hi)]
    return pr


def _walk(el, T, prefix, out):
    """递归 model / link / collision，位姿逐级右乘。"""
    T2 = T @ _pose(el)
    links = el.findall("link")
    if links:
        for link in links:
            L = T2 @ _pose(link)
            for col in link.findall("collision"):
                name = f"{prefix}{col.get('name', '?')}"
                kind, params, _ = _shape(col, name)
                out.append((name, _prim(kind, params, L @ _pose(col), name)))
    else:                                       # 少数 world 把 collision 直挂 model
        for col in el.findall("collision"):
            name = f"{prefix}{col.get('name', '?')}"
            kind, params, _ = _shape(col, name)
            out.append((name, _prim(kind, params, T2 @ _pose(col), name)))
    for sub in el.findall("model"):
        _walk(sub, T2, f"{prefix}{sub.get('name', '?')}/", out)


def parse_world(world_path):
    """world 文件 -> (world_name, obstacles, stats)。不满足约束就抛 ValueError。"""
    world_path = Path(world_path)
    root = ET.parse(world_path).getroot()
    world = root.find("world") if root.tag != "world" else root
    if world is None:
        raise ValueError(f"{world_path.name}: 找不到 <world>")
    if world.findall(".//include"):
        raise ValueError("world 含 <include>：需要先展开外部资产（--model-root 语义）")
    if world.findall(".//frame"):
        raise ValueError("world 含 <frame>：需要先解析命名坐标系")
    for pe in world.findall(".//pose"):
        if pe.attrib:
            raise ValueError("<pose> 带属性，需要显式解析 relative_to")

    obstacles = []
    stats = {"n_collision": 0, "shapes": {}, "rotated_boxes": 0, "n_models": 0}
    for model in world.findall("model"):
        name = model.get("name", "?")
        if not _static(model):
            raise ValueError(f"非 static 模型 {name}：会把机器人所在位置烧成障碍")
        prims = []
        _walk(model, IDENT, f"{name}/", prims)
        stats["n_models"] += 1
        for pname, pr in prims:
            stats["n_collision"] += 1
            stats["shapes"][pr["kind"]] = stats["shapes"].get(pr["kind"], 0) + 1
            if "rot" in pr:
                stats["rotated_boxes"] += 1
        if not prims:
            continue
        bb = np.array([p["bbox"] for _, p in prims])
        obstacles.append({
            "name": name,
            "n_collision": len(prims),
            "prims": [pr for _, pr in prims],
            "bbox": [round(float(v), 6) for v in (*bb[:, :3].min(axis=0), *bb[:, 3:].max(axis=0))],
        })
    if not obstacles:
        raise ValueError("world 里没有任何碰撞体，建不出地图")
    return world.get("name", world_path.stem), obstacles, stats


def to_geometry(world_path, out_path=None, *, quiet=False):
    """解析 world 并（可选）写成 geometry.json，返回 (doc, stats)。"""
    world_path = Path(world_path)
    world_name, obstacles, stats = parse_world(world_path)
    doc = {
        "world": world_name,
        "generator": "click_nav_v8/world_prims.py",
        "world_file": world_path.name,
        "world_sha256": hashlib.sha256(world_path.read_bytes()).hexdigest(),
        "obstacles": obstacles,
        "decor": [],
    }
    if out_path is not None:
        out_path = Path(out_path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(doc, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
        if not quiet:
            print(f"[world_prims] {world_path.name} -> {out_path.name}："
                  f"{stats['n_models']} 模型 / {stats['n_collision']} 碰撞体 "
                  f"{stats['shapes']}，旋转盒 {stats['rotated_boxes']}")
    return doc, stats


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description="world -> geometry.json（建图输入）")
    ap.add_argument("world")
    ap.add_argument("-o", "--output", default="")
    a = ap.parse_args()
    to_geometry(a.world, a.output or None)
