#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""map_verify.py -- 地图资产契约校验（无 ROS 依赖，GridMap 与 mapctl 共用）。

契约（缺一条就不许导航）
    known_grid     三维占用栅格本体。sha256 必须与清单逐字节相同。
    ground_grid    地面通行带投影（狗专用）。sha256 相同，且尺寸 = nx*ny。
    safety_guard   净空证明产物（map_guard.py 生成）。sha256 相同、
                   且清单里记录的 world/geometry/prims 指纹都还在。
    shape/size     文件长度必须等于 prod(shape)，状态值只能是 {0,1,2}。
    source_geometry 几何指纹。文件在本地时逐字节比 sha256，并且重算
                   prims_digest 与清单比对 —— 这条防的是"改了 world 的
                   碰撞体但没重建地图"，此时地图不会报错，只会静默穿模。
    world_file     world 文件 sha256。**允许不一致**（physics 引擎、装饰体、
                   光源这类改动不改变碰撞几何），但必须把差异记进报告，
                   并在 prims_digest 也变了对时升级为致命。分级理由见
                   docs/33 的"为什么 world 只降级为 warn"。

分级
    fatal  立即中止（GridMap 抛异常，mapctl 拒绝切换）
    warn   记录并继续（启动日志打印一行）
"""
import hashlib
import json
import math
from pathlib import Path

import numpy as np

FATAL, WARN = "fatal", "warn"


def sha_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def resolve_asset(root, rel):
    """把清单里的路径解析成真实文件。

    清单里的 `worlds/xxx.world` 既可能是"相对包根"（包内自带 worlds/），
    也可能是"相对仓库根"（本项目 worlds/ 在 ../../../../worlds）。
    按 包根 -> 各级父目录 依次试，都不存在就返回包根下的那个（便于报错显示）。
    """
    p = Path(rel)
    if p.is_absolute():
        return p
    first = Path(root) / p
    if first.exists():
        return first
    for base in Path(root).parents:
        cand = base / p
        if cand.exists():
            return cand
    return first


def verify(root, meta, *, require_guard=True, check_world=True, prims_digest=None):
    """返回 {'ok': bool, 'issues': [...], 'info': {...}}；不抛异常。"""
    root = Path(root)
    issues = []
    info = {}

    def add(level, field, detail, **extra):
        issues.append(dict(level=level, field=field, detail=detail, **extra))

    for key in ("cell_m", "origin", "shape", "known_grid"):
        if key not in meta:
            add(FATAL, "schema", f"清单缺字段 {key}")
    if issues:
        return {"ok": False, "issues": issues, "info": info}

    try:
        cell = float(meta["cell_m"])
        shape = tuple(int(v) for v in meta["shape"])
        origin = [float(v) for v in meta["origin"]]
    except (TypeError, ValueError):
        add(FATAL, "schema", "cell_m/origin/shape 类型非法")
        return {"ok": False, "issues": issues, "info": info}
    if cell <= 0 or len(shape) != 3 or any(v <= 0 for v in shape) or len(origin) != 3:
        add(FATAL, "schema", f"栅格参数非法 cell={cell} shape={shape} origin={origin}")
        return {"ok": False, "issues": issues, "info": info}
    info.update(cell_m=cell, shape=list(shape), origin=origin,
                extent=[origin[0], round(origin[0] + shape[0] * cell, 6),
                        origin[1], round(origin[1] + shape[1] * cell, 6),
                        origin[2], round(origin[2] + shape[2] * cell, 6)])

    # ---- 栅格本体 ----
    for field, expect_len in (("known_grid", math.prod(shape)),
                              ("ground_grid", shape[0] * shape[1])):
        spec = meta.get(field)
        if not spec:
            if field == "known_grid":
                add(FATAL, field, "清单缺该字段")
            continue
        p = root / spec["file"]
        if not p.exists():
            add(FATAL, field, f"文件不存在：{spec['file']}")
            continue
        size = p.stat().st_size
        info[f"{field}_bytes"] = size
        if size != expect_len:
            add(FATAL, field, f"文件长度 {size} != prod(shape) {expect_len}")
        got = sha_file(p)
        if got != spec.get("sha256"):
            add(FATAL, field, f"sha256 不符：{got[:12]} != {spec.get('sha256', '')[:12]}")

    # ---- 净空证明 ----
    guard_spec = meta.get("safety_guard")
    if not guard_spec:
        add(FATAL if require_guard else WARN, "safety_guard",
            "清单没有净空证明（safety_guard）：这张图从未被证明过，先跑 mapctl build")
    else:
        gp = root / guard_spec["file"]
        if not gp.exists():
            add(FATAL, "safety_guard", f"证明文件不存在：{guard_spec['file']}")
        else:
            got = sha_file(gp)
            info["safety_guard_sha256"] = got
            if got != guard_spec.get("sha256"):
                add(FATAL, "safety_guard",
                    f"sha256 不符：{got[:12]} != {guard_spec.get('sha256', '')[:12]}")

    # ---- 几何指纹 ----
    geo_spec = meta.get("source_geometry")
    if geo_spec:
        gp = resolve_asset(root, geo_spec)
        if not gp.exists():
            add(WARN, "source_geometry", f"几何文件不在本地：{geo_spec}（无法复算 prims_digest）")
        else:
            got = sha_file(gp)
            info["geometry_sha256"] = got
            expect = meta.get("source_sha256")
            if expect and got != expect:
                add(FATAL, "source_geometry",
                    f"几何文件已变：{got[:12]} != {expect[:12]}；地图必须先重建")
            try:
                from . import map_guard
                prims, _ = map_guard.load_prims(gp)
                digest = map_guard.prims_digest(prims)
            except Exception as exc:                     # noqa: BLE001
                add(WARN, "prims_digest", f"无法复算几何指纹：{exc}")
                digest = None
            if digest is not None:
                info["prims_digest"] = digest
                expect_digest = meta.get("prims_digest") or meta.get("geometry_prims_digest")
                if expect_digest and digest != expect_digest:
                    add(FATAL, "prims_digest",
                        f"碰撞几何指纹不符：{digest[:12]} != {expect_digest[:12]}；地图已过期")

    if prims_digest is not None:
        expect_digest = meta.get("prims_digest")
        info["world_prims_digest"] = prims_digest
        if expect_digest and prims_digest != expect_digest:
            add(FATAL, "prims_digest",
                f"当前 world 的碰撞几何与地图不符：{prims_digest[:12]} != {expect_digest[:12]}")

    # ---- world 文件（只降级为 warn，但必须留痕） ----
    world_spec = meta.get("world_file")
    if check_world and world_spec:
        wp = resolve_asset(root, world_spec["file"])
        if not wp.exists():
            add(WARN, "world_file", f"world 不在本地：{world_spec['file']}")
        else:
            got = sha_file(wp)
            info["world_sha256"] = got
            info["world_sha_match"] = (got == world_spec.get("sha256"))
            if not info["world_sha_match"]:
                add(WARN, "world_file",
                    "world 文本已变（physics/装饰/光源等非几何改动允许）；"
                    "若碰撞几何也变了，prims_digest 那条会是 fatal")

    ok = not any(i["level"] == FATAL for i in issues)
    return {"ok": ok, "issues": issues, "info": info}


def load_states(root, meta):
    root = Path(root)
    shape = tuple(int(v) for v in meta["shape"])
    raw = (root / meta["known_grid"]["file"]).read_bytes()
    states = np.frombuffer(raw, np.uint8).reshape(shape)
    if not np.isin(states, [0, 1, 2]).all():
        raise ValueError("地图状态值非法（只允许 0/1/2）")
    ground = None
    spec = meta.get("ground_grid")
    if spec:
        p = root / spec["file"]
        if p.exists():
            graw = p.read_bytes()
            if len(graw) == shape[0] * shape[1]:
                ground = np.frombuffer(graw, np.uint8).reshape(shape[:2])
                if not np.isin(ground, [0, 1, 2]).all():
                    raise ValueError("地面通行带网格状态值非法")
    return states, ground


def load_guard(root, meta):
    """返回 {'dog': (nx,ny) uint8|None, 'drone': (nx,ny,nz) uint8|None, 'meta': json}"""
    spec = meta.get("safety_guard")
    if not spec:
        return None
    root = Path(root)
    p = root / spec["file"]
    out = {"dog": None, "drone": None, "report": None}
    with np.load(p) as z:
        for key in ("dog", "drone"):
            if key in z:
                out[key] = z[key]
    side = Path(str(p).replace(".npz", ".json"))
    if side.exists():
        out["report"] = json.loads(side.read_text())
    return out
