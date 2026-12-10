#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""map_registry.py -- 地图候选版本、验收、原子切换与回滚。

为什么要有这一层
    地图是外部资产：改了 world、换了栅格分辨率、重建了一次体素化，都会
    产生"新的一张图"。如果它直接覆盖 config/static_navigation_map_*.json，
    就没有任何东西能证明"新图比旧图好"，也没法在 30 秒内退回上一张。
    上游 click_navigation 的做法是"候选 -> 验收 -> 才写默认清单 -> 可回滚"，
    这里照搬同一套流程，并把验收从"跑一次四机任务"降成本工程能自动跑的
    离线判据（A* 可达率 / 覆盖度 / 净空自洽）。

目录约定
    maps/candidates/<scene>/<map_id>/   known.bin  ground.bin
                                        safety_guard.npz / .json
                                        manifest.json  acceptance.json
    config/static_navigation_map_<scene>.json        当前生效（= 某个候选的 manifest）
    config/static_navigation_map_<scene>.prev.json   上一版，供 rollback

    manifest 里的文件路径一律相对"包根"（ros2_ws/src/click_nav_v8），
    所以无论当前生效的是哪个候选，GridMap(root, profile, metadata=...)
    都能从同一个 root 解析。
"""
import hashlib
import json
import os
import shutil
import time
from pathlib import Path

import numpy as np

REGISTRY_FILE = "config/map_registry.json"
CAND_ROOT = "maps/candidates"

PLAN_SUCCESS_MIN = 0.95
PLAN_P90_MAX_S = 2.0
UNKNOWN_IN_FENCE_MAX = 0.05
REACHABLE_FREE_MIN = 0.90

DEFAULTS = {"plan_success_min": PLAN_SUCCESS_MIN,
            "plan_p90_max_s": PLAN_P90_MAX_S,
            "unknown_in_fence_max": UNKNOWN_IN_FENCE_MAX,
            "reachable_free_min": REACHABLE_FREE_MIN}


# --------------------------------------------------------------------------- #
# IO
# --------------------------------------------------------------------------- #
def read_json(path):
    return json.loads(Path(path).read_text())


def write_json(path, obj):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, indent=2, ensure_ascii=False) + "\n")
    os.replace(tmp, path)


def write_bytes_atomic(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_bytes(data)
    os.replace(tmp, path)


# --------------------------------------------------------------------------- #
# 注册表
# --------------------------------------------------------------------------- #
def registry(root):
    p = Path(root) / REGISTRY_FILE
    if not p.exists():
        raise ValueError(f"缺少地图注册表：{REGISTRY_FILE}")
    return read_json(p)


def scene(root, name):
    reg = registry(root)
    scenes = reg.get("scenes", {})
    if name not in scenes:
        raise ValueError(f"注册表里没有场景 {name}（有：{', '.join(sorted(scenes))}）")
    spec = dict(scenes[name])
    spec.setdefault("cell_m", 0.3)
    spec.setdefault("ground_band", [0.15, 0.90])
    spec.setdefault("fence", None)
    spec.setdefault("spawn", None)
    spec.setdefault("manifest", f"config/static_navigation_map_{name}.json")
    spec["scene"] = name
    return spec


def scenes(root):
    return sorted(registry(root).get("scenes", {}))


# --------------------------------------------------------------------------- #
# 候选
# --------------------------------------------------------------------------- #
def candidates_root(root, scene_name):
    return Path(root) / CAND_ROOT / scene_name


def list_candidates(root, scene_name):
    out = []
    croot = candidates_root(root, scene_name)
    if not croot.exists():
        return out
    for d in sorted(croot.iterdir()):
        mf = d / "manifest.json"
        if not d.is_dir() or not mf.exists():
            continue
        meta = read_json(mf)
        acc = d / "acceptance.json"
        out.append({
            "map_id": meta.get("map_id", d.name),
            "dir": str(d),
            "created": meta.get("created"),
            "map_source": meta.get("map_source"),
            "shape": meta.get("shape"),
            "n_prims": meta.get("n_prims"),
            "accepted": bool(read_json(acc).get("pass")) if acc.exists() else None,
        })
    return out


def resolve_candidate(root, scene_name, ref):
    """ref 可以是 map_id、目录名、'latest' 或绝对目录。"""
    p = Path(ref)
    if p.is_dir() and (p / "manifest.json").exists():
        return p
    cands = list_candidates(root, scene_name)
    if not cands:
        raise ValueError(f"{scene_name} 还没有任何候选地图；先跑 mapctl build")
    if ref in (None, "", "latest"):
        return Path(sorted(cands, key=lambda c: c["created"] or "")[-1]["dir"])
    hit = [c for c in cands if c["map_id"] == ref or Path(c["dir"]).name == ref]
    if len(hit) == 1:
        return Path(hit[0]["dir"])
    raise ValueError(f"没有唯一匹配的候选 {ref}；可用："
                     + ", ".join(c["map_id"] for c in cands))


def current_manifest_path(root, scene_name):
    return Path(root) / scene(root, scene_name)["manifest"]


def current_id(root, scene_name):
    p = current_manifest_path(root, scene_name)
    if not p.exists():
        return None
    try:
        return read_json(p).get("map_id")
    except ValueError:
        return None


# --------------------------------------------------------------------------- #
# 验收
# --------------------------------------------------------------------------- #
def acceptance(root, cand_dir, spec, *, targets=30, seed=7, plan_timeout=3.0,
               write=True):
    """离线验收：契约 sha、净空自洽、覆盖度、A* 可达率。返回报告（并落盘）。"""
    root = Path(root)
    cand_dir = Path(cand_dir)
    meta = read_json(cand_dir / "manifest.json")
    # 阈值可以随地图资产一起走：清单里的 acceptance_policy 覆盖默认值。
    # 这样"某张历史图天生带 unknown"这件事是记录在资产上的，不是藏在代码里的开关。
    policy = dict(DEFAULTS)
    policy.update(meta.get("acceptance_policy") or {})
    checks = {}

    from . import map_verify
    v = map_verify.verify(root, meta)
    checks["contract_ok"] = v["ok"]
    checks["contract_issues"] = [i for i in v["issues"]]

    from .nav_core import GridMap
    prof_path = root / spec["platforms"]
    prof = read_json(prof_path)["platforms"]["b2"]["profile"]
    grid = GridMap(root, prof, metadata=meta)

    states = grid.states
    ground = grid.ground if grid.ground is not None else states[:, :, grid.ground_layer]
    layer = grid.ground_layer if grid.ground_mode else 1
    mask = (ground == 1)
    blocked_layer = grid.blocked[:, :, layer]

    # 1) 净空自洽：guard 只允许落在 free 格上，且不允许吃掉 spawn
    guard = map_verify.load_guard(root, meta)
    dog_guard = None if guard is None else guard["dog"]
    if dog_guard is not None:
        checks["guard_shape_ok"] = (tuple(dog_guard.shape) == grid.shape[:2])
        checks["guard_only_on_free"] = int((dog_guard.astype(bool) & ~mask).sum()) == 0
        checks["guard_cells"] = int(dog_guard.sum())
        checks["guard_share_of_free_pct"] = round(
            100.0 * float(dog_guard.sum()) / max(1, int(mask.sum())), 2)
    else:
        checks["guard_shape_ok"] = False
        checks["guard_only_on_free"] = False

    # 2) 覆盖度：围栏内的 unknown 比例
    fence = spec.get("fence")
    if fence:
        i0 = max(0, int(np.floor((fence[0] - grid.origin[0]) / grid.cell)))
        i1 = min(grid.shape[0], int(np.ceil((fence[1] - grid.origin[0]) / grid.cell)))
        j0 = max(0, int(np.floor((fence[2] - grid.origin[1]) / grid.cell)))
        j1 = min(grid.shape[1], int(np.ceil((fence[3] - grid.origin[1]) / grid.cell)))
        inside = ground[i0:i1, j0:j1]
        frac = float((inside == 0).mean()) if inside.size else 1.0
        checks["unknown_in_fence_pct"] = round(100.0 * frac, 2)
        checks["coverage_ok"] = frac <= policy["unknown_in_fence_max"]
        checks["free_in_fence_pct"] = round(100.0 * float((inside == 1).mean()), 2)
    else:
        checks["unknown_in_fence_pct"] = None
        checks["coverage_ok"] = True

    # 3) A* 可达率：从场景出生点规划到随机可规划自由格
    spawn = spec.get("spawn")
    spawn_ok = False
    if spawn:
        try:
            grid.check([float(spawn[0]), float(spawn[1]), float(spawn[2])], "出生点")
            spawn_ok = True
        except ValueError as exc:
            checks["spawn_error"] = str(exc)
    checks["spawn_ok"] = spawn_ok

    success, times, fails = 0, [], []
    if spawn and spawn_ok:
        free_idx = np.argwhere(mask & ~blocked_layer)
        if len(free_idx):
            rng = np.random.default_rng(seed)
            pick = free_idx[rng.choice(len(free_idx), size=min(targets, len(free_idx)),
                                       replace=False)]
            for i, j in pick:
                p = [float(grid.origin[0] + (i + 0.5) * grid.cell),
                     float(grid.origin[1] + (j + 0.5) * grid.cell),
                     float(spawn[2])]
                t0 = time.monotonic()
                try:
                    grid.plan([float(spawn[0]), float(spawn[1]), float(spawn[2])], p,
                              timeout=plan_timeout)
                    success += 1
                except (ValueError, RuntimeError) as exc:
                    if len(fails) < 8:
                        fails.append({"target": [round(v, 2) for v in p], "reason": str(exc)})
                times.append(time.monotonic() - t0)
        n = max(1, len(times))
        checks["plan_targets"] = len(times)
        checks["plan_success_pct"] = round(100.0 * success / n, 1)
        checks["plan_p90_s"] = round(float(np.percentile(times, 90)), 3) if times else None
        checks["plan_max_s"] = round(max(times), 3) if times else None
        checks["plan_failures_sample"] = fails
        checks["plan_ok"] = (success / n >= policy["plan_success_min"] and
                             (not times or float(np.percentile(times, 90)) <= policy["plan_p90_max_s"]))
    else:
        checks["plan_ok"] = False

    # 4) 可达自由区占比：从 spawn 做一次 BFS
    if spawn and spawn_ok:
        reach = _flood(mask & ~blocked_layer,
                       grid.index([float(spawn[0]), float(spawn[1]), float(spawn[2])]),
                       grid.ground_mode)
        free_total = int((mask & ~blocked_layer).sum())
        checks["reachable_free_pct"] = round(100.0 * reach / max(1, free_total), 2)
        checks["reachable_ok"] = (reach / max(1, free_total)) >= policy["reachable_free_min"]
    else:
        checks["reachable_free_pct"] = None
        checks["reachable_ok"] = False

    keys = ("contract_ok", "guard_shape_ok", "guard_only_on_free", "spawn_ok",
            "coverage_ok", "plan_ok", "reachable_ok")
    report = {
        "version": "map_acceptance_v1",
        "scene": spec.get("scene"),
        "map_id": meta.get("map_id"),
        "checked_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "thresholds": policy,
        "thresholds_overridden": sorted(set(meta.get("acceptance_policy") or {})),
        "checks": checks,
        "pass": all(bool(checks.get(k)) for k in keys),
    }
    if write:
        write_json(cand_dir / "acceptance.json", report)
    return report


def _flood(mask, start, ground_mode):
    """8 邻域（地面）/ 6 邻域（三维）泛洪，返回可达自由格数。"""
    h, w = mask.shape[:2]
    seen = np.zeros_like(mask, dtype=bool)
    i0, j0 = start[0], start[1]
    if not (0 <= i0 < h and 0 <= j0 < w) or not mask[i0, j0]:
        return 0
    stack = [(i0, j0)]
    seen[i0, j0] = True
    count = 0
    if ground_mode or mask.ndim == 2:
        while stack:
            i, j = stack.pop()
            count += 1
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    if not di and not dj:
                        continue
                    a, b = i + di, j + dj
                    if 0 <= a < h and 0 <= b < w and mask[a, b] and not seen[a, b]:
                        seen[a, b] = True
                        stack.append((a, b))
    return count


# --------------------------------------------------------------------------- #
# 切换 / 回滚 / 状态
# --------------------------------------------------------------------------- #
def activate(root, scene_name, ref, *, force=False, targets=30):
    root = Path(root)
    spec = scene(root, scene_name)
    cand = resolve_candidate(root, scene_name, ref)
    rep = acceptance(root, cand, spec, targets=targets)
    if not rep["pass"] and not force:
        raise ValueError(
            "候选未通过验收，拒绝切换：" +
            ", ".join(f"{k}={rep['checks'].get(k)}" for k in
                      ("contract_ok", "coverage_ok", "plan_ok", "reachable_ok", "guard_only_on_free"))
            + f"（详情 {cand}/acceptance.json；确要强推用 --force）")
    cur = Path(root) / spec["manifest"]
    prev = cur.with_name(cur.stem + ".prev.json")
    if cur.exists():
        write_bytes_atomic(prev, cur.read_bytes())
    write_bytes_atomic(cur, (cand / "manifest.json").read_bytes())
    return {"scene": scene_name, "active": rep["map_id"], "candidate": str(cand),
            "previous": str(prev) if prev.exists() else None,
            "acceptance_pass": rep["pass"]}


def rollback(root, scene_name, force=False):
    """回滚到上一版。**先校验再写**：回滚到一张没有证明的旧图等于把导航弄挂。"""
    root = Path(root)
    spec = scene(root, scene_name)
    cur = Path(root) / spec["manifest"]
    prev = cur.with_name(cur.stem + ".prev.json")
    if not prev.exists():
        raise ValueError(f"{scene_name} 没有上一版可回滚（{prev.name} 不存在）")
    from . import map_verify
    target = read_json(prev)
    rep = map_verify.verify(root, target, require_guard=True)
    if not rep["ok"] and not force:
        fatal = "；".join(f"{i['field']}: {i['detail']}" for i in rep["issues"]
                         if i["level"] == "fatal")
        raise ValueError("上一版清单自身不满足契约（多半是加净空证明之前的旧图），"
                         f"回滚会让导航起不来：{fatal}（确要回滚用 --force，"
                         "或用 mapctl build 重新生成一张带证明的图）")
    old = cur.read_bytes() if cur.exists() else b"{}"
    write_bytes_atomic(cur, prev.read_bytes())
    write_bytes_atomic(prev, old)
    return {"scene": scene_name, "active": current_id(root, scene_name),
            "contract_ok": rep["ok"]}


def status(root, scene_name):
    root = Path(root)
    spec = scene(root, scene_name)
    cur = Path(root) / spec["manifest"]
    out = {"scene": scene_name, "manifest": str(cur.relative_to(root)) if cur.exists() else None,
           "active": current_id(root, scene_name), "candidates": list_candidates(root, scene_name)}
    if cur.exists():
        meta = read_json(cur)
        from . import map_verify
        v = map_verify.verify(root, meta)
        out["verify"] = {"ok": v["ok"],
                         "fatal": [i for i in v["issues"] if i["level"] == "fatal"],
                         "warn": [i for i in v["issues"] if i["level"] == "warn"],
                         "info": v["info"]}
        out["map_source"] = meta.get("map_source")
        out["world"] = meta.get("world_file", {}).get("file")
    return out
