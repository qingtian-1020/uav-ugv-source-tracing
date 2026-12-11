#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""mapctl.py -- 地图资产生命周期命令行（build / adopt / verify / use / rollback / list / status）。

    # 从几何重建一张候选（任意 world 都行，--auto-frame 自动反推栅格范围）
    python3 -m click_nav_v8.mapctl build --scene v8
    python3 -m click_nav_v8.mapctl build --scene v8 \
        --world worlds/chemical_plant_v8.world --geometry worlds/v8_geometry.json --auto-frame
    # 换别的 world 也照此写；仓里只保留 v4 / v8 两套几何，
    # 其它版本号（v5/v9/v10/v11…）是开发期迭代，未入库，照着写会报文件不存在。

    # 上游搬来的二进制图（不能重算，只能补证明）
    python3 -m click_nav_v8.mapctl adopt --scene v4 \
        --known maps/v4_known_0p3.bin --ground maps/v4_ground_0p3.bin

    # 验收（只验不切）
    python3 -m click_nav_v8.mapctl verify --scene v8 --map latest
    # 验收通过才切换；不通过拒绝写默认清单
    python3 -m click_nav_v8.mapctl use --scene v8 --map latest
    python3 -m click_nav_v8.mapctl rollback --scene v8
    python3 -m click_nav_v8.mapctl status --scene v8
"""
import argparse
import hashlib
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

from . import map_build, map_connect, map_guard, map_registry, map_verify, world_prims


def _pkg_root(explicit=""):
    if explicit:
        return Path(explicit).resolve()
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / "config").is_dir() and (parent / "click_nav_v8").is_dir():
            return parent
    return here.parents[1]


def _repo_root(pkg_root):
    """包根往上找到含 worlds/ 的那一级（本项目 = ~/uav_dog_plume）。"""
    pkg_root = Path(pkg_root).resolve()
    for base in [pkg_root] + list(pkg_root.parents):
        if (base / "worlds").is_dir():
            return base
    return pkg_root


def _rel_to(root, path):
    """清单里的外部资产（world / geometry）一律存成"相对仓库根"。

    这样从源码包根和从 install/share 都能靠 map_verify.resolve_asset
    逐级向上找到，既不用攒绝对路径，也不怕 install 目录换个位置。
    """
    path = Path(path).resolve()
    return os.path.relpath(path, Path(root).resolve())


def _parse_vec(text, n):
    vals = [float(v) for v in str(text).replace(" ", "").split(",") if v != ""]
    if len(vals) != n:
        raise ValueError(f"需要 {n} 个分量，收到 {len(vals)}：{text}")
    return vals


def _policy(args):
    """把 --allow-unknown / --policy-note 变成清单里的 acceptance_policy。"""
    pol = {}
    if getattr(args, "allow_unknown", None) is not None:
        pol["unknown_in_fence_max"] = float(args.allow_unknown)
    if getattr(args, "policy_note", ""):
        pol["note"] = args.policy_note
    return pol


def _profiles(root, spec, platforms=None):
    d = map_registry.read_json(Path(root) / (platforms or spec["platforms"]))
    plats = d["platforms"]
    dog = plats.get("b2", {}).get("profile", {})
    uav = plats.get("uav1", {}).get("profile", {})
    return dog, uav


def _emit(root, spec, *, states, ground, prims, geometry, world, name, cell,
          origin, shape, fence, depth, map_source, imported_from=None, sources=None,
          extra=None, acceptance_policy=None, connectivity=True, seed=None):
    root = Path(root)
    t0 = time.time()
    dog, uav = _profiles(root, spec)
    dog_r = float(dog.get("physical_radius", 0.35))
    uav_r = float(uav.get("physical_radius", 0.65))
    nz = int(shape[2])
    lo = max(0, int(uav.get("z_floor_index", 4)))
    hi = min(nz, int(uav.get("z_ceiling_index", nz)))
    if hi <= lo:
        lo, hi = 0, nz

    # ---- 连通性过滤（必须在 build_guard 之前）----
    # 空壳建筑内部"没碰撞体 => 标 free"，但机器人的规划半径过不去。
    # 这里以 spawn 为种子在"膨胀后可通行"的自由空间上泛洪，把泛洪之外的
    # free 改成 unknown；随之 blocked = inflate(states != 1) 会自动封住它们，
    # 而 GridMap 一行不用改。v4（adopt）与 v8（build）走的是同一条路径。
    conn = None
    seed_xyz = None
    if connectivity:
        if seed:
            seed_xyz = seed
        elif spec.get("spawn"):
            seed_xyz = spec["spawn"]
        else:
            raise ValueError(
                f"场景 {spec.get('scene')} 没有 spawn，无法做连通性过滤："
                "在 map_registry.json 里补 spawn，或传 --seed x,y,z / --no-connectivity")
        # 狗的 profile 用的是 planning radius（0.65），无人机也用 planning radius：
        # 判"走不到"必须按真正规划的半径，不能用物理半径。
        states, ground, conn = map_connect.apply_to_map(
            states, ground, spawn=seed_xyz, origin=origin, cell=cell,
            dog_radius=float(dog.get("radius", 0.65)),
            uav_radius=float(uav.get("radius", 0.95)),
            uav_layers=(lo, hi),
            vertical_radius=dog.get("vertical_radius"),
            min_keep_ratio=0.5)

    print(f"[mapctl] 净空证明  depth={depth} dog_r={dog_r} uav_r={uav_r} layers=[{lo},{hi})")
    built = map_guard.build_guard(states, ground, prims, cell, origin,
                                  (int(shape[0]), int(shape[1]), nz),
                                  tuple(spec["ground_band"]), dog_r, uav_r, (lo, hi),
                                  depth=depth)

    sha_states = hashlib.sha256(states.tobytes()).hexdigest()
    map_id = f"{name}_{map_source}_{sha_states[:12]}"
    cdir = map_registry.candidates_root(root, spec["scene"]) / map_id
    cdir.mkdir(parents=True, exist_ok=True)

    known_rel = f"{map_registry.CAND_ROOT}/{spec['scene']}/{map_id}/known.bin"
    ground_rel = f"{map_registry.CAND_ROOT}/{spec['scene']}/{map_id}/ground.bin"
    guard_rel = f"{map_registry.CAND_ROOT}/{spec['scene']}/{map_id}/safety_guard.npz"
    (root / known_rel).write_bytes(states.tobytes())
    (root / ground_rel).write_bytes(ground.tobytes())

    world_path = map_verify.resolve_asset(root, world) if world else None
    geo_path = map_verify.resolve_asset(root, geometry) if geometry else None
    world_sha = map_verify.sha_file(world_path) if world_path and world_path.exists() else None
    geo_sha = map_verify.sha_file(geo_path) if geo_path and geo_path.exists() else None

    guard_doc = map_guard.save_guard(
        root / guard_rel, built,
        {"depth": depth, "dog_radius": dog_r, "uav_radius": uav_r,
         "ground_band": list(spec["ground_band"]),
         "world_sha256": world_sha, "geometry_sha256": geo_sha,
         "prims_digest": map_guard.prims_digest(prims)})
    guard_sha = map_verify.sha_file(root / guard_rel)

    meta = {
        "map_id": map_id,
        "version": f"{spec['scene']}_static_{sha_states[:12]}",
        "map_source": map_source,
        "scene": spec["scene"],
        "generator": ("click_nav_v8/mapctl.py build" if map_source == "gazebo_collision"
                      else "click_nav_v8/mapctl.py adopt"),
        "created": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "cell_m": float(cell),
        "origin": [float(v) for v in origin],
        "shape": [int(v) for v in shape],
        "frame": "map",
        "world": (spec.get("world_name") or Path(world).stem if world else spec["scene"]),
        "fence": [float(v) for v in fence] if fence else None,
        "spawn": [float(v) for v in spec["spawn"]] if spec.get("spawn") else None,
        "ground_band_m": list(spec["ground_band"]),
        "n_prims": len(prims),
        "known_grid": {"file": known_rel, "sha256": sha_states, "bytes": int(states.nbytes)},
        "ground_grid": {"file": ground_rel,
                        "sha256": hashlib.sha256(ground.tobytes()).hexdigest(),
                        "bytes": int(ground.nbytes)},
        "safety_guard": {"file": guard_rel, "sha256": guard_sha,
                         "depth": depth, "dog_radius_m": dog_r, "uav_radius_m": uav_r},
    }
    repo = _repo_root(root)
    if geo_path is not None and geo_path.exists():
        meta["source_geometry"] = _rel_to(repo, geo_path)
        meta["source_sha256"] = geo_sha
        meta["prims_digest"] = map_guard.prims_digest(prims)
    if world_path is not None and world_path.exists():
        meta["world_file"] = {"file": _rel_to(repo, world_path), "sha256": world_sha}
    if imported_from:
        meta["imported_from"] = imported_from
    if sources:
        meta["sources"] = sources
    if extra:
        for key, val in extra.items():
            meta.setdefault(key, val)
    if acceptance_policy:
        meta["acceptance_policy"] = acceptance_policy
    if conn:
        # 连通性过滤的账要留在资产上：改了多少格、种子在哪、留了几块坑。
        # 下次有人问"这张图为什么建筑内部是 unknown"，看这个字段就够。
        meta["connectivity"] = {"method": "erode(radius) -> flood(spawn) -> dilate(radius)",
                                "seed": [float(v) for v in (seed_xyz or [])],
                                "dog_radius_m": float(dog.get("radius", 0.65)),
                                "uav_radius_m": float(uav.get("radius", 0.95)),
                                "results": conn}

    map_registry.write_json(cdir / "manifest.json", meta)
    print(f"[mapctl] {map_id}  ({time.time() - t0:.1f}s)  -> {cdir}")
    for k, v in guard_doc["results"].items():
        print(f"  guard[{k:5}] cells={v['cells']:>9} dangerous={v['dangerous']:>7} "
              f"unproven={v['unproven']:>6} proved={v['proved']:>9}")
    return cdir, meta


# --------------------------------------------------------------------------- #
# 子命令
# --------------------------------------------------------------------------- #
def cmd_build(args):
    root = _pkg_root(args.root)
    spec = map_registry.scene(root, args.scene)
    geometry = args.geometry or spec.get("geometry")
    if args.from_world:
        # 「和上游一样的建图方式」：唯一输入是 world 文件本身，几何不手工维护。
        world_rel = args.world or spec.get("world")
        if not world_rel:
            raise ValueError("--from-world 需要 --world，或注册表里给出 world")
        world_path = map_verify.resolve_asset(root, world_rel)
        geometry = geometry or f"worlds/{spec['scene']}_geometry.json"
        out_path = map_verify.resolve_asset(root, geometry)
        _, stats = world_prims.to_geometry(world_path, out_path)
        print(f"[mapctl] 几何来自 {Path(world_path).name}：models={stats['n_models']} "
              f"collisions={stats['n_collision']} shapes={stats['shapes']} "
              f"rotated={stats['rotated_boxes']}")
    if not geometry:
        raise ValueError("没有几何文件：传 --geometry / --from-world 或写进注册表")
    geo_path = map_verify.resolve_asset(root, geometry)
    prims, info = map_guard.load_prims(geo_path)
    cell = float(args.cell or spec["cell_m"])

    fence = _parse_vec(args.fence, 4) if args.fence else spec.get("fence")
    origin = _parse_vec(args.origin, 3) if args.origin else None
    shape = [int(float(v)) for v in args.shape.split(",")] if args.shape else None
    if not origin:
        origin = spec.get("origin")
    if not shape:
        shape = spec.get("shape")
    if args.auto_frame or origin is None or shape is None:
        a_origin, a_shape, a_fence = map_build.auto_frame(prims, cell, pad=args.pad)
        origin = origin or a_origin
        shape = shape or a_shape
        fence = fence or a_fence
    if not fence:
        raise ValueError("没有厂区范围：传 --fence 或写进注册表")

    print(f"[mapctl] {args.scene}: prims={len(prims)} cell={cell} origin={origin} "
          f"shape={shape} fence={fence}")
    states, ground, rep = map_build.build_arrays(prims, origin, shape, cell, fence,
                                                 tuple(spec["ground_band"]))
    print(f"[mapctl] rasterize: fallback={rep.get('fallback', 0)} "
          f"free={int((states == 1).sum())} occ={int((states == 2).sum())} "
          f"unknown={int((states == 0).sum())}")
    return _emit(root, spec, states=states, ground=ground, prims=prims,
                 geometry=str(geo_path), world=args.world or spec.get("world"),
                 name=args.name or args.scene, cell=cell, origin=origin, shape=shape,
                 fence=fence, depth=args.depth, map_source="gazebo_collision",
                 connectivity=not args.no_connectivity,
                 seed=_parse_vec(args.seed, 3) if args.seed else None,
                 extra={"geometry_source": "world" if args.from_world else "geometry_json",
                        "geometry_prims": info.get("n_prims")})


def cmd_adopt(args):
    root = _pkg_root(args.root)
    spec = map_registry.scene(root, args.scene)
    cell = float(args.cell or spec["cell_m"])
    known = map_verify.resolve_asset(root, args.known)
    ground_p = map_verify.resolve_asset(root, args.ground)
    raw = known.read_bytes()
    shape_txt = args.shape or ",".join(str(int(v)) for v in spec["shape"])
    origin_txt = args.origin or ",".join(str(float(v)) for v in spec["origin"])
    nx, ny, nz = [int(v) for v in shape_txt.split(",")]
    if len(raw) != nx * ny * nz:
        raise ValueError(f"known 长度 {len(raw)} != {nx * ny * nz}")
    states = np.frombuffer(raw, np.uint8).reshape(nx, ny, nz)
    graw = ground_p.read_bytes()
    ground = np.frombuffer(graw, np.uint8).reshape(nx, ny)
    origin = _parse_vec(origin_txt, 3)
    geometry = args.geometry or spec.get("geometry")
    prims, _ = map_guard.load_prims(map_verify.resolve_asset(root, geometry))
    fence = _parse_vec(args.fence, 4) if args.fence else spec.get("fence")
    print(f"[mapctl] adopt {args.scene}: {nx}x{ny}x{nz} cell={cell} prims={len(prims)}")
    # 保留原清单里的溯源字段（上游 OctoMap 指针等），不要因为换了载体就丢掉证据
    extra = {}
    cur = root / spec["manifest"]
    if cur.exists():
        try:
            old = map_registry.read_json(cur)
        except ValueError:
            old = {}
        for key in ("upstream_octomap", "source_note"):
            if key in old:
                extra[key] = old[key]
    return _emit(root, spec, states=states, ground=ground, prims=prims,
                 geometry=geometry, world=args.world or spec.get("world"),
                 name=args.name or args.scene, cell=cell, origin=origin,
                 shape=[nx, ny, nz], fence=fence, depth=args.depth,
                 map_source="imported_binary", imported_from=args.imported_from,
                 connectivity=not args.no_connectivity,
                 seed=_parse_vec(args.seed, 3) if args.seed else None,
                 extra=extra, acceptance_policy=_policy(args))


def cmd_verify(args):
    root = _pkg_root(args.root)
    spec = map_registry.scene(root, args.scene)
    cand = map_registry.resolve_candidate(root, args.scene, args.map)
    rep = map_registry.acceptance(root, cand, spec, targets=args.targets,
                                  write=not args.no_write)
    print(json.dumps(rep, indent=2, ensure_ascii=False))
    return rep


def cmd_use(args):
    root = _pkg_root(args.root)
    out = map_registry.activate(root, args.scene, args.map, force=args.force,
                               targets=args.targets)
    print(json.dumps(out, indent=2, ensure_ascii=False))
    return out


def cmd_rollback(args):
    root = _pkg_root(args.root)
    print(json.dumps(map_registry.rollback(root, args.scene, force=args.force),
                     indent=2, ensure_ascii=False))


def cmd_list(args):
    root = _pkg_root(args.root)
    cur = map_registry.current_id(root, args.scene)
    cands = map_registry.list_candidates(root, args.scene)
    for c in cands:
        c["active"] = (c["map_id"] == cur)
    print(json.dumps({"scene": args.scene, "active": cur, "candidates": cands},
                     indent=2, ensure_ascii=False))


def cmd_status(args):
    root = _pkg_root(args.root)
    print(json.dumps(map_registry.status(root, args.scene), indent=2, ensure_ascii=False))


def main(argv=None):
    ap = argparse.ArgumentParser(prog="mapctl", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default="", help="包根（默认自动探测）")
    sub = ap.add_subparsers(dest="cmd", required=True)

    b = sub.add_parser("build", help="从几何重建候选地图")
    b.add_argument("--scene", required=True)
    b.add_argument("--world", default="")
    b.add_argument("--geometry", default="")
    b.add_argument("--from-world", action="store_true",
                   help="直接从 .world 提取碰撞几何（对齐上游 navigation_map.py build），"
                        "并把结果回写到注册表里的 geometry 路径")
    b.add_argument("--cell", type=float, default=None)
    b.add_argument("--origin", default="")
    b.add_argument("--shape", default="")
    b.add_argument("--fence", default="")
    b.add_argument("--auto-frame", action="store_true")
    b.add_argument("--pad", type=float, default=1.0)
    b.add_argument("--depth", type=int, default=3)
    b.add_argument("--name", default="")
    b.add_argument("--allow-unknown", type=float, default=None,
                   help="覆盖验收里的厂区 unknown 上限（默认 0.05）")
    b.add_argument("--policy-note", default="", help="为什么放宽阈值，写进清单")
    b.add_argument("--no-connectivity", action="store_true",
                   help="跳过「不可达 free 改 unknown」这一步（仅供对照，别用于交付）")
    b.add_argument("--seed", default="",
                   help="连通性泛洪的种子 x,y,z（默认取注册表里的 spawn）")
    b.set_defaults(func=cmd_build)

    a = sub.add_parser("adopt", help="给已有的二进制图补净空证明")
    a.add_argument("--scene", required=True)
    a.add_argument("--known", required=True)
    a.add_argument("--ground", required=True)
    a.add_argument("--geometry", default="")
    a.add_argument("--world", default="")
    a.add_argument("--cell", type=float, default=None)
    a.add_argument("--origin", default="")
    a.add_argument("--shape", default="")
    a.add_argument("--fence", default="")
    a.add_argument("--depth", type=int, default=3)
    a.add_argument("--name", default="")
    a.add_argument("--imported-from", default="")
    a.add_argument("--allow-unknown", type=float, default=None,
                   help="导入图的厂区 unknown 上限（上游 static11 有未扫角落）")
    a.add_argument("--policy-note", default="", help="为什么放宽阈值，写进清单")
    a.add_argument("--no-connectivity", action="store_true",
                   help="跳过「不可达 free 改 unknown」这一步（仅供对照）")
    a.add_argument("--seed", default="", help="连通性泛洪的种子 x,y,z（默认 spawn）")
    a.set_defaults(func=cmd_adopt)

    v = sub.add_parser("verify", help="跑验收（只验不切）")
    v.add_argument("--scene", required=True)
    v.add_argument("--map", default="latest")
    v.add_argument("--targets", type=int, default=30)
    v.add_argument("--no-write", action="store_true")
    v.set_defaults(func=cmd_verify)

    u = sub.add_parser("use", help="验收通过后切换默认清单")
    u.add_argument("--scene", required=True)
    u.add_argument("--map", default="latest")
    u.add_argument("--targets", type=int, default=30)
    u.add_argument("--force", action="store_true")
    u.set_defaults(func=cmd_use)

    r = sub.add_parser("rollback", help="回滚到上一版（先校验再写）")
    r.add_argument("--scene", required=True)
    r.add_argument("--force", action="store_true")
    r.set_defaults(func=cmd_rollback)

    li = sub.add_parser("list", help="列出候选")
    li.add_argument("--scene", required=True)
    li.set_defaults(func=cmd_list)

    st = sub.add_parser("status", help="当前生效图 + 契约校验结果")
    st.add_argument("--scene", required=True)
    st.set_defaults(func=cmd_status)

    args = ap.parse_args(argv)
    try:
        args.func(args)
    except (ValueError, OSError, KeyError, RuntimeError) as exc:
        print(f"mapctl failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
