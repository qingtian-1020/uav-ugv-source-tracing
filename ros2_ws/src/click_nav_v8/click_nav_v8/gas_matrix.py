#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""gas_matrix.py -- 气体场「该不同的必须不同、该相同的必须逐位相同」的校验器。

用户要求区分四件事，这里把它们变成四条可执行断言：

  A. 不同地图        v8 与 v4 在同一组源坐标下，场必须不同
  B. 同一张地图      同一 scenario 跑两遍，场必须逐位相同（可复现）
  C. 不同气体源设置  同图换源，场必须不同；单源场景里其余物种必须严格为 0
  D. 同一个气体源设置 同图同源、换引擎（GADEN vs 解析）不算"同设置"，
                     指纹不同 => 允许不同（这条用于说明边界，不做相等断言）

用法
    ros2 run click_nav_v8 gas_matrix --root <share>
    ros2 run click_nav_v8 gas_matrix --root <share> --json

注意：GADEN 场景只能给出「源坐标 + 引擎名」，真值要从 gaden_player 服务取，
所以这里对 gaden 场景只做「配置指纹」校验，不做数值比对（会明确标注 SKIP）。
"""
from __future__ import annotations

import argparse
import json
import os

import numpy as np

from click_nav_v8 import gas_registry


def probe_points(name=""):
    """探针必须选在源的**下风向**，否则 s_down<=0 直接返回 0，什么也测不出来。

    两套坐标：
      common  两张图的公共合法区 x[0,50] y[0,40]，只用于「跨图同源」对比；
              放在 v8 H2S 源 (24,25) 的下风向。
      v4      v4 三个源各自的下风向；其中 NH3 那条要穿过联合车间，
              正好用来验证遮挡是否真的生效（关掉遮挡应当明显变亮）。
    """
    common = np.array([
        [34.0, 35.0, 1.0],
        [30.0, 31.0, 3.0],
        [38.0, 39.0, 1.0],
        [46.0, 33.0, 1.0],
        [28.0, 29.0, 2.0],
    ], dtype=float)
    v4 = np.array([
        [30.0, -6.0, 1.0],      # H2S (22,-14) 下风向
        [38.0, 2.0, 1.0],       # 同上，更远
        [-20.0, 8.0, 1.0],      # NH3 (-28,0) 下风向，紧贴联合车间南墙
        [-12.0, 14.0, 1.0],     # NH3 下风向，穿过/绕过车间
        [-27.0, -28.0, 1.0],    # SO2 (-35,-36) 下风向
        [-19.0, -20.0, 1.0],    # 同上，更远
    ], dtype=float)
    if name.startswith("v4"):
        return v4
    if name.startswith("v8"):
        return np.array([
            [34.0, 35.0, 1.0], [34.0, 35.0, 3.0], [30.0, 31.0, 1.0],
            [72.0, 44.0, 1.0], [70.0, 40.0, 3.0],
            [30.0, 40.0, 1.0], [40.0, 50.0, 2.0],
        ], dtype=float)
    return common


def field_for(root, scn, pts, species=("H2S", "NH3", "SO2")):
    """用当前代码路径算一个 scenario 的浓度（GADEN 场景返回 None）。

    直接复用 sensor_suite.SyntheticPlume，不另写一份公式 ——
    校验器要是自己实现一遍，就和被测对象一起错了。
    """
    if scn.get("engine") == "gaden":
        return None
    from click_nav_v8 import sensor_suite as ss
    ss.SOURCES = gas_registry.sources_tuples(scn)
    ss.WIND_UV = tuple(float(v) for v in scn.get("wind_uv") or gas_registry.DEFAULT_WIND)
    if scn.get("occlusion"):
        meta = os.path.join(root, scn.get("map_meta", ""))
        ss.MAP_OCCLUDER = gas_registry.MapOccluder(root, meta)
    else:
        ss.MAP_OCCLUDER = None
    plume = ss.SyntheticPlume(species)
    return np.array([plume.ppm(p) for p in pts], dtype=float)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=os.environ.get("CLICK_NAV_ROOT", ""),
                    help="包 share 目录（含 config/ 与 maps/）")
    ap.add_argument("--json", action="store_true", help="输出 JSON 便于喂给别的脚本")
    args, _ = ap.parse_known_args(argv)
    root = args.root
    if not root or not os.path.isdir(root):
        raise SystemExit(f"--root 无效：{root!r}")

    common = probe_points("common")
    table = gas_registry.load_scenarios(root)["scenarios"]
    names = list(table.keys())

    results = {}
    for n in names:
        scn = gas_registry.resolve(root, n)
        pts_n = probe_points(n)
        f = field_for(root, scn, pts_n)
        results[n] = {
            "fingerprint": scn["fingerprint"],
            "map": scn.get("map"),
            "engine": scn.get("engine"),
            "occlusion": bool(scn.get("occlusion")),
            "n_sources": len(scn.get("sources") or []),
            "probes": pts_n.tolist(),
            "field": None if f is None else [[round(float(v), 6) for v in row] for row in f],
            "max_ppm": None if f is None else round(float(f.max()), 4),
        }

    checks = []

    def add(name, ok, detail):
        checks.append({"check": name, "ok": bool(ok), "detail": detail})

    # B. 同图同源必须复现：重算一次 v4_gauss_3src
    scn = gas_registry.resolve(root, "v4_gauss_3src")
    pv4 = probe_points("v4_gauss_3src")
    a = field_for(root, scn, pv4)
    b = field_for(root, gas_registry.resolve(root, "v4_gauss_3src"), pv4)
    same = np.array_equal(a, b)
    add("B 同图同源可复现", same,
        "两次独立构造的场逐位相同" if same else "两次结果不一致（存在未固定随机源）")

    # C1. 同图换源必须不同
    c = results["v4_gauss_3src"]["field"]
    d = results["v4_gauss_1src_h2s"]["field"]
    diff = c is not None and d is not None and not np.allclose(np.array(c), np.array(d))
    add("C1 同图不同源 -> 场不同", diff,
        f"3源 max={results['v4_gauss_3src']['max_ppm']} ppm / "
        f"1源 max={results['v4_gauss_1src_h2s']['max_ppm']} ppm")

    # C2. 单源场景里其余物种必须严格 0
    if d is not None:
        arr = np.array(d)
        rest = float(np.abs(arr[:, 1:]).max())
        add("C2 单源场景其余通道严格为 0", rest == 0.0, f"|NH3,SO2|max={rest:g}")

    # C3. 无源场景必须全 0
    e = results["v4_gauss_none"]["field"]
    zero = e is not None and float(np.abs(np.array(e)).max()) == 0.0
    add("C3 无源场景全 0", zero,
        f"max={results['v4_gauss_none']['max_ppm']}")

    # A. 不同地图 + 同一组源坐标，场必须不同（公共探针区）
    s8 = gas_registry.resolve(root, "v8_gauss_3src")
    s4 = gas_registry.resolve(root, "v4_gauss_v8coords")
    f8 = field_for(root, s8, common)
    f4 = field_for(root, s4, common)
    if f8 is not None and f4 is not None:
        differ = not np.allclose(f8, f4)
        dmax = float(np.abs(f8 - f4).max())
        # 逐探针的相对差：只看 max 会被量化巧合骗到（两条射线挡了同样多格）
        denom = np.maximum(np.abs(f8), 1e-9)
        rel = float((np.abs(f8 - f4) / denom).max())
        add("A 不同地图 + 同源坐标 -> 场不同", differ,
            f"全场最大差 {dmax:.4f} ppm / 逐点最大相对差 {rel*100:.1f}%；"
            f"v8 总浓度 {float(np.abs(f8).sum()):.1f} vs v4 {float(np.abs(f4).sum()):.1f}")
        # 附加：遮挡是否真的起了作用（关掉遮挡后同一张图应退化）
        s4n = dict(s4); s4n["occlusion"] = False
        f4n = field_for(root, s4n, common)
        occ_matters = f4n is not None and not np.allclose(f4, f4n)
        ratio = (float(np.abs(f4).sum() / max(1e-12, np.abs(f4n).sum()))
                 if f4n is not None else float("nan"))
        add("A2 遮挡对场有实质影响", occ_matters,
            f"开/关遮挡总浓度比 = {ratio:.3f}")

    # D. 指纹唯一性
    fps = {n: results[n]["fingerprint"] for n in names}
    add("D scenario 指纹两两不同", len(set(fps.values())) == len(fps),
        ", ".join(f"{n}={v}" for n, v in fps.items()))

    out = {"root": root, "scenarios": results, "checks": checks}
    if args.json:
        print(json.dumps(out, ensure_ascii=False, indent=2))
        return 0 if all(c["ok"] for c in checks) else 1

    print("=" * 78)
    print("气体场矩阵：scenario x 探针")
    print("=" * 78)
    hdr = f"{'scenario':<24}{'map':<22}{'engine':<10}{'src':>4}{'fp':>10}{'max ppm':>10}"
    print(hdr)
    print("-" * len(hdr))
    for n in names:
        r = results[n]
        mx = "SKIP" if r["max_ppm"] is None else f"{r['max_ppm']:.3f}"
        print(f"{n:<24}{str(r['map'])[:20]:<22}{str(r['engine']):<10}"
              f"{r['n_sources']:>4}{r['fingerprint']:>10}{mx:>10}")
    print()
    print("探针点（x, y, z）与各路浓度 ppm：")
    for n in names:
        f = results[n]["field"]
        print(f"\n[{n}]  probes={len(results[n]['probes'])}")
        if f is None:
            print("  (gaden 场景真值需从 /odor_value 服务取，此处跳过数值比对)")
            continue
        for p, row in zip(results[n]["probes"], f):
            print(f"  ({p[0]:>6.1f},{p[1]:>6.1f},{p[2]:>4.1f})  "
                  + "  ".join(f"{v:>10.4f}" for v in row))
    print()
    print("=" * 78)
    ok_all = True
    for c in checks:
        flag = "PASS" if c["ok"] else "FAIL"
        ok_all &= c["ok"]
        print(f"[{flag}] {c['check']}\n       {c['detail']}")
    print("=" * 78)
    print("结论：" + ("全部通过" if ok_all else "存在未通过项"))
    return 0 if ok_all else 1


if __name__ == "__main__":
    raise SystemExit(main())
