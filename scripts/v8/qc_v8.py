#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
qc_v8.py -- quality-control audit of the plant v8 dispersion chain

Axis conventions (verified against scripts/export_plume.py):
    npz arrays  conc/occ : shape (nz, nx, ny) = (30, 100, 100), indexed [z, x, y]
    wind CSV             : one row per cell centre, columns Points:0..2, U:0..2
    OccupancyGrid3D.csv  : '#' header, then space-separated ints, order z->x->y

Every check prints [PASS] / [WARN] / [FAIL] with the measured number so that
the report can be rebuilt at any time.
"""
import glob
import os
import re
from collections import Counter

import numpy as np

BASE = os.path.expanduser("~/uav_dog_plume")
CSV = os.path.join(BASE, "cfd", "wind_v8_at_cell_centers.csv")
NPDIR = os.path.join(BASE, "plume_export_v8")
CFG = os.path.join(BASE, "gaden_projects", "plant_100m_v8",
                   "environment_configurations", "config1")

SPEC = {
    "s1": dict(name="S1 H2S", pos=(24.0, 25.0, 0.9), nfil=130, ppm=100,
               sigma=0.30, growth=0.30),
    "s2": dict(name="S2 NH3", pos=(26.0, 93.198, 3.5), nfil=90, ppm=90,
               sigma=0.40, growth=0.30),
    "s3": dict(name="S3 SO2", pos=(62.2, 34.6, 1.6), nfil=70, ppm=100,
               sigma=0.20, growth=0.30),
}
SPECIES = {"s1": ("propanol", 3, 100.0, "室内", False),
           "s2": ("methane", 1, 90.0, "罐顶开敞", True),
           "s3": ("chlorine", 4, 100.0, "车间内", False)}
GZ = {"s1": 0.9, "s2": 4.5, "s3": 1.6}      # GADEN-side z actually written

RESULT = []


def say(tag, item, msg):
    RESULT.append((tag, item, msg))
    print("[%-4s] %-32s %s" % (tag, item, msg))


# --------------------------------------------------------------- A. wind ----
def sec_a():
    print("\n============ A. 风场 CSV（CFD → GADEN 接口）============")
    with open(CSV) as f:
        head = f.readline().strip()
    say("PASS" if head == "Points:0,Points:1,Points:2,U:0,U:1,U:2" else "FAIL",
        "表头顺序", head)

    d = np.loadtxt(CSV, delimiter=",", skiprows=1, dtype=np.float32)
    say("PASS" if d.shape[0] == 300000 else "FAIL", "行数",
        "%d 行（期望 100×100×30 = 300000）" % d.shape[0])
    say("PASS" if np.isfinite(d).all() else "FAIL", "非有限值",
        "%d 个" % int((~np.isfinite(d)).sum()))

    P, U = d[:, :3], d[:, 3:]
    lo, hi = P.min(0), P.max(0)
    say("PASS" if np.allclose(lo, [.5, .5, .5]) and
        np.allclose(hi, [99.5, 99.5, 29.5]) else "FAIL", "覆盖范围",
        "x %.1f…%.1f  y %.1f…%.1f  z %.1f…%.1f"
        % (lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]))

    sp = np.linalg.norm(U, axis=1)
    say("PASS" if sp.mean() < 4.5 else "WARN", "平均风速",
        "%.3f m/s（p50 %.2f, p99 %.2f, max %.2f, 零风 %d 格）"
        % (sp.mean(), np.percentile(sp, 50), np.percentile(sp, 99),
           sp.max(), int((sp < 1e-6).sum())))

    # --- ABL profile: sample the two inlet-adjacent columns, away from wakes
    def column(x, y):
        m = (np.abs(P[:, 0] - x) < .01) & (np.abs(P[:, 1] - y) < .01)
        z, s = P[m, 2], sp[m]
        o = np.argsort(z)
        return z[o], s[o]

    z1, s1 = column(0.5, 50.5)
    z2, s2 = column(50.5, 0.5)
    z = z1
    ss = 0.5 * (s1 + s2)
    u10 = float(ss[np.argmin(np.abs(z - 10.5))])
    ideal = 4.0 * np.log((z + .02) / .02) / np.log((10 + .02) / .02)
    m = z <= 12
    rms = float(np.sqrt(np.mean((ss[m] - ideal[m]) ** 2)))
    say("PASS" if abs(u10 - 4.0) < 0.25 else "WARN", "参考风速 U(10 m)",
        "%.2f m/s（入口 4.00 m/s）" % u10)
    say("PASS" if rms < 0.45 else "WARN", "对数廓线偏差 (z≤12 m)",
        "RMS %.2f m/s；实测 %.2f/%.2f/%.2f @1/5/10 m，理论 %.2f/%.2f/%.2f"
        % (rms, ss[np.argmin(abs(z - 1.5))], ss[np.argmin(abs(z - 5.5))], u10,
           ideal[np.argmin(abs(z - 1.5))], ideal[np.argmin(abs(z - 5.5))],
           ideal[np.argmin(abs(z - 10.5))]))

    # --- direction, outdoors only
    out = ~((P[:, 0] > 9) & (P[:, 0] < 51) & (P[:, 1] > 18) & (P[:, 1] < 52)
            & (P[:, 2] < 8)) \
        & ~((P[:, 0] > 57) & (P[:, 0] < 83) & (P[:, 1] > 29) & (P[:, 1] < 49)
            & (P[:, 2] < 7))
    mv = out & (sp > 0.5)
    ang = np.degrees(np.arctan2(U[mv, 1], U[mv, 0]))
    frac = float(np.mean((ang > 15) & (ang < 75)))
    say("PASS" if frac > 0.80 else "FAIL", "室外流向落在 15°…75°",
        "%.1f%%（均方位角 %.1f°，期望 45°）" % (frac * 100, np.mean(ang)))

    prod = (P[:, 0] > 11) & (P[:, 0] < 49) & (P[:, 1] > 19.5) & \
        (P[:, 1] < 50.5) & (P[:, 2] > .5) & (P[:, 2] < 7)
    pilot = (P[:, 0] > 59) & (P[:, 0] < 81) & (P[:, 1] > 31) & \
        (P[:, 1] < 47) & (P[:, 2] > .5) & (P[:, 2] < 6)
    say("PASS" if 0.05 < sp[prod].mean() < 1.5 else "WARN", "联合车间室内均风速",
        "%.3f m/s（多门洞正对迎风面，应通风良好）" % sp[prod].mean())
    say("PASS" if sp[pilot].mean() < 0.5 else "WARN", "中试车间室内均风速",
        "%.3f m/s（背风尾流，应极低）" % sp[pilot].mean())
    return P, U, sp


# ---------------------------------------------------- B. concentration ------
def sec_b():
    print("\n============ B. 浓度场（npz 快照，轴序 [z,x,y]）============")
    cubes = {}
    for key, (sname, gtype, ref, where, open_air) in SPECIES.items():
        files = sorted(glob.glob(os.path.join(NPDIR, "plume_%s_*.npz" % sname)))
        if not files:
            say("FAIL", key + " 文件", "缺失")
            continue
        arr, occ = [], None
        for f in files:
            dd = np.load(f)
            arr.append(dd["conc"].astype(np.float32))
            occ = dd["occ"].astype(np.int8)
        A = np.stack(arr)
        cubes[key] = (A, occ)
        say("PASS" if np.isfinite(A).all() and (A >= 0).all() else "FAIL",
            key + " 非有限值/负值",
            "%d / %d" % (int((~np.isfinite(A)).sum()), int((A < 0).sum())))
        say("INFO", key + " 形状", "%s，快照 %d，不可用格 %d"
            % (str(A.shape), A.shape[0], int((occ > 0).sum())))

        peaks = A.reshape(A.shape[0], -1).max(1)
        g = peaks[-1] / max(peaks[0], 1e-9) - 1
        say("PASS" if abs(g) < 0.10 else "WARN", key + " 峰值时变",
            "%.0f → %.0f ppm（%+.1f%%，应趋于稳态）"
            % (peaks[0], peaks[-1], g * 100))

        last = A[-1]
        kz, kx, ky = np.unravel_index(int(last.argmax()), last.shape)
        say("PASS" if abs(kx + .5 - SPEC[key]["pos"][0]) <= 1.5 and
            abs(ky + .5 - SPEC[key]["pos"][1]) <= 1.5 else "WARN",
            key + " 峰值与源重合",
            "峰值 (%.1f, %.1f, %.1f)，源 (%.1f, %.1f, %.1f)"
            % (kx + .5, ky + .5, kz + .5,
               SPEC[key]["pos"][0], SPEC[key]["pos"][1], GZ[key]))

        # plume centroid displacement in the source layer
        iz = int(np.floor(GZ[key]))
        sl = last[max(iz - 1, 0):iz + 2].max(0)          # (nx, ny)
        thr = 0.01 * sl.max()
        ix, iy = np.where(sl > thr)
        w = sl[sl > thr]
        sx, sy = SPEC[key]["pos"][0] - .5, SPEC[key]["pos"][1] - .5
        dx = float(np.average(ix, weights=w) - sx)
        dy = float(np.average(iy, weights=w) - sy)
        az = np.degrees(np.arctan2(dy, dx))
        dist = float(np.hypot(dx, dy))
        tag = "INFO" if not open_air else ("PASS" if 15 < az < 75 else "WARN")
        say(tag, key + " 羽流质心偏移",
            "(%+.1f, %+.1f) m → %.0f°，偏离 %.1f m（%s）"
            % (dx, dy, az, dist, where))

        # centreline decay, only meaningful for the free-air source
        ux, uy = np.cos(np.radians(45)), np.sin(np.radians(45))
        rs, cs = [], []
        for r in range(2, 14):
            i, j = int(round(sx + ux * r)), int(round(sy + uy * r))
            if not (0 <= i < sl.shape[0] and 0 <= j < sl.shape[1]):
                break
            v = sl[max(i - 1, 0):i + 2, max(j - 1, 0):j + 2].max()
            if v > 0:
                rs.append(r)
                cs.append(float(v))
        if len(rs) >= 4:
            p = np.polyfit(np.log(rs), np.log(cs), 1)[0]
            tag = "PASS" if (not open_air) or (-2.2 < p < -0.4) else "WARN"
            say(tag, key + " 轴向下风衰减指数",
                "C ∝ r^%.2f（自由空间连续点源 ≈ −1；房内不适用）" % p)
    return cubes


# --------------------------------------------------------- C. occupancy -----
def read_occ():
    p = os.path.join(CFG, "OccupancyGrid3D.csv")
    raw = open(p).read()
    nx, ny, nz = [int(v) for v in re.findall(r"\d+", raw.splitlines()[2])[-3:]]
    data = [l for l in raw.splitlines() if not l.lstrip().startswith("#")]
    a = np.array(re.findall(r"\d+", " ".join(data)), dtype=np.int8)
    if a.size != nx * ny * nz:
        raise SystemExit("occupancy size mismatch: %d vs %d"
                         % (a.size, nx * ny * nz))
    return a.reshape(nz, nx, ny), nx, ny, nz


def sec_c():
    print("\n============ C. 体素化与源点落位 ============")
    occ, nx, ny, nz = read_occ()
    # Environment::CellState: 0 = Free, 1 = Obstacle, 2 = Outlet
    obs = int((occ == 1).sum())
    out = int((occ == 2).sum())
    free = int((occ == 0).sum())
    say("PASS" if free > 200000 else "WARN", "free / obstacle / outlet",
        "%d / %d / %d（自由 %.1f%%），栅格 %d×%d×%d"
        % (free, obs, out, 100. * free / occ.size, nx, ny, nz))

    lv2 = [int((occ[k] == 2).sum()) for k in range(nz)]
    ring = lv2[0]
    say("PASS" if out == ring * (nz - 1) + (nx - 2) * (ny - 2) else "INFO",
        "outlet 构成", "外圈 %d 格/层 + 顶层整面 %d 格 = %d"
        % (ring, (nx - 2) * (ny - 2), out))

    for key, (sname, gtype, ref, where, open_air) in SPECIES.items():
        x, y, z = SPEC[key]["pos"][0], SPEC[key]["pos"][1], GZ[key]
        i, j, k = int(x), int(y), int(z)
        v = int(occ[k, i, j])
        blk = occ[max(k - 1, 0):k + 2, max(i - 1, 0):i + 2,
                  max(j - 1, 0):j + 2]
        say("PASS" if v == 0 else "FAIL", key + " 源点体素",
            "cell(x=%d,y=%d,z=%d)=%s，3×3×3 内 free %d/%d"
            % (i, j, k, {0: "Free", 1: "Obstacle", 2: "Outlet"}.get(v, v),
               int((blk == 0).sum()), blk.size))
    return occ


# ---------------------------------------------------------- D. parameters ---
def sec_d():
    print("\n============ D. 参数与需求逐条对照 ============")
    sims = {"s1": "sim_s1_h2s", "s2": "sim_s2_nh3", "s3": "sim_s3_so2"}
    for key, d in SPEC.items():
        txt = open(os.path.join(CFG, "simulations", sims[key], "sim.yaml")).read()

        def g(k):
            m = re.search(r"^\s*%s:\s*([-\d.]+)" % k, txt, re.M)
            return float(m.group(1)) if m else None

        pos = [float(v) for v in
               re.search(r"position:\s*\[([^\]]+)\]", txt).group(1).split(",")]
        nfil, ppm = g("numFilaments_sec"), g("filamentPPMcenter")
        sig, gam = g("filamentInitialSigma"), g("filamentGrowthGamma")
        gt = int(g("gasType"))

        s_ok = abs(sig / 100. - d["sigma"]) < 1e-6
        g_exp = 2 * (d["sigma"] * 100) * (d["growth"] * 100)
        g_ok = abs(gam - g_exp) / g_exp < 0.02
        say("PASS" if s_ok and g_ok else "FAIL", key + " σ₀ / γ",
            "σ₀ %.0f cm = %.2f m，γ %.0f cm²/s（期望 %.0f）"
            % (sig, sig / 100., gam, g_exp))
        say("PASS" if nfil == d["nfil"] and ppm == d["ppm"] else "FAIL",
            key + " 释放率 / 源浓度", "%.0f fil/s，%.0f ppm" % (nfil, ppm))
        xy_ok = abs(pos[0] - d["pos"][0]) < 1e-6 and abs(pos[1] - d["pos"][1]) < 1e-6
        z_ok = abs(pos[2] - GZ[key]) < 1e-6
        say("PASS" if xy_ok and z_ok else ("WARN" if xy_ok else "FAIL"),
            key + " 坐标", "(%s) 请求 (%s)%s"
            % (", ".join("%.3f" % v for v in pos),
               ", ".join("%.3f" % v for v in d["pos"]),
               "" if z_ok else "  ← z 抬到首个 free 格心"))
        say("PASS" if gt == SPECIES[key][1] else "FAIL", key + " gasType",
            "%d = %s" % (gt, SPECIES[key][0]))

    t = [SPECIES[k][1] for k in SPECIES]
    say("PASS" if len(set(t)) == 3 else "FAIL", "gasType 互异（防聚合串味）",
        str(t))


# -------------------------------------------------------- E. playback -------
def sec_e():
    print("\n============ E. 播放与快照一致性 ============")
    sims = {"s1": "sim_s1_h2s", "s2": "sim_s2_nh3", "s3": "sim_s3_so2"}
    cnt = {}
    for key, s in sims.items():
        d = os.path.join(CFG, "simulations", s, "result")
        idx = [int(f.split("_")[1]) for f in os.listdir(d)
               if f.startswith("iteration_")]
        cnt[key] = (min(idx), max(idx), len(idx))
    say("PASS" if len({v[1] for v in cnt.values()}) == 1 else "FAIL",
        "三源快照区间一致",
        "; ".join("%s %d…%d (%d)" % (k, v[0], v[1], v[2])
                  for k, v in cnt.items()))

    st = open(os.path.join(CFG, "simulations", "sim_s1_h2s", "sim.yaml")).read()
    dt = float(re.search(r"^\s*deltaTime:\s*([\d.]+)", st, re.M).group(1))
    sd = float(re.search(r"saveDeltaTime:\s*([\d.]+)", st).group(1))
    ni = int(re.search(r"expectedNumIterations:\s*(\d+)", st).group(1))
    n = list(cnt.values())[0][2]
    dur, tgt = (n - 1) * sd, ni * dt
    say("PASS" if abs(dur - tgt) / tgt < 0.005 else "WARN", "实际仿真时长",
        "%.0f s（%d 帧 × %g s）/ 设定 %.0f s，差 %+.1f%%"
        % (dur, n, sd, tgt, (dur - tgt) / tgt * 100))

    txt = open(os.path.join(CFG, "scenes", "scene1.yaml")).read()
    fr = int(re.search(r"playback_loop:.*?from:\s*(\d+)", txt, re.S).group(1))
    to = int(re.search(r"playback_loop:.*?to:\s*(\d+)", txt, re.S).group(1))
    lo, hi = list(cnt.values())[0][0], list(cnt.values())[0][1]
    say("PASS" if lo <= fr <= to <= hi else "FAIL", "scene1 循环区间",
        "from %d to %d（快照 %d…%d，共 %d 帧）"
        % (fr, to, lo, hi, to - fr + 1))

    cols = re.findall(r"gas_color:\s*\[([^\]]+)\]", txt)
    want = [[1., .15, .15], [.15, .4, 1.], [.15, .8, .3]]
    ok = len(cols) == 3 and all(
        all(abs(float(v) - w) < 1e-6 for v, w in zip(c.split(","), ww))
        for c, ww in zip(cols, want))
    say("PASS" if ok else "FAIL", "红/蓝/绿 颜色映射",
        " | ".join(c.strip() for c in cols))


# ------------------------------------------------ F. physical plausibility --
def sec_f(cubes):
    print("\n============ F. 物理合理性 ============")
    for key, (A, occ) in cubes.items():
        last = A[-1]
        nom = SPEC[key]["ppm"]
        say("PASS" if last.max() / nom < 100 else "WARN", key + " 峰值 / 源强",
            "%.0f / %.0f ppm = %.1f×（丝状体叠加，>1 正常）"
            % (last.max(), nom, last.max() / nom))
        tot = A.reshape(A.shape[0], -1).sum(1)
        cv = float(np.std(tot[1:]) / max(np.mean(tot[1:]), 1e-9))
        say("PASS" if cv < 0.35 else "WARN", key + " 总浓度波动 CV",
            "%.2f（>0.35 提示丝状体数不足、场偏噪声）" % cv)


if __name__ == "__main__":
    sec_a()
    c = sec_b()
    sec_c()
    sec_d()
    sec_e()
    sec_f(c)
    print("\n================ 汇总 ================")
    n = Counter(t for t, _, _ in RESULT)
    print("  PASS %d   WARN %d   FAIL %d   INFO %d"
          % (n["PASS"], n["WARN"], n["FAIL"], n["INFO"]))
    for tag in ("FAIL", "WARN"):
        for t, item, msg in RESULT:
            if t == tag:
                print("  [%s] %-30s %s" % (t, item, msg))
