#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_sensor_ab.py -- 传感器真实性的 A/B 对照（四组 × 三物种）。

四组对照
    G0 IDEAL      ideal 档 + 真 pose          现状基线（传感器理想）
    G1 NAIVE      ec 档  + 真 pose            有噪有滞后，但不补偿
    G2 COMP       ec 档  + pose_eff           有噪有滞后，用等效采样点补偿
    G3 NOISEONLY  tau=0  + 真 pose            只有噪声，分离噪声与滞后各自的贡献

判读
    G1 - G0 = 噪声 + 滞后的总代价
    G3 - G0 = 纯噪声的代价
    G1 - G3 = 滞后的代价
    G1 - G2 = 补偿的收益

数据来源
    优先读 gas_track_recorder 录的真值轨迹 CSV：
        ros2 run plume_bringup gas_track_recorder --ros-args -p robot:=uav
    没有 CSV 时可用 --demo 生成合成轨迹，**仅用于管线自检，结论不可引用**。

用法
    python3 scripts/uav_v8/test_sensor_ab.py --csv plume_export_v8/track_uav.csv
    python3 scripts/uav_v8/test_sensor_ab.py --demo --species H2S
"""

import argparse
import csv
import math
import os

import numpy as np
import rclpy
from rclpy.parameter import Parameter

from plume_bringup.sensor_model import (GasSensorModel, ST_SATURATED,
                                        make_species_config)
from plume_bringup.ste_estimator import SteEstimator

TRUTH = {
    "H2S": (24.5, 25.5, 0.9),
    "NH3": (26.5, 93.5, 4.5),
    "SO2": (62.5, 34.5, 1.6),
}
# 均匀先验 x in [2,98] 的等效 1D 标准差：96/sqrt(12) = 27.7 m
PRIOR_SIGMA = 96.0 / math.sqrt(12.0)
EPS_LOG = 0.05


# ----------------------------------------------------------------------
def read_track(path):
    """读 track CSV，返回 dict of np.ndarray。"""
    cols = {}
    with open(path, newline="") as fh:
        rd = csv.DictReader(fh)
        for name in rd.fieldnames:
            cols[name] = []
        for row in rd:
            for name in rd.fieldnames:
                try:
                    cols[name].append(float(row[name]))
                except (TypeError, ValueError):
                    cols[name].append(float("nan"))
    return {k: np.asarray(v, dtype=float) for k, v in cols.items()}


def plume_c(px, py, pz, src, logq, wind=(2.83, 2.83)):
    """与 ste_estimator 完全相同的烟羽公式，仅用于 --demo 造合成轨迹。"""
    a, ey, c, ez, floor = 0.16, 0.9, 0.18, 1.0, 1.5
    u, v = wind
    spd = max(math.hypot(u, v), 0.5)
    wu, wv = u / math.hypot(u, v), v / math.hypot(u, v)
    dx, dy = px - src[0], py - src[1]
    xd = max(dx * wu + dy * wv, 0.5)
    yc = -dx * wv + dy * wu
    sy = a * xd ** ey
    sz = max(c * xd ** ez, floor)
    q = 10.0 ** logq
    return (q / (2.0 * math.pi * spd * sy * sz)
            * math.exp(-0.5 * (yc / sy) ** 2)
            * math.exp(-0.5 * ((pz - src[2]) / sz) ** 2))


def demo_track(species="H2S", dt=0.2, dwell=3.0, logq=3.5):
    """3x3 站点停留式合成轨迹（复刻 test_ste_offline.py 的 C 几何）。

    为什么必须是"横风向拉线 + 顺风多距离"：单条横风向线只约束 yc，沿风向
    完全不可辨，STE 会假收敛（实测 sigma 掉到 0.4 m 却偏 29 m）。docs/14 的
    结论就是这三组几何里 3x3 才有有效信息。

    每站只停 3 s，而 ec 档 T90=10 s —— 传感器根本来不及稳定。这不是 bug，
    正好用来量化"停留时间必须 >= 3 tau"这条工程约束。
    """
    sx, sy_, _ = TRUTH[species]
    z = {"H2S": 1.5, "NH3": 6.0, "SO2": 1.6}[species]
    wu = wv = 0.7071
    nu, nv = -wv, wu                          # 横风向单位向量
    rows = []
    t = 0.0
    for d in (4.0, 8.0, 12.0):
        for c_off in (-3.0, 0.0, 3.0):
            px = sx + d * wu + c_off * nu
            py = sy_ + d * wv + c_off * nv
            conc = plume_c(px, py, z, TRUTH[species], logq=logq)
            for _ in range(int(round(dwell / dt))):
                rows.append(dict(t=t, x=px, y=py, z=z, c=conc,
                                 u=2.83, v=2.83, w=0.0))
                t += dt
    return rows


def rows_from_track(cols, species):
    key = "c_%s" % species
    if key not in cols:
        return []
    out = []
    for i in range(len(cols["t_ros"])):
        out.append(dict(t=float(cols["t_ros"][i]),
                        x=float(cols["x"][i]),
                        y=float(cols["y"][i]),
                        z=float(cols["z"][i]),
                        c=float(cols[key][i]),
                        u=float(cols.get("u", np.full(1, 2.83))[i]),
                        v=float(cols.get("v", np.full(1, 2.83))[i]),
                        w=float(cols.get("w", np.full(1, 0.0))[i])))
    return out


# ----------------------------------------------------------------------
def build_model(group, species, seed):
    if group == "G0":
        cfg = make_species_config(species, "ideal")
    elif group == "G3":
        # 只留噪声：把两个 tau 与管路延迟都置零
        cfg = make_species_config(species, "ec", tau_rise=0.0, tau_fall=0.0,
                                  t_pump=0.0)
    else:
        cfg = make_species_config(species, "ec")
    return GasSensorModel(cfg, seed=seed)


def reset_node(node, species, seed, logq_max=9.0, forget_tau=120.0):
    node.rng = np.random.default_rng(seed)
    node.logq_r = (-1.0, logq_max)
    node.h_src = TRUTH[species][2]
    node.sig_log = 1.6
    node.forget_tau = forget_tau
    node.species_sel = species
    node._init_particles()
    node.w = np.full(node.n, 1.0 / node.n)
    node._since_resample = 0
    node.est = None
    node.cov = np.eye(2) * 1e4
    node.n_updates = 0
    node._last_t = 0.0
    node._last_xy = None


def run_group(node, rows, species, group, seed=7, stride=5):
    reset_node(node, species, seed)
    model = build_model(group, species, seed)

    true_vals, meas_vals = [], []
    last_xy = None
    last_t = 0.0
    n_used = 0
    for i, row in enumerate(rows):
        t = row["t"]
        c_true = row["c"]
        if not np.isfinite(c_true):
            continue
        pose = (row["x"], row["y"], row["z"])
        r = model.update(t, c_true, pose)

        true_vals.append(max(c_true, 0.0))
        meas_vals.append(float(r.ppm))

        if i % stride:
            continue
        p = r.pose if group == "G2" else np.asarray(pose, dtype=float)

        # 复用 ste_estimator.on_gas 的相关采样节流：位移 < corr_dist 且距上次
        # 采信 < corr_max_gap 的重复样本不算独立证据。离线绕过它会让同一个
        # 悬停点的 15 个等价样本把后验锐化到假收敛。
        corr = True
        if last_xy is not None:
            corr = math.hypot(p[0] - last_xy[0], p[1] - last_xy[1]) < 2.0
        if n_used > 0 and corr and (t - last_t) < 20.0:
            continue

        dt = 0.2 if n_used == 0 else max(1e-3, t - last_t)
        node._update(float(p[0]), float(p[1]), float(p[2]),
                     float(r.ppm), corr=corr,
                     sat=(r.status == ST_SATURATED), dt=dt)
        last_xy = (float(p[0]), float(p[1]))
        last_t = t
        n_used += 1

    est = node.est
    if est is None:
        return None

    tx, ty, _tz = TRUTH[species]
    err = math.hypot(est[0] - tx, est[1] - ty)
    sig = node.sigma()
    ne = err / max(sig, 1e-6)

    u, v = node.wind
    wu, wv = u / max(math.hypot(u, v), 1e-9), v / max(math.hypot(u, v), 1e-9)
    if err > 1e-6:
        dir_cos = ((est[0] - tx) * wu + (est[1] - ty) * wv) / err
    else:
        dir_cos = 0.0

    tv = np.asarray(true_vals, dtype=float)
    mv = np.asarray(meas_vals, dtype=float)
    rmse = float(np.sqrt(np.mean((np.log10(mv + EPS_LOG)
                                  - np.log10(tv + EPS_LOG)) ** 2)))
    peak = float(mv.max() / max(tv.max(), 1e-9))

    d = model.diag()
    sat_rate = d["n_sat"] / max(d["n_upd"], 1)

    return dict(group=group, species=species, err=err, sigma=sig, ne=ne,
                dir_cos=dir_cos, rmse=rmse, peak=peak, sat_rate=sat_rate,
                false_conv=bool(sig < 0.5 * PRIOR_SIGMA and err > 3.0 * sig),
                n_upd=node.n_updates, logq=node.logq_med,
                est=est, truth=(tx, ty),
                along=(est[0] - tx) * wu + (est[1] - ty) * wv,
                cross=abs(-(est[0] - tx) * wv + (est[1] - ty) * wu))


# ----------------------------------------------------------------------
HEADER = ("species group   err[m] sigma[m]     NE  err_dir  RMSE[dex]  "
          "peak  sat%  假收敛   est            truth        err_along err_cross")


def print_row(r):
    print("%-7s %-5s %7.1f %8.1f %6.2f %8.4f %10.2f %5.3f %5.1f  %-3s "
          "(%5.1f,%5.1f) (%5.1f,%5.1f) %9.1f %9.1f"
          % (r["species"], r["group"], r["err"], r["sigma"], r["ne"],
             r["dir_cos"], r["rmse"], r["peak"], 100.0 * r["sat_rate"],
             "YES" if r["false_conv"] else "-",
             r["est"][0], r["est"][1], r["truth"][0], r["truth"][1],
             r["along"], r["cross"]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default="", help="gas_track_recorder 输出的轨迹 CSV")
    ap.add_argument("--demo", action="store_true", help="用合成轨迹自检（结论不可引用）")
    ap.add_argument("--species", default="H2S,NH3,SO2")
    ap.add_argument("--stride", type=int, default=1)
    ap.add_argument("--out", default="")
    args = ap.parse_args()

    species_list = [s.strip() for s in args.species.split(",") if s.strip()]

    if not args.csv and not args.demo:
        raise SystemExit("need --csv <track.csv> or --demo")

    if args.demo:
        print("!! --demo：合成轨迹（与 STE 同一烟羽模型），仅验证管线，"
              "结论不可引用 !!")
        tracks = {s: demo_track(s) for s in species_list}
    else:
        cols = read_track(args.csv)
        tracks = {s: rows_from_track(cols, s) for s in species_list}
        for s, rows in tracks.items():
            if not rows:
                raise SystemExit("column c_%s not found in %s" % (s, args.csv))

    rclpy.init()
    node = SteEstimator()

    print("\n" + "=" * 78)
    print(HEADER)
    print("-" * 78)
    results = []
    for sp in species_list:
        rows = tracks[sp]
        for grp in ("G0", "G1", "G2", "G3"):
            r = run_group(node, rows, sp, grp, seed=7, stride=args.stride)
            if r is None:
                print("%-7s %-5s  (no update -- trajectory missed the plume)"
                      % (sp, grp))
                continue
            results.append(r)
            print_row(r)
        print("-" * 78)

    print("\n判读：G1-G0 = 噪声+滞后总代价；G3-G0 = 纯噪声；"
          "G1-G3 = 滞后；G1-G2 = 补偿收益")
    print("err_dir = cos(误差方向, 风向)：仅作参考，不要当判据。"
          "羽流沿风向近乎不可辨识，估计点会滑到过真值源的顺风线上，"
          "所以 |err_dir| 天然趋近 1。")
    print("真正的指纹是 err_cross：理想通道能把横风残差压到 ~1 m，"
          "滞后会把它抬到 13 m 量级。")

    if args.out:
        os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
        with open(args.out, "w", newline="") as fh:
            wr = csv.writer(fh)
            wr.writerow(["species", "group", "err_m", "sigma_m", "ne",
                         "err_dir", "rmse_dex", "peak_ratio", "sat_rate",
                         "false_convergence", "n_updates", "logq"])
            for r in results:
                wr.writerow([r["species"], r["group"], "%.4f" % r["err"],
                             "%.4f" % r["sigma"], "%.4f" % r["ne"],
                             "%.4f" % r["dir_cos"], "%.4f" % r["rmse"],
                             "%.4f" % r["peak"], "%.4f" % r["sat_rate"],
                             int(r["false_conv"]), r["n_upd"],
                             "%.4f" % r["logq"]])
        print("wrote %s" % args.out)

    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
