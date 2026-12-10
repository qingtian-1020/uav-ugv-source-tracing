#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线诊断 STE 粒子滤波：区分「代码 bug」「模型与场不匹配」「观测几何不可辨识」。

做法：用节点自身的烟羽模型生成合成观测（因此模型与观测**必然自洽**），
再喂回 _update。若这样还收敛不了，问题既不在代码也不在模型，
而在于观测几何本身不含所需信息。

两个实验：
  E1 观测几何  —— 沿风向三站 vs 横风向 3x3 网格
  E2 参数敏感  —— sigma_log / logQ_max 扫一扫

用法：
    python3 test_ste_offline.py
"""
import math

import numpy as np
import rclpy
from rclpy.parameter import Parameter

from plume_bringup.ste_estimator import SteEstimator

TRUTH = (26.5, 93.5)          # NH3 源（v8 三源之一）
PZ = 6.0                      # 采样高度
OBS_TARGET = 106.0            # 实测峰值 ppm，用来定 logQ


def model_c(node, src, logq, px, py, pz):
    u, v = node.wind
    spd = max(math.hypot(u, v), node.u_min)
    wu, wv = u / math.hypot(u, v), v / math.hypot(u, v)
    dx, dy = px - src[0], py - src[1]
    xd = max(dx * wu + dy * wv, 0.5)
    yc = -dx * wv + dy * wu
    sy = node.a * xd ** node.ey
    sz = max(node.c * xd ** node.ez, node.sz_floor)
    q = 10.0 ** logq
    return (q / (2 * math.pi * spd * sy * sz)
            * math.exp(-0.5 * (yc / sy) ** 2)
            * math.exp(-0.5 * ((pz - node.h_src) / sz) ** 2))


def fit_logq(node):
    """找能复现 OBS_TARGET 的 logQ（模型自洽意味着它一定存在，只是可能超先验）"""
    for cand in np.arange(-1.0, 12.01, 0.02):
        if model_c(node, TRUTH, cand, 30, 95, PZ) >= OBS_TARGET:
            return float(cand)
    return 12.0


def reset(node, seed=7):
    node.rng = np.random.default_rng(seed)
    node._init_particles()
    node.w = np.full(node.n, 1.0 / node.n)
    node._since_resample = 0
    node.est = None
    node.n_updates = 0


def run(node, stations, logq, label, verbose=True):
    reset(node)
    for i, (px, py) in enumerate(stations):
        c = model_c(node, TRUTH, logq, px, py, PZ)
        node._update(px, py, PZ, c, corr=False)
        if verbose:
            e = node.est
            print("  %-3s step %d (%4.1f,%5.1f) obs=%8.2f -> est=(%5.1f,%5.1f) "
                  "sig=%5.1f err=%5.1f ess=%3.0f%% logQ=%.1f"
                  % (label, i, px, py, c, e[0], e[1], node.sigma(),
                     math.hypot(e[0] - TRUTH[0], e[1] - TRUTH[1]),
                     100.0 / float(np.sum(node.w ** 2)) / node.n, node.logq_med))
    e = node.est
    err = math.hypot(e[0] - TRUTH[0], e[1] - TRUTH[1])
    return err, node.sigma(), node.logq_med


def grid_stations(ds, cs):
    """"src + d*顺风 + c*横风" 的采样网格"""
    wu, wv = 0.7071, 0.7071
    out = []
    for d in ds:
        for c in cs:
            out.append((TRUTH[0] + d * wu + c * wu,
                        TRUTH[1] + d * wv - c * wv))
    return out


def set_param(node, name, val):
    node.set_parameters([Parameter(name, value=float(val))])


def main():
    rclpy.init()
    node = SteEstimator()
    logq = fit_logq(node)
    print("truth=%s  logQ=%.2f  ->  C(30,95,6)=%.1f ppm   "
          "[prior logQ <= %.2f]"
          % (TRUTH, logq, model_c(node, TRUTH, logq, 30, 95, PZ), node.logq_r[1]))
    print("扩散曲线 sigma_y=%.2f x^%.2f, sigma_z=max(%.2f x, %.1f m)"
          % (node.a, node.ey, node.c, node.sz_floor))

    # ---- E1 观测几何 ----
    print("\n== E1 观测几何（合成观测，模型自洽）==  err/sigma 单位 m")
    along3 = [(30.0, 95.0), (34.0, 91.0), (37.0, 89.0)]
    across3 = [(30.0, 95.0), (32.4, 97.4), (27.6, 92.6)]
    print("-- A 沿风向三站（本轮实飞的三个悬停点）")
    a = run(node, along3, logq, "A")
    print("-- B 横风向三站（同顺风距离 5 m，横向 -3/0/+3）")
    b = run(node, across3, logq, "B")
    print("-- C 3x3 网格（顺风 4/8/12 m × 横风 -3/0/+3 m）")
    c = run(node, grid_stations([4, 8, 12], [-3, 0, 3]), logq, "C")
    print("-- D 单站悬停 20 帧（同一点重复，看会不会假收敛）")
    d = run(node, [(30.0, 95.0)] * 20, logq, "D", verbose=False)
    for nm, r in (("A 沿风向三站", a), ("B 横风向三站", b),
                  ("C 3x3 网格", c), ("D 单站 x20", d)):
        print("   %-12s err=%5.1f  sigma=%5.1f  logQ=%.1f" % (nm, r[0], r[1], r[2]))

    # ---- E2 参数敏感（在最优几何上扫） ----
    print("\n== E2 参数敏感（C 几何）==")
    best = grid_stations([4, 8, 12], [-3, 0, 3])
    for s in (0.8, 1.2, 1.6, 2.2, 3.0):
        set_param(node, "sigma_log", s)
        node.sig_log = s
        r = run(node, best, logq, "s%.1f" % s, verbose=False)
        print("   sigma_log=%.1f -> err=%5.1f sigma=%5.1f logQ=%.1f  %s"
              % (s, r[0], r[1], r[2], "OK" if r[0] < 6 else ""))
    set_param(node, "sigma_log", 1.6)
    node.sig_log = 1.6
    for qmax in (7.0, 8.0, 10.0):
        node.logq_r = (-1.0, qmax)
        r = run(node, best, logq, "q%.0f" % qmax, verbose=False)
        print("   logQ_max=%.0f  -> err=%5.1f sigma=%5.1f logQ=%.1f (truth logQ=%.2f)%s"
              % (qmax, r[0], r[1], r[2], logq,
                 "  <- 先验截断，真值不在支撑集内" if logq > qmax else ""))

    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
