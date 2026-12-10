#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_sensor_model.py -- sensor_model 的离线单元测试（不需要 ROS / Gazebo）。

    python3 scripts/uav_v8/test_sensor_model.py

也支持在 _work/sensor_v1/ 这种"脚本和模型同目录"的临时目录里直接跑，
方便在没装 ROS 的机器上校验数学。
"""

import math
import os
import sys

import numpy as np


def _load_sensor_model():
    here = os.path.dirname(os.path.abspath(__file__))
    cands = [
        os.path.join(here, "..", "..", "ros2_ws", "src", "plume_bringup"),
        here,
    ]
    for base in cands:
        base = os.path.abspath(base)
        if os.path.isdir(os.path.join(base, "plume_bringup")) and \
                os.path.isfile(os.path.join(base, "plume_bringup", "sensor_model.py")):
            sys.path.insert(0, base)
            from plume_bringup import sensor_model  # noqa: E402
            return sensor_model
        if os.path.isfile(os.path.join(base, "sensor_model.py")):
            sys.path.insert(0, base)
            import sensor_model  # noqa: E402
            return sensor_model
    raise ImportError("sensor_model.py not found near %s" % here)


sm = _load_sensor_model()

GasSensorModel = sm.GasSensorModel
WindSensorModel = sm.WindSensorModel
WindConfig = sm.WindConfig
make_species_config = sm.make_species_config
tau_from_t90 = sm.tau_from_t90
ST_OK = sm.ST_OK
ST_BELOW_LOD = sm.ST_BELOW_LOD
ST_SATURATED = sm.ST_SATURATED

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok), detail))
    print("%-5s %-44s %s" % ("PASS" if ok else "FAIL", name, detail))


P0 = np.zeros(3)


# ----------------------------------------------------------------------
# 1. 阶跃响应：y(tau) = 0.632A, y(T90) = 0.9A
# ----------------------------------------------------------------------
def t_step_response():
    cfg = make_species_config("H2S", "ec", t_pump=0.0, sigma_abs=0.0, k_rel=0.0,
                              sigma_drift=0.0, lod=0.0, range_max=1e9)
    m = GasSensorModel(cfg, seed=1)
    m.update(0.0, 0.0, P0)

    tau = cfg.tau_rise
    t90 = -math.log(0.1) * tau
    dt = 0.01
    t = 0.0
    y_tau = y_t90 = None
    while t < 3.0 * tau:
        t += dt
        m.update(t, 100.0, P0)
        if y_tau is None and t >= tau - 1e-9:
            y_tau = m.y
        if y_t90 is None and t >= t90 - 1e-9:
            y_t90 = m.y

    check("阶跃 y(tau) = 0.632A",
          y_tau is not None and abs(y_tau - 63.21) < 0.6,
          "y=%.2f (expect 63.21, tau=%.2fs)" % (y_tau or -1, tau))
    check("阶跃 y(T90) = 0.9A",
          y_t90 is not None and abs(y_t90 - 90.0) < 0.9,
          "y=%.2f (expect 90.00, T90=%.2fs)" % (y_t90 or -1, t90))


# ----------------------------------------------------------------------
# 2. 上升 / 下降时间常数不对称
# ----------------------------------------------------------------------
def t_asymmetry():
    cfg = make_species_config("H2S", "ec", t_pump=0.0, sigma_abs=0.0, k_rel=0.0,
                              sigma_drift=0.0, lod=0.0, range_max=1e9)
    m = GasSensorModel(cfg, seed=2)
    m.update(0.0, 100.0, P0)
    m.y = 100.0                      # 强制从 100 开始下降

    tau_f = cfg.tau_fall
    dt = 0.01
    t = 0.0
    y_fall = None
    while t < 3.0 * tau_f:
        t += dt
        m.update(t, 0.0, P0)
        if y_fall is None and t >= tau_f - 1e-9:
            y_fall = m.y
    expect = 100.0 * math.exp(-1.0)
    check("下降 y(tau_fall) = 0.368A",
          y_fall is not None and abs(y_fall - expect) < 0.7,
          "y=%.2f (expect %.2f, tau_fall=%.2fs)"
          % (y_fall or -1, expect, tau_f))
    check("tau_fall > tau_rise", cfg.tau_fall > cfg.tau_rise,
          "%.2f vs %.2f" % (cfg.tau_fall, cfg.tau_rise))


# ----------------------------------------------------------------------
# 3. OU 噪声：稳态标准差 = 1，自相关 rho(tau_n) = e^-1
# ----------------------------------------------------------------------
def t_ou_stationary():
    cfg = make_species_config("H2S", "ec", t_pump=0.0, tau_rise=1e-9,
                              tau_fall=1e-9, sigma_abs=1.0, k_rel=0.0,
                              sigma_drift=0.0, lod=0.0, range_max=1e9,
                              tau_noise=20.0)
    m = GasSensorModel(cfg, seed=3)
    dt = 0.2
    t = 0.0
    m.update(t, 50.0, P0)
    xs = []
    for _ in range(60000):
        t += dt
        m.update(t, 50.0, P0)
        xs.append(m.xi)

    x = np.asarray(xs[1000:], dtype=float)
    sd = float(x.std())
    lag = int(round(20.0 / dt))
    rho = float(np.corrcoef(x[:-lag], x[lag:])[0, 1])

    check("OU 平稳 std(xi) = 1", abs(sd - 1.0) < 0.05, "std=%.4f" % sd)
    check("OU 自相关 rho(tau_n) = e^-1", abs(rho - math.exp(-1)) < 0.05,
          "rho=%.4f (expect %.4f)" % (rho, math.exp(-1)))


# ----------------------------------------------------------------------
# 4. tau_n -> 0 时退化为白噪声
# ----------------------------------------------------------------------
def t_white_noise_limit():
    cfg = make_species_config("H2S", "ec", t_pump=0.0, tau_rise=1e-9,
                              tau_fall=1e-9, sigma_abs=1.0, k_rel=0.0,
                              sigma_drift=0.0, lod=0.0, range_max=1e9,
                              tau_noise=1e-6)
    m = GasSensorModel(cfg, seed=4)
    dt = 0.2
    t = 0.0
    m.update(t, 50.0, P0)
    xs = []
    for _ in range(20000):
        t += dt
        m.update(t, 50.0, P0)
        xs.append(m.xi)
    x = np.asarray(xs[200:], dtype=float)
    rho = float(np.corrcoef(x[:-1], x[1:])[0, 1])
    check("tau_n -> 0 退化白噪声", abs(rho) < 0.03, "rho(1 step)=%.4f" % rho)


# ----------------------------------------------------------------------
# 5. 泵管路纯延迟
# ----------------------------------------------------------------------
def t_pump_delay():
    cfg = make_species_config("H2S", "ec", t_pump=1.0, tau_rise=1e-9,
                              tau_fall=1e-9, sigma_abs=0.0, k_rel=0.0,
                              sigma_drift=0.0, lod=0.0, range_max=1e9)
    m = GasSensorModel(cfg, seed=5)
    dt = 0.01
    t = 0.0
    m.update(0.0, 0.0, P0)
    t_on = None
    while t < 3.0:
        t += dt
        c = 100.0 if 0.5 <= t <= 0.6 else 0.0
        m.update(t, c, P0)
        if t_on is None and m.y > 50.0:
            t_on = t
    check("泵延迟 1 s 的上升沿", t_on is not None and abs(t_on - 1.5) < 0.06,
          "t_on=%.2fs (expect 1.50)" % (t_on if t_on is not None else -1))


# ----------------------------------------------------------------------
# 6. LOD 滞回：一次往返只翻转两次，不在阈值附近抖动
# ----------------------------------------------------------------------
def t_lod_hysteresis():
    cfg = make_species_config("H2S", "ec", t_pump=0.0, tau_rise=1e-9,
                              tau_fall=1e-9, sigma_abs=0.0, k_rel=0.0,
                              sigma_drift=0.0, lod=1.0, det_ppm=1.0,
                              range_max=1e9)
    m = GasSensorModel(cfg, seed=6)
    dt = 0.1
    t = 0.0
    m.update(t, 0.0, P0)
    prev = None
    flips = 0
    for phase in ("up", "down"):
        for k in range(51):
            t += dt
            c = 5.0 * k / 50.0 if phase == "up" else 5.0 * (1.0 - k / 50.0)
            r = m.update(t, c, P0)
            if prev is not None and r.status != prev:
                flips += 1
            prev = r.status
    check("LOD 滞回一次往返翻转 2 次", flips == 2, "flips=%d" % flips)


# ----------------------------------------------------------------------
# 7. 量程饱和
# ----------------------------------------------------------------------
def t_saturation():
    cfg = make_species_config("H2S", "ec", t_pump=0.0, tau_rise=1e-9,
                              tau_fall=1e-9, sigma_abs=0.0, k_rel=0.0,
                              sigma_drift=0.0, range_max=100.0)
    m = GasSensorModel(cfg, seed=7)
    t = 0.0
    m.update(t, 5000.0, P0)
    r = None
    for _ in range(20):
        t += 0.2
        r = m.update(t, 5000.0, P0)
    check("饱和读数不超量程", r is not None and r.ppm <= 100.0 + 1e-9,
          "ppm=%.2f" % (r.ppm if r else -1))
    check("饱和状态位 = SATURATED", r is not None and r.status == ST_SATURATED,
          "status=%s" % (sm.STATUS_NAMES.get(r.status) if r else "None"))


# ----------------------------------------------------------------------
# 8. 理想档逐位相等（回归开关）
# ----------------------------------------------------------------------
def t_ideal_bypass():
    cfg = make_species_config("H2S", "ideal")
    m = GasSensorModel(cfg, seed=8)
    ok = True
    detail = []
    for i, val in enumerate([0.0, 12.5, 123.456, 5228.0]):
        r = m.update(i * 0.2, val, P0)
        if r.ppm != val:
            ok = False
            detail.append("%.3f->%.3f" % (val, r.ppm))
    check("ideal 档逐位透传真值", ok, " ".join(detail) or "exact")


# ----------------------------------------------------------------------
# 9. 风速计：分开的 speed / direction 噪声 + bypass 精确
# ----------------------------------------------------------------------
def t_wind():
    cfg = WindConfig(sigma_speed=0.10, sigma_dir=0.05, sigma_w=0.05,
                     tau_noise=2.0)
    w = WindSensorModel(cfg, seed=9)
    t = 0.0
    w.update(t, 2.83, 2.83, 0.0)
    us, vs = [], []
    for _ in range(5000):
        t += 0.2
        r = w.update(t, 2.83, 2.83, 0.0)
        us.append(r.u)
        vs.append(r.v)
    su = float(np.std(us[200:]))
    sv = float(np.std(vs[200:]))
    check("风速计水平噪声量级", 0.01 < su < 0.5 and 0.01 < sv < 0.5,
          "std(u)=%.3f std(v)=%.3f" % (su, sv))

    wb = WindSensorModel(WindConfig(bypass=True), seed=10)
    rb = wb.update(0.0, 2.83, 2.83, -0.4)
    check("风速计 bypass 精确",
          rb.u == 2.83 and rb.v == 2.83 and rb.w == -0.4,
          "u=%.3f v=%.3f w=%.3f" % (rb.u, rb.v, rb.w))


# ----------------------------------------------------------------------
# 10. 配置自检
# ----------------------------------------------------------------------
def t_config_guard():
    ok = False
    try:
        sm.SpeciesConfig(name="X", lod=200.0, range_max=100.0)
    except ValueError:
        ok = True
    check("lod > range_max 被拒", ok, "ValueError raised" if ok else "no error")
    cfg = make_species_config("NH3", "ec")
    check("NH3 默认 det_ppm = max(lod, 3sigma)",
          abs(cfg.det_ppm - max(0.50, 1.50)) < 1e-9, "det=%.2f" % cfg.det_ppm)


def main():
    print("=" * 72)
    print("sensor_model 单元测试")
    print("=" * 72)
    t_step_response()
    t_asymmetry()
    t_ou_stationary()
    t_white_noise_limit()
    t_pump_delay()
    t_lod_hysteresis()
    t_saturation()
    t_ideal_bypass()
    t_wind()
    t_config_guard()

    print("-" * 72)
    n_fail = sum(0 if ok else 1 for _n, ok, _d in RESULTS)
    print("%d/%d passed, %d failed" % (len(RESULTS) - n_fail, len(RESULTS), n_fail))
    if n_fail:
        print("FAILED:")
        for n, ok, d in RESULTS:
            if not ok:
                print("  - %s  %s" % (n, d))
    return 0 if n_fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
