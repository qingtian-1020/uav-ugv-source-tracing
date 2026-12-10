#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sensor_model.py -- 机载气体 / 风速传感器的真实性模型（纯数学，不依赖 ROS）。

WHAT THIS IS
    把 GADEN 的浓度场真值变成"仪器读数"，五段串联：
        采样泵管路延迟 -> 不对称一阶响应 -> 增益与量程饱和
        -> 检出限滞回 -> 有色（OU）噪声 + 慢零点漂移
    另外给风速计一个独立噪声模型（水平速度 / 方向 / 垂直分量分别加噪）。

WHY NOT GADEN simulated_gas_sensor
    third_party/gaden/simulated_gas_sensor 输出的是电阻 RS/R0（欧姆），不是分物种
    ppm；它对 propanol / chlorine 的灵敏度曲线是抄 methane 的占位值（源码自带
    "// (To review)"）；PID 模式下 methane / hydrogen 的修正因子被写成 0，本项目
    把 NH3 映射到 methane，等于让 NH3 完全不可见。详见 docs/15_sensor_model.md。

WHY THE NOISE MUST BE COLOURED
    ste_estimator 的权重是全历史累积的（w *= exp(-r^2 / (2 sigma^2))）。5 Hz x
    180 s 是 900 次更新；白噪声等于声称有 900 条独立证据，sigma 会按 1/sqrt(N)
    假性收缩 —— docs/14 记录的"sigma 掉到 10 m 却偏了 30 m"正是这个失真。
    OU（Ornstein-Uhlenbeck，一阶自回归）只有一个额外参数 tau_n，且 tau_n -> 0 时
    精确退化为白噪声，可以直接做对照。

NO rclpy IN THIS FILE
    离线脚本、单元测试、将来的机器狗节点复用同一份数学，不存在"仿真一套、
    离线一套"的漂移。
"""

from collections import deque
from dataclasses import dataclass
import math

import numpy as np


ST_OK = 0
ST_BELOW_LOD = 1
ST_SATURATED = 2
ST_INVALID = 3

STATUS_NAMES = {
    ST_OK: "OK",
    ST_BELOW_LOD: "BELOW_LOD",
    ST_SATURATED: "SATURATED",
    ST_INVALID: "INVALID",
}


# ----------------------------------------------------------------------
# 配置
# ----------------------------------------------------------------------
@dataclass
class SpeciesConfig:
    """单个物种通道的器件参数。默认值 = 工业泵吸式电化学（全部待按手册标定）。"""

    name: str = "?"
    tau_rise: float = 4.34          # s，由 T90 换算：tau = T90 / ln(10)
    tau_fall: float = 10.86         # s，经验 tau_fall ~ 2 * tau_rise
    t_pump: float = 0.60            # s，管路输运延迟
    lod: float = 0.05               # ppm，检出限
    range_max: float = 100.0        # ppm，量程上限（饱和点）
    sigma_abs: float = 0.30         # ppm，零点附近绝对噪声
    k_rel: float = 0.02             # 相对噪声系数（重复性 2%）
    tau_noise: float = 20.0         # s，噪声相关时间；与 STE 的 corr_max_gap 对齐
    sigma_drift: float = 1.0        # ppm，慢漂移幅度
    tau_drift: float = 600.0        # s，漂移相关时间
    gain: float = 1.0               # 标称增益
    bypass: bool = False            # True = 理想档，直接透传真值
    det_ppm: float = 0.0            # <=0 时自动取 max(lod, 3*sigma_abs)

    def __post_init__(self):
        if self.range_max <= 0.0:
            raise ValueError("range_max must be > 0 (got %r)" % (self.range_max,))
        if self.lod > self.range_max:
            raise ValueError("lod (%r) > range_max (%r) is not physical"
                             % (self.lod, self.range_max))
        if self.det_ppm <= 0.0:
            self.det_ppm = max(self.lod, 3.0 * self.sigma_abs)


@dataclass
class WindConfig:
    """风速计噪声。分三个独立 OU 通道，避免 GADEN 那种"一个 noise_std 同时当 rad 和 m/s"。"""

    sigma_speed: float = 0.10       # m/s
    sigma_dir: float = 0.05         # rad (~2.9 deg)
    sigma_w: float = 0.05           # m/s，垂直分量
    tau_noise: float = 2.0          # s，风速计响应远快于气体传感器
    bypass: bool = False


@dataclass
class GasReading:
    ppm: float
    pose: np.ndarray
    status: int
    saturated: bool
    clean_ppm: float = 0.0          # 无噪、已饱和钳位的值，供诊断与 STE 的量程约束


@dataclass
class WindReading:
    u: float
    v: float
    w: float
    speed: float
    direction: float                # rad，map 系流向 atan2(v, u)
    status: int = ST_OK


# ----------------------------------------------------------------------
# 档位与参数表
# ----------------------------------------------------------------------
def tau_from_t90(t90):
    """一阶系统：T90 = -tau * ln(0.1) -> tau = T90 / ln(10)。"""
    return float(t90) / -math.log(0.1)


# T90 默认值（秒）：H2S 10 / NH3 30 / SO2 15，对应工业泵吸式电化学典型响应。
EC_TABLE = {
    "H2S": dict(t90=10.0, tau_fall=10.86, lod=0.05, sigma_abs=0.30, k_rel=0.02),
    "NH3": dict(t90=30.0, tau_fall=26.06, lod=0.50, sigma_abs=0.50, k_rel=0.03),
    "SO2": dict(t90=15.0, tau_fall=13.03, lod=0.05, sigma_abs=0.20, k_rel=0.02),
}

VALID_PROFILES = ("ideal", "fast", "ec", "mox", "slow")


def make_species_config(species, profile="ec", **overrides):
    """构造一个物种通道的配置。

    profile:
        ideal  全旁路，输出逐位等于真值（回归基线）
        fast   T90 = 5 s，接近 MOX / PID
        ec     T90 = 10 / 30 / 15 s，工业泵吸式电化学（默认）
        mox    直接取 GADEN TGS2620 的 tau（rise 2.96 / fall 15.71）
        slow   T90 = 30 s，压力测试
    """
    if profile not in VALID_PROFILES:
        raise ValueError("unknown profile %r, expected one of %s"
                         % (profile, VALID_PROFILES))

    base = {"name": species}

    if profile == "ideal":
        base.update(tau_rise=0.0, tau_fall=0.0, t_pump=0.0, bypass=True)
    elif profile == "fast":
        tr = tau_from_t90(5.0)
        base.update(tau_rise=tr, tau_fall=2.0 * tr)
    elif profile == "mox":
        base.update(tau_rise=2.96, tau_fall=15.71)
    elif profile == "slow":
        tr = tau_from_t90(30.0)
        base.update(tau_rise=tr, tau_fall=2.0 * tr)
    else:  # ec
        row = EC_TABLE.get(species)
        if row is None:
            raise ValueError("no ec parameters for species %r" % (species,))
        base.update(
            tau_rise=tau_from_t90(row["t90"]),
            tau_fall=row["tau_fall"],
            lod=row["lod"],
            sigma_abs=row["sigma_abs"],
            k_rel=row["k_rel"],
        )

    base.update(overrides)
    return SpeciesConfig(**base)


# ----------------------------------------------------------------------
# 单通道气体传感器
# ----------------------------------------------------------------------
class GasSensorModel:
    """一个有状态的气体传感器通道。

    update(t, c_true, pose) 必须在同一采样回调里调用，t 用采样时刻（秒），
    pose 用采样位置（世界系，米）。状态只由本类自己维护，调用方不要并发写。
    """

    def __init__(self, cfg, seed=None):
        self.cfg = cfg
        self.rng = np.random.default_rng(seed)
        self._buf = deque(maxlen=256)
        self.reset()

    # -- 生命周期 ----------------------------------------------------
    def reset(self):
        self.t_prev = None
        self.y = 0.0                # 一阶滤波后的浓度
        self.p_eff = None           # 等效采样点（与 y 同一个 a 的 EMA）
        self.xi = 0.0               # OU 噪声状态（稳态方差 1）
        self.drift = 0.0            # 慢漂移状态
        self.below = True           # LOD 滞回状态
        self.n_upd = 0
        self.n_sat = 0
        self.n_lod = 0
        self._buf.clear()

    # -- 内部：泵延迟 ------------------------------------------------
    def _delayed(self, t, c, pose):
        tp = self.cfg.t_pump
        if tp <= 1e-9:
            return c, pose

        self._buf.append((t, c, pose))
        target = t - tp
        buf = self._buf
        if len(buf) < 2 or buf[0][0] > target:
            # 还没有足够老的历史，只能用最老的一笔
            return buf[0][1], buf[0][2]

        for i in range(1, len(buf)):
            t_new, c_new, p_new = buf[i]
            t_old, c_old, p_old = buf[i - 1]
            if t_old <= target <= t_new:
                w = (target - t_old) / max(t_new - t_old, 1e-9)
                return c_old + w * (c_new - c_old), p_old + w * (p_new - p_old)
        return buf[-1][1], buf[-1][2]

    # -- 主入口 ------------------------------------------------------
    def update(self, t, c_true, pose):
        cfg = self.cfg
        pose = np.asarray(pose, dtype=float).reshape(3)

        if cfg.bypass:
            return GasReading(float(c_true), pose.copy(), ST_OK, False,
                              float(c_true))

        if self.t_prev is None:
            dt = 0.2
        else:
            dt = float(np.clip(t - self.t_prev, 1e-3, 1.0))
        self.t_prev = float(t)

        # 1) 管路纯延迟
        c1, p1 = self._delayed(float(t), float(c_true), pose.copy())

        # 首帧直接对齐，避免开机时从 0 爬升
        if self.p_eff is None:
            self.p_eff = p1.copy()
            self.y = c1

        # 2) 不对称一阶（精确零阶保持离散化，dt 抖动不会引入伪滞后）
        tau = cfg.tau_rise if c1 > self.y else cfg.tau_fall
        a = 1.0 if tau <= 1e-9 else 1.0 - math.exp(-dt / tau)
        self.y += a * (c1 - self.y)
        # 位姿走同一个 a：EMA 的稳态解就是指数加权历史质心 = p - v*tau
        self.p_eff += a * (p1 - self.p_eff)

        # 3) 增益 + 饱和
        raw = cfg.gain * self.y
        saturated = raw >= cfg.range_max
        c3 = min(max(raw, 0.0), cfg.range_max)

        # 4) LOD 滞回（用无噪的 c3 判定，否则噪声会凭空造检出）
        if not saturated:
            if c3 < 0.8 * cfg.lod:
                self.below = True
            elif c3 > 1.2 * cfg.lod:
                self.below = False

        self.n_upd += 1

        if self.below and not saturated:
            self.n_lod += 1
            return GasReading(0.0, self.p_eff.copy(), ST_BELOW_LOD, False, c3)

        # 5) OU 有色噪声 + 慢漂移
        phi = math.exp(-dt / cfg.tau_noise) if cfg.tau_noise > 1e-9 else 0.0
        self.xi = (phi * self.xi
                   + math.sqrt(max(0.0, 1.0 - phi * phi)) * self.rng.normal())
        sig = math.sqrt(cfg.sigma_abs ** 2 + (cfg.k_rel * c3) ** 2)

        phid = math.exp(-dt / cfg.tau_drift) if cfg.tau_drift > 1e-9 else 0.0
        self.drift = (phid * self.drift
                      + math.sqrt(max(0.0, 1.0 - phid * phid))
                      * cfg.sigma_drift * self.rng.normal())

        out = c3 + sig * self.xi + self.drift
        out = min(max(out, 0.0), cfg.range_max)   # 噪声不得突破量程

        if saturated:
            self.n_sat += 1
        return GasReading(out, self.p_eff.copy(),
                          ST_SATURATED if saturated else ST_OK,
                          saturated, c3)

    def diag(self):
        return {
            "name": self.cfg.name,
            "tau_rise": self.cfg.tau_rise,
            "tau_fall": self.cfg.tau_fall,
            "t_pump": self.cfg.t_pump,
            "lod": self.cfg.lod,
            "range_max": self.cfg.range_max,
            "det_ppm": self.cfg.det_ppm,
            "n_upd": self.n_upd,
            "n_sat": self.n_sat,
            "n_lod": self.n_lod,
            "drift": self.drift,
            "y": self.y,
        }


# ----------------------------------------------------------------------
# 风速计
# ----------------------------------------------------------------------
class WindSensorModel:
    """Speed / direction / vertical 三个独立 OU 通道。

    与 GADEN fake_anemometer 的差别：那边用同一个 noise_std 既当弧度（方向）
    又乘 0.1 当 m/s（速度），两个量纲共用一个参数，无法单独调；这里分开。
    方向约定也用 map 系流向 atan2(v, u)，不用"上风向 + 机体系"那套。
    """

    def __init__(self, cfg=None, seed=None):
        self.cfg = cfg or WindConfig()
        self.rng = np.random.default_rng(seed)
        self.reset()

    def reset(self):
        self.t_prev = None
        self.xi_s = 0.0
        self.xi_d = 0.0
        self.xi_w = 0.0

    def update(self, t, u, v, w):
        cfg = self.cfg
        spd = math.hypot(u, v)
        dirn = math.atan2(v, u)

        if cfg.bypass:
            return WindReading(u, v, w, spd, dirn)

        dt = 0.2 if self.t_prev is None else float(
            np.clip(t - self.t_prev, 1e-3, 1.0))
        self.t_prev = float(t)

        phi = math.exp(-dt / cfg.tau_noise) if cfg.tau_noise > 1e-9 else 0.0
        k = math.sqrt(max(0.0, 1.0 - phi * phi))
        self.xi_s = phi * self.xi_s + k * self.rng.normal()
        self.xi_d = phi * self.xi_d + k * self.rng.normal()
        self.xi_w = phi * self.xi_w + k * self.rng.normal()

        spd_m = max(0.0, spd + cfg.sigma_speed * self.xi_s)
        dir_m = dirn + cfg.sigma_dir * self.xi_d
        w_m = w + cfg.sigma_w * self.xi_w

        return WindReading(spd_m * math.cos(dir_m), spd_m * math.sin(dir_m),
                           w_m, spd_m, dir_m)


# ----------------------------------------------------------------------
# 多通道组合
# ----------------------------------------------------------------------
class MultiSpeciesSensorBank:
    """一组气体通道 + 可选交叉敏感矩阵。

    cross: (n, n) 矩阵，K_ii = 1。默认单位阵（本场景已验证可忽略：三源羽流零
    共享体素，最坏 K=0.15 串扰 0.015 ppm < LOD）。换到真重叠场景必须打开。
    """

    def __init__(self, configs, cross=None, seed=None):
        self.configs = list(configs)
        n = len(self.configs)
        if n == 0:
            raise ValueError("need at least one channel")

        self.models = [
            GasSensorModel(c, None if seed is None else seed + i)
            for i, c in enumerate(self.configs)
        ]
        self.K = np.eye(n) if cross is None else np.asarray(cross, dtype=float)
        if self.K.shape != (n, n):
            raise ValueError("cross matrix must be %dx%d, got %r"
                             % (n, n, self.K.shape))
        self._identity = np.allclose(self.K, np.eye(n))

    @property
    def names(self):
        return [c.name for c in self.configs]

    def update(self, t, conc, pose):
        c = np.asarray(conc, dtype=float).ravel()
        if c.size != len(self.models):
            raise ValueError("expected %d concentrations, got %d"
                             % (len(self.models), c.size))
        if not self._identity:
            c = self.K @ c
        return [m.update(t, float(c[i]), pose)
                for i, m in enumerate(self.models)]

    def reset(self):
        for m in self.models:
            m.reset()

    def diag(self):
        return [m.diag() for m in self.models]


__all__ = [
    "ST_OK", "ST_BELOW_LOD", "ST_SATURATED", "ST_INVALID", "STATUS_NAMES",
    "SpeciesConfig", "WindConfig", "GasReading", "WindReading",
    "GasSensorModel", "WindSensorModel", "MultiSpeciesSensorBank",
    "make_species_config", "tau_from_t90", "EC_TABLE", "VALID_PROFILES",
]
