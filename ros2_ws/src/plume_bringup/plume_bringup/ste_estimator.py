#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ste_estimator.py -- 单源项反演（source term estimation, STE）粒子滤波。

定位
    这是**演示级、单源近似**的反演器，不是严谨的多源联合反演。它的作用是给
    RViz 三维观察台提供"会随采样收敛的粒子云"，让算法调参有可视反馈；结论
    只能当作量的参考，不能当定量结论用（docs/14 有明确的适用边界）。

状态与似然
    第 i 个粒子 = (sx, sy, log10 Q)。给定无人机采样点 p、实测浓度 C_obs：
        xd = (p - s)·ŵ            下风向距离（ŵ 为风的单位方向）
        yc = (p - s)×ŵ            横风向偏移
        σy = a·xd^0.9,  σz = c·xd      （经验扩散曲线，参数可调）
        C  = Q/(2πUσyσz) · exp(-yc²/2σy²) · exp(-dz²/2σz²)
    在 log10 空间做残差（浓度动态范围跨 4 个数量级，线性残差会被峰值主导）：
        r = log10(C+ε) - log10(C_obs+ε),  w_i *= exp(-r²/2σ_r²)

    为什么 σz 用一次方而 σy 用 0.9 次方：飞机在 5~10 m 飞，源在地面附近，
    垂直项 exp(-dz²/2σz²) 是主要的衰减通道。若 σz 增长过慢（教科书 Pasquill
    的近场曲线），模型会认为"8 m 高处永远测不到"，粒子被推向很远的错误解。
    这里用略快的垂直扩散换取可收敛性——这是工程折衷，不是物理精度。

重采样
    系统重采样（systematic resampling）+ 抖动（roughening），ESS < 50% 触发。
    抖动尺度会随迭代衰减，避免后验被人为撑大。

发布
    /ste/particles  Marker POINTS       后验粒子云（颜色/透明度 ∝ 权重）
    /ste/estimate   MarkerArray         估计源（球 + 文字）
    /ste/ellipse    Marker LINE_STRIP   1σ 置信椭圆
    /ste/truth      MarkerArray         真值源（仅用于对照调参，可从参数关掉）
    /ste/info       Float32MultiArray   est_x, est_y, sigma_m, ess, n, logQ, species_id, cobs
"""
import json
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Vector3Stamped
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from std_msgs.msg import (ColorRGBA, Float32MultiArray,
                          MultiArrayDimension, MultiArrayLayout,
                          UInt8MultiArray)
from visualization_msgs.msg import Marker, MarkerArray

TRUTH_RGB = {"H2S": (1.0, 0.25, 0.25),
             "NH3": (0.35, 0.55, 1.0),
             "SO2": (0.30, 0.90, 0.40)}

DYN = ParameterDescriptor(dynamic_typing=True)


class SteEstimator(Node):

    def __init__(self):
        super().__init__("ste_estimator")

        d = self.declare_parameter

        # 数值参数用 dynamic_typing 声明：命令行 -p sigma_log:=2 传的是 INTEGER，
        # 对 DOUBLE 默认值会在声明期抛异常、进程静默退出。统一 float() 收口。
        def num(name, default):
            self.declare_parameter(name, default, DYN)

        d("gas_topic", "/plume/uav/gas_ppm")
        # pose_topic / status_topic 支持 "auto"：气体吃传感器量测通道
        # （.../gas_meas）时自动推导同源话题——位姿用滞后补偿后的
        # pose_eff_<species>，状态用 .../status；吃真值通道时回退旧默认
        # （/plume/uav/pose，不订阅 status）。与 plume_dashboard 的
        # replace 推导约定一致，launch 只需传 gas_topic 与 species。
        d("pose_topic", "auto")
        d("wind_topic", "/plume/uav/wind")
        # 传感器真实性改造新增。默认值与旧行为逐位等价：
        #   status_topic 为空 -> 不订阅，饱和分支永不触发
        #   species=auto    -> 仍用 argmax（旧行为）
        #   topic_prefix    -> 话题名不变
        d("status_topic", "auto")
        d("species", "auto")
        d("topic_prefix", "/ste")
        d("frame", "map")
        num("rate", 1.0)

        num("n_particles", 600)
        num("x_min", 2.0)
        num("x_max", 98.0)
        num("y_min", 2.0)
        num("y_max", 98.0)
        num("logQ_min", -1.0)
        num("logQ_max", 7.0)
        num("seed", 7)

        # 扩散曲线与似然（用离线单测 test_ste_offline.py 标定过）
        #   窄曲线（0.08·x^0.9 / 0.12·x）在真源处对 (30,95,6) 只预测 5.7e-5 ppm，
        #   而 GADEN 实测 106 ppm —— 模型自相矛盾，所有粒子同等"错"，后验停在
        #   先验。窄曲线唯一能让 σ 掉下来的办法是把 eps 压到 1e-3 造一条伪约束，
        #   结果 σ=5.8 m 却偏了 10.9 m（假收敛）。
        #   宽曲线（0.16·x^0.9 / 0.18·x，接近 Pasquill D）能用 Q≈1e6 解释读数，
        #   自洽；此时单站悬停本来就无法分辨沿风向距离，σ 保持大值是**正确**
        #   行为，不是 bug。
        num("sigma_y_a", 0.16)
        num("sigma_y_exp", 0.9)
        num("sigma_z_c", 0.18)
        num("sigma_z_exp", 1.0)
        num("source_height", -1.0)   # <=0 -> 按 species 查 SENSOR_PRESETS
        num("sigma_log", 1.6)
        d("wind_default", "2.83,2.83")   # GADEN 主导风：西南风，流向 NE
        num("min_wind", 0.5)
        num("roughen_xy", 0.30)
        num("roughen_logq", 0.05)
        # 背景浓度地板与检测限
        #   直接把残差写成 log10(C) - log10(C_obs) 有两个退化方向：
        #   ① eps 取 1e-3 时，"预测 0 / 实测 0" 残差为 0、"预测 0 / 实测 106"
        #      残差 -5，静默站的权重全给"处处没气"的粒子，后验漂向空旷区；
        #   ② 把 eps 提到 3 ppm 又过度软化，实测 106 的站也拉不开差距，
        #      17 次更新后 σ 仍停在 28 m（等于没学）。
        #   正解是**删失似然**（censored likelihood）：
        #     有读数 -> 相对误差，检测不到 -> 只惩罚"预测浓度超过检测限"。
        #   "没闻到"因此变成"不能有大源在附近"，而不是"任何源都不对"。
        num("c_bg", 0.05)
        num("det_ppm", 5.0)
        # 双端删失与指数遗忘。默认值保持旧行为：
        #   lod_ppm = -1   -> 取 det_ppm（等价于原单端删失）
        #   lod_ppm = -2   -> 按 species 查 SENSOR_PRESETS（传感器模型接法）
        #   forget_tau<=0  -> 不遗忘（原全历史累积）
        num("lod_ppm", -1.0)
        num("range_max", 100.0)
        num("forget_tau", 0.0)

        # 相关采样折扣
        #   悬停时 5 Hz 的采样点几乎重合，若当成独立观测，60 s 就是 300 条证据，
        #   后验方差会缩到荒谬的程度（实测 σ 掉到 0.6 m，而真值偏了 9.7 m）。
        #   这里按"位移 < corr_dist 视为相关样本"处理：似然放宽 corr_discount 倍，
        #   且相关样本最多每 corr_max_gap 秒才采信一次。
        num("corr_dist", 2.0)
        num("corr_discount", 3.0)
        num("min_update_dt", 0.0)   # 0 = 不节流；节流原本由 corr_max_gap 负责
        num("corr_max_gap", 20.0)
        # 重采样节流：每次更新都重采样会让抖动累积、后验被人为撑大
        # （实测 σ 从 18 m 涨到 26 m）。改为每 resample_every 次更新最多一次。
        num("resample_every", 2)
        # 垂直稀释下限。纯 1 次方 σz 在近源处只有 0.3 m，dz=5 m 时
        # exp(-dz²/2σz²) ≈ e^-140，等于判定"近源测不到"，粒子被逼到很远的
        # 上游去用大 Q 凑数（实测估计点偏到真值上游 11 m）。给 σz 一个 2 m
        # 下限，等价于承认"烟团抬升/绕流让 6 m 高度仍能闻到"，代价是垂直
        # 分辨率变粗。这是本模型最主要的调参旋钮。
        num("sigma_z_floor", 1.5)

        # 参照真值（调参用；不确定时置空字符串即可全关）
        d("true_sources", "H2S:24.5,25.5;NH3:26.5,93.5;SO2:62.5,34.5")
        d("show_truth", True)
        d("geometry_json",
          os.path.expanduser("~/uav_dog_plume/worlds/v8_geometry.json"))

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.frame = str(g("frame"))
        self.n = int(g("n_particles"))
        self.xr = (float(g("x_min")), float(g("x_max")))
        self.yr = (float(g("y_min")), float(g("y_max")))
        self.logq_r = (float(g("logQ_min")), float(g("logQ_max")))
        self.a = float(g("sigma_y_a"))
        self.ey = float(g("sigma_y_exp"))
        self.c = float(g("sigma_z_c"))
        self.ez = float(g("sigma_z_exp"))
        self.h_src = float(g("source_height"))
        self.sig_log = max(0.2, float(g("sigma_log")))
        self.u_min = float(g("min_wind"))
        self.rough_xy = float(g("roughen_xy"))
        self.rough_lq = float(g("roughen_logq"))
        self.corr_dist = float(g("corr_dist"))
        self.corr_disc = max(1.0, float(g("corr_discount")))
        self.min_dt = max(0.0, float(g("min_update_dt")))
        self.corr_gap = max(0.0, float(g("corr_max_gap")))
        self.sz_floor = max(0.1, float(g("sigma_z_floor")))
        self.c_bg = max(1e-3, float(g("c_bg")))
        self.det_ppm = max(0.1, float(g("det_ppm")))
        self.resample_every = max(1, int(float(g("resample_every"))))
        self._since_resample = 0

        # ---- sensor-model interface ----
        # species -> (source_height [m], lod_ppm)。取自 scene_meta 源高与
        # sensor_model 的检出限 max(lod, 3 sigma)（ec 档：
        # H2S 0.90 / NH3 1.50 / SO2 0.60）。与 uav_gas_ab.launch.py 一致。
        SENSOR_PRESETS = {"H2S": (0.9, 0.90), "NH3": (4.5, 1.50),
                          "SO2": (1.6, 0.60)}
        self.species_sel = str(g("species"))
        if float(g("source_height")) > 0.0:
            self.h_src = float(g("source_height"))
        elif self.species_sel in SENSOR_PRESETS:
            self.h_src = SENSOR_PRESETS[self.species_sel][0]
        else:
            self.h_src = 1.0        # species=auto 且未显式给源高时的回退
        lod = float(g("lod_ppm"))
        if lod == -2.0 and self.species_sel in SENSOR_PRESETS:
            self.lod_ppm = SENSOR_PRESETS[self.species_sel][1]
        else:
            self.lod_ppm = self.det_ppm if lod <= 0.0 else max(0.05, lod)
        self.range_max = max(2.0 * self.lod_ppm, float(g("range_max")))
        ftau = float(g("forget_tau"))
        self.forget_tau = ftau if ftau > 0.0 else 0.0
        self.species_sel = str(g("species"))
        self.prefix = str(g("topic_prefix")).rstrip("/")
        # ---- 话题名解析（auto 推导见上方声明注释） ----
        self.gas_topic = str(g("gas_topic"))
        on_meas = self.gas_topic.endswith("/gas_meas")
        pose_topic = str(g("pose_topic"))
        if pose_topic == "auto":
            if on_meas and self.species_sel != "auto":
                pose_topic = (self.gas_topic[:-len("gas_meas")]
                              + "pose_eff_" + self.species_sel.lower())
            else:
                pose_topic = "/plume/uav/pose"
        self.pose_topic = pose_topic
        status_topic = str(g("status_topic"))
        if status_topic == "auto":
            status_topic = (self.gas_topic[:-len("gas_meas")] + "status"
                            if on_meas else "")
        self.status_topic = status_topic
        self._status = None
        self._warned_species = False
        self.show_truth = bool(g("show_truth"))

        wd = [float(v) for v in str(g("wind_default")).split(",")]
        self.wind = (wd[0], wd[1]) if len(wd) >= 2 else (2.83, 2.83)

        self.rng = np.random.default_rng(int(g("seed")))

        # 先验内不能落在建筑里（否则估计源会贴在厂房内部）
        self.obstacles = []
        geo = str(g("geometry_json"))
        if os.path.exists(geo):
            with open(geo) as f:
                gj = json.load(f)
            for ob in gj.get("obstacles", []):
                x0, x1, y0, y1, z0, z1 = ob["bbox"]
                if z1 < 2.0:                       # 矮物（地坪、路缘）不算
                    continue
                if (x1 - x0) > 99.0 and (y1 - y0) > 99.0:
                    continue
                self.obstacles.append((x0, x1, y0, y1))
            self.get_logger().info("prior mask: %d building footprints"
                                   % len(self.obstacles))

        self.truth = []
        if self.show_truth:
            for item in str(g("true_sources")).split(";"):
                if ":" in item:
                    nm, xy = item.split(":", 1)
                    sx, sy = (float(v) for v in xy.split(","))
                    self.truth.append((nm.strip(), sx, sy))

        self._init_particles()

        self.pose = None
        self.cobs = 0.0
        self.species = "?"
        self.n_updates = 0
        self.n_skipped = 0
        self.logq_med = float("nan")
        self.est = None            # (x, y)
        self.cov = np.eye(2) * 1e4
        self._last_xy = None
        self._last_t = 0.0

        self.create_subscription(PoseStamped, self.pose_topic,
                                 self.on_pose, 10)
        self.create_subscription(Float32MultiArray, self.gas_topic,
                                 self.on_gas, 10)
        self.create_subscription(Vector3Stamped, str(g("wind_topic")),
                                 self.on_wind, 10)
        if self.status_topic:
            self.create_subscription(UInt8MultiArray, self.status_topic,
                                     self.on_status, 10)

        self.pub_p = self.create_publisher(
            Marker, self.prefix + "/particles", 10)
        self.pub_e = self.create_publisher(
            MarkerArray, self.prefix + "/estimate", 10)
        self.pub_ell = self.create_publisher(
            Marker, self.prefix + "/ellipse", 10)
        self.pub_t = self.create_publisher(
            MarkerArray, self.prefix + "/truth", 10)
        self.pub_i = self.create_publisher(
            Float32MultiArray, self.prefix + "/info", 10)
        self.pub_hist = self.create_publisher(
            Marker, self.prefix + "/est_trail", 10)
        self.est_hist = []           # [(x, y, sigma)] 估计点历史，渐变色显示收敛过程

        self.create_timer(1.0 / float(g("rate")), self.publish_all)
        self.get_logger().info(
            "ste_estimator up: %d particles, prior x[%.0f,%.0f] y[%.0f,%.0f], "
            "sigma_log=%.2f, wind=(%.2f,%.2f)"
            % (self.n, self.xr[0], self.xr[1], self.yr[0], self.yr[1],
               self.sig_log, self.wind[0], self.wind[1]))
        self.get_logger().info(
            "input: gas=%s pose=%s status=%s species=%s%s"
            % (self.gas_topic, self.pose_topic,
               self.status_topic or "(none)", self.species_sel,
               " [SENSOR MODEL]" if self.gas_topic.endswith("/gas_meas")
               else " [GROUND TRUTH]"))

    # ------------------------------------------------------------------
    def _inside_buildings(self, xy):
        m = np.zeros(len(xy), dtype=bool)
        for x0, x1, y0, y1 in self.obstacles:
            m |= ((xy[:, 0] > x0) & (xy[:, 0] < x1) &
                  (xy[:, 1] > y0) & (xy[:, 1] < y1))
        return m

    def _init_particles(self):
        need = self.n
        chunks = []
        for _ in range(200):
            cand = np.column_stack([
                self.rng.uniform(*self.xr, 4 * self.n),
                self.rng.uniform(*self.yr, 4 * self.n)])
            cand = cand[~self._inside_buildings(cand)]
            if len(cand):
                chunks.append(cand[:need])
                need -= len(chunks[-1])
            if need <= 0:
                break
        xy = np.vstack(chunks)[:self.n]
        if len(xy) < self.n:                      # 极端情况兜底
            pad = self.n - len(xy)
            xy = np.vstack([xy, np.column_stack([
                self.rng.uniform(*self.xr, pad),
                self.rng.uniform(*self.yr, pad)])])
        self.pos = xy
        self.logq = self.rng.uniform(*self.logq_r, self.n)
        self.w = np.full(self.n, 1.0 / self.n)
        self.logw = np.full(self.n, -math.log(self.n))

    # ------------------------------------------------------------------
    def on_pose(self, msg):
        self.pose = (msg.pose.position.x, msg.pose.position.y,
                     msg.pose.position.z)

    def on_wind(self, msg):
        u, v = msg.vector.x, msg.vector.y
        if math.hypot(u, v) > 0.2:
            self.wind = (u, v)

    def on_status(self, msg):
        self._status = [int(v) for v in msg.data]

    def on_gas(self, msg):
        if self.pose is None or not len(msg.data):
            return
        now = time.time()
        px, py, pz = self.pose

        # 相关采样判定：没挪窝的重复采样不算独立证据
        corr = True
        if self._last_xy is not None:
            corr = math.hypot(px - self._last_xy[0],
                              py - self._last_xy[1]) < self.corr_dist
        if corr and (now - self._last_t) < self.corr_gap:
            self.n_skipped += 1
            return

        # 最小更新间隔（默认 0 = 关闭，保持旧行为）
        if self.min_dt > 0.0 and self._last_t > 0.0 \
                and (now - self._last_t) < self.min_dt:
            self.n_skipped += 1
            return

        data = list(msg.data)
        labels = [dm.label for dm in msg.layout.dim]

        # 物种选择：auto 保留旧的 argmax；指定物种时只读该通道。
        # 加了噪声与饱和之后 argmax 会系统性选错 —— 饱和在 100 ppm 的
        # H2S 会输给真值 120 ppm 的 NH3，即使飞机就在 H2S 羽流里。
        if self.species_sel == "auto":
            k = int(np.argmax(data))
        elif self.species_sel in labels:
            k = labels.index(self.species_sel)
        else:
            if not self._warned_species:
                self.get_logger().error(
                    "species %s not in %s; gas messages ignored"
                    % (self.species_sel, labels))
                self._warned_species = True
            return

        self.cobs = float(data[k])
        self.species = labels[k] if k < len(labels) else "?"

        # 0=OK 1=BELOW_LOD 2=SATURATED 3=INVALID，顺序与 gas_meas 一致
        sat = False
        if self._status is not None and k < len(self._status):
            sat = (self._status[k] == 2)

        dt = (now - self._last_t) if self._last_t > 0.0 else self.min_dt
        dt = float(min(max(dt, 1e-3), 600.0))

        self._update(px, py, pz, self.cobs, corr, sat=sat, dt=dt)
        self._last_xy = (px, py)
        self._last_t = now
        self.n_updates += 1
        if self.n_updates % 10 == 1 and self.est is not None:
            err = ""
            if self.truth:
                dmin = min(math.hypot(self.est[0] - sx, self.est[1] - sy)
                           for _n, sx, sy in self.truth)
                err = " truth_dist=%.1fm" % dmin
            self.get_logger().info(
                "update #%d corr=%s est=(%.1f,%.1f) sigma=%.1fm ess=%.0f%% "
                "Q10^%.1f %s=%.0fppm%s"
                % (self.n_updates, corr, self.est[0], self.est[1], self.sigma(),
                   100.0 / float(np.sum(self.w ** 2)) / self.n,
                   self.logq_med, self.species, self.cobs, err))

    # ------------------------------------------------------------------
    def _update(self, px, py, pz, cobs, corr=False, sat=False, dt=None):
        u, v = self.wind
        spd = max(math.hypot(u, v), self.u_min)
        wu, wv = u / math.hypot(u, v), v / math.hypot(u, v)

        dx = px - self.pos[:, 0]
        dy = py - self.pos[:, 1]
        xd = np.maximum(dx * wu + dy * wv, 0.5)
        yc = -dx * wv + dy * wu

        sy = self.a * np.power(xd, self.ey)
        sz = np.maximum(self.c * np.power(xd, self.ez), self.sz_floor)
        q = np.power(10.0, self.logq)
        dz = pz - self.h_src

        conc = (q / (2.0 * math.pi * spd * sy * sz)
                * np.exp(-0.5 * (yc / sy) ** 2)
                * np.exp(-0.5 * (dz / sz) ** 2))

        # 双端删失似然：
        #   饱和     -> 只知道"不低于 range_max"，只罚"预测低于量程"
        #   有效读数 -> 相对误差
        #   低于 LOD -> 只罚"预测超过检出限"
        if sat:
            r = np.maximum(0.0, np.log10((self.range_max + self.c_bg)
                                         / (conc + self.c_bg)))
        elif cobs >= self.lod_ppm:
            r = (np.log10(conc + self.c_bg)
                 - math.log10(cobs + self.c_bg))
        else:
            r = np.maximum(0.0, np.log10((conc + self.c_bg)
                                         / (self.lod_ppm + self.c_bg)))
        r = np.clip(r, -6.0, 6.0)
        sig = self.sig_log * (self.corr_disc if corr else 1.0)

        # 对数域 + 指数遗忘：L_total = prod l_k^(gamma^(n-k))。
        # 全历史累积会把 5 Hz x 180 s 的 900 次更新当成 900 条独立证据，
        # sigma 按 1/sqrt(N) 假性收缩（docs/14 的 10 m vs 偏 30 m）。
        # forget_tau <= 0 时 gamma = 1，与旧版逐位一致。
        if self.forget_tau > 0.0 and dt is not None:
            gamma = math.exp(-float(dt) / self.forget_tau)
        else:
            gamma = 1.0

        self.logw = gamma * self.logw - 0.5 * (r / sig) ** 2
        self.logw -= self.logw.max()                 # 防 exp 下溢
        w = np.exp(self.logw)
        s = float(w.sum())
        if not np.isfinite(s) or s <= 0.0:
            self.logw = np.full(self.n, -math.log(self.n))
            self.w = np.full(self.n, 1.0 / self.n)   # 兜底：退回均匀
            return
        self.w = w / s

        ess = 1.0 / float(np.sum(self.w ** 2))
        self._since_resample += 1
        if ess < 0.5 * self.n and self._since_resample >= self.resample_every:
            self._resample(ess)
            self._since_resample = 0

        self.est = (float(self.w @ self.pos[:, 0]),
                    float(self.w @ self.pos[:, 1]))
        dxy = self.pos - np.array(self.est)
        self.cov = (dxy * self.w[:, None]).T @ dxy
        sel = self.logq[self.w > 0.5 / self.n]
        self.logq_med = float(np.median(sel)) if len(sel) else float("nan")

    def _resample(self, ess):
        n = self.n
        positions = (self.rng.random() + np.arange(n)) / n
        cs = np.cumsum(self.w)
        cs[-1] = 1.0
        idx = np.searchsorted(cs, positions)
        idx = np.clip(idx, 0, n - 1)
        self.pos = self.pos[idx]
        self.logq = self.logq[idx]
        # 抖动随有效粒子数衰减：ESS 越低说明越需要探索
        scale = self.rough_xy * (0.5 + ess / n)
        self.pos = self.pos + self.rng.normal(0.0, scale, self.pos.shape)
        self.pos[:, 0] = np.clip(self.pos[:, 0], *self.xr)
        self.pos[:, 1] = np.clip(self.pos[:, 1], *self.yr)
        self.logq = np.clip(self.logq + self.rng.normal(0.0, self.rough_lq, n),
                            *self.logq_r)
        self.w = np.full(n, 1.0 / n)
        self.logw = np.full(n, -math.log(n))

    # ------------------------------------------------------------------
    def publish_all(self):
        stamp = self.get_clock().now().to_msg()
        self._publish_particles(stamp)
        self._publish_estimate(stamp)
        self._publish_ellipse(stamp)
        self._publish_est_trail(stamp)
        if self.show_truth:
            self._publish_truth(stamp)
        self._publish_info()

    def _publish_est_trail(self, stamp):
        """估计点历史轨迹：颜色越亮越新，直观显示溯源收敛过程。"""
        if self.est is not None:
            sig = self.sigma()
            if not self.est_hist or \
                    math.dist(self.est, self.est_hist[-1][:2]) > 0.3:
                self.est_hist.append((float(self.est[0]), float(self.est[1]),
                                      sig))
                if len(self.est_hist) > 400:
                    self.est_hist.pop(0)
        mk = Marker()
        mk.header.frame_id = self.frame
        mk.header.stamp = stamp
        mk.ns = "ste_est_trail"
        mk.id = 7
        mk.type = Marker.LINE_STRIP
        mk.action = Marker.ADD
        mk.pose.orientation.w = 1.0
        mk.scale.x = 0.5
        mk.lifetime.nanosec = 3_000_000_000
        n = len(self.est_hist)
        for i, (x, y, _s) in enumerate(self.est_hist):
            t = i / max(n - 1, 1)          # 0=最早 1=最新
            mk.points.append(Point(x=x, y=y, z=1.2))
            mk.colors.append(ColorRGBA(r=1.0, g=0.25 + 0.6 * t,
                                       b=0.9 - 0.75 * t,
                                       a=0.25 + 0.70 * t))
        self.pub_hist.publish(mk)

    def _publish_particles(self, stamp):
        mk = Marker()
        mk.header.frame_id = self.frame
        mk.header.stamp = stamp
        mk.ns = "ste_particles"
        mk.id = 1
        mk.type = Marker.POINTS
        mk.action = Marker.ADD
        mk.pose.orientation.w = 1.0
        mk.scale.x = mk.scale.y = 0.7
        mk.scale.z = 0.05
        mk.lifetime.nanosec = 3_000_000_000

        wn = self.w / max(self.w.max(), 1e-12)
        for (x, y), a in zip(self.pos, wn):
            mk.points.append(Point(x=float(x), y=float(y), z=0.8))
            mk.colors.append(ColorRGBA(r=1.0, g=0.55 - 0.35 * a,
                                       b=0.15, a=0.25 + 0.65 * float(a)))
        self.pub_p.publish(mk)

    def _publish_estimate(self, stamp):
        arr = MarkerArray()
        if self.est is None:
            return
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = stamp
        m.ns = "ste_estimate"
        m.id = 1
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = \
            float(self.est[0]), float(self.est[1]), 1.0
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 3.2
        m.color = ColorRGBA(r=1.0, g=0.15, b=0.15, a=0.85)
        m.lifetime.nanosec = 3_000_000_000
        arr.markers.append(m)

        t = Marker()
        t.header.frame_id = self.frame
        t.header.stamp = stamp
        t.ns = "ste_estimate"
        t.id = 2
        t.type = Marker.TEXT_VIEW_FACING
        t.action = Marker.ADD
        t.pose.position.x, t.pose.position.y = float(self.est[0]), float(self.est[1])
        t.pose.position.z = 5.5
        t.pose.orientation.w = 1.0
        t.scale.z = 3.0
        t.color = ColorRGBA(r=1.0, g=0.85, b=0.35, a=1.0)
        t.text = "src %.1f,%.1f  +-%.1fm  %s %.0fppm  #%d upd" % (
            self.est[0], self.est[1], self.sigma(), self.species, self.cobs,
            self.n_updates)
        t.lifetime.nanosec = 3_000_000_000
        arr.markers.append(t)
        self.pub_e.publish(arr)

    def sigma(self):
        return float(math.sqrt(max(0.5 * float(np.trace(self.cov)), 0.0)))

    def _publish_ellipse(self, stamp):
        mk = Marker()
        mk.header.frame_id = self.frame
        mk.header.stamp = stamp
        mk.ns = "ste_ellipse"
        mk.id = 5
        mk.type = Marker.LINE_STRIP
        mk.action = Marker.ADD
        mk.pose.orientation.w = 1.0
        mk.scale.x = 0.35
        mk.color = ColorRGBA(r=1.0, g=0.35, b=0.35, a=0.9)
        mk.lifetime.nanosec = 3_000_000_000

        if self.est is not None:
            evals, evecs = np.linalg.eigh(self.cov)
            evals = np.maximum(evals, 0.0)
            t = np.linspace(0.0, 2.0 * math.pi, 49)
            circle = np.column_stack([np.cos(t), np.sin(t)])
            pts = (circle * np.sqrt(evals)) @ evecs.T         # 1σ 椭圆
            for p in pts:
                mk.points.append(Point(x=float(self.est[0] + p[0]),
                                       y=float(self.est[1] + p[1]), z=0.9))
        self.pub_ell.publish(mk)

    def _publish_truth(self, stamp):
        arr = MarkerArray()
        for i, (nm, x, y) in enumerate(self.truth):
            rgb = TRUTH_RGB.get(nm, (1.0, 1.0, 1.0))
            m = Marker()
            m.header.frame_id = self.frame
            m.header.stamp = stamp
            m.ns = "ste_truth"
            m.id = 10 + i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, 1.0
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 2.0
            m.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=0.35)
            arr.markers.append(m)

            t = Marker()
            t.header.frame_id = self.frame
            t.header.stamp = stamp
            t.ns = "ste_truth"
            t.id = 20 + i
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x, t.pose.position.y, t.pose.position.z = x, y, 4.0
            t.pose.orientation.w = 1.0
            t.scale.z = 2.2
            t.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=0.9)
            t.text = "真值 " + nm
            arr.markers.append(t)
        self.pub_t.publish(arr)

    def _publish_info(self):
        msg = Float32MultiArray()
        msg.layout = MultiArrayLayout()
        labels = ["est_x", "est_y", "sigma_m", "ess", "n_updates",
                  "log10Q", "species_id", "cobs"]
        if self.species_sel == "auto":
            sid = 0.0
            for i, nm in enumerate(("H2S", "NH3", "SO2")):
                if self.species == nm:
                    sid = float(i)
        else:
            try:
                sid = float(("H2S", "NH3", "SO2").index(self.species_sel))
            except ValueError:
                sid = -1.0
        vals = [float("nan"), float("nan"), float("nan"), 0.0,
                float(self.n_updates), self.logq_med, sid, float(self.cobs)]
        if self.est is not None:
            vals[0], vals[1] = self.est[0], self.est[1]
            vals[2] = self.sigma()
        vals[3] = float(1.0 / float(np.sum(self.w ** 2)) / self.n)
        msg.data = vals
        msg.layout.dim = [MultiArrayDimension(label=lb, size=1, stride=1)
                          for lb in labels]
        self.pub_i.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SteEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
