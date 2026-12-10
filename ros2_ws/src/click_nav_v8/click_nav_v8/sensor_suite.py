#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sensor_suite.py -- 给每一台机器人（Go2 / 两架 x500）装上传感器数学模型。

WHY 单独一个节点，而不是塞进 click_nav_node
    click_nav_node 的职责是"规划 + 速度下发"，一个 tick 里混进泵延迟滤波和
    OU 噪声会把它变成一个 900 行的上帝对象。传感器独立成节点后：
      · 想关掉传感器只改 launch 一个参数，导航链路逐字节不变；
      · 三台机器人可以用不同的 seed / profile 做对照实验；
      · 数学模型直接复用 plume_bringup/sensor_model.py，不存在"仿真一套、离线一套"。

四类传感器（每台都有）
    1) 气体：MultiSpeciesSensorBank —— 采样泵纯延迟 t_pump -> 不对称一阶（rise/fall
       双 tau）-> 增益与量程饱和 -> LOD 双阈值滞回 -> OU 有色噪声 + 慢漂移。
    2) 风速计：WindSensorModel —— 速度 / 方向 / 垂直三通道各自 OU，互不串扰。
    3) 里程计：自写的 Gaussian + 慢偏置，输出 /<平台>/odom_noisy
       （真值 /<平台>/odom 不动，STE 之类需要真值的下游不受影响）。
    4) 安装位置：传感器不在机体原点，用 z_offset 抬到进气口高度（狗 0.35 m /
       机 0.15 m 腹部挂载），并发布 /<平台>/pose_eff 作为"实际采样点"。

气体真值从哪来（gas_source）
    gaden      调 gaden_player 的 /odor_value 服务，拿 OpenFOAM 风场 + GADEN 拉格朗日
               粒子扩散算出来的真实浓度。这是**唯一和 CFD 一致**的选项：高斯模型用
               均匀 4 m/s 风，而 OpenFOAM 在厂房背风面实测只有 0.3 m/s，羽流形态差别很大。
    synthetic  内置高斯烟羽，三源坐标照抄 GADEN 的 sim.yaml：
                 H2S (24.0, 25.0, 0.9) / NH3 (26.0, 93.198, 4.5) / SO2 (62.2, 34.6, 1.6)
               不跑 GADEN 也有读数，适合先看传感器行为（量级偏大、扩散偏慢）。
    topic      订阅 <gas_topic>（Float32MultiArray，顺序同 --species）。
               注意：gaden_player 不发浓度话题，它只发 Marker + 提供两个服务，
               所以这条路要自己写中转节点，正常用 gaden 就行。
    none       只跑噪声与延迟，真值恒 0（用来验证 LOD 与零点漂移）。

GADEN 通道顺序怎么对（重要）
    /odor_value 返回 gas_type = ['propanol','methane','chlorine'] —— 这是 GADEN 的
    gasType 枚举名（只决定浮力项用的比重），**不是真实气体**。真实物种只能从
    scene1.yaml 的 simulations 列表顺序读：第 i 个 sim 目录就是第 i 个通道。
    本节点启动时解析该 yaml（sim_s1_h2s -> H2S），把 --species 里的物种映射到通道。

话题（全部在 /<平台>/ 下）
    发布  gas_meas / gas_true / status / detection_species
         wind_meas / pose_eff / odom_noisy / sensor_diag / sensor_marker
    订阅  <odom_topic>（默认 /<平台>/odom）

用法
    ros2 run click_nav_v8 sensor_suite --platform b2 --kind dog --root <share>
    ros2 run click_nav_v8 sensor_suite --platform uav1 --kind drone --profile ideal
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import sys

import numpy as np
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32MultiArray, Int32MultiArray, String
from visualization_msgs.msg import Marker, MarkerArray

from plume_bringup.sensor_model import (STATUS_NAMES, MultiSpeciesSensorBank,
                                        WindConfig, WindSensorModel,
                                        make_species_config)

from click_nav_v8 import gas_registry

# gaden_msgs 只在 source 了 gaden_ws 的环境里才有。做成软依赖：
# 没装 GADEN 的机器上 --gas-source gaden 会明确报错，其余模式照常工作。
try:
    from gaden_msgs.srv import GasPosition, WindPosition
    _HAS_GADEN = True
except Exception:                                    # noqa: BLE001
    GasPosition = None
    WindPosition = None
    _HAS_GADEN = False

# GADEN v8 三个源的真实坐标（照抄 simulations/sim_s*/sim.yaml 的 position）
SOURCES = [
    # species, x, y, z, ppm_center * filaments_per_sec（决定下游浓度量级）
    ("H2S", 24.0, 25.0, 0.9, 100.0 * 130.0),
    ("NH3", 26.0, 93.198, 4.5, 90.0 * 90.0),
    ("SO2", 62.2, 34.6, 1.6, 100.0 * 70.0),
]
WIND_UV = (2.83, 2.83)      # 世界系风矢量（4.0 m/s，西南来风）

# 地图遮挡器（gas_registry.MapOccluder）。None = 不加遮挡，退化成"无建筑"的解析场。
# 由 main() 依据 --gas-scenario 挂上；必须在 PlatformSensor 构造前赋值，
# 因为 SyntheticPlume 在构造函数里就把 SOURCES/WIND_UV 读走了。
MAP_OCCLUDER = None


def set_sources(spec: str) -> None:
    """--sources "species:x,y,z,Q;..." 覆盖 SOURCES（v4 场地用）。

    SOURCES 那三个坐标是 GADEN v8 工程（100 m x 100 m，原点在西南角）里的真实
    源位置。换成 v4 场地（100 m x 80 m，原点在场地正中）以后，y=93.198 直接跑到
    围墙外，合成羽流会有一半落在世界上空 —— 所以场景切换时必须能改坐标。
    Q 的量级保持 v8 那套（ppm_center * filaments_per_sec）不变，只换位置，
    这样下游 ppm 的读数范围不用重新标定。
    """
    global SOURCES
    out = []
    for item in str(spec).split(";"):
        item = item.strip()
        if not item:
            continue
        name, rest = item.split(":", 1)
        vals = [float(v) for v in rest.split(",")]
        if len(vals) != 4:
            raise ValueError(f"--sources 每项要 x,y,z,Q 四个数：{item}")
        out.append((name.strip(), vals[0], vals[1], vals[2], vals[3]))
    if out:
        SOURCES = out


def _scene_channel_map(scene_yaml, want):
    """解析 GADEN 的 scene yaml，得到「--species 第 i 个 -> 第几个 channel」。

    scene1.yaml：
        simulations:
          - sim: sim_s1_h2s
            gas_color: [1.00, 0.15, 0.15]
          - sim: sim_s2_nh3
          - sim: sim_s3_so2

    gaden_player 按这个列表顺序把各 sim 的浓度塞进 concentration[i]，而 gas_type
    返回的是 sim.yaml 里 gasType 对应的枚举名（propanol / methane / chlorine），
    拿那个名字永远匹配不上 H2S/NH3/SO2。所以只能读目录名 sim_s1_h2s -> h2s。

    返回 None 表示 yaml 读不到，调用方降级成「通道 i 就是 want[i]」。
    """
    if not scene_yaml or not os.path.isfile(scene_yaml):
        return None
    try:
        with open(scene_yaml, encoding="utf-8") as fh:
            text = fh.read()
    except OSError:
        return None
    sims = re.findall(r"^\s*-\s*sim:\s*(\S+)\s*$", text, re.M)
    if not sims:
        return None
    got = []
    for d in sims:
        m = re.search(r"_([A-Za-z0-9]+)$", d)        # sim_s1_h2s -> h2s
        got.append(m.group(1).upper() if m else "")
    idx = []
    for w in want:
        wu = w.upper()
        idx.append(got.index(wu) if wu in got else -1)
    return idx


class GadenClient:
    """按点位向 gaden_player 查询三物种浓度真值（异步，绝不阻塞 tick）。

    WHY 用服务而不是话题：gaden_player 只发 Marker（/Gas_Distribution，且 scale
    写死 0.035 m），不发任何浓度数值话题。它对外唯一的「查某点浓度」接口就是
    /odor_value（third_party/gaden/gaden_player/src/simulation_player.cpp:99）。

    WHY 异步：tick 是 5 Hz 定时器。同步等一次往返在单点上只要几毫秒，但
    plume_viz 那种 9000 点批量查询要 100 ms 以上，同步会把 executor 整个卡住，
    连带里程计回调和发布一起停摆。call_async + done_callback 下，未回来的 tick
    直接用上一帧的值（GADEN 本身 0.5 Hz 推进，1 帧差完全可接受）。
    """

    def __init__(self, node, service, scene_yaml, want_species, wind_service=""):
        self.node = node
        self.want = list(want_species)
        self.ch_idx = _scene_channel_map(scene_yaml, self.want)
        self.mapped = self.ch_idx is not None
        if not self.mapped:
            self.ch_idx = list(range(len(self.want)))
        self.value = np.zeros(len(self.want))
        self.wind = np.zeros(3)                      # u, v, w  m/s（OpenFOAM 场）
        self._busy = False
        self._wbusy = False
        self.n_ok = 0
        self.n_fail = 0
        self.wind_ok = 0
        self._cli = node.create_client(GasPosition, service)
        # 风速也要读同一份 OpenFOAM 风场：厂房背风面实测 0.3 m/s，来风 4 m/s。
        # 如果气体按 0.3 扩散、风速计却报 4.0，两路数据就自相矛盾了。
        self._wcli = None
        if wind_service and WindPosition is not None:
            self._wcli = node.create_client(WindPosition, wind_service)
        desc = ", ".join(
            "%s<-%s" % (w, ("ch%d" % c) if c >= 0 else "无源")
            for w, c in zip(self.want, self.ch_idx))
        node.get_logger().info(
            "GADEN 真值源 %s  映射[%s]  %s  风=%s"
            % (service, desc, "scene 已解析" if self.mapped else "scene 未解析，按顺序直连",
               wind_service or "关"))

    def ready(self) -> bool:
        return bool(self._cli.service_is_ready())

    def request(self, pt):
        self._request_gas(pt)
        self._request_wind(pt)

    def _request_gas(self, pt):
        if self._busy or not self._cli.service_is_ready():
            return
        req = GasPosition.Request()
        req.x = [float(pt[0]), ]
        req.y = [float(pt[1]), ]
        req.z = [float(pt[2]), ]
        self._busy = True
        self._cli.call_async(req).add_done_callback(self._done)

    def _request_wind(self, pt):
        if self._wcli is None or self._wbusy or not self._wcli.service_is_ready():
            return
        req = WindPosition.Request()
        req.x = [float(pt[0]), ]
        req.y = [float(pt[1]), ]
        req.z = [float(pt[2]), ]
        self._wbusy = True
        self._wcli.call_async(req).add_done_callback(self._done_wind)

    def _done_wind(self, fut):
        self._wbusy = False
        try:
            resp = fut.result()
        except Exception:                            # noqa: BLE001
            return
        if resp is None or not resp.u:
            return
        self.wind = np.array([resp.u[0], resp.v[0], resp.w[0]], float)
        self.wind_ok += 1

    def _done(self, fut):
        self._busy = False
        try:
            resp = fut.result()
        except Exception:                            # noqa: BLE001
            self.n_fail += 1
            return
        if resp is None or not resp.positions:
            self.n_fail += 1
            return
        conc = list(resp.positions[0].concentration)
        for i, ch in enumerate(self.ch_idx):
            v = conc[ch] if 0 <= ch < len(conc) else 0.0
            # GADEN 对「格无数据/建筑内部」给 -1，物理上就是没有气体，按 0 处理。
            # 不 clip 会让负浓度进一阶滤波器，读数出现负 ppm。
            self.value[i] = v if v > 0.0 else 0.0
        self.n_ok += 1


class SyntheticPlume:
    """三源高斯烟羽（含地面反射）。只求量级与形态合理，不做 CFD。

    公式  C = Q / (2*pi*U*sy*sz) * exp(-dy^2/2sy^2) * [exp(-(z-H)^2/2sz^2) + exp(-(z+H)^2/2sz^2)]
    扩散  sy = 0.13*s + 0.6, sz = 0.09*s + 0.6 （Pasquill D 类的粗拟合）
    """

    def __init__(self, species):
        self.order = list(species)
        self.src = []
        for name, x, y, z, q in SOURCES:
            if name in self.order:
                self.src.append((self.order.index(name), np.array([x, y, z]), q))
        w = np.array(WIND_UV, float)
        self.u = float(np.linalg.norm(w))
        self.dir = w / self.u
        self.cross = np.array([-self.dir[1], self.dir[0]])   # 水平横向单位向量

    def ppm(self, p) -> np.ndarray:
        p = np.asarray(p, float)[:3]
        out = np.zeros(len(self.order), dtype=float)
        for idx, s, q in self.src:
            d = p - s
            s_down = d[0] * self.dir[0] + d[1] * self.dir[1]
            if s_down <= 0.0:
                continue                              # 源的上风向没有羽流
            dy = d[0] * self.cross[0] + d[1] * self.cross[1]
            sy = 0.13 * s_down + 0.6
            sz = 0.09 * s_down + 0.6
            base = q / (2.0 * math.pi * self.u * sy * sz)
            lateral = math.exp(-0.5 * (dy / sy) ** 2)
            vert = (math.exp(-0.5 * ((p[2] - s[2]) / sz) ** 2)
                    + math.exp(-0.5 * ((p[2] + s[2]) / sz) ** 2))
            val = base * lateral * vert
            # 建筑遮挡：沿"源 -> 探针"直线穿越占位体素的长度做 e^-kL 衰减。
            # 没有这一步，解析场与地图无关 —— 同一组源坐标在任何地图上读数
            # 都一样，换图就没有意义了（v8 有 GADEN 真值，v4 只能靠这个区分）。
            occ = MAP_OCCLUDER
            if occ is not None and occ.ok:
                val *= float(occ.transmission(s, p.reshape(1, 3))[0])
            out[idx] += val
        # 高斯尾部会算出 1e-32 这种纯下溢值：物理上等于 0，但塞进 Float32 会变成
        # denormal，下游 np.argmax / 日志都会难看。截到 1e-6（远低于任何 LOD）更干净。
        out[out < 1e-6] = 0.0
        return out


class PlatformSensor(Node):
    def __init__(self, args):
        super().__init__(f"sensor_suite_{args.platform}")
        self.a = args
        self.name = args.platform
        self.kind = args.kind

        self.species = [s.strip() for s in args.species.split(",") if s.strip()]
        self.bank = MultiSpeciesSensorBank(
            [make_species_config(s, args.profile) for s in self.species],
            seed=args.seed)
        self.wind_model = WindSensorModel(
            WindConfig(sigma_speed=args.wind_sigma_speed,
                       sigma_dir=args.wind_sigma_dir,
                       sigma_w=args.wind_sigma_w,
                       tau_noise=args.wind_tau_noise),
            seed=args.seed + 101)
        self.plume = SyntheticPlume(self.species) if args.gas_source == "synthetic" else None

        # GADEN 真值源：走 /odor_value 服务。service 还没起来时 gaden 为 None 之外
        # 的状态是「client 在、服务未就绪」，tick 里 request() 会自动跳过。
        self.gaden = None
        if args.gas_source == "gaden":
            if not _HAS_GADEN:
                raise RuntimeError(
                    "--gas-source gaden 需要 gaden_msgs；先 source "
                    "~/uav_dog_plume/gaden_ws/install/setup.bash")
            self.gaden = GadenClient(self, args.odor_service, args.gaden_scene,
                                     self.species, args.wind_service)

        self.pose = None
        self.last_t = 0.0
        self.odom_bias = np.zeros(3)
        self.odom_bias_t = 0.0
        self.rng = np.random.default_rng(args.seed + 7)
        self.true_conc = np.zeros(len(self.species))
        self.n_ticks = 0

        qos_latched = QoSProfile(depth=1)
        qos_latched.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self.create_subscription(Odometry, args.odom_topic, self.on_odom, 10)
        if args.gas_source == "topic" and args.gas_topic:
            self.create_subscription(Float32MultiArray, args.gas_topic, self.on_true, 10)

        t = f"/{self.name}"
        self.pub_gas = self.create_publisher(Float32MultiArray, f"{t}/gas_meas", 10)
        self.pub_true = self.create_publisher(Float32MultiArray, f"{t}/gas_true", 10)
        self.pub_status = self.create_publisher(Int32MultiArray, f"{t}/status", 10)
        self.pub_det = self.create_publisher(String, f"{t}/detection_species", 10)
        self.pub_wind = self.create_publisher(Vector3Stamped, f"{t}/wind_meas", 10)
        self.pub_pose_eff = self.create_publisher(PoseStamped, f"{t}/pose_eff", 10)
        self.pub_odom_noisy = self.create_publisher(Odometry, f"{t}/odom_noisy", 10)
        self.pub_diag = self.create_publisher(String, f"{t}/sensor_diag", 10)
        self.pub_marker = self.create_publisher(MarkerArray, f"{t}/sensor_marker", qos_latched)

        self.create_timer(1.0 / max(args.rate, 0.2), self.tick)
        self.create_timer(1.0, self.publish_marker)

        self.get_logger().info(
            "SENSOR_READY %s kind=%s profile=%s species=%s gas=%s seed=%d z+=%.2f"
            % (self.name, self.kind, args.profile, ",".join(self.species),
               args.gas_source, args.seed, args.z_offset))
        self.get_logger().info(
            "  tau_rise=%s t_pump=%.2fs range_max=%s det=%s"
            % ([round(c.tau_rise, 2) for c in self.bank.configs],
               self.bank.configs[0].t_pump,
               [c.range_max for c in self.bank.configs],
               [round(c.det_ppm, 2) for c in self.bank.configs]))

    # ---------------- 输入 ----------------
    def on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, p.z, yaw)
        self.publish_odom_noisy(msg)

    def on_true(self, msg: Float32MultiArray):
        v = list(msg.data)[:len(self.species)]
        if len(v) < len(self.species):
            v = v + [0.0] * (len(self.species) - len(v))
        self.true_conc = np.asarray(v, float)

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------------- 里程计噪声 ----------------
    def publish_odom_noisy(self, truth: Odometry):
        """高斯白噪声 + 60 s 相关时间的慢偏置。偏置模拟 IMU 零偏/轮速标定误差。"""
        if self.a.odom_sigma <= 0.0:
            return
        t = self.now_s()
        if t - self.odom_bias_t > 5.0:            # 偏置低频刷新，避免每帧重算
            self.odom_bias = self.rng.normal(0.0, self.a.odom_bias, 3)
            self.odom_bias_t = t
        m = Odometry()
        m.header = truth.header
        m.header.frame_id = "map"
        m.child_frame_id = f"{self.name}/base_link"
        m.pose.pose = truth.pose.pose
        m.pose.pose.position.x += float(self.odom_bias[0] + self.rng.normal(0, self.a.odom_sigma))
        m.pose.pose.position.y += float(self.odom_bias[1] + self.rng.normal(0, self.a.odom_sigma))
        m.pose.pose.position.z += float(self.odom_bias[2] + self.rng.normal(0, self.a.odom_sigma))
        m.twist = truth.twist
        self.pub_odom_noisy.publish(m)

    # ---------------- 主循环 ----------------
    def tick(self):
        if self.pose is None:
            return
        t = self.now_s()
        if t < self.last_t:                        # 仿真时间被重置
            self.bank.reset()
            self.wind_model.reset()
        self.last_t = t

        x, y, z, _ = self.pose
        sample = (x, y, z + self.a.z_offset)       # 进气口位置，不是机体原点

        if self.gaden is not None:
            # 异步查询：本 tick 用上一帧结果（≤200 ms 陈旧，GADEN 自己 0.5 Hz 推进）
            self.gaden.request(sample)
            self.true_conc = self.gaden.value.copy()
            # 风速也用同一份 OpenFOAM 场：厂房遮挡处只有 0.2-0.3 m/s，
            # 而空地上 3.2-4.0 m/s。硬编码 4 m/s 会让风速计与气体互相矛盾。
            wu, wv, ww = (float(v) for v in self.gaden.wind)
        else:
            wu, wv, ww = WIND_UV[0], WIND_UV[1], 0.0
            if self.plume is not None:
                self.true_conc = self.plume.ppm(sample)

        readings = self.bank.update(t, self.true_conc, np.asarray(sample))
        wind = self.wind_model.update(t, wu, wv, ww)

        self.pub_gas.publish(Float32MultiArray(
            data=[float(r.ppm) for r in readings]))
        self.pub_true.publish(Float32MultiArray(
            data=[float(v) for v in self.true_conc]))
        self.pub_status.publish(Int32MultiArray(
            data=[int(r.status) for r in readings]))

        # 检出物种：取第一个超检出限的通道
        det = ""
        for i, r in enumerate(readings):
            if r.status != 1 and r.ppm >= self.bank.configs[i].det_ppm:
                det = self.species[i]
                break
        self.pub_det.publish(String(data=det))

        ws = Vector3Stamped()
        ws.header.stamp = self.get_clock().now().to_msg()
        ws.header.frame_id = "map"
        ws.vector.x, ws.vector.y, ws.vector.z = float(wind.u), float(wind.v), float(wind.w)
        self.pub_wind.publish(ws)

        pe = PoseStamped()
        pe.header = ws.header
        pe.header.frame_id = "map"
        pe.pose.position.x, pe.pose.position.y, pe.pose.position.z = sample
        pe.pose.orientation.w = 1.0
        self.pub_pose_eff.publish(pe)

        self.n_ticks += 1
        if self.n_ticks % max(int(self.a.rate), 1) == 0:      # 1 Hz 诊断
            info = {
                "platform": self.name,
                "profile": self.a.profile,
                "gas": self.a.gas_source,
                "true": [round(float(v), 3) for v in self.true_conc],
                "meas": [round(float(r.ppm), 3) for r in readings],
                "status": [STATUS_NAMES.get(int(r.status), "?") for r in readings],
                "wind": round(float(wind.speed), 3),
                "wind_true": round(math.sqrt(wu * wu + wv * wv), 3),
                "wind_dir_deg": round(math.degrees(wind.direction), 1),
                "detected": det,
            }
            if self.gaden is not None:
                # 排查时先看这三个数：ready=False 说明 gaden_player 没起；
                # ok 一直不涨说明服务在但拒绝响应；fail 涨说明异常在回调里。
                info["gaden_ready"] = self.gaden.ready()
                info["gaden_ok"] = self.gaden.n_ok
                info["gaden_fail"] = self.gaden.n_fail
                info["wind_ok"] = self.gaden.wind_ok
            self.pub_diag.publish(String(data=json.dumps(info, ensure_ascii=False)))

    # ---------------- RViz 标记 ----------------
    def publish_marker(self):
        if self.pose is None:
            return
        x, y, z, _ = self.pose
        arr = MarkerArray()

        ball = Marker()
        ball.header.frame_id = "map"
        ball.header.stamp = self.get_clock().now().to_msg()
        ball.ns, ball.id = f"{self.name}_sensor", 0
        ball.type = Marker.SPHERE
        ball.action = Marker.ADD
        ball.pose.position.x, ball.pose.position.y = x, y
        ball.pose.position.z = z + self.a.z_offset
        ball.pose.orientation.w = 1.0
        # 尺寸随最高浓度变化：无味时 0.12 m，满量程 0.6 m
        peak = float(np.max(self.true_conc)) if len(self.true_conc) else 0.0
        frac = min(peak / max(self.bank.configs[0].range_max, 1e-6), 1.0)
        ball.scale.x = ball.scale.y = ball.scale.z = 0.12 + 0.48 * math.sqrt(frac)
        # 颜色跟最高的那个物种走（H2S 红 / NH3 蓝 / SO2 绿，与 GADEN scene 一致）
        palette = {"H2S": (1.0, 0.15, 0.15), "NH3": (0.15, 0.40, 1.0), "SO2": (0.15, 0.80, 0.30)}
        idx = int(np.argmax(self.true_conc)) if len(self.true_conc) else 0
        r, g, b = palette.get(self.species[idx], (0.9, 0.9, 0.9))
        ball.color.r, ball.color.g, ball.color.b, ball.color.a = r, g, b, 0.75
        arr.markers.append(ball)

        label = Marker()
        label.header = ball.header
        label.ns, label.id = f"{self.name}_sensor_text", 0
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x, label.pose.position.y = x, y
        label.pose.position.z = z + self.a.z_offset + 0.55
        label.pose.orientation.w = 1.0
        label.scale.z = 0.22
        label.color.r = label.color.g = label.color.b = 1.0
        label.color.a = 1.0
        # 只显示最高的那个物种：三个都写会占满屏幕，近距离根本没法看
        if len(self.true_conc):
            top = int(np.argmax(self.true_conc))
            label.text = f"{self.name} {self.species[top]} {self.true_conc[top]:.1f} ppm"
        else:
            label.text = self.name
        arr.markers.append(label)
        self.pub_marker.publish(arr)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--platform", required=True, help="b2 / uav1 / uav2")
    ap.add_argument("--kind", default="drone", choices=["dog", "drone"])
    ap.add_argument("--odom-topic", default="")
    ap.add_argument("--gas-source", default="synthetic",
                    choices=["gaden", "synthetic", "topic", "none"])
    ap.add_argument("--gas-topic", default="")
    ap.add_argument("--odor-service", default="/odor_value",
                    help="gaden_player 提供的浓度查询服务（gas_source=gaden 时用）")
    ap.add_argument("--wind-service", default="/wind_value",
                    help="gaden_player 提供的风速查询服务；空串=不查，用硬编码 4 m/s")
    ap.add_argument("--gaden-scene", default="",
                    help="scene1.yaml 路径；用它的 simulations 顺序把物种对到通道")
    ap.add_argument("--profile", default="ec",
                    choices=["ideal", "fast", "ec", "mox", "slow"],
                    help="ideal=全旁路(透传真值) fast=T90 5s ec=工业电化学(默认)")
    ap.add_argument("--species", default="H2S,NH3,SO2")
    ap.add_argument("--sources", default="",
                    help='覆盖合成羽流源坐标："H2S:x,y,z,Q;NH3:...";空=用内置 v8 三个源')
    ap.add_argument("--gas-scenario", default="",
                    help="config/gas_scenarios.json 里的场景名；给了就按它定引擎/源/风/遮挡，"
                         "优先于 --sources。空=沿用旧行为（内置 v8 三源）")
    ap.add_argument("--map-meta", default="",
                    help="当前地图的 static_navigation_map_*.json；给了才能做建筑遮挡")
    ap.add_argument("--root", default=os.environ.get("CLICK_NAV_ROOT", ""),
                    help="包 share 目录（定位 config/ 与 maps/）")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--rate", type=float, default=5.0)
    ap.add_argument("--z-offset", type=float, default=0.15,
                    help="进气口相对机体原点的抬高：狗 0.35 / 机 0.15")
    ap.add_argument("--wind-sigma-speed", type=float, default=0.10)
    ap.add_argument("--wind-sigma-dir", type=float, default=0.05)
    ap.add_argument("--wind-sigma-w", type=float, default=0.05)
    ap.add_argument("--wind-tau-noise", type=float, default=2.0)
    ap.add_argument("--odom-sigma", type=float, default=0.02,
                    help="里程计白噪声 m，0 = 关闭（默认发 odom_noisy）")
    ap.add_argument("--odom-bias", type=float, default=0.03,
                    help="里程计慢偏置标准差 m")
    args, _ = ap.parse_known_args(argv)
    if not args.odom_topic:
        args.odom_topic = f"/{args.platform}/odom"
    # 必须在 PlatformSensor 之前改：SyntheticPlume 在构造函数里就把坐标读走了
    if args.gas_scenario:
        # scenario 是唯一真源：引擎、源、风、遮挡全部由它决定，
        # 免得 launch 里一套坐标、这里一套坐标、plume_viz 又一套。
        scn = gas_registry.resolve(args.root, args.gas_scenario)
        gas_registry.apply_sources_to_callers(scn, sys.modules[__name__])
        args.gas_source = "gaden" if scn.get("engine") == "gaden" else "synthetic"
        if scn.get("gaden_scene") and not args.gaden_scene:
            args.gaden_scene = os.path.join(args.root, scn["gaden_scene"])
        if scn.get("occlusion"):
            meta = args.map_meta or os.path.join(args.root, scn.get("map_meta", ""))
            occ = gas_registry.MapOccluder(args.root, meta)
            globals()["MAP_OCCLUDER"] = occ
            scn["_occluder_ok"] = bool(occ.ok)
            scn["_occluder_err"] = getattr(occ, "err", "")
        # 还没 rclpy.init，用 print 走 launch 的 stdout 才可靠
        print("[sensor_suite] " + gas_registry.describe(scn)
              + f" sources={gas_registry.sources_spec(scn) or '(none)'}"
              + (f" occlusion_err={scn.get('_occluder_err')}"
                 if not scn.get("_occluder_ok") else ""),
              flush=True)
    elif args.sources:
        set_sources(args.sources)

    rclpy.init()
    node = PlatformSensor(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
