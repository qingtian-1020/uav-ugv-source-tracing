#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""click_nav_node.py -- 多平台点击导航节点（Gazebo 速度接口版）。

与 click_navigation 原版的差异（这是本文件存在的理由）

1) 去掉 OS 文件锁
   原版第 62 行按平台 flock 一把 /tmp/uav_dog_click_nav_<domain>_<platform>.lock，
   同平台起第二个实例会直接抛 BlockingIOError 崩掉；第 88/320/435 行还有一把
   跨平台的 mission 锁，保证"同一时刻只有一个运动任务"。
   本版两把锁全部删除：进程启动不再申请任何 flock，任务调度也不再抢占
   全局租约。多个平台因此可以同时处于 executing 状态。

2) 执行层换成速度接口，运动学照上游
   原版：狗 -> Unitree 步态 /control_input；机 -> PX4 Offboard /fmu/in/*。
   本项目：狗 -> gz VelocityControl /b2/cmd_vel；机 -> MulticopterVelocityControl
   /uavN/cmd_vel（水平分量是机体系，z 是世界竖直）。
   执行层不同，运动学必须同源：狗用 motion.DogMotion（0.30 m/s / 0.10 rad/s
   硬上限、brake-turn-drive 相位、倾角门限），机用 motion.FlightFollower
   （0.6 m/s 梯形、垂直 0.4 m/s、先竖直起飞再水平）。详见 motion.py 顶部注释。

3) 互斥改为软避让
   没有全局锁之后，两个平台可能同时规划到交叉路径。所以：
     · 规划期把其他平台的当前位置栅格化成障碍（半径 = 双方半径 + 余量）；
     · 执行期每个控制周期检查真实间距，不足就原地悬停/停车等待，
       而不是让任务失败。间距恢复后自动继续。
   这就是"能同时动，但不会撞"的机制，取代了原来的一把大锁。

安全设计（三层）
    物理层：静态地图净空膨胀 + 平台体积；空中平台强制 1.2-9.6 m 走廊。
    软件层：速度/高度限幅、软避让间距、任务超时、无进展看门狗。
    急停  ：/click_nav/estop 服务立即零速并标 cancelled；Ctrl+C 退出前也零速。
"""
import argparse
import collections
import concurrent.futures
import copy
import json
import math
import os
import signal
import sys
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit, parse_qs

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, Twist, WrenchStamped
from nav_msgs.msg import Odometry, Path as RosPath
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger

from . import fleet, nav_core, motion

CORS = {
    "Access-Control-Allow-Origin": "*",
    "Access-Control-Allow-Methods": "GET, POST, OPTIONS",
    "Access-Control-Allow-Headers": "Content-Type",
}


def finite(*values):
    return all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)


def json_safe(obj):
    """把 inf / nan 换成 None，让 snapshot 一定可以被 JSON 序列化。

    起因：`json.dumps(..., allow_nan=False)` 遇到 inf 会抛 ValueError，而这个
    ValueError 发生在定时器回调里 —— 整个 click_nav_node 直接退出，网页上看
    起来是"这台机器人凭空消失"，日志里却只有一段 async 栈。触发条件是竞态：
    odom 还没到、snapshot 里还留着 inf 占位值时，状态定时器先跑了一拍。

    与 world 无关，但换任何 world 都会重新掷一次骰子，所以在这里一次性堵死：
    非有限值一律降级成 null（网页端本来就按 null 处理"还没数据"）。
    """
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    if isinstance(obj, dict):
        return {k: json_safe(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [json_safe(v) for v in obj]
    return obj


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _route_len(points):
    """航路总长（m）。用于算"已经释放了多少米"给网页显示。"""
    return sum(math.dist(a[:3], b[:3]) for a, b in zip(points[:-1], points[1:]))


class PlatformNav(Node):
    def __init__(self, cfg, registry, root, map_meta=None):
        super().__init__("click_nav_" + cfg["name"])
        self.cfg = cfg
        self.name = cfg["name"]
        self.kind = cfg["kind"]
        self.dims = int(cfg.get("dims", 2))
        self.cmd_frame = cfg.get("cmd_frame", "world")
        self.root = Path(root)
        self.lock = threading.RLock()
        self.pool = concurrent.futures.ThreadPoolExecutor(max_workers=1)
        self.future = None
        self.cancel_event = threading.Event()
        self.pose = None                  # [x, y, z, yaw]
        # 速度估计的差分窗口（秒）。上游 0.30；gz 站立微抖大，见 on_odom 注释。
        self.ODOM_SPEED_WINDOW_S = 1.20
        self.pose_hist = collections.deque(maxlen=200)
        self.pose_seen = 0.0
        self.pose_stamp = 0.0
        self.task = None
        self.results = collections.OrderedDict()
        self.history = collections.deque(maxlen=40)
        self.follower = None
        # 运行期绕行重规划的状态。**不能放进 self.task**：task 要 json 序列化
        # 给网页，Future 不是可序列化对象，塞进去会让 /api/status 直接 500
        # （实测网页上三张卡片一起变空白）。
        self._replan = {"at": 0.0, "future": None, "tries": 0,
                        "attempts": 0, "who": "", "why": ""}
        # 逐段释放预约的节拍（上游"通过冲突航段后逐段释放"）。
        # 不释放 = 账本里永远是整条航路 = 别人必须等我彻底结束，三机只能串行。
        self._reserve_at = 0.0
        self._released_m = 0.0
        self.others = {}                  # name -> [x, y, z]
        self.others_seen = {}
        # 各平台的"航路意图"：{name: {route, speed, kind, state, seen}}。
        # 用来算 ETA —— 空间相交但到达时刻错开就不必排队（上游 timed_gap 的
        # 简化版，见 fleet.eta_meet）。空 dict 也能跑，判据自动退化。
        self.intents = {}
        self._intent_at = 0.0
        self._eta_at = 0.0
        self.min_gap = float(cfg.get("min_gap", 1.3))
        self.mission_start = 0.0
        self.progress_at = 0.0
        self.progress_pose = None
        self.progress_yaw = 0.0
        self.last_cmd = 0.0
        self.blocked_reason = ""
        # 翻倒看门狗：up_z = 机体 +z 轴在世界系里的 z 分量。
        # 1=正立 / 0=侧躺 / -1=倒扣。狗一旦倒扣，unitree 的 FSM 会在
        # stand 与 trot 之间空转，四条腿朝上永远站不起来，而任务会一直挂在
        # executing 上（实测 20 分钟原地不动、tilt 恒 3.13 rad）。
        self.up_z = 1.0
        self.flip_since = None
        self.flipped = False
        self.tilt_deg = 0.0
        self.tilt_rad = 0.0
        # 上游的 tilt 保护是 0.25 rad（约 14°）就停任务；这里再加一个"持续
        # 0.4 s"的滤波，避免落地弹跳/单帧噪声把正常行走打断。
        self.tilt_since = None
        self.odom_speed = 0.0
        self.odom_yaw_rate = 0.0
        # 四足载荷（牛顿）。go2_description 的 GAZEBO 分支自带 4 个
        # force_torque 传感器，bridge.yaml 桥成 WrenchStamped。
        # 上游 DogFeedback 用 `min(foot_loads) >= 6 N` 判"四条腿都踩实"，
        # 这是 support_s=0.35 真正成立的前提；没它就只剩"位移/转角归零"。
        self.foot_loads = None            # (FL, FR, RL, RR) 或 None
        self.foot_seen = 0.0              # 最近一次收到载荷的时刻（monotonic）
        self.foot_raw = {}                # 足名 -> (值, 时刻)
        self.foot_loads_off = False       # 传感器失灵后永久退回三项判稳
        self.foot_dead_since = None
        self.foot_watch_from = time.monotonic()
        self.foot_warned = False
        self.enabled = self.kind == "dog"
        self.trace_file = None
        # 轨迹与任务 JSON 写到 ~/.ros，不写进 install/share（重建后会被清掉，
        # 也不该污染安装目录）。需要换位置时设 CLICK_NAV_ARTIFACTS。
        self.logdir = (Path(os.environ.get(
            "CLICK_NAV_ARTIFACTS", str(Path.home() / ".ros" / "click_nav_artifacts")))
            / time.strftime("%Y%m%d_%H%M%S"))
        self.logdir.mkdir(parents=True, exist_ok=True)
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)

        p = cfg.get("profile", {})
        # map_meta：注册表顶层的 map.metadata 指向哪份地图元数据，就用哪份。
        # v8 场景的 platforms.json 没写 map 段，这里退回 None ->
        # GridMap 自己读 config/static_navigation_map_v8.json（老行为）。
        # v4 场景的 platforms_v4.json 写了 config/static_navigation_map_v4.json
        # （hxsdds/click_navigation 的 346x266x36 @0.3 m，origin -52,-40）。
        self.grid = nav_core.GridMap(self.root, p, metadata=map_meta)
        self.registry = registry

        # 航路预约账本（上游 fleet_coordination.py 的移植，见 fleet.py）。
        # 三个平台是三个进程，只能靠同机共享的 JSON 账本仲裁"谁的航路先占"。
        # session 用进程级随机串：重启后旧条目自动失配，不会互相卡死。
        self.session = uuid.uuid4().hex[:12]
        self.reservations = fleet.Reservations(
            os.environ.get("CLICK_NAV_FLEET_LEDGER",
                           str(Path.home() / ".ros" / "click_nav_fleet" / "reservations.json")),
            self.name, self.session, self.kind,
            kinds={k: v.get("kind", "drone") for k, v in registry.items()},
            # 本机标称速度：算 ETA 时的分母（狗的 0.30 与机的 0.60 差一倍，
            # 用同一个常数会把狗的到达时刻算早一倍）。
            speed=float(cfg.get("speed", 0.6)))

        # 速度闭环层（velocity_trim）插在中间：本节点发"原始指令"到 _raw，
        # trim 拿 odom 实测速度补差后发到真正的执行层话题。配置里没写
        # cmd_topic_raw 的（老配置）就直连执行层，行为与改造前一致。
        self.pub_cmd = self.create_publisher(
            Twist, cfg.get("cmd_topic_raw") or cfg["cmd_topic"], 10)
        self.pub_enable = (self.create_publisher(Bool, cfg["enable_topic"], 10)
                           if cfg.get("enable_topic") else None)
        self.pub_status = self.create_publisher(String, f"/{self.name}/click_nav/status", 10)
        self.pub_pose = self.create_publisher(PoseStamped, f"/{self.name}/click_nav/pose", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_path = self.create_publisher(RosPath, f"/{self.name}/click_nav/path", latched)
        self.create_subscription(Odometry, cfg["odom_topic"], self.on_odom, 10)
        # 四足载荷：只有狗有。话题名来自 models/ 与 go2_description 的
        # force_torque 传感器名（<足>_foot_force），bridge.yaml 里
        # 桥成 geometry_msgs/WrenchStamped 到 /b2/<足>_foot_force。
        if self.kind == "dog":
            self.foot_topics = [f"/{self.name}/{foot}_foot_force"
                                for foot in ("FL", "FR", "RL", "RR")]
            for topic, foot in zip(self.foot_topics, ("FL", "FR", "RL", "RR")):
                self.create_subscription(
                    WrenchStamped, topic,
                    lambda msg, f=foot: self.on_foot_force(f, msg), 10)
        self.create_subscription(PointStamped, f"/{self.name}/clicked_point", self.on_clicked, 10)
        self.create_subscription(PoseStamped, f"/{self.name}/goal_pose", self.on_goal, 10)
        self.create_subscription(PoseStamped, f"/{self.name}/preview_goal", self.on_preview_goal, 10)
        self.create_subscription(PoseStamped, f"/{self.name}/execute_goal", self.on_execute_goal, 10)
        self.create_service(Trigger, f"/{self.name}/click_nav/preview", self.srv_preview)
        self.create_service(Trigger, f"/{self.name}/click_nav/execute", self.srv_execute)
        self.create_service(Trigger, f"/{self.name}/click_nav/cancel", self.srv_cancel)
        self.create_service(Trigger, f"/{self.name}/click_nav/estop", self.srv_estop)

        # 订阅所有其他平台的里程计（避让与规划障碍都用它）
        self.subs = []
        for other, ocfg in registry.items():
            if other == self.name:
                continue
            self.subs.append(self.create_subscription(
                Odometry, ocfg["odom_topic"],
                lambda msg, who=other: self.on_other(who, msg), 10))

        # 航路意图广播：每台把自己"剩余航路 + 标称速度"发到一条公共话题，
        # 别人据此算 ETA。用 JSON 而不是新建 msg 包 —— 少一个要编译的接口，
        # 而且 `ros2 topic echo /click_nav/fleet_intent` 直接可读，排查方便。
        self.pub_intent = self.create_publisher(String, "/click_nav/fleet_intent", 10)
        self.create_subscription(String, "/click_nav/fleet_intent", self.on_intent, 10)

        self.create_timer(0.05, self.tick, clock=self.wall_clock)
        self.create_timer(0.2, self.publish_status, clock=self.wall_clock)
        # 刻意不在启动时使能：地面上电机转起来，4 m/s 的西南风会把它推着滑走
        # （实测地面等待 26 s 漂了 4 m）。使能只在任务开始与空中悬停时发生，
        # 落地后立刻关闭。
        self.hold_target = None
        self.landing = False
        self.land_start = 0.0
        self.land_xy = (0.0, 0.0)
        # 空转时的参考点：用来判断"没人管的时候是不是在漂"（见 tick 的兜底）。
        self.idle_ref = None

    # ---------------- 输入 ----------------
    def on_odom(self, msg):
        p = msg.pose.pose.position
        if not finite(p.x, p.y, p.z):
            return
        q = msg.pose.pose.orientation
        # 机体 +z 轴转到世界系后的 z 分量。四元数把 (0,0,1) 转一下只剩这一项，
        # 不需要三角函数：1 正立、0 侧躺、-1 倒扣。
        up_z = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        tw = msg.twist.twist
        yaw = yaw_of(msg.pose.pose.orientation)
        now_m = time.monotonic()
        with self.lock:
            self.pose = [p.x, p.y, p.z, yaw]
            self.pose_seen = now_m
            self.pose_stamp = time.time()
            self.up_z = max(-1.0, min(1.0, up_z))
            self.tilt_deg = round(math.degrees(math.acos(self.up_z)), 1)
            self.tilt_rad = math.acos(self.up_z)
            # 上游 DogFeedback.speed 是**位姿差分**出来的，不是 odom.twist：
            # 四足在摆动相里机体本身在抖，twist 常态就有 0.1 m/s 量级的噪声，
            # 用它做"站稳了吗"的判据会让每次支撑确认多等好几秒
            # （实测 180° 掉头从 31 s 拖到 160 s）。这里按上游的做法，
            # 用窗口内的位移/转角差分。
            #
            # 窗口取 1.20 s 而不是上游的 0.30 s（仿真适配）：gz 的 Go2 站立时
            # 四条腿仍在 trot，base 有 ±3 cm 量级的高频微抖，0.3 s 差分会被
            # 放大成 0.09-0.20 m/s 的假速度（位置 68 s 只挪 0.51 m），
            # `speed < .05` 于是长期不成立、狗在 brake 里空等。
            # 门限 0.05 是"站稳"的语义，**不动**；只把估计窗口拉长做低通。
            # 实测 3 次 3 m 掉头，brake 内 settled 成立率从 37.6/58.3/64.1 %
            # 提到 92.2/94.1/92.4 %。真实行进 0.30 m/s 在 1.2 s 窗口里仍是
            # 0.30，不会被误判成已停。
            self.pose_hist.append((now_m, p.x, p.y, yaw))
            while len(self.pose_hist) > 3 and now_m - self.pose_hist[0][0] > self.ODOM_SPEED_WINDOW_S:
                self.pose_hist.popleft()
            oldest = self.pose_hist[0]
            span = now_m - oldest[0]
            if span > 0.05:
                self.odom_speed = math.hypot(p.x - oldest[1], p.y - oldest[2]) / span
                self.odom_yaw_rate = nav_core.wrap(yaw - oldest[3]) / span
            else:
                self.odom_speed = math.hypot(tw.linear.x, tw.linear.y)
                self.odom_yaw_rate = tw.angular.z
            self._watch_flip(self.pose_seen)

    # 上向量 z 低于此值 = 侧躺/倒扣；要连续 FLIP_GRACE_S 才判死，
    # 免得急停、落地弹跳、过减速带时的一次性姿态抖动被误报。
    FLIP_UP_Z = 0.30
    FLIP_GRACE_S = 2.0

    # 四足载荷的健康判据：奔跑中 2 s 内四足全部 < 1 N 说明桥断了/传感器没起，
    # 此时 `min(foot_loads) >= 6 N` 永远为假 —— 不处理会让狗无限站桩。
    FOOT_DEAD_N = 1.0
    FOOT_DEAD_S = 2.0

    def on_foot_force(self, foot, msg):
        """单足载荷 = 合力模长（N）。

        `gz-sim-forcetorque-system` 的 Wrench 在**传感器坐标系**里给力，
        对"有没有踩实"这个问题只要模长，不需要转到世界系；取模也避免了
        足端坐标系朝向不同带来的正负号问题。
        """
        f = msg.wrench.force
        load = math.sqrt(f.x * f.x + f.y * f.y + f.z * f.z)
        if not math.isfinite(load):
            return
        now_m = time.monotonic()
        with self.lock:
            self.foot_raw[foot] = (load, now_m)
            if len(self.foot_raw) == 4:
                # 只用最近 0.5 s 内还活着的足；超时的不更新，避免拿旧值当"踩实"
                vals = []
                for name in ("FL", "FR", "RL", "RR"):
                    v, t = self.foot_raw.get(name, (None, 0.0))
                    if v is None or now_m - t > 0.5:
                        break
                    vals.append(v)
                else:
                    self.foot_loads = tuple(vals)
                    self.foot_seen = now_m

    def _foot_loads_for_feedback(self, now_m):
        """给 DogFeedback 的 foot_loads；传感器没起来/失灵就返回 None。

        两个必须的兜底：
          · 任务开始后 3 s 还没收到任何载荷 → 桥没通，按上游可选语义跳过；
          · 收到过、但连续 FOOT_DEAD_S 全是 ~0 N → 传感器坏了，永久关掉
            这一项并留痕，否则 `settled` 永远为假、狗只会站桩。
        """
        if self.foot_loads_off:
            return None
        if self.foot_loads is None:
            # 启动后 3 s 还没凑齐四足载荷 → 桥没通/传感器没起。
            if now_m - max(self.foot_seen, self.foot_watch_from) > 3.0:
                if not self.foot_warned:
                    self.foot_warned = True
                    if self.task:
                        self.task["foot_loads_missing"] = True
                    self.get_logger().warning(
                        f"没收到四足载荷（{self.foot_topics[0]} 等），"
                        "支撑确认退回 speed+yaw_rate+tilt 三项")
            return None
        if max(self.foot_loads) < self.FOOT_DEAD_N:
            if self.foot_dead_since is None:
                self.foot_dead_since = now_m
            elif now_m - self.foot_dead_since > self.FOOT_DEAD_S:
                self.foot_loads_off = True
                if self.task:
                    self.task["foot_loads_disabled"] = True
                self.get_logger().error(
                    "四足载荷恒 0（传感器/桥异常），永久关闭载荷判据，"
                    "支撑确认退回三项")
                return None
        else:
            self.foot_dead_since = None
        return self.foot_loads

    def _watch_flip(self, now):
        """翻倒看门狗。判死之后：停指令、把在跑的任务判失败、拒绝新目标，
        并在 /api/status 里给出一个能解释原因的中文串。

        以前没有这一层，狗侧翻后任务永远是 executing，网页上只是"不动"，
        看不出是姿态问题还是掉线 —— 实测就这么静默卡了 20 分钟。
        """
        if self.up_z >= self.FLIP_UP_Z:
            self.flip_since = None
            if self.flipped:
                self.flipped = False
                self.blocked_reason = ""
                self.get_logger().info(
                    f"{self.get_name()} 姿态已恢复（tilt={self.tilt_deg}°），重新接受目标")
            return
        if self.flip_since is None:
            self.flip_since = now
            return
        if self.flipped or now - self.flip_since < self.FLIP_GRACE_S:
            return
        self.flipped = True
        reason = (f"平台已翻倒（倾角 {self.tilt_deg:.0f}°，"
                  f"需重启仿真才能复位）")
        self.blocked_reason = reason
        self.get_logger().error("FLIP " + reason)
        self.stop_all()
        if self.busy():
            self.finish("failed", reason)

    def on_other(self, who, msg):
        p = msg.pose.pose.position
        if not finite(p.x, p.y, p.z):
            return
        with self.lock:
            self.others[who] = [p.x, p.y, p.z]
            self.others_seen[who] = time.monotonic()

    def on_intent(self, msg):
        """接收别人的航路意图包（自己的也收，按 name 丢掉）。"""
        try:
            packet = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        who = packet.get("name")
        if not who or who == self.name:
            return
        with self.lock:
            self.intents[who] = {
                "kind": packet.get("kind", "drone"),
                "state": packet.get("state"),
                "speed": float(packet.get("speed") or 0.6),
                "route": packet.get("route") or [],
                "seen": time.monotonic(),
            }

    def _publish_intent(self):
        """广播自己的剩余航路。只在真在跑的时候带 route，其余时候只报状态。

        不带整条 `task["path"]`：`passed_prefix` 已经裁掉走过的部分，包体小
        一个量级，而且对方算 ETA 时不需要我已经飞过的航段（那只会把它算成
        "我还会回去"，多判一次冲突）。
        """
        if self.pose is None:
            return
        state = (self.task or {}).get("state") or "idle"
        route = []
        if self.task and self.task.get("path") and state in (
                "executing", "queued", "stopping"):
            route = fleet.passed_prefix(self.task["path"], self.pose,
                                        planar=(self.kind == "dog"))
        packet = {
            "name": self.name,
            "kind": self.kind,
            "state": state,
            "speed": float(self.cfg.get("speed", 0.6)),
            "route": [[round(v, 2) for v in p[:3]] for p in route],
        }
        msg = String()
        msg.data = json.dumps(packet, ensure_ascii=False)
        self.pub_intent.publish(msg)

    def on_clicked(self, msg):
        # RViz 的 Publish Point 给出的是 map 系点的 xy，z 取平台规划高度
        try:
            self.submit({"x": msg.point.x, "y": msg.point.y, "z": msg.point.z})
        except Exception as exc:
            self.get_logger().warning(f"点击被拒绝：{exc}")

    def on_goal(self, msg):
        try:
            self.submit({"x": msg.pose.position.x, "y": msg.pose.position.y,
                         "z": msg.pose.position.z})
        except Exception as exc:
            self.get_logger().warning(f"目标被拒绝：{exc}")

    def on_preview_goal(self, msg):
        try:
            self.submit({"x": msg.pose.position.x, "y": msg.pose.position.y,
                         "z": msg.pose.position.z, "execute": False})
        except Exception as exc:
            self.get_logger().warning(f"预览被拒绝：{exc}")

    def on_execute_goal(self, msg):
        self.get_logger().info(
            "收到 execute_goal (%.2f, %.2f, %.2f)"
            % (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z))
        try:
            self.submit({"x": msg.pose.position.x, "y": msg.pose.position.y,
                         "z": msg.pose.position.z, "execute": True})
        except Exception as exc:
            self.get_logger().warning(f"目标被拒绝：{exc}")

    # ---------------- 状态 ----------------
    def busy(self):
        return bool(self.task and self.task["state"] not in nav_core.grid_math.TERMINAL)

    def ready_reason(self):
        now = time.monotonic()
        if self.blocked_reason:
            return self.blocked_reason
        if self.pose is None or now - self.pose_seen > 1.5:
            return "位姿不可用或已过期"
        if self.pose[2] > self.grid.shape[2] * self.grid.cell:
            return "位姿超出地图高度"
        return ""

    def nearest_other(self):
        """返回 (名字, 距离, 高度差) —— 用于避让与显示。"""
        best = (None, float("inf"), float("inf"))
        now = time.monotonic()
        for who, xyz in self.others.items():
            if now - self.others_seen.get(who, 0) > 2.0:
                continue
            d = math.dist(self.pose[:2], xyz[:2])
            dz = abs(self.pose[2] - xyz[2])
            if d < best[1]:
                best = (who, d, dz)
        return best

    def clearance_ok(self):
        """真三层判定：高度差够大时允许从上/下方越过。"""
        who, d, dz = self.nearest_other()
        if who is None:
            return True, None
        if self.dims == 3 and dz > 1.2:
            return True, who
        if d > self.min_gap:
            return True, who
        # 已经进安全泡了。先别急着刹车 —— 若两机是"错开时间"穿过同一个点，
        # 停下来反而更容易撞（对方正朝我飞，我停住就成了靶子）。
        # 这是上游 timed_gap 在现场起的作用，这里用 ETA 近似（见 fleet.eta_meet）。
        if self._eta_pass(who):
            return True, who
        return False, who

    def _eta_pass(self, who):
        """瞬时距离不足，但到达交会点的时刻错开 —— 可以擦身通过。

        保守边界：任何一项数据缺失（对方没在跑、没收到意图包、我没有航路）
        都返回 False，退回"太近就停"的老行为。放行只在证据充分时发生。
        """
        packet = self.intents.get(who)
        if not packet or time.monotonic() - packet.get("seen", 0.0) > 2.0:
            return False
        if not (self.task and self.task.get("path")) or not packet.get("route"):
            return False
        verdict, detail = fleet.eta_meet(
            self.task["path"], self.cfg.get("speed", 0.6),
            packet["route"], packet.get("speed") or 0.6,
            self.kind, packet.get("kind") or "drone")
        if verdict != "miss":
            return False
        now = time.monotonic()
        # 限流 1 s：这个判据在 tick 里每拍都跑，不节流会把 trace 刷爆。
        if now - self._eta_at > 1.0:
            self._eta_at = now
            self.task["eta_pass"] = dict(detail, against=who)
            self.record("eta_pass", detail)
        return True

    def snapshot(self):
        with self.lock:
            reason = self.ready_reason()
            who, d, dz = self.nearest_other() if self.pose else (None, None, None)
            return {
                "name": self.name,
                "label": self.cfg.get("label", self.name),
                "kind": self.kind,
                "port": self.cfg.get("port"),
                "color": self.cfg.get("color", "#333333"),
                "frame": "map",
                "map_id": self.grid.map_id,
                "map_metadata": {
                    "version": self.grid.meta.get("version"),
                    "cell_m": self.grid.cell,
                    "origin": self.grid.origin.tolist(),
                    "shape": list(self.grid.shape),
                    "ground_band_m": self.grid.meta.get("ground_band_m"),
                },
                "ready": not bool(reason),
                "ready_reason": reason,
                "pose": copy.deepcopy(self.pose),
                "pose_age_s": round(time.monotonic() - self.pose_seen, 2) if self.pose else None,
                "enabled": self.enabled,
                "speed": self.cfg.get("speed"),
                "dims": self.dims,
                # 倾角与翻倒标志：网页上要能区分"没动"和"倒了"。
                "tilt_deg": self.tilt_deg,
                "flipped": self.flipped,
                # 四足载荷（N）：不接的话"支撑确认"只是位移判据，看不出差别。
                "foot_loads": (None if self.foot_loads is None
                               else [round(v, 1) for v in self.foot_loads]),
                "foot_loads_off": self.foot_loads_off,
                "task": copy.deepcopy(self.task),
                "history": list(self.history),
                "others": {k: list(v) for k, v in self.others.items()},
                "nearest_other": {"name": who, "dist_m": None if d is None else round(d, 2),
                                  "dz_m": None if dz is None else round(dz, 2)},
                "min_gap_m": self.min_gap,
                # 航路账本：网页要能看出"是在排队等别人，不是在发呆"。
                "fleet": {"session": self.session,
                          "holders": self.reservations.holders(),
                          "peers": self._peer_intents()},
            }

    def _peer_intents(self):
        """别人的航路摘要，给网页看 ETA 判据的依据（不参与决策）。"""
        out = {}
        now = time.monotonic()
        for who, packet in self.intents.items():
            if now - packet.get("seen", 0.0) > 2.0:
                continue
            route = packet.get("route") or []
            out[who] = {"state": packet.get("state"),
                        "speed": round(packet.get("speed") or 0.0, 2),
                        "route_pts": len(route),
                        "remaining_m": round(fleet.route_length(route), 1)}
        return out

    # ---------------- 提交 / 规划 ----------------
    def others_as_obstacles(self):
        obs = []
        now = time.monotonic()
        for who, xyz in self.others.items():
            if now - self.others_seen.get(who, 0) > 2.0:
                continue
            obs.append((list(xyz), self.min_gap + 0.2))
        return obs

    def _plan_start(self):
        """规划起点：地面平台压到规划层；空中平台低于 0.8 m 时先原地升到 1.6 m。

        返回 (physical, plan_start, start_path)。
        physical 是真实位姿，用于判断"预览后有没有动过"；
        plan_start 才是送进 A* 的点。两者必须分开，否则地面上（z≈0.04）
        的无人机一进规划就会被"高度低于走廊"拒绝。
        """
        physical = list(self.pose[:3])
        start = list(physical)
        profile = self.cfg["profile"]
        if profile.get("ground_mode"):
            start[2] = float(profile.get("planning_height", 0.5))
        if self.dims == 3 and start[2] < 0.8:
            plan_start = [start[0], start[1], 1.6]
            # 起飞通道必须先查原始地图：blocked 在 z<1.2 恒为 True，
            # 用它判会把每次起飞都拒绝掉。
            self.grid.check_takeoff_column([start[0], start[1]], z0=0.30, z1=1.70)
            return physical, plan_start, [list(start), list(plan_start)]
        return physical, start, None

    def _same_target(self, task, target):
        """目标是否与已有任务一致（按本平台的维度比，狗不看 z）。"""
        dims = 2 if self.dims == 2 else 3
        return all(abs(a - b) < 0.06 for a, b in zip(task["target"][:dims], target[:dims]))

    def _supersede(self, reason):
        """静默扔掉"还没开始动"的任务（planning / preview），给新目标让位。

        只对未执行的任务用。executing 状态永远要求显式取消 —— 那是真的在动，
        不能因为又点了一下就把正在跑的路径换掉。
        """
        self.cancel_event.set()
        if self.future is not None:
            self.future.cancel()
            self.future = None
        if self.task is not None:
            self.finish("cancelled", reason)
        self.task = None

    def submit(self, data):
        with self.lock:
            # 上游 click_navigation 的两条入口契约，照搬：
            # 1) 只接受 map 坐标系（其它坐标系必须先转换，否则静默错位）；
            # 2) 页面带来的 map_id 必须与当前地图一致，否则是"页面开着旧地图"，
            #    这种情况下点出来的坐标在新地图上可能正好是墙里。
            if str(data.get("frame", "map")) != "map":
                raise ValueError("只接受 map 坐标系的目标，请先转换坐标")
            want_map = data.get("map_id")
            if want_map and want_map != self.grid.map_id:
                raise ValueError("地图已更换，页面上的地图过期，请刷新页面")
            # 平台本身不健康（翻倒、位姿断流）时先拒绝：这时候顶掉在跑的
            # 任务没有任何好处，而且用户看到的应该是真正的原因。
            reason = self.ready_reason()
            if reason:
                raise ValueError(reason)
            if self.busy() or (self.future and not self.future.done()):
                same = False
                if self.task:
                    try:
                        same = self._same_target(
                            self.task, nav_core.target_coordinates(data, self.cfg["profile"]))
                    except (ValueError, KeyError, TypeError):
                        same = False
                # 网页上的正常操作序列是「预览路径 → 开始导航」。目标没变时，
                # 第二次点击应当执行已有预览，而不是报"正在执行上一个任务"。
                if data.get("execute") and self.task and same:
                    if self.task["state"] == "preview":
                        self.execute(self.task["id"])
                        return self.task["id"]
                    if self.task["state"] == "planning":
                        # 规划还没跑完：挂上自动执行标志，规划完成即起飞。
                        self.task["auto_execute"] = True
                        return self.task["id"]
                    if self.task["state"] == "queued":
                        # 已经在排队等航路，重复点"开始"没有意义，直接返回。
                        return self.task["id"]
                if self.task and self.task["state"] in ("planning", "preview", "queued"):
                    # 还没开始动 = 没有"正在执行"这回事。以前这里一律抛错，
                    # 于是网页上第二下点击必然失败，看上去就是"只能点一个地方"。
                    # 预览/规划/排队中的任务允许被新目标顶掉；目标完全相同时直接复用，
                    # 省掉一次没有意义的 A*。
                    if same and not data.get("execute"):
                        return self.task["id"]
                    self._supersede("被新目标替换")
                else:
                    raise ValueError("正在执行上一个任务，先取消")
            target = nav_core.target_coordinates(data, self.cfg["profile"])
            self.grid.check(target, "目标")
            physical, plan_start, start_path = self._plan_start()
            self.grid.check(plan_start, "起点")
            self.cancel_event = threading.Event()
            self.task = {
                "id": uuid.uuid4().hex,
                "state": "planning",
                "target": target,
                "start": plan_start,
                "start_path": start_path,
                "physical_start": list(physical),
                "path": [],
                "map_id": self.grid.map_id,
                "reason": "",
                "created": time.time(),
                "auto_execute": bool(data.get("execute", False)),
                "error_m": None,
                "paused_for": None,
                "settings": {"speed": self.cfg.get("speed"),
                             "dims": self.dims,
                             "cmd_frame": self.cmd_frame,
                             "min_gap_m": self.min_gap},
            }
            task_id = self.task["id"]
            obstacles = self.others_as_obstacles()
            self.task["obstacles"] = [[o[0], o[1]] for o in obstacles]
            self.future = self.pool.submit(self.grid.plan, plan_start, target,
                                           self.cancel_event, 25.0, obstacles)
            self.future.add_done_callback(lambda f: self.planned(task_id, f))
            self.record("submitted")
            return task_id

    def planned(self, task_id, future):
        with self.lock:
            if not self.task or self.task["id"] != task_id or self.task["state"] != "planning":
                return
            try:
                path = future.result()
                if self.task.get("start_path"):
                    path = [list(self.task["start_path"][0])] + path
                self.task["path"] = path
                self.task["length_m"] = round(sum(math.dist(a, b) for a, b in
                                                  zip(path[:-1], path[1:])), 2)
                heights = [p[2] for p in path]
                self.task["height_range_m"] = [round(min(heights), 2), round(max(heights), 2)]
                self.task["state"] = "preview"
                self.publish_path()
                self.record("planned")
                if self.task["auto_execute"]:
                    self.execute(task_id)
            except Exception as exc:
                self.finish("rejected", str(exc))

    # 运行期绕行重规划的最小间隔。A* 在本机 p90 是 0.3–0.7 s，留 2 s 一次
    # 足够跟上另一个平台每秒 0.6 m 的移动。
    REPLAN_GAP_S = 2.0
    # 占路者「停靠不动」（已 succeeded 后原地悬停/站立）时，它不会自己让开，
    # 按 2 s 的节奏慢慢试只会拖到 QUEUE_LIMIT_S=240 s 才失败。占路者一停，
    # 就改成两段式：
    #   ① 快速段：0.6 s 间隔连试 PARKED_REPLAN_TRIES 次 —— 秒级拿到
    #      「这条走廊到底绕不绕得开」的结论（实测首次成功 35 ms）；
    #   ② 慢速段：**不放弃**，退成每 PARKED_RETRY_S 重试一次。对方可能被
    #      别的任务挤走、实时位姿也会刷新，始终留一条后路；
    #      结论（原因）同时写进 queued_note，网页上从第 2 秒就看得见，
    #      而不是闷着等到 240 s 才吐一句话。
    REPLAN_FORCE_GAP_S = 0.6
    PARKED_REPLAN_TRIES = 3
    PARKED_RETRY_S = 10.0
    HOLD_LIMIT_S = 60.0

    def _target_parked(self, blockers=None):
        """目标点是不是就落在某个平台身上。

        这条判据是专门解"等了 240 s 仍拿不到航路"那个死等的：
        绕行重规划只换中间航段，**终点不变**，所以目标本身压在别人的停靠位
        （实测 B 的目标 (-13,7.6) 距 A 悬停位 (-14.3,7.6) 只有 1.3 m，
        小于 0.65+0.65+0.25=1.55 m）时，排队等到天荒地老也不会放行。
        这种情况要立刻告诉用户"换个目标点"，而不是让它空等。
        """
        t = (self.task or {}).get("target")
        if t is None or not self.others:
            return False
        for robot in (blockers if blockers is not None else list(self.others)):
            pos = self.others.get(robot)
            if pos is None:
                continue
            gap = (fleet.body_radius(self.kind)
                   + fleet.body_radius("dog" if robot == "b2" else "drone") + 0.30)
            if (math.dist([t[0], t[1]], [pos[0], pos[1]]) < gap
                    and abs(t[2] - pos[2]) < 1.5):
                return True
        return False

    def _receding(self, who):
        """当前路径是否正在远离 who。

        只按"瞬时距离 < min_gap"判避让会死锁：自己已经在对方的安全泡里
        （对方后来飞到了旁边），怎么规划起点都在泡内，于是每个周期都被判
        "太近"→ 停住 → 再规划，路径一模一样，永远出不去（实测 2 s 一次、
        重规划 31 次仍在原地）。上游判的是"未来轨迹的时空冲突"，不是瞬时距离。
        这里用一条更保守的等价规则：只要路径的下一个点比现在更远，就允许继续
        沿 A* 给的路径脱离；路径其余部分本来就带着完整安全半径。
        """
        peer = self.others.get(who)
        if peer is None or self.pose is None or not (self.task or {}).get("path"):
            return False
        now_d = math.dist(self.pose[:2], peer[:2])
        step = next((p for p in self.task["path"]
                     if math.dist(p[:2], self.pose[:2]) > 0.30), None)
        if step is None:
            return False
        return math.dist(step[:2], peer[:2]) > now_d + 0.10

    def _make_follower(self, path, now):
        """按平台类型造跟随器。执行入口与运行期绕行重规划共用这一处。

        无人机的起飞段也在这里处理：先在原地竖直爬到巡航高度再水平跟随。
        速度接口下如果一边爬升一边给水平速度，推力矢量被倾斜，
        实测 1 m/s 水平指令 3 s 只挪 7 cm、根本离不了地。
        """
        path = [list(p) for p in path]
        if self.kind == "dog":
            # 对齐上游 f99ed06：pure pursuit(1.5 m) + brake/turn/drive 相位机 +
            # 支撑确认。`turn_gap_s` / `after_gap_s` 是 b16b30a 那版给
            # unitree_guide 的 turn_budget 回充用的，f99ed06 已由 brake 里的
            # 支撑确认取代，传进去也不会被使用（DogMotion 用 **_legacy 吞掉）。
            return motion.DogMotion(
                path, self.task["target"], now,
                speed=self.cfg.get("speed", motion.DOG_SPEED_MAX),
                yaw_speed=self.cfg.get("yaw_speed", motion.DOG_YAW_MAX),
                support_s=self.cfg.get("support_s", motion.DogMotion.SUPPORT_S),
                turn_pulse_s=self.cfg.get("turn_pulse_s", motion.DogMotion.TURN_PULSE_S),
                support_timeout_s=self.cfg.get("support_timeout_s",
                                               motion.DogMotion.SUPPORT_TIMEOUT_S),
                settle_timeout_s=self.cfg.get("settle_timeout_s",
                                              motion.DogMotion.SETTLE_TIMEOUT_S))
        cruise = max([p[2] for p in path] + [self.pose[2]])
        if self.pose[2] < cruise - 0.15:
            # A* 的起点是 _plan_start() 造出来的 "地面抬到 1.6 m" 过渡点，
            # 不是真的航路点。不删掉它，起飞到巡航高度后会先俯冲回 1.6 m
            # 再重新爬升（实测 z 5.82 -> 0.34 -> 5.9）。
            while len(path) > 1 and path[0][2] < cruise - 0.10:
                path.pop(0)
            path = [[self.pose[0], self.pose[1], cruise]] + path
            self.task["takeoff"] = True
        return motion.FlightFollower(
            path, self.cfg.get("speed", 0.6),
            vertical_speed=self.cfg.get("vertical_speed", 0.4),
            # 位置环增益：上游把这层交给 PX4（等效 ~1/s），本工程自己补。
            # 旧实现用 (设定点-实测)/dt（20 Hz 下等于 20），过冲严重 → 点头。
            position_gain=self.cfg.get("position_gain", 0.9),
            vertical_gain=self.cfg.get("vertical_gain", 1.2))

    def _replan_around(self, who, now, urgent=False):
        """被别的平台挡住时，按它当前位置重规划一条绕行路径。

        上游 click_navigation 的做法：规划期就把对方当障碍（peer_obstacles +
        inflate_dynamic），运行期 coordination_tick 只在"未来轨迹时空冲突"时
        短暂 hold（GUARD_HOLD_LIMIT_S = 12 s）。我们原来只有"原地等对方离开"，
        对方一旦停在必经之路上（例如它已经到达目标、悬停不走了），就必然等到
        超时 —— 网页上看到的就是"靠近后直接停住，不重新规划"。
        这里补上运行期重规划，并允许从对方的安全泡里出发（escape_start）。

        urgent=True：占路者已停靠不动（succeeded 后原地悬停/站立），它不会自己
        让开。这时不等 REPLAN_GAP_S=2 s，先用 REPLAN_FORCE_GAP_S 的短间隔连试
        PARKED_REPLAN_TRIES 次，把「这条走廊到底绕不绕得开」在秒级问出结论；
        之后**不放弃**，退成每 PARKED_RETRY_S 重试一次（对方可能被别的任务挤走、
        实时位姿也会刷新），由调用方把原因写进 queued_note 让网页看得见，
        而不是闷着等到 QUEUE_LIMIT_S。判据本身没变，改的只是节奏与信息可见性。

        返回 True 只在**真的换上新路径**时；其余情况由调用方继续 hold。
        """
        st = self._replan
        fut = st["future"]
        if fut is not None and not fut.done():
            return False                    # 上一轮 A* 还在跑
        if fut is None and st["who"] != who:
            # 换了个占路者（或新任务）：旧计数不能拖累这次判断，否则同一个
            # 占路者上一轮已经用满 3 次，这一轮会在起跑线上直接被判死。
            st.update({"at": 0.0, "tries": 0, "attempts": 0, "why": ""})
        st["who"] = who
        if fut is not None:
            st["future"] = None
            try:
                path = fut.result()
            except Exception as exc:
                st["why"] = str(exc)
                self.task["replan"] = {"tries": st["tries"], "why": st["why"]}
                self.get_logger().warning(f"绕开 {who} 重规划失败：{exc}")
                return False
            start = list(self.pose[:3])
            climb = None
            if self.kind == "dog":
                if self.task["path"]:
                    start[2] = self.task["path"][0][2]
            elif start[2] < 0.8:
                # 贴地机：A* 是从归一化起点（plan_start，z=1.6）算起的，这里把
                # 真实位姿下面的爬升点补回去，否则第一段会变成"离地斜飞"。
                climb = list(self._plan_start()[1])
            new_path = [start] + ([climb] if climb else []) + [list(p) for p in path[1:]]
            # 换航路要同步换预约：新航路若与别人的 active 航路仍然相交，
            # 说明这次绕行没有真正解开冲突，保留旧航路继续等（不硬闯）。
            try:
                clash = self.reservations.replace(
                    self.task["id"], new_path, self.others, self.intents)
            except (fleet.ReservationBusy, ValueError) as exc:
                clash = [str(exc)]
            if clash:
                st["why"] = f"新航路仍与 {'、'.join(clash)} 的预约相交"
                self.task["replan"] = {"tries": st["tries"], "why": st["why"]}
                self.get_logger().warning(f"绕行航路未通过预约：{st['why']}")
                return False
            self.task["path"] = new_path
            self.task["length_m"] = round(
                sum(math.dist(a, b) for a, b in zip(new_path[:-1], new_path[1:])), 2)
            st["tries"] += 1
            self.follower = self._make_follower(new_path, now)
            self.task["paused_for"] = None
            # 只把可序列化的进度写进 task：Future 对象绝不能进 task，
            # snapshot() 要 json.dumps 给网页，塞进去会让 /api/status 直接 500。
            self.task["replan"] = {"tries": st["tries"], "why": ""}
            self.progress_at = now
            self.progress_pose = list(self.pose[:3])
            self.progress_yaw = self.pose[3]
            self.publish_path()
            self.record("replanned", {"around": who, "length_m": self.task["length_m"]})
            self.get_logger().info(
                f"绕开 {who} 重新规划：{self.task['length_m']} m（第 {st['tries']} 次）")
            return True
        if urgent:
            # 两段式：先密集试（秒级出结论），再退成慢速重试（不放弃）。
            gap = (self.REPLAN_FORCE_GAP_S
                   if st["attempts"] < self.PARKED_REPLAN_TRIES
                   else self.PARKED_RETRY_S)
        else:
            if st["tries"] >= 12:
                # 换过 12 条路径还绕不开，说明对方把整条走廊封死了。
                # 继续每 2 s 重规划只会刷日志，交给调用方按 hold 上限报失败。
                st["why"] = "重规划 12 次仍绕不开"
                self.task["replan"] = {"tries": st["tries"], "why": st["why"]}
                return False
            gap = self.REPLAN_GAP_S
        if now - st["at"] < gap:
            return False
        st["at"] = now
        st["attempts"] += 1
        st["why"] = ""
        if self.kind == "dog":
            start = list(self.pose[:3])
            if self.task["path"]:
                start[2] = self.task["path"][0][2]
        else:
            # 无人机起点必须走和首次规划同一套归一化（_plan_start）。
            # 贴地机的真实高度 z≈0.04 在三维地图里不是自由格（飞行走廊从
            # z_floor_index=4 → 1.2 m 起），直接拿去当 A* 起点会被
            # check("起点") 判"被占用"，于是每一次绕行都在起跑线上就失败
            # （实测 replan={"tries":0,"why":"起点: 被占用"}，排队 240 s → failed）。
            # 已在空中的机 z>0.8，_plan_start 返回的就是真实位姿，行为不变。
            start = list(self._plan_start()[1])
        cancel = threading.Event()
        st["future"] = self.pool.submit(
            self.grid.plan, start, self.task["target"], cancel, 8.0,
            self.others_as_obstacles(), True)
        self.record("replanning", {"around": who})
        return False

    def execute(self, task_id=None):
        with self.lock:
            if task_id is None:
                task_id = self.task["id"] if self.task else None
            if not self.task or self.task["id"] != task_id:
                raise ValueError("没有对应的预览任务")
            if self.task["state"] == "planning":
                # 网页是"预览一出来就点开始"的两步流程。规划还在线程池里跑的时候
                # 点执行，原来会撞上"任务不在预览状态"（409），前端吞掉错误后
                # 表现成"点了没反应"。这里挂上自动执行标志，规划完自己起飞。
                self.task["auto_execute"] = True
                self.record("execute_queued")
                return
            if self.task["state"] != "preview":
                raise ValueError("任务不在预览状态")
            if self.dims == 3:
                # 必须"先使能再就绪判断"：使能是起飞的前置条件，
                # 顺序反了会一直报"电机未使能"。
                self.send_enable(True)
            reason = self.ready_reason()
            if reason:
                raise ValueError(reason)
            ok, who = self.clearance_ok()
            if not ok:
                # 以前这里直接抛"离 X 太近"，前端吞掉错误后表现成"点了没反应"。
                # 现在改成排队：由 tick 每拍复查瞬时间距与航路预约，
                # 对方一走开就自动开始，不需要用户再点一次。
                self.get_logger().warning(f"离 {who} 太近，转入排队等待")

            # 预览后如果自己动过，按当前位置重规划，而不是直接拒绝。
            # 上限两次，避免地面漂移导致来回抖动。
            ref = self.task.get("physical_start") or self.task["start"]
            if math.dist(list(self.pose[:3]), ref) > 1.0 and self.task.get("replans", 0) < 2:
                self.task["replans"] = self.task.get("replans", 0) + 1
                self.get_logger().info("预览后平台移动了，按当前位置重新规划")
                physical, plan_start, start_path = self._plan_start()
                self.grid.check(plan_start, "起点")
                self.task.update({"state": "planning", "start": plan_start,
                                  "start_path": start_path, "physical_start": physical,
                                  "auto_execute": True})
                self.cancel_event = threading.Event()
                obstacles = self.others_as_obstacles()
                self.task["obstacles"] = [[o[0], o[1]] for o in obstacles]
                self.future = self.pool.submit(self.grid.plan, plan_start, self.task["target"],
                                               self.cancel_event, 25.0, obstacles)
                self.future.add_done_callback(lambda f: self.planned(task_id, f))
                return
            # 航路预约：登记 → 申请放行（上游 register / admit）。
            # 三个进程各写一条，只有不与他人 active 航路冲突时才允许起飞。
            # 先挡掉"目标就点在别人身上"这种物理上无解的申请。
            if self._target_parked():
                raise ValueError(
                    "目标落在其他平台的停靠位置上，它不会主动让开；请换一个目标点")
            try:
                self.reservations.register(
                    task_id, [list(p[:3]) for p in self.task["path"]],
                    takeoff=bool(self.task.get("takeoff")))
                admitted, blockers, parked = self.reservations.admit(
                    task_id, self.others, self.intents)
            except fleet.ReservationBusy as exc:
                self.get_logger().warning(f"航路账本忙，下一拍重试：{exc}")
                admitted, blockers, parked = False, [], False
            if admitted and self.reservations.last_bypassed:
                # 本来航路相交，靠 ETA 错开被放行 —— 留痕，事后能区分
                # "没排队"到底是判据起效还是本来就不冲突。
                self.task["eta_bypass"] = list(self.reservations.last_bypassed)
                self.get_logger().info(
                    f"ETA 错开，放行穿过 {'、'.join(self.reservations.last_bypassed)} 的航路")
            if not admitted:
                now = time.monotonic()
                self.task["state"] = "queued"
                self.task["queued_at"] = now
                self.task["queued_for"] = blockers
                self.task["queued_note"] = "航班占用者停在我的航路上" if parked else ""
                # 新的一轮排队：绕行计数器清零（同一个占路者可能上一轮已经
                # 用满 PARKED_REPLAN_TRIES，不清零会在起跑线上直接判死）。
                self._replan = {"at": 0.0, "future": None, "tries": 0,
                                "attempts": 0, "who": "", "why": ""}
                self.task["replan"] = None
                self.mission_start = now
                self.progress_at = now
                self.record("queued", blockers)
                if blockers:
                    self.get_logger().info(f"排队等待航路：{'、'.join(blockers)}")
                return
            self._begin_execution(task_id)

    def _begin_execution(self, task_id):
        """真正开始运动（航路预约已放行）。execute() 与 tick() 的排队分支共用。"""
        with self.lock:
            now = time.monotonic()
            self.task["state"] = "executing"
            self.task["started"] = time.time()
            self.task["queued_for"] = None
            self.task["queued_note"] = ""
            self._replan = {"at": 0.0, "future": None, "tries": 0,
                            "attempts": 0, "who": "", "why": ""}
            self._reserve_at = 0.0
            self._released_m = 0.0
            self.task["released_m"] = 0.0
            # 不清 task["replan"]：排队阶段真绕过一次的话，这条记录要留给网页
            # 和事后复盘（原来在这里清空，实测 succeeded 之后 replan 又变回 null，
            # 看不出"它是绕过去才成功的"）。执行期再绕会覆盖它。
            self.mission_start = now
            self.progress_at = now
            self.progress_pose = list(self.pose[:3])
            self.progress_yaw = self.pose[3]
            self.follower = self._make_follower(self.task["path"], now)
            if self.kind == "dog":
                self.task["settings"]["yaw_speed"] = self.follower.yaw_speed
            else:
                self.task["settings"]["vertical_speed"] = self.follower.vertical_speed
            self.trace_file = open(self.logdir / (task_id + ".jsonl"), "a", encoding="utf-8")
            self.record("executing")

    def cancel(self, task_id=None):
        with self.lock:
            if not self.busy():
                return False
            if task_id and task_id != self.task["id"]:
                raise ValueError("任务 ID 不匹配")
            self.cancel_event.set()
            if self.task["state"] in ("planning", "preview"):
                self.finish("cancelled", "运动前取消")
            elif self.task["state"] != "stopping":
                # 已经在下发停车指令时不要重置计时，否则连点取消会一直停不下来
                self.task["state"] = "stopping"
                self.task["stopping_at"] = time.monotonic()
                self.task["reason"] = "用户取消"
            self.record("cancelling")
            return True

    def estop(self):
        with self.lock:
            self.stop_all()
            if self.busy():
                self.finish("cancelled", "急停")
            return True

    def finish(self, state, reason=""):
        self.task["state"] = state
        self.task["reason"] = reason
        self.task["finished"] = time.time()
        self.task["final_pose"] = list(self.pose) if self.pose else None
        dims = 2 if self.dims == 2 else 3
        if self.pose:
            left = round(math.dist(self.pose[:dims], self.task["target"][:dims]), 3)
        else:
            left = None
        if state == "succeeded":
            self.task["error_m"] = left
            self.task["distance_left_m"] = left
        else:
            # 只有"走到了"才谈得上误差。之前的实现无条件算 error_m，
            # 于是被急停/取消的任务会显示"误差 29.9 m" —— 那个数其实是
            # 当前点离目标的直线距离，一毫米都没动的任务也能"差 30 m"。
            self.task["error_m"] = None
            self.task["distance_left_m"] = left
        self.record("finished")
        (self.logdir / (self.task["id"] + ".json")).write_text(
            json.dumps(self.task, indent=2, ensure_ascii=False), encoding="utf-8")
        self.history.append({k: self.task.get(k) for k in
                             ["id", "state", "target", "error_m", "reason"]})
        self.results[self.task["id"]] = copy.deepcopy(self.task)
        while len(self.results) > 20:
            self.results.popitem(last=False)
        if self.trace_file:
            self.trace_file.close()
            self.trace_file = None
        # 释放航路预约（一律删除条目；上游的 blocked 残留态在本工程会变成
        # 永久占用，理由见 fleet.Reservations.finish 的注释）。
        self.reservations.finish(self.task["id"], confirmed=(state == "succeeded"))
        self.follower = None
        self.stop_all()
        # 任务结束时必须接管无人机：enable=False 时 gz 的
        # MulticopterVelocityControl 完全不介入，4 m/s 西南风会把它当
        # 自由体推走（实测 uav1 贴地 10 s 漂 0.82 m，一路被吹到北围墙）。
        # 所以只要不是降落流程，任务一结束就在当前位置使能并保持；
        # 贴地时同样保持（z 目标=当前 z，不会起飞）。
        if self.kind == "drone" and not self.landing and self.pose:
            self.hold_target = list(self.pose[:3])
            self.send_enable(True)
            self.idle_ref = None

    def record(self, event, command=None, detail=None):
        if not self.trace_file:
            return
        try:
            self.trace_file.write(json.dumps({
                "event": event, "wall_time": time.time(), "sim_ns": self.get_clock().now().nanoseconds,
                "task_id": self.task["id"], "state": self.task["state"], "pose": self.pose,
                "command": command, "detail": detail,
                "reason": self.task.get("reason", "")}) + "\n")
            self.trace_file.flush()
        except (OSError, TypeError, ValueError):
            pass

    def _trace_detail(self, vx, vy, wz):
        """诊断用：把 DogMotion 的相位与反馈四项一起落进 trace。

        180° 掉头卡 brake 时，光看 `command` 里 vx/vy 全 0 分不清
        "在 turn" 还是"在等支撑"——wz 又不在 command 里（第三项是 vz）。
        所以这里把 phase / speed / yaw_rate / tilt / foot_loads / settled
        逐拍存下来，事后一眼看出是谁不让走。
        """
        follower = self.follower
        if self.kind != "dog" or follower is None:
            return None
        return {
            "wz": round(wz, 3),
            "phase": getattr(follower, "phase", None),
            "err": round(getattr(follower, "error", 0.0), 3),
            "sp": round(self.odom_speed, 3),
            "yr": round(self.odom_yaw_rate, 3),
            "tilt": round(self.tilt_rad, 3),
            "feet": ([round(v, 1) for v in self.foot_loads]
                     if self.foot_loads else None),
            "settled": bool(getattr(self, "_last_feedback", None)
                            and self._last_feedback.settled),
            "support_to": getattr(follower, "support_timeouts", 0),
        }

    # ---------------- 输出 ----------------
    def send_enable(self, value):
        if self.pub_enable is None:
            return
        msg = Bool()
        msg.data = bool(value)
        self.pub_enable.publish(msg)
        self.enabled = bool(value)

    def send_velocity(self, vx, vy, vz, wz=0.0):
        """按平台坐标系约定发速度。机体系水平需要按 yaw 旋转。"""
        msg = Twist()
        if self.cmd_frame == "body":
            yaw = self.pose[3] if self.pose else 0.0
            bx, by = nav_core.body_frame(vx, vy, yaw)
            msg.linear.x, msg.linear.y = float(bx), float(by)
        else:
            msg.linear.x, msg.linear.y = float(vx), float(vy)
        msg.linear.z = float(vz)
        msg.angular.z = float(wz)
        self.pub_cmd.publish(msg)
        self.last_cmd = time.monotonic()

    def stop_all(self):
        self.send_velocity(0.0, 0.0, 0.0)

    def _hold(self):
        """空中位置保持：用速度环做 P 控制抵消风漂。

        不需要额外的位置控制器 —— MulticopterVelocityControl 本身会跟踪
        速度指令，把速度指令写成 K*(目标-当前) 就得到一个位置环。
        稳态会有一个小偏移（风速/K），但不会再无限漂。
        """
        if self.pose is None:
            return
        tx, ty, tz = self.hold_target
        ex = tx - self.pose[0]
        ey = ty - self.pose[1]
        ez = tz - self.pose[2]
        k, kz = 0.9, 1.0
        vx = max(-1.2, min(1.2, k * ex))
        vy = max(-1.2, min(1.2, k * ey))
        vz = max(-0.5, min(0.5, kz * ez))
        self.send_velocity(vx, vy, vz)

    def _do_land(self):
        if self.pose is None:
            return
        if self.pose[2] <= 0.32:
            self.stop_all()
            self.send_enable(False)
            self.landing = False
            self.hold_target = None
            self.idle_ref = None
            self.get_logger().info("已落地，电机关闭")
            return
        if self.land_start and time.monotonic() - self.land_start > 90:
            self.stop_all()
            self.send_enable(False)
            self.landing = False
            self.hold_target = None
            self.get_logger().error("降落 90 s 未触地，强制关闭电机（可能落在障碍物上）")
            return
        # 下降时必须同时保持水平位置：只发垂直速度的话，风会把飞机吹走
        # （实测从 8 m 降到 2.6 m 期间被吹偏 2.5 m，正好落到一根 2.7 m 柱顶）。
        lx, ly = getattr(self, "land_xy", (self.pose[0], self.pose[1]))
        vx = max(-1.0, min(1.0, 0.9 * (lx - self.pose[0])))
        vy = max(-1.0, min(1.0, 0.9 * (ly - self.pose[1])))
        self.send_velocity(vx, vy, -0.55)

    def land(self):
        with self.lock:
            if self.busy():
                self.cancel()
                raise ValueError("已取消当前任务，等停车完成后再降落")
            if self.kind != "drone":
                return {"ok": True, "message": "地面平台无需降落"}
            self.hold_target = None
            self.landing = True
            self.land_start = time.monotonic()
            self.land_xy = (self.pose[0], self.pose[1]) if self.pose else (0.0, 0.0)
            self.send_enable(True)
            return {"ok": True, "message": "开始下降，下降中保持水平位置"}

    def publish_path(self):
        msg = RosPath()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for point in self.task["path"]:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = point
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.pub_path.publish(msg)

    def publish_status(self):
        msg = String()
        msg.data = json.dumps(json_safe(self.snapshot()), allow_nan=False)
        self.pub_status.publish(msg)
        if self.pose:
            ps = PoseStamped()
            ps.header.frame_id = "map"
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = self.pose[:3]
            ps.pose.orientation.z = math.sin(self.pose[3] / 2)
            ps.pose.orientation.w = math.cos(self.pose[3] / 2)
            self.pub_pose.publish(ps)

    # ---------------- 主循环 ----------------
    def tick(self):
        with self.lock:
            now = time.monotonic()
            # 每 0.2 s 广播一次自己的剩余航路（别人算 ETA 用）。放在 busy 判断
            # 之前：空闲时也要发，否则别人拿到的是"我最后在跑的那条航路"，
            # 会一直以为我还占着路。
            if now - self._intent_at > 0.2:
                self._intent_at = now
                self._publish_intent()
            if not self.busy():
                if self.landing:
                    self._do_land()
                    return
                if self.kind == "drone" and self.hold_target is not None:
                    self._hold()
                    return
                # 兜底：没有任务、也没有保持目标时，如果还在漂（落地后被风吹、
                # 外部把 enable 关掉、节点重启时飞机本来就在空中），就重新接管。
                # 用位移触发而不是无条件使能，是为了不动启动时"地面不使能"的约定。
                if self.kind == "drone" and self.pose and now - self.pose_seen < 1.5:
                    if self.idle_ref is None:
                        self.idle_ref = list(self.pose[:3])
                    elif math.dist(self.pose[:3], self.idle_ref) > 0.30:
                        self.get_logger().warning(
                            "检测到无控制漂移（%.2f m），重新使能并保持当前位置"
                            % math.dist(self.pose[:3], self.idle_ref))
                        self.hold_target = list(self.pose[:3])
                        self.send_enable(True)
                        self.idle_ref = None
                        self._hold()
                        return
                if self.last_cmd and now - self.last_cmd > 0.5:
                    self.stop_all()
                return
            self.idle_ref = None
            state = self.task["state"]
            if state in ("planning", "preview"):
                if state == "preview" and self.last_cmd and now - self.last_cmd > 0.3:
                    self.stop_all()
                return
            if state == "stopping":
                # 显式零速要连发几个周期：gz 的速度控制会保持上一条指令，
                # 只发一次有可能被桥接丢包。
                self.stop_all()
                if now - self.task.get("stopping_at", now) > 0.6:
                    self.finish("cancelled", self.task.get("reason", "已取消"))
                return

            if state == "queued":
                # 两种"等"：① 瞬时间距不足（对方刚飞过/停在我旁边）；
                # ② 航路预约没放行（对方占着我要走的那条走廊）。
                # 每拍重试；对方可能就停在我的必经之路上不动，所以第二种
                # 还要靠运行期绕行重规划真换一条路，否则只能等到 240 s 上限。
                try:
                    if self.last_cmd and now - self.last_cmd > 0.3:
                        self.stop_all()
                    ok, who = self.clearance_ok()
                    if not ok:
                        self.task["queued_for"] = [who]
                        self.task["queued_note"] = f"离 {who} 不足 {self.min_gap} m"
                        admitted, blockers, parked = False, [who], False
                    else:
                        admitted, blockers, parked = self.reservations.admit(
                            self.task["id"], self.others, self.intents)
                    if admitted:
                        if self.reservations.last_bypassed:
                            self.task["eta_bypass"] = list(
                                self.reservations.last_bypassed)
                            self.get_logger().info(
                                "ETA 错开，放行穿过 "
                                f"{'、'.join(self.reservations.last_bypassed)} 的航路")
                        self._begin_execution(self.task["id"])
                        return
                    if ok:
                        self.task["queued_for"] = blockers
                        self.task["queued_note"] = "占路者停在我的航路上" if parked else ""
                    # 目标压在别人身上：绕行只换中间航段、终点不变，等下去
                    # 只会等到 QUEUE_LIMIT_S=240 s 才失败（实测就是截图里那条
                    # "失败·等了 uav1 240 s 仍拿不到航路"）。20 s 就明说原因。
                    if self._target_parked(blockers):
                        if now - self.task.get("queued_at", now) > 20.0:
                            raise ValueError(
                                f"目标落在 {'、'.join(blockers) or '其他平台'} 的停靠位置上，"
                                f"它不会让开；请换一个目标点")
                    elif parked:
                        # 占路者已停靠不动（succeeded 后原地悬停/站立），不会自己
                        # 让开。上游到这一步只会闷着排到 QUEUE_LIMIT_S=240 s 再
                        # failed；这里改成「绕行必做一次 + 结论立刻可见」：
                        #   ① 0.6 s 间隔连试 3 次 → 秒级知道这条走廊能不能绕；
                        #   ② 绕不开也不判死，退成每 10 s 重试一次（对方可能被别的
                        #      任务挤走），原因写进 queued_note 供网页显示；
                        #   ③ 只有到 QUEUE_LIMIT_S 才由下面那条兜底报失败。
                        who = blockers[0] if blockers else "对方"
                        if self._replan_around(who, now, urgent=True):
                            return      # 换好航路了，下一拍重新过 admit
                        st = self._replan
                        if (st["future"] is None
                                and st["attempts"] >= self.PARKED_REPLAN_TRIES):
                            self.task["queued_note"] = (
                                f"{who} 停靠在我的航路上，绕行 {st['attempts']} 次"
                                f"仍未成功（{st['why'] or '无可行航路'}）；"
                                f"每 {self.PARKED_RETRY_S:.0f} s 重试")
                            self.task["replan"] = {
                                "tries": st["tries"], "why": st["why"]}
                    elif not ok and self._replan_around(
                            blockers[0] if blockers else "对方", now):
                        return          # 换好航路了，下一拍重新过 admit
                    if now - self.task.get("queued_at", now) > fleet.QUEUE_LIMIT_S:
                        raise ValueError(
                            f"等了 {'、'.join(blockers) or '其他平台'} "
                            f"{fleet.QUEUE_LIMIT_S:.0f} s 仍拿不到航路")
                except fleet.ReservationBusy:
                    pass
                except Exception as exc:
                    self.get_logger().error(f"排队失败：{exc}")
                    self.stop_all()
                    self.finish("failed", str(exc))
                return

            # 飞行中被外部关掉电机 = 自由体，会直接掉下来（实测 3 m 高度
            # 两秒内摔到地面，而任务状态还以为在飞）。任务进行中一律重新使能；
            # 真要落地请走 /api/land，那条路径会设 landing 标志。
            if self.kind == "drone" and not self.enabled and not self.landing:
                self.get_logger().warning("飞行中检测到电机被关闭，重新使能")
                self.send_enable(True)

            try:
                if self.pose is None or now - self.pose_seen > 1.5:
                    raise ValueError("位姿丢失")
                # 超时按上游的算法留量：狗按 0.08 m/s 蠕行 + 每个航点 50 s
                # （0.10 rad/s 的原地掉头很费时间），无人机按 0.1 m/s。
                if self.kind == "dog":
                    budget = (self.task["length_m"] / 0.08
                              + len(self.task["path"]) * 50.0 + 120.0)
                else:
                    budget = self.task["length_m"] / 0.1 + 120.0
                if now - self.mission_start > max(300.0, budget):
                    raise ValueError("任务超时")

                # 无进展看门狗：位置不动 **且** 朝向不变才算卡住。
                # 上游的 progress 判据同时看 xy 与 yaw；只看位置会把
                # "原地 180° 掉头"（0.10 rad/s 要 31 s）误判成卡死。
                if (math.dist(self.pose[:3], self.progress_pose) > 0.15
                        or abs(nav_core.wrap(self.pose[3] - self.progress_yaw)) > 0.05):
                    self.progress_pose = list(self.pose[:3])
                    self.progress_yaw = self.pose[3]
                    self.progress_at = now

                ok, who = self.clearance_ok()
                if not ok and self._receding(who):
                    # 已经在对方的安全泡里，但当前路径正在往外走：放行。
                    # 这不是放宽安全半径——路径本身是 A* 按完整半径算出来的，
                    # 只有"从泡内迈出的第一步"需要这个豁免。
                    self.task["paused_for"] = None
                    ok = True
                if not ok:
                    # 软避让：先停住，再按对方当前位置重规划绕行。
                    # 只有实在绕不开（目标本身就落在对方安全半径里）才等到超时。
                    self.stop_all()
                    self.task["paused_for"] = who
                    self.record("holding", [0.0, 0.0, 0.0])
                    if self._replan_around(who, now):
                        return
                    if now - self.progress_at > self.HOLD_LIMIT_S:
                        why = (self.task.get("replan") or {}).get("why") or "没有可行的绕行路径"
                        raise ValueError(
                            f"等了 {who} {self.HOLD_LIMIT_S:.0f} s 仍无法绕行（{why}）")
                    return
                if self.task.get("paused_for"):
                    self.task["paused_for"] = None
                    self.task["replan"] = None
                    self._replan["future"] = None
                    self.progress_at = now
                    self.record("resumed")

                if now - self.progress_at > 45:
                    raise ValueError("45 s 内没有前进（可能被卡住）")

                # 上游 click_navigation.py 的硬保护：倾角超过 0.25 rad 立即停。
                # 狗的步态在倾斜时继续走只会越走越歪，最后四条腿朝上。
                if self.kind == "dog":
                    limit = float(self.cfg.get("tilt_limit", motion.TILT_FAIL_RAD))
                    if self.tilt_rad > limit:
                        if self.tilt_since is None:
                            self.tilt_since = now
                        elif now - self.tilt_since > 0.4:
                            raise ValueError(
                                f"机身倾角 {math.degrees(self.tilt_rad):.1f}° 超过保护门限 "
                                f"{math.degrees(limit):.0f}°，任务停止")
                    else:
                        self.tilt_since = None

                dt = self.get_clock().now().nanoseconds / 1e9 - getattr(self, "_last_sim", 0.0)
                self._last_sim = self.get_clock().now().nanoseconds / 1e9
                if not (0.0 < dt < 1.0):
                    dt = 0.05

                if self.kind == "dog":
                    # 对齐上游 f99ed06：DogMotion 现在**吃反馈**了。
                    # `DogFeedback.settled` 是 brake 相位的放行条件（站稳才动），
                    # 以及 drive 相位的降级条件（倾角大就退回 brake）。
                    # 上游用 `trot` 话题的 wave / foot_loads；本工程的
                    # foot_loads 来自 4 个真实 force_torque 传感器（见
                    # on_foot_force），wave 没有对应话题，按上游可选语义传 None。
                    deviation = self.follower.deviation(self.pose)
                    if (self.follower.deviation_guard_applies(self.pose)
                            and deviation > self.follower.DEVIATION_LIMIT):
                        raise ValueError(
                            f"偏离航线 {deviation:.2f} m "
                            f"超过 {self.follower.DEVIATION_LIMIT:.2f} m，任务停止")
                    feedback = motion.DogFeedback(
                        speed=self.odom_speed,
                        yaw_rate=self.odom_yaw_rate,
                        tilt=self.tilt_rad,
                        foot_loads=self._foot_loads_for_feedback(now))
                    self._last_feedback = feedback
                    vx, vy, wz, done = self.follower.tick(self.pose, now, feedback)
                    vz = 0.0
                    self.task["phase"] = self.follower.phase
                    if self.follower.settle_timeouts:
                        if not self.task.get("settle_timeout"):
                            self.task["settle_timeout"] = True
                            self.get_logger().warning(
                                f"{self.get_name()} 终点停稳超时（"
                                f"{self.follower.settle_timeouts} 次）："
                                "残差在 0.35 m 内，按到达处理")
                    if getattr(self.follower, "support_timeouts", 0):
                        # 只在第一次出现时留痕，不刷屏。
                        if not self.task.get("support_timeout"):
                            self.task["support_timeout"] = True
                            self.record("support_timeout")
                            self.get_logger().warning(
                                f"{self.get_name()} 支撑确认超时放行"
                                f"（{self.follower.support_timeouts} 次）")
                else:
                    # 无人机不控 yaw：对称机体，转向只影响外观。
                    vx, vy, vz, done = self.follower.tick(self.pose[:3], dt)
                    wz = 0.0
                self.send_velocity(vx, vy, vz, wz)

                # ---- 逐段释放已通过的航段（上游"通过冲突航段后逐段释放预约"）----
                # 缺了这一步，账本里永远是我**整条**航路，另一台必须等我
                # "已到达"才能 register/admit —— 观感就是三台只能一台一台动，
                # 后排队的那台还会一直等到 QUEUE_LIMIT_S=240 s 才失败。
                # 注意只裁账本，不动 self.task["path"]：网页和 follower 还要用全程。
                if now - self._reserve_at > 1.0:
                    self._reserve_at = now
                    # 狗按 xy 投影（贴地跑，航线换层不影响"走没走过"）；
                    # 无人机按三维投影（不同高度的航段不能混）。
                    cut = fleet.passed_prefix(
                        self.task["path"], self.pose, planar=(self.kind == "dog"))
                    if len(cut) < len(self.task["path"]):
                        try:
                            clash = self.reservations.replace(
                                self.task["id"], cut, self.others, self.intents)
                        except fleet.ReservationBusy:
                            clash = ["账本忙"]
                        if not clash:
                            self._released_m = round(
                                self.task["length_m"] - _route_len(cut), 1)
                            self.task["released_m"] = self._released_m
                        else:
                            self.task["release_note"] = "释放未生效：" + "、".join(clash)

                if now - getattr(self, "_last_trace", 0.0) > 0.2:
                    self.record("sample", [round(vx, 3), round(vy, 3), round(vz, 3)],
                                detail=self._trace_detail(vx, vy, wz))
                    self._last_trace = now

                if done:
                    self.stop_all()
                    self.finish("succeeded", "已到达目标")
            except Exception as exc:
                self.get_logger().error(f"执行中止：{exc}")
                self.stop_all()
                self.finish("failed", str(exc))

    # ---------------- 服务 ----------------
    def srv_preview(self, request, response):
        try:
            if not self.task:
                response.message = "没有待执行的目标"
                return response
            response.success = True
            response.message = json.dumps({"task_id": self.task["id"], "state": self.task["state"]})
        except Exception as exc:
            response.message = str(exc)
        return response

    def srv_execute(self, request, response):
        try:
            self.execute()
            response.success = True
            response.message = "executing"
        except Exception as exc:
            response.message = str(exc)
        return response

    def srv_cancel(self, request, response):
        try:
            response.success = self.cancel()
            response.message = "已请求取消" if response.success else "没有进行中的任务"
        except Exception as exc:
            response.message = str(exc)
        return response

    def srv_estop(self, request, response):
        self.estop()
        response.success = True
        response.message = "急停：已零速并取消任务"
        return response


def make_handler(node, port):
    map_cache = {}

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *unused):
            pass

        def reply(self, code, payload, mime="application/json"):
            body = payload if isinstance(payload, bytes) else json.dumps(
                payload, allow_nan=False, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", mime + "; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in CORS.items():
                self.send_header(k, v)
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_OPTIONS(self):
            self.reply(204, b"")

        def do_GET(self):
            path = urlsplit(self.path)
            try:
                if path.path == "/api/status":
                    self.reply(200, node.snapshot())
                elif path.path == "/api/registry":
                    self.reply(200, {"platforms": node.registry, "map": node.grid.meta})
                elif path.path == "/api/map":
                    q = parse_qs(path.query)
                    z = float(q.get("z", [node.cfg["profile"].get("planning_height", 0.5)])[0])
                    if not math.isfinite(z) or not 0 <= z < node.grid.shape[2] * node.grid.cell:
                        raise ValueError("高度超出地图")
                    key = int(z / node.grid.cell)
                    with node.lock:
                        if key not in map_cache:
                            map_cache[key] = json.dumps(node.grid.view(z)).encode()
                    self.reply(200, map_cache[key])
                elif path.path in ("/", "/index.html"):
                    html = (Path(node.root) / "gui.html").read_bytes()
                    self.reply(200, html, "text/html")
                else:
                    self.reply(404, {"error": "not found"})
            except ValueError as exc:
                self.reply(400, {"error": str(exc)})

        def do_POST(self):
            try:
                if self.headers.get_content_type() != "application/json":
                    raise ValueError("需要 JSON 请求体")
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 8192:
                    raise ValueError("请求体长度非法")
                data = json.loads(self.rfile.read(size))
                if not isinstance(data, dict):
                    raise ValueError("请求体必须是 JSON 对象")
                if self.path == "/api/goal":
                    result = {"task_id": node.submit(data)}
                elif self.path == "/api/execute":
                    node.execute(data.get("task_id"))
                    result = {"ok": True}
                elif self.path == "/api/cancel":
                    result = {"ok": node.cancel(data.get("task_id"))}
                elif self.path == "/api/estop":
                    result = {"ok": node.estop()}
                elif self.path == "/api/enable":
                    node.send_enable(bool(data.get("enable", True)))
                    result = {"ok": True, "enabled": node.enabled}
                elif self.path == "/api/land":
                    result = node.land()
                else:
                    self.reply(404, {"error": "not found"})
                    return
                self.reply(200, result)
            except (ValueError, KeyError, TypeError) as exc:
                self.reply(409, {"error": str(exc)})

    return Handler


def load_registry(config_path):
    cfg = json.loads(Path(config_path).read_text())
    return cfg


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--platform", required=True, help="配置里的平台名，如 b2 / uav1 / uav2")
    ap.add_argument("--config", default=None, help="platforms.json 路径")
    ap.add_argument("--root", default=None, help="包根目录（含 maps/ 与 config/）")
    ap.add_argument("--port", type=int, default=0)
    args, ros_args = ap.parse_known_args(argv)

    root = Path(args.root or Path(__file__).resolve().parents[1])
    cfg_path = Path(args.config) if args.config else root / "config/platforms.json"
    all_cfg = load_registry(cfg_path)
    platforms = all_cfg["platforms"]
    if args.platform not in platforms:
        raise SystemExit(f"未知平台 {args.platform}，可选：{list(platforms)}")
    cfg = dict(platforms[args.platform])
    cfg["name"] = args.platform
    if args.port:
        cfg["port"] = args.port

    # 注册表顶层 map.metadata -> 具体的地图元数据（v4 与 v8 的地图尺寸/原点不同，
    # 混用会让规划器把整张地图按错的 origin 贴到世界里）
    map_meta = None
    meta_rel = (all_cfg.get("map") or {}).get("metadata")
    if meta_rel:
        meta_path = Path(meta_rel)
        if not meta_path.is_absolute():
            meta_path = root / meta_rel
        map_meta = json.loads(meta_path.read_text())

    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))

    node = PlatformNav(cfg, platforms, root, map_meta=map_meta)
    port = int(cfg.get("port", 8765))
    server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(node, port))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    pf = node.grid.preflight
    print(f"CLICK_NAV_READY http://localhost:{port} platform={args.platform} "
          f"map={node.grid.map_id[:16]} guard={node.grid.guard_cells} "
          f"contract={'ok' if pf['ok'] else 'FAIL'}", flush=True)
    # 契约里的非致命项（world 文本变了但碰撞几何没变）必须打在启动日志里，
    # 否则"地图和世界配不配套"这件事永远没人看。
    for issue in pf.get("issues", []):
        print(f"MAP_{issue['level'].upper()} {issue['field']}: {issue['detail']}", flush=True)

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.cancel()
        except Exception:
            pass
        node.stop_all()
        time.sleep(0.2)
        node.stop_all()
        server.shutdown()
        server.server_close()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
