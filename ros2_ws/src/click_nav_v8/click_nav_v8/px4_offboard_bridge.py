#!/usr/bin/env python3
"""px4_offboard_bridge —— 把 click_nav 的 cmd_vel 协议接到 PX4 offboard。

为什么需要这个节点
------------------
项目原来的无人机执行层是 gz 内置的 ``MulticopterVelocityControl``：

    click_nav_node --(机体系水平速度 + 世界竖直)--> /uavN/cmd_vel --> gz 速度环
                                      /uavN/enable (Bool) --^

仓库用的是 PX4 飞控栈（EKF2 + 位置/姿态串级 + offboard）。要把执行层换成 PX4
而**不改 click_nav_node 一行代码**，就必须有一个东西满足同一个接口：

    /uavN/cmd_vel  (Twist, linear.x/y = 机体系水平, linear.z = 世界竖直向上)
    /uavN/enable   (Bool)
                    |
                    v
    PX4 offboard (SET_POSITION_TARGET_LOCAL_NED, 只用速度位)

坐标变换链（这两步都容易搞反）：

    机体系 -> 世界 ENU : v_world = R(+yaw_enu) * v_body
    世界 ENU -> NED    : vx_n = v_world.y, vy_n = v_world.x, vz_n = -v_world.z

``nav_core.body_frame`` 是 ``R(-yaw)``，所以这里用的是它的逆。yaw 取自 PX4 的
ATTITUDE（NED，0=北、顺时针为正），换算 ``yaw_enu = pi/2 - yaw_ned``。

安全三层（物理 / 软件 / 急停）
------------------------------
1. 物理限幅：速度上限、加速度斜率限幅、最低高度、100x100 电子围栏。
2. 软件看门狗：cmd_vel 超时 → 原地悬停；MAVLink 断链 → 打印并按悬停处理。
   解锁前检查 SYS_STATUS 健康位，不健康拒绝解锁（除 ``--force-arm``）。
3. 急停：enable=False 或节点退出 / Ctrl-C → LAND，落地后 disarm。

用法
----
    # 1) 先把 PX4 挂到 world 上（前台常驻）
    bash scripts/px4_sitl_v4.sh

    # 2) 另开终端起桥接（只跟随 /uav1/cmd_vel）
    source /opt/ros/jazzy/setup.bash
    ros2 run click_nav_v8 px4_offboard_bridge --ros-args -p platform:=uav1

    # 3) 再起点击导航（uav1 的 cmd_vel 现在驱动 PX4 而不是 gz 速度环）
    ros2 launch click_nav_v8 click_nav_sim.launch.py scene:=v4

自检（不起 ROS，只验证 MAVLink 与状态机）：
    python3 px4_offboard_bridge.py --selftest
"""
from __future__ import annotations

import argparse
import math
import struct
import sys
import threading
import time

try:
    from pymavlink import mavutil
except ImportError:  # pragma: no cover
    sys.stderr.write(
        "[bridge] 缺少 pymavlink。系统 python 没有 pip，最快的办法是复用 venv 里那份：\n"
        "  cp -a ~/mav_venv/lib/python3.12/site-packages/pymavlink "
        "~/.local/lib/python3.12/site-packages/\n")
    raise

# ---------------- MAVLink 常量 ----------------
PX4_MAIN_MODE_OFFBOARD = 6
FRAME_LOCAL_NED = 1
# 只用速度位：忽略 位置(1|2|4) / 加速度(64|128|256) / 力(512) / yaw(1024) / yaw_rate(2048)
MASK_VEL_ONLY = 1 | 2 | 4 | 64 | 128 | 256 | 512 | 1024 | 2048  # = 4039
# 只用位置+偏航：忽略 速度(8|16|32) / 加速度 / 力 / yaw_rate
MASK_POS_ONLY = 8 | 16 | 32 | 64 | 128 | 256 | 512 | 2048       # = 3576

STATUS_BITS = [
    (1 << 0, "3D_GYRO"), (1 << 1, "3D_ACCEL"), (1 << 2, "3D_MAG"),
    (1 << 3, "ABS_PRESSURE"), (1 << 4, "DIFF_PRESSURE"), (1 << 5, "GPS"),
    (1 << 6, "OPTICAL_FLOW"), (1 << 7, "VISION_POS"), (1 << 8, "LASER_POS"),
    (1 << 9, "EXT_GROUND_TRUTH"), (1 << 10, "ANGULAR_RATE_CTRL"),
    (1 << 11, "ATTITUDE_STAB"), (1 << 12, "YAW_POS"), (1 << 13, "Z_ALT_CTRL"),
    (1 << 14, "XY_POS_CTRL"), (1 << 15, "MOTOR_OUTPUTS"), (1 << 16, "RC_RECEIVER"),
    (1 << 17, "3D_GYRO2"), (1 << 18, "3D_ACCEL2"), (1 << 19, "3D_MAG2"),
    (1 << 20, "GEOFENCE"), (1 << 21, "AHRS"), (1 << 22, "TERRAIN"),
    (1 << 23, "REVERSE_MOTOR"), (1 << 24, "LOGGING"), (1 << 25, "BATTERY"),
]


def decode_bits(mask: int) -> str:
    names = [n for bit, n in STATUS_BITS if mask & bit]
    return ", ".join(names) if names else "(无)"


def encode_param(value: float, ptype: int) -> float:
    """整型参数要把 int 的位模式塞进 float 字段，否则 PX4 会读成 1.2e9。"""
    fmt = {1: "<B", 2: "<b", 3: "<H", 4: "<h", 5: "<I", 6: "<i", 7: "<Q", 8: "<q"}.get(ptype)
    if fmt is None:
        return float(value)
    return struct.unpack("<f", struct.pack(fmt, int(value)))[0]


def decode_param(raw: float, ptype: int) -> float:
    fmt = {1: "<B", 2: "<b", 3: "<H", 4: "<h", 5: "<I", 6: "<i", 7: "<Q", 8: "<q"}.get(ptype)
    if fmt is None:
        return float(raw)
    return float(struct.unpack(fmt, struct.pack("<f", raw))[0])


class Link:
    """MAVLink 链路：一个 reader 线程 + 一个 20 Hz streamer。

    **一个 socket 只能有一个 recv_match 消费者** —— 两个线程同时 recv 会互相抢包，
    表现为 PARAM_VALUE / STATUSTEXT 全部随机丢失（这个坑已踩过）。
    所以 PARAM_VALUE 由 reader 落到回执表，其他代码只查表。
    """

    def __init__(self, url: str, sysid: int = 255, verbose: bool = True, log=None):
        self.url = url
        self.verbose = verbose
        self._log = log or (lambda s: print(s, flush=True))

        self.m = mavutil.mavlink_connection(url, source_system=sysid, source_component=190)
        # 注意：sysid 是**目标**系统号（PX4 一般是 1），不是我们自己的 255。
        # 写成 255 时 PX4 会静默忽略 COMMAND_LONG（现象：arm 命令发了、但永远不 armed）。
        self.sysid = 0
        self.compid = 1

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._param_ack: dict[str, tuple[float, int]] = {}

        self.armed = False
        self.mode = "?"
        self.landed = True
        self.pos_ned = (0.0, 0.0, 0.0)
        self.yaw_ned = 0.0
        self.has_pos = False
        self.sys_status: tuple[int, int, int] | None = None
        self.gps: tuple[int, int, float, float] | None = None

        self._sp = (0.0, 0.0, 0.0, 0.0)   # NED 速度 + yaw_rate（或 位置 + yaw）
        self._sp_kind = "vel"             # "vel" | "pos"
        self._last_msg_t = 0.0

        self._reader_th: threading.Thread | None = None
        self._stream_th: threading.Thread | None = None

    # ---------- 连接 ----------
    def wait_heartbeat(self, timeout: float = 40.0) -> bool:
        self._log(f"[link] 等待 PX4 心跳 {self.url} ...")
        msg = self.m.wait_heartbeat(timeout=timeout)
        if msg is None:
            return False
        self.sysid = self.m.target_system
        self.compid = self.m.target_component
        self._log(f"[link] 心跳 sysid={msg.get_srcSystem()} compid={self.compid} "
                  f"（命令目标 sys={self.sysid}）")
        return True

    def age(self) -> float:
        t = self._last_msg_t
        return 1e9 if t == 0.0 else time.monotonic() - t

    def start(self) -> None:
        self._reader_th = threading.Thread(target=self._reader, daemon=True)
        self._reader_th.start()
        self._stream_th = threading.Thread(target=self._streamer, daemon=True)
        self._stream_th.start()

    def close(self) -> None:
        self._stop.set()
        time.sleep(0.2)
        try:
            self.m.close()
        except Exception:
            pass

    def _reader(self) -> None:
        while not self._stop.is_set():
            msg = self.m.recv_match(blocking=True, timeout=0.5)
            if msg is None:
                continue
            self._last_msg_t = time.monotonic()
            t = msg.get_type()
            if t == "HEARTBEAT":
                # 只认 PX4 的心跳（我们自己也发 GCS 心跳，source_system=255）
                if msg.get_srcSystem() == self.sysid:
                    with self._lock:
                        self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                        self.mode = mavutil.mode_string_v10(msg)
            elif t == "PARAM_VALUE":
                name = msg.param_id
                if isinstance(name, bytes):
                    name = name.decode("utf-8", "replace")
                self._param_ack[name.rstrip("\x00")] = (msg.param_value, msg.param_type)
            elif t == "LOCAL_POSITION_NED":
                with self._lock:
                    self.pos_ned = (msg.x, msg.y, msg.z)
                    self.has_pos = True
            elif t == "ATTITUDE":
                with self._lock:
                    self.yaw_ned = msg.yaw
            elif t == "EXTENDED_SYS_STATE":
                with self._lock:
                    self.landed = (msg.landed_state ==
                                   mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND)
            elif t == "SYS_STATUS":
                with self._lock:
                    self.sys_status = (msg.onboard_control_sensors_present,
                                       msg.onboard_control_sensors_enabled,
                                       msg.onboard_control_sensors_health)
            elif t == "GPS_RAW_INT":
                with self._lock:
                    self.gps = (msg.fix_type, msg.satellites_visible, msg.eph, msg.epv)
            elif t == "STATUSTEXT" and self.verbose:
                txt = msg.text.decode("utf-8", "replace") if isinstance(msg.text, bytes) else str(msg.text)
                self._log(f"[px4] {txt}")

    def _streamer(self) -> None:
        hb = self.m.mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0, 0, mavutil.mavlink.MAV_STATE_ACTIVE)
        n = 0
        while not self._stop.is_set():
            with self._lock:
                a, b, c, d = self._sp
                kind = self._sp_kind
            try:
                if kind == "pos":
                    self.m.mav.set_position_target_local_ned_send(
                        0, self.sysid, self.compid, FRAME_LOCAL_NED, MASK_POS_ONLY,
                        a, b, c,                # 位置 NED
                        0.0, 0.0, 0.0,
                        0.0, 0.0, 0.0,
                        d, 0.0)                 # yaw
                else:
                    self.m.mav.set_position_target_local_ned_send(
                        0, self.sysid, self.compid, FRAME_LOCAL_NED, MASK_VEL_ONLY,
                        0.0, 0.0, 0.0,          # 位置：被 mask 忽略
                        a, b, c,                # 速度 NED
                        0.0, 0.0, 0.0,          # 加速度：被 mask 忽略
                        0.0, d)
            except Exception as e:  # 链路断了也别让线程死掉
                if self.verbose:
                    self._log(f"[link] 发 setpoint 失败: {e}")
            if n % 20 == 0:  # 1 Hz GCS 心跳，清 "No connection to the GCS"
                try:
                    self.m.mav.send(hb)
                except Exception:
                    pass
            n += 1
            time.sleep(0.05)

    # ---------- 指令 ----------
    def set_velocity(self, vx: float, vy: float, vz: float, yaw_rate: float = 0.0) -> None:
        with self._lock:
            self._sp = (float(vx), float(vy), float(vz), float(yaw_rate))
            self._sp_kind = "vel"

    def set_position(self, x: float, y: float, z: float, yaw: float = 0.0) -> None:
        with self._lock:
            self._sp = (float(x), float(y), float(z), float(yaw))
            self._sp_kind = "pos"

    def command(self, cmd: int, *params: float) -> None:
        p = list(params) + [0.0] * (7 - len(params))
        self.m.mav.command_long_send(self.sysid, self.compid, cmd, 0, *p[:7])

    def arm(self, force: bool = False) -> None:
        self.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                     1, 21196 if force else 0)

    def disarm(self) -> None:
        self.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)

    def land(self) -> None:
        self.command(mavutil.mavlink.MAV_CMD_NAV_LAND)

    def set_offboard(self) -> None:
        self.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                     mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                     PX4_MAIN_MODE_OFFBOARD)

    def run_prearm(self) -> None:
        self.command(mavutil.mavlink.MAV_CMD_RUN_PREARM_CHECKS)

    def set_param(self, name: str, value: float, timeout: float = 4.0) -> bool:
        is_int = float(value).is_integer()
        for ptype in ((6, 9) if is_int else (9, 6)):
            self._param_ack.pop(name, None)
            self.m.mav.param_set_send(self.sysid, self.compid, name.encode(),
                                      encode_param(value, ptype), ptype)
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                if name in self._param_ack:
                    raw, got_type = self._param_ack.pop(name)
                    got = decode_param(raw, got_type)
                    ok = abs(got - float(value)) < 1e-2
                    self._log(f"[param] {name} = {got:g} (type={got_type}) "
                              f"{'OK' if ok else '值不符'}")
                    return ok
                time.sleep(0.1)
        return False

    def apply_unlock_params(self) -> None:
        # 跳过电源检查（SITL 无 power module）；894281 = CBRK_SUPPLY_CHK_KEY
        self.set_param("CBRK_SUPPLY_CHK", 894281)
        # GZBridge 里 fix_type=3 的条件是 SIM_GPS_USED >= 4
        self.set_param("SIM_GPS_USED", 10)
        self.set_param("COM_DISARM_LAND", 0)

    # ---------- 读取 ----------
    def health_bad(self) -> int:
        with self._lock:
            ss = self.sys_status
        if ss is None:
            return -1  # 未知
        present, enabled, health = ss
        return present & enabled & ~health

    def yaw_enu(self) -> float:
        with self._lock:
            y = self.yaw_ned
        # NED yaw: 0=北、顺时针正；ENU yaw: 0=东、逆时针正
        return math.pi / 2.0 - y

    def pos(self) -> tuple[float, float, float]:
        with self._lock:
            return self.pos_ned


def body_to_ned(vx_b: float, vy_b: float, vz_up: float, yaw_enu: float) -> tuple[float, float, float]:
    """机体系水平 + 世界竖直 -> NED 速度。

    机体系 -> ENU 用 R(+yaw)（nav_core.body_frame 是 R(-yaw)，这里是它的逆）；
    ENU -> NED 交换 x/y 并把 z 取反。
    """
    c, s = math.cos(yaw_enu), math.sin(yaw_enu)
    wx = c * vx_b - s * vy_b
    wy = s * vx_b + c * vy_b
    return wy, wx, -vz_up


# ============================ ROS 节点 ============================
def make_node():
    """延迟到真正跑 ROS 时才 import，这样 --selftest 不需要 ROS 环境。"""
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import QoSProfile
    from std_msgs.msg import Bool

    class Px4OffboardBridge(Node):
        def __init__(self):
            super().__init__("px4_offboard_bridge")

            p = self.declare_parameter
            p("platform", "uav1")
            p("url", "udpin:0.0.0.0:14550")
            p("cmd_topic", "")
            p("enable_topic", "")
            p("odom_topic", "")
            p("max_v", 2.5)
            p("max_vz", 1.0)
            p("max_accel", 2.0)
            p("cmd_timeout", 1.0)
            p("min_z", 0.35)
            p("max_z", 9.3)
            p("fence", 48.0)
            p("control_mode", "position")   # position | velocity
            p("origin_x", 0.0)
            p("origin_y", 0.0)
            p("origin_z", 0.0)
            p("publish_odom", True)
            p("apply_params", True)
            p("force_arm", False)
            p("dry_run", False)

            g = lambda n: self.get_parameter(n).value
            self.platform = g("platform")
            self.max_v = float(g("max_v"))
            self.max_vz = float(g("max_vz"))
            self.max_accel = float(g("max_accel"))
            self.cmd_timeout = float(g("cmd_timeout"))
            self.min_z = float(g("min_z"))
            self.max_z = float(g("max_z"))
            self.fence = float(g("fence"))
            self.control_mode = str(g("control_mode")).lower()
            self.origin = (float(g("origin_x")), float(g("origin_y")), float(g("origin_z")))
            self.publish_odom = bool(g("publish_odom"))
            self.force_arm = bool(g("force_arm"))
            self.dry_run = bool(g("dry_run"))

            cmd_topic = g("cmd_topic") or f"/{self.platform}/cmd_vel"
            enable_topic = g("enable_topic") or f"/{self.platform}/enable"

            self.link = Link(str(g("url")), verbose=True,
                             log=lambda s: self.get_logger().info(s))
            if not self.link.wait_heartbeat():
                self.get_logger().error("没有 PX4 心跳：先跑 scripts/px4_sitl_v4.sh")
                raise RuntimeError("no heartbeat")
            self.link.start()

            if bool(g("apply_params")):
                self.link.apply_unlock_params()

            self._enable = False
            self._cmd = (0.0, 0.0, 0.0)
            self._last_cmd = 0.0
            self._sent = (0.0, 0.0, 0.0)
            self._tgt: list[float] | None = None
            self._phase = "IDLE"      # IDLE / ARMING / OFFBOARD / LANDING
            self._t_phase = time.monotonic()
            self._land_tries = 0
            self._warned_link = 0.0
            self._warned_bad = 0.0

            qos = QoSProfile(depth=10)
            self.create_subscription(Twist, cmd_topic, self._on_cmd, qos)
            self.create_subscription(Bool, enable_topic, self._on_enable, qos)
            self.pub_odom = (self.create_publisher(Odometry, f"/{self.platform}/odom", qos)
                             if self.publish_odom else None)

            self.create_timer(0.05, self._tick)          # 20 Hz 控制
            self.create_timer(0.1, self._publish_odom)   # 10 Hz 位姿
            self.create_timer(2.0, self._report)         # 2 Hz 状态行

            self.get_logger().info(
                f"[bridge] {self.platform}: {cmd_topic} -> PX4 offboard | "
                f"enable={enable_topic} | max_v={self.max_v:.1f} max_vz={self.max_vz:.1f} "
                f"fence=±{self.fence:.0f} min_z={self.min_z:.2f} mode={self.control_mode} "
                f"odom={'publish' if self.publish_odom else 'off'}"
                f"{' [DRY-RUN]' if self.dry_run else ''}")

        # ---------- 回调 ----------
        def _on_cmd(self, msg: Twist) -> None:
            self._cmd = (float(msg.linear.x), float(msg.linear.y), float(msg.linear.z))
            self._last_cmd = time.monotonic()

        def _on_enable(self, msg: Bool) -> None:
            want = bool(msg.data)
            if want != self._enable:
                self.get_logger().info(f"[bridge] enable {self._enable} -> {want}")
            self._enable = want

        # ---------- 安全限幅 ----------
        def _clamp(self, vx: float, vy: float, vz: float) -> tuple[float, float, float]:
            # 速度上限（先限竖直，再按矢量模限水平，避免"斜着更快"）
            vz = max(-self.max_vz, min(self.max_vz, vz))
            n = math.hypot(vx, vy)
            if n > self.max_v:
                k = self.max_v / n
                vx, vy = vx * k, vy * k
            # 加速度斜率限幅：一拍最多变 max_accel*dt
            dt = 0.05
            dv_max = self.max_accel * dt
            sx, sy, sz = self._sent
            vx = sx + max(-dv_max, min(dv_max, vx - sx))
            vy = sy + max(-dv_max, min(dv_max, vy - sy))
            vz = sz + max(-dv_max, min(dv_max, vz - sz))
            return vx, vy, vz

        def _guard(self, vx: float, vy: float, vz: float) -> tuple[float, float, float]:
            """最低高度 + 电子围栏：越界方向的速度直接清零。

            符号不要搞反：NED 里 vz>0 是**下降**、vz<0 是上升。
            所以"低于最低高度"时要拦的是 vz>0（继续往下压），而不是 vz<0
            —— 后者是唯一能把飞机从地面拉起来的合法方向。
            """
            px, py, pz = self.link.pos()
            alt = -pz                      # NED z 向下为正
            if alt < self.min_z and vz > 0:
                vz = 0.0                   # 已低于最低高度，不许继续下降
            # NED -> ENU 位置（+ origin）
            ex, ey = py + self.origin[1], px + self.origin[0]
            # 越界时把"朝外"的分量清零（NED: x=北, y=东）
            en, ee = vx, vy
            if ex > self.fence and en > 0:
                en = 0.0
            if ex < -self.fence and en < 0:
                en = 0.0
            if ey > self.fence and ee > 0:
                ee = 0.0
            if ey < -self.fence and ee < 0:
                ee = 0.0
            return en, ee, vz

        # ---------- 主循环 ----------
        def _tick(self) -> None:
            now = time.monotonic()

            # 链接看门狗
            if self.link.age() > 3.0:
                if now - self._warned_link > 5.0:
                    self._warned_link = now
                    self.get_logger().warn("[bridge] MAVLink 已 3 s 无消息，悬停等待")
                return

            armed = self.link.armed
            stale = (now - self._last_cmd) > self.cmd_timeout

            # 机体系速度；未使能 / 指令过期 -> 0（悬停，不是落地）
            vbx, vby, vz_up = self._cmd if (self._enable and not stale) else (0.0, 0.0, 0.0)

            vx, vy, vz = body_to_ned(vbx, vby, vz_up, self.link.yaw_enu())
            vx, vy, vz = self._clamp(vx, vy, vz)
            vx, vy, vz = self._guard(vx, vy, vz)
            self._sent = (vx, vy, vz)

            # ---- 状态机 ----
            if self._enable and not armed and self._phase == "IDLE":
                bad = self.link.health_bad()
                if bad == -1:
                    if now - self._warned_bad > 5.0:
                        self._warned_bad = now
                        self.get_logger().warn("[bridge] 还没收到 SYS_STATUS，暂不解锁")
                elif bad != 0 and not self.force_arm:
                    if now - self._warned_bad > 5.0:
                        self._warned_bad = now
                        self.get_logger().error(
                            f"[bridge] 拒绝解锁：不健康子系统 {decode_bits(bad)}")
                else:
                    self.link.run_prearm()
                    self.link.arm(force=self.force_arm)
                    self._phase = "ARMING"
                    self._t_phase = now
                    self.get_logger().info("[bridge] 已发解锁，等待 armed")

            elif self._phase == "ARMING":
                if armed:
                    self.link.set_offboard()
                    self._phase = "OFFBOARD"
                    self._tgt = list(self.link.pos())
                    self._t_phase = now
                    self.get_logger().info("[bridge] 已切 OFFBOARD，开始跟随 cmd_vel")
                elif now - self._t_phase > 8.0:
                    self.get_logger().error("[bridge] 解锁超时，回 IDLE")
                    self._phase = "IDLE"

            elif self._phase == "OFFBOARD":
                if not self._enable:
                    self.link.land()
                    self._phase = "LANDING"
                    self._t_phase = now
                    self._land_tries = 0
                    self.get_logger().info("[bridge] 收到 disable，切 LAND")

            elif self._phase == "LANDING":
                if not armed:
                    self._phase = "IDLE"
                    self.get_logger().info("[bridge] 已上锁，回 IDLE")
                elif now - self._t_phase > 4.0:
                    alt = -self.link.pos()[2]
                    if alt < 0.25 or self.link.landed:
                        self.link.disarm()
                    else:
                        self.link.land()   # 继续降
                    self._t_phase = now
                    self._land_tries += 1
                    if self._land_tries > 15:
                        self.get_logger().error("[bridge] 降落超时，保持 LANDING")
                        self._t_phase = now + 3600  # 不再重试

            if self.dry_run:
                return

            if self.control_mode == "position":
                # 位置模式：把 click_nav 的速度指令积分成目标点，交给 PX4 的位置环。
                # 为什么默认用这个：同一台机、同一个世界，MAVLink 纯速度 setpoint
                # 实测只能跟踪到命令值的 ~25%（命令 0.8 得 0.2 m/s），而位置 setpoint
                # 能稳爬 1.67 m。位置环是这条链路上唯一被实测证明可靠的一环。
                if self._tgt is None:
                    self._tgt = list(self.link.pos())
                if self._phase == "OFFBOARD" and self._enable:
                    dt = 0.05
                    self._tgt[0] += vx * dt
                    self._tgt[1] += vy * dt
                    self._tgt[2] += vz * dt
                else:
                    # 不在受控飞行态：目标钉在当前位置，避免重新接管时跳变
                    self._tgt = list(self.link.pos())
                alt = -self._tgt[2]
                lo = self.min_z if self.link.armed else -0.2
                alt = max(lo, min(self.max_z, alt))
                self._tgt[2] = -alt
                self._tgt[0] = max(-self.fence, min(self.fence, self._tgt[0]))
                self._tgt[1] = max(-self.fence, min(self.fence, self._tgt[1]))
                self.link.set_position(self._tgt[0], self._tgt[1], self._tgt[2], 0.0)
            else:
                self.link.set_velocity(vx, vy, vz, 0.0)

        def _publish_odom(self) -> None:
            if self.pub_odom is None or not self.link.has_pos:
                return
            px, py, pz = self.link.pos()
            yaw = self.link.yaw_enu()
            ox, oy, oz = self.origin
            msg = Odometry()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "map"
            msg.child_frame_id = f"{self.platform}/base"
            msg.pose.pose.position.x = float(py + oy)   # NED y = 东
            msg.pose.pose.position.y = float(px + ox)   # NED x = 北
            msg.pose.pose.position.z = float(-pz + oz)
            msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
            msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
            vx, vy, vz = self._sent
            msg.twist.twist.linear.x = float(vy)        # 东
            msg.twist.twist.linear.y = float(vx)        # 北
            msg.twist.twist.linear.z = float(-vz)
            self.pub_odom.publish(msg)

        def _report(self) -> None:
            p = self.link.pos()
            bad = self.link.health_bad()
            self.get_logger().info(
                f"[state] phase={self._phase} en={int(self._enable)} armed={int(self.link.armed)} "
                f"mode={self.link.mode} alt={-p[2]:+.2f} "
                f"vcmd=({self._sent[0]:+.2f},{self._sent[1]:+.2f},{self._sent[2]:+.2f})NED "
                f"bad={decode_bits(bad) if bad >= 0 else '?'}")

        def shutdown(self) -> None:
            """急停：让 PX4 自己降落，再断链（不要直接关进程把飞机扔在空中）。"""
            try:
                if self.link.armed:
                    self.get_logger().warn("[bridge] 退出：发 LAND")
                    self.link.set_velocity(0.0, 0.0, 0.0)
                    for _ in range(30):
                        self.link.land()
                        time.sleep(1.0)
                        if not self.link.armed:
                            break
                    if self.link.armed:
                        self.link.disarm()
            except Exception as e:
                self.get_logger().error(f"[bridge] 退出时降落失败: {e}")
            finally:
                self.link.close()

    return Px4OffboardBridge


# ============================ 自检（无 ROS） ============================
def selftest() -> int:
    ok = True

    def chk(name, cond, detail=""):
        nonlocal ok
        ok = ok and bool(cond)
        print(f"  [{'PASS' if cond else 'FAIL'}] {name} {detail}")

    print("== 坐标变换 ==")
    # yaw=0（机头朝东/ENU +X）：body(1,0) 应变成 NED (vx=0 北, vy=1 东)
    v = body_to_ned(1.0, 0.0, 0.0, 0.0)
    chk("yaw=0 前飞 -> NED 东向", abs(v[0]) < 1e-9 and abs(v[1] - 1.0) < 1e-9, f"{v}")
    # yaw=pi/2（机头朝北）：body(1,0) 应变成 NED (vx=1 北, vy=0)
    v = body_to_ned(1.0, 0.0, 0.0, math.pi / 2)
    chk("yaw=90° 前飞 -> NED 北向", abs(v[0] - 1.0) < 1e-9 and abs(v[1]) < 1e-9, f"{v}")
    # 竖直：向上 1 m/s 应变成 NED vz=-1
    chk("上升 -> NED vz<0", body_to_ned(0, 0, 1.0, 0.0)[2] == -1.0)
    # nav_core.body_frame 与 body_to_ned 必须是互逆（同一 yaw）
    yaw = 0.7
    bx, by = math.cos(yaw) * 0.8 + math.sin(yaw) * 0.3, -math.sin(yaw) * 0.8 + math.cos(yaw) * 0.3
    back = body_to_ned(bx, by, 0.0, yaw)
    chk("body_frame 的逆", abs(back[0] - 0.3) < 1e-9 and abs(back[1] - 0.8) < 1e-9, f"{back}")

    print("== 掩码 ==")
    chk("MASK_VEL_ONLY=4039", MASK_VEL_ONLY == 4039, str(MASK_VEL_ONLY))
    for bit, name in ((1, "X"), (2, "Y"), (4, "Z"), (64, "AX"), (512, "FORCE"),
                      (1024, "YAW"), (2048, "YAWRATE")):
        chk(f"忽略 {name}", MASK_VEL_ONLY & bit, "")
    for bit, name in ((8, "VX"), (16, "VY"), (32, "VZ")):
        chk(f"使用 {name}", not (MASK_VEL_ONLY & bit), "")

    print("== 整型参数打包 ==")
    packed = encode_param(894281, 6)
    chk("894281 按 int32 位模式打包", abs(packed) < 1e-33 and packed != 0.0, f"{packed!r}")
    chk("解码回 894281", int(decode_param(packed, 6)) == 894281)

    print("== 健康位解码 ==")
    chk("空掩码", decode_bits(0) == "(无)")
    chk("GPS 位", "GPS" in decode_bits(1 << 5))

    print("\nRESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser(add_help=True)
    ap.add_argument("--selftest", action="store_true", help="只跑纯数学/协议自检，不需要 ROS")
    args, ros_argv = ap.parse_known_args()
    if args.selftest:
        return selftest()

    import rclpy
    from rclpy.executors import ExternalShutdownException

    rclpy.init(args=[sys.argv[0]] + ros_argv)
    node = None
    try:
        try:
            node = make_node()()
        except RuntimeError as e:
            # 没连上 PX4 时不要把整个 launch 拖死：报错、退出码 3，
            # 其余节点（狗、传感器、RViz）照常运行。
            print(f"[bridge] 启动失败：{e}", file=sys.stderr, flush=True)
            return 3
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
