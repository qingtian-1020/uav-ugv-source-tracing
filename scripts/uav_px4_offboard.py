#!/usr/bin/env python3
"""PX4 SITL GCS + offboard driver (MAVLink, no px4_msgs needed).

Why MAVLink instead of XRCE/px4_msgs: the XRCE agent path needs `px4_msgs`
(clone + colcon build), and the network here is too slow for that. This script
talks to PX4's `mavlink` instance (udp 18570 -> 14550) exactly like QGC would,
so it can also clear the "No connection to the GCS" preflight.

Subcommands:
  checks           只读：打印心跳、STATUSTEXT、当前模式
  params           设置解锁所需参数
  arm              解锁 / 上锁
  fly              完整流程：参数 -> 流式 setpoint -> OFFBOARD -> 起飞 -> 平移 -> 降落

用法:
  px4_gcs.py fly --alt 2.0 --dx 3 --dy 0 --hold 8
"""
from __future__ import annotations

import argparse
import struct
import sys
import threading
import time

from pymavlink import mavutil

# ---- PX4 常量 ----
PX4_MAIN_MODE_OFFBOARD = 6
MASK_POS_ONLY = 3576  # 0b0000111111111000: 只用位置+偏航，忽略速度/加速度/yaw_rate
FRAME_LOCAL_NED = 1
FRAME_LOCAL_OFFSET_NED = 7

# MAV_SYS_STATUS_SENSOR 位名（用来把 health 位掩码翻译成人话）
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
    off = [name for bit, name in STATUS_BITS if mask & bit]
    return ", ".join(off) if off else "(无)"


def print_health(g: "Gcs") -> None:
    with g._lock:
        ss = g.sys_status
    if ss is None:
        print("[health] 还没收到 SYS_STATUS", flush=True)
        return
    present, enabled, health = ss
    with g._lock:
        gps = g.gps
    if gps is None:
        print("[health] 还没收到 GPS_RAW_INT", flush=True)
    else:
        print(f"[health] GPS fix_type={gps[0]} (0=无 2=2D 3=3D) sats={gps[1]} eph={gps[2]:.2f}", flush=True)
    bad = present & enabled & ~health
    print(f"[health] present=0x{present:08X} enabled=0x{enabled:08X} health=0x{health:08X}", flush=True)
    print(f"[health] 不健康的子系统: {decode_bits(bad)}", flush=True)


class Gcs:
    def __init__(self, url: str, sysid: int = 255, verbose: bool = True):
        self.m = mavutil.mavlink_connection(url, source_system=sysid, source_component=190)
        self.verbose = verbose
        self.sysid = 0
        self.compid = 1
        self.sp: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)  # x y z yaw
        self.pos = (0.0, 0.0, 0.0)
        self.has_pos = False
        self.armed = False
        self.mode = "?"
        self._stop = threading.Event()
        self._lock = threading.Lock()
        # 参数回执：只能有一个 recv_match 消费者，所以 PARAM_VALUE 由 _reader 落表，
        # set_param 只轮询这张表（两个线程同时 recv 会互相抢消息，导致全部超时）。
        # 存 (原始 float, mavlink 类型) —— PX4 的 INT32 参数按 float 读出来是 denormal，
        # 必须按类型重解释，否则对比永远失败；发 PARAM_SET 时类型不匹配也会被静默丢弃。
        self._param_ack: dict[str, tuple[float, int]] = {}
        self._msg_count = 0
        self.sys_status: tuple[int, int, int] | None = None
        self.gps: tuple[int, int, float, float] | None = None

    # ---------- 基础 ----------
    def wait_heartbeat(self, timeout: float = 40.0) -> bool:
        hb = self.m.wait_heartbeat(timeout=timeout)
        if hb is None:
            return False
        self.sysid = self.m.target_system
        self.compid = self.m.target_component
        print(f"[gcs] heartbeat from sys={self.sysid} comp={self.compid} "
              f"type={hb.type} autopilot={hb.autopilot} state={hb.base_mode}", flush=True)
        return True

    def _reader(self) -> None:
        while not self._stop.is_set():
            msg = self.m.recv_match(blocking=True, timeout=0.5)
            if msg is None:
                continue
            self._msg_count += 1
            t = msg.get_type()
            if t == "PARAM_VALUE":
                pname = msg.param_id
                if isinstance(pname, bytes):
                    pname = pname.decode("utf-8", "replace")
                self._param_ack[pname.rstrip("\x00")] = (msg.param_value, msg.param_type)
                continue
            if t == "STATUSTEXT":
                txt = msg.text
                if isinstance(txt, bytes):
                    txt = txt.decode("utf-8", "replace")
                if self.verbose:
                    print(f"[statustext] {txt}", flush=True)
            elif t == "GPS_RAW_INT":
                with self._lock:
                    self.gps = (msg.fix_type, msg.satellites_visible, msg.eph, msg.epv)
            elif t == "SYS_STATUS":
                with self._lock:
                    self.sys_status = (msg.onboard_control_sensors_present,
                                       msg.onboard_control_sensors_enabled,
                                       msg.onboard_control_sensors_health)
            elif t == "LOCAL_POSITION_NED":
                with self._lock:
                    self.pos = (msg.x, msg.y, msg.z)
                    self.has_pos = True
            elif t == "HEARTBEAT" and msg.get_srcSystem() == self.sysid:
                with self._lock:
                    self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    self.mode = mavutil.mode_string_v10(msg)
            elif t == "COMMAND_ACK":
                if self.verbose:
                    print(f"[ack] cmd={msg.command} result={msg.result}", flush=True)

    def start_reader(self) -> None:
        threading.Thread(target=self._reader, daemon=True).start()

    def _streamer(self) -> None:
        """20 Hz: 发 GCS 心跳 + offboard setpoint。"""
        hb = self.m.mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0, 0, mavutil.mavlink.MAV_STATE_ACTIVE)
        n = 0
        while not self._stop.is_set():
            with self._lock:
                x, y, z, yaw = self.sp
            self.m.mav.set_position_target_local_ned_send(
                0, self.sysid, self.compid, FRAME_LOCAL_NED, MASK_POS_ONLY,
                x, y, z, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, yaw, 0.0)
            if n % 20 == 0:  # 1 Hz 心跳，清 "No connection to the GCS"
                self.m.mav.send(hb)
            n += 1
            time.sleep(0.05)

    def start_streamer(self) -> None:
        threading.Thread(target=self._streamer, daemon=True).start()

    # ---------- 参数 ----------
    @staticmethod
    def decode_param(raw: float, ptype: int) -> float:
        """PX4 的整形参数在 PARAM_VALUE 里按 float 承载，需按类型重解释。"""
        fmt = {1: "<B", 2: "<b", 3: "<H", 4: "<h", 5: "<I", 6: "<i", 7: "<Q", 8: "<q"}.get(ptype)
        if fmt is None:
            return float(raw)
        return float(struct.unpack(fmt, struct.pack("<f", raw))[0])

    @staticmethod
    def encode_param(value: float, ptype: int) -> float:
        """整型参数：把 int 的位模式塞进 param_value 的 float 字段（MAVLink 规范做法）。

        直接发 894281.0 时 PX4 会把该 float 的位当作 int32 读，得到 1.2e9 这种垃圾值。
        """
        fmt = {1: "<B", 2: "<b", 3: "<H", 4: "<h", 5: "<I", 6: "<i", 7: "<Q", 8: "<q"}.get(ptype)
        if fmt is None:
            return float(value)
        return struct.unpack("<f", struct.pack(fmt, int(value)))[0]

    def set_param(self, name: str, value: float, timeout: float = 5.0) -> bool:
        """先按 INT32 发（PX4 绝大多数开关量是 int），无回执再按 REAL32 重试。"""
        is_int = float(value).is_integer()
        for ptype in ((6, 9) if is_int else (9, 6)):
            self._param_ack.pop(name, None)
            self.m.mav.param_set_send(self.sysid, self.compid, name.encode(),
                                      self.encode_param(value, ptype), ptype)
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                if name in self._param_ack:
                    raw, got_type = self._param_ack.pop(name)
                    got = self.decode_param(raw, got_type)
                    ok = abs(got - float(value)) < 1e-3
                    print(f"[param] {name} = {got:g} (type={got_type}) "
                          f"{'OK' if ok else '值不符'}", flush=True)
                    return ok
                time.sleep(0.1)
        print(f"[param] {name} -> 两种类型都无回执（参数可能不存在）", flush=True)
        return False

    def apply_unlock_params(self) -> None:
        # 1) 跳过电源检查（SITL 无 power module；894281 = CBRK_SUPPLY_CHK_KEY）
        self.set_param("CBRK_SUPPLY_CHK", 894281)
        # 2) 气压计现在是真的可用（world 补了 gz-sim-air-pressure-system），
        #    所以不再需要 SYS_HAS_BARO=0 这条旁路，保留真实气压计更贴近实机。
        # 3) 卫星数（GZBridge 里 fix_type=3 的条件是 SIM_GPS_USED >= 4）
        self.set_param("SIM_GPS_USED", 10)
        # 4) 落地检测放宽，便于 SITL 解锁/降落
        self.set_param("COM_DISARM_LAND", 0)

    # ---------- 动作 ----------
    def command(self, cmd: int, *params: float) -> None:
        p = list(params) + [0.0] * (7 - len(params))
        self.m.mav.command_long_send(self.sysid, self.compid, cmd, 0, *p[:7])

    def arm(self, force: bool = False) -> None:
        self.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1, 21196 if force else 0)

    def disarm(self) -> None:
        self.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)

    def land(self) -> None:
        self.command(mavutil.mavlink.MAV_CMD_NAV_LAND)

    def run_prearm(self, wait: float = 4.0) -> None:
        """让 PX4 立刻重算健康报告（会逐条发 STATUSTEXT），比等周期性报告快。"""
        self.command(mavutil.mavlink.MAV_CMD_RUN_PREARM_CHECKS)
        time.sleep(wait)

    def set_offboard(self) -> None:
        self.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                     mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                     PX4_MAIN_MODE_OFFBOARD)

    def setpoint(self, x: float, y: float, z: float, yaw: float = 0.0) -> None:
        with self._lock:
            self.sp = (x, y, z, yaw)

    def state(self) -> str:
        with self._lock:
            p = self.pos
            return (f"armed={self.armed} mode={self.mode} "
                    f"pos=({p[0]:+.2f},{p[1]:+.2f},{p[2]:+.2f}) has_pos={self.has_pos}")

    def close(self) -> None:
        self._stop.set()
        time.sleep(0.15)


def cmd_checks(g: Gcs) -> int:
    for i in range(6):
        time.sleep(1.0)
        print(f"[state {i}s] {g.state()}", flush=True)
    return 0


def cmd_dump(g: Gcs, pattern: str) -> int:
    """拉全部参数名，按 pattern 过滤，确认某参数在本构建里是否真的存在。"""
    print("[dump] 请求参数全表 ...", flush=True)
    g.m.mav.param_request_list_send(g.sysid, g.compid)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 6:
        time.sleep(0.5)
    names = sorted(g._param_ack.keys())
    print(f"[dump] 共收到 {len(names)} 个参数", flush=True)
    pat = pattern.upper()
    hits = [n for n in names if pat in n]
    print(f"[dump] 含 '{pat}' 的参数（{len(hits)} 个）:", flush=True)
    for n in hits:
        raw, pt = g._param_ack[n]
        print(f"    {n} = {g.decode_param(raw, pt):g} (type={pt})", flush=True)
    return 0


def cmd_params(g: Gcs) -> int:
    g.apply_unlock_params()
    time.sleep(1.0)
    print(f"[state] {g.state()}", flush=True)
    return 0


def cmd_arm(g: Gcs, force: bool) -> int:
    g.start_streamer()
    time.sleep(1.2)
    g.run_prearm(4.0)
    g.arm(force=force)
    for i in range(8):
        time.sleep(1.0)
        print(f"[state {i}s] {g.state()}", flush=True)
        if g.armed:
            break
    ok = g.armed
    g.disarm()
    time.sleep(1.0)
    print(f"[result] armed={ok}", flush=True)
    return 0 if ok else 1


def cmd_fly(g: Gcs, alt: float, dx: float, dy: float, hold: float, yaw: float) -> int:
    g.apply_unlock_params()
    time.sleep(0.8)

    print("[fly] 1) 先流式发 setpoint 1.5 s（PX4 要求先有流再切 OFFBOARD）", flush=True)
    g.start_streamer()
    time.sleep(1.5)

    print("[fly] 1.5) 请求当前健康报告", flush=True)
    g.run_prearm(4.0)
    print_health(g)

    print("[fly] 2) 解锁（先解锁再切 OFFBOARD，PX4 无人机在地面切 OFFBOARD 会被拒）", flush=True)
    g.arm()
    for _ in range(8):
        time.sleep(1.0)
        if g.armed:
            break
    if not g.armed:
        print("[fly] 解锁失败，尝试强制解锁", flush=True)
        g.arm(force=True)
        for _ in range(6):
            time.sleep(1.0)
            if g.armed:
                break
    if not g.armed:
        print(f"[fly] FAIL 未解锁 | {g.state()}", flush=True)
        return 1
    print(f"[fly] 已解锁 | {g.state()}", flush=True)

    print("[fly] 3) 切 OFFBOARD", flush=True)
    for _ in range(6):
        g.set_offboard()
        time.sleep(1.0)
        if "OFFBOARD" in g.mode:
            break
    print(f"[fly] 模式={g.mode} | {g.state()}", flush=True)

    print(f"[fly] 4) 起飞到 {alt} m", flush=True)
    t0 = time.monotonic()
    zmax = -1e9
    while time.monotonic() - t0 < 15:
        g.setpoint(0.0, 0.0, -alt, yaw)
        time.sleep(0.2)
        zmax = max(zmax, -g.pos[2])
        if -g.pos[2] > alt - 0.35:
            break
    print(f"[fly] 到达高度 {-g.pos[2]:.2f} m (目标 {alt}) | {g.state()}", flush=True)

    print(f"[fly] 5) 平移到 ({dx:+.1f},{dy:+.1f}) 并保持 {hold}s", flush=True)
    t0 = time.monotonic()
    while time.monotonic() - t0 < hold:
        g.setpoint(dx, dy, -alt, yaw)
        time.sleep(0.2)
    print(f"[fly] 平移后 | {g.state()}", flush=True)

    print("[fly] 6) 原地降落", flush=True)
    ground = g.pos[2]
    t0 = time.monotonic()
    while time.monotonic() - t0 < 15:
        # 以 0.5 m/s 下降
        g.setpoint(dx, dy, -max(0.0, -ground - 0.5 * (time.monotonic() - t0)), yaw)
        time.sleep(0.2)
        if -g.pos[2] < 0.15:
            break
    print(f"[fly] 落地 | {g.state()}", flush=True)

    # 落地上锁：先用 NAV_LAND 让 PX4 自己判定"已着陆"，再补两次 disarm。
    # 直接 disarm 会被拒（"not landed"），因为 z 还差几厘米。
    for _ in range(3):
        g.land()
        time.sleep(3.0)
        g.disarm()
        time.sleep(2.0)
        if not g.armed:
            break
    print(f"[fly] 上锁状态 armed={g.armed}", flush=True)
    print(f"[fly] 结束 | {g.state()}", flush=True)
    print(f"[fly] zmax={zmax:.2f} m", flush=True)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("action", choices=["checks", "params", "arm", "fly", "dump"])
    ap.add_argument("--pattern", default="BARO")
    ap.add_argument("--url", default="udpin:0.0.0.0:14550")
    ap.add_argument("--alt", type=float, default=2.0)
    ap.add_argument("--dx", type=float, default=0.0)
    ap.add_argument("--dy", type=float, default=0.0)
    ap.add_argument("--yaw", type=float, default=0.0)
    ap.add_argument("--hold", type=float, default=8.0)
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    g = Gcs(args.url, verbose=not args.quiet)
    if not g.wait_heartbeat():
        print("[gcs] FAIL 没有心跳：PX4 是否在跑？端口 18570 是否被占用？", flush=True)
        return 2
    g.start_reader()
    time.sleep(0.5)

    try:
        if args.action == "checks":
            return cmd_checks(g)
        if args.action == "dump":
            return cmd_dump(g, args.pattern)
        if args.action == "params":
            return cmd_params(g)
        if args.action == "arm":
            return cmd_arm(g, args.force)
        return cmd_fly(g, args.alt, args.dx, args.dy, args.hold, args.yaw)
    finally:
        g.close()


if __name__ == "__main__":
    sys.exit(main())
