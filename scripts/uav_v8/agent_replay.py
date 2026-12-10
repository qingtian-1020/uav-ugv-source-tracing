#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""agent_replay.py -- 用一条真实轨迹造出 N 个智能体，供 2D 查看器与 STE 消遣。

为什么需要它
    仿真底座里机体 SDF 的话题是写死的（/uav/odom、<robotNamespace>uav</robotNamespace>），
    加第二架必须复制 SDF + 改 world + 改 bridge。在动那些之前，先要能验证
    「多智能体版式是否正确」和「真值 vs 量测曲线是否分得开」。这个节点把
    track_uav.csv 切成若干时间窗，每个窗口当成一个智能体的轨迹，就能在不碰
    仿真底座的前提下得到 3 条互相独立的观测几何。

truth 与 meas 是严格配对的
    sensor_model.py 是纯 Python、不依赖 rclpy，所以这里直接用 CSV 的真值驱动
    MultiSpeciesSensorBank，得到同一时刻、同一位置的量测值。不是事后拼接，
    也不是另查一次 /odor_value。

时间基准
    一律用墙钟（now()），不用 CSV 的 t_ros。理由有二：
      1) dashboard 的 x 轴是 time.time()-t0，STE 的 forget_tau 也用墙钟；
      2) pingpong 回放会让 CSV 时间倒流，dt 变负则一阶滤波的
         a = 1 - exp(-dt/tau) 直接失效。墙钟单调递增，不会踩这个坑。

用法
    python3 agent_replay.py --ros-args \
      -p windows:='uav1:0:240;uav2:30:150;uav3:150:240' -p wind_floor:=1.0
"""
import csv
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, MultiArrayDimension, UInt8MultiArray

from plume_bringup.sensor_model import (MultiSpeciesSensorBank,
                                        make_species_config)

ST_OK, ST_BELOW_LOD, ST_SATURATED, ST_INVALID = 0, 1, 2, 3

COLS = ("t_ros", "x", "y", "z", "c_H2S", "c_NH3", "c_SO2", "u", "v", "w")


class Window:
    """一个智能体的一段轨迹窗口。"""

    def __init__(self, name, rows, fs):
        self.name = name
        self.X = [r[1] for r in rows]
        self.Y = [r[2] for r in rows]
        self.Z = [r[3] for r in rows]
        self.C = [[r[4], r[5], r[6]] for r in rows]     # H2S, NH3, SO2
        self.U = [r[7] for r in rows]
        self.V = [r[8] for r in rows]
        self.W = [r[9] for r in rows]
        self.n = len(rows)
        self.span = (self.n - 1) / fs if fs > 0 else 0.0
        self.lastx = self.X[0] if self.n else 0.0
        self.lasty = self.Y[0] if self.n else 0.0
        self.yaw = 0.0
        self.i = 0

    def peaks(self):
        if not self.n:
            return (0.0, 0.0, 0.0)
        return tuple(max(c[k] for c in self.C) for k in range(3))


class ReplayNode(Node):

    def __init__(self):
        super().__init__("agent_replay")
        d = self.declare_parameter
        d("csv", os.path.expanduser(
            "~/uav_dog_plume/plume_export_v8/track_uav.csv"))
        d("windows", "uav1:0:240;uav2:30:150;uav3:150:240")
        d("rate", 5.0)
        d("speed", 1.0)
        d("loop_mode", "pingpong")        # pingpong / once / hold
        d("wind_mode", "csv")             # csv / fixed
        d("wind_fixed", "2.83,2.83")
        d("wind_floor", 1.0)              # |uv| 低于此值改用主导风
        d("publish_odom", True)
        d("start_delay", 3.0)
        d("z_offset", 0.0)
        d("sensor_model", True)
        d("sensor_profile", "ec")
        d("sensor_species", "H2S,NH3,SO2")
        d("sensor_seed0", 0)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.rate = max(0.5, float(g("rate")))
        self.speed = max(0.05, float(g("speed")))
        self.loop_mode = str(g("loop_mode")).lower()
        self.wind_mode = str(g("wind_mode")).lower()
        wf = [float(v) for v in str(g("wind_fixed")).split(",")]
        self.wind_fix = (wf[0] if len(wf) > 0 else 2.83,
                         wf[1] if len(wf) > 1 else 2.83)
        self.wind_floor = float(g("wind_floor"))
        self.publish_odom = bool(g("publish_odom"))
        self.z_offset = float(g("z_offset"))
        self.use_model = bool(g("sensor_model"))

        # ---- 读 CSV ----
        path = str(g("csv"))
        rows = self._read_csv(path)
        if len(rows) < 10:
            raise RuntimeError("csv too short (%d rows): %s" % (len(rows), path))
        t0, t1 = rows[0][0], rows[-1][0]
        self.fs = (len(rows) - 1) / (t1 - t0) if t1 > t0 else 5.0
        self.get_logger().info(
            "csv: %d rows, %.1f s, %.2f Hz  (%s)"
            % (len(rows), t1 - t0, self.fs, path))

        # ---- 切窗口 ----
        self.windows = []
        for tok in str(g("windows")).split(";"):
            tok = tok.strip()
            if not tok:
                continue
            f = tok.split(":")
            if len(f) < 3:
                self.get_logger().warn("bad window %r ignored" % tok)
                continue
            name = f[0].strip() or "uav%d" % (len(self.windows) + 1)
            a, b = float(f[1]), float(f[2])
            sel = [r for r in rows if a <= r[0] <= b]
            if len(sel) < 10:
                self.get_logger().warn(
                    "window %s [%.0f,%.0f] only %d rows, skipped"
                    % (name, a, b, len(sel)))
                continue
            w = Window(name, sel, self.fs)
            self.windows.append(w)
            pk = w.peaks()
            self.get_logger().info(
                "  %-6s [%3.0f,%3.0f] %4d pts  %.1f s  x[%.1f,%.1f] "
                "y[%.1f,%.1f] z[%.2f,%.2f]  peak H2S %.2f / NH3 %.0f / SO2 %.2f"
                % (name, a, b, w.n, w.span, min(w.X), max(w.X),
                   min(w.Y), max(w.Y), min(w.Z), max(w.Z),
                   pk[0], pk[1], pk[2]))
        if not self.windows:
            raise RuntimeError("no usable window in %r" % g("windows"))

        # ---- 传感器模型（每智能体一套，种子不同）----
        order = [s.strip() for s in str(g("sensor_species")).split(",") if s.strip()]
        seed0 = int(g("sensor_seed0"))
        self.order = order
        for i, w in enumerate(self.windows):
            if self.use_model:
                cfgs = [make_species_config(s, str(g("sensor_profile")))
                        for s in order]
                w.bank = MultiSpeciesSensorBank(cfgs, seed=seed0 + 101 * i)
            else:
                w.bank = None
            w.pub_truth = self.create_publisher(
                Float32MultiArray, "/plume/%s/gas_ppm" % w.name, 10)
            if self.use_model:
                w.pub_meas = self.create_publisher(
                    Float32MultiArray, "/plume/%s/gas_meas" % w.name, 10)
                w.pub_status = self.create_publisher(
                    UInt8MultiArray, "/plume/%s/status" % w.name, 10)
            else:
                w.pub_meas = w.pub_status = None
            w.pub_pose = self.create_publisher(
                PoseStamped, "/plume/%s/pose" % w.name, 10)
            w.pub_wind = self.create_publisher(
                Vector3Stamped, "/plume/%s/wind" % w.name, 10)
            w.pub_odom = (self.create_publisher(
                Odometry, "/%s/odom" % w.name, 10) if self.publish_odom else None)

        self.t_wall0 = time.time() + float(g("start_delay"))
        self._layout = None
        self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(
            "replay up: %d agents, rate=%.1f Hz, speed=%.2f, loop=%s, "
            "wind=%s(floor %.2f), model=%s"
            % (len(self.windows), self.rate, self.speed, self.loop_mode,
               self.wind_mode, self.wind_floor, self.use_model))

    # ------------------------------------------------------------------
    def _read_csv(self, path):
        out = []
        with open(path, newline="") as f:
            rd = csv.reader(f)
            head = next(rd, None)
            if head is None:
                return out
            idx = [head.index(c) if c in head else i
                   for i, c in enumerate(COLS)]
            for row in rd:
                if len(row) < len(COLS):
                    continue
                try:
                    out.append([float(row[idx[k]]) for k in range(len(COLS))])
                except ValueError:
                    continue
        # t_ros 是绝对 epoch（如 1794024035.6），而 windows 参数写的是相对秒数，
        # 这里统一归一化到「相对首行」的秒，后面的窗口筛选和索引才对得上。
        if out:
            t_base = out[0][0]
            for r in out:
                r[0] -= t_base
        return out

    def _layout_msg(self, labels):
        if self._layout is None:
            self._layout = {}
        key = tuple(labels)
        if key not in self._layout:
            from std_msgs.msg import MultiArrayLayout
            lay = MultiArrayLayout()
            lay.dim = [MultiArrayDimension(label=lb, size=1, stride=1)
                       for lb in labels]
            lay.data_offset = 0
            self._layout[key] = lay
        return self._layout[key]

    def tick(self):
        now = time.time()
        dt = now - self.t_wall0
        if dt < 0.0:
            return
        stamp = self.get_clock().now().to_msg()

        for w in self.windows:
            span = w.span
            if span <= 0.0:
                continue
            u = dt * self.speed
            if self.loop_mode == "pingpong":
                period = 2.0 * span
                u = u % period
                k = u if u <= span else period - u
            elif self.loop_mode == "once":
                k = min(u, span)
            else:                                  # hold
                k = min(u, span)
            i = int(round(k * self.fs))
            i = 0 if i < 0 else (w.n - 1 if i > w.n - 1 else i)
            w.i = i
            self._publish(w, i, stamp, now)

    def _publish(self, w, i, stamp, now):
        x, y, z = w.X[i], w.Y[i], w.Z[i] + self.z_offset

        # 机头方向：位移够大才更新，避免悬停时 yaw 抖成噪声
        if math.hypot(x - w.lastx, y - w.lasty) > 0.02:
            w.yaw = math.atan2(y - w.lasty, x - w.lastx)
        w.lastx, w.lasty = x, y

        # ---- 真值 ----
        conc = w.C[i]                                   # [H2S, NH3, SO2]
        m = Float32MultiArray()
        m.layout = self._layout_msg(self.order)
        m.data = [float(v) for v in conc]
        w.pub_truth.publish(m)

        # ---- 量测（模型本地跑，时间用墙钟保证 dt > 0）----
        if w.bank is not None:
            rdg = w.bank.update(now, conc, (x, y, z))
            mm = Float32MultiArray()
            mm.layout = self._layout_msg(self.order)
            mm.data = [float(r.ppm) for r in rdg]
            w.pub_meas.publish(mm)
            st = UInt8MultiArray()
            st.layout = self._layout_msg(self.order)
            st.data = [int(r.status) for r in rdg]
            w.pub_status.publish(st)

        # ---- 位姿 ----
        ps = PoseStamped()
        ps.header.stamp = stamp
        ps.header.frame_id = "map"
        ps.pose.position.x = x
        ps.pose.position.y = y
        ps.pose.position.z = z
        ps.pose.orientation.z = math.sin(w.yaw / 2.0)
        ps.pose.orientation.w = math.cos(w.yaw / 2.0)
        w.pub_pose.publish(ps)

        # ---- 风 ----
        u, v = w.U[i], w.V[i]
        if self.wind_mode == "fixed" or math.hypot(u, v) < self.wind_floor:
            u, v = self.wind_fix
        ws = Vector3Stamped()
        ws.header.stamp = stamp
        ws.header.frame_id = "map"
        ws.vector.x = u
        ws.vector.y = v
        ws.vector.z = w.W[i]
        w.pub_wind.publish(ws)

        # ---- odom（dashboard 画轨迹）----
        if w.pub_odom is not None:
            od = Odometry()
            od.header.stamp = stamp
            od.header.frame_id = "odom"
            od.child_frame_id = "%s/base_link" % w.name
            od.pose.pose = ps.pose
            od.twist.twist.linear.x = u
            od.twist.twist.linear.y = v
            w.pub_odom.publish(od)


def main():
    rclpy.init()
    node = ReplayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
