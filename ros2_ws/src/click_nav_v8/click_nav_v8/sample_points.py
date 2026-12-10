#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sample_points -- 采样点调度器（只负责"去、停、采、记"，不含溯源策略）

为什么单独一个节点
------------------
点击导航是执行层：给一个点，它把你送过去，到了就停。溯源真正缺的是
"谁决定下一个点、到了要停多久、停下来采到什么"。这一层以前没有，
只能在网页上人肉点，所以整条链路里没有任何东西是自动的。

本节点把这一层拆出来，边界划得很清楚：
    · 上游（人工 / 后面的溯源算法）只做一件事：往 ~/queue 或 ~/append 里塞点
    · 本节点负责：排队 -> 逐个下发 -> 等到达 -> 原地驻留 dwell -> 采平均值 -> 落盘
    · 导航本身仍然走 click_nav 原来的 /<platform>/goal_pose +
      /<platform>/execute_goal，一行不改

所以后面接什么算法（信息增益、气味梯度、贝叶斯源项反演）都不用碰导航代码，
只要把点塞进来、读 ~/record 就行。

接口
----
发布
    /<p>/goal_pose      geometry_msgs/PoseStamped   预览（click_nav 的既有接口）
    /<p>/execute_goal   geometry_msgs/PoseStamped   执行
    ~/record            std_msgs/String             每次采完一行 JSON
    ~/state             std_msgs/String             调度器自身状态 JSON
订阅
    ~/queue             geometry_msgs/PoseArray     整队替换
    ~/append            geometry_msgs/PoseArray     追加（算法最常用）
    /<p>/click_nav/status    std_msgs/String        任务状态（等 succeeded）
    /<p>/click_nav/pose      geometry_msgs/PoseStamped
    /<p>/gas_meas            std_msgs/Float32MultiArray
    /<p>/wind_meas           geometry_msgs/Vector3Stamped
服务
    ~/start  ~/pause  ~/clear   std_srvs/Trigger

驻留期为什么要平均
------------------
气体传感器有一阶响应和泵延迟（sensor_suite 里 tau≈1.2 s、泵延迟 0.8 s），
到点瞬间读一口，读到的还是路上那口空气。dwell 里丢掉前 pre_s 秒、
剩下的取均值/标准差，才对应"站在这个点上闻到的浓度"。
"""
import csv
import json
import math
import os
import statistics
import time
from collections import deque

import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped, Vector3Stamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import Trigger

IDLE = "idle"
SENDING = "sending"
DRIVING = "driving"
DWELL = "dwell"


class SamplePlanner(Node):
    def __init__(self):
        super().__init__("sample_points")
        self.declare_parameter("platform", "b2")
        self.declare_parameter("dwell_s", 6.0)
        self.declare_parameter("pre_s", 2.0)          # 驻留期丢弃的开头（传感器滞后）
        self.declare_parameter("arrive_timeout_s", 180.0)
        self.declare_parameter("csv_path", "")
        self.declare_parameter("autostart", False)
        self.declare_parameter("min_gap_m", 0.5)      # 太近的点直接跳过，别原地打转
        self.declare_parameter("points", "")          # "x,y;x,y;x,y,z" 预置队列

        self.p = str(self.get_parameter("platform").value)
        self.dwell = float(self.get_parameter("dwell_s").value)
        self.pre = float(self.get_parameter("pre_s").value)
        self.timeout = float(self.get_parameter("arrive_timeout_s").value)
        self.min_gap = float(self.get_parameter("min_gap_m").value)

        csv_path = str(self.get_parameter("csv_path").value)
        if not csv_path:
            csv_path = os.path.expanduser(f"~/.ros/{self.p}_samples.csv")
        self.csv_path = csv_path
        os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)
        if not os.path.isfile(self.csv_path):
            with open(self.csv_path, "w", newline="") as fh:
                csv.writer(fh).writerow([
                    "idx", "t_sim", "x", "y", "z", "err_m", "dwell_s",
                    "n", "gas_mean", "gas_std", "gas_max",
                    "wind_u", "wind_v", "wind_speed", "wind_dir_deg",
                    "gas_channels"])

        self.queue = deque()          # [(x, y, z)]
        # 预置采样点："x,y;x,y;x,y,z"，方便一条命令就把队列塞进去
        preset = str(self.get_parameter("points").value or "")
        for chunk in preset.split(";"):
            vals = [v for v in chunk.replace(" ", "").split(",") if v]
            if len(vals) >= 2:
                z = float(vals[2]) if len(vals) >= 3 else 0.0
                self.queue.append((float(vals[0]), float(vals[1]), z))
        if self.queue:
            self.get_logger().info(f"预置 {len(self.queue)} 个采样点")
        self.idx = 0
        self.state = IDLE
        self.started = bool(self.get_parameter("autostart").value)
        self.t_state = time.monotonic()

        self.pose = None
        self.task_state = ""
        self.err_m = None
        self.gas = None               # list[float]
        self.wind = None              # (u, v, w)
        self.dwell_buf = []           # [(t, gas_list, wind_tuple)]

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_goal = self.create_publisher(PoseStamped, f"/{self.p}/goal_pose", 10)
        self.pub_exec = self.create_publisher(PoseStamped, f"/{self.p}/execute_goal", 10)
        self.pub_rec = self.create_publisher(String, "~/record", latched)
        self.pub_state = self.create_publisher(String, "~/state", latched)

        self.create_subscription(PoseArray, "~/queue", self.on_queue, 10)
        self.create_subscription(PoseArray, "~/append", self.on_append, 10)
        self.create_subscription(String, f"/{self.p}/click_nav/status", self.on_status, 10)
        self.create_subscription(PoseStamped, f"/{self.p}/click_nav/pose", self.on_pose, 10)
        self.create_subscription(Float32MultiArray, f"/{self.p}/gas_meas", self.on_gas, 10)
        self.create_subscription(Vector3Stamped, f"/{self.p}/wind_meas", self.on_wind, 10)

        self.create_service(Trigger, "~/start", self.on_start)
        self.create_service(Trigger, "~/pause", self.on_pause)
        self.create_service(Trigger, "~/clear", self.on_clear)

        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().info(
            f"sample_points: platform={self.p} dwell={self.dwell}s csv={self.csv_path}")

    # ---------------- 输入 ----------------
    def on_queue(self, msg):
        self.queue = deque((p.position.x, p.position.y, p.position.z) for p in msg.poses)
        self.get_logger().info(f"queue 替换为 {len(self.queue)} 个点")

    def on_append(self, msg):
        for p in msg.poses:
            self.queue.append((p.position.x, p.position.y, p.position.z))
        self.get_logger().info(f"append {len(msg.poses)} 个点，队列 {len(self.queue)}")

    def on_status(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        task = data.get("task") or {}
        self.task_state = str(task.get("state") or "")
        self.err_m = task.get("error_m")

    def on_pose(self, msg):
        self.pose = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)

    def on_gas(self, msg):
        self.gas = [float(v) for v in msg.data]

    def on_wind(self, msg):
        self.wind = (msg.vector.x, msg.vector.y, msg.vector.z)

    def on_start(self, request, response):
        self.started = True
        self.state = IDLE
        response.success = True
        response.message = f"started, queue={len(self.queue)}"
        return response

    def on_pause(self, request, response):
        self.started = False
        self.state = IDLE
        response.success = True
        response.message = "paused"
        return response

    def on_clear(self, request, response):
        self.queue.clear()
        self.dwell_buf = []
        self.state = IDLE
        response.success = True
        response.message = "cleared"
        return response

    # ---------------- 主循环 ----------------
    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.publish_state()

        if not self.started or self.state == IDLE:
            if self.started and self.queue:
                self.next_point(now)
            return

        if self.state == SENDING:
            if self.task_state in ("executing", "planning"):
                self.state = DRIVING
                self.t_state = time.monotonic()
            elif self.task_state in ("failed", "cancelled"):
                self.get_logger().warn(f"目标被拒绝（{self.task_state}），跳过该点")
                self.finish_point(None, now, reason=self.task_state)
            elif time.monotonic() - self.t_state > 10.0:
                self.get_logger().warn("下发 10 s 未被执行，重发一次")
                self.t_state = time.monotonic()
            return

        if self.state == DRIVING:
            if self.task_state == "succeeded":
                self.state = DWELL
                self.t_state = time.monotonic()
                self.dwell_buf = []
            elif self.task_state in ("failed", "cancelled"):
                self.get_logger().warn(f"导航失败（{self.task_state}）")
                self.finish_point(None, now, reason=self.task_state)
            elif time.monotonic() - self.t_state > self.timeout:
                self.get_logger().warn("到点超时，跳过")
                self.finish_point(None, now, reason="timeout")
            return

        if self.state == DWELL:
            elapsed = time.monotonic() - self.t_state
            if elapsed >= self.pre and self.gas is not None:
                self.dwell_buf.append((now, list(self.gas), self.wind))
            if elapsed >= self.dwell:
                self.finish_point(None, now)
            return

    def next_point(self, now):
        if not self.queue:
            self.state = IDLE
            return
        x, y, z = self.queue.popleft()
        if self.pose is not None and math.hypot(x - self.pose[0], y - self.pose[1]) < self.min_gap:
            self.get_logger().info(f"点 ({x:.2f},{y:.2f}) 与当前位姿过近，跳过")
            return
        ps = PoseStamped()
        ps.header.frame_id = "map"
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.position.z = float(z)
        ps.pose.orientation.w = 1.0
        self.pub_goal.publish(ps)
        self.pub_exec.publish(ps)
        self.target = (x, y, z)
        self.state = SENDING
        self.t_state = time.monotonic()
        self.get_logger().info(f"去采样点 ({x:.2f}, {y:.2f}, {z:.2f})")

    def finish_point(self, _unused, now, reason=""):
        buf = self.dwell_buf
        row = {
            "idx": self.idx,
            "t_sim": round(now, 3),
            "x": round(self.target[0], 3) if getattr(self, "target", None) else None,
            "y": round(self.target[1], 3) if getattr(self, "target", None) else None,
            "z": round(self.target[2], 3) if getattr(self, "target", None) else None,
            "err_m": self.err_m,
            "dwell_s": round(time.monotonic() - self.t_state, 2),
            "n": len(buf),
            "reason": reason,
        }
        if buf:
            gases = [g for _t, g, _w in buf]
            nch = min(len(g) for g in gases)
            means = [statistics.fmean(g[i] for g in gases) for i in range(nch)]
            primary = [g[0] for g in gases] if nch else [0.0]
            row["gas_mean"] = round(means[0], 5) if means else None
            row["gas_std"] = round(statistics.pstdev(primary), 5) if len(primary) > 1 else 0.0
            row["gas_max"] = round(max(primary), 5)
            row["gas_channels"] = " ".join(f"{v:.5f}" for v in means)
            winds = [w for _t, _g, w in buf if w is not None]
            if winds:
                u = statistics.fmean(w[0] for w in winds)
                v = statistics.fmean(w[1] for w in winds)
                row["wind_u"] = round(u, 4)
                row["wind_v"] = round(v, 4)
                row["wind_speed"] = round(math.hypot(u, v), 4)
                row["wind_dir_deg"] = round((math.degrees(math.atan2(v, u)) + 360.0) % 360.0, 1)
        else:
            row.update(gas_mean=None, gas_std=None, gas_max=None,
                       gas_channels="", wind_u=None, wind_v=None,
                       wind_speed=None, wind_dir_deg=None)

        fields = ["idx", "t_sim", "x", "y", "z", "err_m", "dwell_s", "n",
                  "gas_mean", "gas_std", "gas_max", "wind_u", "wind_v",
                  "wind_speed", "wind_dir_deg", "gas_channels"]
        with open(self.csv_path, "a", newline="") as fh:
            csv.writer(fh).writerow([row.get(k, "") for k in fields])

        self.idx += 1
        self.dwell_buf = []
        self.state = IDLE
        self.pub_rec.publish(String(data=json.dumps(row, ensure_ascii=False)))

    def publish_state(self):
        msg = String()
        msg.data = json.dumps({
            "state": self.state,
            "started": self.started,
            "queue": list(self.queue),
            "idx": self.idx,
            "task_state": self.task_state,
            "csv": self.csv_path,
        }, ensure_ascii=False)
        self.pub_state.publish(msg)


def main():
    rclpy.init()
    node = SamplePlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
