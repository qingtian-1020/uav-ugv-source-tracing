#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""gas_display.py -- RViz 双通道气体对比显示：GADEN 真值 vs 传感器数学模型量测。

订阅（全部由 plume_sensor 发布，sensor_model:=true 时量测通道才有数据）：
    /plume/<robot>/gas_ppm   Float32MultiArray   真值（布局序 = GADEN 返回序）
    /plume/<robot>/gas_meas  Float32MultiArray   量测（布局序 = species_order）
    /plume/<robot>/status    UInt8MultiArray     0=OK 1=BELOW_LOD 2=SATURATED
    <odom_topic>             nav_msgs/Odometry   飞机位置（显示锚点）

发布：
    /uav/gas_compare  visualization_msgs/MarkerArray（frame map），内容：
      - 每物种一对柱：实心柱=真值（物种色），线框感柱=量测（白/青），
        柱高 = bar_height * log10(1+ppm)/log10(1+log_max)，对数刻度
      - LOD 状态：量测柱压成灰色矮墩；SAT 状态：量测柱顶加红帽
      - 柱顶数值文字 + 飞机头顶三行汇总文字（T=真值 M=量测）

为什么单独做一个节点而不塞进 uav_trail：
    uav_trail 只认单通道 gas_topic；双通道对比需要严格配对的 (truth, meas,
    status) 三元组，且显示元素（柱/帽/双行文字）与轨迹/采样点完全不同构。
    独立节点可随意开关（rviz 里取消勾选即可），不影响既有显示链。
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import ColorRGBA, Float32MultiArray, UInt8MultiArray
from visualization_msgs.msg import Marker, MarkerArray

STATUS_TXT = {0: "", 1: "LOD", 2: "SAT", 3: "N/A"}


class GasDisplay(Node):
    def __init__(self):
        super().__init__("gas_display")
        self.declare_parameter("truth_topic", "/plume/uav/gas_ppm")
        self.declare_parameter("meas_topic", "/plume/uav/gas_meas")
        self.declare_parameter("status_topic", "/plume/uav/status")
        self.declare_parameter("odom_topic", "/uav/odom")
        self.declare_parameter("output_topic", "/uav/gas_compare")
        self.declare_parameter("frame_map", "map")
        self.declare_parameter("bar_height", 6.0)      # 满刻度柱高 [m]
        self.declare_parameter("log_max", 5000.0)      # 对数刻度上限 [ppm]
        self.declare_parameter("bar_dx", 0.9)          # 物种间柱距 [m]
        self.declare_parameter("bar_dy", 1.6)          # 柱子排在飞机北侧 [m]
        self.declare_parameter("text_size", 1.1)
        self.declare_parameter(
            "species_colors",
            "H2S:1.0,0.15,0.15;NH3:0.15,0.40,1.0;SO2:0.15,0.80,0.30")

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.frame = str(g("frame_map"))
        self.bar_h = float(g("bar_height"))
        self.log_max = max(float(g("log_max")), 10.0)
        self.bar_dx = float(g("bar_dx"))
        self.bar_dy = float(g("bar_dy"))
        self.text_size = float(g("text_size"))

        self.colors = {}
        for item in str(g("species_colors")).split(";"):
            if ":" not in item:
                continue
            name, rgb = item.split(":", 1)
            self.colors[name.strip()] = tuple(
                float(c) for c in rgb.split(","))

        self.pose = None
        self.truth = {}          # species -> ppm
        self.meas = {}           # species -> ppm
        self.status = {}         # species -> int
        self._order = []         # 稳定的物种显示顺序（以 meas 布局为准）

        self.create_subscription(
            Odometry, str(g("odom_topic")), self.on_odom, 20)
        self.create_subscription(
            Float32MultiArray, str(g("truth_topic")), self.on_truth, 10)
        self.create_subscription(
            Float32MultiArray, str(g("meas_topic")), self.on_meas, 10)
        self.create_subscription(
            UInt8MultiArray, str(g("status_topic")), self.on_status, 10)
        self.pub = self.create_publisher(
            MarkerArray, str(g("output_topic")), 10)

        self.create_timer(0.2, self.publish_markers)
        self.get_logger().info(
            "gas_display up: truth=%s meas=%s -> %s"
            % (str(g("truth_topic")), str(g("meas_topic")),
               str(g("output_topic"))))

    # ------------------------------------------------------------------
    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, p.z)

    @staticmethod
    def _pairs(msg):
        names = [d.label for d in msg.layout.dim] or \
            ["gas%d" % i for i in range(len(msg.data))]
        return names, list(msg.data)

    def on_truth(self, msg):
        names, vals = self._pairs(msg)
        self.truth = {n: float(v) for n, v in zip(names, vals)}
        if not self._order:
            self._order = list(names)

    def on_meas(self, msg):
        names, vals = self._pairs(msg)
        self.meas = {n: float(v) for n, v in zip(names, vals)}
        # meas 布局序固定（species_order），优先作为显示顺序
        self._order = list(names)

    def on_status(self, msg):
        names = [d.label for d in msg.layout.dim] or self._order
        self.status = {n: int(v) for n, v in zip(names, msg.data)}

    # ------------------------------------------------------------------
    def _bar_z(self, ppm):
        return self.bar_h * math.log10(1.0 + max(ppm, 0.0)) / \
            math.log10(1.0 + self.log_max)

    def publish_markers(self):
        if self.pose is None or not self._order:
            return
        now = self.get_clock().now().to_msg()
        x0, y0, z0 = self.pose
        arr = MarkerArray()

        def base_marker(ns, mid, mtype):
            m = Marker()
            m.header.stamp = now
            m.header.frame_id = self.frame
            m.ns = ns
            m.id = mid
            m.type = mtype
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        lines = []
        mid = 0
        for i, sp in enumerate(self._order):
            tv = self.truth.get(sp, 0.0)
            mv = self.meas.get(sp)
            st = self.status.get(sp, 0)
            rgb = self.colors.get(sp, (0.9, 0.9, 0.2))
            cx = x0 - self.bar_dx * (len(self._order) - 1) + i * 2 * self.bar_dx
            cy = y0 + self.bar_dy

            # ---- 真值柱（实心，物种色） -------------------------------
            h = max(self._bar_z(tv), 0.05)
            m = base_marker("gas_truth", mid, Marker.CUBE)
            mid += 1
            m.pose.position.x = cx - 0.22
            m.pose.position.y = cy
            m.pose.position.z = z0 + h / 2.0
            m.scale.x = m.scale.y = 0.30
            m.scale.z = h
            m.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=0.85)
            arr.markers.append(m)

            # ---- 量测柱（青白；LOD 灰矮墩 / SAT 加红帽） ---------------
            if mv is None:
                lines.append("%s  T %.1f | M ---" % (sp, tv))
                continue
            st_txt = STATUS_TXT.get(st, "?")
            lines.append("%s  T %.1f | M %.1f%s"
                         % (sp, tv, mv, (" [%s]" % st_txt) if st_txt else ""))
            if st == 1:      # BELOW_LOD：灰色矮墩，明示"传感器没检出"
                mh, mcol = 0.10, (0.45, 0.45, 0.50, 0.8)
            else:
                mh = max(self._bar_z(mv), 0.05)
                mcol = (0.20, 0.95, 1.00, 0.85)
            m = base_marker("gas_meas", mid, Marker.CUBE)
            mid += 1
            m.pose.position.x = cx + 0.22
            m.pose.position.y = cy
            m.pose.position.z = z0 + mh / 2.0
            m.scale.x = m.scale.y = 0.30
            m.scale.z = mh
            m.color = ColorRGBA(r=mcol[0], g=mcol[1], b=mcol[2], a=mcol[3])
            arr.markers.append(m)
            if st == 2:      # SATURATED：红帽，明示"钉在量程上限"
                cap = base_marker("gas_meas", mid, Marker.CUBE)
                mid += 1
                cap.pose.position.x = cx + 0.22
                cap.pose.position.y = cy
                cap.pose.position.z = z0 + mh + 0.08
                cap.scale.x = cap.scale.y = 0.34
                cap.scale.z = 0.16
                cap.color = ColorRGBA(r=1.0, g=0.1, b=0.1, a=0.95)
                arr.markers.append(cap)

            # ---- 柱顶数值（T=左/绿调，M=右/青） ------------------------
            for dx, val, col in ((-0.22, tv, rgb),
                                 (0.22, mv, (0.6, 1.0, 1.0))):
                t = base_marker("gas_num", mid, Marker.TEXT_VIEW_FACING)
                mid += 1
                t.pose.position.x = cx + dx
                t.pose.position.y = cy
                t.pose.position.z = z0 + max(h, mh) + 0.55
                t.scale.z = self.text_size * 0.55
                t.color = ColorRGBA(r=col[0], g=col[1], b=col[2], a=0.95)
                t.text = "%.0f" % val
                arr.markers.append(t)

        # ---- 飞机头顶三行汇总 ------------------------------------------
        t = base_marker("gas_text", 900, Marker.TEXT_VIEW_FACING)
        t.pose.position.x = x0
        t.pose.position.y = y0
        t.pose.position.z = z0 + 2.4
        t.scale.z = self.text_size
        t.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.95)
        t.text = "T=truth(GADEN)  M=measured(sensor)\n" + "\n".join(lines)
        arr.markers.append(t)

        self.pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = GasDisplay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
