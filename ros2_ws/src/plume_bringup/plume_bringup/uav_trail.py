#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""uav_trail.py -- 无人机轨迹 / 采样点 / 姿态箭头 + odom->base_link tf。

发布（全部固定 frame `map`，与 GADEN marker 同框）：
    /uav/trail          Marker LINE_STRIP   飞行轨迹
    /uav/sample_points  Marker SPHERE_LIST  采样点（颜色=当时浓度）
    /uav/uav_marker     MarkerArray         姿态箭头 + 浓度文字标签
tf:
    odom -> base_link（由 /uav/odom 直接生成；map->odom 由 launch 里的
    static_transform_publisher 提供，两者原点重合，厂区西南角 ENU）。

气体话题来自 plume_sensor.py：
    /plume/<robot>/gas_ppm  Float32MultiArray（dim[].label = 物种名）
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


def quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class UavTrail(Node):

    def __init__(self):
        super().__init__("uav_trail")
        self.declare_parameter("odom_topic", "/uav/odom")
        self.declare_parameter("gas_topic", "/plume/uav/gas_ppm")
        self.declare_parameter("frame_map", "map")
        self.declare_parameter("frame_odom", "odom")
        self.declare_parameter("frame_base", "base_link")
        self.declare_parameter("trail_topic", "/uav/trail")
        self.declare_parameter("sample_topic", "/uav/sample_points")
        self.declare_parameter("marker_topic", "/uav/uav_marker")
        self.declare_parameter("trail_max", 3000)
        self.declare_parameter("sample_max", 500)
        self.declare_parameter("trail_step", 0.20)
        self.declare_parameter("log_max", 5000.0)
        # "H2S:1.0,0.15,0.15;NH3:0.15,0.4,1.0;SO2:0.15,0.8,0.3"
        self.declare_parameter(
            "species_colors",
            "H2S:1.0,0.15,0.15;NH3:0.15,0.40,1.0;SO2:0.15,0.80,0.30")

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.frame_map = str(g("frame_map"))
        self.frame_odom = str(g("frame_odom"))
        self.frame_base = str(g("frame_base"))
        self.trail_max = int(g("trail_max"))
        self.sample_max = int(g("sample_max"))
        self.trail_step = float(g("trail_step"))
        self.log_max = max(float(g("log_max")), 10.0)

        self.colors = {}
        for item in str(g("species_colors")).split(";"):
            if ":" not in item:
                continue
            name, rgb = item.split(":", 1)
            self.colors[name.strip()] = tuple(
                float(c) for c in rgb.split(","))

        self.pose = None
        self.yaw = 0.0
        self.trail = []
        self.samples = []           # [(x, y, z, (r, g, b), t)]
        self.last_trail_pt = None
        self._mk_stamp = 0

        self.tf_broad = TransformBroadcaster(self)
        self.create_subscription(Odometry, str(g("odom_topic")),
                                 self.on_odom, 20)
        self.create_subscription(Float32MultiArray, str(g("gas_topic")),
                                 self.on_gas, 10)
        self.pub_trail = self.create_publisher(Marker, str(g("trail_topic")), 10)
        self.pub_samples = self.create_publisher(Marker, str(g("sample_topic")), 10)
        self.pub_marks = self.create_publisher(MarkerArray, str(g("marker_topic")), 10)

        self.create_timer(0.2, self.publish_markers)
        self.get_logger().info(
            "uav_trail up: odom frame %s->%s, species %s"
            % (self.frame_odom, self.frame_base, sorted(self.colors)))

    # ------------------------------------------------------------------
    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pose = (p.x, p.y, p.z)
        self.yaw = quat_yaw(q)

        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id = self.frame_odom
        tf.child_frame_id = self.frame_base
        tf.transform.translation.x = p.x
        tf.transform.translation.y = p.y
        tf.transform.translation.z = p.z
        tf.transform.rotation = q
        self.tf_broad.sendTransform(tf)

        pt = (p.x, p.y, p.z)
        if self.last_trail_pt is None or \
                math.dist(pt, self.last_trail_pt) >= self.trail_step:
            self.trail.append(pt)
            self.last_trail_pt = pt
            if len(self.trail) > self.trail_max:
                self.trail.pop(0)

    # ------------------------------------------------------------------
    def on_gas(self, msg):
        if self.pose is None:
            return
        names = [d.label for d in msg.layout.dim] or \
            ["gas%d" % i for i in range(len(msg.data))]
        concs = list(msg.data)
        if not concs:
            return
        total = sum(c for c in concs if c > 0)
        dom = max(range(len(concs)), key=lambda i: concs[i])
        t = min(1.0, math.log10(1.0 + max(concs[dom], 0.0)) /
                math.log10(1.0 + self.log_max))
        rgb = self.colors.get(names[dom] if dom < len(names) else "?",
                              (1.0, 1.0, 0.2))
        fade = 0.25 + 0.75 * t
        self.samples.append((self.pose[0], self.pose[1], self.pose[2],
                             tuple(c * fade for c in rgb), total))
        if len(self.samples) > self.sample_max:
            self.samples.pop(0)

    # ------------------------------------------------------------------
    def publish_markers(self):
        now = self.get_clock().now().to_msg()

        trail = Marker()
        trail.header.stamp = now
        trail.header.frame_id = self.frame_map
        trail.ns = "trail"
        trail.id = 1
        trail.type = Marker.LINE_STRIP
        trail.action = Marker.ADD
        trail.scale.x = 0.08
        trail.color.r, trail.color.g, trail.color.b, trail.color.a = \
            0.20, 1.00, 0.95, 0.85
        if self.trail:
            from geometry_msgs.msg import Point
            trail.points = [Point(x=x, y=y, z=z + 0.05) for x, y, z in self.trail]
        self.pub_trail.publish(trail)

        spheres = Marker()
        spheres.header = trail.header
        spheres.ns = "samples"
        spheres.id = 2
        spheres.type = Marker.SPHERE_LIST
        spheres.action = Marker.ADD
        spheres.scale.x = spheres.scale.y = spheres.scale.z = 0.9
        from geometry_msgs.msg import Point
        from std_msgs.msg import ColorRGBA
        for x, y, z, rgb, _c in self.samples:
            spheres.points.append(Point(x=x, y=y, z=z))
            spheres.colors.append(ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=0.85))
        self.pub_samples.publish(spheres)

        arr = MarkerArray()
        if self.pose is not None:
            x, y, z = self.pose
            arrow = Marker()
            arrow.header = trail.header
            arrow.ns = "uav"
            arrow.id = 3
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.position.x, arrow.pose.position.y, arrow.pose.position.z = \
                x, y, z + 0.05
            arrow.pose.orientation.z = math.sin(self.yaw / 2.0)
            arrow.pose.orientation.w = math.cos(self.yaw / 2.0)
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 1.0, 0.18, 0.18
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = \
                1.0, 0.65, 0.0, 0.95
            arr.markers.append(arrow)

            if self.samples:
                total = self.samples[-1][4]
                text = Marker()
                text.header = trail.header
                text.ns = "uav"
                text.id = 4
                text.type = Marker.TEXT_VIEW_FACING
                text.action = Marker.ADD
                text.pose.position.x, text.pose.position.y, text.pose.position.z = \
                    x, y, z + 1.3
                text.scale.z = 1.4
                text.color.r, text.color.g, text.color.b, text.color.a = \
                    1.0, 1.0, 1.0, 0.95
                text.text = "UAV  %.1f m" % z + \
                    ("   %d ppm" % round(total) if total >= 1 else "")
                arr.markers.append(text)
        self.pub_marks.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = UavTrail()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
