#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
patrol.py

Drives the placeholder B2 through a list of world-frame waypoints.  This exists
so the plume can actually be sampled along a path without hand-writing a
teleop script; it is deliberately dumb (pure proportional control, no planning)
because the interesting part of this project is the dispersion model, not the
locomotion.

FRAME CAVEATS (both were confirmed against a live gz session)
    * gz-sim's VelocityControl applies the commanded twist in the BODY frame, not
      the world frame.  Verified the hard way: commanding linear=(0, 1.2) to a
      model whose yaw was 0 made it slide WEST while spinning, because the twist
      is rotated by the model's own orientation.  So this node drives like a
      differential-drive base: it turns to face the waypoint and drives forward
      on linear.x only.  gz does NOT rotate a Twist for you.
    * Pose comes from nav_msgs/Odometry, not from the gz PosePublisher, because
      /model/<name>/pose is gz.msgs.Pose_V and does not bridge to PoseStamped.

    When the real Unitree stack is plugged in, replace this node with a nav2 /
    unitree controller; the waypoints stay the same.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


class Patrol(Node):
    def __init__(self):
        super().__init__("patrol")

        self.odom_topic = self.declare_parameter("odom_topic", "/b2/odom").value
        self.cmd_topic = self.declare_parameter("cmd_topic",
                                                "/b2/cmd_vel").value
        # flattened x,y pairs
        self.waypoints = list(self.declare_parameter(
            "waypoints",
            [5.0, 5.0, 5.0, 45.0, 60.0, 45.0, 60.0, 5.0]).value)
        self.tolerance = float(self.declare_parameter("tolerance", 1.0).value)
        self.max_v = float(self.declare_parameter("max_linear", 1.2).value)
        self.max_w = float(self.declare_parameter("max_angular", 0.8).value)
        self.kp_lin = float(self.declare_parameter("kp_linear", 0.8).value)
        self.kp_yaw = float(self.declare_parameter("kp_yaw", 1.5).value)
        self.loop = bool(self.declare_parameter("loop", True).value)

        if len(self.waypoints) % 2 != 0:
            raise ValueError("waypoints must be an even-length list of x,y")

        self.wps = [(self.waypoints[i], self.waypoints[i + 1])
                    for i in range(0, len(self.waypoints), 2)]
        self.idx = 0
        self.done = False
        self.pose = None

        self.create_subscription(Odometry, self.odom_topic, self.on_odom, 10)
        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        self.create_timer(0.1, self.tick)

        self.get_logger().info("patrol: %d waypoints, first = %s"
                               % (len(self.wps), self.wps[0]))

    def on_odom(self, msg):
        self.pose = msg.pose.pose

    def tick(self):
        cmd = Twist()
        if self.pose is None or self.done:
            self.cmd_pub.publish(cmd)
            return

        x = self.pose.position.x
        y = self.pose.position.y
        tx, ty = self.wps[self.idx]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)

        if dist < self.tolerance:
            self.get_logger().info("reached waypoint %d (%.1f, %.1f)"
                                   % (self.idx, tx, ty))
            self.idx += 1
            if self.idx >= len(self.wps):
                if self.loop:
                    self.idx = 0
                else:
                    self.done = True
                    self.get_logger().info("patrol finished")
            self.cmd_pub.publish(cmd)
            return

        vx = self.kp_lin * dx
        vy = self.kp_lin * dy
        speed = math.hypot(vx, vy)
        if speed > self.max_v:
            speed = self.max_v

        # yaw error, wrapped to [-pi, pi]
        yaw = self._yaw(self.pose.orientation)
        want = math.atan2(dy, dx)
        err = math.atan2(math.sin(want - yaw), math.cos(want - yaw))

        # body-frame twist: turn towards the waypoint, drive forward only.
        # cos(err) keeps the dog from charging sideways while it is still
        # rotating; below ~60 deg of misalignment it drives nothing and just
        # turns.
        cmd.angular.z = max(-self.max_w, min(self.max_w, self.kp_yaw * err))
        cmd.linear.x = speed * max(0.0, math.cos(err))
        cmd.linear.y = 0.0
        self.cmd_pub.publish(cmd)

    @staticmethod
    def _yaw(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main(args=None):
    rclpy.init(args=args)
    node = Patrol()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
