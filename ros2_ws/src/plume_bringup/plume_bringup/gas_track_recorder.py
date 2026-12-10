#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""gas_track_recorder.py -- 把一次飞行的真值采样落成 CSV，供离线 A/B 复现。

WHY THIS NODE EXISTS
    A/B 对照（理想 / 带噪 / 补偿 / 纯噪声）要跑四组，每组再乘三个物种实例。
    如果每次都在 Gazebo 里重飞，既慢又不可复现：风、噪声种子、帧对齐都变了，
    结论就无法归因。录一条真值轨迹，之后传感器模型与估计器的所有对比都在
    同一份 CSV 上做，差异只来自模型本身。

PAIRING
    /plume/uav/gas_ppm 是 Float32MultiArray，没有 Header，天然没有时间戳。
    这里以 pose.header.stamp 作为时钟，在最近 pair_window 秒内的 gas 样本里
    挑时间最接近的一条。场是 2 s 一帧、节点 5 Hz 采样，配对误差远小于场的
    更新时间，可以忽略。

USAGE
    ros2 run plume_bringup gas_track_recorder --ros-args -p robot:=uav
"""

import os
from collections import deque

import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


class GasTrackRecorder(Node):
    def __init__(self):
        super().__init__("gas_track_recorder")

        self.robot = self.declare_parameter("robot", "uav").value
        default_out = os.path.expanduser(
            "~/uav_dog_plume/plume_export_v8/track_%s.csv" % self.robot)
        self.out_csv = self.declare_parameter("out_csv", default_out).value
        self.order = [s.strip() for s in self.declare_parameter(
            "species_order", "H2S,NH3,SO2").value.split(",")]
        self.pair_window = float(
            self.declare_parameter("pair_window", 0.5).value)
        self.flush_every = int(self.declare_parameter("flush_every", 50).value)

        self._gas = deque(maxlen=64)
        self._wind = (float("nan"),) * 3
        self._rows = 0

        d = os.path.dirname(self.out_csv)
        if d:
            os.makedirs(d, exist_ok=True)
        self._fh = open(self.out_csv, "w", encoding="utf-8")
        self._fh.write("t_ros,x,y,z,%s,u,v,w\n"
                       % ",".join("c_%s" % s for s in self.order))

        self.create_subscription(
            Float32MultiArray, "/plume/%s/gas_ppm" % self.robot,
            self.on_gas, 50)
        self.create_subscription(
            Vector3Stamped, "/plume/%s/wind" % self.robot, self.on_wind, 50)
        self.create_subscription(
            PoseStamped, "/plume/%s/pose" % self.robot, self.on_pose, 50)

        self.get_logger().info(
            "recording /plume/%s/{gas_ppm,pose,wind} -> %s"
            % (self.robot, self.out_csv))

    @staticmethod
    def _stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_gas(self, msg):
        d = {}
        for i, dim in enumerate(msg.layout.dim):
            if i < len(msg.data):
                d[dim.label] = float(msg.data[i])
        t = self.get_clock().now().nanoseconds * 1e-9
        self._gas.append((t, d))

    def on_wind(self, msg):
        self._wind = (float(msg.vector.x), float(msg.vector.y),
                      float(msg.vector.z))

    def on_pose(self, msg):
        tp = self._stamp(msg)

        best = None
        for tg, d in self._gas:
            if best is None or abs(tg - tp) < abs(best[0] - tp):
                best = (tg, d)
        if best is None or abs(best[0] - tp) > self.pair_window:
            return

        d = best[1]
        vals = [tp, msg.pose.position.x, msg.pose.position.y,
                msg.pose.position.z]
        vals += [d.get(s, float("nan")) for s in self.order]
        vals += list(self._wind)

        self._fh.write(",".join("%.6f" % v for v in vals) + "\n")
        self._rows += 1
        if self._rows % self.flush_every == 0:
            self._fh.flush()

    def close(self):
        try:
            self._fh.flush()
            self._fh.close()
        except Exception:                      # noqa: BLE001
            pass


def main(args=None):
    rclpy.init(args=args)
    node = GasTrackRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        n = node._rows
        path = node.out_csv
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
        print("wrote %d rows to %s" % (n, path))


if __name__ == "__main__":
    main()
