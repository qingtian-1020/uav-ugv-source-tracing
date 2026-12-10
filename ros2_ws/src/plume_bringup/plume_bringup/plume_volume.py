#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""plume_volume.py -- 把 GADEN 浓度场变成 RViz 里看得见的**三维**羽流。

为什么需要这个节点
    gaden_player 自带的 /Gas_Distribution 把 marker scale 写死为 0.035 m
    （simulation_player.cpp），在 100 m 厂区里肉眼不可见。本节点不改第三方
    源码，按自己的网格批量调用 /odor_value（preCalculateConcentrations=true
    时是 O(1) 查表），自建大尺度的 POINTS marker，按浓度对数着色。

为什么要多层（layers > 1）
    GADEN 的浓度场本来就是 1 m 体素的真三维场（environment_configurations/
    config1/config.yaml 里 cell_size: 1.0）。只切一层的话，S2 的 NH3 高架源
    （峰值在 z≈4.5 m）和 S1 的 H2S 地面源在画面上完全没有区别。多层切片是
    唯一能在俯视/斜视里看出"垂直分层"的低成本手段。

    alpha 随层衰减（layer_alpha_falloff）：五层全不透明会糊成一团，外侧层
    压到 20%~100% 才能看出哪层浓、哪层稀。

切片高度
    z_mode=drone  n 层的中心层跟随无人机高度（默认）——中心层与飞机同层；
    z_mode=fixed  中心层固定在 z_fixed。
    所有层都被 clamp 到 [z_clamp, z_clamp_hi]，并去掉间距 < 0.4 m 的重复层
    （飞机贴地时多个层会被同样 clamp 到 0.5 m，重复下发纯属浪费）。

吞吐
    单层 41x41=1681 点，5 层共 8405 点，一次 service 往返毫秒级（实测日志里
    有 latency 统计）。若机器较慢，把 step 调到 3.0、layers 调到 3。
"""
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker

from gaden_msgs.srv import GasPosition


class PlumeVolume(Node):

    def __init__(self):
        super().__init__("plume_volume")
        self.declare_parameter("odor_service", "/odor_value")
        self.declare_parameter("odom_topic", "/uav/odom")
        self.declare_parameter("topic", "/plume/volume")
        self.declare_parameter("frame", "map")
        self.declare_parameter("rate", 2.0)
        self.declare_parameter("step", 2.5)
        self.declare_parameter("x_min", 1.0)
        self.declare_parameter("x_max", 99.0)
        self.declare_parameter("y_min", 1.0)
        self.declare_parameter("y_max", 99.0)
        self.declare_parameter("z_mode", "drone")     # drone | fixed
        self.declare_parameter("z_fixed", 2.0)
        self.declare_parameter("z_clamp", 0.5)
        self.declare_parameter("z_clamp_hi", 20.0)
        self.declare_parameter("layers", 5)           # 1 = 退回单层
        self.declare_parameter("layer_spacing", 3.0)  # 层间距 [m]
        self.declare_parameter("layer_alpha_falloff", 0.45)
        self.declare_parameter("voxel", 2.6)
        self.declare_parameter("log_max", 5000.0)
        self.declare_parameter("min_ppm", 0.5)
        self.declare_parameter(
            "species_colors",
            "H2S:1.0,0.15,0.15;NH3:0.15,0.40,1.0;SO2:0.15,0.80,0.30")

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.frame = str(g("frame"))
        self.step = float(g("step"))
        self.z_mode = str(g("z_mode"))
        self.z_fixed = float(g("z_fixed"))
        self.z_lo = float(g("z_clamp"))
        self.z_hi = float(g("z_clamp_hi"))
        self.n_layers = max(1, int(g("layers")))
        self.dz = max(0.5, float(g("layer_spacing")))
        self.falloff = min(0.95, max(0.0, float(g("layer_alpha_falloff"))))
        self.voxel = float(g("voxel"))
        self.log_max = max(float(g("log_max")), 10.0)
        self.min_ppm = float(g("min_ppm"))

        self.colors = {}
        for item in str(g("species_colors")).split(";"):
            if ":" in item:
                name, rgb = item.split(":", 1)
                self.colors[name.strip()] = tuple(float(c) for c in rgb.split(","))
        self.fallback = (1.0, 0.8, 0.2)

        xs = [float(g("x_min")) + i * self.step
              for i in range(int((float(g("x_max")) - float(g("x_min"))) / self.step) + 1)]
        ys = [float(g("y_min")) + i * self.step
              for i in range(int((float(g("y_max")) - float(g("y_min"))) / self.step) + 1)]
        self.pts2d = [(x, y) for y in ys for x in xs]
        self.plane_n = len(self.pts2d)

        self.drone_z = None
        self._busy = False
        self._t_sent = 0.0
        self._n_ticks = 0
        self._lat = []

        self.cbg = ReentrantCallbackGroup()
        self.cli = self.create_client(GasPosition, str(g("odor_service")),
                                      callback_group=self.cbg)
        self.create_subscription(Odometry, str(g("odom_topic")),
                                 self.on_odom, 10, callback_group=self.cbg)
        self.pub = self.create_publisher(Marker, str(g("topic")), 10)
        self.create_timer(1.0 / float(g("rate")), self.tick,
                          callback_group=self.cbg)

        self.get_logger().info(
            "grid %dx%d = %d pts/layer, layers=%d dz=%.1f m -> %d pts/frame, "
            "z_mode=%s, %.1f Hz"
            % (len(xs), len(ys), self.plane_n, self.n_layers, self.dz,
               self.plane_n * self.n_layers, self.z_mode, float(g("rate"))))

    # ------------------------------------------------------------------
    def on_odom(self, msg):
        self.drone_z = msg.pose.pose.position.z

    def levels(self):
        """当前帧的 n 个切片高度（升序、去重、已 clamp）。"""
        if self.z_mode == "fixed":
            base = self.z_fixed
        else:
            if self.drone_z is None:
                return []
            base = min(max(self.drone_z, self.z_lo), self.z_hi)

        if self.n_layers == 1:
            return [base]
        half = 0.5 * (self.n_layers - 1)
        raw = [base + (i - half) * self.dz for i in range(self.n_layers)]
        out = []
        for z in raw:
            z = min(max(z, self.z_lo), self.z_hi)
            if not out or abs(z - out[-1]) > 0.4:   # 贴地时避免多层重合成一层
                out.append(z)
        return sorted(out)

    def tick(self):
        if self._busy or not self.cli.service_is_ready():
            return
        lv = self.levels()
        if not lv:
            return

        req = GasPosition.Request()
        x_all, y_all, z_all = [], [], []
        for z in lv:
            for (x, y) in self.pts2d:
                x_all.append(x)
                y_all.append(y)
                z_all.append(z)
        req.x, req.y, req.z = x_all, y_all, z_all

        self._busy = True
        self._t_sent = time.time()
        fut = self.cli.call_async(req)
        fut.add_done_callback(lambda f, lv=list(lv): self.on_result(f, lv))

    def on_result(self, fut, lv):
        self._busy = False
        try:
            resp = fut.result()
        except Exception as exc:                            # noqa: BLE001
            self.get_logger().warn("odor_value failed: %s" % exc,
                                   throttle_duration_sec=5.0)
            return
        n_expect = self.plane_n * len(lv)
        if resp is None or len(resp.positions) != n_expect:
            return

        self._lat.append(time.time() - self._t_sent)
        self._lat = self._lat[-20:]
        self._n_ticks += 1

        names = [n for n in resp.gas_type]
        denom = math.log10(1.0 + self.log_max)
        mid = 0.5 * (len(lv) - 1)

        mk = Marker()
        mk.header.frame_id = self.frame
        mk.header.stamp = self.get_clock().now().to_msg()
        mk.ns = "plume_slice"
        mk.id = 1
        mk.type = Marker.POINTS
        mk.action = Marker.ADD
        mk.pose.orientation.w = 1.0
        mk.scale.x = mk.scale.y = self.voxel
        mk.scale.z = 0.05

        n_draw = 0
        for li, z in enumerate(lv):
            # 外侧层淡出：中心层 1.0，最外层降到 1-falloff
            span = max(mid, 1e-6)
            fade_layer = 1.0 - self.falloff * (abs(li - mid) / span)
            off = li * self.plane_n
            for k, (x, y) in enumerate(self.pts2d):
                conc = list(resp.positions[off + k].concentration)
                if not conc:
                    continue
                total = max(conc)
                if total < self.min_ppm:
                    continue
                dom = max(range(len(conc)), key=lambda i: conc[i])
                name = names[dom] if dom < len(names) else "?"
                rgb = self.colors.get(name, self.fallback)
                t = min(1.0, math.log10(1.0 + total) / denom)
                fade = (0.20 + 0.80 * t) * fade_layer
                mk.points.append(_pt(x, y, z))
                mk.colors.append(ColorRGBA(r=rgb[0] * fade, g=rgb[1] * fade,
                                           b=rgb[2] * fade,
                                           a=(0.10 + 0.80 * t) * fade_layer))
                n_draw += 1

        if n_draw == 0:
            mk.action = Marker.DELETE      # 清掉上一帧的幽灵点
            self.pub.publish(mk)
            return

        self.pub.publish(mk)
        if self._n_ticks % 20 == 1:
            self.get_logger().info(
                "%d layers %s -> %d/%d pts, service latency %.0f ms"
                % (len(lv), "[" + ", ".join("%.1f" % z for z in lv) + "]",
                   n_draw, n_expect,
                   1000.0 * sum(self._lat) / len(self._lat)))


def _pt(x, y, z):
    from geometry_msgs.msg import Point
    return Point(x=x, y=y, z=z)


def main(args=None):
    rclpy.init(args=args)
    node = PlumeVolume()
    exe = MultiThreadedExecutor(num_threads=4)
    exe.add_node(node)
    try:
        exe.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
