#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""visual_bridge.py -- 让 RViz 同时看见 Go2 + 两架 x500，并跟随它们移动。

WHY 需要这个节点
    RViz 的 RobotModel 只认 URDF + TF。gz 里跑的机体是 SDF，只发布
    nav_msgs/Odometry（/b2/odom、/uav1/odom、/uav2/odom），
    没有任何 map -> base_link 的 TF，也没有 joint_states。
    缺这两样，RViz 里就只能看到"一个东西"或者什么都看不到。

它做的四件事
    1) TF：odom 的位姿直接转成 map -> <平台>/<根链接>（odom 的数值本来就是世界坐标）
    2) joint_states：狗发 12 个关节的站姿（thigh 0.8 / calf -1.5），
       飞机发 4 个旋翼的递增角（视觉旋转，不影响仿真）
    3) 静态地图：把 0.3 m 三维栅格压成 OccupancyGrid 发一次（transient_local），
       RViz 里就能看到厂房轮廓和地面通行带
    4) 目标标记：每个平台一个"目标环 + 状态文字"

话题
    发布  /tf                                      三平台 map -> base
         /<平台>/joint_states                      12 或 4 个关节
         /click_nav/static_map                     OccupancyGrid（一次，latched）
         /click_nav/targets                        MarkerArray（目标环 + 目标文字）
         /click_nav/locator/<平台>                  MarkerArray（位置杆 + 底盘环 + 名字）
    订阅  /<平台>/odom                               位姿
         /<平台>/click_nav/status                   String(JSON)，取 target/state

    为什么 locator 按平台分成三条话题
        位置杆是按"100 m 俯瞰下也能看见"设计的（10 m 高）。
        切到 follow_b2 这种 3 m 近景时，同一根杆会把机体整个盖住。
        RViz 的 MarkerArray display 只能按**话题**整体开关，三台共用一条
        话题时就没法"只关 b2 的杆"。所以按平台拆开，RViz 里对应三行
        Display，各自独立勾选；要更细可在 Namespaces 里单独关 _pole。

用法
    ros2 run click_nav_v8 visual_bridge --platforms b2,uav1,uav2 --root <share>
"""
from __future__ import annotations

import argparse
import json
import math
import os

import numpy as np
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray

# 与 scripts/make_go2_model.py 保持同一套站姿，RViz 和 gz 里的狗姿态才一致
STANCE = {"hip": 0.0, "thigh": 0.8, "calf": -1.5}
LEGS = ("FR", "FL", "RR", "RL")
ROOT_LINK = {"dog": "base", "drone": "base_link"}


def quat_from_yaw(yaw: float):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Platform:
    """单个平台的运行时状态（位姿、轨迹、关节角）。"""

    def __init__(self, name: str, kind: str):
        self.name = name
        self.kind = kind
        self.root = ROOT_LINK.get(kind, "base_link")
        self.pose = None          # (x, y, z, yaw)
        self.task = {}            # 来自 /<name>/click_nav/status
        self.rotor_angle = 0.0

    @property
    def frame(self) -> str:
        return f"{self.name}/{self.root}"


class VisualBridge(Node):
    def __init__(self, args):
        super().__init__("click_nav_visual_bridge")
        self.args = args
        self.root = args.root

        # --config 让同一份代码同时服务 v8（platforms.json）和 v4
        # （platforms_v4.json，取自 hxsdds/click_navigation 的静态地图约定）。
        cfg_path = args.config or os.path.join(self.root, "config", "platforms.json")
        cfg = json.loads(open(cfg_path).read())
        names = [n.strip() for n in args.platforms.split(",") if n.strip()]
        self.plats = {}
        self.colors = {}
        for n in names:
            spec = cfg.get("platforms", {}).get(n, {})
            kind = spec.get("kind", "drone")
            self.plats[n] = Platform(n, kind)
            # 平台色沿用 platforms.json 里的 color（b2 绿 / uav1 蓝 / uav2 紫），
            # 这样 RViz、网页、文档三处颜色一致，看一眼就知道是谁。
            hexc = str(spec.get("color", "#ffffff")).lstrip("#")
            try:
                self.colors[n] = tuple(int(hexc[i:i + 2], 16) / 255.0 for i in (0, 2, 4))
            except ValueError:
                self.colors[n] = (0.9, 0.9, 0.9)

        self.tf_broad = tf2_ros.TransformBroadcaster(self)
        latched = QoSProfile(depth=1)
        latched.durability = DurabilityPolicy.TRANSIENT_LOCAL
        latched.reliability = ReliabilityPolicy.RELIABLE

        self.pub_joint = {}
        for n, p in self.plats.items():
            self.pub_joint[n] = self.create_publisher(JointState, f"/{n}/joint_states", 10)
            self.create_subscription(Odometry, f"/{n}/odom",
                                     lambda m, name=n: self.on_odom(name, m), 10)
            self.create_subscription(String, f"/{n}/click_nav/status",
                                     lambda m, name=n: self.on_status(name, m), 10)

        self.pub_targets = self.create_publisher(MarkerArray, "/click_nav/targets", latched)
        # 位置指示（杆 / 底盘环 / 名字）**按平台**各一条话题。
        # WHY 按平台拆：这套标记是为"100 m 俯瞰下也能看见谁在哪"设计的，
        # 尺寸必须做大。可是切到 follow_b2 这种 3 m 近景时，同一根柱子会把
        # 机体整个挡住 —— 而 RViz 的 MarkerArray Display 只能按**话题**整体
        # 开关，三台挤在一条话题上时想"只关 b2 的柱"是做不到的。
        # 拆成 /click_nav/locator/<平台> 后，RViz 里是三行独立 Display，
        # 每行自带勾选框；若要细到"只关杆、留名字牌"，展开该 Display 的
        # Namespaces 折叠项，取消勾选 <平台>_pole 即可。
        self.pub_locator = {}
        for _n in self.plats:
            self.pub_locator[_n] = self.create_publisher(
                MarkerArray, f"/click_nav/locator/{_n}", latched)
        self.pub_map = None
        self._map_sent = 0
        if args.publish_map:
            self.pub_map = self.create_publisher(OccupancyGrid, "/click_nav/static_map", latched)
            # transient_local 的订阅者（RViz）通常比本节点晚到，所以重发几次保稳。
            # 注意：rclpy 的 create_timer 没有 one_shot 参数，别写成定时器自删。
            self.create_timer(2.0, self._map_retry)

        self.create_timer(1.0 / max(args.joint_rate, 1.0), self.on_joint_timer)
        self.create_timer(0.5, self.publish_targets)
        self.get_logger().info(
            "VISUAL_READY 平台=" + ",".join(f"{n}({p.kind})" for n, p in self.plats.items())
            + f" 地图={'on' if args.publish_map else 'off'}")

    # ---------------- odom -> TF ----------------
    def on_odom(self, name: str, msg: Odometry):
        p = self.plats[name]
        q = msg.pose.pose.orientation
        pos = msg.pose.pose.position
        p.pose = (pos.x, pos.y, pos.z, yaw_from_quat(q))

        ts = TransformStamped()
        # 时间戳统一取本节点时钟（launch 里开了 use_sim_time，等价于 /clock）。
        # 不要用 msg.header.stamp：gz 的 odom 有桥接延迟，用旧时间戳发 TF 会让
        # robot_state_publisher 发的关节 TF（走当前仿真时间）与它错开，
        # tf2 拼不出 map -> base -> trunk，RViz 里模型直接不显示。
        ts.header.stamp = self.get_clock().now().to_msg()
        ts.header.frame_id = "map"
        ts.child_frame_id = p.frame
        ts.transform.translation.x = pos.x
        ts.transform.translation.y = pos.y
        ts.transform.translation.z = pos.z
        ts.transform.rotation = q
        self.tf_broad.sendTransform(ts)

    # ---------------- 关节状态 ----------------
    def on_joint_timer(self):
        for n, p in self.plats.items():
            # --use-gz-joints：狗的 12 个关节由 gz 的 JointStatePublisher 经
            # /b2/joint_states 桥接过来，是真实的 trot 步态角度。
            # 这时再发 STANCE 假站姿会和真值抢同一条话题（两个 publisher，
            # 订阅端交替收到 0.8/-1.5 的僵直腿和真实摆腿，RViz 里腿会抽）。
            # 所以狗直接跳过，只保留无人机的旋翼自转（gz 侧没给旋翼装关节发布器）。
            if p.kind == "dog" and self.args.use_gz_joints:
                continue
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            if p.kind == "dog":
                for leg in LEGS:
                    for part in ("hip", "thigh", "calf"):
                        js.name.append(f"{leg}_{part}_joint")
                        js.position.append(STANCE[part])
            else:
                p.rotor_angle = (p.rotor_angle + self.args.rotor_spin / self.args.joint_rate) % (2 * math.pi)
                for i in range(4):
                    js.name.append(f"rotor_{i}_joint")
                    js.position.append(p.rotor_angle if self.args.rotor_spin > 0 else 0.0)
            self.pub_joint[n].publish(js)

    # ---------------- 任务状态 -> 目标文字 ----------------
    def on_status(self, name: str, msg: String):
        try:
            self.plats[name].task = json.loads(msg.data)
        except Exception:
            pass

    def publish_targets(self):
        arr = MarkerArray()
        # 每台一个独立 MarkerArray，末尾分别发到 /click_nav/locator/<平台>。
        locs = {n: MarkerArray() for n in self.plats}
        for n, p in self.plats.items():
            loc = locs[n]
            t = (p.task or {}).get("task") or {}
            target = t.get("target")
            state = t.get("state", "idle")
            base_rgb = self.colors.get(n, (0.9, 0.9, 0.9))

            # ---- 常驻位置指示（走 /click_nav/locator，近景可单独关掉）
            #      这里是「细杆 + 底盘环 + 头顶名字」三件套，故意做成细杆：
            #      之前是直径 1.4 m / alpha 0.42 的粗柱，远景确实看得出来，
            #      但切到 follow_* 近景（机位 3~7 m）时柱子会把 0.5 m 的机体
            #      整个盖住，只剩个绿筒 —— 用户以为「RViz 里只有圆柱」。
            #      改成 0.32 m 细杆后，100 m 视距下仍有 2~3 px（靠颜色辨认，
            #      位置由底盘环钉死），近景只剩一根细线不挡机体。
            if p.pose is not None:
                x, y, z, _ = p.pose
                pole = Marker()
                pole.header.frame_id = "map"
                pole.header.stamp = self.get_clock().now().to_msg()
                pole.ns, pole.id = f"{n}_pole", 0
                pole.type = Marker.CYLINDER
                pole.action = Marker.ADD
                pole.pose.position.x, pole.pose.position.y = x, y
                pole.pose.position.z = z + 5.0
                pole.pose.orientation.w = 1.0
                pole.scale.x = pole.scale.y = 0.32
                pole.scale.z = 10.0
                pole.color.r, pole.color.g, pole.color.b = base_rgb
                pole.color.a = 0.45
                loc.markers.append(pole)

                # 底盘环：把"到底站在哪一格"钉死，柱子只给高度感不给位置感。
                # 环是横躺的薄圆柱，从正上方看就是一个圆，不遮挡机体。
                ring = Marker()
                ring.header = pole.header
                ring.ns, ring.id = f"{n}_base_ring", 0
                ring.type = Marker.CYLINDER
                ring.action = Marker.ADD
                ring.pose.position.x, ring.pose.position.y = x, y
                ring.pose.position.z = z + 0.05
                ring.pose.orientation.w = 1.0
                ring.scale.x = ring.scale.y = 1.8
                ring.scale.z = 0.08
                ring.color.r, ring.color.g, ring.color.b = base_rgb
                ring.color.a = 0.85
                loc.markers.append(ring)

                name_tag = Marker()
                name_tag.header = pole.header
                name_tag.ns, name_tag.id = f"{n}_name", 0
                name_tag.type = Marker.TEXT_VIEW_FACING
                name_tag.action = Marker.ADD
                name_tag.pose.position.x, name_tag.pose.position.y = x, y
                # 标签必须抬到厂房顶（联合车间 7.2 m / 中试车间 6.2 m）之上，
                # 否则文字被建筑立面挡住，只能看到半截。
                name_tag.pose.position.z = z + 11.4
                name_tag.pose.orientation.w = 1.0
                name_tag.scale.z = 2.4
                name_tag.color.r, name_tag.color.g, name_tag.color.b = base_rgb
                name_tag.color.a = 1.0
                name_tag.text = f"{n} · {state}"
                loc.markers.append(name_tag)

            # ---- 目标环（只在有目标时画）
            if target:
                ring = Marker()
                ring.header.frame_id = "map"
                ring.header.stamp = self.get_clock().now().to_msg()
                ring.ns, ring.id = f"{n}_target", 0
                ring.type = Marker.CYLINDER
                ring.action = Marker.ADD
                ring.pose.position.x, ring.pose.position.y = float(target[0]), float(target[1])
                ring.pose.position.z = float(target[2]) if len(target) > 2 else 0.4
                ring.pose.orientation.w = 1.0
                ring.scale.x = ring.scale.y = 0.9
                ring.scale.z = 0.04
                color = {"executing": (0.10, 0.70, 0.25),
                         "succeeded": (0.15, 0.45, 0.95),
                         "rejected": (0.90, 0.15, 0.15),
                         "failed": (0.90, 0.15, 0.15),
                         "cancelled": (0.55, 0.55, 0.55)}.get(state, (0.95, 0.65, 0.10))
                ring.color.r, ring.color.g, ring.color.b, ring.color.a = *color, 0.85
                arr.markers.append(ring)

                label = Marker()
                label.header = ring.header
                label.ns, label.id = f"{n}_label", 0
                label.type = Marker.TEXT_VIEW_FACING
                label.action = Marker.ADD
                label.pose.position.x = ring.pose.position.x
                label.pose.position.y = ring.pose.position.y
                label.pose.position.z = ring.pose.position.z + 1.0
                label.pose.orientation.w = 1.0
                label.scale.z = 0.7
                label.color.r = label.color.g = label.color.b = 1.0
                label.color.a = 1.0
                label.text = f"目标 · {state}"
                arr.markers.append(label)
        self.pub_targets.publish(arr)
        # 只在真拿到位姿后才发该平台的话题：latched 会保留最后一条，
        # 发空 MarkerArray 反而会把 RViz 里已有的 3 个 marker 清掉。
        for n, a in locs.items():
            if self.plats[n].pose is not None:
                self.pub_locator[n].publish(a)

    # ---------------- 静态地图 ----------------
    def _map_retry(self):
        if self._map_sent < 3:
            self._publish_map_once()

    def _publish_map_once(self):
        if self.pub_map is None:
            return
        try:
            meta_path = self.args.map_meta or os.path.join(
                self.root, "config", "static_navigation_map_v8.json")
            meta = json.loads(open(meta_path).read())
            shape = tuple(int(v) for v in meta["shape"])
            cell = float(meta["cell_m"])
            ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
            raw = open(os.path.join(self.root, meta["known_grid"]["file"]), "rb").read()
            states = np.frombuffer(raw, dtype=np.uint8).reshape(shape)
        except Exception as exc:      # 地图没生成时不影响其它功能
            self.get_logger().warn(f"静态地图不可用：{exc}")
            self._map_sent = 99
            return

        nx, ny, nz = shape
        # 地表层：0.30-0.60 m（狗的地面通行带就是这一层）
        ground = states[:, :, 1]
        # 头顶：任何更高层被占用 => 灰色，表示"这里上方有建筑/顶板"
        above = (states[:, :, 2:] == 2).any(axis=2)

        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = cell
        msg.info.width, msg.info.height = nx, ny
        msg.info.origin.position.x = ox
        msg.info.origin.position.y = oy
        msg.info.origin.orientation.w = 1.0

        # ---- 转置：这一步不能省，否则地图整个是镜像的 ----
        # states[i,j,k] = (x,y,z)，所以 ground = states[:,:,1] 形状是 (nx, ny)。
        # 而 OccupancyGrid 的 data 必须行优先展开，data[j*nx + i] 对应世界 (x=i, y=j)，
        # 也就是数组形状得是 (ny, nx) 且按 [j][i] 索引。
        # 如果写成 data[ground == 1] = 0（用 (nx,ny) 的掩膜去索引 (ny,nx) 的数组），
        # 340x340 恰好同形时 numpy 不会报错，只会把 ground[i,j] 塞到 data[i,j]，
        # 相当于沿 y=x 对角线把整张地图镜像一次 —— RViz 里厂房就和 Gazebo 反了。
        # 正确做法：先按 (nx,ny) 语义构造 grid[i,j]，最后统一 .T 成 (ny,nx)。
        grid = np.full((nx, ny), -1, dtype=np.int8)
        grid[ground == 1] = 0
        grid[ground == 2] = 100
        grid[(ground == 1) & above] = 60      # 可走但头顶有东西
        msg.data = grid.T.reshape(-1).tolist()
        data = grid.T                          # 只给下面的统计用
        self.pub_map.publish(msg)
        self._map_sent += 1
        if self._map_sent == 1:
            self.get_logger().info(
                f"STATIC_MAP {nx}x{ny} cell={cell:.2f}m "
                f"free={int((data == 0).sum())} occ={int((data == 100).sum())} "
                f"overhead={int((data == 60).sum())}")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--platforms", default="b2,uav1,uav2")
    ap.add_argument("--root", default=os.environ.get("CLICK_NAV_ROOT", ""))
    ap.add_argument("--config", default=None,
                    help="平台注册表，默认 <root>/config/platforms.json；v4 场景传 platforms_v4.json")
    ap.add_argument("--map-meta", dest="map_meta", default=None,
                    help="静态地图元数据，默认 <root>/config/static_navigation_map_v8.json")
    ap.add_argument("--use-gz-joints", dest="use_gz_joints",
                    action="store_true", default=False,
                    help="狗的关节状态来自 gz（/b2/joint_states 已桥接），不要再发假站姿")
    ap.add_argument("--joint-rate", type=float, default=10.0)
    ap.add_argument("--rotor-spin", type=float, default=25.0,
                    help="旋翼视觉转速 rad/s，0 = 静止")
    ap.add_argument("--publish-map", dest="publish_map", action="store_true", default=True)
    ap.add_argument("--no-map", dest="publish_map", action="store_false")
    args, _ = ap.parse_known_args(argv)

    if not args.root:
        import sys
        print("需要 --root（click_nav_v8 的 share 目录）", file=sys.stderr)
        return 2

    rclpy.init()
    node = VisualBridge(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
