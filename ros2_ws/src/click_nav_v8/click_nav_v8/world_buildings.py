#!/usr/bin/env python3
"""把 Gazebo 世界里的静态几何搬进 RViz，让 RViz 里也有「真的厂房」。

为什么不用导 mesh 的办法
    RViz 只认 URDF / mesh / Marker 三种东西，不认 SDF。导 STL 要处理材质、
    缩放、坐标系、单位（Gazebo 的 cm/m 混淆是老坑），任何一步错都是静默错位。
    这里换一条更稳的路：直接读 `worlds/v8_geometry.json` —— 它本来就是
    `build_static_map.py` 栅格化用的同一份源，和 `chemical_plant_v8.world`
    一一对应（实测 91 个 prim：86 box + 5 cylinder）。按 prim 逐个发
    Marker.CUBE / Marker.CYLINDER，位置尺寸逐字照抄，零转换误差。

话题
    发布  /click_nav/buildings   MarkerArray（latched，发一次 + 重发 3 次）

参数
    --geometry   几何 json 路径（默认 <root>/worlds/v8_geometry.json）
    --topic      话题名（默认 /click_nav/buildings）
    --alpha      墙体不透明度（默认 0.62，能看到里面的机体）
    --roof-alpha 屋顶不透明度（默认 0.22，太实会盖住室内）
    --no-ground  不画地面大盒子（默认就是不画）
    --flat       只画到 2 m 高（俯视时不被屋顶挡住）

在 RViz 里的建议
    全局俯瞰：Buildings 打勾，把 roof-alpha 调低或直接关掉 Roof 那一组；
    看室内：把 Buildings 的 Alpha 调到 0.3 左右当「玻璃房」用。
"""
import argparse
import json
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

# 厂房配色照 Gazebo 的观感调：墙体浅灰、屋顶略深、罐体金属、围堰混凝土
PALETTE = {
    "wall": (0.74, 0.74, 0.70),
    "roof": (0.56, 0.56, 0.53),
    "tank": (0.80, 0.82, 0.84),
    "dike": (0.64, 0.62, 0.56),
    "fence": (0.88, 0.88, 0.83),
    "misc": (0.68, 0.70, 0.72),
}
# 集装箱按序号轮换，和 Gazebo 里红蓝两排的观感接近
CONTAINER = [(0.70, 0.20, 0.17), (0.16, 0.31, 0.66),
             (0.76, 0.44, 0.12), (0.20, 0.50, 0.30)]


def classify(name: str) -> str:
    """按模型名归类。名字前缀就是 v8 world 里的命名约定。"""
    n = name.lower()
    if n == "ground":
        return "ground"
    if "roof" in n:
        return "roof"
    if n.startswith("tank_"):
        return "tank"
    if n.startswith("dike_"):
        return "dike"
    if n.startswith("container_"):
        return "container"
    if n.startswith("fence_") or n.startswith("gate_"):
        return "fence"
    return "wall"


class WorldBuildings(Node):
    def __init__(self, args):
        super().__init__("world_buildings")
        self.a = args
        self.data = json.load(open(args.geometry))
        self.n_prims = 0
        self.n_skip = 0
        self.markers = self._build()

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.pub = self.create_publisher(MarkerArray, args.topic, latched)
        # RViz 一般比本节点晚起，transient_local 也不保证（DDS 发现时序），
        # 和 static_map 一样重发几次最稳。rclpy 的 create_timer 没有 one_shot。
        self._sent = 0
        self.create_timer(1.5, self._publish)

    def _build(self):
        arr = MarkerArray()
        mid = 0
        for obs in self.data.get("obstacles", []):
            name = obs.get("name", "?")
            cat = classify(name)
            if cat == "ground" and not self.a.ground:
                self.n_skip += 1
                continue
            for prim in obs.get("prims", []):
                if not prim.get("c") or not prim.get("size"):
                    self.n_skip += 1
                    continue
                x, y, z = (float(v) for v in prim["c"])
                sx, sy, sz = (float(v) for v in prim["size"])

                m = Marker()
                m.header.frame_id = "map"
                m.header.stamp = self.get_clock().now().to_msg()
                m.ns = cat if cat != "container" else "container"
                m.id = mid
                mid += 1
                m.action = Marker.ADD
                m.pose.position.x, m.pose.position.y = x, y
                # c 是 bbox 中心（v8_geometry.json 里 roof 的 c.z=7.1/6.1/5.1），
                # 必须原样给 z。漏这行会让 90 个实体全沉到 z=0：屋顶变成贴地
                # 灰板、墙/罐/集装箱各有一半埋在地下（2026-12-08 修）。
                m.pose.position.z = z
                m.pose.orientation.w = 1.0

                if prim["kind"] == "cylinder":
                    m.type = Marker.CYLINDER
                    # size[0] 是直径。只有 size 缺失（<=0）时才用 bbox 兜底，
                    # 且 bbox 是 [xmin,ymin,zmin,xmax,ymax,zmax] —— 宽度是
                    # b[3]-b[0] / b[4]-b[1]。早期这里错写成 max(b[0],b[1])-min(...)，
                    # 把 xmin 与 ymin 相减当直径：罐区 y≈90 而 x≈26 → 直径 67 m，
                    # 于是 5 个 4.8 m 罐子在 RViz 里变成覆盖半个厂区的灰圆盘
                    # （2026-12-09 修）。
                    b = obs.get("bbox")
                    if sx <= 1e-6 and b and len(b) >= 6:
                        sx = max(b[3] - b[0], b[4] - b[1])
                    if sz <= 1e-6 and b and len(b) >= 6:
                        sz = b[5] - b[2]
                    m.scale.x = m.scale.y = sx
                    m.scale.z = sz
                else:
                    m.type = Marker.CUBE
                    m.scale.x, m.scale.y, m.scale.z = sx, sy, sz

                if cat == "container":
                    r, g, b_ = CONTAINER[mid % len(CONTAINER)]
                else:
                    r, g, b_ = PALETTE.get(cat, PALETTE["misc"])

                if self.a.flat:
                    # 只画到膝盖高度：俯视时屋顶不挡视线，仍然看得出建筑足迹
                    m.scale.z = min(m.scale.z, 2.0)
                    m.pose.position.z = min(z, 1.0)

                m.color.r, m.color.g, m.color.b = r, g, b_
                if cat == "roof":
                    m.color.a = self.a.roof_alpha
                else:
                    m.color.a = self.a.alpha
                arr.markers.append(m)
                self.n_prims += 1
        return arr

    def _publish(self):
        if self._sent >= 3:
            return
        for m in self.markers.markers:
            m.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.markers)
        self._sent += 1
        if self._sent == 1:
            self.get_logger().info(
                f"BUILDINGS {len(self.markers.markers)} 个实体 "
                f"（跳过 {self.n_skip} 个；墙体 alpha={self.a.alpha:.2f} "
                f"屋顶 alpha={self.a.roof_alpha:.2f}）→ {self.a.topic}")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--geometry", default="")
    ap.add_argument("--root", default=os.environ.get("CLICK_NAV_ROOT", ""))
    ap.add_argument("--topic", default="/click_nav/buildings")
    ap.add_argument("--alpha", type=float, default=0.62)
    ap.add_argument("--roof-alpha", type=float, default=0.22)
    ap.add_argument("--ground", action="store_true", help="连地面大盒子一起画")
    ap.add_argument("--flat", action="store_true", help="压平到 2 m，俯视不被屋顶挡")
    args, _ = ap.parse_known_args(argv)

    if not args.geometry:
        root = args.root or os.path.expanduser("~/uav_dog_plume")
        args.geometry = os.path.join(root, "worlds", "v8_geometry.json")

    rclpy.init()
    node = WorldBuildings(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
