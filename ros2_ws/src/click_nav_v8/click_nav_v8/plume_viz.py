#!/usr/bin/env python3
"""在 RViz 里显示三维气体扩散场（逐层彩色体素）。

两个源，用 --source 选
    gaden      调 gaden_player 的 /odor_value，逐点拿 OpenFOAM 风场 + GADEN
               拉格朗日粒子算出来的真实浓度。**这是和 CFD 一致的那个**：
               厂房背风面实测风速只有 0.3 m/s，羽流会在建筑后堆积、绕流；
               高斯模型给的是均匀 4 m/s，云团一路直穿。
    synthetic  三源高斯 + 地面反射，向量化实现，不依赖 GADEN 进程。
               公式与 `sensor_suite.SyntheticPlume` 完全一致（同一组源坐标、
               同一条 Pasquill D 拟合），适合没起 GADEN 时快速看形态。

为什么 gaden 模式要异步
    4 层 x 2304 点 = 9216 个点一次查询，实测往返 100-300 ms。同步等会把
    timer 卡住，marker 发布一顿一顿。这里 call_async + done_callback，
    tick 只取上一次的结果；GADEN 本身 0.5 Hz 推进，慢一帧完全看不出。

显示的是什么
    每一层是一个 Marker.CUBE_LIST，每个体素一个小方块：
    颜色 = 该点占主导的物种色（H2S 红 / NH3 蓝 / SO2 绿）
    浓度 = 透明度（对数映射，越浓越实）

话题
    发布  /plume/viz   MarkerArray（每层一个 marker，ns=plume_z<高度>）
"""
import argparse
import json
import math
import os
import re
import sys

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA
from std_srvs.srv import SetBool
from visualization_msgs.msg import Marker, MarkerArray

from click_nav_v8 import gas_registry

# 与 sensor_suite 同一个遮挡器语义；由 main() 按 --gas-scenario 挂上。
MAP_OCCLUDER = None

try:
    from gaden_msgs.srv import GasPosition
    _HAS_GADEN = True
except Exception:                                  # noqa: BLE001
    GasPosition = None
    _HAS_GADEN = False

# 与 sensor_suite.SOURCES 完全一致（species, x, y, z, Q）
SOURCES = [
    ("H2S", 24, 25, 0.9, 100.0 * 130.0),
    ("NH3", 26, 93.198, 4.5, 90.0 * 90.0),
    ("SO2", 62.2, 34.6, 1.6, 100.0 * 70.0),
]
WIND_UV = (2.83, 2.83)                     # 西南来风 4.0 m/s


def set_sources(spec: str) -> None:
    """--sources "species:x,y,z,Q;..." 覆盖 SOURCES（与 sensor_suite 同一个语法）。

    两处必须同时改：RViz 里的云团和传感器读数要是同一个场，
    只改一边会出现「云团里飘着，传感器却读 0」。
    """
    global SOURCES
    out = []
    for item in str(spec).split(";"):
        item = item.strip()
        if not item:
            continue
        name, rest = item.split(":", 1)
        vals = [float(v) for v in rest.split(",")]
        if len(vals) != 4:
            raise ValueError(f"--sources 每项要 x,y,z,Q 四个数：{item}")
        out.append((name.strip(), vals[0], vals[1], vals[2], vals[3]))
    if out:
        SOURCES = out
SPECIES = ("H2S", "NH3", "SO2")
RGB = {"H2S": (1.00, 0.15, 0.15),
       "NH3": (0.15, 0.40, 1.00),
       "SO2": (0.15, 0.80, 0.30)}


def _scene_species(scene_yaml):
    """从 GADEN 的 scene yaml 读通道顺序：sim_s1_h2s -> 'H2S'。

    /odor_value 返回的 gas_type 是 gasType 枚举名（propanol/methane/chlorine），
    只决定浮力项比重，不是真实气体。真物种只能从 sim 目录名里读。
    """
    if not scene_yaml or not os.path.isfile(scene_yaml):
        return None
    try:
        with open(scene_yaml, encoding="utf-8") as fh:
            text = fh.read()
    except OSError:
        return None
    sims = re.findall(r"^\s*-\s*sim:\s*(\S+)\s*$", text, re.M)
    if not sims:
        return None
    out = []
    for d in sims:
        m = re.search(r"_([A-Za-z0-9]+)$", d)
        out.append(m.group(1).upper() if m else "")
    return out


class GadenField:
    """批量向 gaden_player 查浓度（异步，结果落 cache）。

    列顺序固定按 SPECIES=(H2S,NH3,SO2)；GADEN 的通道顺序由 scene1.yaml 的
    simulations 列表决定（实测 = sim_s1_h2s / sim_s2_nh3 / sim_s3_so2，
    对应 gas_type propanol/methane/chlorine），所以要做一次重排。
    """

    def __init__(self, node, service, scene_yaml):
        self.node = node
        self.cache = None
        self._busy = False
        self._n = 0
        self.n_ok = 0
        self.n_fail = 0
        order = _scene_species(scene_yaml)
        if order is None:
            order = list(SPECIES)
            node.get_logger().warn("scene yaml 未解析，通道按 %s 顺序直连" % order)
        # col_of[i] = SPECIES[i] 在 GADEN 响应 concentration 里的下标
        self.col_of = [order.index(s) if s in order else -1 for s in SPECIES]
        self._cli = node.create_client(GasPosition, service)
        node.get_logger().info(
            "GADEN 场源 %s  通道=%s  取列=%s" % (service, order, self.col_of))

    def ready(self):
        return bool(self._cli.service_is_ready())

    def request(self, pts):
        if self._busy or not self._cli.service_is_ready():
            return
        self._n = len(pts)
        req = GasPosition.Request()
        req.x = pts[:, 0].tolist()
        req.y = pts[:, 1].tolist()
        req.z = pts[:, 2].tolist()
        self._busy = True
        self._cli.call_async(req).add_done_callback(self._done)

    def _done(self, fut):
        self._busy = False
        try:
            resp = fut.result()
        except Exception:                          # noqa: BLE001
            self.n_fail += 1
            return
        if resp is None or len(resp.positions) != self._n:
            self.n_fail += 1
            return
        out = np.zeros((self._n, len(SPECIES)))
        for i, pos in enumerate(resp.positions):
            conc = pos.concentration
            for j, ch in enumerate(self.col_of):
                if 0 <= ch < len(conc) and conc[ch] > 0.0:
                    out[i, j] = conc[ch]
        self.cache = out
        self.n_ok += 1


class PlumeField:
    """向量化高斯烟羽。与 SyntheticPlume.ppm() 同公式，一次算 N 个点。"""

    def __init__(self):
        self.src = [(SPECIES.index(n), np.array([x, y, z], float), q)
                    for n, x, y, z, q in SOURCES]
        w = np.array(WIND_UV, float)
        self.u = float(np.linalg.norm(w))
        self.dir = w / self.u
        self.cross = np.array([-self.dir[1], self.dir[0]])
        # 遮挡透射率与时间无关，只与 (源, 网格层) 有关 —— 缓存起来。
        # 不缓存的话每层要 270 ms，四层 1.1 s，1 Hz 重建会永久积压。
        self._tcache = {}

    def field(self, pts: np.ndarray) -> np.ndarray:
        """pts (N,3) -> (N, nspecies) 浓度 ppm。"""
        out = np.zeros((len(pts), len(SPECIES)))
        for idx, s, q in self.src:
            d = pts - s
            s_down = d[:, 0] * self.dir[0] + d[:, 1] * self.dir[1]
            live = s_down > 0.0                    # 上风向没有羽流
            sd = np.where(live, s_down, 1.0)       # 只为了除零安全
            dy = d[:, 0] * self.cross[0] + d[:, 1] * self.cross[1]
            sy = 0.13 * sd + 0.6
            sz = 0.09 * sd + 0.6
            base = q / (2.0 * math.pi * self.u * sy * sz)
            lateral = np.exp(-0.5 * (dy / sy) ** 2)
            vert = (np.exp(-0.5 * ((pts[:, 2] - s[2]) / sz) ** 2)
                    + np.exp(-0.5 * ((pts[:, 2] + s[2]) / sz) ** 2))
            val = base * lateral * vert
            # 与 sensor_suite.SyntheticPlume 同一套遮挡：只改一边会出现
            # 「云团被厂房挡住、传感器却还读得到」的穿帮。
            occ = MAP_OCCLUDER
            if occ is not None and occ.ok:
                z0 = round(float(pts[0, 2]), 3) if len(pts) else 0.0
                key = (idx, z0, len(pts))
                t = self._tcache.get(key)
                if t is None:
                    t = occ.transmission(s, pts)
                    self._tcache[key] = t
                val = val * t
            out[:, idx] += np.where(live, val, 0.0)
        out[out < 1e-6] = 0.0
        return out


class PlumeViz(Node):
    def __init__(self, args):
        super().__init__("plume_viz")
        self.a = args
        self.field_ = PlumeField()

        layers = [float(v) for v in args.layers.split(",") if v.strip()]
        self.layers = layers
        xs = np.arange(args.x_min, args.x_max + 1e-9, args.step)
        ys = np.arange(args.y_min, args.y_max + 1e-9, args.step)
        gx, gy = np.meshgrid(xs, ys, indexing="ij")
        self.nx, self.ny = gx.shape
        flat_x, flat_y = gx.ravel(), gy.ravel()

        # 每层一套预计算网格，省得每帧重排
        self.grids = []
        for z in layers:
            pts = np.stack([flat_x, flat_y, np.full_like(flat_x, z)], axis=1)
            self.grids.append(pts)
        # gaden 模式一次查全部层：拼成一个大数组，响应按层切片
        self.allpts = np.concatenate(self.grids, axis=0)

        self.gaden = None
        if args.source == "gaden":
            if not _HAS_GADEN:
                raise RuntimeError("--source gaden 需要 gaden_msgs；先 source "
                                   "~/uav_dog_plume/gaden_ws/install/setup.bash")
            self.gaden = GadenField(self, args.odor_service, args.gaden_scene)

        # 室内衰减：烟羽在高斯模型里不认墙，直接显示会穿墙而过。
        # 用 world 几何的车间 bbox 做一个粗遮挡：落在厂房内部且低于屋顶的点
        # 浓度乘 indoor_factor，视觉上云团就主要出现在建筑外和上空。
        self.indoors = []
        if args.indoor_factor < 0.999:
            geo = os.path.join(args.root, "worlds", "v8_geometry.json")
            try:
                for obs in json.load(open(geo))["obstacles"]:
                    b = obs.get("bbox")
                    n = obs.get("name", "")
                    if not b or not ("roof" in n or n.startswith("prod_") and "roof" not in n):
                        continue
                    if "roof" not in n:
                        continue
                    # bbox 实测顺序为 [xmin, xmax, ymin, ymax, zmin, zmax]
                    self.indoors.append((
                        min(b[0], b[1]), max(b[0], b[1]),
                        min(b[2], b[3]), max(b[2], b[3]),
                        min(b[4], b[5])))
            except Exception as exc:
                self.get_logger().warn(f"室内遮挡不可用（照常显示）：{exc}")

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.pub = self.create_publisher(MarkerArray, args.topic, latched)
        self.t0 = self.get_clock().now()
        # 显示开关：只停"发 MarkerArray"，不停 GADEN 播放器。播放器一停，
        # /odor_value 就冻结在最后一帧，那是改实验条件，不是关显示。
        self.enabled = True
        self.create_service(SetBool, "/plume_viz/set_enabled", self._on_set_enabled)
        self.create_timer(1.0 / max(args.rate, 0.1), self.tick)
        self.get_logger().info(
            f"PLUME_VIZ {self.nx}x{self.ny} step={args.step}m "
            f"layers={layers} voxel={args.voxel}m src={args.source} → {args.topic}")

    def _on_set_enabled(self, req, res):
        """RViz 面板按钮与命令行都走这里。"""
        want = bool(req.data)
        if want == self.enabled:
            res.success = True
            res.message = "already on" if want else "already off"
            return res
        self.enabled = want
        if not want:
            # 立刻清掉 RViz 里的残留：marker 有 3 s lifetime，而 latched QoS
            # 会把最后一帧一直留着，DELETEALL 比等 lifetime 干净。
            arr = MarkerArray()
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = self.get_clock().now().to_msg()
            m.action = Marker.DELETEALL
            arr.markers.append(m)
            self.pub.publish(arr)
        res.success = True
        res.message = "plume viz on" if want else "plume viz off"
        self.get_logger().info("PLUME_VIZ %s（服务调用）" % ("ON" if want else "OFF"))
        return res

    def _pulse(self, t):
        """源强低频脉动：真实烟羽的阵发感来自湍流，这里用两个不同周期的
        正弦叠一个 0.8~1.2 的系数，云团会伸缩而不是静止不动。"""
        if not self.a.pulse:
            return 1.0
        return (1.0
                + self.a.pulse * math.sin(2 * math.pi * t / 11.0)
                + 0.55 * self.a.pulse * math.sin(2 * math.pi * t / 4.3 + 1.1))

    def tick(self):
        if not self.enabled:
            return
        now = self.get_clock().now()
        t = (now - self.t0).nanoseconds * 1e-9
        gain = self._pulse(t)

        # gaden 模式：发异步请求，用上一次的结果渲染。首帧 cache 为空时直接返回，
        # 不要发一堆全 0 的 marker（RViz 会把上一帧的云团闪掉）。
        full = None
        if self.gaden is not None:
            self.gaden.request(self.allpts)
            full = self.gaden.cache
            if full is None:
                return
            gain = 1.0            # GADEN 的浓度本身带帧间涨落，不再叠正弦脉动

        arr = MarkerArray()
        for li, pts in enumerate(self.grids):
            if full is not None:
                off = li * len(pts)
                c = full[off:off + len(pts)]
            else:
                c = self.field_.field(pts) * gain
            tot = c.sum(axis=1)

            # 室内衰减只对高斯模式有意义：GADEN 已经把建筑当障碍算过绕流，
            # 再乘一次 indoor_factor 会把真实堆积的浓度抹掉。
            if self.indoors and full is None:
                inside = np.zeros(len(pts), bool)
                for x0, x1, y0, y1, ztop in self.indoors:
                    inside |= ((pts[:, 0] >= x0) & (pts[:, 0] <= x1)
                               & (pts[:, 1] >= y0) & (pts[:, 1] <= y1)
                               & (pts[:, 2] <= ztop))
                # inside 是 (N,)，c 是 (N, nspecies)：必须加一个轴才能按点广播，
                # 直接乘会报 (2401,3) vs (2401,) 无法广播。
                c = c * np.where(inside, self.a.indoor_factor, 1.0)[:, None]
                tot = c.sum(axis=1)

            lo = math.log10(max(self.a.cmin, 1e-3))
            hi = math.log10(max(self.a.cmax, self.a.cmin * 1.5))
            t_n = np.clip((np.log10(np.maximum(tot, 1e-6)) - lo) / (hi - lo), 0.0, 1.0)
            # 用 sqrt 而不是线性：GADEN 场的动态范围比高斯大得多（源位 3000 ppm，
            # 下游 10 m 只剩 0.4 ppm，差 4 个数量级）。线性映射下外围羽流 alpha
            # 接近 0，看上去就是「气团只在车间里」。sqrt 把低浓度段抬起来。
            alpha = np.where(tot >= self.a.cmin, 0.10 + 0.60 * np.sqrt(t_n), 0.0)
            keep = alpha > 0.02

            top = c.argmax(axis=1)
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = now.to_msg()
            # 每层单独一个 namespace：RViz 的 MarkerArray display 支持按 namespace
            # 勾选，展开 Plume(3D) 的 Namespaces 就能只看某一高度层，
            # 全部叫 "plume" 的话四层只能一起开关。
            m.ns, m.id = f"plume_z{self.layers[li]:.1f}m", li
            m.type = Marker.CUBE_LIST
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = self.a.voxel
            m.lifetime = rclpy.duration.Duration(seconds=3).to_msg()

            idx = np.flatnonzero(keep)
            for i in idx:
                p = pts[i]
                m.points.append(Point(x=float(p[0]), y=float(p[1]), z=float(p[2])))
                r, g, b = RGB[SPECIES[top[i]]]
                k = 0.55 + 0.45 * float(t_n[i])      # 浓的地方颜色更饱和
                m.colors.append(ColorRGBA(r=r * k, g=g * k, b=b * k,
                                          a=float(alpha[i])))
            arr.markers.append(m)

        self.pub.publish(arr)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=os.environ.get("CLICK_NAV_ROOT",
                                                    os.path.expanduser("~/uav_dog_plume")))
    ap.add_argument("--topic", default="/plume/viz")
    ap.add_argument("--rate", type=float, default=1.0)
    ap.add_argument("--source", default="synthetic", choices=["gaden", "synthetic"],
                    help="gaden=读 GADEN/OpenFOAM 真实场；synthetic=内置高斯")
    ap.add_argument("--odor-service", default="/odor_value")
    ap.add_argument("--gaden-scene", default="",
                    help="scene1.yaml 路径；用它的 simulations 顺序对齐物种通道")
    # step 1.5 m：GADEN 的场是 1 m 网格，采 1.5 m 比 2.0 m 更能看出绕流细节，
    # 又不会像 1.0 m 那样把查询点数翻到 4 万（单次响应会超过 1 s）。
    ap.add_argument("--step", type=float, default=1.5)
    ap.add_argument("--voxel", type=float, default=1.25)
    ap.add_argument("--layers", default="0.9,2.5,4.5,7.0")
    ap.add_argument("--x-min", type=float, default=2.0)
    ap.add_argument("--x-max", type=float, default=98.0)
    ap.add_argument("--y-min", type=float, default=2.0)
    ap.add_argument("--y-max", type=float, default=98.0)
    # cmin 0.2 ppm：GADEN 场的下游浓度衰减比高斯快得多（源位 3000 ppm，
    # 顺风 10 m 只剩 0.4 ppm）。阈值定高了就只剩车间里一团红，看不到扩散尾巴。
    # cmax 3000 是 H2S 源位附近的量级。
    ap.add_argument("--cmin", type=float, default=0.2)
    ap.add_argument("--cmax", type=float, default=3000.0)
    ap.add_argument("--indoor-factor", type=float, default=0.18)
    ap.add_argument("--pulse", type=float, default=0.20)
    ap.add_argument("--sources", default="",
                    help='覆盖合成羽流源坐标："H2S:x,y,z,Q;NH3:...";空=用内置 v8 三个源')
    ap.add_argument("--gas-scenario", default="",
                    help="config/gas_scenarios.json 里的场景名；优先于 --sources")
    ap.add_argument("--map-meta", default="",
                    help="当前地图的 static_navigation_map_*.json；给了才做建筑遮挡")
    # 注意 --root 已在上面声明（项目根，找 worlds/）；
    # --share 才是「包 share」（找 config/gas_scenarios.json 与 maps/*.bin）。
    # 两者不能混用：launch 里 --root 传的是 UAV_DOG_BASE，不含 config/。
    ap.add_argument("--share", default=os.environ.get("CLICK_NAV_ROOT", ""))
    args, _ = ap.parse_known_args(argv)

    if args.gas_scenario:
        share = args.share or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        scn = gas_registry.resolve(share, args.gas_scenario)
        gas_registry.apply_sources_to_callers(scn, None, sys.modules[__name__])
        args.source = "gaden" if scn.get("engine") == "gaden" else "synthetic"
        if scn.get("gaden_scene") and not args.gaden_scene:
            args.gaden_scene = os.path.join(share, scn["gaden_scene"])
        if scn.get("occlusion"):
            meta = args.map_meta or os.path.join(share, scn.get("map_meta", ""))
            globals()["MAP_OCCLUDER"] = gas_registry.MapOccluder(share, meta)
        print("[plume_viz] " + gas_registry.describe(scn), flush=True)
    elif args.sources:          # 必须在 PlumeViz 之前：PlumeField 构造时读坐标
        set_sources(args.sources)

    rclpy.init()
    node = PlumeViz(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except ExternalShutdownException:
        pass            # timeout/SIGTERM：不是故障，别在日志里留假崩溃
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
