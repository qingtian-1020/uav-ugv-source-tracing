#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""scan_mapper.py -- 用狗身上的激光扫出一张图，和仓库 hxsdds/click_navigation 的做法对齐。

为什么需要这个节点
    hxsdds/click_navigation 里那套「世界」不是手画的：
      · gazebo 侧挂 Lidar3DV1 / D435 两个传感器模型，
      · launch/slam/cartographer.launch.py 用 /scan + IMU 建 2D 栅格，
      · launch/slam/fast_lio.launch.py 用点云建 3D，
      · 落到 maps/chemical_plant_v4_static11.bt（OctoMap，9.5 MB，0.15 m 体素），
      · 再由 scripts/build_world_navigation_grid.py 压成 346x266x36 @0.3 m 的
        known 栅格，供点击导航做碰撞检查。
    我们这边把 .bt 与 known 栅格逐字节搬过来了（maps/v4_known_0p3.bin 等），
    但「扫描过程」本身没有 —— 也就是别人看得出地图是"扫出来的"，我们却只能
    说"地图是抄的"。这个节点补的就是这一段：订阅狗的真实激光，自己扫一遍。

输出（不覆盖任何已有资产，只写到用户目录）
    <out>/<时间戳>/slam_2d.bin         uint8 (nx,ny)  0=unknown 1=free 2=occupied
    <out>/<时间戳>/slam_2d_meta.json   形状/原点/分辨率/扫描统计/与参考图的一致率
    <out>/<时间戳>/slam_3d.npy         float32 (N,3) 世界坐标体素中心（0.15 m）
    <out>/<时间戳>/slam_3d_count.npy   uint16  (N,)  命中次数

话题
    /click_nav/slam_map     nav_msgs/OccupancyGrid（每 --rate 秒一次，latched）
    /click_nav/slam_stats   std_msgs/String（JSON：扫描到的格子数、一致率）

坐标系约定（这个项目踩过的坑，写死在这里）
    states[i, j] = (x, y)，x 向东、y 向北；而 OccupancyGrid.data 是行优先
    按 y 展开的，所以发布前必须 .T。三道墙以内的地图都不会差，一旦 340x340
    这种方阵撞上同形掩膜，numpy 不报错、只把图沿对角线镜像一次。
"""
import argparse
import json
import math
import os
import time

import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String

from . import map_verify

# 对数几率增量：命中 +0.85（约 70% 置信）、穿过 -0.40。
# 激光打不到的远处（range >= max_range）不更新，否则每一帧都会把"没打到"
# 当成"这里空"，远处的未探索区域会被刷成一片自由空间 —— 那是假的。
L_OCC = 0.85
L_FREE = 0.40
L_CLAMP = 4.0


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ScanMapper(Node):
    def __init__(self, args):
        super().__init__("click_nav_scan_mapper")
        self.args = args
        meta = json.loads(open(args.meta).read())
        self.cell = float(meta["cell_m"])
        self.origin = np.asarray(meta["origin"][:2], float)
        self.shape = tuple(int(v) for v in meta["shape"][:2])   # (nx, ny)
        self.meta = meta

        self.lo = np.zeros(self.shape, np.float32)      # 对数几率 (nx, ny)
        self.pose = None                                # (x, y, z, yaw)
        self.n_beams = 0
        self.n_hits = 0
        self.vox = {}                                   # (i,j,k) -> count
        self.stamp_dir = time.strftime("%Y%m%d_%H%M%S")
        self.out_dir = os.path.join(os.path.expanduser(args.out), self.stamp_dir)
        os.makedirs(self.out_dir, exist_ok=True)

        latched = QoSProfile(depth=1)
        latched.durability = DurabilityPolicy.TRANSIENT_LOCAL
        latched.reliability = ReliabilityPolicy.RELIABLE
        self.pub_map = self.create_publisher(OccupancyGrid, "/click_nav/slam_map", latched)
        self.pub_stats = self.create_publisher(String, "/click_nav/slam_stats", latched)

        self.create_subscription(Odometry, args.odom_topic, self.on_odom, 20)
        self.create_subscription(LaserScan, args.scan_topic, self.on_scan, 10)
        if args.points_topic:
            self.create_subscription(PointCloud2, args.points_topic, self.on_points, 5)

        self.create_timer(1.0 / max(args.rate, 0.2), self.publish)
        self.create_timer(self.args.save_every, self.save)
        # 启动先写一次：以前只在 30 s 计时器上落盘，短跑或被 Ctrl-C 就只剩
        # 一个空目录（历史产物 221 个里只有 51 个有 meta）。先写一次之后，
        # "目录存在但没有文件"这件事在物理上不会再发生。
        self.save(reason="startup")
        self.get_logger().info(
            f"SLAM_READY 网格={self.shape[0]}x{self.shape[1]}@{self.cell}m "
            f"origin=({self.origin[0]:.1f},{self.origin[1]:.1f}) "
            f"scan={args.scan_topic} points={args.points_topic or '-'} out={self.out_dir}")

    # ---------------- 位姿 ----------------
    def on_odom(self, msg: Odometry):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, p.position.z,
                     yaw_from_quat(p.orientation))

    def _to_cell(self, x, y):
        i = int((x - self.origin[0]) / self.cell)
        j = int((y - self.origin[1]) / self.cell)
        return i, j

    def _inside(self, i, j):
        return 0 <= i < self.shape[0] and 0 <= j < self.shape[1]

    # ---------------- 2D 激光 ----------------
    def on_scan(self, msg: LaserScan):
        if self.pose is None:
            return
        x0, y0, _z, yaw = self.pose
        rmax = min(float(msg.range_max), self.args.max_range)
        inc = float(msg.angle_increment)
        a = float(msg.angle_min)
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)

        for k, r in enumerate(msg.ranges):
            ang = a + k * inc
            hit = math.isfinite(r) and msg.range_min <= r <= rmax
            # 机体坐标 -> 世界坐标（激光装在 base 正上方、无俯仰，只需转 yaw）
            rr = r if hit else rmax
            lx, ly = rr * math.cos(ang), rr * math.sin(ang)
            wx = x0 + lx * cos_y - ly * sin_y
            wy = y0 + lx * sin_y + ly * cos_y
            self._raycast(x0, y0, wx, wy, mark_end=hit)
            if hit and self.args.voxel > 0:
                # 单线激光只能给一层：把命中点按 0.15 m 体素塞进 3D 图。
                # 真正的 3D 要靠 /b2/points，但 ros_gz_bridge 的
                # gz.msgs.PointCloudPacked -> sensor_msgs/PointCloud2 这一对
                # 在本机不转发（gz topic -e 有数据、ROS 侧 topics 里有话题但
                # 永远收不到消息），所以 3D 图先由这一层兜底，
                # 点云一旦通了 on_points 会自动往上叠更多层。
                self._add_voxel(wx, wy, _z + 0.18)
        self.n_beams += len(msg.ranges)

    def _add_voxel(self, x, y, z):
        res = self.args.voxel
        k = (int(math.floor(x / res)), int(math.floor(y / res)),
             int(math.floor(z / res)))
        self.vox[k] = self.vox.get(k, 0) + 1

    def _raycast(self, x0, y0, x1, y1, mark_end):
        """DDA 步进：沿途记 free，端点记 occupied。"""
        i0, j0 = self._to_cell(x0, y0)
        i1, j1 = self._to_cell(x1, y1)
        di, dj = i1 - i0, j1 - j0
        steps = max(abs(di), abs(dj))
        if steps == 0:
            if mark_end and self._inside(i0, j0):
                self.lo[i0, j0] = min(L_CLAMP, self.lo[i0, j0] + L_OCC)
                self.n_hits += 1
            return
        for s in range(steps):
            t = s / steps
            i = int(round(i0 + di * t))
            j = int(round(j0 + dj * t))
            if self._inside(i, j):
                self.lo[i, j] = max(-L_CLAMP, self.lo[i, j] - L_FREE)
        if mark_end and self._inside(i1, j1):
            self.lo[i1, j1] = min(L_CLAMP, self.lo[i1, j1] + L_OCC)
            self.n_hits += 1

    # ---------------- 3D 点云 ----------------
    def on_points(self, msg: PointCloud2):
        if self.pose is None or msg.point_step < 12:
            return
        n = msg.width * msg.height
        if n == 0:
            return
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        n = min(n, raw.size // msg.point_step)
        if n <= 0:
            return
        pts = raw[:n * msg.point_step].reshape(n, msg.point_step)
        xyz = pts[:, :12].copy().view(np.float32).reshape(n, 3)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        if xyz.size == 0:
            return
        x0, y0, z0, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        wx = x0 + xyz[:, 0] * c - xyz[:, 1] * s
        wy = y0 + xyz[:, 0] * s + xyz[:, 1] * c
        wz = z0 + xyz[:, 2]
        keep = (np.hypot(wx - x0, wy - y0) <= self.args.max_range) & (wz > -0.5) & (wz < 30.0)
        if not keep.any():
            return
        res = self.args.voxel
        keys = np.floor(np.stack([wx[keep], wy[keep], wz[keep]], axis=1) / res).astype(np.int64)
        for k in map(tuple, keys):
            self.vox[k] = self.vox.get(k, 0) + 1

    # ---------------- 发布 ----------------
    def _grid_msg(self):
        """返回 (OccupancyGrid 消息, 二维栅格数组)。"""
        p = 1.0 / (1.0 + np.exp(-self.lo))
        grid = np.full(self.shape, -1, dtype=np.int8)
        grid[p < 0.35] = 0          # 确认空
        grid[p > 0.65] = 100        # 确认占
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = self.cell
        msg.info.width, msg.info.height = self.shape   # width=nx, height=ny
        msg.info.origin.position.x = float(self.origin[0])
        msg.info.origin.position.y = float(self.origin[1])
        msg.info.origin.orientation.w = 1.0
        msg.data = grid.T.reshape(-1).tolist()         # 必须转置，见文件头
        return msg, grid

    def _agreement(self, grid):
        """和仓库那份 known 栅格比：只看两边都有结论的格子。

        known 栅格是 3 维的（346x266x36）。按元数据里的 ground_band_m 取出
        「狗能走的那几层」，层内出现过 1(free) / 2(occupied) 才算这个格子
        有结论 —— 直接拿层 == 1 当自由会把整片未扫到的未知区当成空，
        一致率会虚高到 0.95 以上，没有意义。
        """
        try:
            kg = self.meta["known_grid"]
            path = map_verify.resolve_asset(self.args.root, kg["file"])
            ref = np.frombuffer(open(path, "rb").read(), dtype=np.uint8).reshape(
                tuple(int(v) for v in self.meta["shape"]))
            band = self.meta.get("ground_band_m") or [0.15, 0.9]
            # 层号必须从 1 开始：0 层是 z∈[0,0.3)，地面那块 box（z −0.2..0）
            # 会把整层刷成 occupied，拿它比"一致率"只会得到 0.2 这种噪声。
            # visual_bridge 里地面通行带取的也是 states[:,:,1]，这里保持一致。
            k0 = max(1, int(math.ceil(float(band[0]) / self.cell)))
            k1 = max(k0 + 1, int(math.ceil(float(band[1]) / self.cell)))
            layer = ref[:, :, k0:k1]
            scanned = ((layer == 1) | (layer == 2)).any(axis=2)
            ref2d = np.full(self.shape, -1, dtype=np.int8)
            ref2d[(layer == 1).any(axis=2)] = 0
            ref2d[(layer == 2).any(axis=2)] = 100
            mask = (grid != -1) & scanned
            if not mask.any():
                return None
            return float((grid[mask] == ref2d[mask]).mean())
        except Exception as exc:      # 参考图缺失不影响建图
            self.get_logger().warn(f"参考栅格不可用：{exc}")
            return None

    def publish(self):
        msg, grid = self._grid_msg()
        self.pub_map.publish(msg)
        agree = self._agreement(grid)
        stats = {
            "beams": self.n_beams,
            "hits": self.n_hits,
            "free_cells": int((grid == 0).sum()),
            "occ_cells": int((grid == 100).sum()),
            "voxels": len(self.vox),
            "agree_with_repo_grid": None if agree is None else round(agree, 4),
            "reference_map_id": self.meta.get("map_id"),
            "shape": [int(self.shape[0]), int(self.shape[1])],
            "out": self.out_dir,
        }
        m = String()
        m.data = json.dumps(stats, ensure_ascii=False)
        self.pub_stats.publish(m)

    # ---------------- 落盘 ----------------
    def save(self, reason="periodic"):
        """落盘。reason 记进 meta：startup / periodic / shutdown 三种。"""
        _msg, grid = self._grid_msg()
        p = 1.0 / (1.0 + np.exp(-self.lo))
        out = np.zeros(self.shape, np.uint8)
        out[p < 0.35] = 1
        out[p > 0.65] = 2
        open(os.path.join(self.out_dir, "slam_2d.bin"), "wb").write(out.tobytes())
        # 建图结果必须能自证"我扫的是哪张图的坐标系"：把参考清单的
        # map_id / 形状一起写进去，评审一眼就能看出框架对不对。
        ref = self.meta.get("known_grid", {}).get("sha256", "")[:16]
        meta = {
            "version": "scan_mapper_2d",
            "save_reason": reason,
            "cell_m": self.cell,
            "origin": [float(self.origin[0]), float(self.origin[1]), 0.0],
            "shape": [self.shape[0], self.shape[1], 1],
            "frame": "map",
            "world": self.meta.get("world"),
            "scene": self.meta.get("scene"),
            "reference_map_id": self.meta.get("map_id"),
            "reference_known_sha256_16": ref,
            "reference_shape": self.meta.get("shape"),
            "ground_band_m": self.meta.get("ground_band_m"),
            "max_range_m": self.args.max_range,
            "beams": self.n_beams,
            "hits": self.n_hits,
            "voxels": len(self.vox),
            "voxel_m": self.args.voxel,
            "free_cells": int((grid == 0).sum()),
            "occ_cells": int((grid == 100).sum()),
            "unknown_cells": int((grid == -1).sum()),
            "agree_with_repo_grid": self._agreement(grid),
        }
        with open(os.path.join(self.out_dir, "slam_2d_meta.json"), "w") as fh:
            json.dump(meta, fh, indent=2, ensure_ascii=False)
        if self.vox:
            keys = np.array(list(self.vox.keys()), dtype=np.float64) * self.args.voxel
            cnt = np.array(list(self.vox.values()), dtype=np.uint16)
            np.save(os.path.join(self.out_dir, "slam_3d.npy"), keys.astype(np.float32))
            np.save(os.path.join(self.out_dir, "slam_3d_count.npy"), cnt)
        self.get_logger().info(
            f"SLAM_SAVE {self.out_dir} beams={self.n_beams} hits={self.n_hits} "
            f"voxels={len(self.vox)}")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--platform", default="b2")
    ap.add_argument("--scan-topic", default="")
    ap.add_argument("--odom-topic", default="")
    ap.add_argument("--points-topic", default="")
    ap.add_argument("--root", default=os.environ.get("CLICK_NAV_ROOT", ""),
                    help="包 share 目录；用来读地图元数据里的参考栅格")
    ap.add_argument("--meta", default="")
    ap.add_argument("--out", default="~/.ros/click_nav_artifacts/slam")
    ap.add_argument("--rate", type=float, default=1.0)
    ap.add_argument("--save-every", type=float, default=30.0,
                    help="落盘周期（秒）；启动与退出各额外强制落盘一次")
    ap.add_argument("--max-range", type=float, default=30.0,
                    help="激光量程上限，默认取雷达规格 30 m（与 go2_description 一致）")
    ap.add_argument("--voxel", type=float, default=0.15,
                    help="3D 体素，与仓库 OctoMap 的 0.15 m 一致")
    args, ros_args = ap.parse_known_args(argv)
    args.scan_topic = args.scan_topic or f"/{args.platform}/scan"
    args.odom_topic = args.odom_topic or f"/{args.platform}/odom"
    args.points_topic = args.points_topic or f"/{args.platform}/points"
    if not args.root:
        args.root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if not args.meta:
        args.meta = os.path.join(args.root, "config", "static_navigation_map_v4.json")

    rclpy.init(args=ros_args)
    node = ScanMapper(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except ExternalShutdownException:
        # SIGINT 时 rclpy 会抛这个而不是 KeyboardInterrupt（Jazzy 行为）。
        # 不接住的话 launch 会记一条 exit code 1 的"process has died"，
        # 而落盘其实已经成功了 —— 日志里留个假故障比崩溃更难查。
        pass
    finally:
        try:
            node.save(reason="shutdown")
        except Exception as exc:                        # noqa: BLE001
            # 以前这里是 except Exception: pass —— 落盘失败会变成"目录在、
            # 文件没有"，只能靠数目录才发现。现在至少留一行日志。
            node.get_logger().error(f"SLAM_SAVE_FAILED {type(exc).__name__}: {exc}")
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
