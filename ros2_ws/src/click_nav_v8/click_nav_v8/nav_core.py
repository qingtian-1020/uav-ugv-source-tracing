#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""nav_core.py -- 静态三维地图契约、A* 规划与速度执行原语（与 ROS 无关）。

来源
    GridMap / plan 的净空与层搜索逻辑移植自 click_navigation 的
    click_nav_core.py（hxsdds/click_navigation），把硬编码的
    ORIGIN=(-52,-40,0) / SHAPE=(346,266,36) / CELL=0.3 改为从地图元数据读取，
    并把"只有 dog/drone 两种平台"的 if 分支改成平台剖面（profile）驱动，
    因此同一份代码可以同时服务 1 只狗和 N 架无人机。

执行层（本项目新增）
    原版的执行层是 Unitree 步态控制器（/control_input）与 PX4 Offboard
    （/fmu/in/*）。本项目两个平台都是 Gazebo 速度接口：
        b2_simple        gz-sim-velocity-control-system   /b2/cmd_vel
        sjtu_quad_px4    MulticopterVelocityControl       /uavN/cmd_vel
    因此这里实现 VelocityFollower：把世界系路径转成速度指令，
    并按平台的坐标系约定（world / body）做一次旋转。
"""
import base64
import hashlib
import json
import math
import time
from pathlib import Path

import numpy as np

from . import grid_math, map_verify


def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))


class GridMap:
    """冻结静态地图：0=unknown, 1=free, 2=occupied；states[i,j,k]=(x,y,z)。

    加载时会跑一遍 map_verify 的契约校验（sha/尺寸/几何指纹/净空证明），
    并把 safety_guard 并进阻塞掩膜。REQUIRE_GUARD=True 表示"没有证明的地图
    一律不许用"——这是本项目对外的硬约束，不做成启动参数。
    """

    REQUIRE_GUARD = True

    def __init__(self, root, profile, metadata=None, known_override=None):
        root = Path(root)
        if metadata is None:
            meta_path = root / "config/static_navigation_map_v8.json"
            metadata = json.loads(meta_path.read_text())
        self.meta = metadata
        self.cell = float(metadata["cell_m"])
        self.origin = np.asarray(metadata["origin"], float)
        self.shape = tuple(int(v) for v in metadata["shape"])
        self.profile = profile

        known_file = root / (known_override or metadata["known_grid"]["file"])
        # 加载即校验。契约检查（known/ground/safety_guard/几何指纹/world）做在
        # GridMap 里而不是各节点里，所以 click_nav_node、gateway、sample_points、
        # plume_viz 任何入口都绕不过；known_override 是调试用的旁路，显式跳过。
        self.preflight = {"ok": True, "issues": [], "info": {}}
        if known_override is None:
            self.preflight = map_verify.verify(root, metadata,
                                               require_guard=self.REQUIRE_GUARD)
            fatal = [i for i in self.preflight["issues"] if i["level"] == "fatal"]
            if fatal:
                raise ValueError("地图契约校验失败：" + "；".join(
                    f"{i['field']}: {i['detail']}" for i in fatal))
            raw = (root / metadata["known_grid"]["file"]).read_bytes()
        else:
            raw = known_file.read_bytes()
            expect = metadata["known_grid"]["sha256"]
            if hashlib.sha256(raw).hexdigest() != expect:
                raise ValueError("known_grid 变化了：地图与世界必须配套，重新生成地图")
        if len(raw) != math.prod(self.shape):
            raise ValueError(f"地图大小不符：{len(raw)} != {math.prod(self.shape)}")
        self.states = np.frombuffer(raw, dtype=np.uint8).reshape(self.shape)
        if not np.isin(self.states, [0, 1, 2]).all():
            raise ValueError("地图状态值非法（只允许 0/1/2）")
        self.map_id = hashlib.sha256(raw).hexdigest()

        self.ground = None
        self.ground_id = None
        gfile = metadata.get("ground_grid", {}).get("file")
        if gfile:
            gpath = root / gfile
            if gpath.exists():
                graw = gpath.read_bytes()
                if len(graw) == self.shape[0] * self.shape[1]:
                    if not np.isin(np.frombuffer(graw, dtype=np.uint8), [0, 1, 2]).all():
                        raise ValueError("地面通行带网格状态值非法")
                    self.ground = np.frombuffer(graw, dtype=np.uint8).reshape(self.shape[:2])
                    self.ground_id = hashlib.sha256(graw).hexdigest()

        self.radius = float(profile["radius"])
        self.physical_radius = float(profile["physical_radius"])
        self.vertical_radius = profile.get("vertical_radius")
        self.ground_mode = bool(profile.get("ground_mode", False))
        # 地面平台只用这一层做规划（默认 z 层 1 = 0.30–0.60 m）。
        # 之前这里是写死的 1，改成属性后 view()/check() 才能用同一个来源。
        self.ground_layer = int(profile.get("ground_layer_index", 1))

        self.blocked = grid_math.inflate(self.states != 1, self.radius, self.cell,
                                         vertical_radius=self.vertical_radius)
        self.physical = grid_math.inflate(self.states != 1, self.physical_radius, self.cell,
                                          vertical_radius=self.vertical_radius)

        if self.ground_mode and self.ground is not None:
            # 地面车辆只用 z 层 1（0.30-0.60 m），其余层封死，
            # 这样同一个 A* 代码不变，狗永远不会"飞"。
            self.blocked[:] = True
            self.physical[:] = True
            for mask, radius in ((self.blocked, self.radius),
                                 (self.physical, self.physical_radius)):
                flat = grid_math.inflate((self.ground != 1)[:, :, None], radius, self.cell,
                                         vertical_radius=0)[:, :, 0]
                mask[:, :, self.ground_layer] = flat
        elif not self.ground_mode:
            # 空中平台：禁止贴地与贴顶。切片索引由 profile 给出。
            lo = int(profile.get("z_floor_index", 4))
            hi = int(profile.get("z_ceiling_index", 32))
            self.blocked[:, :, :lo] = True
            self.blocked[:, :, hi:] = True

        # ---- 净空证明并入阻塞掩膜 ----
        # safety_guard 里的格子是"有具体反例（某点净空 < 物理半径）"或
        # "细分到 depth 仍然证不出来"。形态学膨胀是近似，这条是证明，
        # 因此 guard 不与 inflation 取交，直接并进 blocked/physical。
        self.guard_cells = 0
        self.guard_id = None
        if known_override is None:
            self._apply_guard(root, metadata)

    def _apply_guard(self, root, metadata):
        guard = map_verify.load_guard(root, metadata)
        if guard is None:
            return
        self.guard_id = metadata.get("safety_guard", {}).get("sha256")
        if self.ground_mode:
            g = guard.get("dog")
            if g is None:
                raise ValueError("地图没有 dog 证明（safety_guard 缺 dog 键）")
            g = np.asarray(g, bool)
            if g.shape != self.shape[:2]:
                raise ValueError(f"dog 证明形状 {g.shape} != {(self.shape[0], self.shape[1])}")
            layer = self.ground_layer
            self.blocked[:, :, layer] |= g
            self.physical[:, :, layer] |= g
            self.guard_cells = int(g.sum())
        else:
            g = guard.get("drone")
            if g is None:
                raise ValueError("地图没有 drone 证明（safety_guard 缺 drone 键）")
            g = np.asarray(g, bool)
            if g.shape != self.shape:
                raise ValueError(f"drone 证明形状 {g.shape} != {self.shape}")
            self.blocked |= g
            self.physical |= g
            self.guard_cells = int(g.sum())

    # ---------- 查询 ----------
    def index(self, point):
        return tuple(np.floor((np.asarray(point, float) - self.origin) / self.cell).astype(int))

    def valid_index(self, i):
        return all(0 <= j < n for j, n in zip(i, self.shape))

    def safe(self, point, physical=False):
        i = self.index(point)
        return bool(self.valid_index(i) and not (self.physical if physical else self.blocked)[i])

    def check(self, point, label):
        if len(point) != 3 or not all(math.isfinite(v) for v in point):
            raise ValueError(f"{label}: 坐标非法")
        i = self.index(point)
        if not self.valid_index(i):
            raise ValueError(f"{label}: 在地图外")
        state = (self.ground[i[:2]]
                 if (self.ground is not None and i[2] == self.ground_layer) else self.states[i])
        if state != 1:
            raise ValueError(f"{label}: {'未知区域' if state == 0 else '被占用'}")
        if self.blocked[i]:
            raise ValueError(f"{label}: 净空不足")
        return i

    def check_segments(self, points, physical=False):
        mask = self.physical if physical else self.blocked
        for a, b in zip(points[:-1], points[1:]):
            if not grid_math.grid_line_free(self.index(a), self.index(b), mask):
                raise ValueError("航段离开已知自由空间")

    def line_free(self, a, b, blocked=None):
        return grid_math.grid_line_free(self.index(a), self.index(b),
                                        self.blocked if blocked is None else blocked)

    def check_takeoff_column(self, xy, z0=0.30, z1=1.70, radius=None):
        """起飞/降落柱体检查。

        空中平台的 blocked 在 z<1.2 恒为 True（飞行走廊限制），所以垂直
        起降段不能用 blocked 判，只能看原始地图是不是全自由。
        不做这一步的话，起飞点上方的雨棚、管廊会被直接穿过。
        """
        r = float(radius if radius is not None else self.physical_radius)
        lo = self.index([xy[0] - r, xy[1] - r, z0])
        hi = self.index([xy[0] + r, xy[1] + r, z1])
        if not self.valid_index(lo) or not self.valid_index(hi):
            raise ValueError("起降柱体超出地图")
        area = self.states[lo[0]:hi[0] + 1, lo[1]:hi[1] + 1, lo[2]:hi[2] + 1]
        if np.any(area != 1):
            raise ValueError("起降通道被障碍物挡住（上方有雨棚/管廊或下方不是空地）")
        return True

    # ---------- 显示切片 ----------
    def view(self, z):
        k = int(self.index([0, 0, z])[2])
        if not 0 <= k < self.shape[2]:
            raise ValueError("高度超出地图")
        raw = self.states[:, :, k]
        # 地面平台在规划层用 ground 网格判定（check() 就是这么做的），
        # 显示也必须用同一份数据，否则"能点的格子"和"真能去的格子"不一致。
        base = raw
        if self.ground_mode and self.ground is not None and k == self.ground_layer:
            base = self.ground
        # 0=unknown 1=free 2=occupied 3=净空不足（机体/跟踪余量） 4=其他高度阻挡
        cells = np.zeros(raw.shape, np.uint8)
        cells[base == 1] = 1
        cells[base == 2] = 2
        if self.ground_mode:
            # 狗只在 ground_layer 规划，blocked 在其余层恒为 True，直接用
            # blocked[:, :, k] 会把整片刷成橙色；所以固定用规划层的掩膜。
            mask = self.blocked[:, :, self.ground_layer]
            cells[(base == 1) & mask] = 3
            kh = min(self.ground_layer + 1, self.shape[2] - 1)
            above = self.states[:, :, kh]
            cells[(base == 1) & ~mask & (above != 1)] = 4
        else:
            blocked_here = self.blocked[:, :, k]
            cells[(raw == 1) & blocked_here] = 3
            above = self.states[:, :, min(k + 1, self.shape[2] - 1)]
            cells[(raw == 1) & (above != 1)] = 4
        return {
            "map_id": self.map_id,
            "frame": "map",
            "cell": self.cell,
            "origin": self.origin.tolist(),
            "width": self.shape[0],
            "height": self.shape[1],
            "slice_index": k,
            "slice_bounds": [round(k * self.cell, 3), round((k + 1) * self.cell, 3)],
            "slice_center": round((k + 0.5) * self.cell, 3),
            "z": z,
            "planning_radius": self.radius,
            "physical_radius": self.physical_radius,
            "ground_mode": self.ground_mode,
            "cells_b64": base64.b64encode(cells.T.tobytes()).decode(),
            "legend": {"0": "未知（禁止进入）", "1": "已知自由",
                       "2": "被占用", "3": "净空不足（不可作目标）",
                       "4": "上方/下方有障碍（不可作目标）"},
        }

    # ---------- 规划 ----------
    def plan(self, start, target, cancel=None, timeout=25.0, obstacles=(),
             escape_start=False):
        deadline = time.monotonic() + timeout
        stop = lambda: time.monotonic() > deadline or (
            cancel is not None and cancel.is_set())
        si, gi = self.check(start, "起点"), self.check(target, "目标")
        blocked = self.blocked
        if obstacles:
            blocked = blocked.copy()
            for centre, radius in obstacles:
                lo = np.maximum(0, np.floor((np.asarray(centre) - radius - self.origin)
                                            / self.cell).astype(int) - 1)
                hi = np.minimum(self.shape, np.ceil((np.asarray(centre) + radius - self.origin)
                                                    / self.cell).astype(int) + 1)
                if np.any(hi <= lo):
                    continue
                coords = np.ogrid[tuple(slice(int(a), int(b)) for a, b in zip(lo, hi))]
                mask = sum((self.origin[i] + (coords[i] + .5) * self.cell - centre[i]) ** 2
                           for i in range(3)) <= (radius + self.cell * math.sqrt(3) / 2) ** 2
                region = tuple(slice(int(a), int(b)) for a, b in zip(lo, hi))
                blocked[region] |= mask
            if blocked[si]:
                if not escape_start:
                    raise ValueError("起点离其他平台太近")
                # 运行期绕行重规划：自己已经站在对方的安全泡里（对方后来飞到了
                # 旁边），这时严格按半径判会把起点封死，A* 永远搜不出路。
                # 只放开起点周围一格（0.3 m），路径其余部分仍受完整半径约束。
                near = tuple(slice(max(0, si[i] - 1), min(self.shape[i], si[i] + 2))
                             for i in range(3))
                blocked[near] = self.blocked[near]
            if blocked[gi]:
                raise ValueError("目标离其他平台太近")
        if stop():
            raise ValueError("规划被取消或超时")
        if grid_math.grid_line_free(si, gi, blocked):
            return [list(start), list(target)]

        if not self.ground_mode:
            # 先试"抬升-平飞-下降"三段直线，再退回分层 A*。
            lo = int(self.profile.get("z_floor_index", 4))
            hi = int(self.profile.get("z_ceiling_index", 32))
            levels = sorted(range(lo, hi),
                            key=lambda k: abs((k + .5) * self.cell - start[2])
                            + abs((k + .5) * self.cell - target[2]))
            columns, candidates = [], []
            for k in levels:
                if stop():
                    raise ValueError("规划被取消或超时")
                z = (k + .5) * self.cell
                a = [start[0], start[1], z]
                b = [target[0], target[1], z]
                if not self.line_free(start, a, blocked) or not self.line_free(b, target, blocked):
                    continue
                columns.append((k, a, b))
                if self.line_free(a, b, blocked):
                    candidates.append([list(start), a, b, list(target)])
            if candidates:
                route = min(candidates, key=lambda p: sum(
                    math.dist(u, v) for u, v in zip(p[:-1], p[1:])))
                return self._shorten(route, blocked, stop)
            for k, a, b in columns[:4]:
                indices, reason = grid_math.astar(blocked[:, :, k:k + 1],
                                                  (si[0], si[1], 0), (gi[0], gi[1], 0),
                                                  ground=True, should_stop=stop)
                if indices is None:
                    continue
                indices = grid_math.simplify_grid_path(indices, blocked[:, :, k:k + 1],
                                                       should_stop=stop)
                points = ([list(start), a]
                          + [[self.origin[0] + (i + .5) * self.cell,
                              self.origin[1] + (j + .5) * self.cell,
                              (k + .5) * self.cell] for i, j, _ in indices]
                          + [b, list(target)])
                if all(self.line_free(u, v, blocked) for u, v in zip(points[:-1], points[1:])):
                    return self._shorten(points, blocked, stop)

        indices, reason = grid_math.astar(blocked, si, gi,
                                          ground=self.ground_mode, should_stop=stop)
        if indices is None:
            raise ValueError(str(reason))
        if stop():
            raise ValueError("规划被取消或超时")
        indices = grid_math.simplify_grid_path(indices, blocked, should_stop=stop)
        path = [(self.origin + (np.asarray(i) + .5) * self.cell).tolist() for i in indices]
        path = [list(start)] + path + [list(target)]
        # 起终点附近的体素中心不是真正的拐角，10 cm 量化抖动会制造无谓的
        # 转向/倒车脉冲；只在整段连线通过净空检查时才删掉。
        if len(path) > 2 and math.dist(path[0], path[1]) < .45 and self.line_free(
                path[0], path[2], blocked):
            del path[1]
        if len(path) > 2 and math.dist(path[-1], path[-2]) < .45 and self.line_free(
                path[-3], path[-1], blocked):
            del path[-2]
        self.check_segments(path)
        for a, b in zip(path[:-1], path[1:]):
            if not self.line_free(a, b, blocked):
                raise ValueError("航段穿过其他平台的净空区")
        if stop():
            raise ValueError("规划被取消或超时")
        return path

    def _shorten(self, points, blocked, stop):
        result = [list(points[0])]
        i = 0
        while i < len(points) - 1:
            if stop():
                raise ValueError("规划被取消或超时")
            j = len(points) - 1
            while j > i + 1 and not self.line_free(points[i], points[j], blocked):
                j -= 1
            if math.dist(result[-1], points[j]) > 1e-9:
                result.append(list(points[j]))
            i = j
        self.check_segments(result)
        return result


def target_coordinates(data, profile):
    """把网页/话题传来的目标规整为 [x, y, z]，并做平台高度约束。"""
    ground_mode = bool(profile.get("ground_mode", False))
    z = profile.get("planning_height", .5) if ground_mode else float(data.get("z", 6.0))
    target = [float(data["x"]), float(data["y"]), float(z)]
    if not all(math.isfinite(v) for v in target):
        raise ValueError("坐标非法")
    if not ground_mode:
        lo, hi = profile.get("goal_z_range", [1.2, 9.3])
        if not lo <= target[2] <= hi:
            raise ValueError(f"目标高度必须在 {lo}-{hi} m 之间（降落不是导航目标）")
    return target


class VelocityFollower:
    """【已停用，仅保留给旧脚本】纯 pursuit 速度跟随器。

    狗和无人机现在都走 motion.py（上游 DogMotion / FlightFollower）。
    这个类的问题是"边跑边连续转向"，狗在 0.6 m/s 时会因为离心侧倾翻车；
    留着只是为了不让旧调用方 import 失败，新代码不要再接进来。
    """

    def __init__(self, path, speed, dims=2, vertical_speed=0.4,
                 advance_tol=0.45, final_tol=0.35, slow_radius=1.2):
        self.points = [list(map(float, p)) for p in path]
        if not self.points:
            raise ValueError("路径为空")
        self.speed = float(speed)
        self.vertical_speed = float(vertical_speed)
        self.dims = dims
        self.advance_tol = advance_tol
        self.final_tol = final_tol
        self.slow_radius = slow_radius
        self.i = 1 if len(self.points) > 1 else 0
        self.done = False
        self.arrived = False
        self.settle_frames = 0

    def current_goal(self):
        return self.points[min(self.i, len(self.points) - 1)]

    def tick(self, pose, dt):
        """返回 (vx_world, vy_world, vz_world, done)。"""
        if self.done:
            return 0.0, 0.0, 0.0, True
        x, y = pose[0], pose[1]
        z = pose[2] if len(pose) > 2 else self.points[-1][2]
        dt = max(1e-3, min(float(dt), 0.2))

        # 推进到下一个还没走到的路径点
        while self.i < len(self.points) - 1:
            gx, gy, gz = self.points[self.i]
            d = math.hypot(gx - x, gy - y)
            if self.dims == 3:
                d = max(d, abs(gz - z))
            if d > max(self.advance_tol, self.speed * dt * 3):
                break
            self.i += 1

        gx, gy, gz = self.points[min(self.i, len(self.points) - 1)]
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)
        dz = (gz - z) if self.dims == 3 else 0.0
        final = self.i >= len(self.points) - 1

        if final and dist < self.final_tol and abs(dz) < 0.25:
            self.settle_frames += 1
            if self.settle_frames >= 3:
                self.done = self.arrived = True
                return 0.0, 0.0, 0.0, True

        if dist < 1e-6:
            return 0.0, 0.0, 0.0, False

        # 限速：远处全速，接近目标线性收敛
        v = self.speed
        if final:
            v = min(v, max(0.08, self.speed * dist / max(self.slow_radius, 1e-3)))
        vx, vy = dx / dist * v, dy / dist * v
        vz = 0.0
        if self.dims == 3 and abs(dz) > 1e-3:
            vz = math.copysign(min(self.vertical_speed, abs(dz) * 1.2), dz)
        return vx, vy, vz, False


def body_frame(vx, vy, yaw):
    """世界系水平速度 -> 机体系。MulticopterVelocityControl 吃机体系水平。"""
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vx + s * vy, -s * vx + c * vy
