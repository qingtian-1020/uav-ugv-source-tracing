#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""fleet.py -- 多平台航路预约（上游 hxsdds/click_navigation 的移植）

为什么需要这一层
----------------
三台平台是**三个独立进程**（各自一个 HTTP 服务），彼此只能看到对方的实时位姿。
原来的做法是"规划时把对方当前位置当障碍 + 运行中离得太近就停"，这有两个洞：
  1. 对方在你规划之后飞到你的航路上，你的路径就过期了（实测 uav2 直接停在
     uav1 旁边，等到 60 s 超时）；
  2. 只有瞬时距离判据，没有"谁的航路先占、谁该让"的仲裁。

上游 `src/uav_dog_nav2/scripts/fleet_coordination.py` 用一份**同机共享的预约
账本**（JSON + flock）解决：每个平台执行前把自己的航路登记进去（`register`），
只有不冲突时才被放行（`admit`），跑完/取消要 `finish` 释放。冲突判定用
**线段间距**而不是采样点距离，所以"两条航路在中间某处交叉"也能抓到。

本文件与上游的对应关系
----------------------
照抄：`body_radius` / `reserved_separation` / `segment_distance`（含内部最近点）/
      `corridors_conflict` / `Reservations._apply` 的 flock + 原子替换 /
      `register → admit → replace → finish` / FIFO 批 400 ms / QUEUE_LIMIT_S。
按本工程调整（逐条写明，别当成等价）：
1. **竖直门限 `VERTICAL_PASS_M = 1.2`**。上游把两条航路的间距当成纯三维距离，
   而本工程的无人机巡航高度是 6 m、狗贴地 0.04 m，两者垂直差 5.96 m 却会被
   "0.35+0.65+0.70=1.70 m" 判成冲突的只有 1.56 m 那一档（机低飞时）。加了
   竖直门限后，"上下错开 1.2 m 以上"直接算不冲突 —— 与 `clearance_ok()` 里
   `dz > 1.2` 放行的规则一致，不是新发明的宽松。
2. **已过航段裁剪 `passed_prefix()`**。上游 `FlightReservation.passed_prefix()`
   会把"已经飞过的航段"从预约里裁掉（RELEASE_TAIL_M=1.2），否则一架到达
   终点的飞机仍然占着整条航路，别人永远进不来。这里按投影弧长裁。
3. **`parked` 名单**用位姿话题实时得到（节点的 `self.others`），不额外起状态广播。
4. 账本里多存 `pid`：进程被 kill 时下一次 `_apply` 会清掉死进程的条目，
   否则一次崩溃就永久占住航路。
5. **不做 `fleet_state.py` 的完整 `timed_gap`，改做 ETA 简化版**（见下方
   `eta_meet()`）。上游要双方广播 `[t,x,y,z]` 采样轨迹 + 统一时钟；这里只
   广播"剩余航路 + 标称速度"，用"沿航路的剩余路程 / 速度"当 ETA。
   判据等价（时刻差 < 通过一个身位所需时间），代价小一个数量级。
   作用方向只放行、不新增阻塞 —— 见 `eta_meet` 上方的说明。
   运行期另有"瞬时间距 + 绕行重规划"兜底，见 `click_nav_node._replan_around()`。
"""

import json
import math
import os
import time
from pathlib import Path

ADMISSION_BATCH_NS = 400_000_000     # 0.4 s：同批到达的请求按 FIFO 仲裁
QUEUE_LIMIT_S = 240.0                # 排队上限（上游同值）
STALE_PID_GRACE_S = 5.0
VERTICAL_PASS_M = 1.2                # 竖直错开超过此值即视为不冲突
RELEASE_TAIL_M = 1.2                 # 已过航段再保留 1.2 m
TRACKING_LIMIT_M = 0.31              # 投影距离超过它 = 还没真正上航线


def body_radius(platform_kind):
    """上游常量：狗 0.35 m、无人机 0.65 m（机身半径，不含安全余量）。"""
    return 0.35 if platform_kind == "dog" else 0.65


def reserved_separation(kind_a, kind_b):
    """两条航路之间的最小间距（上游同式：两个机身半径 + 0.70 m）。"""
    return body_radius(kind_a) + body_radius(kind_b) + 0.70


def _segments(path):
    if len(path) < 2:
        return [(path[0], path[0])] if path else []
    return list(zip(path, path[1:]))


def _point_segment(p, a, b):
    ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
    length2 = ux * ux + uy * uy + uz * uz
    if length2 < 1e-12:
        return math.dist(p, a)
    t = ((p[0] - a[0]) * ux + (p[1] - a[1]) * uy + (p[2] - a[2]) * uz) / length2
    t = max(0.0, min(1.0, t))
    return math.dist(p, (a[0] + t * ux, a[1] + t * uy, a[2] + t * uz))


def segment_distance(p1, p2, p3, p4):
    """两条线段的最短距离：端点投影 + 内部最近点（只取端点不够）。"""
    gap = min(_point_segment(p1, p3, p4), _point_segment(p2, p3, p4),
              _point_segment(p3, p1, p2), _point_segment(p4, p1, p2))
    u = [b - a for a, b in zip(p1, p2)]
    v = [d - c for c, d in zip(p3, p4)]
    w = [a - c for a, c in zip(p1, p3)]
    uu = sum(x * x for x in u)
    uv = sum(a * b for a, b in zip(u, v))
    vv = sum(x * x for x in v)
    uw = sum(a * b for a, b in zip(u, w))
    vw = sum(a * b for a, b in zip(v, w))
    det = uu * vv - uv * uv
    if det > 1e-12:
        s = (uv * vw - vv * uw) / det
        t = (uu * vw - uv * uw) / det
        if 0.0 <= s <= 1.0 and 0.0 <= t <= 1.0:
            closest = [a + s * b - t * c for a, b, c in zip(w, u, v)]
            gap = min(gap, math.sqrt(sum(x * x for x in closest)))
    return gap


def _vertical_gap(p, q, r, s):
    """两条线段的 z 区间间距（<=0 表示竖直方向有重叠）。"""
    return max(0.0, min(p[2], q[2]) - max(r[2], s[2]),
               min(r[2], s[2]) - max(p[2], q[2]))


def corridors_conflict(first, second, clearance):
    """两条折线航路是否进入 clearance 以内。先看包围盒，便宜地排除大多数。

    竖直方向错开超过 VERTICAL_PASS_M 的线段对直接跳过（见文件头差异 1）。
    """
    a = [list(p[:3]) for p in first]
    b = [list(p[:3]) for p in second]
    if not a or not b:
        return False
    axis_gaps = [max(min(x[i] for x in a) - max(y[i] for y in b),
                     min(y[i] for y in b) - max(x[i] for x in a)) for i in range(3)]
    if math.sqrt(sum(max(0.0, g) ** 2 for g in axis_gaps)) >= clearance:
        return False
    for p, q in _segments(a):
        for r, s in _segments(b):
            if _vertical_gap(p, q, r, s) > VERTICAL_PASS_M:
                continue
            if segment_distance(p, q, r, s) < clearance:
                return True
    return False


def passed_prefix(route, pose, planar=False):
    """裁掉"已经走过"的航段，只保留身前 RELEASE_TAIL_M 之后的部分。

    不裁的话，一架已经到达终点的飞机仍然占着整条航路，另一架想穿过它的
    起点区域就永远排不上队（上游 FlightReservation.passed_prefix 同理）。
    投影距离超过 TRACKING_LIMIT_M 说明还没真正上航线（刚起飞/刚被绕行），
    此时整条保留。

    `planar=True` 只比 xy：狗贴地跑，位姿 z≈0.33 而航线 z=0.5，三维距离
    恒为 0.17，看着不大，但只要航线换层（0.5 → 1.5）就会瞬间爆到 1.0 以上，
    于是"一条也不释放"。狗的航路本来就是二维的，按 xy 判才是对的。
    无人机必须用三维：不同高度的航段不能混为一谈。
    """
    route = [list(p[:3]) for p in route or []]
    if len(route) <= 1 or pose is None:
        return route
    original = [list(p) for p in route]        # 账本要存三维真值，planar 只用于投影
    if planar:
        route = [[p[0], p[1], 0.0] for p in route]
    pos = [float(pose[0]), float(pose[1]), 0.0 if planar else float(pose[2])]
    accum = [0.0]
    for a, b in zip(route[:-1], route[1:]):
        accum.append(accum[-1] + math.dist(a, b))
    best_s, best_d = 0.0, float("inf")
    for i, (a, b) in enumerate(zip(route[:-1], route[1:])):
        u = [y - x for x, y in zip(a, b)]
        length2 = sum(x * x for x in u)
        if length2 < 1e-12:
            t = 0.0
            proj = list(a)
        else:
            t = max(0.0, min(1.0, sum((p - x) * y for p, x, y in zip(pos, a, u)) / length2))
            proj = [x + t * y for x, y in zip(a, u)]
        d = math.dist(pos, proj)
        if d < best_d:
            best_d, best_s = d, accum[i] + t * math.sqrt(length2)
    if best_d > TRACKING_LIMIT_M:
        return original
    keep = best_s - RELEASE_TAIL_M
    if keep <= 0.0:
        return original
    idx = [i for i in range(len(route)) if accum[i] >= keep]
    return [original[i] for i in idx] or [original[-1]]


# ---------------------------------------------------------------------------
# ETA 判据 —— 上游 timed_gap 的简化版
# ---------------------------------------------------------------------------
# 上游 timed_gap 要双方广播 [t,x,y,z] 采样轨迹，再在重叠时间窗里逐段算相对
# 距离。代价是：要统一时钟、要一条**可信的未来轨迹**（狗是 stop-turn-drive
# 相位机，未来几秒可能还在原地转，这个假设对它并不成立）。
#
# 这里只保留它最核心的那一步 —— **两机会不会同一时刻到达交会点**。
# 用一个更省的量替代整条时间序列：沿航路到交会点的剩余路程 / 标称速度 = ETA。
# 判据仍是"到达时刻差 < 通过一个身位所需时间"，与上游
# `body_radius(a) + body_radius(b) + .22` 同源。
#
# 作用方向刻意限制为**只放行、不新增阻塞**：
#   空间相交 + ETA 接近 → 仍然挡（等价于上游 hold）
#   空间相交 + ETA 错开 → 放行（上游本来就会错开通过，我们也应该）
# 最坏情况退回原来的行为，不会引入新的死锁源。

def _polyline_arc(route):
    """折线各顶点的累计弧长。"""
    accum = [0.0]
    for a, b in zip(route[:-1], route[1:]):
        accum.append(accum[-1] + math.dist(a[:3], b[:3]))
    return accum


def _segment_closest(p1, p2, p3, p4):
    """两线段最近点对：返回 (距离, 第一段参数 s, 第二段参数 t)。

    `segment_distance` 只给距离，算 ETA 还要知道**最近点落在段内的哪个位置**
    （弧长 = accum + s * 段长），所以单列一个。内部相交有闭式解，退化/越界
    时退到四条边界的投影里取最小。
    """
    u = [b - a for a, b in zip(p1, p2)]
    v = [d - c for c, d in zip(p3, p4)]
    w = [a - c for a, c in zip(p1, p3)]
    uu = sum(x * x for x in u)
    uv = sum(a * b for a, b in zip(u, v))
    vv = sum(x * x for x in v)
    uw = sum(a * b for a, b in zip(u, w))
    vw = sum(a * b for a, b in zip(v, w))
    det = uu * vv - uv * uv
    if det > 1e-12:
        s = (uv * vw - vv * uw) / det
        t = (uu * vw - uv * uw) / det
        if 0.0 <= s <= 1.0 and 0.0 <= t <= 1.0:
            diff = [a + s * b - t * c for a, b, c in zip(w, u, v)]
            return math.sqrt(sum(x * x for x in diff)), s, t

    def gap_at(s, t):
        pa = [a + s * b for a, b in zip(p1, u)]
        pb = [c + t * d for c, d in zip(p3, v)]
        return math.dist(pa, pb)

    best = (float("inf"), 0.0, 0.0)
    for s in (0.0, 1.0):
        base = [a + s * b for a, b in zip(p1, u)]
        t = (sum((x - y) * z for x, y, z in zip(base, p3, v)) / vv) if vv > 1e-12 else 0.0
        t = max(0.0, min(1.0, t))
        d = gap_at(s, t)
        if d < best[0]:
            best = (d, s, t)
    for t in (0.0, 1.0):
        base = [c + t * d for c, d in zip(p3, v)]
        s = (sum((x - y) * z for x, y, z in zip(base, p1, u)) / uu) if uu > 1e-12 else 0.0
        s = max(0.0, min(1.0, s))
        d = gap_at(s, t)
        if d < best[0]:
            best = (d, s, t)
    return best


def route_length(route):
    """折线总长（米）。给网页显示"对方还剩多远"用。"""
    pts = [list(p[:3]) for p in (route or [])]
    return 0.0 if len(pts) < 2 else _polyline_arc(pts)[-1]


def eta_meet(route_a, speed_a, route_b, speed_b, kind_a, kind_b, margin=0.22):
    """空间相交时，判断两机会不会"同一时刻"到达交会点。

    返回 (verdict, detail)，verdict 三态：
      "clear" —— 两条航路根本没进 clearance
      "miss"  —— 空间相交，但到达时刻差得够远，可以错开通过
      "meet"  —— 空间相交且会同时到达，必须让

    detail 里的 eta 是"沿自己航路到交会点还剩多少秒"，网页与日志都用它。
    """
    a = [list(p[:3]) for p in (route_a or [])]
    b = [list(p[:3]) for p in (route_b or [])]
    if len(a) < 2 or len(b) < 2:
        return "clear", {}
    clearance = reserved_separation(kind_a, kind_b)
    if not corridors_conflict(a, b, clearance):
        return "clear", {}

    accum_a = _polyline_arc(a)
    accum_b = _polyline_arc(b)
    best = (float("inf"), 0.0, 0.0)      # (间距, A 的弧长, B 的弧长)
    # 必须用**线段对的最近点**而不是顶点投影：A* 的航段可能很长，交叉点落在
    # 段内部时，顶点投影会给出"距离 2 m、ETA 差 3 s"这种假数据（实测踩过：
    # 两机明明同时到，被判成 miss）。弧长 = 段起点弧长 + s * 段长。
    for i, (p, q) in enumerate(zip(a[:-1], a[1:])):
        len_a = math.dist(p, q)
        for j, (r, s) in enumerate(zip(b[:-1], b[1:])):
            if _vertical_gap(p, q, r, s) > VERTICAL_PASS_M:
                continue
            d, sa, sb = _segment_closest(p, q, r, s)
            if d < best[0]:
                best = (d, accum_a[i] + sa * len_a,
                        accum_b[j] + sb * math.dist(r, s))

    if best[0] > clearance:
        # 顶点采样没抓到线段内部的最近点，但 corridors_conflict 已经判冲突：
        # 定位不到交会点就保守当"会撞"，不能因为算不出来就放行。
        return "meet", {"gap_m": None, "why": "交点落在线段内部"}

    gap, s_a, s_b = best
    va = max(float(speed_a or 0.0), 0.05)
    vb = max(float(speed_b or 0.0), 0.05)
    eta_a, eta_b = s_a / va, s_b / vb
    # 窗口 = 通过一个身位所需的时间。用的是两者中较慢的那个速度。
    window = (body_radius(kind_a) + body_radius(kind_b) + margin) / min(va, vb)
    detail = {"gap_m": round(gap, 2), "eta_a_s": round(eta_a, 1),
              "eta_b_s": round(eta_b, 1), "window_s": round(window, 1)}
    return ("miss" if abs(eta_a - eta_b) >= window else "meet"), detail


def _pid_alive(pid):
    if not pid:
        return False
    try:
        os.kill(int(pid), 0)
    except (OSError, ValueError):
        return False
    return True


class ReservationBusy(ValueError):
    """账本被别的进程短暂占用。"""


class Reservations:
    """同机共享的航路账本。所有写操作都在 flock 保护下读-改-写。"""

    def __init__(self, path, robot, session, kind, kinds=None, speed=0.6):
        self.path = Path(path)
        self.mutex = self.path.with_suffix(".lock")
        self.robot = robot
        self.session = session
        self.kind = kind
        self.kinds = dict(kinds or {})
        self.speed = max(float(speed or 0.6), 0.05)    # 本机标称速度，算 ETA 用
        self.path.parent.mkdir(parents=True, exist_ok=True)

    def _kind_of(self, robot):
        return self.kinds.get(robot, "dog" if robot == "b2" else "drone")

    def _eta_clear_by_time(self, route, entry, robot, intents):
        """空间撞了，但时间错开 —— 放行（`timed_gap` 的简化版）。

        拿不到对方的意图包就直接返回 False：保守地仍然当冲突，退回原来的
        "空间相交就排队"行为。绝不因为缺数据就放行。
        """
        if not intents:
            return False
        packet = intents.get(robot)
        if not packet or not packet.get("route"):
            return False
        verdict, _ = eta_meet(
            route, self.speed,
            packet["route"], packet.get("speed") or 0.6,
            self.kind, packet.get("kind") or entry.get("kind") or "drone")
        return verdict == "miss"

    # ---------- 账本读写 ----------
    def _apply(self, operation):
        import fcntl

        with self.mutex.open("a") as lock:
            deadline = time.monotonic() + 0.12
            while True:
                try:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    break
                except BlockingIOError as exc:
                    if time.monotonic() >= deadline:
                        raise ReservationBusy("航路账本忙，稍后重试") from exc
                    time.sleep(0.005)
            entries = json.loads(self.path.read_text()) if self.path.exists() else {}
            for robot in list(entries):
                entry = entries[robot]
                if (not _pid_alive(entry.get("pid"))
                        and time.monotonic() - entry.get("created_s", 0) > STALE_PID_GRACE_S):
                    entries.pop(robot, None)
            result, changed = operation(entries)
            if changed:
                temporary = self.path.with_suffix(".new")
                temporary.write_text(json.dumps(entries, allow_nan=False), encoding="utf-8")
                os.replace(temporary, self.path)
            return result

    def _mine(self, entries, task):
        entry = entries.get(self.robot)
        if entry is None or entry["session"] != self.session or entry["task"] != task:
            raise ValueError("航路预约不属于本任务")
        return entry

    def _trimmed(self, entry, positions):
        """对方条目 → 已裁掉已过航段的剩余航路。"""
        pose = positions.get(entry.get("robot")) if isinstance(positions, dict) else None
        return passed_prefix(entry.get("route") or [], pose)

    # ---------- 生命周期 ----------
    def register(self, task, route, takeoff=False):
        created = time.monotonic_ns()

        def op(entries):
            entries.pop(self.robot, None)
            entries[self.robot] = {"session": self.session, "task": task, "robot": self.robot,
                                   "route": [list(p[:3]) for p in route],
                                   "takeoff": bool(takeoff), "created": created,
                                   "created_s": time.monotonic(), "pid": os.getpid(),
                                   "kind": self.kind, "state": "queued"}
            return None, True

        self._apply(op)

    @staticmethod
    def _priority(entry, robot):
        """上游的 FIFO 批顺序：同批内先起飞优先、狗优先、再按创建时刻。"""
        return (entry.get("created", 0) // ADMISSION_BATCH_NS,
                0 if entry.get("takeoff") else 1,
                0 if entry.get("kind") == "dog" else 1,
                entry.get("created", 0),
                robot)

    def _blockers(self, entries, route, positions, intents=None, bypassed=None):
        """返回 (占着航路的、被我挡在身前的排队者、停在我的航路上的)。

        第一类：别人已经 active/blocked 的剩余航路与我的相交 —— 必须让。
                **但**如果 ETA 错开（不会同时到交会点），就放行 —— 这是
                上游 timed_gap 的作用，只是用了更省的 ETA 近似。
                `bypassed` 传进来一个 list 时，被 ETA 豁免的 robot 会追加进去，
                用来给网页/trace 留证据（不然"没排队"到底是 ETA 起效还是本来
                就不冲突，事后分不出来）。
        第二类：别人还在 queued，但优先级比我高且与我的航路相交 —— FIFO。
        第三类：别人的当前位置就压在我的航路上（停着不动）—— 必须绕。
        """
        clearance = lambda other: reserved_separation(
            self.kind, other.get("kind", "drone"))

        route_hit = set()
        ahead = set()
        mine = self._priority(entries[self.robot], self.robot)
        for robot, entry in entries.items():
            if robot == self.robot:
                continue
            peer_route = self._trimmed(entry, positions)
            if not peer_route:
                continue
            gap = clearance(entry)
            if not corridors_conflict(route, peer_route, gap):
                continue
            if entry.get("state") in ("active", "blocked"):
                if self._eta_clear_by_time(route, entry, robot, intents):
                    if bypassed is not None:
                        bypassed.append(robot)
                else:
                    route_hit.add(robot)
            elif self._priority(entry, robot) < mine:
                ahead.add(robot)

        parked = set()
        for robot, position in (positions or {}).items():
            if robot == self.robot:
                continue
            if entries.get(robot, {}).get("state") == "active":
                continue          # 它在动，由航路冲突判定负责
            gap = (body_radius(self.kind)
                   + body_radius(self._kind_of(robot)) + 0.25)
            if corridors_conflict(route, [list(position[:3])], gap):
                parked.add(robot)
        return route_hit, ahead, parked

    def admit(self, task, positions, intents=None):
        """尝试放行。返回 (是否放行, 阻挡者列表, 其中是否有"停着不动"的)。

        ETA 豁免了哪些占路者，写进 `self.last_bypassed`（调用方据此留证据）。
        """
        self.last_bypassed = []

        def op(entries):
            mine = self._mine(entries, task)
            if mine["state"] == "active":
                return (True, [], False), False
            route_hit, ahead, parked = self._blockers(
                entries, mine["route"], positions, intents, self.last_bypassed)
            blockers = sorted(route_hit | ahead | parked)
            if blockers:
                return (False, blockers, bool(parked)), False
            mine["state"] = "active"
            return (True, [], False), True

        return self._apply(op)

    def replace(self, task, route, positions=None, intents=None):
        """换航路（绕行重规划后）。与别人的 active 航路冲突就不换。"""
        route = [list(p[:3]) for p in route]

        def op(entries):
            mine = self._mine(entries, task)
            hit = {r for r in self._blockers(entries, route, positions, intents)[0]}
            if hit:
                return sorted(hit), False
            mine["route"] = route
            return [], True

        return self._apply(op)

    def finish(self, task, confirmed=True):
        """释放航路：**一律删除条目**。

        上游 `finish(task, confirmed)` 在 confirmed=False 时把条目留成
        `blocked`，用来告诉后来者"这条航路刚跑失败"。这个语义在本工程会变成
        永久占用：一次取消/失败之后那台平台可能再也不 register（比如它已经
        停在原地等下一次点击），而别的平台每次 admit 都会看到这条 stale 航路
        被挡到 QUEUE_LIMIT_S 超时（实测取消狗的任务后账本里留下 b2:blocked）。

        已停止的平台本来就会被 `_blockers` 的**停靠判据**（按实时位姿算
        两半径+0.25 m）覆盖，不需要再留一条航路。所以这里统一删除。
        """
        def op(entries):
            entry = entries.get(self.robot)
            if entry is None or entry["task"] != task:
                return None, False
            del entries[self.robot]
            return None, True

        try:
            self._apply(op)
        except (ReservationBusy, ValueError):
            pass

    def holders(self):
        """当前账本里所有条目（给网页/日志看）。"""
        def op(entries):
            return {robot: {"task": (e.get("task") or "")[:8], "state": e.get("state"),
                            "kind": e.get("kind"), "route_len": len(e.get("route") or [])}
                    for robot, e in entries.items()}, False

        try:
            return self._apply(op)
        except (ReservationBusy, ValueError):
            return {}
