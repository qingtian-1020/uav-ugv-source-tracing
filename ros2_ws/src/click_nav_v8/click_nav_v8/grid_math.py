#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""grid_math.py -- 与 ROS 无关的栅格数学：净空膨胀、超覆盖直线检查、A*。

移植自 click_navigation 的 plan_3d.py / plan_goal_3d.py（hxsdds/click_navigation），
改动只有一处：去掉模块级的 BOUNDS 常量，栅格形状与原点全部由调用方传入。
算法本体（对角移动的轴对齐中间体素检查、边界外视为阻塞、超覆盖遍历）
逐行保留，因为这些细节正是原版能给出"可审计路径"的原因。
"""
import heapq
import itertools
import math

import numpy as np

TERMINAL = {"succeeded", "cancelled", "failed", "rejected"}


def inflate(blocked, radius, cell, vertical_radius=None):
    """按球半径膨胀阻塞体素；vertical_radius 限制垂直方向（地面车辆用）。

    数组切片本身会丢掉地图边界外的邻居，那会让"半个车体骑在地图边上"
    被误判为安全，所以边界处单独按半径厚度封死。
    """
    steps = max(1, math.ceil(radius / cell))
    grown = blocked.copy()
    for dx in range(-steps, steps + 1):
        for dy in range(-steps, steps + 1):
            for dz in range(-steps, steps + 1):
                if vertical_radius is not None and abs(dz) * cell > vertical_radius + 1e-9:
                    continue
                if (dx * dx + dy * dy + dz * dz) * cell * cell > radius * radius:
                    continue
                source = tuple(slice(max(0, -d), min(n, n - d))
                               for d, n in zip((dx, dy, dz), blocked.shape))
                dest = tuple(slice(max(0, d), min(n, n + d))
                             for d, n in zip((dx, dy, dz), blocked.shape))
                grown[dest] |= blocked[source]
    for axis, extent in enumerate((radius, radius,
                                   radius if vertical_radius is None
                                   else min(radius, vertical_radius))):
        edge = math.floor(extent / cell + 1e-9)
        if edge:
            low = [slice(None)] * 3
            high = [slice(None)] * 3
            low[axis], high[axis] = slice(0, edge), slice(-edge, None)
            grown[tuple(low)] = True
            grown[tuple(high)] = True
    return grown


def grid_line_free(first, last, blocked, should_stop=None):
    """体素中心之间的超覆盖遍历，含所有被擦到边的体素。"""
    current = [int(v) for v in first]
    target = [int(v) for v in last]
    direction = [b - a for a, b in zip(current, target)]
    step = [(v > 0) - (v < 0) for v in direction]
    delta = [1.0 / abs(v) if v else math.inf for v in direction]
    crossing = [v / 2 for v in delta]
    if blocked[tuple(current)]:
        return False
    while current != target:
        if should_stop is not None and should_stop():
            raise TimeoutError("planning cancelled or timed out")
        boundary = min(crossing)
        axes = [i for i, v in enumerate(crossing) if abs(v - boundary) <= 1e-10]
        # 过棱/过角时会同时擦到相邻多个体素，只允许对角后继等于允许切角。
        for size in range(1, len(axes) + 1):
            for subset in itertools.combinations(axes, size):
                neighbour = current.copy()
                for axis in subset:
                    neighbour[axis] += step[axis]
                if blocked[tuple(neighbour)]:
                    return False
        for axis in axes:
            current[axis] += step[axis]
            crossing[axis] += delta[axis]
    return True


def simplify_grid_path(indices, blocked, should_stop=None):
    """只在整段捷径都有净空时删掉阶梯拐点。"""
    if len(indices) < 3:
        return indices
    result = [indices[0]]
    anchor = 0
    while anchor < len(indices) - 1:
        if should_stop is not None and should_stop():
            raise TimeoutError("planning cancelled or timed out")
        candidate = len(indices) - 1
        while candidate > anchor + 1 and not grid_line_free(
                indices[anchor], indices[candidate], blocked, should_stop):
            candidate -= 1
        result.append(indices[candidate])
        anchor = candidate
    return result


def astar(blocked, start, goal, ground=False, should_stop=None):
    """26 邻域（ground=True 时 8 邻域）A*，返回 (索引路径, 代价) 或 (None, 原因)。"""
    nx, ny, nz = blocked.shape
    for label, node in (("start", start), ("goal", goal)):
        if not all(0 <= node[i] < blocked.shape[i] for i in range(3)):
            return None, f"{label} outside the grid"
        if blocked[tuple(node)]:
            return None, f"{label} blocked"

    neighbours = [(di, dj, dk)
                  for di in (-1, 0, 1) for dj in (-1, 0, 1) for dk in (-1, 0, 1)
                  if (di, dj, dk) != (0, 0, 0) and (not ground or dk == 0)]
    open_set = [(0.0, tuple(start))]
    came = {}
    cost = {tuple(start): 0.0}
    goal = tuple(goal)
    while open_set:
        if should_stop is not None and should_stop():
            return None, "planning cancelled or timed out"
        _, current = heapq.heappop(open_set)
        if current == goal:
            path = [current]
            while path[-1] in came:
                path.append(came[path[-1]])
            return path[::-1], cost[current]
        for delta in neighbours:
            node = (current[0] + delta[0], current[1] + delta[1], current[2] + delta[2])
            if not (0 <= node[0] < nx and 0 <= node[1] < ny and 0 <= node[2] < nz):
                continue
            if blocked[node]:
                continue
            # 对角移动的每个轴对齐中间体素都必须自由；只查三个单轴体素
            # 会漏掉穿过"两轴都被占"的切角。
            moved_axes = [axis for axis in range(3) if delta[axis]]
            if any(blocked[tuple(current[a] + (delta[a] if a in selected else 0)
                                 for a in range(3))]
                   for count in range(1, len(moved_axes))
                   for selected in itertools.combinations(moved_axes, count)):
                continue
            step_cost = math.sqrt(sum(d * d for d in delta))
            new_cost = cost[current] + step_cost
            if new_cost < cost.get(node, float("inf")):
                cost[node] = new_cost
                came[node] = current
                heapq.heappush(open_set, (new_cost + math.dist(node, goal), node))
    return None, "no path"
