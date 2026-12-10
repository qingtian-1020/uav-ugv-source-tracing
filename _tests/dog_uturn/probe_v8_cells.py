#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""probe_v8_cells.py -- 查 v8 现行导航图在指定 (x,y) 附近的 free/blocked 状态。

用途：v8 复测前确认 spawn 与目标点落在 free 格上（否则 /api/goal 会被 plan 拒）。
索引口径与 nav_core.GridMap 完全一致：states[i,j,k]，i=floor(x/cell)、j=floor(y/cell)。
"""
import json
import pathlib
import sys

import numpy as np

BASE = pathlib.Path.home() / "uav_dog_plume/ros2_ws/src/click_nav_v8"
CAND = BASE / "maps/candidates/v8/v8_gazebo_collision_15fd3e0e58d5"


def load():
    man = json.loads((CAND / "manifest.json").read_text())
    cell = float(man["cell_m"])
    shape = tuple(man["shape"])
    raw = (BASE / man["known_grid"]["file"]).read_bytes()
    states = np.frombuffer(raw, np.uint8).reshape(shape)
    graw = (BASE / man["ground_grid"]["file"]).read_bytes()
    ground = np.frombuffer(graw, np.uint8).reshape(shape[:2])
    return cell, shape, states, ground


def main():
    pts = [(float(a.split(",")[0]), float(a.split(",")[1]))
           for a in sys.argv[1:]] or [(43, 3), (40, 3), (43, 8)]
    cell, shape, states, ground = load()
    print("cell=%.2f shape=%s" % (cell, shape))
    for x, y in pts:
        i, j = int(np.floor(x / cell)), int(np.floor(y / cell))
        if not (0 <= i < shape[0] and 0 <= j < shape[1]):
            print("  (%.1f,%.1f) 越界" % (x, y))
            continue
        col = states[i, j, :]
        ks = np.nonzero(col == 1)[0]
        print("  (%.1f,%.1f) i=%d j=%d ground=%d  known列=%s  free层=%s"
              % (x, y, i, j, ground[i, j], col[:8].tolist(),
                 ks[:6].tolist() if len(ks) else "无"))
    # 场内 unknown 与 free 占比（狗层 k=1）
    k = 1
    layer = states[:, :, k]
    tot = layer.size
    for v, name in ((0, "unknown"), (1, "free"), (2, "blocked")):
        n = int((layer == v).sum())
        print("  k=%d %-7s %8d  %6.2f%%" % (k, name, n, 100.0 * n / tot))


if __name__ == "__main__":
    main()
