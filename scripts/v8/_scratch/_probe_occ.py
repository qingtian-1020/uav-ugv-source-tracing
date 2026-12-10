#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Probe the occupancy grid: axis order, flood-fill reachability of S3."""
import os
import re
from collections import deque

import numpy as np

CFG = os.path.expanduser("~/uav_dog_plume/gaden_projects/plant_100m_v8/"
                         "environment_configurations/config1")
raw = open(os.path.join(CFG, "OccupancyGrid3D.csv")).read()
nx, ny, nz = [int(v) for v in re.findall(r"\d+", raw.splitlines()[2])[-3:]]
data = [l for l in raw.splitlines() if not l.lstrip().startswith("#")]
a = np.array(re.findall(r"\d+", " ".join(data)), dtype=np.int8)
print("grid %dx%dx%d  values %d  states %s"
      % (nx, ny, nz, a.size, np.unique(a)))

A = a.reshape(nz, nx, ny)          # [z, x, y]
B = a.reshape(nz, ny, nx)          # [z, y, x]

print("\n--- 判别轴序：罐体 (26, 93.2) 底层应被罐壁占据 ---")
for name, M in (("[z,x,y]", A), ("[z,y,x]", B)):
    print("  %s occ[0,26,93]=%d   occ[0,93,26]=%d"
          % (name, M[0, 26, 93], M[0, 93, 26]))

print("\n--- 主实验厅内部 (x 59..69, y 31..37, z 1..5) 组成 ---")
for name, M in (("[z,x,y]", A), ("[z,y,x]", B)):
    sub = M[1:6, 59:70, 31:38]
    u, c = np.unique(sub, return_counts=True)
    print("  %s %s" % (name, dict(zip(u.tolist(), c.tolist()))))

print("\n--- 三个源点 ---")
srcs = [("S1", 24, 25, 0), ("S2", 26, 93, 4), ("S3", 62, 34, 1)]
for name, M in (("[z,x,y]", A), ("[z,y,x]", B)):
    print("  %s" % name)
    for s, x, y, z in srcs:
        print("    %s (%d,%d,%d) -> %d" % (s, x, y, z, M[z, x, y]))

# ---- flood fill from empty_point (55.5, 55.5, 1.5) over state 0 ------------
def reachable(M):
    seed = (1, 55, 55)
    seen = np.zeros(M.shape, dtype=bool)
    if M[seed] != 0:
        return seen, "seed not free"
    q = deque([seed])
    seen[seed] = True
    n = 0
    nz_, nx_, ny_ = M.shape
    while q:
        z, x, y = q.popleft()
        n += 1
        for dz, dx, dy in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0),
                           (0, 0, 1), (0, 0, -1)):
            k, i, j = z + dz, x + dx, y + dy
            if 0 <= k < nz_ and 0 <= i < nx_ and 0 <= j < ny_ \
                    and not seen[k, i, j] and M[k, i, j] == 0:
                seen[k, i, j] = True
                q.append((k, i, j))
    return seen, n


for name, M in (("[z,x,y]", A), ("[z,y,x]", B)):
    seen, n = reachable(M)
    print("\n--- 连通性 %s：从 (55.5,55.5,1.5) 可达 %d 个 free 格 ---" % (name, n))
    for s, x, y, z in srcs:
        print("    %s (%d,%d,%d) 可达=%s" % (s, x, y, z, bool(seen[z, x, y])))
    # how many state-0 cells are NOT reachable
    free = int((M == 0).sum())
    print("    free 总数 %d，不可达 %d" % (free, free - n))
