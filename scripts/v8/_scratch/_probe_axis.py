#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Decide the axis order of OccupancyGrid3D.csv from the known wall positions."""
import os
import re

import numpy as np

CFG = os.path.expanduser("~/uav_dog_plume/gaden_projects/plant_100m_v8/"
                         "environment_configurations/config1")
raw = open(os.path.join(CFG, "OccupancyGrid3D.csv")).read()
nx, ny, nz = [int(v) for v in re.findall(r"\d+", raw.splitlines()[2])[-3:]]
data = [l for l in raw.splitlines() if not l.lstrip().startswith("#")]
a = np.array(re.findall(r"\d+", " ".join(data)), dtype=np.int8)

A = a.reshape(nz, nx, ny)      # candidate 1: [z, x, y]
w = (A[1] == 2)                # walls at z = 1.5 m

prof1 = w.sum(axis=1)          # collapse axis2 -> profile along axis1
prof2 = w.sum(axis=0)          # collapse axis1 -> profile along axis2

def peaks(p, thr=12):
    return [i for i, v in enumerate(p) if v >= thr and
            v >= max(p[max(i - 1, 0)], p[min(i + 1, len(p) - 1)])]

print("已知墙位  x: 10, 50, 58, 82 (联合/中试外墙)")
print("已知墙位  y: 18, 51, 30, 48")
print()
print("axis1 上墙体计数 ≥12 的索引:", peaks(prof1))
print("axis2 上墙体计数 ≥12 的索引:", peaks(prof2))
print()
print("若 axis1 == x，则应出现 10/50/58/82；若 == y，则应出现 18/30/48/51")
