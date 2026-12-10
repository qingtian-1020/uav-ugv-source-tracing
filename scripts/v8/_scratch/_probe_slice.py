#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ASCII slice of the occupancy grid at z = 1.5 m to reveal the orientation."""
import os
import re

import numpy as np

CFG = os.path.expanduser("~/uav_dog_plume/gaden_projects/plant_100m_v8/"
                         "environment_configurations/config1")
raw = open(os.path.join(CFG, "OccupancyGrid3D.csv")).read()
nx, ny, nz = [int(v) for v in re.findall(r"\d+", raw.splitlines()[2])[-3:]]
data = [l for l in raw.splitlines() if not l.lstrip().startswith("#")]
a = np.array(re.findall(r"\d+", " ".join(data)), dtype=np.int8)
A = a.reshape(nz, nx, ny)

sl = A[1]                       # [axis1, axis2] at z = 1.5 m
ch = {0: ".", 1: "o", 2: "#"}
print("legend  . = free   o = unreachable/sealed   # = obstacle")
print("rows = axis1 (0 at bottom-left is NOT guaranteed), cols = axis2")
for i in range(0, 100, 2):      # axis1 index
    row = "".join(ch[int(sl[i, j])] for j in range(0, 100, 1))
    print("%3d %s" % (i, row))
print()
print("axis1 是 x 则第 10/50 行应有长横墙；axis1 是 y 则第 18/51 行")
