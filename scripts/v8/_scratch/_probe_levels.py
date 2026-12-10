#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Per-level state counts + state at the exported peak cells."""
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

print("每层状态计数 (z, free=0, state1, state2)")
for k in range(0, 12):
    lv = A[k]
    print("  z=%2d  %6d  %5d  %5d" % (k, int((lv == 0).sum()),
                                      int((lv == 1).sum()), int((lv == 2).sum())))
print("  ... 合计  %6d  %5d  %5d" % ((A == 0).sum(), (A == 1).sum(), (A == 2).sum()))

print("\nnpz 里 peaks 所在格的状态：")
for key, f in (("S1", "plume_propanol_003.npz"),
               ("S2", "plume_methane_003.npz"),
               ("S3", "plume_chlorine_003.npz")):
    d = np.load(os.path.expanduser("~/uav_dog_plume/plume_export_v8/" + f))
    occ = d["occ"]
    c = d["conc"]
    kz, kx, ky = np.unravel_index(int(c.argmax()), c.shape)
    print("  %s 峰值 (%d,%d,%d) conc=%.0f  occ=%d；该层 occ 分布 %s"
          % (key, kz, kx, ky, c.max(), occ[kz, kx, ky],
             dict(zip(*[x.tolist() for x in np.unique(occ[kz], return_counts=True)]))))
    # where does the concentration actually live?
    nz_, nx_, ny_ = np.where(c > 0.01 * c.max())
    print("     浓度>1%%峰值的格：z 范围 %d…%d，occ 取值 %s"
          % (nz_.min(), nz_.max(), np.unique(occ[c > 0.01 * c.max()])))
