import sys
sys.path.insert(0, "/home/cdb/uav_dog_plume/handoff_v8")
import numpy as np
from plume_sampler import PlumeField

f = PlumeField("/home/cdb/uav_dog_plume/handoff_v8/plume")
print("x=30 沿 y 的原始格值（conc[k=0, i=30, j=y]）与 occ：")
for y in range(26, 36):
    c = f.conc("h2s", 30.5, y + 0.5, 0.5, interp=False)
    o = int(f.occ[0, 30, y])
    print("  y=%2d  occ=%d  conc=%8.2f" % (y, o, c))
print()
print("x=30 的 occ 剖面 z=0: ", [int(f.occ[0, 30, y]) for y in range(20, 40)])
