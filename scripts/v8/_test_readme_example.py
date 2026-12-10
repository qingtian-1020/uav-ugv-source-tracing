"""Verify the README example actually produces what the README claims."""
import sys
sys.path.insert(0, "/home/cdb/uav_dog_plume/handoff_v8")
import numpy as np
from plume_sampler import PlumeField

f = PlumeField("/home/cdb/uav_dog_plume/handoff_v8/plume")
wall = 0
nz = 0
first = None
for y in np.arange(5, 55, 2.0):
    x, z = 30.0, 0.4
    if not f.is_free(x, y, z):
        wall += 1
        continue
    r = f.meas("h2s", x, y, z, noise=0.05, lod=0.1, rng=np.random.default_rng(0))
    if r > 0.1 and first is None:
        first = y
    if r < 0.1:
        nz += 1
    if y % 4 < 2:
        print("%5.1f m  free=True  %8.2f ppm" % (y, r))

print()
print("撞墙点数:", wall, " 零读数点数:", nz, " 首个 >0.1 ppm 的 y:", first)
