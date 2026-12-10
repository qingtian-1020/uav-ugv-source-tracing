#!/usr/bin/env python3
"""v4 snapshot: per-layer stats + coarse ASCII map, to pick RViz layers and colour scale."""
import struct, zlib
import numpy as np

NX, NY, NZ = 120, 80, 30
NCELL = NX * NY * NZ
X0, Y0 = -50.0, -40.0
P = ("/home/cdb/uav_dog_plume/gaden_projects/plant_v4/"
     "environment_configurations/config1/simulations/sim_v4_nh3/result/iteration_87")

raw = open(P, "rb").read()
usize = struct.unpack("<Q", raw[14:22])[0]
buf = zlib.decompress(raw[22:])
off = len(buf) - NCELL * 4 - 8
a = np.frombuffer(buf[off + 8:], dtype="<f4").reshape(NZ, NY, NX)

print("iteration 87 (t=174 s)")
for k in range(0, 8):
    sl = a[k]
    print("  z=%d..%d m: peak %7.1f  cells>0.1 %5d  cells>1 %5d  sum %8.0f"
          % (k, k + 1, sl.max(), (sl > 0.1).sum(), (sl > 1.0).sum(), sl.sum()))

for k in (0, 1, 2, 3):
    sl = a[k]
    print("\n--- z=%d m  (x: -50..70 by 5 m, y: -40..40 by 4 m) ---" % k)
    xs = range(0, NX, 5)
    for j in range(NY - 1, -1, -4):
        row = ""
        for i in xs:
            v = sl[max(0, j - 1):j + 2, i:i + 3].max()
            row += ("." if v < 0.1 else
                    "-" if v < 1 else
                    "o" if v < 10 else
                    "O" if v < 100 else
                    "#")
        print("  y=%6.1f |%s" % (Y0 + j + 0.5, row))
