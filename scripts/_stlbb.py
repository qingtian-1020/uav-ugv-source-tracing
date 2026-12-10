import glob
import os
import struct

DIR = "/home/cdb/uav_dog_plume/gaden_projects/plant_100m/environment_configurations/config1"


def bbox(path):
    with open(path, "rb") as f:
        head = f.read(84)
        n = struct.unpack("<I", head[80:84])[0]
        pts = []
        for _ in range(n):
            rec = f.read(50)
            v = struct.unpack("<12fH", rec)
            pts.append(v[3:6])
            pts.append(v[6:9])
            pts.append(v[9:12])
    import numpy as np
    a = np.array(pts)
    return n, a.min(0), a.max(0)


for p in sorted(glob.glob(DIR + "/*.stl")):
    n, lo, hi = bbox(p)
    print(f"{os.path.basename(p):24s} tris={n:5d}  "
          f"x[{lo[0]:7.2f},{hi[0]:7.2f}] y[{lo[1]:7.2f},{hi[1]:7.2f}] z[{lo[2]:6.2f},{hi[2]:6.2f}]")
