import re
import numpy as np

CSV = "/home/cdb/uav_dog_plume/gaden_projects/plant_100m/environment_configurations/config1/OccupancyGrid3D.csv"
vals = []
for line in open(CSV):
    line = line.strip()
    if not line or line.startswith("#"):
        continue
    vals.extend(int(v) for v in re.findall(r"\d+", line))
a = np.array(vals, dtype=np.int8)
nx = ny = 100
nz = 30
print("cells", a.size)


def show(g, tag):
    """g[z, x, y]"""
    print(f"\n--- {tag} ---")
    for zz in (0, 1, 11, 12):
        xs, ys = np.nonzero(g[zz] == 1)
        blk = f"x[{xs.min()},{xs.max()}] y[{ys.min()},{ys.max()}]" if len(xs) else "-"
        print(f"  z={zz:2d} solid={len(xs):5d}  {blk}")
    plan = (g == 1).any(axis=0)   # [x, y]
    print("    " + "".join(str((x // 10) % 10) for x in range(0, 100, 2)))
    for y in range(99, -1, -2):
        row = "".join("#" if plan[x, y] else " " for x in range(0, 100, 2))
        print(f"{y:3d} " + row)


# order A: idx = z*(nx*ny) + x*ny + y
show(a.reshape(nz, nx, ny), "A: z*(nx*ny)+x*ny+y")
# order B: idx = x*(ny*nz) + y*nz + z
show(a.reshape(nx, ny, nz).transpose(2, 0, 1), "B: x*(ny*nz)+y*nz+z")
