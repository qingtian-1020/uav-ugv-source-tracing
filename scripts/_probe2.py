import numpy as np

z = np.load("/home/cdb/uav_dog_plume/plume_export/plume_chlorine_005.npz")
conc, occ = z["conc"], z["occ"]
cs = float(z["cell_size"])
for zz in (0, 3, 11):
    sl = conc[zz]
    xs, ys = np.nonzero(sl > 1)
    print(f"z={zz} cells>1ppm={len(xs)}", end=" ")
    if len(xs):
        print(f"x[{xs.min()*cs+cs/2:.1f},{xs.max()*cs+cs/2:.1f}] "
              f"y[{ys.min()*cs+cs/2:.1f},{ys.max()*cs+cs/2:.1f}] max={sl.max():.0f}")
    else:
        print()

plan = conc.max(0)
xs, ys = np.nonzero(plan > 1)
print(f"plan >1ppm: {len(xs)} cells  x[{xs.min()},{xs.max()}] y[{ys.min()},{ys.max()}]")
# per-y-row count in the workshop band
print("row coverage (y, cells>1ppm, max ppm):")
for y in range(0, 100):
    n = int((plan[:, y] > 1).sum())
    if n:
        print(f"  y={y:3d} n={n:3d} max={plan[:, y].max():8.1f}")

# is the workshop roofed?
print("\nocc column at (20,25):", occ[:, 20, 25])
print("occ column at (20,15):", occ[:, 20, 15])
print("occ column at (20,35):", occ[:, 20, 35])
print("occ plan (max z) at workshop footprint uniq:",
      np.unique(occ.max(0)[10:50, 10:40], return_counts=True))
