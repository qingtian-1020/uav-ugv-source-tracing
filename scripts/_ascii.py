import numpy as np
z = np.load("/home/cdb/uav_dog_plume/plume_export/plume_chlorine_005.npz")
occ = z["occ"]; conc = z["conc"]
nz, n1, n2 = occ.shape

print("shape", occ.shape)
for zz in (0, 5, 11, 12, 13, 20, 29):
    sl = occ[zz]
    xs, ys = np.nonzero(sl == 1)
    print(f"z={zz:2d} solid={len(xs):5d}", end="")
    if len(xs):
        print(f"  x[{xs.min()},{xs.max()}] y[{ys.min()},{ys.max()}]")
    else:
        print()

# plan projection with 2x decimation so the line fits in 80 cols
occ_plan = (occ == 1).any(axis=0)      # index [i, j]
conc_plan = conc.max(axis=0)           # index [i, j]
print("\ncandidate A: occ[i,j] -> x=i, y=j")
print("    " + "".join(str((x // 10) % 10) for x in range(0, 100, 2)))
for y in range(99, -1, -2):
    row = []
    for x in range(0, 100, 2):
        if occ_plan[x, y]:
            row.append("#")
        elif conc_plan[x, y] > 100:
            row.append("@")
        elif conc_plan[x, y] > 10:
            row.append("o")
        elif conc_plan[x, y] > 1:
            row.append("+")
        elif conc_plan[x, y] > 0.1:
            row.append(".")
        else:
            row.append(" ")
    print(f"{y:3d} " + "".join(row))

print("\ncandidate B: transposed -> x=j, y=i")
print("    " + "".join(str((x // 10) % 10) for x in range(0, 100, 2)))
for y in range(99, -1, -2):
    row = []
    for x in range(0, 100, 2):
        if occ_plan[y, x]:
            row.append("#")
        elif conc_plan[y, x] > 100:
            row.append("@")
        elif conc_plan[y, x] > 10:
            row.append("o")
        elif conc_plan[y, x] > 1:
            row.append("+")
        elif conc_plan[y, x] > 0.1:
            row.append(".")
        else:
            row.append(" ")
    print(f"{y:3d} " + "".join(row))
