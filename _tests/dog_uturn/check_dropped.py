#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""check_dropped.py -- 对比新旧 known.bin，看连通性过滤把哪些格改成了 unknown，
按 xy 区域和 z 层给直方图，确认 A 楼室内是否仍为 free。

known.bin 约定（map_build）：states 0=unknown 1=free 2=blocked，
x 最快，reshape(NZ, NY, NX)；origin 见 manifest。
"""
import json
import pathlib
import sys

import numpy as np

C = pathlib.Path.home() / "uav_dog_plume/ros2_ws/src/click_nav_v8/maps/candidates"

SCENE = sys.argv[1] if len(sys.argv) > 1 else "v4"
NEW = sys.argv[2] if len(sys.argv) > 2 else None
OLD = sys.argv[3] if len(sys.argv) > 3 else None

d = C / SCENE
ids = sorted([p.name for p in d.iterdir() if p.is_dir()])
print("候选:", ids)
new_id = NEW or [i for i in ids if i != OLD][-1]
old_id = OLD


def load(mid):
    p = d / mid
    m = json.loads((p / "manifest.json").read_text(encoding="utf-8"))
    nx, ny, nz = m["shape"]
    a = np.fromfile(p / "known.bin", dtype=np.uint8)
    assert a.size == nx * ny * nz, (a.size, m["shape"])
    return a.reshape(nz, ny, nx), m


a_new, m_new = load(new_id)
origin = m_new["origin"]
print("new %s shape %s origin %s" % (new_id, m_new["shape"], origin))
if old_id:
    a_old, _ = load(old_id)
    print("old %s" % old_id)
    flipped = (a_old == 1) & (a_new != 1)
    print("旧 free 被改成非 free：%d 格（%.2f%% of old free）"
          % (flipped.sum(), 100.0 * flipped.sum() / max((a_old == 1).sum(), 1)))
else:
    flipped = None

print("\n=== 全图 free 统计（new）===")
u, c = np.unique(a_new, return_counts=True)
print(dict(zip(u.tolist(), c.tolist())))

if flipped is not None:
    nz, ny, nx = flipped.shape
    print("\n=== 被改掉的格：按 z 层 ===")
    per_z = flipped.sum(axis=(1, 2))
    for k in range(nz):
        if per_z[k]:
            lo = origin[2] + k * m_new["cell_m"]
            print("  k=%2d z≈%5.2f m : %d 格" % (k, lo + 0.15, per_z[k]))
    print("\n=== 被改掉的格：xy 包围盒 ===")
    idx = np.argwhere(flipped)
    kk, jj, ii = idx[:, 0], idx[:, 1], idx[:, 2]
    cm = m_new["cell_m"]
    xs = origin[0] + (ii + .5) * cm
    ys = origin[1] + (jj + .5) * cm
    print("  x %.1f .. %.1f   y %.1f .. %.1f   z 层 %d..%d"
          % (xs.min(), xs.max(), ys.min(), ys.max(), kk.min(), kk.max()))
    # 分区域直方：按 10 m 网格
    print("\n=== 被改掉格数 by 10 m 网格（x 行 × y 列，只列 >200 格的）===")
    gx = ((xs + 50) // 10).astype(int)
    gy = ((ys + 40) // 10).astype(int)
    cnt = {}
    for gxi, gyi in zip(gx, gy):
        cnt[(int(gxi), int(gyi))] = cnt.get((int(gxi), int(gyi)), 0) + 1
    for k, v in sorted(cnt.items(), key=lambda kv: -kv[1])[:12]:
        if v < 200:
            continue
        x0, y0 = k[0] * 10 - 50, k[1] * 10 - 40
        print("  格 (%d,%d) → x %4d..%4d  y %4d..%4d : %6d 格"
              % (k[0], k[1], x0, x0 + 10, y0, y0 + 10, v))

    # 重点：A 楼室内
    print("\n=== A 楼室内抽样（新图状态，0=unknown/1=free/2=blocked）===")
    for (x, y) in ((-28, 15), (-25, 20), (-20, 15), (-15, 15), (-28, 10), (-12, 12)):
        i = int((x - origin[0]) / cm)
        j = int((y - origin[1]) / cm)
        col = []
        for k in (0, 3, 6, 10, 14, 20, 30):
            if k < nz:
                col.append("%d:%d" % (k, int(a_new[k, j, i])))
        if flipped is not None:
            fl = ["%d:%d" % (k, int(flipped[k, j, i])) for k in (0, 3, 6, 10) if k < nz]
        print("  (%d,%d) → %s   被改=%s" % (x, y, " ".join(col), " ".join(fl) if flipped is not None else "-"))
