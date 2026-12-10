#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
qc_cfd_csv.py -- does cfd/wind_v8_at_cell_centers.csv really carry the CFD field?

Loads 900/C (cell centres) and 900/U (velocity), then for a random sample of
CSV rows finds the CFD cell that the row refers to and compares the vectors.
A systematic offset here would mean the export shifted / transposed the field.
"""
import os
import re

import numpy as np

BASE = os.path.expanduser("~/uav_dog_plume")
CASE = os.path.join(BASE, "cfd", "site_100m_v8")
CSV = os.path.join(BASE, "cfd", "wind_v8_at_cell_centers.csv")


def read_vec(path):
    txt = open(path).read()
    body = txt.split("(", 1)[1]
    vals = np.fromstring(body.replace("(", "").replace(")", " "), sep=" ")
    n = int(re.search(r"List<vector>\s+(\d+)", txt).group(1))
    return vals[:3 * n].reshape(n, 3).astype(np.float32)


print("读 900/C、900/U ...")
C = read_vec(os.path.join(CASE, "900", "C"))
U = read_vec(os.path.join(CASE, "900", "U"))
print("  单元数 %d" % len(C))

d = np.loadtxt(CSV, delimiter=",", skiprows=1, dtype=np.float32)
P, V = d[:, :3], d[:, 3:]
print("  CSV 行数 %d" % len(P))

rng = np.random.default_rng(0)
idx = rng.choice(len(P), 4000, replace=False)

try:
    from scipy.spatial import cKDTree
    tree = cKDTree(C)
    dist, nn = tree.query(P[idx], k=8)      # 8 candidates: refined cells are 0.5 m
except Exception:
    raise SystemExit("scipy is required for the k-nearest test")

# the export picks the cell CONTAINING the point; the nearest centre is not
# always that cell when the mesh is refined to 0.5 m, so accept a match with
# any of the 8 nearest cells.
du = np.min(np.linalg.norm(
    V[idx][:, None, :] - U[nn], axis=2), axis=1)
su = np.maximum(np.linalg.norm(V[idx], axis=1), 1e-6)
rel = du / su

print("\n最近单元中心距（k=1）：中位 %.3f m，p99 %.3f m"
      % (np.median(dist[:, 0]), np.percentile(dist[:, 0], 99)))
print("与最近 8 个单元之一的最小差：中位 %.3e，p95 %.3e m/s"
      % (np.median(du), np.percentile(du, 95)))
print("相对差（以 CSV 速度为分母）：中位 %.3f%%，p95 %.3f%%，>1%% 的行占 %.2f%%"
      % (np.median(rel) * 100, np.percentile(rel, 95) * 100,
         (rel > 0.01).mean() * 100))

# relative error explodes in the near-zero indoor cells; judge on the absolute
# difference instead, 1 cm/s being well below any physical significance here
bad = du > 0.01
print("绝对差 >1 cm/s 的行：%d / %d（%.2f%%）" % (bad.sum(), len(du),
                                               bad.mean() * 100))
if bad.any():
    print("  其中 CSV 速度中位 %.3f m/s，CFD 速度中位 %.3f m/s"
          % (np.median(su[bad]), np.median(np.linalg.norm(U[nn[bad, 0]], axis=1))))
    print("  位置示例：", np.round(P[idx][bad][:3], 1).tolist())

ok = bad.mean() < 0.005
print("\n判定：%s" % ("PASS —— CSV 忠实于 CFD 场，无平移/转置"
                    if ok else "WARN —— 少数格存在偏差，见上"))


