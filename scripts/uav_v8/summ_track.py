#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""summ_track.py -- 统计一份 gas_track_recorder 产出的 CSV。
用法: python3 summ_track.py <csv>
"""
import sys

import numpy as np


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else \
        "/home/cdb/uav_dog_plume/plume_export_v8/track_uav.csv"
    d = np.genfromtxt(path, delimiter=",", names=True)
    n = len(d)
    print("file :", path)
    print("rows :", n)
    t = d["t_ros"]
    dur = t[-1] - t[0]
    print("dur  : %.1f s   平均 %.2f Hz" % (dur, n / max(dur, 1e-9)))
    print("pos  : x %.1f..%.1f  y %.1f..%.1f  z %.1f..%.1f"
          % (d["x"].min(), d["x"].max(), d["y"].min(), d["y"].max(),
             d["z"].min(), d["z"].max()))
    print("wind : u %.2f..%.2f  v %.2f..%.2f  w %.2f..%.2f"
          % (d["u"].min(), d["u"].max(), d["v"].min(), d["v"].max(),
             d["w"].min(), d["w"].max()))
    print()
    print("%-6s %10s %10s %8s %8s" % ("sp", "max", "mean", "n>LOD", "p99"))
    lod = {"c_H2S": 0.05, "c_NH3": 0.5, "c_SO2": 0.05}
    for k in ("c_H2S", "c_NH3", "c_SO2"):
        v = np.asarray(d[k], dtype=float)
        v = np.nan_to_num(v)
        print("%-6s %10.3f %10.3f %8d %8.3f"
              % (k[2:], v.max(), v.mean(), int((v > lod[k]).sum()),
                 float(np.percentile(v, 99))))
    # 分段：按 z 分层看 NH3 在哪里最强
    print()
    z = np.round(np.asarray(d["z"], dtype=float), 1)
    print("按高度分层（NH3 max / 行数）：")
    for zz in np.unique(z):
        m = z == zz
        if m.sum() < 20:
            continue
        print("  z=%4.1f  n=%5d  NH3max=%9.2f  H2Smax=%8.2f"
              % (zz, int(m.sum()), float(np.max(np.nan_to_num(d["c_NH3"][m]))),
                 float(np.max(np.nan_to_num(d["c_H2S"][m])))))


if __name__ == "__main__":
    main()
