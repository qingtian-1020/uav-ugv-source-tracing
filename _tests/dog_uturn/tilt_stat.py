#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tilt_stat.py -- 算 tilt 的分位数与"连续超限时长"，判断峰值是单拍抖动还是真侧倾。"""
import json
import glob
import pathlib
import sys

LIMIT_DEG = 17.0   # platforms*.json 的 tilt_limit=0.3 rad
WARN_DEG = 10.0

for tid in sys.argv[1:]:
    cand = [p for p in glob.glob(str(pathlib.Path.home() / ".ros/click_nav_artifacts/*/*.jsonl"))
            if tid in pathlib.Path(p).name]
    if not cand:
        print(tid, "找不到"); continue
    L = [json.loads(l) for l in open(sorted(cand)[-1])]
    s = [x for x in L if x.get("event") == "sample" and x.get("detail")]
    if not s:
        continue
    t = [x["wall_time"] for x in s]
    tl = [x["detail"]["tilt"] * 57.29577951308232 for x in s]
    n = len(tl)
    srt = sorted(tl)
    print("=" * 56)
    print("task", tid, " %d 拍 / %.1f s" % (n, t[-1] - t[0]))
    print("  tilt 峰值 %.1f°   P50 %.1f°  P95 %.1f°  P99 %.1f°"
          % (max(tl), srt[n // 2], srt[int(n * .95)], srt[min(int(n * .99), n - 1)]))
    print("  >10° 拍数 %d (%.1f%%)   >17° 拍数 %d (%.1f%%)"
          % (sum(1 for v in tl if v > WARN_DEG), 100.0 * sum(1 for v in tl if v > WARN_DEG) / n,
             sum(1 for v in tl if v > LIMIT_DEG), 100.0 * sum(1 for v in tl if v > LIMIT_DEG) / n))
    # 连续超限段
    runs, cur = [], None
    for i, v in enumerate(tl):
        if v > LIMIT_DEG:
            if cur is None:
                cur = [t[i], t[i], 1]
            else:
                cur[1] = t[i]; cur[2] += 1
        else:
            if cur:
                runs.append(cur); cur = None
    if cur:
        runs.append(cur)
    print("  连续 >17° 段数 %d，最长 %.2f s，累计 %.2f s"
          % (len(runs), max([b - a for a, b, _ in runs], default=0.0),
             sum(b - a for a, b, _ in runs)))
    for a, b, c in runs[:6]:
        print("    %.1f..%.1f s  持续 %.2f s  %d 拍" % (a - t[0], b - t[0], b - a, c))
