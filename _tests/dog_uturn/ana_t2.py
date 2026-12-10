#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ana_t2.py -- 拆解指定 task 的轨迹：逐项统计 settled 子条件、相位段长、位置漂移。"""
import json
import glob
import math
import pathlib
import sys
import collections

tid = sys.argv[1] if len(sys.argv) > 1 else None
if not tid:
    print("用法: ana_t2.py <task_id前缀>"); raise SystemExit(1)

cand = [p for p in glob.glob(str(pathlib.Path.home() / ".ros/click_nav_artifacts/*/*.jsonl"))
        if tid in pathlib.Path(p).name]
if not cand:
    print("找不到", tid); raise SystemExit(1)
f = sorted(cand)[-1]
print("file", f)

L = [json.loads(l) for l in open(f)]
s = [x for x in L if x.get("event") == "sample" and x.get("detail")]
if not s:
    print("没有 detail 采样（旧版 trace）"); raise SystemExit(1)
t0 = s[0]["wall_time"]
dt = [x["detail"] for x in s]
n = len(dt)
print("采样 %d 拍 / %.1f s" % (n, s[-1]["wall_time"] - t0))


def rate(fn):
    return 100.0 * sum(1 for v in dt if fn(v)) / n


print("\n--- settled 各子项成立率（全程） ---")
print("sp<.05      %5.1f%%" % rate(lambda v: v["sp"] < .05))
print("|yr|<.12    %5.1f%%" % rate(lambda v: abs(v["yr"]) < .12))
print("tilt<.13    %5.1f%%" % rate(lambda v: v["tilt"] < .13))
print("三足>=6N    %5.1f%%" % rate(lambda v: v["feet"] and sorted(v["feet"], reverse=True)[2] >= 6))
print("settled     %5.1f%%" % rate(lambda v: v["settled"]))

print("\n--- 只统计 phase==brake 的拍 ---")
br = [v for v in dt if v["phase"] == "brake"]
print("brake 拍数 %d / %.1f s" % (len(br), len(br) * (s[-1]["wall_time"] - t0) / n))
if br:
    def brate(fn):
        return 100.0 * sum(1 for v in br if fn(v)) / len(br)
    print("sp<.05      %5.1f%%" % brate(lambda v: v["sp"] < .05))
    print("|yr|<.12    %5.1f%%" % brate(lambda v: abs(v["yr"]) < .12))
    print("tilt<.13    %5.1f%%" % brate(lambda v: v["tilt"] < .13))
    print("三足>=6N    %5.1f%%" % brate(lambda v: v["feet"] and sorted(v["feet"], reverse=True)[2] >= 6))
    print("settled     %5.1f%%" % brate(lambda v: v["settled"]))
    for key, nm, lim in (("sp", "sp", .05), ("yr", "|yr|", .12), ("tilt", "tilt", .13)):
        vals = [v[key] for v in br]
        vals = [abs(x) for x in vals] if key == "yr" else vals
        print("  %-5s mean=%.4f max=%.4f" % (nm, sum(vals) / len(vals), max(vals)))
    tl = [v["tilt"] for v in br]
    print("  tilt 超过 7.45°(0.13 rad) 的拍占比 %.1f%%，峰值 %.1f°"
          % (100.0 * sum(1 for x in tl if x >= .13) / len(tl), math.degrees(max(tl))))

print("\n--- 相位段长 ---")
segs, cur = [], None
for x in s:
    p = x["detail"]["phase"]
    if p != cur:
        segs.append([p, x["wall_time"], x["wall_time"]]); cur = p
    else:
        segs[-1][2] = x["wall_time"]
agg = collections.defaultdict(list)
for p, a, b in segs:
    agg[p].append(b - a)
for p, v in agg.items():
    print("%-6s 段数 %3d  平均 %.2f s  最长 %.2f s  合计 %.1f s"
          % (p, len(v), sum(v) / len(v), max(v), sum(v)))

print("\n--- 每 8 s 轨迹 ---")
step = max(1, n // 20)
for x in s[::step]:
    v = x["detail"]
    print("t=%6.1f pos=(%6.2f,%6.2f) yaw=%7.1f ph=%-6s err=%+6.1f sp=%.2f yr=%+.3f tilt=%5.1f feet=%s"
          % (x["wall_time"] - t0, x["pose"][0], x["pose"][1], math.degrees(x["pose"][3]),
             v["phase"], math.degrees(v["err"]), v["sp"], v["yr"],
             math.degrees(v["tilt"]),
             [round(q, 1) for q in v["feet"]] if v["feet"] else None))
