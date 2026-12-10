#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""win_scan.py -- 用已有 trace 的位姿序列，离线重算不同速度窗口下的
`sp < .05` 成立率，判断把窗口从 0.30 s 拉长是否能救 T2 那类失败。

trace 的采样率约 4.5 Hz（0.22 s/拍），窗口只能取整数拍。
"""
import json
import glob
import math
import pathlib
import sys


def load(tid):
    cand = [p for p in glob.glob(str(pathlib.Path.home() / ".ros/click_nav_artifacts/*/*.jsonl"))
            if tid in pathlib.Path(p).name]
    if not cand:
        return None
    L = [json.loads(l) for l in open(sorted(cand)[-1])]
    return [x for x in L if x.get("event") == "sample" and x.get("detail")]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def scan(s, win_s):
    """返回 (sp 成立率, 中位 sp, brake 段内 settled 成立率)。"""
    t = [x["wall_time"] for x in s]
    px = [x["pose"][0] for x in s]
    py = [x["pose"][1] for x in s]
    yaw = [x["pose"][3] for x in s]
    n = len(s)
    sps, yrs, ok = [], [], []
    for i in range(n):
        # 找 >= win_s 之前最近的一拍
        j = i
        while j > 0 and t[i] - t[j] < win_s:
            j -= 1
        span = t[i] - t[j]
        if span < 0.05:
            sps.append(None); yrs.append(None); ok.append(False); continue
        sp = math.hypot(px[i] - px[j], py[i] - py[j]) / span
        yr = wrap(yaw[i] - yaw[j]) / span
        sps.append(sp); yrs.append(yr)
        d = s[i]["detail"]
        good = (sp < .05 and abs(yr) < .12 and d["tilt"] < .13
                and (not d["feet"] or sorted(d["feet"], reverse=True)[2] >= 6))
        ok.append(good)
    valid = [x for x in sps if x is not None]
    br_idx = [i for i in range(n) if s[i]["detail"]["phase"] == "brake" and sps[i] is not None]
    br_good = sum(1 for i in br_idx if ok[i])
    return (100.0 * sum(1 for v in valid if v < .05) / len(valid),
            100.0 * br_good / max(len(br_idx), 1),
            sum(valid) / len(valid))


for tid in sys.argv[1:] or ["b2937e1b"]:
    s = load(tid)
    if not s:
        print(tid, "找不到"); continue
    print("=" * 58)
    print("task", tid, "  采样 %d 拍 / %.1f s" % (len(s), s[-1]["wall_time"] - s[0]["wall_time"]))
    print("%-8s %-12s %-18s %s" % ("窗口", "sp<.05 成立率", "brake 内 settled", "sp 均值"))
    # 现有的 motion.py 用 0.30 s，节点实际取最近的 <=0.30 拍
    for win in (.30, .45, .60, .80, 1.00, 1.20):
        a, b, c = scan(s, win)
        print("%-8.2f %-12.1f%% %-18.1f%% %.4f" % (win, a, b, c))
