#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""http_uturn.py -- 走节点自带 HTTP 接口做 180° 掉头实测（绕过 DDS）。

为什么要绕：同机跑 4 个节点 + gz 时，临时起的 rclpy 探针经常在
DDS 发现阶段拿不到 /b2/click_nav/status 或发不出 execute_goal
（实测 `ros2 topic pub --once` 卡在 "Waiting for at least 1 matching
subscription(s)"）。节点自己就带 HTTP 服务（端口见 /api/status 的 port），
curl 一条就够，判据完全一样。

用法：
  python3 http_uturn.py [--dist 3.0] [--port 8766] [--timeout 190]
"""
import argparse
import json
import math
import time
import urllib.error
import urllib.request


def get(port, path):
    with urllib.request.urlopen("http://127.0.0.1:%d%s" % (port, path), timeout=5) as r:
        return json.loads(r.read().decode())


def post(port, path, data):
    body = json.dumps(data).encode()
    req = urllib.request.Request("http://127.0.0.1:%d%s" % (port, path), data=body,
                                 headers={"Content-Type": "application/json"},
                                 method="POST")
    with urllib.request.urlopen(req, timeout=15) as r:
        return json.loads(r.read().decode())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dist", type=float, default=3.0)
    ap.add_argument("--port", type=int, default=8766)
    ap.add_argument("--timeout", type=float, default=190.0)
    args = ap.parse_args()

    st = get(args.port, "/api/status")
    if st.get("task") and (st["task"].get("state") not in
                           ("succeeded", "failed", "cancelled", "preempted")):
        print("节点正忙：%s，先等它结束" % st["task"].get("state"))
        return 2
    pose = st["pose"]
    x, y, yaw = pose[0], pose[1], pose[3]
    tx, ty = x - args.dist * math.cos(yaw), y - args.dist * math.sin(yaw)
    print("起点 (%.2f,%.2f) yaw=%.1f°  目标 (%.2f,%.2f) → 掉头 180°"
          % (x, y, math.degrees(yaw), tx, ty))

    t0 = time.time()
    try:
        res = post(args.port, "/api/goal",
                   {"x": tx, "y": ty, "z": 0.5, "frame": "map", "execute": True})
        print("提交 task_id=%s" % res.get("task_id"))
    except urllib.error.HTTPError as exc:
        print("被拒绝 HTTP %s：%s" % (exc.code, exc.read().decode()[:300]))
        return 3

    tilt_peak, tilt_at = 0.0, 0.0
    tilt_over_max = 0.0        # 连续超 17° 的最长时长（真翻倒会 >2 s）
    tilt_over_acc = 0.0
    tilt_all = []
    phases = {}
    states = []
    samples = 0
    yaw_prev = yaw
    spin_sum = 0.0
    while time.time() - t0 < args.timeout:
        time.sleep(0.2)
        try:
            st = get(args.port, "/api/status")
        except (urllib.error.URLError, OSError):
            continue
        samples += 1
        task = st.get("task") or {}
        state = task.get("state")
        if state and (not states or states[-1] != state):
            states.append(state)
            print("[%6.1fs] state=%s phase=%s" % (time.time() - t0, state,
                                                  task.get("phase")))
        ph = task.get("phase")
        if ph:
            phases[ph] = phases.get(ph, 0) + 1
        tilt = float(st.get("tilt_deg") or 0.0)
        if tilt > tilt_peak:
            tilt_peak, tilt_at = tilt, time.time() - t0
        tilt_all.append(tilt)
        if tilt > 17.0:
            tilt_over_acc += 0.2
            tilt_over_max = max(tilt_over_max, tilt_over_acc)
        else:
            tilt_over_acc = 0.0
        pose = st.get("pose") or [0, 0, 0, 0]
        dy = math.atan2(math.sin(pose[3] - yaw_prev), math.cos(pose[3] - yaw_prev))
        spin_sum += abs(math.degrees(dy))
        yaw_prev = pose[3]
        if state in ("succeeded", "failed", "cancelled", "preempted"):
            break

    st = get(args.port, "/api/status")
    task = st.get("task") or {}
    pose = st["pose"]
    turn = abs(math.degrees(math.atan2(math.sin(pose[3] - yaw), math.cos(pose[3] - yaw))))
    err = math.hypot(pose[0] - tx, pose[1] - ty)
    total = sum(phases.values()) or 1
    print()
    print("状态: %s" % (" → ".join(states) or "?"))
    print("用时: %.1f s（采样 %d 次）" % (time.time() - t0, samples))
    _s = sorted(tilt_all)
    _n = len(_s) or 1
    print("倾角峰值: %.1f° @ t=%.1f s（保护门限 %.0f°）"
          % (tilt_peak, tilt_at, math.degrees(float(st.get("tilt_limit") or 0.3))))
    print("倾角分布: P50 %.1f°  P95 %.1f°  P99 %.1f°"
          % (_s[_n // 2], _s[int(_n * .95)], _s[min(int(_n * .99), _n - 1)]))
    print("连续超 17° 最长: %.2f s（真翻倒会 >2 s）" % tilt_over_max)
    print("转过角度: %.0f°（累计路径 %.0f°）  终点残差: %.2f m" % (turn, spin_sum, err))
    print("相位占比: " + ", ".join("%s %.0f%%" % (k, 100.0 * v / total)
                                  for k, v in phases.items()))
    print("四足载荷: %s" % (st.get("foot_loads"),))
    for k in ("support_timeout", "settle_timeout", "foot_loads_missing",
              "foot_loads_disabled"):
        print("%s: %s" % (k, "**是**" if task.get(k) else "否"))
    print("失败原因: %s" % (task.get("reason") or "-"))

    ok = (tilt_over_max <= 0.5 and err <= 0.4 and turn >= 150
          and task.get("state") == "succeeded")
    print("\n结论: %s" % ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
