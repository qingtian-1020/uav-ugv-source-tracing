#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""probe_settle_terms.py -- 狗静止时逐项统计 DogFeedback.settled 的四个子条件。

用途：180° 掉头卡在 brake 时，判断到底是 speed / yaw_rate / tilt / foot_loads
哪一项长期为假。全部按 click_nav_node.on_odom 的同一算法复算：
  · speed / yaw_rate：0.3 s 位姿窗口差分（不是 odom.twist）
  · tilt：acos(1 - 2(qx^2+qy^2))
  · foot_loads：四路 Wrench 合力模长，四足齐且新鲜

用法：python3 probe_settle_terms.py --sec 30 --name b2
"""
import argparse
import collections
import math
import time
from collections import deque

import rclpy
from geometry_msgs.msg import WrenchStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

SETTLE_SPEED = .05
SETTLE_YAW = .12
SETTLE_TILT = .13
SETTLE_FOOT = 6.0
FEET = ("FL", "FR", "RL", "RR")


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Probe(Node):
    def __init__(self, name):
        super().__init__("probe_settle_terms")
        self.hist = deque()
        self.foot = {}
        self.rows = []
        self.t0 = None
        self.create_subscription(Odometry, "/" + name + "/odom", self.on_odom, 50)
        for foot in FEET:
            self.create_subscription(
                WrenchStamped, "/" + name + "/" + foot + "_foot_force",
                lambda msg, k=foot: self.on_foot(k, msg), 50)

    def on_foot(self, key, msg):
        f = msg.wrench.force
        self.foot[key] = (math.sqrt(f.x * f.x + f.y * f.y + f.z * f.z), time.monotonic())

    def on_odom(self, msg):
        now = time.monotonic()
        if self.t0 is None:
            self.t0 = now
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = yaw_of(q)
        up_z = max(-1.0, min(1.0, 1.0 - 2.0 * (q.x * q.x + q.y * q.y)))
        tilt = math.acos(up_z)
        self.hist.append((now, p.x, p.y, yaw))
        while len(self.hist) > 3 and now - self.hist[0][0] > 0.30:
            self.hist.popleft()
        oldest = self.hist[0]
        span = now - oldest[0]
        if span > 0.05:
            speed = math.hypot(p.x - oldest[1], p.y - oldest[2]) / span
            yaw_rate = wrap(yaw - oldest[3]) / span
        else:
            tw = msg.twist.twist
            speed = math.hypot(tw.linear.x, tw.linear.y)
            yaw_rate = tw.angular.z
        loads = None
        vals = []
        for foot in FEET:
            v, t = self.foot.get(foot, (None, 0.0))
            if v is None or now - t > 0.5:
                vals = None
                break
            vals.append(v)
        if vals and len(vals) == 4:
            loads = tuple(vals)
        self.rows.append({
            "t": now - self.t0, "sp": speed, "yr": yaw_rate, "tilt": tilt, "feet": loads,
            "c_sp": speed < SETTLE_SPEED, "c_yr": abs(yaw_rate) < SETTLE_YAW,
            "c_tilt": tilt < SETTLE_TILT,
            "c_foot": (min(loads) >= SETTLE_FOOT) if loads else None,
        })


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sec", type=float, default=30.0)
    ap.add_argument("--name", default="b2")
    args = ap.parse_args()
    rclpy.init()
    node = Probe(args.name)
    end = time.monotonic() + args.sec
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    rows = node.rows
    print("\n采样 %d 拍 / %.0f s" % (len(rows), args.sec))
    if not rows:
        print("没收到 odom")
        rclpy.shutdown()
        return

    def rate(key, lim):
        hit = sum(1 for r in rows if r[key] < lim)
        vals = [r[key] for r in rows]
        return "mean=%.4f max=%.4f 成立率 %.1f%%" % (
            sum(vals) / len(vals), max(vals), 100.0 * hit / len(vals))

    print("  speed    <%5.2f  %s" % (SETTLE_SPEED, rate("sp", SETTLE_SPEED)))
    print("  yaw_rate <%5.2f  %s" % (SETTLE_YAW, rate("yr", SETTLE_YAW)))
    print("  tilt     <%5.2f (%.2f deg)  %s"
          % (SETTLE_TILT, math.degrees(SETTLE_TILT), rate("tilt", SETTLE_TILT)))
    fr = [r for r in rows if r["feet"]]
    if fr:
        mn = [min(r["feet"]) for r in fr]
        tot = [sum(r["feet"]) for r in fr]
        print("  foot min mean=%.2f max=%.2f min=%.2f 成立率 %.1f%%"
              % (sum(mn) / len(mn), max(mn), min(mn),
                 100.0 * sum(1 for m in mn if m >= SETTLE_FOOT) / len(mn)))
        print("       total  mean=%.1f min=%.1f max=%.1f"
              % (sum(tot) / len(tot), min(tot), max(tot)))
        per = list(zip(*[r["feet"] for r in fr]))
        for i, foot in enumerate(FEET):
            lo = sum(1 for v in per[i] if v < SETTLE_FOOT)
            print("       %s mean=%6.2f min=%6.2f  低于 6N 占 %.1f%%"
                  % (foot, sum(per[i]) / len(per[i]), min(per[i]), 100.0 * lo / len(fr)))
        print("       三足>=6N 成立率 %.1f%%"
              % (100.0 * sum(1 for r in fr if sorted(r["feet"])[-3] >= SETTLE_FOOT) / len(fr)))
    else:
        print("  没收到四足载荷")

    settled = sum(1 for r in rows if r["c_sp"] and r["c_yr"] and r["c_tilt"]
                  and (r["c_foot"] is None or r["c_foot"]))
    print("  settled 综合成立率 %.1f%%" % (100.0 * settled / len(rows)))
    best = cur = 0.0
    prev_good = False
    prev_t = 0.0
    for r in rows:
        good = (r["c_sp"] and r["c_yr"] and r["c_tilt"]
                and (r["c_foot"] is None or r["c_foot"]))
        cur = cur + (r["t"] - prev_t) if (good and prev_good) else 0.0
        best = max(best, cur)
        prev_good, prev_t = good, r["t"]
    print("  最长连续 settled 窗口 %.2f s（支撑确认需 0.35 s）" % best)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
