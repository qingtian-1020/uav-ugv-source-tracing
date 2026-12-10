#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""selftest_motion12.py -- motion.py（对齐上游 f99ed06）的离线自检。

不启仿真，用一阶滞后 + 限加速度的速度环当"执行层替身"，
验证四件事：

1. 狗的相位序列 `brake → turn|drive` 是否正常，180° 掉头要多久；
2. 狗的"走走停停"占比是否真的降下来了（旧版 23%）；
3. `DogFeedback.settled` 在干净 / 带噪声两种反馈下能否达成；
4. 无人机的新速度映射是否还有过冲（旧版 pitch 峰峰 23.4°）。

用法：python3 selftest_motion12.py
退出码 = 失败项数。
"""
import math
import sys

import motion as M

DT = 0.05          # 节点 tick 周期 20 Hz
FAILS = []


def check(name, ok, detail=""):
    print(("  PASS  " if ok else "  FAIL  ") + name + (("  " + detail) if detail else ""))
    if not ok:
        FAILS.append(name)


def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))


class DogPlant:
    """狗的一阶执行层：速度/偏航率以 tau 逼近指令。

    `meas_noise` 只加在**反馈**上（模拟里程计噪声），不污染真实位置 ——
    否则那不是测量噪声，而是把狗往外推。
    """

    def __init__(self, yaw=0.0, tau=0.15, meas_noise=0.0):
        self.x, self.y, self.yaw = 0.0, 0.0, yaw
        self.vx = self.vy = self.wz = 0.0
        self.tau, self.noise = tau, meas_noise
        self.t = 0.0

    def step(self, vx, vy, wz):
        k = min(1.0, DT / self.tau)
        self.vx += (vx - self.vx) * k
        self.vy += (vy - self.vy) * k
        self.wz += (wz - self.wz) * k
        self.x += self.vx * DT
        self.y += self.vy * DT
        self.yaw = wrap(self.yaw + self.wz * DT)
        self.t += DT
        n = self.noise
        speed = math.hypot(self.vx, self.vy) + n * math.sin(self.t * 37.0)
        yaw_rate = self.wz + n * math.cos(self.t * 23.0)
        tilt = 0.02 + abs(n) * 2.0 * abs(math.sin(self.t * 9.0))
        return M.DogFeedback(max(0.0, speed), yaw_rate, tilt)

    def pose(self):
        return [self.x, self.y, 0.33, self.yaw]


def run_dog(path, target, yaw0=0.0, max_t=180.0, noise=0.0, tag="",
            support_s=0.12, turn_pulse_s=0.8):
    plant = DogPlant(yaw0, meas_noise=noise)
    motion = M.DogMotion(path, target, 0.0, speed=0.30, yaw_speed=0.28,
                         support_s=support_s, turn_pulse_s=turn_pulse_s)
    fb = M.DogFeedback(0.0, 0.0, 0.0)
    log, now = [], 0.0
    done = False
    while now < max_t:
        vx, vy, wz, done = motion.tick(plant.pose(), now, fb)
        fb = plant.step(vx, vy, wz)
        now += DT
        log.append((now, plant.x, plant.y, plant.yaw, vx, vy, wz, motion.phase))
        if done:
            break
    return log, done, motion


def summarize(log, target, tag):
    n = len(log)
    speeds = [math.hypot(r[4], r[5]) for r in log]
    # turn 相位指令本身就是 0 前进速度（原地拧），不能算"停顿"。
    still = sum(1 for r, v in zip(log, speeds) if v < 0.05 and r[7] != "turn") / n
    turning = sum(1 for r in log if r[7] == "turn") / n
    steering = sum(1 for r in log if r[7] == "drive" and abs(r[6]) > 1e-9) / n
    err = math.dist([log[-1][1], log[-1][2]], target)
    print("   %-8s 用时 %.1f s  真停顿 %.0f%%  原地转 %.0f%%  边走边转 %.0f%%  终点残差 %.3f m"
          % (tag, log[-1][0], 100 * still, 100 * turning, 100 * steering, err))
    return still, turning, steering, err


def drone_sim(path, z0=0.30, max_t=120.0, loops=None):
    """一阶速度环（velocityGain 6/10、加速度限幅 2/2/3）+ 梯形轨迹。"""
    follower = M.FlightFollower(path, speed=0.6, vertical_speed=0.4)
    pose = [path[0][0], path[0][1], z0]
    v = [0.0, 0.0, 0.0]
    log, now = [], 0.0
    while now < max_t:
        vx, vy, vz, done = follower.tick(pose, DT)
        # 执行层：加速度 = 增益×(指令−实测)，限幅
        for i, cmd in enumerate((vx, vy, vz)):
            gain, amax = (10.0, 3.0) if i == 2 else (6.0, 2.0)
            a = max(-amax, min(amax, gain * (cmd - v[i])))
            v[i] += a * DT
        pose = [p + vv * DT for p, vv in zip(pose, v)]
        log.append((now, pose[0], pose[1], pose[2], vx, vy, vz, v[0], v[1], v[2], done))
        now += DT
        if done:
            break
    return log, pose, done


def main():
    print("=" * 78)
    print("1. DogFeedback.settled 判定")
    check("静止且姿态平稳 → settled", M.DogFeedback(0.01, 0.03, 0.05).settled)
    check("还在走 0.1 m/s → 不 settled", not M.DogFeedback(0.10, 0.03, 0.05).settled)
    check("原地拧 0.20 rad/s → 不 settled", not M.DogFeedback(0.01, 0.20, 0.05).settled)
    check("倾角 8°(0.14 rad) → 不 settled", not M.DogFeedback(0.01, 0.03, 0.14).settled)
    check("wave/foot_loads 为 None 时跳过这两项",
          M.DogFeedback(0.01, 0.03, 0.05, None, None).settled)

    print("\n2. 狗：直行 4 m（旧版 23% 时间在停、横向峰峰 10 cm）")
    path4 = [[0.0, 0.0, 0.5], [4.0, 0.0, 0.5]]
    log, done, m = run_dog(path4, [4.0, 0.0, 0.5], 0.0, tag="理想反馈")
    still, turning, steering, err = summarize(log, [4.0, 0.0], "理想")
    check("到达终点", done, "耗时 %.1f s" % log[-1][0])
    # 停顿只应来自上游的终点减速（max(.08, .42*distance)），不应来自反复起停。
    check("停顿占比 < 20%（旧版 23%，且旧版是走走停停）", still < 0.20,
          "实测 %.0f%%" % (100 * still))
    check("终点残差 < 0.35 m", err < 0.35, "%.3f m" % err)
    check("支撑确认未超时放行", m.support_timeouts == 0, "放行 %d 次" % m.support_timeouts)
    hdr = [r for r in log if r[7] == "turn"]
    check("直行不该原地转（误差 0）", len(hdr) == 0, "turn 拍数 %d" % len(hdr))

    print("\n3. 狗：180° 掉头（旧版 90–105 s / 本工程上一版实测 29 s）")
    log2, done2, m2 = run_dog(path4, [4.0, 0.0, 0.5], math.pi, tag="180°")
    still2, turning2, steering2, err2 = summarize(log2, [4.0, 0.0], "180°")
    check("到达终点", done2, "耗时 %.1f s" % log2[-1][0])
    # 33 s ≈ 掉头 11 s + 边走边修 12 s（上游 0.08 m/s）+ 全速走完 10 s。
    check("掉头总时长 < 36 s", log2[-1][0] < 36.0, "%.1f s" % log2[-1][0])
    check("有原地转相位", turning2 > 0.05, "占 %.0f%%" % (100 * turning2))
    check("支撑确认未超时放行", m2.support_timeouts == 0, "放行 %d 次" % m2.support_timeouts)

    print("\n3b. turn_pulse_s 敏感性（上游 0.40 s = unitree_guide 一次转向额度 4°）")
    for s in (0.40, 0.60, 0.80, 1.20):
        l, d, mm = run_dog(path4, [4.0, 0.0, 0.5], math.pi, turn_pulse_s=s)
        pk = max((abs(r[6]) for r in l), default=0.0)
        print("   turn_pulse_s=%.2f → %s %.1f s（turn 占 %.0f%%，yaw 指令峰值 %.2f rad/s）"
              % (s, "到达" if d else "未达", l[-1][0],
                 100 * sum(1 for r in l if r[7] == "turn") / len(l), pk))
    print("   support_s 敏感性（上游 0.35 s = 真机接触建立余量）")
    for s in (0.35, 0.20, 0.12, 0.0):
        l, d, mm = run_dog(path4, [4.0, 0.0, 0.5], math.pi, support_s=s)
        print("   support_s=%.2f → %s %.1f s" % (s, "到达" if d else "未达", l[-1][0]))

    print("\n4. 狗：带测量噪声（模拟里程计抖动）")
    log3, done3, m3 = run_dog(path4, [4.0, 0.0, 0.5], math.pi, noise=0.01, tag="噪声")
    summarize(log3, [4.0, 0.0], "噪声")
    check("带噪声也能到达", done3, "耗时 %.1f s" % log3[-1][0])
    check("带噪声总时长 < 40 s", log3[-1][0] < 40.0, "%.1f s" % log3[-1][0])

    print("\n5. 狗：拐角折线（验证 pure pursuit 不切角）")
    path_corner = [[0.0, 0.0, 0.5], [3.0, 0.0, 0.5], [3.0, 3.0, 0.5]]
    log4, done4, m4 = run_dog(path_corner, [3.0, 3.0, 0.5], 0.0, tag="拐角")
    summarize(log4, [3.0, 3.0], "拐角")
    check("拐角到达", done4, "耗时 %.1f s" % log4[-1][0])
    max_dev = max((min(M.segment_distance([r[1], r[2]], a[:2], b[:2])
                       for a, b in zip(path_corner[:-1], path_corner[1:])) for r in log4))
    check("最大偏离航线 < 0.60 m（DEVIATION_LIMIT）", max_dev < 0.60, "%.2f m" % max_dev)

    print("\n6. 无人机：起飞段必须纯竖直")
    log5, pose5, done5 = drone_sim([[0.0, 0.0, 6.0], [0.0, 0.0, 6.0], [6.0, 0.0, 6.0]])
    up = [r for r in log5 if r[3] < 5.6]
    hmax = max((math.hypot(r[7], r[8]) for r in up), default=0.0)
    check("z<5.6 时水平实测速度 < 0.05 m/s", hmax < 0.05, "峰值 %.3f m/s" % hmax)
    check("起飞到达 6 m", pose5[2] > 5.8, "z=%.2f" % pose5[2])

    print("\n7. 无人机：6 m 直线（旧版 pitch 峰峰 23.4°、51% 低速）")
    path6 = [[0.0, 0.0, 6.0], [6.0, 0.0, 6.0]]
    log6, pose6, done6 = drone_sim([[0.0, 0.0, 3.0]] + path6)
    seg = [r for r in log6 if r[0] > 3.0]
    accel = []
    for a, b in zip(seg[:-1], seg[1:]):
        accel.append(math.hypot(b[7] - a[7], b[8] - a[8]) / DT)
    pitch_pk = math.degrees(math.atan(max(accel) / 9.81)) if accel else 0.0
    sp = [math.hypot(r[7], r[8]) for r in seg]
    slow = sum(1 for v in sp if v < 0.05) / max(1, len(sp))
    over = [r for r in seg if math.hypot(r[1], r[2]) > 6.12]
    print("   水平加速度峰值 %.2f m/s² → 等效 pitch %.1f°；低速占比 %.0f%%；越过终点最大 %.2f m"
          % (max(accel) if accel else 0.0, pitch_pk, 100 * slow,
             max((math.hypot(r[1], r[2]) - 6.0 for r in over), default=0.0)))
    check("等效 pitch 峰峰 < 12°（旧版 23.4°）", pitch_pk < 12.0, "%.1f°" % pitch_pk)
    check("无越过终点 > 0.12 m（旧版过冲明显）",
          max((math.hypot(r[1], r[2]) - 6.0 for r in over), default=0.0) < 0.12)
    check("末端残差 < 0.20 m", math.dist(pose6[:2], [6.0, 0.0]) < 0.20,
          "%.3f m" % math.dist(pose6[:2], [6.0, 0.0]))

    print("\n8. 无人机：速度指令连续（无 0.6↔0 跳变）")
    jump = max((abs(math.hypot(b[4], b[5]) - math.hypot(a[4], a[5])) for a, b in zip(seg[:-1], seg[1:])),
               default=0.0)
    check("相邻两拍指令变化 < 0.15 m/s", jump < 0.15, "最大 %.3f m/s" % jump)

    print("\n" + "=" * 78)
    print("失败项：%d" % len(FAILS))
    for f in FAILS:
        print("  · " + f)
    return len(FAILS)


if __name__ == "__main__":
    sys.exit(main())
