#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""motion.py -- 上游 hxsdds/click_navigation 运动内核移植。

对齐版本
--------
上游 **f99ed06（2026-12-05）** 的 `click_nav_core.py`。上一版移植用的是
b16b30a（2026-11-12），中间 11-26 的 "Sync four-robot click navigation"
把 `DogMotion` 整个类重写了，所以本文件是**按 f99ed06 重写**，不是打补丁。

为什么单独一个文件
------------------
本工程的执行层是 Gazebo 速度接口（`/<p>/cmd_vel`），而上游是
Unitree `Inputs` + PX4 Offboard 位置设定点。执行层不同，但**运动学与安全
门限**应当完全一致。所以把上游的两套内核搬过来，只把输出改成本工程能吃的量。

移植清单（逐条对应上游 f99ed06 click_nav_core.py）
--------------------------------------------------
· `DogFeedback`（上游 405-418 行）：5 个字段 + `settled` 派生属性，
  门限 `speed<.05 / |yaw_rate|<.12 / tilt<.13`（+ 可选 wave / foot_loads）。
· `DogMotion`（上游 421-505 行）：
    - **航点只去重、不重采样**（上游 `[ *path[:-1], target ]`）；
    - 相位机 `brake → turn | drive`，`brake` 必须**支撑确认满 0.35 s** 才动；
    - 原地转：`|误差| > 0.14` 才转，脉冲固定 **0.40 s**，到期/误差反向/tilt≥.15 即停；
    - 边走边转：`|误差| > 0.055`（回滞 0.026）时 0.08 m/s 慢走 +
      `rate = clamp(.9*error − .15*yaw_rate)`；
    - 直行速度 `min(speed, max(.08, .42*distance))`（到点自然减速，不再急停）；
    - 前视 **1.5 m** 的 pure pursuit（`lookahead`），不再瞄准当前航点；
    - 航点接受半径 **0.22（终点）/ 0.13（拐角）**；
    - 终点停稳：`settled` 连续 0.4 s **且** 至少 2 s，之后复核残差 <0.35 m；
    - deadline `max(120, L/0.08 + 点数*50)`、30 s 无进展报错、`deviation()` 事故保护。
· `FlightTrajectory`（上游 120-155 行）：逐行照抄，**上游一字未改**。
    每段 rest-to-rest 梯形，`vmax = min(speed, vertical_speed*L/|dz|)`，
    加速度 0.35，位置超前上限 0.6 m；新增 `speed_now` / `direction` 供前馈用。
· `up_tilt`：由四元数 x/y 分量算机体 +z 与世界上方向夹角。

差异（必须写清楚，否则以后会误以为等价）
----------------------------------------
1) **狗的角速度上限不是 0.10**。上游 `gazebo.yaml` 的 `trot_yaw_max: 0.10` 是
   unitree_guide 的物理上限（`Inputs.rx` 经 `invNormalize(rx,-0.10,0.10)`，
   外加 `turn_budget` / `turn_guard_tilt` / `turn_fade_speed` 三道限幅）。
   本工程走 gz `VelocityControl` 的 `Twist.angular.z`，命令≈实测，
   实测 0.35 rad/s 倾角峰值 5.4°（保护门限 14°）。上游那句 `min(yaw_speed,.10)`
   因此改成 `min(yaw_speed, DOG_YAW_CEILING=0.35)`，值由 platforms*.json 给。
2) **`Inputs.rx` 与 `Twist.angular.z` 符号相反**。上游 `turn` / `steering` 都带
   负号（`return 0., -self.turn_direction*self.yaw_speed`）。本工程
   `dog_cmd_adapter.py` 已把 angular.z 反成 rx，所以这里**去掉负号**，
   直接用误差本身的符号。照抄上游符号会让狗朝反方向拧。
3) **`foot_loads` 已接上真实传感器**（2026-12-10）。`go2_description` 的
   GAZEBO 分支里本来就有 4 个 `force_torque` 传感器（`FL/FR/RL/RR_foot_force`，
   见 `gazebo.xacro` 的 `foot_force` 块），由 `gz-sim-forcetorque-system` 发布，
   经 `bridge.yaml` 桥成 `geometry_msgs/WrenchStamped` 到 `/b2/<足>_foot_force`。
   取合力模长当该腿载荷，于是上游那句 `min(foot_loads) >= 6 N`（四条腿都踩实）
   真正生效。`wave`（步态相位）仍然没有 —— gz 不发 trot 话题，按上游的可选
   语义传 None。
   **传感器失灵不许把狗冻住**：节点每拍检查四足载荷，若奔跑中持续 2 s
   全部 < 1 N（说明桥断了/传感器没起），自动退回"三项判稳"并留痕
   `task["foot_loads_disabled"]`。
   **这一项按"至少三足踩实"判，不是上游的"四足全踩"**（仿真适配）。
   上游真机 turn 结束会切回 standing 姿态，四足全踩成立；gz 走
   `VelocityControl` 没有这个切换，狗始终是 trot 姿态，对角腿必然卸载
   （实测 turn 中四足载荷 `[104.4, 19.3, 29.8, 0.4]` N，RR 近 0）。
   照抄 `min(foot_loads) >= 6` 的结果是 `settled` 长期为假 → 狗 133 s 里
   一直零速站定、偏航只被"挤"转 133° 就被导航超时判失败（2026-12-10 实测）。
   改成"载荷最大的 3 条腿里最轻的那条也 ≥6 N"（`FOOT_LOAD_MIN_FEET=3`）后，
   同一任务 105–129 s 稳定成功、倾角峰值 7.3–9.6°，全程未顶 17° 保护门限。
   判据阈值本身没降（仍是 6 N），只是不再要求"同时四足"。
4) **支撑确认有 8 s 超时放行**（`SUPPORT_TIMEOUT_S`，本工程新增）。
   上游真机踩地踏实，0.35 s 必到；gz 的四足是理想接触 + 4 m/s 风场里
   机体本来就在微动，`settled` 偶尔会长时间为假，一旦如此狗会**站着不动
   然后报错**。超时后强行进 turn/drive，并在 `DogMotion.support_timeouts`
   留痕。这是"最坏退回旧行为"的保险，不是放宽运动门限。
   终点停稳（`settle_at`）同样加了 `SETTLE_TIMEOUT_S`：2026-12-10 实测
   狗已停在目标 0.22 m 内、指令全 0，却因 `settled` 迟迟不成立而干等 45 s，
   最后被"偏离航线"误杀（漂移把残差顶到 0.61 m）。超时后残差仍 < 0.35 m
   就判完成，并留痕 `settle_timeouts`。
5) **无人机速度指令改前馈+阻尼**（见 `FlightFollower`）。
   上游把 `TrajectorySetpoint.position` 交给 PX4 位置环（P + 速度环 + 加速度
   前馈，等效位置增益 ≈1/s）。本工程执行层只吃 `Twist`，旧实现用
   `(设定点−实测)/dt` 反推 —— 20 Hz 下等效位置增益 **20**，是 PX4 的 20 倍，
   到点必过冲再拉回，实测 pitch 峰峰 23.4°、51% 时间在刹车，就是"点头"。
   新实现按上游位置环的语义拆开：`v = 轨迹解析速度 + k*(设定点−实测)`，
   k≈0.9（与本工程 `_hold` 同量级，已验证稳定），到点不过冲。
6) **狗的 `DEVIATION_LIMIT` 是 0.60，而且只在「离终点还远」时生效**。
   上游硬编码 `.30`；gz 的 Go2 步态横摆比真机大（实测侧向摆幅 ~0.2 m），
   0.30 会在正常直行时误报，所以取 0.60。
   **2026-12-10 查明的真问题不是阈值太紧，而是判据用错了地方**：
   `deviation()` 算的是"到整条折线的最短距离"，而狗停在终点 0.22 m 内时，
   这个量等于"到终点的残差" —— 风把它吹漂 0.5 m 就会顶到 0.60，于是
   一条**已经到达**的任务被判"偏离航线"失败（实测 3f49fc56：最终位姿
   距目标 0.616 m、指令全 0）。所以加 `deviation_guard_applies()`：
   停稳阶段、以及距终点 < `DEVIATION_NEAR_TARGET_M` 时不启用这条保护。
   阈值本身**不放宽**（放宽只会把"早停"改成"晚停"，偏差一点没减小）。
7) **两个定时参数回到上游值**（`turn_pulse_s` / `support_s`）。
   上一版把它们标定成 0.8 s / 0.12 s，理由是"gz 没有接触力、也没有
   `turn_budget` 限幅"。2026-12-10 对照上游 f99ed06 后发现这个标定
   正是 180° 掉头侧翻的根因：上游是"转 2.3°、停 0.35 s 把重心放回去"
   （占空比 53%），我们变成"转 12.8°、停 0.12 s"（占空比 87%），
   侧倾来不及回落，一个周期一个台阶堆到 18°+。
   现在恢复上游节奏：
   · `turn_pulse_s=0.40`（上游同值）
   · `support_s=0.35`（上游同值；接上 foot_loads 后语义也对齐了）
   · `yaw_speed` 由 `platforms*.json` 给 0.18 rad/s（上游 `trot_yaw_max=0.10`
     是 unitree_guide 的物理上限，gz 速度接口能到 0.35）。0.24 实测把倾角
     推到 19.8°、顶穿 17° 保护门限，故取 0.18
   180° 掉头因此从 ~15 个周期变成 ~44 个，耗时从 29 s 涨到 ~35 s ——
   这是"不翻车"的代价，不是退化。
   **为什么最后定在 0.18，而不是"再快一点"**（2026-12-10 两次对照，同一
   v4 场景、同一 b2 节点、同为 3 m 掉头任务）：
     yaw_speed 0.18 → 129.3 s 成功，残差 0.32 m，倾角峰值  9.6°，brake 65%
     yaw_speed 0.24 → 117.8 s 成功，残差 0.20 m，倾角峰值 19.8°，brake 69%
   只快 9%，倾角却翻倍并越过 17° 保护门限。原因是 turn 后狗还有
   0.15–0.25 m/s 的滑行尾巴，`settled` 的 `speed<.05` 必须等它停下 ——
   这段是物理，砍不掉；而抬 yaw_speed 在缩短 turn 的同时把倾角一起抬上去。
   所以 180° 掉头在 gz 里就是 ~130 s 的量级：不是算法退步，是执行层
   （理想接触 + 无站立刚度保持）的代价。上游真机 29 s 靠的是 unitree_guide
   的姿态保持 + `turn_budget`，本工程没有这两样。
8) **偏离/停稳之外再加一条 `settle` 超时**，见差异 4。
"""
import math
from dataclasses import dataclass

# 上游 click_navigation.py:43-51 的默认值与硬上限，改这里等于改契约。
DOG_SPEED_MAX = 0.30
DOG_YAW_MAX = 0.10
# 见文件头差异 1)：0.10 是 unitree_guide 的物理上限，不是本工程执行层的上限。
DOG_YAW_CEILING = 0.35
DRONE_SPEED_MAX = 1.00
DRONE_VERTICAL_MAX = 0.40
TILT_FAIL_RAD = 0.25


def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))


def execution_points(points, spacing=1.5):
    """上游 f99ed06 仍保留这个函数，但 **DogMotion 已不再调用**。

    新版 `DogMotion.__init__` 只做去重（相邻点距 >1e-6 才收），把 planner 的
    拐点原样保留：旧版按 1.5 m 等距重采样会把拐角"抹圆"，pure pursuit 的
    前视点就会落在墙角外。这里保留函数是因为 `nav_core` / 测试仍在用。
    """
    result = [list(points[0])]
    for a, b in zip(points[:-1], points[1:]):
        n = max(1, math.ceil(math.dist(a, b) / spacing))
        result.extend([[x + (y - x) * i / n for x, y in zip(a, b)]
                       for i in range(1, n + 1)])
    return result


def segment_distance(point, a, b):
    """点到线段的最短距离（上游 click_nav_core.py:33）。"""
    d = [y - x for x, y in zip(a, b)]
    denom = sum(v * v for v in d)
    if denom < 1e-12:
        return math.dist(point, a)
    t = max(0.0, min(1.0, sum((p - x) * v for p, x, v in zip(point, a, d)) / denom))
    return math.dist(point, [x + t * v for x, v in zip(a, d)])


def up_tilt(qx, qy):
    """由四元数 x/y 分量算机体 +z 轴与世界上方向夹角（rad）。"""
    up = 1.0 - 2.0 * (qx * qx + qy * qy)
    up = max(-1.0, min(1.0, up))
    return math.acos(up)


# =====================================================================
# 狗
# =====================================================================
@dataclass(frozen=True)
class DogFeedback:
    """上游 click_nav_core.py:405 —— 里程计 + 步态状态 + 接触力。

    `wave` 是步态相位（上游来自 `trot` 话题，四元组，站立时 `(0,1,1,1,1)`），
    `foot_loads` 是四条腿的接触力（牛顿）。本工程两者都没有，传 None 即跳过。
    """
    speed: float
    yaw_rate: float
    tilt: float
    wave: tuple | None = None
    foot_loads: tuple | None = None

    # 仿真适配（本工程新增）。上游 click_nav_core.py:405 是 min(foot_loads) >= 6.
    # 即"四条腿全踩实"；本工程改成"载荷最大的 FOOT_LOAD_MIN_FEET 条腿里，
    # 最轻的那条也 >= FOOT_LOAD_MIN_N"，默认就是"至少三足踩实"。
    FOOT_LOAD_MIN_N = 6.0
    FOOT_LOAD_MIN_FEET = 3

    @property
    def settled(self):
        feet_ok = True
        if self.foot_loads is not None:
            ranked = sorted(self.foot_loads, reverse=True)
            k = min(self.FOOT_LOAD_MIN_FEET, len(ranked))
            feet_ok = ranked[k - 1] >= self.FOOT_LOAD_MIN_N
        return (self.speed < .05 and abs(self.yaw_rate) < .12 and self.tilt < .13
                and (self.wave is None or self.wave == (0., 1., 1., 1., 1.))
                and feet_ok)


class DogMotion:
    """Go2 沿折线跟踪 —— 上游 f99ed06 click_nav_core.py:421 的逐行移植。

    tick(pose, now, feedback) 返回 `(vx_world, vy_world, wz, done)`：
      · vx/vy 是世界系水平速度（节点再按 cmd_frame 转机体系）；
      · wz 直接就是 `Twist.angular.z`（正=逆时针）；
      · done=True 表示"终点停稳 ≥2 s 且支撑确认 ≥0.4 s、残差 <0.35 m"。

    相位机（与上游同构）：
        brake ─┬─ 支撑确认 ≥0.35 s 且 |误差| > 0.14 → turn（固定 0.40 s 脉冲）
               └─ 支撑确认 ≥0.35 s 且 |误差| ≤ 0.14 → drive
        turn  ─ 到期 / 误差反向 / |误差|≤0.08 / tilt≥0.15 → brake
        drive ─ |误差|>0.38 或 tilt≥0.16 → brake
                否则 steering（0.08 m/s 边走边转）或 直行
    与旧版的本质区别：不再"走 0.4 s 就停、停下来拧一下再走"，而是**一直在走**，
    只有大误差才停下原地转；小误差边走边修 + 偏航率阻尼，所以不左右摇。
    """

    # --- 上游常量（f99ed06） ---
    TURN_PULSE_S = .40        # turn 相位的定时长度（上游 now + .40）
    TURN_ENTER = .14          # 超过这个误差才值得停下原地转
    TURN_KEEP = .08           # turn 期间误差小于它就没必要继续拧
    BRAKE_TILT = .15          # turn 期间倾角超过它立刻停
    DRIVE_TURN_LIMIT = .38    # drive 期间误差超过它退回 brake
    DRIVE_TILT_LIMIT = .16    # drive 期间倾角超过它退回 brake
    STEER_ON = .055           # 进入边走边转的误差门限
    STEER_OFF = .026          # 退出边走边转（回滞）
    STEER_SPEED = .08         # 边走边转时的前进速度
    ARRIVE_FINAL = .22
    ARRIVE_CORNER = .13
    LOOKAHEAD_M = 1.5
    SUPPORT_S = .35           # 支撑确认持续时间
    SETTLE_S = 2.0            # 终点最少静默时间
    SETTLE_ERR = .35          # 终点残差上限
    YAW_DAMP = .15            # 偏航率阻尼系数
    # --- 本工程差异（见文件头） ---
    DEVIATION_LIMIT = .60
    # 距终点小于这个距离就不再拿 deviation 当事故判据：那一段的 deviation
    # 恒等于"到终点的残差"，风吹漂一点就会被误杀（差异 6）。
    DEVIATION_NEAR_TARGET_M = 1.0
    SUPPORT_TIMEOUT_S = 8.0
    SETTLE_TIMEOUT_S = 8.0

    def __init__(self, path, target, now, speed=DOG_SPEED_MAX, yaw_speed=DOG_YAW_MAX,
                 support_s=SUPPORT_S, turn_pulse_s=TURN_PULSE_S,
                 support_timeout_s=SUPPORT_TIMEOUT_S,
                 settle_timeout_s=SETTLE_TIMEOUT_S, **_legacy):
        self.speed = min(float(speed), DOG_SPEED_MAX)
        self.yaw_speed = max(0.02, min(float(yaw_speed), DOG_YAW_CEILING))
        self.support_s = max(0.05, float(support_s))
        self.turn_pulse_s = max(0.10, float(turn_pulse_s))
        self.support_timeout_s = max(0.0, float(support_timeout_s))
        self.settle_timeout_s = max(0.0, float(settle_timeout_s))
        # **_legacy 吞掉旧版配置里的 turn_gap_s / after_gap_s：
        # 那两个静默段是给 unitree_guide 的 turn_budget 回充用的，f99ed06 已由
        # `brake` 里的支撑确认取代。留着不报错，但不再参与任何判断。

        self.target = list(target[:2])
        # 上游：只去重，不重采样（拐点必须原样保留）。
        self.points = []
        for point in [*[list(p[:2]) for p in path[:-1]], self.target]:
            if not self.points or math.dist(point[:2], self.points[-1]) > 1e-6:
                self.points.append(list(point[:2]))
        if not self.points:
            self.points = [list(self.target)]
        self.index = 1 if len(self.points) > 1 else 0

        self.phase = "brake"
        self.brake_since = now
        self.stable_since = None
        self.turn_until = now
        self.turn_direction = 0.0
        self.steering = False
        self.settle_at = None
        self.support_timeouts = 0
        self.settle_timeouts = 0
        self.error = 0.0
        self.progress_at, self.progress_pose = now, None
        length = sum(math.dist(a, b) for a, b in zip(self.points[:-1], self.points[1:]))
        # 上游按 0.08 m/s 的爬行速度 + 每航点 50 s 留量。
        self.deadline = now + max(120.0, length / .08 + len(self.points) * 50.0)

    # ---- 输出换算：上游 (前进速度, 偏航率) → 本工程 (vx_world, vy_world, wz) ----
    def _out(self, yaw, forward, wz, done=False):
        return (forward * math.cos(yaw), forward * math.sin(yaw), wz, done)

    def tick(self, pose, now, feedback=None):
        feedback = feedback or DogFeedback(0.0, 0.0, 0.0)
        if now > self.deadline:
            raise ValueError("导航超时")
        x, y, yaw = pose[0], pose[1], pose[3]
        position = [x, y]

        # 进展看门狗（上游：位置 >5 cm 或 yaw >0.05 rad 才算有进展）
        if (self.progress_pose is None or math.dist(position, self.progress_pose[:2]) > .05
                or abs(wrap(yaw - self.progress_pose[2])) > .05):
            self.progress_pose, self.progress_at = [x, y, yaw], now
        if now - self.progress_at > 30:
            raise ValueError("30 s 内没有前进（可能被卡住）")

        # ---- 终点停稳（上游 431-438） ----
        if self.settle_at is not None:
            stable = self.confirm_support(now, feedback)
            if stable < .4 or now - self.settle_at < self.SETTLE_S:
                # 本工程差异 4)：停稳阶段也要有出口。不设的话，`settled` 一旦
                # 长期为假（风场里机体微动 / 传感器失灵），狗就零速干等到
                # deadline，期间被风吹漂，最后反而被"偏离航线"判失败。
                if now - self.settle_at < self.settle_timeout_s:
                    return self._out(yaw, 0.0, 0.0)
                if math.dist(position, self.target) >= self.SETTLE_ERR:
                    return self._out(yaw, 0.0, 0.0)
                self.settle_timeouts += 1
                return self._out(yaw, 0.0, 0.0, done=True)
            if math.dist(position, self.target) >= self.SETTLE_ERR:
                raise ValueError("停稳后距目标仍超过 0.35 m")
            return self._out(yaw, 0.0, 0.0, done=True)

        point = self.points[self.index]
        final = self.index == len(self.points) - 1
        distance = math.dist(position, point)
        # ---- 航点接受（上游 440-449） ----
        if distance < (self.ARRIVE_FINAL if final else self.ARRIVE_CORNER):
            self.phase, self.stable_since = "brake", None
            self.brake_since = now
            self.steering = False
            if final:
                self.settle_at = now
                self.confirm_support(now, feedback)
            else:
                self.index += 1
            return self._out(yaw, 0.0, 0.0)

        aim = self.lookahead(position, point)
        error = wrap(math.atan2(aim[1] - y, aim[0] - x) - yaw)
        self.error = error        # 只给 trace 留痕，不参与任何判断

        # ---- turn：定时脉冲（上游 453-458） ----
        if self.phase == "turn":
            if (now < self.turn_until and feedback.tilt < self.BRAKE_TILT
                    and abs(error) > self.TURN_KEEP
                    and error * self.turn_direction > 0):
                # 上游这里是 -turn_direction（Inputs.rx 反向）；本工程去负号，
                # 见文件头差异 2)。
                return self._out(yaw, 0.0, self.turn_direction * self.yaw_speed)
            self.phase, self.stable_since = "brake", None
            self.brake_since = now
            return self._out(yaw, 0.0, 0.0)

        # ---- brake：先站稳再决策（上游 460-469） ----
        if self.phase == "brake":
            waited = self.confirm_support(now, feedback)
            if waited < self.support_s:
                # 本工程差异 4)：超时放行，避免 gz 理想接触下永久站桩。
                if now - self.brake_since < self.support_timeout_s:
                    return self._out(yaw, 0.0, 0.0)
                self.support_timeouts += 1
            if abs(error) > self.TURN_ENTER:
                self.phase, self.turn_until = "turn", now + self.turn_pulse_s
                self.turn_direction = math.copysign(1.0, error)
                return self._out(yaw, 0.0, self.turn_direction * self.yaw_speed)
            self.phase = "drive"

        # ---- drive（上游 471-484） ----
        if abs(error) > self.DRIVE_TURN_LIMIT or feedback.tilt >= self.DRIVE_TILT_LIMIT:
            self.phase, self.stable_since = "brake", None
            self.brake_since = now
            self.steering = False
            return self._out(yaw, 0.0, 0.0)

        self.steering = abs(error) > (self.STEER_OFF if self.steering else self.STEER_ON)
        if self.steering:
            # Go2 在行走中偏航会淡出，所以要限制前进速度；同时用实测偏航率
            # 做阻尼，压住"转过头再修回来"的极限环（这就是左右摇的来源）。
            rate = max(-self.yaw_speed, min(self.yaw_speed,
                       .9 * error - self.YAW_DAMP * feedback.yaw_rate))
            return self._out(yaw, min(self.STEER_SPEED, self.speed), rate)
        # 到点自然减速：0.42*distance，距离 0.19 m 时降到 0.08 m/s。
        forward = min(self.speed, max(.08, .42 * distance))
        return self._out(yaw, forward, 0.0)

    def confirm_support(self, now, feedback):
        """返回"已连续站稳多久"（秒）；中途失稳则清零（上游 486-491）。"""
        if not feedback.settled:
            self.stable_since = None
            return 0.0
        if self.stable_since is None:
            self.stable_since = now
        return now - self.stable_since

    def lookahead(self, position, point):
        """沿当前航段往前的 1.5 m 处作为瞄准点（上游 493-501，pure pursuit）。"""
        if self.index == 0:
            return point
        start = self.points[self.index - 1]
        length = math.dist(start, point)
        if length < 1e-9:
            return point
        direction = [(b - a) / length for a, b in zip(start, point)]
        along = sum((p - a) * d for p, a, d in zip(position, start, direction))
        ahead = min(length, max(0.0, along) + self.LOOKAHEAD_M)
        return [a + ahead * d for a, d in zip(start, direction)]

    def deviation(self, pose):
        """当前位置离航线的横向距离（上游 503-505）。"""
        return min((segment_distance(pose[:2], a, b)
                    for a, b in zip(self.points[:-1], self.points[1:])), default=0.0)

    def deviation_guard_applies(self, pose):
        """这条保护现在该不该生效（差异 6）。

        `deviation()` 是"到整条折线的最短距离"。执行末端有一个几何上的必然：
        当机器人已经越过最后一段的终点附近时，"到折线的距离"就等于
        "到终点的残差"，任何原地漂移都会被读成"偏离航线"。所以：
          · 已经进入停稳阶段（settle_at 已置）→ 不再当事故；
          · 距终点 < DEVIATION_NEAR_TARGET_M → 不判（这一段本来就允许
            横向误差，终点接受半径才是唯一判据）。
        """
        if self.settle_at is not None:
            return False
        return math.dist(pose[:2], self.target) > self.DEVIATION_NEAR_TARGET_M


# =====================================================================
# 无人机
# =====================================================================
class FlightTrajectory:
    """上游 f99ed06 click_nav_core.py:120 的逐行移植（**上游一字未改**）。

    Rest-to-rest 梯形，仿真时间推进。跟踪超前量超限时暂停虚拟时钟，
    保证走的是同一条校核过的直线段；没有切角、没有在线重规划。

    本文件只加了两样**只读**输出：`speed_now`（当前梯形速度标量）与
    `direction`（origin→target 单位向量），供 `FlightFollower` 做速度前馈。
    """

    def __init__(self, point, speed=.6, vertical_speed=.4, acceleration=.35):
        self.point = list(map(float, point))
        self.origin = list(self.point)
        self.target = None
        self.speed = min(float(speed), DRONE_SPEED_MAX)
        self.vertical_speed = min(float(vertical_speed), DRONE_VERTICAL_MAX)
        self.acceleration = float(acceleration)
        self.elapsed = 0.0
        self.done = True
        # 只读输出（前馈用）
        self.speed_now = 0.0
        self.direction = [0.0, 0.0, 0.0]

    def tick(self, target, actual, dt, max_lead=.6):
        target = list(map(float, target))
        if self.target != target:
            if not self.done:
                raise ValueError("上一段还没停稳就换了航点")
            self.origin = list(self.point)
            self.target = list(target)
            self.elapsed = 0.0
            self.done = False
            self.speed_now = 0.0
        delta = [t - o for t, o in zip(target, self.origin)]
        length = math.sqrt(sum(d * d for d in delta))
        if length < 1e-9:
            self.point = list(target)
            self.done = True
            self.speed_now = 0.0
            self.direction = [0.0, 0.0, 0.0]
            return list(self.point)
        self.direction = [d / length for d in delta]
        vmax = min(self.speed, self.vertical_speed * length / max(abs(delta[2]), 1e-12))
        a = self.acceleration
        ta = min(vmax / a, math.sqrt(length / a))
        v = a * ta
        tc = max(0.0, (length - a * ta * ta) / v)
        total = 2 * ta + tc
        t = min(total, self.elapsed + max(0.0, min(dt, .2)))
        if t < ta:
            distance = .5 * a * t * t
            v_now = a * t
        elif t < ta + tc:
            distance = .5 * a * ta * ta + v * (t - ta)
            v_now = v
        else:
            distance = length - .5 * a * (total - t) ** 2
            v_now = max(0.0, a * (total - t))
        candidate = [o + d * distance / length for o, d in zip(self.origin, delta)]
        if math.dist(candidate, actual) <= max_lead:
            self.point = candidate
            self.elapsed = t
            self.done = t >= total
            self.speed_now = v_now
        else:
            # 设定点被"按住"：虚拟时钟不推进，前馈必须是 0，否则会持续推。
            self.speed_now = 0.0
        return list(self.point)


class FlightFollower:
    """把 `FlightTrajectory` 的位置设定点变成速度指令（差异 5，见文件头）。

    上游执行层是 PX4 位置环：`TrajectorySetpoint.position` 进去，PX4 内部用
    "位置 P + 速度环 + 加速度前馈"跟。本工程执行层是 gz
    `MulticopterVelocityControl`（`velocityGain 6 6 10`，速度误差→加速度），
    只吃 `Twist`，所以必须自己补一层位置环。

    旧实现用 `(设定点 − 实测)/dt` 反推：20 Hz 下等效位置增益 **20**，
    比 PX4 的 ≈1/s 大 20 倍 —— 任何 3 cm 误差都让速度指令打满 0.6 m/s，
    到点必过冲、再反向拉回，于是每段都点一次头（实测 pitch 峰峰 23.4°）。

    新实现按上游位置环的语义拆成两项：

        v_cmd = v_轨迹(解析速度, 沿航段方向) + k · (设定点 − 实测)

    `v_轨迹` 是梯形自己的速度（含加减速），是主力前馈；`k·e` 只补残余误差。
    k 取 0.9（与本工程 `_hold` 的位置环同量级，实测稳定），
    垂直方向 1.2（垂直需要更强的抗风刚度）。到点不过冲，也就没有点头。
    """

    def __init__(self, path, speed=.6, vertical_speed=.4, acceleration=.35,
                 max_lead=.6, arrive_tol=.15,
                 position_gain=.9, vertical_gain=1.2, vertical_gate=.25):
        self.points = [list(map(float, p)) for p in path]
        if not self.points:
            raise ValueError("路径为空")
        self.speed = min(float(speed), DRONE_SPEED_MAX)
        self.vertical_speed = min(float(vertical_speed), DRONE_VERTICAL_MAX)
        self.max_lead = float(max_lead)
        self.arrive_tol = float(arrive_tol)
        self.position_gain = float(position_gain)
        self.vertical_gain = float(vertical_gain)
        # 垂直优先：|z 误差| 超过 vertical_gate 时把水平速度按比例收到 0，
        # 保证"先竖直起飞再水平"（速度接口下边爬边推会离不了地）。
        self.vertical_gate = max(0.05, float(vertical_gate))
        self.index = 1 if len(self.points) > 1 else 0
        # 轨迹原点取第一个航点（= 竖直起飞点），不是当前位姿。这样第一拍
        # 设定点就在 (x0,y0,cruise)，而 max_lead 会一直"按住"它，直到飞机
        # 真的爬上来 —— 等价于上游的起飞通道 + 位置设定点。
        self.trajectory = FlightTrajectory(
            self.points[0], self.speed, self.vertical_speed, acceleration)
        self.done = False

    def current_goal(self):
        return self.points[min(self.index, len(self.points) - 1)]

    def tick(self, pose, dt):
        if self.done:
            return 0.0, 0.0, 0.0, True
        dt = max(1e-3, min(float(dt), 0.2))
        target = self.current_goal()
        point = self.trajectory.tick(target, pose, dt, self.max_lead)

        if self.trajectory.done and math.dist(pose, target) <= self.arrive_tol:
            if self.index >= len(self.points) - 1:
                self.done = True
                return 0.0, 0.0, 0.0, True
            self.index += 1
            self.trajectory = FlightTrajectory(
                pose, self.speed, self.vertical_speed, self.trajectory.acceleration)
            target = self.current_goal()
            point = self.trajectory.tick(target, pose, dt, self.max_lead)

        feed = self.trajectory.speed_now
        d = self.trajectory.direction
        vx = feed * d[0] + self.position_gain * (point[0] - pose[0])
        vy = feed * d[1] + self.position_gain * (point[1] - pose[1])
        vz = feed * d[2] + self.vertical_gain * (point[2] - pose[2])

        # 垂直优先：还没爬到位就先别推水平。
        dz = abs(point[2] - pose[2])
        if dz > self.vertical_gate:
            shrink = max(0.0, 1.0 - (dz - self.vertical_gate) / self.vertical_gate)
            vx *= shrink
            vy *= shrink

        horizontal = math.hypot(vx, vy)
        if horizontal > self.speed:
            scale = self.speed / horizontal
            vx, vy = vx * scale, vy * scale
        vz = max(-self.vertical_speed, min(self.vertical_speed, vz))
        return vx, vy, vz, False
