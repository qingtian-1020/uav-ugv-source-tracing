#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""velocity_trim -- 在执行层之前补一圈速度闭环，让「实测速度」跟住「指令速度」。

为什么需要这一层
----------------
两个平台的执行层都是**开环标定**，标定值和真实机器人对不上：

· 狗（unitree_guide_controller）
  控制器的 trot_vx_max=1.12（真源 go2_description/config/gazebo.yaml）是
  "杆量满格对应 1.12 m/s"的**期望值**，而 FeetEndCalc 的落脚前馈把指令速度
  乘上 reach=(1-phase)*t_swing+t_stance/2 再限幅 0.10 m，实际落点与理论不
  一致。实测逐档 6 s 稳态：指令 0.3->0.332、0.7->0.795、0.9->0.947、
  1.0->1.129、1.1->1.209，比例 1.05~1.13，是**系统性**超前。
  只要还走开环，换个速度、换个地面摩擦就换一个比例，调一个常数修不掉。

· 机（MulticopterVelocityControl）
  自带速度环，但它对抗的是 4 m/s 西南风，风一变残差就变。

反馈量为什么不能用「机体系速度投影」
------------------------------------
第一版就是这么写的，结果是**反向加压把狗推翻**（0.7 档 roll 3.14）。
原因：狗的步态本来就让身体在周期内前后+横向振荡（一个摆动周期 0.152 s，
实测机体系 x 速度在 -0.1~+0.6 之间摆），再用 yaw 把世界速度投影到"机头
方向"，会同时把偏航漂移和横摆折进来 —— 狗原地打转时投影≈0，闭环以为
"完全没动"，于是把指令一路加到 1.04 m/s 把狗推翻了。

所以这里只认一个量：**世界系速度在指令方向（世界系）上的投影**。
指令方向 = 机体系指令按当前 yaw 旋到世界系。它回答了唯一该问的问题：
"沿你要去的方向，实际走了多快"。侧向残差与偏航漂移不归本层管——
那是 click_nav 的航向和姿态环的事，硬掺进来只会互相打架。

时间尺度为什么这么慢
--------------------
狗的摆动周期 0.38 s，测速必须跨过整个周期才有意义，否则 PI 就在步态频率
上抖。所以差分窗口 0.45 s + 2 Hz 低通，闭环带宽压到 0.3 Hz 以下：**只修
稳态偏差，不追瞬态**。这也正好是需求——用户要的是"稳态速度等于指令"。

安全层
    · 输入超时（0.4 s）立刻零速。本层在执行层上游，它不肯停就没人能停。
    · 倾角保护：odom 的 roll/pitch 超阈值时**只允许减速修正**，禁止加压。
      这是第一版翻车的直接教训——错的反馈加上去的速度没人能收回来。
    · 输出变化率限幅，避免阶跃。
    · 指令接近零时清积分。
    · enabled=false 纯透传，用于 A/B 基线。
"""

import collections
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def _rpy_of(q):
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z),
                      1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


class VelocityTrim(Node):
    def __init__(self):
        super().__init__("velocity_trim")
        self.declare_parameter("input_topic", "/b2/cmd_vel_raw")
        self.declare_parameter("output_topic", "/b2/cmd_vel")
        self.declare_parameter("odom_topic", "/b2/odom")
        self.declare_parameter("enabled", True)
        self.declare_parameter("rate", 50.0)
        self.declare_parameter("input_timeout", 0.4)
        # 差分窗口要显著跨过一个完整步态周期（狗 0.38 s）。0.45 s 试过，测出
        # 的速度比"位移/时间"真值还高 6% —— 窗口内的摆动相位仍没被平均掉。
        # 0.8 s ≈ 两个周期，稳态判据才稳定；代价是滞后 0.4 s，闭环带宽 0.2 Hz，
        # 但这层本来只该修稳态偏差，不追瞬态。
        self.declare_parameter("vel_window", 0.80)
        self.declare_parameter("vel_lpf_hz", 1.5)
        self.declare_parameter("kp", 0.45)
        self.declare_parameter("ki", 0.50)
        # 积分上限 = i_limit * 指令速度（相对），再加 i_limit_abs 硬顶。
        # 只写绝对值不行：0.7 档允许 +0.20 已经是 +29%，足够把姿态余量吃光
        # （实测 0.7 档积分冲到 +0.295，横滚从 0.39 涨到 0.47，下一档直接翻）。
        self.declare_parameter("i_limit", 0.20)
        self.declare_parameter("i_limit_abs", 0.16)
        # 换档时冻结积分：ref 阶跃的瞬态误差（实测 0.7 档起步 along 只有
        # 0.354，误差 +0.346）会把积分瞬间顶到上限，等于给整段巡航预置超调。
        # 检测到指令速度跳变就清零并冻结这么久，让速度先走稳再开始积分。
        self.declare_parameter("ref_step", 0.15)
        self.declare_parameter("integ_freeze", 1.50)
        # 修正量上限：比例 + 绝对余量。降速方向给得更宽（减速总是安全的）
        self.declare_parameter("correction_up_ratio", 0.35)
        self.declare_parameter("correction_up_margin", 0.05)
        self.declare_parameter("correction_down_ratio", 0.80)
        # 倾角保护：姿态已经吃力时只许降速。**必须用低通后的倾角**：狗的横滚
        # 在一个步态周期内本来就会摆到 0.3~0.4 rad，拿瞬时峰值判会一直触发，
        # 等于把整层闭环关掉（实测 0.7 档日志每秒都是 TRIP，i 冻在负数）。
        self.declare_parameter("tilt_guard", 0.35)
        self.declare_parameter("tilt_lpf_s", 0.60)
        # 修正量本身的变化速率（m/s^2）。这是整层安全性的关键参数：
        # 实测把修正量直通（只限总幅值）时，0.5 档会翻 —— 开环 0.5 是好的
        # （+7.2%），闭环反而 roll 到 0.71。原因是 0.5 m/s 的步幅刚好在
        # kMaxStep 限幅边界附近，指令再抖一点就变成"限幅/不限幅"来回切换，
        # 步幅跟着抖，姿态就散了。所以修正量必须是"很慢的偏置"，不参与
        # 步态尺度的动力学。0.10 m/s^2 意味着修 0.1 m/s 的偏差要 1 s。
        self.declare_parameter("corr_rate", 0.10)
        # 侧向闭环：把垂直于指令方向的地速压到 0。只对无人机开。
        # 起因：v8 场景 4 m/s 西南风下，uav1 沿向误差 1% 但横向持续漂 0.14 m/s，
        # 0.5 m/s 指令时方向偏了 15° —— 速度"大小"对了，"矢量"没对。
        # 狗不能开：它的横摆是步态固有的（一个周期内前后+左右都在摆），
        # 侧向环会跟步态频率对打。
        self.declare_parameter("side_loop", False)
        self.declare_parameter("kp_side", 0.45)
        self.declare_parameter("ki_side", 0.60)
        self.declare_parameter("i_limit_side", 0.30)
        self.declare_parameter("corr_side_rate", 0.40)
        self.declare_parameter("log_period", 5.0)

        self.in_topic = self.get_parameter("input_topic").value
        self.out_topic = self.get_parameter("output_topic").value
        self.odom_topic = self.get_parameter("odom_topic").value
        self.enabled = bool(self.get_parameter("enabled").value)
        self.rate = float(self.get_parameter("rate").value)
        self.timeout = float(self.get_parameter("input_timeout").value)
        self.window = float(self.get_parameter("vel_window").value)
        self.lpf_hz = float(self.get_parameter("vel_lpf_hz").value)
        self.kp = float(self.get_parameter("kp").value)
        self.ki = float(self.get_parameter("ki").value)
        self.i_limit = float(self.get_parameter("i_limit").value)
        self.i_limit_abs = float(self.get_parameter("i_limit_abs").value)
        self.ref_step = float(self.get_parameter("ref_step").value)
        self.integ_freeze = float(self.get_parameter("integ_freeze").value)
        self.up_ratio = float(self.get_parameter("correction_up_ratio").value)
        self.up_margin = float(self.get_parameter("correction_up_margin").value)
        self.down_ratio = float(self.get_parameter("correction_down_ratio").value)
        self.tilt_guard = float(self.get_parameter("tilt_guard").value)
        self.tilt_lpf_s = float(self.get_parameter("tilt_lpf_s").value)
        self.corr_rate = float(self.get_parameter("corr_rate").value)
        self.side_loop = bool(self.get_parameter("side_loop").value)
        self.kp_side = float(self.get_parameter("kp_side").value)
        self.ki_side = float(self.get_parameter("ki_side").value)
        self.i_limit_side = float(self.get_parameter("i_limit_side").value)
        self.corr_side_rate = float(self.get_parameter("corr_side_rate").value)
        self.log_period = float(self.get_parameter("log_period").value)

        self.dt = 1.0 / max(1.0, self.rate)
        self.ref = [0.0, 0.0, 0.0]
        self.ref_wz = 0.0
        self.ref_stamp = None            # 墙钟：节点可能早于 /clock
        self.samples = collections.deque()   # (t, x, y, z, yaw)
        self.vel = [0.0, 0.0, 0.0]       # 世界系 vx, vy, vz
        self.yaw = 0.0
        self.tilt = 0.0                  # 低通后的 |roll|/|pitch| 峰值
        self.t_odom = None
        self.integ = 0.0
        self.freeze_until = 0.0
        self.last_ref_speed = 0.0
        self.corr_f = 0.0                # 经过速率限幅的实际修正量
        self.corr_side_f = 0.0
        self.integ_side = 0.0
        self.t_log = 0.0
        self.n_cmd = 0
        self.n_odom = 0
        self.tripped = False

        self.pub = self.create_publisher(Twist, self.out_topic, 10)
        self.create_subscription(Twist, self.in_topic, self.on_cmd, 20)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, 20)
        self.timer = self.create_timer(self.dt, self.tick)

        self.get_logger().info(
            f"velocity_trim: {self.in_topic} -> {self.out_topic} "
            f"(odom={self.odom_topic} enabled={self.enabled} "
            f"kp={self.kp} ki={self.ki} window={self.window}s)")

    # ---------------- 回调 ----------------
    def on_cmd(self, msg):
        vx = float(msg.linear.x)
        vy = float(msg.linear.y)
        speed = math.hypot(vx, vy)
        # 换档/换向：旧积分对新指令没有意义，清零并冻结一段，等速度走稳。
        if abs(speed - self.last_ref_speed) > self.ref_step:
            self.integ = 0.0
            self.freeze_until = time.monotonic() + self.integ_freeze
        self.last_ref_speed = speed
        self.ref = [vx, vy, float(msg.linear.z)]
        # 角速度原样透传。这一层只做"沿指令方向的速度补差"，不参与转向；
        # 曾经每帧新建 Twist() 只写 linear，把 wz 静默清成 0，表现是
        # 狗在 DogMotion 的 turn 相位里原地站满 30 s 被判卡死。
        self.ref_wz = float(msg.angular.z)
        self.ref_stamp = time.monotonic()
        self.n_cmd += 1

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if not (math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)):
            return
        now = time.monotonic()
        roll, pitch, yaw = _rpy_of(msg.pose.pose.orientation)
        self.yaw = yaw
        tilt_now = max(abs(roll), abs(pitch))
        dt_o = 0.05 if self.t_odom is None else max(1e-3, min(0.5, now - self.t_odom))
        self.t_odom = now
        a_t = 1.0 - math.exp(-dt_o / max(1e-3, self.tilt_lpf_s))
        self.tilt += a_t * (tilt_now - self.tilt)
        self.samples.append((now, p.x, p.y, p.z, yaw))
        self.n_odom += 1
        horizon = self.window + 1.0
        while len(self.samples) > 4 and now - self.samples[0][0] > horizon:
            self.samples.popleft()
        self._update_vel(now)

    def _update_vel(self, now):
        if len(self.samples) < 3:
            return
        newest = self.samples[-1]
        oldest = None
        for s in self.samples:
            if now - s[0] >= self.window:
                oldest = s
            else:
                break
        if oldest is None or newest[0] - oldest[0] < 1e-3:
            return
        dts = newest[0] - oldest[0]
        vx = (newest[1] - oldest[1]) / dts
        vy = (newest[2] - oldest[2]) / dts
        vz = (newest[3] - oldest[3]) / dts
        a = 1.0 - math.exp(-2.0 * math.pi * self.lpf_hz * self.dt)
        self.vel[0] += a * (vx - self.vel[0])
        self.vel[1] += a * (vy - self.vel[1])
        self.vel[2] += a * (vz - self.vel[2])

    # ---------------- 主循环 ----------------
    def tick(self):
        now = time.monotonic()
        out = Twist()
        out.angular.z = self.ref_wz
        stale = self.ref_stamp is None or (now - self.ref_stamp) > self.timeout
        if stale:
            self.integ = 0.0
            self.corr_f = 0.0
            # 指令过期时必须连转向一起归零，否则狗会带着最后一拍的 wz 一直转。
            out.angular.z = 0.0
            self.pub.publish(out)
            return
        if not self.enabled:
            out.linear.x, out.linear.y, out.linear.z = self.ref
            self.pub.publish(out)
            return

        rx, ry, rz = self.ref
        speed = math.hypot(rx, ry)
        if speed < 0.02 and abs(rz) < 0.02:
            self.integ = 0.0
            self.corr_f = 0.0
            self.pub.publish(out)
            self._maybe_log(now, 0.0, 0.0)
            return

        # 指令方向旋到世界系（机体系 -> 世界系），只关心"沿这个方向走了多快"
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        if speed > 1e-6:
            dx, dy = c * rx - s * ry, s * rx + c * ry
            v_along = (self.vel[0] * dx + self.vel[1] * dy) / speed
            # 侧向：单位方向逆时针 90°，正值表示实际速度往这一侧偏
            v_side = (-self.vel[0] * dy + self.vel[1] * dx) / speed
        else:
            v_along = v_side = 0.0
        err_along = speed - v_along
        err_z = rz - self.vel[2]

        # 倾角保护：姿态已经吃力时只许减速，不许加压
        self.tripped = self.tilt > self.tilt_guard
        corr = self.kp * err_along + self.integ
        if self.tripped:
            corr = min(corr, 0.0)

        hi = self.up_ratio * speed + self.up_margin
        lo = -self.down_ratio * speed
        corr = max(lo, min(hi, corr))

        # 条件积分 + 换档冻结：输出已经顶在上限、且误差还同向时再积分没有
        # 任何作用，只会把积分留在高位造成下一段超调。
        at_hi = corr >= hi - 1e-9 and err_along > 0
        at_lo = corr <= lo + 1e-9 and err_along < 0
        if now >= self.freeze_until and not at_hi and not at_lo:
            self.integ += self.ki * err_along * self.dt
        i_cap = min(self.i_limit_abs, self.i_limit * max(speed, 0.05))
        self.integ = max(-i_cap, min(i_cap, self.integ))
        if self.tripped:
            self.integ = min(self.integ, 0.0)

        # 垂直只做 P：起飞/降落是短程，风对竖直方向的稳态影响远小于水平，
        # 加积分会在触地瞬间堆出很大的下沉指令。
        corr_z = 0.0
        if abs(rz) > 0.02:
            corr_z = max(-0.9 * abs(rz), min(0.35 * abs(rz) + 0.05,
                                            self.kp * err_z))

        # 修正量本身走速率限幅。ref 直通，不跟修正量抢时间常数：
        # 把整条指令做斜坡会让"换档"和"补偏差"耦合，实测 0.5 档就是
        # 这样被搞翻的（开环 0.5 是好的，闭环反而横摆）。
        d = corr - self.corr_f
        lim = self.corr_rate * self.dt
        self.corr_f += max(-lim, min(lim, d))

        # 侧向修正：把横漂压到 0。输出仍是机体系，沿向与侧向正交叠加，
        # 侧向修正不会改变已经调准的沿向速度。
        corr_side = 0.0
        if self.side_loop and speed > 1e-6:
            # 符号必须和纵向一致：积分累的是"负侧向误差"（即需要的修正量），
            # 比例项也必须带同一个负号。写成 -(kp*v_side + integ) 会让两项
            # 互相抵消再反转 —— 实测横漂从 0.139 涨到 0.297 m/s，就是正反馈。
            self.integ_side += self.ki_side * (-v_side) * self.dt
            self.integ_side = max(-self.i_limit_side,
                                  min(self.i_limit_side, self.integ_side))
            want = -self.kp_side * v_side + self.integ_side
            want = max(-0.6 * speed, min(0.6 * speed, want))
            d2 = want - self.corr_side_f
            lim2 = self.corr_side_rate * self.dt
            self.corr_side_f += max(-lim2, min(lim2, d2))
            corr_side = self.corr_side_f
        else:
            self.integ_side = 0.0
            self.corr_side_f = 0.0

        if speed > 1e-6:
            ux, uy = rx / speed, ry / speed
            mag = speed + self.corr_f
            vx = mag * ux - corr_side * uy
            vy = mag * uy + corr_side * ux
        else:
            vx = vy = 0.0
        vz = rz + corr_z

        out.linear.x, out.linear.y, out.linear.z = vx, vy, vz
        self.pub.publish(out)
        self._maybe_log(now, speed, err_along, v_along)

    def _maybe_log(self, now, speed, err, v_along=0.0):
        if self.log_period <= 0 or now - self.t_log < self.log_period:
            return
        self.t_log = now
        flag = " TRIP" if self.tripped else ""
        self.get_logger().info(
            f"trim: ref={speed:.3f} along={v_along:.3f} err={err:+.3f} "
            f"corr={self.corr_f:+.3f} side={self.corr_side_f:+.3f} i={self.integ:+.3f} "
            f"tilt={self.tilt:.2f}{flag} cmd={self.n_cmd} odom={self.n_odom}")


def main():
    rclpy.init()
    node = VelocityTrim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
