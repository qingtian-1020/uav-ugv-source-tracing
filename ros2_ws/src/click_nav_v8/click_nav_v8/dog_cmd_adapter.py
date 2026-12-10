#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""dog_cmd_adapter -- /b2/cmd_vel  <->  unitree_guide_controller 的 /control_input

为什么需要这一层
----------------
改造前狗是 gazebo 里的一个 System 插件（go2_gait_gz），直接订阅 /b2/cmd_vel。
改造后走仓库那套 ros2_control：控制器只认
    control_input_msgs/msg/Inputs {command, lx, ly, rx, ry}
而且它的速度是"归一化杆量"——ly=1 表示跑满 trot_vx_max，不是 1 m/s。
所以点击导航 / sensor_suite 那侧一行都不用改：这里替它们把
    m/s  ->  归一化杆量
    rad/s ->  归一化杆量
再加上仓库 click_navigation.py 里那段"起立脉冲"，狗才会从瘫在地上变成小跑。

起立时序（照抄仓库，别自己发明）
--------------------------------
控制器 FSM：passive(1) -2-> fixed_down(2) -2-> fixed_stand(3) -4-> trotting(5)
    · 只有 fixed_stand 接受 4；在 fixed_down 发 4 会被忽略（checkChange 里只认 1/2）
    · fixed_stand 收到 2 会退回 fixed_down —— 所以"持续发 2"会把狗按在地上
    · 因此必须按当前 fsm 决定发什么，而不是每 0.3 s 盲发一次
当前 fsm 从 /trot_state（Float64MultiArray）的 data[4] 读，由控制器自己发布。

符号约定
--------
    ly = vx / vx_max
    lx = -vy / vy_max          （仓库 send_dog 的方向）
    rx = -wz / yaw_max         （StateTrotting: target_yaw = -invNormalize(rx)）

航向闭环（不是可选项）
----------------------
仓库的 StateTrotting 只把 wz 积进 yaw_cmd_ 决定落脚朝���，**没有任何偏航
反馈**；真机上操作员在环会自己补杆。无人值守时实测原地 trot 就积累出约
0.05 rad/s 的偏航漂移（40 s 累计 -1.85 rad），走直线表现为持续横漂，最后
侧翻。所以这一层必须自带一个慢速航向环：没有转弯指令时把 yaw 拉回参考值。
增益 1.10、限幅 0.22 rad/s，比 gait 周期（0.38 s）慢一档，免得和摆动腿共振。
转弯指令（|wz|>0.05）时不修正、只把它积分进参考值——转弯交给上层 click_nav，
两环同向叠加不会打架。
"""

import math
import time

import rclpy
from control_input_msgs.msg import Inputs
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

FSM_PASSIVE = 1
FSM_FIXEDDOWN = 2
FSM_FIXEDSTAND = 3
FSM_TROTTING = 5


class DogCmdAdapter(Node):
    def __init__(self):
        super().__init__("dog_cmd_adapter")
        # **必须与控制器生效的 trot_vx_max 一致**（真源在
        # go2_description/config/gazebo.yaml，实测 ros2 param get 读到 1.12）。
        # 这里曾写 1.10，与控制器差 1.8%，等于给所有速度指令预置了一个
        # 系统性比例偏置。运行时用 `ros2 param get /unitree_guide_controller
        # trot_vx_max` 核对。
        self.declare_parameter("vx_max", 1.12)
        self.declare_parameter("vy_max", 0.20)
        # 步态真实的最大偏航角速度，必须用它做归一化。原来写 0.60，launch 里又
        # 覆盖成 0.90 —— 实测指令 0.10 rad/s 只转出 0.065，反推满杆只有约
        # 0.585 rad/s（0.111*0.585=0.065）。0.90 等于把所有转向指令打 65 折，
        # 叠加上下游的 brake→turn 相位机，180° 掉头会从 45 s 拖到 100 s 以上。
        self.declare_parameter("yaw_max", 0.585)
        self.declare_parameter("cmd_timeout", 0.5)
        self.declare_parameter("rate", 50.0)
        self.declare_parameter("autostart", True)
        # 出生后先等一会儿再起立：狗是用 ros_gz_sim create 从 0.33 m 放到地面的，
        # 落稳需要约 1 s。若落地瞬间就发 command=2（PASSIVE->FIXEDDOWN），
        # FIXEDDOWN 会在空中收腿，落地姿态变得不可控，实测有概率直接倒扣
        # （roll -3.13），而倒扣之后 FIXEDSTAND 四条腿朝上永远站不起来，
        # FSM 就在 stand/trot 之间每 1.8 s 空转一次。
        self.declare_parameter("start_delay", 1.5)
        # 航向闭环开关。旧实现（gz_plugin）没有这一层却能跑 1.0 m/s，
        # 而加上它之后实测 0.5 m/s 就翻（0.3 档 |roll|max 已经 0.282）：
        # 无转弯指令时它持续输出 ±0.22 rad/s 的修正，等于让狗边走边轻微
        # 转向，横向摆幅被放大。默认关掉，需要时再打开对比。
        self.declare_parameter("heading_loop", False)
        self.vx_max = float(self.get_parameter("vx_max").value)
        self.vy_max = float(self.get_parameter("vy_max").value)
        self.yaw_max = float(self.get_parameter("yaw_max").value)
        self.timeout = float(self.get_parameter("cmd_timeout").value)
        self.autostart = bool(self.get_parameter("autostart").value)
        self.start_delay = float(self.get_parameter("start_delay").value)
        self.heading_loop = bool(self.get_parameter("heading_loop").value)
        # 用单调墙钟而不是仿真时钟：节点起来时 /clock 可能还没发布，
        # get_clock() 会先返回 0 再突然跳变，延迟就失效了。
        self.t_boot = time.monotonic()

        self.fsm = 0
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.stamp = None
        self.started = False

        # 航向闭环状态
        self.yaw_now = None
        self.yaw_hold = None
        self.yaw_correction = 0.0
        rate = float(self.get_parameter("rate").value)
        self.dt = 1.0 / max(1.0, rate)

        self.pub = self.create_publisher(Inputs, "/control_input", 10)
        self.create_subscription(Twist, "/b2/cmd_vel", self.on_cmd, 10)
        self.create_subscription(Float64MultiArray, "/trot_state", self.on_fsm, 10)
        self.timer = self.create_timer(self.dt, self.tick)
        self.get_logger().info(
            "dog_cmd_adapter: /b2/cmd_vel -> /control_input "
            f"(vx_max={self.vx_max} yaw_max={self.yaw_max})")

    # ---------- 回调 ----------
    def on_cmd(self, msg):
        self.vx = float(msg.linear.x)
        self.vy = float(msg.linear.y)
        self.wz = float(msg.angular.z)
        self.stamp = self.get_clock().now()

    def on_fsm(self, msg):
        # data[4] = current_state_ 的枚举值：1 passive / 2 fixeddown /
        #           3 fixedstand / 5 trotting
        # data[0] = 估计器把的 yaw，航向闭环用它
        if len(msg.data) >= 5:
            self.fsm = int(round(msg.data[4]))
        if len(msg.data) >= 1:
            self.yaw_now = float(msg.data[0])

    # ---------- 航向闭环 ----------
    def yaw_control(self, wz):
        """把一个 wz 指令变成带航向保持的 wz。返回 (wz_eff, correction)。"""
        if not self.heading_loop or self.yaw_now is None:
            return wz, 0.0
        if self.yaw_hold is None:
            self.yaw_hold = self.yaw_now
        if abs(wz) > 0.05:
            # 主动转弯：只积分参考值，不修正
            self.yaw_hold += wz * self.dt
            self.yaw_correction = 0.0
        else:
            err = self.yaw_hold - self.yaw_now
            err = math.atan2(math.sin(err), math.cos(err))
            self.yaw_correction = max(-0.22, min(0.22, 1.10 * err))
        wz_eff = max(-self.yaw_max, min(self.yaw_max, wz + self.yaw_correction))
        return wz_eff, self.yaw_correction

    # ---------- 主循环 ----------
    def tick(self):
        out = Inputs()
        if not self.autostart:
            out.command = 0
            self.pub.publish(out)
            return

        # 落地缓冲：先让狗在 PASSIVE 静置 start_delay 秒再起立，见参数注释。
        if self.start_delay > 0.0:
            if time.monotonic() - self.t_boot < self.start_delay:
                out.command = 0
                self.pub.publish(out)
                return

        if self.fsm != FSM_TROTTING:
            # 起立：按当前状态只发该状态接受的命令
            if self.fsm == FSM_FIXEDSTAND:
                out.command = 4          # 站 -> 小跑
            elif self.fsm in (FSM_PASSIVE, FSM_FIXEDDOWN):
                out.command = 2          # 趴 -> 站（两步：趴->蹲->站）
            else:
                out.command = 0
            self.pub.publish(out)
            return

        if not self.started:
            self.started = True
            self.get_logger().info("dog_cmd_adapter: 已进入 trot，开始转发速度")

        # 指令超时 = 停车但不退出 trot（退出 trot 要重新起立，溯源任务里没必要）
        if self.stamp is None or (self.get_clock().now() - self.stamp).nanoseconds * 1e-9 > self.timeout:
            self.vx = self.vy = self.wz = 0.0

        out.command = 4
        wz_eff, _corr = self.yaw_control(self.wz)
        out.ly = self.vx / max(1e-3, self.vx_max)
        out.lx = -self.vy / max(1e-3, self.vy_max)
        out.rx = -wz_eff / max(1e-3, self.yaw_max)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = DogCmdAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
