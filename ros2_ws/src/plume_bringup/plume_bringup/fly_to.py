#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""fly_to.py -- 闭环飞向一个航点并悬停采样（命令行工具）。

为什么需要它
    /uav/cmd_vel 是**速度**指令且会被保持，手工用 `gz topic` 发一次就等于
    "以该速度一直飞"，加上每条 gz 命令约 1 s 的启动开销，开环时序根本对不
    上——实测会把飞机推到围墙外面去。本工具用 /uav/odom 做闭环 P 控制，
    到达后自动悬停，供粒子滤波积累采样。

坐标系（实测结论，不要改）
    cmd_vel 的线速度**水平分量是机体系**，z 是世界竖直。所以世界系速度要先
    旋转到机体系：
        vx_b =  cos(yaw)·vx + sin(yaw)·vy
        vy_b = -sin(yaw)·vx + cos(yaw)·vy
    判别实验：yaw=162° 时发 y=+1，飞机沿世界系 -y 移动 3.9 m。

安全（三层，缺一不可）
    1. 物理/几何约束：航点与实时位置都被夹在 geofence 内（默认 3~97 m，
       高度 1~22 m），建筑最高 7.2 m，超出即夹紧；
    2. 软件约束：速度上限、失联（>3 s 无 odom）立即发零速度；
    3. 可中断：Ctrl-C 会先**自动降落**再退出（见下面的坑）。

退出时必须降落，不能只发零速（实测教训）
    MulticopterVelocityControl 是**速度环**：发零速等于"以 0 地速悬停"，
    但控制器不补偿风。场里是 4 m/s 西南风，零速悬停实测 30 s 漂 5 m，
    一分钟就飘出北围墙（y>100），GADEN 随即刷 "outside the environment"。
    所以 dwell 结束 / Ctrl-C / 异常退出，一律走 land()：主动 -0.6 m/s
    降到 0.9 m 以下再发零速。参数 land_on_exit:=0 可关掉（回到旧行为）。

用法
    ros2 run plume_bringup fly_to --ros-args -p target:="30,95" -p altitude:=6.0
    ros2 run plume_bringup fly_to --ros-args -p target:="30,95" -p dwell:=90.0
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from std_msgs.msg import Bool

DYN = ParameterDescriptor(dynamic_typing=True)


class FlyTo(Node):

    def __init__(self):
        super().__init__("fly_to")
        d = self.declare_parameter

        # 数值参数一律用 dynamic_typing 声明：命令行写 -p dwell:=18 传进来的是
        # INTEGER，若默认值是 45.0（DOUBLE），rclpy 会在 declare_parameter 阶段
        # 直接抛 InvalidParameterTypeException，进程连一行日志都不打就退出
        # （本项目踩过：测试里飞控"静默不飞"）。动态类型后统一 float() 收口。
        def num(name, default):
            self.declare_parameter(name, default, DYN)
            return float(self.get_parameter(name).value)

        d("target", "30,95")
        self.dwell = num("dwell", 45.0)
        self.tz_in = num("altitude", 6.0)
        self.vmax = num("speed", 1.2)
        self.kxy = num("kxy", 0.8)
        self.kz = num("kz", 1.0)
        self.tol = num("tol_xy", 1.0)
        d("odom_topic", "/uav/odom")
        d("cmd_topic", "/uav/cmd_vel")
        d("enable_topic", "/uav/enable")
        d("x_lim", "3,97")
        d("y_lim", "3,97")
        d("z_lim", "1.0,22.0")

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        tx, ty = (float(v) for v in str(g("target")).split(","))
        self.xl = [float(v) for v in str(g("x_lim")).split(",")]
        self.yl = [float(v) for v in str(g("y_lim")).split(",")]
        self.zl = [float(v) for v in str(g("z_lim")).split(",")]

        # 第 1 层：航点几何夹紧
        self.tx = min(max(tx, self.xl[0]), self.xl[1])
        self.ty = min(max(ty, self.yl[0]), self.yl[1])
        self.tz = min(max(self.tz_in, self.zl[0]), self.zl[1])

        self.pos = None
        self.yaw = 0.0
        self.t_odom = 0.0
        self.phase = "climb"
        self.t_dwell = None
        self.t0 = time.time()
        # 任务超时：撞墙时 P 控制永远到不了目标，必须有人踩刹车
        self.abort_after = num("abort_after", 300.0)
        # 退出时自动降落（见文件头"退出时必须降落"）。0 = 关闭。
        self.land_on_exit = num("land_on_exit", 1.0)
        self.land_speed = num("land_speed", 0.6)
        self._landing = False
        self._hist = []
        self.rc = 0

        self.pub = self.create_publisher(Twist, str(g("cmd_topic")), 10)
        self.pub_en = self.create_publisher(Bool, str(g("enable_topic")), 10)
        self.create_subscription(Odometry, str(g("odom_topic")),
                                 self.on_odom, 10)
        self.create_timer(0.1, self.tick)
        self.get_logger().info(
            "fly_to: target=(%.1f, %.1f, %.1f) vmax=%.1f dwell=%.0fs "
            "geofence x%s y%s z%s"
            % (self.tx, self.ty, self.tz, self.vmax, self.dwell,
               self.xl, self.yl, self.zl))

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pos = (p.x, p.y, p.z)
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.t_odom = time.time()

    def _cmd(self, vx_w, vy_w, vz):
        vx = max(-self.vmax, min(self.vmax, vx_w))
        vy = max(-self.vmax, min(self.vmax, vy_w))
        vz = max(-1.5, min(1.5, vz))
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        tw = Twist()
        tw.linear.x = float(c * vx + s * vy)     # 机体系
        tw.linear.y = float(-s * vx + c * vy)
        tw.linear.z = float(vz)                  # 世界竖直
        self.pub.publish(tw)

    def tick(self):
        en = Bool()
        en.data = True
        self.pub_en.publish(en)

        # 降落阶段由 land() 独占 cmd_vel，定时器必须让路，否则 dwell 的
        # 位置保持会覆盖下降指令（表现为"一直在降却降不下去"）。
        if self._landing:
            return

        if self.pos is None:
            return
        # 第 2 层：失联保护
        if time.time() - self.t_odom > 3.0:
            self.pub.publish(Twist())
            self.get_logger().warn("odom lost > 3 s, holding zero velocity",
                                   throttle_duration_sec=5.0)
            return

        x, y, z = self.pos
        # --- 第 2.5 层：任务超时 + 卡死检测（都是踩刹车，不是继续飞）---
        if time.time() - self.t0 > self.abort_after:
            self._abort("trip time %.0fs > %.0fs"
                        % (time.time() - self.t0, self.abort_after))
        self._hist.append((time.time(), x, y))
        while len(self._hist) > 1 and \
                time.time() - self._hist[0][0] > 12.0:
            self._hist.pop(0)
        if self.phase == "cruise" and len(self._hist) >= 2 and \
                time.time() - self._hist[0][0] > 11.0 and \
                math.hypot(x - self._hist[0][1],
                           y - self._hist[0][2]) < 0.5:
            self._abort("stuck: moved < 0.5 m in 12 s (obstacle?)")
        z_ref = self.tz if self.phase != "climb" else self.tz
        if self.phase == "climb":
            if abs(z - z_ref) < 0.6:
                self.phase = "cruise"
                self.get_logger().info("altitude reached %.1f m, cruising" % z)
            else:
                self._cmd(0.0, 0.0, self.kz * (z_ref - z))
                return

        if self.phase == "cruise":
            ex, ey = self.tx - x, self.ty - y
            dist = math.hypot(ex, ey)
            if dist < self.tol:
                self.phase = "dwell"
                self.t_dwell = time.time()
                self.get_logger().info("on station (%.1f, %.1f, %.1f), dwell %.0fs"
                                       % (x, y, z, self.dwell))
            else:
                self._cmd(self.kxy * ex, self.kxy * ey,
                          self.kz * (z_ref - z))
                return

        # dwell：**位置保持**，不是发零速度。
        # 教训：4 m/s 西南风下速度环有约 0.2 m/s 稳态残差，发零速度悬停 55 s
        # 会被吹走 11 m（实测从 (29,92) 漂到 (38,100)，直接出了北围墙，
        # GADEN 随即刷 "outside the environment" 错误）。这里保持增益 0.6，
        # 稳态误差约 0.2/0.6 ≈ 0.33 m。
        ex, ey = self.tx - x, self.ty - y
        self._cmd(0.6 * ex, 0.6 * ey, self.kz * (z_ref - z))
        # dwell < 0 表示"无限悬停"：给演示/长时间采样用，Ctrl-C 时才降落。
        if self.dwell >= 0 and time.time() - self.t_dwell > self.dwell:
            self.pub.publish(Twist())
            self.get_logger().info("dwell finished at (%.1f, %.1f, %.1f)"
                                   % (x, y, z))
            raise SystemExit(0)

    def _abort(self, why):
        """踩刹车并带非零退出码，让上层脚本能看出是失败而不是正常结束。"""
        self.pub.publish(Twist())
        self.rc = 2
        self.get_logger().error("fly_to ABORT: %s -- holding, rc=2" % why)
        raise SystemExit(2)

    def hold(self):
        self.pub.publish(Twist())

    def land(self, timeout=45.0):
        """主动降到地面再退出。

        只发零速是不够的：速度环不补偿风，零速悬停会随风漂（实测 4 m/s
        西南风下每分钟漂 5 m 以上，最终飘出北围墙）。
        """
        if self.pos is None:
            self.pub.publish(Twist())
            return
        self._landing = True
        t0 = time.time()
        last_z = self.pos[2]
        self.get_logger().info("landing from z=%.2f (-%.1f m/s)"
                               % (last_z, self.land_speed))
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.pos is not None:
                last_z = self.pos[2]
                # 下降时保持水平位置：只发 z 的话风会把飞机在 10 s 里吹偏
                # 约 2 m（实测 z 6->0.9 期间漂了 1.9 m），落地就到不了原点了。
                ex, ey = self.tx - self.pos[0], self.ty - self.pos[1]
            else:
                ex, ey = 0.0, 0.0
            if last_z < 0.9:
                break
            if time.time() - self.t_odom > 3.0:      # odom 丢了就别瞎降
                self.get_logger().warn("odom lost during landing, stop")
                break
            self._cmd(0.6 * ex, 0.6 * ey, -self.land_speed)
            time.sleep(0.05)
        # 触地后连续发零速，让速度环归零
        for _ in range(30):
            self.pub.publish(Twist())
            time.sleep(0.03)
        self.get_logger().info("landed at z~%.2f" % last_z)
        self._landing = False


def main(args=None):
    rclpy.init(args=args)
    node = FlyTo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        try:
            if node.land_on_exit > 0:
                node.land()
            else:
                node.hold()
        except Exception:            # noqa: BLE001
            pass
        node.destroy_node()
        rclpy.try_shutdown()
    return node.rc


if __name__ == "__main__":
    main()
