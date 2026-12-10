#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""verify_all.py —— 全链路运行态验证（场景必须已经在跑）

验的是「用户点下去会发生什么」，不是「代码有没有语法错」：
  1. 网页/网关   8765 主页、/api/registry、三平台 /api/status、/api/map
  2. RViz        进程/窗口、配置静态核对（Path=0、SlamMap 关、背景 220;228;235）、TF 链
  3. Gazebo      server/gui 进程、/clock 与 /plume/viz 频率、gz 版本
  4. 读数        /<p>/gas_meas 三台、/odor_value 真值、/wind_value、读数一致性
  5. 运动        狗：180° 掉头 + 到达误差 + 倾角峰值；无人机：竖直起飞后再水平
  6. 批量采样    一次 /odor_value 调用 8181 点（101x81@1 m），测峰值/覆盖率/耗时

用法：
    python3 _tests/verify_all.py --scene v4
    python3 _tests/verify_all.py --scene v4 --skip-motion      # 只验静态链路
退出码 = 失败项数（0 = 全通过）
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray

PORTS = {"b2": 8766, "uav1": 8767, "uav2": 8768}
KINDS = {"b2": "dog", "uav1": "drone", "uav2": "drone"}
HOME = Path(os.path.expanduser("~/uav_dog_plume"))

# 场景常量：源格必须落在格心（GADEN trunc 取整，贴壁会静默 0 ppm）
SCENES = {
    "v4": dict(bounds=(-50.0, 50.0, -40.0, 40.0), z=0.5,
               src=(22.0, -20.0, 0.5), dog_z=0.5, cmax=2000),
    "v8": dict(bounds=(-50.0, 50.0, -50.0, 50.0), z=0.6,
               src=(8.0, 22.0, 0.6), dog_z=0.6, cmax=3000),
}


# ---------------------------------------------------------------- 结果记录
class Report:
    def __init__(self):
        self.ok = []
        self.bad = []
        self.warn = []

    def OK(self, msg):
        print("  [ OK ] %s" % msg, flush=True)
        self.ok.append(msg)

    def FAIL(self, msg):
        print("  [FAIL] %s" % msg, flush=True)
        self.bad.append(msg)

    def WARN(self, msg):
        print("  [WARN] %s" % msg, flush=True)
        self.warn.append(msg)

    def head(self, title):
        print("\n== %s ==" % title, flush=True)


# ---------------------------------------------------------------- HTTP 小工具
def http(url, payload=None, timeout=5.0):
    """返回 (status_code, body_bytes)。payload 非空则 POST JSON。"""
    if payload is not None:
        req = urllib.request.Request(
            url, data=json.dumps(payload).encode(),
            headers={"Content-Type": "application/json"}, method="POST")
    else:
        req = urllib.request.Request(url)
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return resp.status, resp.read()
    except urllib.error.HTTPError as exc:
        return exc.code, exc.read()
    except Exception as exc:                       # noqa: BLE001
        return 0, str(exc).encode()


def get_json(url, timeout=5.0):
    code, body = http(url, timeout=timeout)
    if code != 200:
        return None, "HTTP %s %s" % (code, body[:120].decode("utf-8", "replace"))
    try:
        return json.loads(body), ""
    except Exception as exc:                       # noqa: BLE001
        return None, "JSON 解析失败：%s" % exc


def post_json(url, payload, timeout=6.0):
    code, body = http(url, payload, timeout=timeout)
    try:
        data = json.loads(body)
    except Exception:                              # noqa: BLE001
        data = {"raw": body[:200].decode("utf-8", "replace")}
    return code, data


def status_of(name):
    return get_json("http://127.0.0.1:%d/api/status" % PORTS[name])[0]


# ---------------------------------------------------------------- 数学
def yaw_of(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def tilt_deg(q):
    x, y, z, w = q
    up_z = 1.0 - 2.0 * (x * x + y * y)            # R*(0,0,1) 的 z 分量
    return math.degrees(math.acos(max(-1.0, min(1.0, up_z))))


def wrap_pi(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


# ---------------------------------------------------------------- ROS 节点
class Probe(Node):
    def __init__(self):
        super().__init__("verify_all_probe")
        self.odom = {}
        for name in PORTS:
            self.create_subscription(
                Odometry, "/%s/odom" % name,
                lambda msg, n=name: self._on_odom(n, msg), 20)
        self.gas = {}
        self._gas_subs = {}
        self.service_names = {}

    def _on_odom(self, name, msg):
        p, o = msg.pose.pose.position, msg.pose.pose.orientation
        self.odom[name] = dict(
            t=time.monotonic(), x=p.x, y=p.y, z=p.z,
            q=(o.x, o.y, o.z, o.w))

    def ensure_gas(self, name):
        if name in self._gas_subs:
            return
        self.gas[name] = []
        self._gas_subs[name] = self.create_subscription(
            Float32MultiArray, "/%s/gas_meas" % name,
            lambda msg, n=name: self.gas[n].append(
                (time.monotonic(), list(msg.data))), 20)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_odom(self, seconds=8.0):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if len(self.odom) >= len(PORTS):
                return True
        return len(self.odom) >= len(PORTS)

    def count_msgs(self, topic, seconds=6.0):
        """按话题实际类型临时订阅，数 N 秒内的条数 → 频率。类型拿不到返回 None。"""
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from rosidl_runtime_py.utilities import get_message
        types = dict(self.get_topic_names_and_types()).get(topic) or []
        if not types:
            return None
        qos = QoSProfile(depth=100,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        box = {"n": 0}
        sub = self.create_subscription(
            get_message(types[0]), topic,
            lambda m: box.__setitem__("n", box["n"] + 1), qos)
        self.spin(seconds)
        self.destroy_subscription(sub)
        return box["n"] / seconds


# ---------------------------------------------------------------- 1. 网页 / 网关
def phase_web(rep, scene):
    rep.head("1. 网页与网关（8765 聚合页 + 8766/8767/8768 平台 API）")
    code, body = http("http://127.0.0.1:8765/")
    if code == 200 and len(body) > 2000:
        rep.OK("8765 主页 HTTP 200（%d 字节）" % len(body))
    else:
        rep.FAIL("8765 主页 HTTP %s（%d 字节）" % (code, len(body)))
    if b"api/status" in body or b"/api/map" in body:
        rep.OK("主页内含平台 API 调用（前端能取到地图/状态）")
    else:
        rep.FAIL("主页里找不到 api/status，前端可能连不上平台")

    reg, err = get_json("http://127.0.0.1:8765/api/registry")
    if reg is None:
        rep.FAIL("8765 /api/registry 不可用：%s" % err)
        return None
    plats = reg.get("platforms") or {}
    if set(plats) >= set(PORTS):
        rep.OK("/api/registry 平台表 %s" % ", ".join(sorted(plats)))
    else:
        rep.FAIL("/api/registry 平台不全：%s" % sorted(plats))

    map_ids = {}
    for name, port in PORTS.items():
        st, err = get_json("http://127.0.0.1:%d/api/status" % port)
        if st is None:
            rep.FAIL("%s(:%d) /api/status 不可用：%s" % (name, port, err))
            continue
        if not st.get("ready"):
            rep.FAIL("%s ready=false（%s）" % (name, st.get("ready_reason")))
        else:
            age = st.get("pose_age_s")
            rep.OK("%s ready=true  pose_age=%s" % (name, "?" if age is None else "%.2fs" % age))
        map_ids[name] = st.get("map_id", "")
        if not st.get("pose"):
            rep.FAIL("%s 没有位姿" % name)

    if map_ids and len(set(map_ids.values())) > 1:
        rep.FAIL("三平台 map_id 不一致：%s" % map_ids)
    elif map_ids:
        rep.OK("三平台同图 map_id=%s" % list(map_ids.values())[0][:16])

    # 地图切片：网页点选靠它，字段必须自洽（cells_b64 = cells.T 的原始字节）
    z = scene["z"]
    code, body = http("http://127.0.0.1:8766/api/map?z=%.2f" % z)
    if code == 200:
        try:
            import base64
            m = json.loads(body)
            w, h = int(m["width"]), int(m["height"])
            raw = base64.b64decode(m["cells_b64"])
            if len(raw) == w * h:
                rep.OK("/api/map?z=%.2f → %dx%d 格（规划层 z=%.2f，cell=%.2f m）" %
                       (z, w, h, m.get("slice_center", z), float(m["cell"])))
            else:
                rep.FAIL("/api/map 字节数 %d ≠ %dx%d" % (len(raw), w, h))
            vals = set(raw)
            if vals <= {0, 1, 2, 3, 4}:
                rep.OK("/api/map 取值合法 %s" % sorted(vals))
            else:
                rep.FAIL("/api/map 出现非法取值 %s" % sorted(vals))
        except Exception as exc:                   # noqa: BLE001
            rep.FAIL("/api/map 解析失败：%s" % exc)
    else:
        rep.FAIL("/api/map HTTP %s" % code)
    return reg


# ---------------------------------------------------------------- 2. RViz
def phase_rviz(rep, node):
    rep.head("2. RViz（进程 + 窗口 + 配置 + TF 链）")
    n = subprocess.run(["bash", "-lc", "pgrep -fc 'lib/rviz2/rviz2' || true"],
                       capture_output=True, text=True).stdout.strip() or "0"
    if int(n or 0) >= 1:
        rep.OK("rviz2 进程在（%s 个）" % n)
    else:
        rep.FAIL("rviz2 进程不在")

    win = subprocess.run(
        ["bash", "-lc", "xwininfo -root -tree 2>/dev/null | grep -c -- ' - RViz' || true"],
        capture_output=True, text=True).stdout.strip() or "0"
    if int(win or 0) >= 1:
        rep.OK("RViz 窗口已建（xwininfo 命中）")
    else:
        rep.WARN("没抓到 RViz 窗口（DISPLAY=%s；headless 或窗口未建）" % os.environ.get("DISPLAY", "未设"))

    cfg = HOME / "ros2_ws/src/click_nav_v8/rviz/click_nav_v8.rviz"
    if not cfg.exists():
        rep.FAIL("找不到 %s" % cfg)
        return
    text = cfg.read_text(encoding="utf-8", errors="replace")
    layers = len(re.findall(r"^\s*- Class:", text, re.M))
    paths = len(re.findall(r"Class: rviz_default_plugins/Path", text))
    rep.OK("配置共 %d 个显示项，其中 Path（航线）%d 个" % (layers, paths))
    if paths == 0:
        rep.OK("Path 图层 0 个（按用户要求不显示航线）")
    else:
        rep.WARN("Path 图层还有 %d 个，用户要求不显示航线" % paths)

    m = re.search(r"Name: SlamMap[^\n]*\n", text)
    if not m:
        rep.WARN("配置里没有 SlamMap 图层")
    else:
        head = text[:m.end()]
        en = list(re.finditer(r"^\s*Enabled: (\w+)", head, re.M))
        if en and en[-1].group(1) == "false":
            rep.OK("SlamMap(在线建图) 已默认关闭（不刷白点）")
        else:
            rep.FAIL("SlamMap 仍为开启：unknown 占 80%%，浅背景上就是满地白点")

    bg = re.search(r"Background Color: ([0-9; ]+)", text)
    if bg and bg.group(1).strip() == "220; 228; 235":
        rep.OK("背景色 220; 228; 235（对齐上游）")
    else:
        rep.WARN("背景色 = %s（上游为 220; 228; 235）" % (bg.group(1).strip() if bg else "缺"))

    # TF：RViz 里机器人能不能画出来，全看这三条链
    try:
        import tf2_ros
        buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(buf, node)
        node.spin(1.0)
        for target in ("b2/base", "uav1/base_link", "uav2/base_link"):
            hit = None
            for _ in range(20):
                try:
                    hit = buf.lookup_transform("map", target, rclpy.time.Time())
                    break
                except Exception:                  # noqa: BLE001
                    node.spin(0.2)
            if hit is not None:
                t = hit.transform.translation
                rep.OK("TF map→%s (%.2f, %.2f, %.2f)" % (target, t.x, t.y, t.z))
            else:
                rep.FAIL("TF map→%s 查不到（RViz 里该机器人会消失）" % target)
    except Exception as exc:                       # noqa: BLE001
        rep.WARN("TF 检查跳过：%s" % exc)


# ---------------------------------------------------------------- 3. Gazebo
def phase_gz(rep, node):
    rep.head("3. Gazebo（进程 + 仿真钟 + 羽流/雷达出帧）")
    ver = subprocess.run(["bash", "-lc", "gz sim --version 2>/dev/null | head -1"],
                         capture_output=True, text=True).stdout.strip()
    if "8." in ver:
        rep.OK("版本 %s" % ver)
    else:
        rep.WARN("版本读作 %r（本工程要求 gz-sim 8.x）" % ver)

    n_all = int(subprocess.run(["bash", "-lc", "pgrep -fc '^gz sim' || true"],
                               capture_output=True, text=True).stdout.strip() or 0)
    n_gui = int(subprocess.run(["bash", "-lc", "pgrep -fc '^gz sim gui' || true"],
                               capture_output=True, text=True).stdout.strip() or 0)
    if n_all - n_gui >= 1:
        rep.OK("gz sim server 在跑（%d 个；gui %d 个）" % (n_all - n_gui, n_gui))
    else:
        rep.FAIL("gz sim server 不在（仿真根本没起）")
    if n_gui >= 1:
        rep.OK("gz sim gui 在跑（能看到仿真窗口）")
    else:
        rep.WARN("GUI 未开（HEADLESS=true）")

    r = node.count_msgs("/clock", 5.0)
    if r and r > 50:
        rep.OK("/clock %.1f Hz（仿真钟在推进）" % r)
    elif r:
        rep.FAIL("/clock %.1f Hz（<50，实时因子被拖垮或 gz 停了）" % r)
    else:
        rep.FAIL("/clock 收不到（gz 没发钟）")

    r = node.count_msgs("/plume/viz", 8.0)
    if r and r > 0.3:
        rep.OK("/plume/viz %.2f Hz（羽流在出图）" % r)
    else:
        rep.FAIL("/plume/viz %s Hz（羽流不出图）" % (("%.2f" % r) if r is not None else "无发布者"))

    r = node.count_msgs("/b2/odom", 4.0)
    if r and r > 5:
        rep.OK("/b2/odom %.1f Hz（桥通了）" % r)
    else:
        rep.FAIL("/b2/odom %s Hz（桥或狗没起来）" % (("%.1f" % r) if r is not None else "无"))

    r = node.count_msgs("/b2/scan", 4.0)
    if r and r > 1:
        rep.OK("/b2/scan %.1f Hz（gpu_lidar 出帧）" % r)
    elif n_gui >= 1:
        rep.FAIL("/b2/scan %s Hz（GUI 下应出帧）" % (("%.2f" % r) if r is not None else "无"))
    else:
        rep.WARN("/b2/scan 无帧 —— headless 下 gpu_lidar 不出帧是已知现象")


# ---------------------------------------------------------------- 4. 读数
def phase_readings(rep, node, scene):
    rep.head("4. 传感器读数（真值服务 + 三台实测）")
    for name in PORTS:
        node.ensure_gas(name)
    node.spin(3.0)
    for name in PORTS:
        vals = node.gas.get(name) or []
        if not vals:
            rep.FAIL("/%s/gas_meas 3 s 内没有数据" % name)
            continue
        last = vals[-1][1]
        shown = ", ".join("%.3f" % v for v in last[:3])
        if any(v > 0 for v in last):
            rep.OK("/%s/gas_meas = [%s]" % (name, shown))
        else:
            rep.WARN("/%s/gas_meas = [%s]（全 0：该位置在羽流外，物理正确）" % (name, shown))

    # 真值服务：源格必须 >0.1 ppm，否则整条气体链路没有意义
    src = scene["src"]
    cli, typ = _service(node, "/odor_value", "gaden_msgs/srv/GasPosition")
    if cli is None:
        rep.FAIL("/odor_value 服务不存在（gaden_player 没起？）")
    else:
        req = typ.Request()
        req.x, req.y, req.z = [src[0]], [src[1]], [src[2]]
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
        resp = fut.result()
        c = None
        if resp and resp.positions:
            conc = list(resp.positions[0].concentration)
            c = conc[0] if conc else None
        if c is not None and c > 0.1:
            rep.OK("/odor_value 源格 (%.1f, %.1f, %.1f) = %.2f ppm" % (src[0], src[1], src[2], c))
        else:
            rep.FAIL("/odor_value 源格 = %s ppm（应 >100，查场/时刻/源坐标）" % c)

    cli, typ = _service(node, "/wind_value", "gaden_msgs/srv/WindPosition")
    if cli is None:
        rep.FAIL("/wind_value 服务不存在")
    else:
        req = typ.Request()
        req.x, req.y, req.z = [0.0], [0.0], [scene["z"]]
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
        resp = fut.result()
        if resp and len(resp.u):
            rep.OK("/wind_value u=%.2f v=%.2f w=%.2f" % (resp.u[0], resp.v[0], resp.w[0]))
        else:
            rep.FAIL("/wind_value 无返回")

    # 实测 vs 真值：同一位置两边差一个量级以上，说明坐标/通道错位
    st = status_of("b2") or {}
    pose = st.get("pose")
    last = (node.gas.get("b2") or [None])[-1]
    if pose and last:
        cli, typ = _service(node, "/odor_value", "gaden_msgs/srv/GasPosition")
        if cli is not None:
            req = typ.Request()
            req.x, req.y, req.z = [pose[0]], [pose[1]], [pose[2]]
            fut = cli.call_async(req)
            rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
            resp = fut.result()
            truth = None
            if resp and resp.positions:
                conc = list(resp.positions[0].concentration)
                truth = conc[0] if conc else None
            meas = last[1][0] if last[1] else 0.0
            if truth is not None and truth > 0.2 and meas > 0.2:
                ratio = meas / truth
                if 0.3 <= ratio <= 3.0:
                    rep.OK("狗位实测/真值 = %.2f（%.2f vs %.2f ppm）" % (ratio, meas, truth))
                else:
                    rep.WARN("狗位实测/真值 = %.2f（%.2f vs %.2f ppm）——传感器有噪声/滞后，量级对不上再查" %
                            (ratio, meas, truth))
            else:
                rep.OK("狗位真值 %.2f ppm / 实测 %.2f ppm（都在低浓度区，不做比值判定）" % (truth or 0.0, meas))


def _service(node, name, typestr):
    from rosidl_runtime_py.utilities import get_service
    try:
        typ = get_service(typestr)
    except Exception:                              # noqa: BLE001
        return None, None
    cli = node.create_client(typ, name)
    if not cli.wait_for_service(timeout_sec=3.0):
        node.destroy_client(cli)
        return None, None
    return cli, typ


# ---------------------------------------------------------------- 5. 运动
def _preview(name, x, y, z, map_id, kind):
    port = PORTS[name]
    body = {"x": float(x), "y": float(y), "frame": "map",
            "map_id": map_id, "execute": False}
    if kind == "drone":
        body["z"] = float(z)
    code, data = post_json("http://127.0.0.1:%d/api/goal" % port, body)
    if code != 200:
        return None, str(data)
    task_id = data.get("task_id")
    end = time.monotonic() + 15.0
    while time.monotonic() < end:
        st = status_of(name)
        if st:
            task = st.get("task") or {}
            if task.get("id") == task_id:
                state = task.get("state")
                if state == "preview":
                    return task, ""
                if state in ("failed", "rejected", "cancelled"):
                    return None, task.get("reason") or state
        time.sleep(0.25)
    return None, "规划超时"


def _wait_task(port, name, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        st = status_of(name)
        if st:
            task = st.get("task") or {}
            if task.get("state") in ("succeeded", "failed", "rejected", "cancelled"):
                return task
        time.sleep(0.3)
    return (status_of(name) or {}).get("task") or {}


def phase_motion(rep, node, reg, run_dog=True, run_uav=True):
    rep.head("5. 运动（网页 POST /api/goal → 执行 → 实测轨迹）")
    node.wait_odom(6.0)

    if run_dog:
        _dog_motion(rep, node)
    if run_uav:
        _uav_motion(rep, node)


def _dog_motion(rep, node):
    name, port = "b2", PORTS["b2"]
    st = status_of(name)
    if not st or not st.get("pose"):
        rep.FAIL("狗没有位姿，跳过运动验证")
        return
    x0, y0, z0 = st["pose"][:3]
    q0 = (node.odom.get(name) or {}).get("q", (0, 0, 0, 1))
    yaw0 = yaw_of(q0)
    map_id = st.get("map_id", "")

    # 在 16 个方向里挑一个「能规划 + 需要最大转向」的点：顺带把 turn 相位压测了
    best = None
    for radius in (3.0, 5.0):
        for k in range(16):
            ang = 2 * math.pi * k / 16
            tx, ty = x0 + radius * math.cos(ang), y0 + radius * math.sin(ang)
            want = abs(wrap_pi(ang - yaw0))
            task, why = _preview(name, tx, ty, 0.0, map_id, "dog")
            if task is None:
                continue
            score = (want, -radius)
            if best is None or score > best[0]:
                best = (score, tx, ty, want, task)
        if best is not None:
            break
    if best is None:
        rep.FAIL("狗：16 个方向都规划失败（起点可能被围住）")
        return

    _, tx, ty, want, task = best
    # 选中方向后必须**再预览一次**：前面每个候选都会顶掉上一个 task，
    # 直接拿旧 task_id 去 execute 会 409「没有对应的预览任务」。
    task, why = _preview(name, tx, ty, 0.0, map_id, "dog")
    if task is None:
        rep.FAIL("狗：目标 (%.2f, %.2f) 复预览失败：%s" % (tx, ty, why))
        return
    task_id = task["id"]
    code, data = post_json("http://127.0.0.1:%d/api/execute" % port, {"task_id": task_id})
    rep.OK("狗目标 (%.2f, %.2f)，需转向 %.0f°，路径 %d 点 / %.1f m（execute HTTP %s%s）" %
           (tx, ty, math.degrees(want), len(task.get("path") or []),
            _path_len(task.get("path") or []), code,
            "" if code == 200 else " " + str(data.get("error"))))

    samples, t0 = [], time.monotonic()
    state = "executing"
    next_poll = 0.0
    while time.monotonic() - t0 < 200:
        node.spin(0.08)
        od = node.odom.get(name)
        if od:
            samples.append((time.monotonic() - t0, od["x"], od["y"], od["z"],
                            tilt_deg(od["q"]), yaw_of(od["q"])))
        now = time.monotonic() - t0
        if now >= next_poll:
            next_poll = now + 0.5
            st2 = status_of(name)
            if st2:
                state = (st2.get("task") or {}).get("state", state)
                if state in ("succeeded", "failed", "cancelled", "rejected"):
                    break
    dur = time.monotonic() - t0
    st2 = status_of(name) or {}
    task2 = st2.get("task") or {}
    state = task2.get("state", state)

    if state == "succeeded":
        rep.OK("狗到达，耗时 %.1f s" % dur)
    else:
        rep.FAIL("狗未到达：state=%s reason=%s" % (state, task2.get("reason")))

    err = task2.get("error_m")
    if err is None and samples:
        err = math.hypot(samples[-1][1] - tx, samples[-1][2] - ty)
    if err is not None and err <= 0.45:
        rep.OK("终点误差 %.3f m（阈值 0.45）" % err)
    elif err is not None:
        rep.FAIL("终点误差 %.3f m > 0.45" % err)

    if samples:
        tilts = [s[4] for s in samples]
        yaws = [s[5] for s in samples]
        vmax = 0.0
        for a, b in zip(samples, samples[1:]):
            dt = b[0] - a[0]
            if dt > 1e-3:
                vmax = max(vmax, math.hypot(b[1] - a[1], b[2] - a[2]) / dt)
        dyaw = math.degrees(abs(wrap_pi(yaws[-1] - yaw0)))
        over = sum(1 for t in tilts if t > 14.0)
        rep.OK("转向实测 %.0f°（指令 %.0f°）" % (dyaw, math.degrees(want)))
        if max(tilts) <= 14.0:
            rep.OK("倾角峰值 %.1f°，超 14° 采样 %d 个" % (max(tilts), over))
        else:
            rep.FAIL("倾角峰值 %.1f° > 14°（有翻倒风险）" % max(tilts))
        if vmax <= 1.0:
            rep.OK("平地速度峰值 %.2f m/s（标称 0.30）" % vmax)
        else:
            rep.FAIL("速度峰值 %.2f m/s > 1.0（疑似被顶飞或穿模）" % vmax)
    else:
        rep.WARN("没采到 /b2/odom 样本，运动指标不可判")


def _uav_motion(rep, node):
    name, port = "uav1", PORTS["uav1"]
    st = status_of(name)
    if not st or not st.get("pose"):
        rep.FAIL("uav1 没有位姿，跳过运动验证")
        return
    x0, y0, z0 = st["pose"][:3]
    map_id = st.get("map_id", "")
    tz = min(9.3, max(1.2, z0 + 1.5))

    best = None
    for k in range(8):
        ang = 2 * math.pi * k / 8
        tx, ty = x0 + 4.0 * math.cos(ang), y0 + 4.0 * math.sin(ang)
        task, why = _preview(name, tx, ty, tz, map_id, "drone")
        if task is not None:
            best = (tx, ty, tz, task)
            break
    if best is None:
        rep.FAIL("uav1：8 个方向都规划失败")
        return
    tx, ty, tz, task = best
    code, _ = post_json("http://127.0.0.1:%d/api/execute" % port, {"task_id": task["id"]})
    rep.OK("uav1 目标 (%.1f, %.1f, %.1f)，路径 %d 点（execute HTTP %s）" %
           (tx, ty, tz, len(task.get("path") or []), code))

    t0 = time.monotonic()
    t_vert = t_horz = None
    state = "executing"
    dur = 0.0
    next_poll = 0.0
    while time.monotonic() - t0 < 150:
        node.spin(0.08)
        od = node.odom.get(name)
        if od:
            dz = od["z"] - z0
            dh = math.hypot(od["x"] - x0, od["y"] - y0)
            if t_vert is None and dz > 0.8:
                t_vert = time.monotonic() - t0
            if t_horz is None and dh > 0.5:
                t_horz = time.monotonic() - t0
        now = time.monotonic() - t0
        if now >= next_poll:
            next_poll = now + 0.5
            st2 = status_of(name)
            if st2:
                state = (st2.get("task") or {}).get("state", state)
                if state in ("succeeded", "failed", "cancelled", "rejected"):
                    dur = time.monotonic() - t0
                    break
    dur = dur or (time.monotonic() - t0)
    task2 = (status_of(name) or {}).get("task") or {}
    state = task2.get("state", state)

    if state == "succeeded":
        rep.OK("uav1 到达，耗时 %.1f s" % dur)
    else:
        rep.FAIL("uav1 未到达：state=%s reason=%s" % (state, task2.get("reason")))

    if t_vert is not None and (t_horz is None or t_vert <= t_horz):
        rep.OK("起飞顺序正确：先竖直（%.1f s 抬升 0.8 m），后水平（%s）" %
               (t_vert, ("%.1f s" % t_horz) if t_horz else "未超过 0.5 m"))
    elif t_vert is None:
        rep.FAIL("uav1 全程没抬升 0.8 m（没有竖直起飞）")
    else:
        rep.FAIL("先水平（%.1f s）后竖直（%.1f s）——会擦地/撞障碍" % (t_horz, t_vert))

    err = task2.get("error_m")
    if err is not None:
        if err <= 0.6:
            rep.OK("终点误差 %.3f m（阈值 0.6）" % err)
        else:
            rep.FAIL("终点误差 %.3f m > 0.6" % err)


def _path_len(path):
    total = 0.0
    for a, b in zip(path, path[1:]):
        total += math.dist([a[0], a[1], a[2]], [b[0], b[1], b[2]])
    return total


# ---------------------------------------------------------------- 6. 批量采样
def phase_batch(rep, node, scene):
    rep.head("6. 批量采样（一次 /odor_value 调用打满整层）")
    x0, x1, y0, y1 = scene["bounds"]
    z = scene["z"]
    xs = [x0 + i for i in range(int(x1 - x0) + 1)]
    ys = [y0 + j for j in range(int(y1 - y0) + 1)]
    px = [x for y in ys for x in xs]                 # 行优先，长度 = nx*ny
    py = [y for y in ys for x in xs]
    cli, typ = _service(node, "/odor_value", "gaden_msgs/srv/GasPosition")
    if cli is None:
        rep.FAIL("/odor_value 不在，批量采样无法进行")
        return
    req = typ.Request()
    req.x, req.y, req.z = px, py, [z] * len(px)
    t0 = time.monotonic()
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=120.0)
    dt = time.monotonic() - t0
    resp = fut.result()
    if resp is None or not resp.positions:
        rep.FAIL("批量采样无返回（%d 点，%.1f s）" % (len(px), dt))
        return
    arr = [list(p.concentration) for p in resp.positions]
    ch0 = [max(0.0, a[0]) for a in arr]
    peak = max(ch0)
    n01 = sum(1 for v in ch0 if v >= 0.1)
    n1 = sum(1 for v in ch0 if v >= 1.0)
    k = ch0.index(peak)
    gx, gy = px[k], py[k]
    rep.OK("%d 点 / %d 物种 一次调用完成，耗时 %.1f s" % (len(px), len(arr[0]), dt))
    rep.OK("峰值 %.1f ppm @ (%.1f, %.1f, %.2f)；>0.1 ppm %d 格（%.1f%%），>1 ppm %d 格" %
           (peak, gx, gy, z, n01, 100.0 * n01 / len(ch0), n1))
    if peak > 50.0:
        rep.OK("峰值量级正常（源格应上百 ppm）")
    else:
        rep.FAIL("峰值只有 %.2f ppm，场没播到源附近或时刻不对" % peak)
    if 0.02 <= n01 / len(ch0) <= 0.60:
        rep.OK("羽流覆盖率 %.1f%%（稀疏羽流，符合预期）" % (100.0 * n01 / len(ch0)))
    else:
        rep.WARN("羽流覆盖率 %.1f%% 偏离经验值（v4 约 12%%）" % (100.0 * n01 / len(ch0)))
    if dt < 30.0:
        rep.OK("单次调用耗时 %.1f s（<30 s，网页批量扫不会卡死）" % dt)
    else:
        rep.WARN("单次调用 %.1f s，偏慢" % dt)


# ---------------------------------------------------------------- 主流程
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default="v4", choices=sorted(SCENES))
    ap.add_argument("--skip-motion", action="store_true")
    ap.add_argument("--skip-batch", action="store_true")
    ap.add_argument("--skip-rviz", action="store_true")
    args = ap.parse_args()
    scene = SCENES[args.scene]

    rclpy.init()
    node = Probe()
    rep = Report()
    print("=" * 68)
    print(" 全链路验证  scene=%s  ports=%s" % (args.scene, PORTS))
    print("=" * 68)

    try:
        reg = phase_web(rep, scene)
        if not args.skip_rviz:
            phase_rviz(rep, node)
        phase_gz(rep, node)
        phase_readings(rep, node, scene)
        if not args.skip_motion and reg is not None:
            phase_motion(rep, node, reg)
        if not args.skip_batch:
            phase_batch(rep, node, scene)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    print("\n" + "=" * 68)
    print("  FAIL=%d  WARN=%d  OK=%d" % (len(rep.bad), len(rep.warn), len(rep.ok)))
    if rep.bad:
        print("  失败项：")
        for m in rep.bad:
            print("   - %s" % m)
    print("  结论：%s" % ("PASS" if not rep.bad else "FAIL"))
    print("=" * 68)
    return len(rep.bad)


if __name__ == "__main__":
    sys.exit(main())
