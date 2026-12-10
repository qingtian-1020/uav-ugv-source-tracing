#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""plume_dashboard.py -- 2D 出图存档台（汇报用）。

两种模式，由参数自动选择
    legacy    agents="" 且 slices=""
        单机三面板，版式/画面/存图尺寸与改造前逐像素一致。
        旧的 uav_gas_v8.launch.py 一个参数都不用改。

    multi     agents 非空 或 slices 非空
        上半部  N 张浓度切片（slices 指定高度），共享一条 colorbar
        左下角  焦点智能体的「GADEN 真值 vs 传感器模型量测」滚动折线
        右下角  每个智能体一条 sigma 收敛窄带（小倍数）

why 折线图放左下角
    sigma 要展示「从无信息先验 27.7 m 一路降下来」的全历史，是全局叙事；
    浓度折线要看最近窗口内的滞后/噪声/饱和细节，是局部叙事。两块时间轴
    因此**不共享**，各自独立，左下放浓度（需要更宽）、右下放 sigma（窄带够用）。

数据契约（三个必须知道的坑）
    1) /plume/<r>/gas_ppm 的 label 顺序 = GADEN gas_type 返回序；
       /plume/<r>/gas_meas 的 label 顺序 = species_order(H2S,NH3,SO2)。
       两者**可能不同序**，所以一律按 label 字符串配对，绝不按下标。
    2) gas_meas 只在 sensor_model:=true 时才有发布者。没有时折线图只画真值，
       标题注明「量测未接入」。
    3) gas_meas 低于 LOD 被硬置零、超过量程钉在 range_max。
       曲线突降为 0 或出现平台是**传感器盲区的证据**，不是 bug。

参数速查
    agents       name:label:odom:gas:ste:color:meas 用 ; 分隔
    slices       "0.5,4.5" 双切片；"" = 用 z_mode/z_fixed 单层
    focus        焦智能体下标（键盘 1/2/3 也可切）
    gas_window   滚动折线窗口秒数，默认 120
    building_alpha  <0 = 自动（legacy 1.0 / multi 0.42）

存档（出图存档台）
    <snapshot_dir>/plume_slice_latest.png      每帧覆盖，作为"实时图"
    （帧序列转储 frame_%06d.png 已移除：无消费者且会无上限堆盘）
"""
import json
import math
import os
import time
from collections import deque
from dataclasses import dataclass, field

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, FancyArrow, Rectangle

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, UInt8MultiArray

from gaden_msgs.srv import GasPosition

SPECIES_RGB = {"H2S": (1.0, 0.30, 0.30),
               "NH3": (0.40, 0.60, 1.0),
               "SO2": (0.35, 0.90, 0.45)}
SPECIES_ORDER = ("H2S", "NH3", "SO2")

# 身份色：只给「位置/收敛」用（航迹、机头、估计框、sigma 曲线、带标题）。
# 命名色而不是 #RRGGBB —— # 在 YAML 里是注释、在 PowerShell 里要转义。
PALETTE = {"amber":   (1.00, 0.77, 0.18),
           "magenta": (1.00, 0.37, 0.82),
           "cyan":    (0.18, 0.88, 1.00),
           "violet":  (0.72, 0.55, 1.00),
           "lime":    (0.65, 1.00, 0.30)}
PALETTE_KEYS = list(PALETTE.keys())

LEGACY_NOSE = (1.00, 0.58, 0.00)      # 原 #ff9500
LEGACY_TRAIL = (0.18, 0.94, 0.88)     # 原 #2ff0e0

BG = "#15151c"
PANEL = "#0d0d14"
SIG_LS = ("-", "--", "-.", ":", (0, (3, 1, 1, 1)))

# 状态码，与 sensor_model.py 保持一致
ST_OK, ST_BELOW_LOD, ST_SATURATED, ST_INVALID = 0, 1, 2, 3

# 本机 Ubuntu 默认不带任何 CJK 字体（fc-list 里 CJK 命中数为 0），中文标签会
# 全变成豆腐块。这里探测一次：有中文字体就用中文，没有就退回英文。
CJK_FONTS = ("Noto Sans CJK SC", "Noto Sans CJK JP", "WenQuanYi Zen Hei",
             "Source Han Sans SC", "Source Han Sans CN", "Droid Sans Fallback",
             "SimHei", "Microsoft YaHei", "AR PL UMing CN")
ZH = False


def setup_font():
    """返回选中的中文字体名；没有则返回 None（ZH 保持 False）。"""
    global ZH
    from matplotlib import font_manager
    have = {f.name for f in font_manager.fontManager.ttflist}
    for cand in CJK_FONTS:
        if cand in have:
            plt.rcParams["font.sans-serif"] = (
                [cand] + list(plt.rcParams["font.sans-serif"]))
            plt.rcParams["axes.unicode_minus"] = False
            ZH = True
            return cand
    return None


def T(zh, en):
    """按字体可用性选标签。"""
    return zh if ZH else en


@dataclass
class Agent:
    """一个智能体的显示状态。"""
    name: str
    label: str
    odom: str
    gas: str
    ste: str
    rgb: tuple
    meas: str = ""
    legacy: bool = False
    pose: object = None                     # (x, y, z, yaw)
    trail: list = field(default_factory=list)
    truth_hist: object = None               # deque[(t, {sp: ppm})]
    meas_hist: object = None                # deque[(t, {sp: ppm})]
    sat_hist: object = None                 # deque[(t, bool)]
    ste_hist: object = None                 # deque[(t, sigma, ess)]
    ste_msg: dict = field(default_factory=dict)


def _rgb(tok, i):
    tok = (tok or "").strip()
    if tok.startswith("#") and len(tok) == 7:
        try:
            return tuple(int(tok[k:k + 2], 16) / 255.0 for k in (1, 3, 5))
        except ValueError:
            pass
    return PALETTE.get(tok.lower(), PALETTE[PALETTE_KEYS[i % len(PALETTE_KEYS)]])


def parse_agents(raw, hist_max, legacy):
    """解析 agents 参数；空串走 legacy 单机分支。"""
    if not str(raw).strip():
        return [Agent("uav", legacy["label"], legacy["odom"], legacy["gas"],
                      legacy["ste"], LEGACY_NOSE, legacy=True,
                      truth_hist=deque(maxlen=hist_max),
                      meas_hist=deque(maxlen=hist_max),
                      sat_hist=deque(maxlen=hist_max),
                      ste_hist=deque(maxlen=hist_max))]
    out = []
    for i, chunk in enumerate([c for c in str(raw).split(";") if c.strip()]):
        f = [x.strip() for x in chunk.split(":")] + [""] * 7
        nm = f[0] or "a%d" % (i + 1)
        # ste 字段既接受前缀 /ste/uav1，也接受完整话题 /ste/uav1/info。
        # ste_estimator 实际发布的是 <prefix>/info，少了后缀就永远收不到数据。
        ste = (f[4] or "/ste/%s" % nm).rstrip("/")
        if not ste.endswith("info"):
            ste = ste + "/info"
        out.append(Agent(
            nm, f[1] or nm,
            f[2] or "/%s/odom" % nm,
            f[3] or "/plume/%s/gas_ppm" % nm,
            ste,
            _rgb(f[5], i),
            meas=f[6] or "/plume/%s/gas_meas" % nm,
            truth_hist=deque(maxlen=hist_max),
            meas_hist=deque(maxlen=hist_max),
            sat_hist=deque(maxlen=hist_max),
            ste_hist=deque(maxlen=hist_max)))
    return out


def _arr_to_dict(msg, rename):
    """Float32MultiArray -> {label: value}。按 label 配对，不按下标。"""
    labels = [dm.label for dm in msg.layout.dim]
    vals = {}
    for i, v in enumerate(msg.data):
        nm = labels[i] if i < len(labels) else "g%d" % i
        vals[rename.get(nm, nm)] = float(v)
    return vals


class DashboardNode(Node):

    def __init__(self):
        super().__init__("plume_dashboard")
        d = self.declare_parameter
        d("odor_service", "/odor_value")
        d("odom_topic", "/uav/odom")
        d("gas_topic", "/plume/uav/gas_ppm")
        d("ste_topic", "/ste/info")
        d("rate", 1.0)
        d("step", 2.5)
        d("x_min", 1.0)
        d("x_max", 99.0)
        d("y_min", 1.0)
        d("y_max", 99.0)
        d("z_mode", "drone")
        d("z_fixed", 2.0)
        d("log_max", 5000.0)
        d("history", 600)
        d("geometry_json",
          os.path.expanduser("~/uav_dog_plume/worlds/v8_geometry.json"))
        d("snapshot_dir", os.path.expanduser("~/uav_dog_plume/dashboards"))
        d("sources", "H2S:24.5,25.5;NH3:26.5,93.5;SO2:62.5,34.5")
        d("label_map", "propanol:H2S,methane:NH3,chlorine:SO2")
        # ---- 多智能体 / 双切片 / 折线（新增）----
        d("agents", "")            # 空 = legacy 单机
        d("agent_label", "UAV")    # legacy 分支的显示名
        d("slices", "")            # "" = 用 z_mode/z_fixed；"0.5,4.5" = 双切片
        d("focus", 0)              # 焦点智能体下标（键盘 1/2/3 也能切）
        d("gas_window", 120.0)     # 滚动折线窗口 [s]
        d("building_alpha", -1.0)  # <0 = 自动
        d("sweep_every", 1)        # 每 N 帧查一次 /odor_value
        d("fig_dpi", 88.0)
        d("dpi_live", 105)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.z_mode = str(g("z_mode"))
        self.z_fixed = float(g("z_fixed"))
        self.log_max = max(float(g("log_max")), 10.0)
        self.snapshot_dir = str(g("snapshot_dir"))
        self.fig_dpi = float(g("fig_dpi"))
        self.dpi_live = int(g("dpi_live"))
        self.sweep_every = max(1, int(g("sweep_every")))
        self.gas_window = max(10.0, float(g("gas_window")))
        os.makedirs(self.snapshot_dir, exist_ok=True)

        self.rename = {}
        for pair in str(g("label_map")).split(","):
            if ":" in pair:
                k, v = pair.split(":", 1)
                self.rename[k.strip()] = v.strip()

        self.xs = np.array([float(g("x_min")) + i * float(g("step"))
                            for i in range(int((float(g("x_max")) - float(g("x_min")))
                                             / float(g("step"))) + 1)])
        self.ys = np.array([float(g("y_min")) + i * float(g("step"))
                            for i in range(int((float(g("y_max")) - float(g("y_min")))
                                             / float(g("step"))) + 1)])

        self.sources = []
        for item in str(g("sources")).split(";"):
            if ":" in item:
                name, xy = item.split(":", 1)
                sx, sy = (float(v) for v in xy.split(","))
                self.sources.append((name.strip(), sx, sy))

        self.obstacles = []
        geo_path = str(g("geometry_json"))
        if os.path.exists(geo_path):
            with open(geo_path) as f:
                geo = json.load(f)
            for ob in geo.get("obstacles", []):
                if ob.get("name") == "ground":
                    continue
                x0, x1, y0, y1, z0, z1 = ob["bbox"]
                if (x1 - x0) > 99.0 and (y1 - y0) > 99.0:
                    continue
                self.obstacles.append((x0, x1, y0, y1, z1))
            self.get_logger().info("buildings loaded: %d" % len(self.obstacles))
        else:
            self.get_logger().warn("geometry json missing: %s" % geo_path)

        # ---- 模式判定 ----
        self.slices = []
        for tok in str(g("slices")).split(","):
            try:
                if tok.strip():
                    self.slices.append(float(tok))
            except ValueError:
                self.get_logger().warn("bad slices token %r ignored" % tok)
        self.multi = bool(self.slices) or bool(str(g("agents")).strip())

        # ---- 智能体 ----
        hist_max = int(max(float(g("history")), self.gas_window * 6.0))
        legacy = {"label": str(g("agent_label")), "odom": str(g("odom_topic")),
                  "gas": str(g("gas_topic")), "ste": str(g("ste_topic")),
                  "meas": ""}
        self.agents = parse_agents(g("agents"), hist_max, legacy)
        self.focus = 0
        try:
            self.focus = min(max(int(g("focus")), 0), len(self.agents) - 1)
        except (TypeError, ValueError):
            self.focus = 0

        # 建筑透明度：legacy 完全不透明（与改造前一致），multi 半透明
        ba = float(g("building_alpha"))
        self.building_alpha = (1.0 if not self.multi else 0.42) if ba < 0 else ba

        # ---- 场状态 ----
        self.layers = []          # [(z, 2D array)]
        self.peaks = []           # [[3 species], ...] 每层一行
        self.names = []
        self.z = 0.0
        self.t0 = time.time()
        self._frame_i = 0
        self._acc = []            # 每帧耗时分解，攒够 20 帧打一行日志

        self.cli = self.create_client(GasPosition, str(g("odor_service")))
        for ag in self.agents:
            self.create_subscription(Odometry, ag.odom, self._mk_odom(ag), 10)
            self.create_subscription(Float32MultiArray, ag.gas,
                                     self._mk_truth(ag), 10)
            self.create_subscription(Float32MultiArray, ag.ste,
                                     self._mk_ste(ag), 10)
            if ag.meas:
                self.create_subscription(Float32MultiArray, ag.meas,
                                         self._mk_meas(ag), 10)
                # status 由 meas 话题名派生（.../gas_meas -> .../status）。
                # legacy 分支 ag.meas 为空串，这里必须一起跳过，否则会拿空话题名
                # 去建订阅并抛 InvalidTopicNameException。
                self.create_subscription(UInt8MultiArray,
                                         ag.meas.replace("gas_meas", "status"),
                                         self._mk_status(ag), 10)

        self.get_logger().info(
            "dashboard up: grid %dx%d, mode=%s, agents=%s, slices=%s, "
            "building_alpha=%.2f, snapshots -> %s"
            % (len(self.xs), len(self.ys), "multi" if self.multi else "legacy",
               ",".join(a.name for a in self.agents),
               self.slices if self.slices else "auto",
               self.building_alpha, self.snapshot_dir))

    # ------------------------------------------------------------------
    def _mk_odom(self, ag):
        def cb(msg):
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            ag.pose = (p.x, p.y, p.z, yaw)
            ag.trail.append((p.x, p.y))
            if len(ag.trail) > 4000:
                ag.trail.pop(0)
        return cb

    def _mk_truth(self, ag):
        def cb(msg):
            if not len(msg.data):
                return
            ag.truth_hist.append((time.time() - self.t0,
                                  _arr_to_dict(msg, self.rename)))
        return cb

    def _mk_meas(self, ag):
        def cb(msg):
            if not len(msg.data):
                return
            ag.meas_hist.append((time.time() - self.t0,
                                 _arr_to_dict(msg, self.rename)))
        return cb

    def _mk_status(self, ag):
        def cb(msg):
            st = [int(v) for v in msg.data]
            ag.sat_hist.append((time.time() - self.t0,
                                ST_SATURATED in st))
        return cb

    def _mk_ste(self, ag):
        def cb(msg):
            labels = [dm.label for dm in msg.layout.dim]
            d = {lb: float(v) for lb, v in zip(labels, msg.data)}
            if not d:
                return
            ag.ste_msg = d
            sig = d.get("sigma_m", float("nan"))
            ess = d.get("ess", 0.0)
            if sig == sig:                     # NaN 过滤
                ag.ste_hist.append((time.time() - self.t0, sig, ess))
        return cb

    def slice_z(self):
        if self.z_mode == "fixed":
            return self.z_fixed
        if self.agents[0].pose is None:
            return None
        return min(max(self.agents[0].pose[2], 0.5), 20.0)

    def sweep(self, zlist, wait_sec=1.5):
        if not self.cli.service_is_ready():
            return False
        nx, ny, nz = len(self.xs), len(self.ys), len(zlist)
        n = nx * ny
        xs = [float(x) for x in self.xs for _ in self.ys]
        ys = [float(y) for _ in self.xs for y in self.ys]
        req = GasPosition.Request()
        req.x = xs * nz
        req.y = ys * nz
        req.z = [float(z) for z in zlist for _ in range(n)]
        fut = self.cli.call_async(req)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < wait_sec:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not fut.done():
            self.get_logger().warn("odor_value timeout", throttle_duration_sec=10.0)
            return False
        resp = fut.result()
        if resp is None or len(resp.positions) != len(req.x):
            self.get_logger().warn("odor_value bad response",
                                   throttle_duration_sec=10.0)
            return False
        n_g = max(1, len(resp.gas_type))
        arr = np.zeros((len(resp.positions), n_g))
        for i, cell in enumerate(resp.positions):
            c = list(cell.concentration)[:n_g]
            arr[i, :len(c)] = c
        g4 = arr.reshape(nz, nx, ny, n_g)              # [层, x, y, 物种]
        # 跨物种取 max：三层物种在空间上几乎互斥（NH3 z<3 恒 0、SO2 z>=6 恒 0），
        # 所以这个 max 实质是"选物种"而不是"混物种"，语义不失真。
        self.layers = [(float(z), g4[k].max(axis=2).T) for k, z in enumerate(zlist)]
        self.peaks = [g4[k].max(axis=(0, 1)).tolist() for k in range(nz)]
        self.names = [self.rename.get(nm, nm) for nm in resp.gas_type]
        self.z = float(zlist[0])
        return True


# ----------------------------------------------------------------------
X_MIN = X_MAX = Y_MIN = Y_MAX = 0.0
STATE_LOG_MAX = 5000.0


def draw_map(ax, fig, node, k=0, cax=None):
    ax.clear()
    ax.set_facecolor(PANEL)
    if k < len(node.layers):
        z, grid = node.layers[k]
    else:
        z, grid = (node.slices[k] if k < len(node.slices) else 0.0), None

    if grid is not None and grid.max() > 0.5:
        from matplotlib.colors import LogNorm
        masked = np.ma.masked_less(grid, 1.0)
        im = ax.imshow(masked, origin="lower", cmap="inferno",
                       norm=LogNorm(vmin=1.0, vmax=STATE_LOG_MAX),
                       extent=[X_MIN, X_MAX, Y_MIN, Y_MAX],
                       interpolation="nearest", alpha=0.92, zorder=1)
        if cax is not None:
            if not getattr(node, "_cbar", None):
                node._cbar = fig.colorbar(im, cax=cax)
                node._cbar.set_label("ppm (log)", fontsize=8)
                node._cbar.ax.tick_params(labelsize=7)
            else:
                node._cbar.update_normal(im)
        elif not hasattr(ax, "_cbar"):
            ax._cbar = fig.colorbar(im, ax=ax, fraction=0.043, pad=0.02)
            ax._cbar.set_label("ppm (log)", fontsize=8)
            ax._cbar.ax.tick_params(labelsize=7)
        else:
            ax._cbar.update_normal(im)

    alpha = node.building_alpha
    for x0, x1, y0, y1, z1 in node.obstacles:
        above = z1 > z
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0,
                               facecolor="#3c3c46" if above else "#24242c",
                               edgecolor="#8a8a96" if above else "#4a4a55",
                               linewidth=0.5, alpha=alpha, zorder=2))

    for name, sx, sy in node.sources:
        rgb = SPECIES_RGB.get(name, (1, 1, 0))
        ax.add_patch(Circle((sx, sy), 1.5, facecolor="none", edgecolor=rgb,
                            linewidth=1.2, linestyle="--", zorder=4))
        ax.text(sx, sy + 2.0, name, color=rgb, fontsize=7.5, ha="center",
                zorder=4)

    # 每个智能体：航迹 + 机头 + STE 估计（身份色）
    for i, ag in enumerate(node.agents):
        foc = (i == node.focus)
        if ag.trail:
            ax.plot([p[0] for p in ag.trail], [p[1] for p in ag.trail],
                    color=ag.rgb, linewidth=1.5 if foc else 0.9,
                    alpha=0.95 if foc else 0.55, zorder=5)
        if ag.pose:
            x, y, _z, yaw = ag.pose
            ax.add_patch(FancyArrow(x, y, 3.0 * math.cos(yaw),
                                    3.0 * math.sin(yaw),
                                    width=1.1 if foc else 0.8,
                                    head_width=3.2 if foc else 2.4,
                                    head_length=2.2 if foc else 1.7,
                                    color=ag.rgb, zorder=6))
            if foc:
                ax.text(x, y - 4.5, "%s %.1f m" % (ag.label, ag.pose[2]),
                        color=ag.rgb, fontsize=7.5, ha="center", zorder=6)
        ex = ag.ste_msg.get("est_x", float("nan"))
        ey = ag.ste_msg.get("est_y", float("nan"))
        if ex == ex and ey == ey:
            sig = ag.ste_msg.get("sigma_m", float("nan"))
            ax.add_patch(Rectangle((ex - 0.9, ey - 0.9), 1.8, 1.8,
                                   facecolor="none", edgecolor=ag.rgb,
                                   linewidth=1.5 if foc else 0.8,
                                   alpha=1.0 if foc else 0.7, zorder=7))
            if sig == sig and sig > 0.0:
                # 三家的 1σ 圆量级相近时会叠成一团同心圆：非焦点压到很淡，
                # 只看框定位，σ 的细节去右下角窄带里读。
                ax.add_patch(Circle((ex, ey), sig, facecolor="none",
                                    edgecolor=ag.rgb,
                                    linewidth=0.9 if foc else 0.45,
                                    linestyle=":", alpha=0.9 if foc else 0.22,
                                    zorder=7))
            if foc:
                ax.text(ex, ey - 3.0,
                        T("估计 %.1f,%.1f", "est %.1f,%.1f") % (ex, ey),
                        color=ag.rgb, fontsize=7.5, ha="center", zorder=7)

    ax.set_xlim(X_MIN, X_MAX)
    ax.set_ylim(Y_MIN, Y_MAX)
    ax.set_aspect("equal")
    ax.set_title(T("浓度切片 z = %.1f m", "Species slice @ z = %.1f m") % z,
                 fontsize=9.5, color="#e8e8ee", loc="left")
    ax.tick_params(labelsize=7, colors="#c8c8d0")
    for sp in ax.spines.values():
        sp.set_color("#4a4a55")


CN_LEGEND = "实线=量测 ｜ 虚线=真值 ｜ 红底=饱和"


def draw_gas(ax, node):
    """左下角：焦点智能体的 真值 vs 量测 滚动折线。"""
    ax.clear()
    ax.set_facecolor(PANEL)
    ag = node.agents[node.focus]
    has_meas = len(ag.meas_hist) > 0
    t_now = time.time() - node.t0
    w = node.gas_window

    if ag.truth_hist or ag.meas_hist:
        for sp in SPECIES_ORDER:
            rgb = SPECIES_RGB[sp]
            if ag.truth_hist:
                ts = [h[0] for h in ag.truth_hist]
                vs = [h[1].get(sp, 0.0) for h in ag.truth_hist]
                ax.plot(ts, vs, ls="--", linewidth=1.0, alpha=0.55,
                        color=rgb, zorder=3, label=sp)
            if has_meas:
                ts = [h[0] for h in ag.meas_hist]
                vs = [h[1].get(sp, 0.0) for h in ag.meas_hist]
                ax.plot(ts, vs, ls="-", linewidth=1.9, alpha=0.95,
                        color=rgb, zorder=4)

        # 饱和段底色（一次 fill_between，不要每点一个 axvspan）
        if ag.sat_hist:
            ts = [h[0] for h in ag.sat_hist]
            top = _gas_top(ag)
            ax.fill_between(ts, 0.0, top,
                            where=[h[1] for h in ag.sat_hist],
                            color="#ff3030", alpha=0.10, linewidth=0, zorder=1)

        ax.set_yscale("symlog", linthresh=1.0)
        ax.set_ylim(0.0, _gas_top(ag))
        ax.set_xlim(max(0.0, t_now - w), max(w, t_now))

        # 物种图例（实线样本），样式说明单独放右下角，避免与坐标轴打架
        handles = [Line2D([], [], color=SPECIES_RGB[sp], lw=1.9, label=sp)
                   for sp in SPECIES_ORDER]
        ax.legend(handles=handles, fontsize=7, loc="upper left", ncol=3,
                  framealpha=0.25, borderpad=0.3, handlelength=1.4,
                  columnspacing=0.8)

    head = "%s  %s" % (ag.label,
                       T("真值 vs 量测", "truth vs measured"))
    if not has_meas:
        head += T("   [量测未接入: sensor_model:=false]",
                  "   [no meas: sensor_model:=false]")
    ax.set_title(head, fontsize=9.5, color=ag.rgb, loc="left")
    ax.set_ylabel("ppm @ %s" % ag.label, fontsize=8, color="#c8c8d0")
    ax.set_xlabel("t [s]", fontsize=8, color="#c8c8d0")
    ax.text(0.995, 0.03, CN_LEGEND if ZH else
            "solid=measured / dashed=truth / red=saturated",
            transform=ax.transAxes, fontsize=7, color="#a0a0b0",
            va="bottom", ha="right")
    ax.tick_params(labelsize=7, colors="#c8c8d0")
    ax.grid(alpha=0.18, linewidth=0.5)
    for sp in ax.spines.values():
        sp.set_color("#4a4a55")


def _gas_top(ag):
    best = 0.0
    for h in list(ag.truth_hist)[-400:]:
        best = max(best, max(h[1].values()) if h[1] else 0.0)
    for h in list(ag.meas_hist)[-400:]:
        best = max(best, max(h[1].values()) if h[1] else 0.0)
    return max(10.0, 1.6 * best)


# 先验 σ：粒子在 x,y 各 [2,98] 上均匀分布 -> cov 对角 96²/12，
# σ = sqrt(0.5·trace) = 96/sqrt(12) ≈ 27.7 m。低于这条线才算"学到东西"。
SIG_PRIOR = 96.0 / math.sqrt(12.0)


def draw_sigma(ax, node, i, first=False):
    """右下角：第 i 个智能体的 σ 收敛窄带。"""
    ax.clear()
    ax.set_facecolor(PANEL)
    ag = node.agents[i]
    if ag.ste_hist:
        ts = [h[0] for h in ag.ste_hist]
        sg = [h[1] for h in ag.ste_hist]
        ax.plot(ts, sg, color=ag.rgb, linewidth=1.2,
                linestyle=SIG_LS[i % len(SIG_LS)], zorder=3)
        ax.set_ylim(0.0, max(35.0, 1.25 * max(sg)))
        ess = 100.0 * ag.ste_hist[-1][2]
        ax.annotate("σ=%.1f m" % sg[-1], xy=(ts[-1], sg[-1]),
                    xytext=(-4, 6), textcoords="offset points",
                    color=ag.rgb, fontsize=7.5, ha="right")
        ax.set_title("%s · σ=%.1f m · ESS %.0f%%" % (ag.label, sg[-1], ess),
                     fontsize=7.5, color=ag.rgb, loc="left")
    else:
        ax.set_title("%s · %s" % (ag.label, T("等待估计", "waiting")),
                     fontsize=7.5, color=ag.rgb, loc="left")
    ax.axhline(SIG_PRIOR, color="#8a8a99", linewidth=1.0,
               linestyle=(0, (4, 2)), alpha=0.55, zorder=0)
    if first:
        # 文字放在线**之上**：原版放在线下方，正好压在 σ 起始段上，这是图糊的原因。
        ax.text(0.012, SIG_PRIOR + 0.9,
                T("无信息先验 %.1f m", "prior %.1f m = no info") % SIG_PRIOR,
                color="#a0a0b0", fontsize=7, va="bottom", zorder=1,
                transform=ax.get_yaxis_transform())
    ax.tick_params(labelsize=7, colors="#c8c8d0")
    ax.grid(alpha=0.18, linewidth=0.5)
    for sp in ax.spines.values():
        sp.set_color("#4a4a55")


# ---------------- legacy 原样版（保证旧 launch 画面不变）----------------
def draw_gas_legacy(ax, node):
    ax.clear()
    ax.set_facecolor(PANEL)
    ag = node.agents[0]
    if ag.truth_hist:
        ts = [h[0] for h in ag.truth_hist]
        species = sorted({k for h in ag.truth_hist for k in h[1]})
        for nm in species:
            ys = [h[1].get(nm, 0.0) for h in ag.truth_hist]
            ax.plot(ts, ys, linewidth=1.1,
                    color=SPECIES_RGB.get(nm, (0.9, 0.9, 0.4)), label=nm)
        ax.set_yscale("symlog", linthresh=1.0)
        top = max(10.0, 1.6 * max((max(h[1].values()) for h in ag.truth_hist
                                   if h[1]), default=0.0))
        ax.set_ylim(0.0, top)
        ax.legend(fontsize=7, loc="upper left", ncol=3, framealpha=0.25)
    ax.set_ylabel("ppm @ UAV", fontsize=8, color="#c8c8d0")
    ax.set_title(T("机载浓度-时间", "Onboard concentration vs time"),
                 fontsize=9.5, color="#e8e8ee", loc="left")
    ax.tick_params(labelsize=7, colors="#c8c8d0")
    ax.grid(alpha=0.18, linewidth=0.5)
    for sp in ax.spines.values():
        sp.set_color("#4a4a55")


def draw_ste_legacy(ax, ax_r, node):
    ax.clear()
    ax_r.clear()
    ax.set_facecolor(PANEL)
    ag = node.agents[0]
    if ag.ste_hist:
        ts = [h[0] for h in ag.ste_hist]
        sg = [h[1] for h in ag.ste_hist]
        ax.plot(ts, sg, color="#ff6060", linewidth=1.2, label="σ [m]")
        # 千万别让 matplotlib 自动缩放 y：σ 卡在 29.3→29.6 时，"噪声"会被画成
        # 悬崖，看上去像收敛。固定 0 起点并画出无信息先验线，一眼看出学没学到。
        ax.set_ylim(0.0, max(35.0, 1.25 * max(sg)))
        ax.axhline(SIG_PRIOR, color="#8a8a99", linewidth=0.9, linestyle="--",
                   alpha=0.8)
        ax.text(0.012, SIG_PRIOR - 0.8, T("无信息先验 %.1f m", "prior %.1f m = no info")
                % SIG_PRIOR, color="#a0a0b0", fontsize=7, va="top",
                transform=ax.get_yaxis_transform())
        ax.annotate("σ=%.1f m" % sg[-1], xy=(ts[-1], sg[-1]),
                    xytext=(-4, 6), textcoords="offset points",
                    color="#ffb0b0", fontsize=8, ha="right")
        ax.set_ylabel("σ [m]", fontsize=8, color="#ff8080")
        ax_r.plot(ts, [100.0 * h[2] for h in ag.ste_hist],
                  color="#2ff0e0", linewidth=1.0, alpha=0.8, label="ESS %")
        ax_r.set_ylabel("ESS %", fontsize=8, color="#2ff0e0")
        ax_r.set_ylim(0, 105)
        ax_r.tick_params(labelsize=7, colors="#7fd8d0")
    ax.set_xlabel("t [s]", fontsize=8, color="#c8c8d0")
    ax.set_title(T("溯源收敛（粒子滤波）", "STE convergence (particle filter)"),
                 fontsize=9.5, color="#e8e8ee", loc="left")
    ax.tick_params(labelsize=7, colors="#c8c8d0")
    ax.grid(alpha=0.18, linewidth=0.5)
    for sp in ax.spines.values():
        sp.set_color("#4a4a55")


def build_figure(node):
    plt.style.use("dark_background")
    n = len(node.agents)
    nsl = max(1, len(node.slices))

    if not node.multi:
        fig = plt.figure(figsize=(13.6, 6.9))
        fig.canvas.manager.set_window_title("v8 plume dashboard")
        gs = fig.add_gridspec(2, 2, width_ratios=[1.32, 1.0],
                              left=0.045, right=0.985, top=0.90, bottom=0.075,
                              wspace=0.20, hspace=0.34)
        ax_map = fig.add_subplot(gs[:, 0])
        ax_gas = fig.add_subplot(gs[0, 1])
        ax_ste = fig.add_subplot(gs[1, 1])
        ax_ste_r = ax_ste.twinx()
        return {"legacy": True, "fig": fig, "maps": [ax_map],
                "gas": [ax_gas], "ste": [(ax_ste, ax_ste_r)], "sig": [],
                "ste_r": [ax_ste_r], "cax": None}

    fig = plt.figure(figsize=(13.6, 6.9 + 1.5 * n), dpi=node.fig_dpi)
    fig.canvas.manager.set_window_title("v8 plume dashboard (multi)")
    outer = fig.add_gridspec(2, 1, height_ratios=[1.05, 0.95],
                             left=0.05, right=0.955, top=0.945, bottom=0.045,
                             hspace=0.13)
    top = outer[0].subgridspec(1, nsl + 1, wspace=0.10,
                               width_ratios=[1.0] * nsl + [0.035])
    maps = [fig.add_subplot(top[0, k]) for k in range(nsl)]
    cax = fig.add_subplot(top[0, nsl])
    bot = outer[1].subgridspec(1, 2, width_ratios=[1.45, 1.0], wspace=0.22)
    ax_gas = fig.add_subplot(bot[0, 0])
    gsub = bot[0, 1].subgridspec(n, 1, hspace=0.62)
    sig = []
    for i in range(n):
        ax = fig.add_subplot(gsub[i, 0], sharex=sig[0] if sig else None)
        sig.append(ax)
    for ax in sig[:-1]:
        plt.setp(ax.get_xticklabels(), visible=False)
    sig[-1].set_xlabel("t [s]", fontsize=8, color="#c8c8d0")
    return {"legacy": False, "fig": fig, "maps": maps, "gas": [ax_gas],
            "ste": [], "sig": sig, "ste_r": [], "cax": cax}


def headline(node):
    """结论式标题：一行给切片峰值，一行给各家源估计。"""
    if not node.multi:
        parts = ["z=%.1f m" % node.z]
        live = [(n, p) for n, p in zip(node.names, node.peaks[0] if node.peaks else [])
                if p >= 1.0]
        if live:
            parts.append(T("峰值 ", "peak ") +
                         " / ".join("%s %.0f ppm" % (n, p) for n, p in live))
        ag = node.agents[0]
        ex = ag.ste_msg.get("est_x", float("nan"))
        ey = ag.ste_msg.get("est_y", float("nan"))
        if ex == ex and ey == ey:
            sig = ag.ste_msg.get("sigma_m", float("nan"))
            spp = ag.ste_msg.get("species_id", 0.0)
            nm = ("H2S", "NH3", "SO2")[int(spp)] if 0 <= spp <= 2 else "?"
            parts.append(T("源估计 (%.1f, %.1f) ±%s m [%s]",
                           "source (%.1f, %.1f) +-%s m [%s]")
                         % (ex, ey, "%.1f" % sig if sig == sig else "?", nm))
            parts.append("ESS %.0f%%" % (100.0 * ag.ste_msg.get("ess", 0.0)))
        else:
            parts.append(T("源估计 尚未收敛", "source: not converged yet"))
        return "   |   ".join(parts)

    if len(node.layers) >= 1:
        l1 = "z=" + "/".join("%.1f" % z for z, _ in node.layers) + " m"
        for (z, _g), pk in zip(node.layers, node.peaks):
            live = [(n, p) for n, p in zip(node.names, pk) if p >= 1.0]
            if live:
                l1 += T("   峰值@%.1f ", "   peak@%.1f ") % z + \
                    "/".join("%s %.0f" % (n, p) for n, p in live)
    else:
        l1 = T("等待第一帧浓度切片", "waiting for first slice")

    toks = []
    for ag in node.agents:
        e = ag.ste_msg
        ex, ey = e.get("est_x", float("nan")), e.get("est_y", float("nan"))
        if ex != ex or ey != ey:
            toks.append("%s --" % ag.label)
            continue
        sig = e.get("sigma_m", float("nan"))
        sid = e.get("species_id", 0.0)
        sp = ("H2S", "NH3", "SO2")[int(sid)] if 0 <= sid <= 2 else "?"
        toks.append("%s %s (%.1f,%.1f)%s%.1f ESS%.0f%%"
                    % (ag.label, sp, ex, ey, "+-",
                       sig if sig == sig else float("nan"),
                       100.0 * e.get("ess", 0.0)))
    return l1 + "\n" + "    ".join(toks)


def _save_atomic(fig, path, dpi):
    """先写 .tmp.png 再 os.replace。

    直接 savefig 到目标路径时，如果进程在写盘中途被 SIGTERM/SIGKILL 打断，
    目标文件会被截成 0 字节——每帧都覆盖的 plume_slice_latest.png 尤其容易中招
    （实测过一次：杀掉查看器后 latest.png 变成 0 字节）。tmp 名字保留 .png
    后缀，否则 matplotlib 无法从扩展名判断格式。
    """
    stem, ext = os.path.splitext(path)
    tmp = "%s.tmp%s" % (stem, ext or ".png")
    fig.savefig(tmp, dpi=dpi, facecolor=fig.get_facecolor())
    os.replace(tmp, path)


def main():
    global X_MIN, X_MAX, Y_MIN, Y_MAX, STATE_LOG_MAX
    rclpy.init()
    node = DashboardNode()

    g = lambda n: node.get_parameter(n).value  # noqa: E731
    X_MIN, X_MAX = float(g("x_min")) - 1.0, float(g("x_max")) + 1.0
    Y_MIN, Y_MAX = float(g("y_min")) - 1.0, float(g("y_max")) + 1.0
    STATE_LOG_MAX = float(g("log_max"))

    font = setup_font()
    node.get_logger().info(
        "font: %s" % (font if font else "no CJK font -> English labels "
                      "(apt install fonts-noto-cjk to get Chinese)"))

    ui = build_figure(node)
    fig = ui["fig"]
    for k, ax in enumerate(ui["maps"]):
        draw_map(ax, fig, node, k, ui["cax"])
    if ui["legacy"]:
        draw_gas_legacy(ui["gas"][0], node)
        draw_ste_legacy(ui["ste"][0][0], ui["ste"][0][1], node)
    else:
        draw_gas(ui["gas"][0], node)
        for i, ax in enumerate(ui["sig"]):
            draw_sigma(ax, node, i, first=(i == 0))

    def on_key(event):
        if event.key in ("1", "2", "3", "4", "5"):
            i = int(event.key) - 1
            if i < len(node.agents) and i != node.focus:
                node.focus = i
                node.get_logger().info("focus -> %s" % node.agents[i].label)

    fig.canvas.mpl_connect("key_press_event", on_key)

    def on_timer(*_args):        # TkAgg 定时器不传事件参数
        try:
            tA = time.time()
            t_end = time.time() + 0.05
            while time.time() < t_end:
                rclpy.spin_once(node, timeout_sec=0.02)

            if node.slices:
                zlist = list(node.slices)
            else:
                z = node.slice_z()
                zlist = [z] if z is not None else []

            node._frame_i += 1
            if zlist and (node._frame_i % node.sweep_every == 0):
                node.sweep(zlist)
            tB = time.time()

            for k, ax in enumerate(ui["maps"]):
                draw_map(ax, fig, node, k, ui["cax"])
            if ui["legacy"]:
                draw_gas_legacy(ui["gas"][0], node)
                draw_ste_legacy(ui["ste"][0][0], ui["ste"][0][1], node)
            else:
                draw_gas(ui["gas"][0], node)
                for i, ax in enumerate(ui["sig"]):
                    draw_sigma(ax, node, i, first=(i == 0))

            text = headline(node)
            if ui["legacy"]:
                fig.suptitle(text, fontsize=11.5, color="#f0f0f4",
                             x=0.045, ha="left")
            else:
                fig.suptitle(text, fontsize=10.0, color="#f0f0f4",
                             x=0.05, y=0.99, ha="left", va="top")
            fig.patch.set_facecolor(BG)
            tC = time.time()

            snap = os.path.join(node.snapshot_dir, "plume_slice_latest.png")
            _save_atomic(fig, snap, node.dpi_live)
            tD = time.time()

            node._acc.append((tB - tA, tC - tB, tD - tC))
            if len(node._acc) >= 20:
                n = float(len(node._acc))
                m = [sum(c) / n for c in zip(*node._acc)]
                node.get_logger().info(
                    "timing/frame: spin=%.2fs draw=%.2fs latest=%.2fs "
                    "-> total=%.2fs (%.2f Hz)"
                    % (m[0], m[1], m[2], sum(m),
                       1.0 / max(sum(m), 1e-6)))
                node._acc = []
        except Exception:
            import traceback
            traceback.print_exc()

    timer = fig.canvas.new_timer(interval=int(1000.0 / max(float(g("rate")), 0.1)))
    timer.add_callback(on_timer)
    timer.start()
    plt.show(block=True)
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
