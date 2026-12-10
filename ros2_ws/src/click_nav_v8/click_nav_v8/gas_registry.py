"""气体场景注册表 + 地图遮挡器。

为什么需要这个模块
==================
在此之前，气体场被三处硬编码各自维护：

  * v8 走 GADEN 的 88 帧预计算浓度（真 CFD），源坐标写死在 sensor_suite.SOURCES；
  * v4 走解析高斯羽流（SyntheticPlume），源坐标写在 launch 的 SCENES 里；
  * plume_viz 又抄了一份源坐标，只为了让 RViz 云团和传感器读数对得上。

三个副本带来的问题是：换地图、换气源、换引擎之后，**没有任何地方能回答
"现在看到的这个场到底是什么场"**。用户明确要求区分下面四件事：

  1. 不同地图          v4 ≠ v8
  2. 同一张地图        同一 map 下换个气源组合，场必须变
  3. 不同气体源设置    （= 2，但强调可对照实验）
  4. 同一个气体源设置  必须能复现出逐位相同的场

所以这里做两件事：

  A. scenario 注册表：一个 scenario = (map, engine, sources, wind) 四元组，
     并给出 sha1 指纹。指纹相同 => 场必须逐位相同；指纹不同 => 场必须不同。
  B. MapOccluder：把解析高斯的场**和地图绑定**。高斯公式本身不含建筑，
     光靠"换源坐标"无法让"同一组源在不同地图上"产生差异；用当前地图的
     known 栅格做射线遮挡，同源不同图才会真的不一样。

遮挡模型
--------
沿"源 -> 探针"直线采样，落在占位体素里的路径长度 L 产生衰减 exp(-kL)。
这是把"建筑挡风"这一阶效应塞进解析模型的最省事做法：k 取 0.45 /m 时，
穿过 3 m 厚的厂房 ≈ exp(-1.35) = 0.26，量级与实测厂房背风侧衰减相当。
不做绕流、不做抬升 —— 那是 GADEN 的活，v4 没有 CFD 工程，这里只求
"不同地图可区分"且"同图同源可复现"，不求定量准确。
"""
from __future__ import annotations

import hashlib
import json
import os

import numpy as np

DEFAULT_WIND = (2.83, 2.83)     # 世界系风矢量（4.0 m/s，西南来风）
_K_PER_M = 0.45                 # 建筑遮挡衰减系数（1/m）


# --------------------------------------------------------------------------
# 场景注册表
# --------------------------------------------------------------------------
def load_scenarios(root: str) -> dict:
    path = os.path.join(root, "config", "gas_scenarios.json")
    with open(path, "r", encoding="utf-8") as fh:
        return json.load(fh)


def resolve(root: str, name: str) -> dict:
    """取一个 scenario，补上默认风场与指纹。

    指纹只由「决定场的那些量」构成：地图、引擎、源、风。
    时间脉动（plugin 里的 sin 项）不算，因为它由 t 唯一确定，不影响可复现性。
    """
    reg = load_scenarios(root)
    table = reg.get("scenarios") or {}
    if name not in table:
        raise KeyError(f"未知气体场景 {name!r}；可用：{', '.join(sorted(table))}")
    scn = dict(table[name])
    scn.setdefault("wind_uv", reg.get("wind_uv") or list(DEFAULT_WIND))
    scn.setdefault("occlusion", scn.get("engine") == "synthetic")
    scn.setdefault("engine", "synthetic")
    scn["name"] = name
    scn["fingerprint"] = fingerprint(scn)
    return scn


def fingerprint(scn: dict) -> str:
    payload = {
        "map": scn.get("map"),
        "engine": scn.get("engine"),
        # 坐标保留 3 位小数：0.0004 m 的差异不构成不同的场，但会污染指纹
        "sources": [[s[0]] + [round(float(v), 3) for v in s[1:]] for s in scn.get("sources") or []],
        "wind": [round(float(v), 3) for v in scn.get("wind_uv") or DEFAULT_WIND],
    }
    blob = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha1(blob).hexdigest()[:12]


def sources_spec(scn: dict) -> str:
    """转成 --sources 的字符串语法：species:x,y,z,Q;..."""
    parts = []
    for name, x, y, z, q in scn.get("sources") or []:
        parts.append(f"{name}:{float(x):g},{float(y):g},{float(z):g},{float(q):g}")
    return ";".join(parts)


def sources_tuples(scn: dict) -> list:
    return [(str(s[0]), float(s[1]), float(s[2]), float(s[3]), float(s[4]))
            for s in scn.get("sources") or []]


def describe(scn: dict) -> str:
    """一行式溯源标签，直接进日志。"""
    n = len(scn.get("sources") or [])
    return (f"GAS_PROV scenario={scn['name']} fp={scn['fingerprint']} "
            f"map={scn.get('map')} engine={scn.get('engine')} "
            f"sources={n} occlusion={bool(scn.get('occlusion'))}")


# --------------------------------------------------------------------------
# 地图遮挡器
# --------------------------------------------------------------------------
class MapOccluder:
    """用地图的 known 栅格给解析羽流加建筑遮挡。

    known 栅格的编码与 nav_core / scan_mapper 保持一致：
        1 = 确认空（free）   2 = 确认占（occupied）   其它 = 未知
    形状是 (nx, ny, nz)，origin 是格子 (0,0,0) 的**左下角**，cell 米。
    """

    def __init__(self, root: str, meta_path: str, k_per_m: float = _K_PER_M):
        self.k = float(k_per_m)
        self.ok = False
        try:
            with open(meta_path, "r", encoding="utf-8") as fh:
                meta = json.load(fh)
            kg = meta["known_grid"]
            path = kg["file"] if os.path.isabs(kg["file"]) else os.path.join(root, kg["file"])
            shape = tuple(int(v) for v in meta["shape"])
            if len(shape) != 3:
                raise ValueError(f"shape 应为 3 维，得到 {shape}")
            buf = np.frombuffer(open(path, "rb").read(), dtype=np.uint8)
            if buf.size != int(np.prod(shape)):
                raise ValueError(f"栅格大小 {buf.size} 与 shape {shape} 不符")
            self.occ = (buf.reshape(shape) == 2)
            self.shape = shape
            self.cell = float(meta["cell_m"])
            self.origin = [float(v) for v in meta["origin"]]
            self.map_id = meta.get("map_id", "")
            self.ok = True
        except Exception as exc:                      # 缺图不能拖垮传感器
            self.err = str(exc)
            self.occ = None
            self.shape = (0, 0, 0)
            self.cell = 1.0
            self.origin = [0.0, 0.0, 0.0]
            self.map_id = ""

    # ---- 内部：把世界坐标换成连续格坐标 ----
    def _grid(self, pts):
        arr = np.asarray(pts, dtype=float)
        gi = (arr[..., 0] - self.origin[0]) / self.cell
        gj = (arr[..., 1] - self.origin[1]) / self.cell
        gk = (arr[..., 2] - self.origin[2]) / self.cell
        return gi, gj, gk

    def transmission(self, src, pts, n: int = 0) -> np.ndarray:
        """源 -> 每个探针的遮挡透射率，返回 shape (M,)，取值 (0, 1]。

        采样步长必须**小于一个格子**（0.4*cell），否则 0.3 m 厚的厂房墙会被
        整段跳过 —— 实测 dist=14 m / 32 段 = 0.44 m 时遮挡恒为 1.0，
        两张地图的场完全一样，"不同地图"这一条就形同虚设。
        n 给 0 表示按最长射线自动定步数。
        """
        pts = np.asarray(pts, dtype=float).reshape(-1, 3)
        M = len(pts)
        if (not self.ok) or M == 0:
            return np.ones(M, dtype=float)

        src = np.asarray(src, dtype=float).reshape(3)
        dist = np.linalg.norm(pts - src[None, :], axis=1)          # (M,)
        if n <= 0:
            need = int(np.ceil(float(dist.max()) / max(1e-6, self.cell * 0.6)))
            n = int(min(640, max(24, need)))

        # t 去掉两端：源点和探针点本身不参与遮挡判定
        t = np.linspace(0.0, 1.0, n + 2)[1:-1]
        seg = pts[:, None, :] - src[None, None, :]          # (M,1,3)
        p = src[None, None, :] + seg * t[None, :, None]     # (M,n,3)

        gi, gj, gk = self._grid(p)
        nx, ny, nz = self.shape
        i = np.rint(gi).astype(np.int32).ravel()
        j = np.rint(gj).astype(np.int32).ravel()
        k = np.rint(gk).astype(np.int32).ravel()
        inside = ((i >= 0) & (i < nx) & (j >= 0) & (j < ny) & (k >= 0) & (k < nz))
        hit = np.zeros(i.shape, dtype=bool)
        if inside.any():
            ii = np.clip(i, 0, nx - 1)
            jj = np.clip(j, 0, ny - 1)
            kk = np.clip(k, 0, nz - 1)
            hit = self.occ[ii, jj, kk] & inside
        hit = hit.reshape(M, n)

        # 每条射线的采样步长 = 总长 / n；被占的采样点数 × 步长 = 遮挡长度
        step = dist / float(n)
        blocked = hit.sum(axis=1) * step
        return np.exp(-self.k * blocked)


def apply_sources_to_callers(scn, sensor_mod, plume_mod=None):
    """把 scenario 的源与风同时灌进 sensor_suite / plume_viz 的模块级变量。

    两处必须同改，否则会出现「云团里飘着、传感器读 0」。
    """
    srcs = sources_tuples(scn)
    wind = tuple(float(v) for v in scn.get("wind_uv") or DEFAULT_WIND)
    for mod in (sensor_mod, plume_mod):
        if mod is None:
            continue
        mod.SOURCES = list(srcs)
        mod.WIND_UV = wind
    return srcs, wind


def attach_occluder(mod, occluder):
    """把遮挡器挂到模块上，供 SyntheticPlume 读取。"""
    mod.MAP_OCCLUDER = occluder


def log_banner(node, scn, extra: str = ""):
    node.get_logger().info(describe(scn) + ((" " + extra) if extra else ""))
