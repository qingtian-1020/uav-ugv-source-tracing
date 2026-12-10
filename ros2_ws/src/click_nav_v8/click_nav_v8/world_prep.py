#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""world_prep —— 让任意 .world 都能承载本项目三台机器人的准备层。

问题
----
本项目的狗走 `gz_quadruped_hardware` + `unitree_guide_controller`，飞机走
`MulticopterVelocityControl`，PX4 还要 navsat / air-pressure / magnetometer。
这些依赖的 gazebo 系统插件**必须写在 world SDF 里**，写在模型里无效。

而 gz-sim 8 把非渲染传感器从 `sensors-system` 里拆了出来：

    gz-sim-imu-system / -contact-system / -air-pressure-system
    -magnetometer-system / -navsat-system / -forcetorque-system

`worlds/chemical_plant_v4_gz.world` 与 `_v8_gz.world` 是手工补齐过的；
`chemical_plant_v9.world` / `_v10.world` 这类"纯几何 world"里 `<plugin>` 数量
为 0 —— gz 能起、能渲染，但狗会穿地（没有 contact）、IMU 不出数据（没有 imu
插件）、PX4 永远不能解锁（没有 navsat）。表现是"模型生成了但像一摊布"，
极易误判成控制算法没调好。

这个模块做三件事：
  1. 读 world，找出缺哪些系统插件，把缺失的 `<plugin>` 行**文本插入**到
     `</world>` 之前（用文本插入而不是 XML 重新序列化，因为 world 文件里有
     大量设计说明注释，ET 会把它们全部丢掉）；
  2. 把结果写到缓存目录，原 world 一个字节都不改；
  3. 报告 world 名与物理步长，供 launch 校验控制周期。

不需要补的项目直接返回原路径，所以对 v4/v8 是 no-op。
"""

import hashlib
import os
import re
import shutil
import sys

# filename -> 插入的完整 XML。顺序按 gz-sim 的加载习惯排列。
PLUGINS = [
    ("gz-sim-physics-system", "gz::sim::systems::Physics", ""),
    ("gz-sim-user-commands-system", "gz::sim::systems::UserCommands", ""),
    ("gz-sim-scene-broadcaster-system", "gz::sim::systems::SceneBroadcaster", ""),
    ("gz-sim-contact-system", "gz::sim::systems::Contact", ""),
    ("gz-sim-imu-system", "gz::sim::systems::Imu", ""),
    # 注意：`gz-sim-forcetorque-system` **不在这里**。它在 go2_description 的
    # URDF（gazebo.xacro）里以模型级 <plugin> 声明，而 gz 的系统插件是全局的：
    # world 里再补一份会得到两个 ForceTorque system 实例，同一批 <sensor> 被
    # 初始化两次（足力话题重复发布、接口重复注册）。v4/v8 两个 world 都没有它，
    # 狗照样能站能跑，足以证明它不是 world 级依赖。
    ("gz-sim-air-pressure-system", "gz::sim::systems::AirPressure", ""),
    ("gz-sim-magnetometer-system", "gz::sim::systems::Magnetometer", ""),
    ("gz-sim-navsat-system", "gz::sim::systems::NavSat", ""),
    # 渲染传感器必须显式给 render_engine，否则在 WSL2 下会尝试 vulkan 然后静默失败
    ("gz-sim-sensors-system", "gz::sim::systems::Sensors",
     "      <render_engine>ogre2</render_engine>\n"),
]

# 控制器 update_rate 是 250 Hz（= 1/0.004）。world 的物理步长比这更粗时，
# controller_manager 会报 "faster than the gazebo simulation period" 并拒绝启动，
# 所以这里把上限也一并报出去，由 launch 决定要不要提示。
MAX_OK_STEP = 0.004

_WORLD_NAME_RE = re.compile(r'<world\b[^>]*\bname\s*=\s*"([^"]+)"')
_PLUGIN_FILE_RE = re.compile(r'<plugin\b[^>]*\bfilename\s*=\s*"([^"]+)"')
_STEP_RE = re.compile(r"<max_step_size>\s*([0-9.eE+-]+)\s*</max_step_size>")


def inspect(world_path):
    """读 world，返回它缺什么。不做任何写操作。"""
    with open(world_path, "r", encoding="utf-8") as fh:
        text = fh.read()
    m = _WORLD_NAME_RE.search(text)
    world_name = m.group(1) if m else os.path.splitext(os.path.basename(world_path))[0]
    present = set(_PLUGIN_FILE_RE.findall(text))
    missing = [p for p in PLUGINS if p[0] not in present]
    s = _STEP_RE.search(text)
    step = float(s.group(1)) if s else None
    return {"world": world_path, "world_name": world_name,
            "missing": [p[0] for p in missing], "step": step,
            "has_world_tag": bool(m)}


def _cache_dir():
    d = os.environ.get("CLICK_NAV_WORLD_CACHE",
                       os.path.expanduser("~/.cache/click_nav_v8/worlds"))
    os.makedirs(d, exist_ok=True)
    return d


def prepare(world_path, verbose=False):
    """返回一个「插件齐全」的 world 路径。

    无需注入时原样返回（v4/v8 走这条分支，不产生缓存文件）。
    """
    world_path = os.path.abspath(world_path)
    info = inspect(world_path)
    if not info["has_world_tag"]:
        raise ValueError(f"{world_path} 里找不到 <world name=...>，不像是 SDF world")
    if not info["missing"]:
        if verbose:
            print(f"[world_prep] {os.path.basename(world_path)} 插件齐全，原样使用")
        return world_path

    with open(world_path, "r", encoding="utf-8") as fh:
        text = fh.read()
    block = []
    for filename, name, extra in PLUGINS:
        if filename not in info["missing"]:
            continue
        block.append(f'    <plugin filename="{filename}" name="{name}">\n')
        if extra:
            block.append(extra)
        block.append("    </plugin>\n")
    idx = text.rfind("</world>")
    new_text = text[:idx] + "".join(block) + text[idx:]

    # 缓存名带内容哈希：改了原 world 会自动重新生成，不会读到旧缓存
    tag = hashlib.sha1(new_text.encode("utf-8")).hexdigest()[:10]
    stem = os.path.splitext(os.path.basename(world_path))[0]
    out = os.path.join(_cache_dir(), f"{stem}__prep_{tag}.world")
    if not os.path.isfile(out):
        with open(out, "w", encoding="utf-8") as fh:
            fh.write(new_text)
        # 同目录的 mesh/纹理引用若是相对路径，会因搬家而失效；
        # 这里把常用资源目录并列过去，代价是几 KB 的符号链接。
        _link_siblings(world_path, os.path.dirname(out))
    if verbose:
        print(f"[world_prep] {os.path.basename(world_path)} 补入 "
              f"{len(info['missing'])} 个系统插件 -> {out}")
        print(f"[world_prep]   补入: {', '.join(info['missing'])}")
    return out


def _link_siblings(world_path, target_dir):
    """把 world 同目录下的 models/ 之类目录软链到缓存目录，避免相对引用断掉。"""
    src_dir = os.path.dirname(world_path)
    for name in ("models", "meshes", "textures", "materials"):
        src = os.path.join(src_dir, name)
        dst = os.path.join(target_dir, name)
        if os.path.exists(src) and not os.path.exists(dst):
            try:
                os.symlink(src, dst)
            except OSError:
                pass


def ensure_geometry(world_path, out_dir=None, parser=None):
    """为 world 生成 `<stem>_geometry.json`（RViz 三维厂房 / 占用图的几何源）。

    已存在同名文件就直接用。否则调用项目里的 `scripts/v8/parse_world.py`
    —— 它就是原本生成 v4/v8 那两份 json 的同一段代码，所以格式天然一致。
    生成不了时返回 None，调用方应据此关掉 buildings 而不是崩掉。
    """
    world_path = os.path.abspath(world_path)
    stem = os.path.splitext(os.path.basename(world_path))[0]
    beside = os.path.join(os.path.dirname(world_path), f"{stem}_geometry.json")
    if os.path.isfile(beside):
        return beside

    out_dir = out_dir or _cache_dir()
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, f"{stem}_geometry.json")
    if os.path.isfile(out):
        return out

    base = os.environ.get("UAV_DOG_BASE", os.path.expanduser("~/uav_dog_plume"))
    if not parser:
        parser = os.path.join(base, "scripts", "v8", "parse_world.py")
    if not os.path.isfile(parser):
        return None
    import subprocess
    try:
        subprocess.run([sys.executable, parser, world_path, out],
                       check=True, timeout=120,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception:
        return None
    return out if os.path.isfile(out) else None


def _main(argv):
    if len(argv) < 2:
        print(__doc__)
        print("用法: world_prep.py <world.sdf> [--prep] [--geometry]")
        return 2
    src = argv[1]
    info = inspect(src)
    print(f"world      : {info['world_name']}")
    print(f"物理步长    : {info['step']}")
    print(f"缺失插件    : {info['missing'] or '（无）'}")
    if info["step"] and info["step"] > MAX_OK_STEP:
        print(f"  [!] 步长 {info['step']} > {MAX_OK_STEP}：controller_manager 会拒绝启动")
    if "--prep" in argv:
        print(f"可用 world : {prepare(src, verbose=True)}")
    if "--geometry" in argv:
        print(f"几何 json  : {ensure_geometry(src)}")
    return 0


if __name__ == "__main__":
    sys.exit(_main(sys.argv))
