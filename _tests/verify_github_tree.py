#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""verify_github_tree.py -- 用 GitHub tree API 的 blob sha 与本地逐文件比对。

比 `git clone` 更严格也更省：tree API 返回每个文件的 git blob sha，
只要远端 sha == 本地 `git rev-parse <rev>:<path>`，就是逐字节相同，
不需要把 400 M 全下下来。

检查四件事：
  1. 远端 HEAD == 本地 HEAD
  2. 本地每个被跟踪的文件在远端都存在，且 blob sha 一致（无缺失/无被改写）
  3. 关键链路文件存在（少一个就跑不起来）
  4. GADEN simulations / maps 栅格的文件数与总字节数

用法：python3 verify_github_tree.py [--rev f77d0d8] [--tree /tmp/tree.json]
"""
import argparse
import json
import pathlib
import subprocess
import sys

REPO = pathlib.Path.home() / "uav_dog_plume"

# 少一个就跑不起来的链路文件
MUST = [
    "ros2_ws/src/click_nav_v8/click_nav_v8/click_nav_node.py",
    "ros2_ws/src/click_nav_v8/click_nav_v8/motion.py",
    "ros2_ws/src/click_nav_v8/click_nav_v8/map_connect.py",
    "ros2_ws/src/click_nav_v8/click_nav_v8/mapctl.py",
    "ros2_ws/src/click_nav_v8/click_nav_v8/fleet.py",
    "ros2_ws/src/click_nav_v8/click_nav_v8/nav_core.py",
    "ros2_ws/src/click_nav_v8/launch/click_nav_sim.launch.py",
    "ros2_ws/src/click_nav_v8/config/platforms.json",
    "ros2_ws/src/click_nav_v8/config/platforms_v4.json",
    "ros2_ws/src/click_nav_v8/config/bridge.yaml",
    "ros2_ws/src/click_nav_v8/config/static_navigation_map_v8.json",
    "ros2_ws/src/click_nav_v8/config/static_navigation_map_v4.json",
    "ros2_ws/src/click_nav_v8/maps/candidates/v8/v8_gazebo_collision_15fd3e0e58d5/known.bin",
    "ros2_ws/src/click_nav_v8/maps/candidates/v4/v4_gazebo_collision_75923758e585/known.bin",
    "worlds/chemical_plant_v8_gz.world",
    "worlds/chemical_plant_v4_gz.world",
    "gaden_projects/plant_100m_v8/environment_configurations/config1/scenes/scene1.yaml",
    "_tests/dog_uturn/http_uturn.py",
]


def sh(cmd):
    return subprocess.run(cmd, cwd=str(REPO), shell=True, capture_output=True, text=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rev", default="HEAD")
    ap.add_argument("--tree", default="/tmp/tree.json")
    a = ap.parse_args()

    local_rev = sh("git rev-parse %s" % a.rev).stdout.strip()
    remote_rev = sh("git ls-remote origin refs/heads/main").stdout.split("\t")[0].strip()
    print("== 1. 提交 ==")
    print("  local  %s" % local_rev)
    print("  remote %s" % remote_rev)
    if local_rev and local_rev == remote_rev:
        print("  [ OK ] 远端 main 与本地 HEAD 一致")
    else:
        print("  [FAIL] 不一致")
        return 1

    tree = json.load(open(a.tree))
    remote = {e["path"]: e["sha"] for e in tree["tree"] if e["type"] == "blob"}
    print("  远端 blobs: %d（truncated=%s）" % (len(remote), tree.get("truncated")))

    # 本地被跟踪文件 -> blob sha
    out = sh('git ls-tree -r %s' % local_rev).stdout.splitlines()
    local = {}
    for line in out:
        meta, path = line.split("\t", 1)
        _mode, _type, sha = meta.split()
        local[path] = sha
    print("  本地 blobs: %d" % len(local))

    print("== 2. 逐文件比对 ==")
    missing = [p for p in local if p not in remote]
    changed = [p for p in local if p in remote and remote[p] != local[p]]
    extra = [p for p in remote if p not in local]
    print("  远端缺失: %d" % len(missing))
    for p in missing[:10]:
        print("    - %s" % p)
    print("  内容不一致: %d" % len(changed))
    for p in changed[:10]:
        print("    ! %s" % p)
    print("  远端多出（本地没有）: %d" % len(extra))
    for p in extra[:5]:
        print("    + %s" % p)

    print("== 3. 关键链路文件 ==")
    bad = 0
    for p in MUST:
        if p not in remote:
            print("  [MISS] %s" % p)
            bad += 1
        elif remote[p] != local.get(p):
            print("  [DIFF] %s" % p)
            bad += 1
        else:
            print("  [ OK ] %-88s %s" % (p, remote[p][:10]))

    print("== 4. 数据体量 ==")
    sims = [p for p in remote if "/simulations/" in p]
    sims_bytes = sum(e["size"] for e in tree["tree"]
                     if e["type"] == "blob" and "/simulations/" in e["path"])
    maps = [p for p in remote if p.startswith("ros2_ws/src/click_nav_v8/maps/")]
    gaden = [p for p in remote if p.startswith("third_party/gaden/")]
    core = [p for p in remote if "gaden_common/third_party/gaden_core" in p]
    print("  gaden simulations : %5d 文件  %.1f MB" % (len(sims), sims_bytes / 1048576))
    print("  maps/             : %5d 文件" % len(maps))
    print("  third_party/gaden : %5d 文件" % len(gaden))
    print("  其中 gaden_core   : %5d 文件（GPL-3.0 内核）" % len(core))
    big = sorted(((e["size"], e["path"]) for e in tree["tree"] if e["type"] == "blob"),
                 reverse=True)[:5]
    print("  最大 5 个 blob:")
    for s, p in big:
        print("    %7.2f MB  %s" % (s / 1048576, p))

    print("== 结果 ==")
    if not missing and not changed and not bad:
        print("  GITHUB LINK CHECK: PASS"
              "（%d 个 blob 与本地逐字节一致）" % len(local))
        return 0
    print("  GITHUB LINK CHECK: FAIL")
    return 1


if __name__ == "__main__":
    sys.exit(main())
