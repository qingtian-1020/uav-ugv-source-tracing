#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""dump_map_meta.py -- 打印 v4/v8 各候选地图的 connectivity 与验收指标。"""
import json
import pathlib

BASE = pathlib.Path.home() / "uav_dog_plume/ros2_ws/src/click_nav_v8/maps/candidates"

for scene in ("v4", "v8"):
    d = BASE / scene
    print("=" * 60)
    print(scene)
    for p in sorted(d.iterdir()):
        man = p / "manifest.json"
        if not man.exists():
            continue
        m = json.loads(man.read_text(encoding="utf-8"))
        print("-" * 60)
        print(p.name, " created", m.get("created"))
        print("  connectivity:", json.dumps(m.get("connectivity"), ensure_ascii=False))
        acc = p / "acceptance.json"
        if acc.exists():
            a = json.loads(acc.read_text(encoding="utf-8"))
            print("  acceptance:")
            def walk(o, ind="    "):
                if isinstance(o, dict):
                    for k, v in o.items():
                        if isinstance(v, (dict, list)) and not isinstance(v, bool):
                            print(ind + k + ":")
                            walk(v, ind + "  ")
                        else:
                            print(ind + "%s = %s" % (k, v))
                elif isinstance(o, list):
                    print(ind + json.dumps(o, ensure_ascii=False)[:160])
            walk(a)
