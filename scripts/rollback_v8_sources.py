#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
rollback_v8_sources.py -- put v8 back exactly as it was before the voxel-centring
experiment, keep v4 alone.

Scope (only the v8 side):
  1. plant_100m_v8/.../simulations/*/sim.yaml      position back to the originals
  2. config/gas_scenarios.json                     only lines whose scenario is scene=v8
  3. click_nav_v8/plume_viz.py                     FALLBACK_SOURCES (v8 only)
  4. simulations/*/result                          restore result_prealign -> result

v4 edits made by snap_sources.py are left untouched.
"""
import glob
import json
import os
import re
import shutil
import sys

BASE = os.path.expanduser("~/uav_dog_plume")
CFG = os.path.join(BASE, "gaden_projects/plant_100m_v8/environment_configurations/config1")
SCEN = os.path.join(BASE, "ros2_ws/src/click_nav_v8/config/gas_scenarios.json")
PLUME = os.path.join(BASE, "ros2_ws/src/click_nav_v8/click_nav_v8/plume_viz.py")

ORIG = {  # sim -> original yaml position, exactly as delivered
    "sim_s1_h2s": (24.0, 25.0, 0.9),
    "sim_s2_nh3": (26.0, 93.198, 4.5),
    "sim_s3_so2": (62.2, 34.6, 1.6),
}


def fmt(v):
    s = ("%.3f" % v).rstrip("0").rstrip(".")
    return s if s not in ("", "-0") else "0"


def main():
    apply = "--apply" in sys.argv
    print("dry-run" if not apply else "APPLY")

    # 1. sim.yaml
    for sim, pos in ORIG.items():
        p = os.path.join(CFG, "simulations", sim, "sim.yaml")
        txt = open(p, encoding="utf-8").read()
        new = "[%s]" % ", ".join(fmt(v) for v in pos)
        txt2 = re.sub(r"(^\s*position:\s*)\[[^\]]+\]", lambda m: m.group(1) + new,
                      txt, count=1, flags=re.M)
        print("  sim.yaml %-12s -> %s" % (sim, new))
        if apply:
            open(p, "w", encoding="utf-8").write(txt2)

    # 2. gas_scenarios.json -- scene-scoped, so the v4 arrays stay as snapped
    lines = open(SCEN, encoding="utf-8").read().split("\n")
    scene = None
    src_re = re.compile(
        r'^(\s*\[")([A-Za-z0-9_]+)("\s*,\s*)([-+0-9.eE]+)(\s*,\s*)([-+0-9.eE]+)'
        r'(\s*,\s*)([-+0-9.eE]+)(\s*,\s*)([-+0-9.eE]+)(\s*\],?\s*)$')
    sc_re = re.compile(r'^\s*"scene"\s*:\s*"(\w+)"')
    v8pos = [ORIG["sim_s1_h2s"], ORIG["sim_s2_nh3"], ORIG["sim_s3_so2"]]
    byname = {"H2S": v8pos[0], "NH3": v8pos[1], "SO2": v8pos[2]}
    for n, ln in enumerate(lines):
        ms = sc_re.match(ln)
        if ms:
            scene = ms.group(1)
            continue
        m = src_re.match(ln)
        if not m or scene != "v8":
            continue
        pos = byname[m.group(2)]
        print("  json L%-4d %-4s -> (%s, %s, %s)"
              % (n + 1, m.group(2), fmt(pos[0]), fmt(pos[1]), fmt(pos[2])))
        if apply:
            lines[n] = (m.group(1) + m.group(2) + m.group(3)
                        + ", ".join(fmt(v) for v in pos)
                        + m.group(9) + m.group(10) + m.group(11))
    if apply:
        open(SCEN, "w", encoding="utf-8").write("\n".join(lines))
    json.load(open(SCEN, encoding="utf-8"))

    # 3. plume_viz.py fallback (v8 grid)
    txt = open(PLUME, encoding="utf-8").read()
    fb_re = re.compile(
        r'^(\s*\(")([A-Za-z0-9_]+)(",\s*)([-+0-9.eE]+)(\s*,\s*)([-+0-9.eE]+)'
        r'(\s*,\s*)([-+0-9.eE]+)(\s*,.*)$', re.M)

    def repl(mm):
        pos = byname[mm.group(2)]
        return (mm.group(1) + mm.group(2) + mm.group(3)
                + ", ".join(fmt(v) for v in pos) + mm.group(9))

    new_txt, nsub = fb_re.subn(repl, txt)
    print("  plume_viz.py fallback: %d rows -> originals" % nsub)
    if apply and nsub:
        open(PLUME, "w", encoding="utf-8").write(new_txt)

    # 4. result
    for sim in ORIG:
        d = os.path.join(CFG, "simulations", sim)
        live, bak = os.path.join(d, "result"), os.path.join(d, "result_prealign")
        if not os.path.isdir(bak):
            print("  result %-12s no result_prealign, skipped" % sim)
            continue
        print("  result %-12s restore prealign (%d files)" % (sim, len(os.listdir(bak))))
        if apply:
            tmp = os.path.join(d, "result_aligned_tmp")
            if os.path.isdir(tmp):
                shutil.rmtree(tmp)
            if os.path.isdir(live):
                os.rename(live, tmp)
            os.rename(bak, live)
            if os.path.isdir(tmp):
                shutil.rmtree(tmp)
    return 0


if __name__ == "__main__":
    sys.exit(main())
