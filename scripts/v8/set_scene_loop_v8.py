#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""set_scene_loop_v8.py -- rewrite scene1.yaml so gaden_player plays the mature
part of the three simulations ONCE and then holds (no looping).

  * `to` must be the exact last snapshot index;
  * `from` must sit after the field has become statistically steady;
  * loop is false on purpose: a 10-minute release should stop when its time is
    up, not restart.  The patched player holds the last field and logs a single
    "Playback finished" line instead of walking into non-existent iterations.

Usage:  set_scene_loop_v8.py [project] [start]
        start <  1 -> fraction of the last snapshot (legacy)
        start >= 1 -> absolute iteration number (e.g. 30)
"""
import glob
import os
import re
import sys

proj = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser(
    "~/uav_dog_plume/gaden_projects/plant_100m_v8")
# 30 = t 60 s: the outdoor source (S2) is already steady, the two indoor
# ones have an established plume and keep filling for the rest of the run.
arg = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0

cfg = os.path.join(proj, "environment_configurations", "config1")
scene = os.path.join(cfg, "scenes", "scene1.yaml")
simdir = os.path.join(cfg, "simulations")

COLORS = {
    "sim_s1_h2s": ([1.00, 0.15, 0.15], "S1 H2S  indoor heavy gas   RED"),
    "sim_s2_nh3": ([0.15, 0.40, 1.00], "S2 NH3  tank-top buoyant  BLUE"),
    "sim_s3_so2": ([0.15, 0.80, 0.30], "S3 SO2  pilot-plant hall  GREEN"),
}

inventory = []
for d in sorted(glob.glob(os.path.join(simdir, "*"))):
    idx = [int(m.group(1))
           for f in glob.glob(os.path.join(d, "result", "iteration_*"))
           for m in [re.search(r"iteration_(\d+)$", f)] if m]
    if idx:
        inventory.append((os.path.basename(d), max(idx), len(idx)))

print("snapshot inventory:")
for name, mx, n in inventory:
    print("  %-12s files=%5d max_index=%d" % (name, n, mx))

if not inventory:
    sys.exit("no simulations found - run the filament simulator first")

last = min(mx for _, mx, _ in inventory)
if len({mx for _, mx, _ in inventory}) > 1:
    print("WARNING: last indices differ, playing to the smallest (%d)" % last)

start = int(round(last * max(0.0, min(arg, 0.95)))) if arg < 1.0 else int(round(arg))
start = max(0, min(start, last))

lines = [
    "# Playback scene: the three sources are played simultaneously by",
    "# gaden_player.  Colours are the ones required by the scenario:",
    "#   S1 H2S  RED      S2 NH3  BLUE      S3 SO2  GREEN",
    "# Regenerate with scripts/v8/set_scene_loop_v8.py after every re-run:",
    "# `to` must match the last snapshot, `from` must sit after the plume is",
    "# mature (iteration 0 is the empty field), and loop is false so playback",
    "# stops (holds) when the release time is up.",
    "playback_initial_iteration: %d" % start,
    "playback_loop:",
    "  loop: false",
    "  from: %d" % start,
    "  to: %d" % last,
    "simulations:",
]
for name, _, _ in inventory:
    c, _lab = COLORS.get(name, ([0.5, 0.5, 0.5], ""))
    lines.append("  - sim: %s" % name)
    lines.append("    gas_color: [%.2f, %.2f, %.2f]" % tuple(c))

text = "\n".join(lines) + "\n"
with open(scene, "w") as f:
    f.write(text)

print("\nrewrote %s  (play ONCE %d..%d = t %d..%d s @2 s, %.1f min, then hold)\n"
      % (scene, start, last, start * 2, last * 2, (last - start) * 2 / 60.0))
print(text)
