#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""set_loop_v4.py <project dir> [start] -- pin scene1 playback to the snapshots
that actually exist: play ONCE from `start` to the last snapshot, then hold.

[start]  < 1  -> fraction of the last snapshot (legacy behaviour)
[start] >= 1  -> absolute iteration number

Why `loop: false` and not `loop: true`:
  gaden_player is driven by PlaybackSimulation::AdvanceTimestep(); with
    loop == false  and the patched player it plays start..to once and then
    holds the last field (single "Playback finished" log line, no error spam).
    loop == true   would restart from `from` forever, which is not what a
    10-minute release wants.
  `playback_initial_iteration` is the actual start (loop.from is NOT read).
"""
import os
import sys

proj = sys.argv[1] if len(sys.argv) > 1 else \
    "/home/cdb/uav_dog_plume/gaden_projects/plant_v4"
arg = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0

cfg = os.path.join(proj, "environment_configurations", "config1")
sims = sorted(os.listdir(os.path.join(cfg, "simulations")))
scene = os.path.join(cfg, "scenes", "scene1.yaml")
txt = open(scene).read()

n = 0
for s in sims:
    d = os.path.join(cfg, "simulations", s, "result")
    if os.path.isdir(d):
        n = max(n, len(os.listdir(d)))
last = max(n - 1, 0)
start = int(round(arg * last)) if arg < 1.0 else int(round(arg))
start = max(0, min(start, last))

out = ["# One source; play ONCE from `from` to `to`, then hold (no looping).",
       "# `to` must equal the last snapshot, `from` must sit after the field has",
       "# become statistically steady.  Regenerate after every re-run with:",
       "#   python3 scripts/v4/set_loop_v4.py gaden_projects/plant_v4 30",
       "playback_initial_iteration: %d" % start,
       "playback_loop:", "  loop: false",
       "  from: %d" % start, "  to: %d" % last, "simulations:"]
for ln in txt.split("\n"):
    if ln.strip().startswith("- sim:"):
        out.append(ln)
    elif ln.strip().startswith("gas_color:"):
        out.append(ln)
open(scene, "w", newline="\n").write("\n".join(out) + "\n")
print("scene1.yaml: %d snapshots, play ONCE %d..%d (t %d s .. %d s @2 s), "
      "then hold for %.1f min" % (n, start, last, start * 2, last * 2,
                                  (last - start) * 2 / 60.0))
