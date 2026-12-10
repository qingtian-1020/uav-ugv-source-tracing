#!/usr/bin/env python3
"""Regenerate scene1.yaml so gaden_player loops over the snapshots that exist.

Two things matter here.

1. gaden_player's PlaybackSimulation::AdvanceTimestep() does not stop gracefully
   at the end of the data - it logs "File ... does not exist!" every tick
   forever.  Keeping a long-running simulation alive therefore requires looping,
   which needs an exact `to` index.  That index depends on how many snapshots the
   filament run produced, so it has to be recomputed after every simulation.

2. `from` decides how mature the plume is when playback starts.  At iteration 0
   the source has only just begun emitting and every concentration is 0, so a
   probe taken right after startup sees an empty field.  Starting the loop at a
   late iteration (default: 70% through the run) gives a fully developed plume
   from the first tick.

Usage:
    set_scene_loop.py [project] [from_fraction 0..1]
"""
import glob
import os
import re
import sys

proj = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser(
    "~/uav_dog_plume/gaden_projects/plant_100m")
from_frac = float(sys.argv[2]) if len(sys.argv) > 2 else 0.70

cfg = os.path.join(proj, "environment_configurations", "config1")
scene = os.path.join(cfg, "scenes", "scene1.yaml")
simdir = os.path.join(cfg, "simulations")

# display colours: source 1 amber (heavy, pools low), source 2 blue (buoyant)
COLORS = {
    "sim_pocl3": [1.0, 0.85, 0.15],
    "sim_toluene": [0.20, 0.60, 1.00],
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
    print(f"  {name:14s} files={n:5d} max_index={mx}")

if not inventory:
    sys.exit("no simulations found")

last = min(mx for _, mx, _ in inventory)
if len({mx for _, mx, _ in inventory}) > 1:
    print(f"WARNING: last indices differ, looping to the smallest ({last})")

start = int(round(last * max(0.0, min(from_frac, 0.95))))

lines = [
    "# Playback scene: both sources are played simultaneously by gaden_player.",
    "# Regenerate with `python3 scripts/set_scene_loop.py <project> <from_frac>`",
    "# after re-running the filament simulation - `to` must match the snapshot",
    "# count or the player spams 'File ... does not exist!' forever, and `from`",
    "# must be late enough that the plume has reached a statistically steady",
    "# state (at iteration 0 the concentration field is still empty).",
    "# playback_initial_iteration must equal `from`, otherwise playback starts",
    "# at 0 and only reaches the mature part of the loop after a full cycle.",
    f"playback_initial_iteration: {start}",
    "playback_loop:",
    "  loop: true",
    f"  from: {start}",
    f"  to: {last}",
    "simulations:",
]
for name, _, _ in inventory:
    c = COLORS.get(name, [0.5, 0.5, 0.5])
    lines.append(f"  - sim: {name}")
    lines.append(f"    gas_color: [{c[0]}, {c[1]}, {c[2]}]")

text = "\n".join(lines) + "\n"
with open(scene, "w") as f:
    f.write(text)

print(f"\nrewrote {scene}  (loop {start}..{last}, "
      f"{last - start + 1} snapshots ~= {(last - start + 1) * 0.53:.0f} s of sim time)\n")
print(text)
