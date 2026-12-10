#!/usr/bin/env python3
"""Retune the filament parameters of every simulation in a GADEN project.

    tune_sim.py <project> [key=value ...]

Example:
    tune_sim.py ~/uav_dog_plume/gaden_projects/plant_100m \
        filamentInitialSigma=100 filamentGrowthGamma=200 numFilaments_sec=20

Why this script exists: **filamentInitialSigma and filamentGrowthGamma are in
centimetres, not metres.**  The core does

    float distance_cm = 100 * length(filament.position - samplePoint);
    ppm = ConcentrationAtCenter(filament) * exp(-(distance_cm^2)/(2*sigma^2));

and GetAABB() uses `position +- sigma * 3 / 100` (metres).  So sigma is the
Gaussian standard deviation in cm.  Setting it to 0.3 thinking "0.3 metres"
gives a 3 mm blob whose 3-sigma support never reaches a 1 m cell centre: the
whole concentration field comes back as 0.  The shipped examples use
cell_size 0.1 m with filamentInitialSigma 10, i.e. sigma == one cell.
"""
import glob
import os
import re
import sys

proj = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser(
    "~/uav_dog_plume/gaden_projects/plant_100m")
pairs = {}
for a in sys.argv[2:]:
    k, _, v = a.partition("=")
    pairs[k.strip()] = v.strip()

sims = sorted(glob.glob(os.path.join(
    proj, "environment_configurations", "config1", "simulations", "*", "sim.yaml")))
if not sims:
    sys.exit("no sim.yaml found")

for path in sims:
    with open(path) as f:
        text = f.read()
    changed = []
    for k, v in pairs.items():
        new, n = re.subn(rf"(?m)^{k}:\s*\S+", f"{k}: {v}", text)
        if n == 0:
            # key absent: append it after the last non-comment line
            text = text.rstrip("\n") + f"\n{k}: {v}\n"
            changed.append(f"{k}=ADDED:{v}")
        else:
            text = new
            changed.append(f"{k}={v}")
    with open(path, "w") as f:
        f.write(text)
    print(f"{os.path.basename(os.path.dirname(path)):14s} " + " ".join(changed))

print("\n--- resulting filament blocks ---")
for path in sims:
    with open(path) as f:
        for line in f:
            if re.match(r"^(filament|numFilaments|saveDelta|deltaTime|expectedNum)", line):
                print(f"{os.path.basename(os.path.dirname(path)):14s} {line.rstrip()}")
