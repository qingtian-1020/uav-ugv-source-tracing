#!/usr/bin/env bash
# 鏈€缁堜氦浠樿嚜妫€锛氬彧璇伙紝涓嶉噸璺戜豢鐪?set -u
ROOT=/home/cdb/uav_dog_plume
OUT=$ROOT/plume_export

echo "== 1. 鍏抽敭鑴氭湰 =="
for f in run_dispersion.sh export_plume.py plot_plume.py make_gaden_project.py set_scene_loop.py; do
  [ -f "$ROOT/scripts/$f" ] && printf "  OK   %-24s %6s bytes\n" "$f" "$(stat -c%s "$ROOT/scripts/$f")" || echo "  MISS $f"
done

echo "== 2. 閰嶇疆 =="
CFG=$ROOT/gaden_projects/plant_100m/environment_configurations/config1
for f in "$CFG/config.yaml" "$CFG/simulations/sim_pocl3/sim.yaml" "$CFG/simulations/sim_toluene/sim.yaml" "$CFG/scenes/scene1.yaml"; do
  [ -f "$f" ] && echo "  OK   ${f#$ROOT/}" || echo "  MISS $f"
done
echo "  --- sim_pocl3 鍏抽敭琛?---"
grep -E "position:|gasType|filamentInitialSigma|filamentGrowthGamma|numFilaments_sec" "$CFG/simulations/sim_pocl3/sim.yaml" | sed 's/^/    /'
echo "  --- scene1 鍏抽敭琛?---"
grep -E "playback_initial_iteration|loop:|from:|to:" "$CFG/scenes/scene1.yaml" | sed 's/^/    /'

echo "== 3. 鍗犵敤鏍呮牸缁熻 =="
python3 - <<'PY'
import re, collections, os
p = "/home/cdb/uav_dog_plume/gaden_projects/plant_100m/environment_configurations/config1/OccupancyGrid3D.csv"
if not os.path.exists(p):
    print("    OccupancyGrid3D.csv 缂哄け")
else:
    vals = []
    with open(p) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            vals.extend(int(v) for v in re.findall(r"\d+", line))
    c = collections.Counter(vals)
    tot = len(vals)
    print(f"    total={tot}  (expect 300000)")
    for k, name in ((0, "Free"), (1, "Solid"), (2, "Outlet")):
        print(f"    {name:7s} {c.get(k,0):7d}  {c.get(k,0)/max(tot,1)*100:6.2f}%")
PY

echo "== 4. 浜х墿 =="
python3 - <<'PY'
import numpy as np, glob, os, csv
out = "/home/cdb/uav_dog_plume/plume_export"
files = sorted(glob.glob(out + "/plume_*.npz"))
print(f"    npz 鏂囦欢鏁?= {len(files)}")
if files:
    z = np.load(files[0])
    print("    keys =", list(z.keys()))
    a = z["conc"]
    print(f"    conc shape={a.shape} dtype={a.dtype} max={a.max():.1f} nonzero={int((a>0).sum())}")
rows = list(csv.DictReader(open(out + "/summary.csv")))
print(f"    summary.csv 琛屾暟 = {len(rows)}")
for r in rows[-2:]:
    print(f"      {r['snapshot']} {r['species']:9s} peak={float(r['peak_ppm']):8.1f} ppm "
          f"@({r['peak_x']},{r['peak_y']},{r['peak_z']})  cells>0.1ppm={r['cells_above_0p1ppm']}")
pngs = sorted(glob.glob(out + "/*.png"))
print(f"    png 鏂囦欢鏁?= {len(pngs)}")
for p in pngs:
    print(f"      {os.path.basename(p):24s} {os.path.getsize(p):7d} B")
PY

echo "== 5. 鏂囨。 =="
wc -l "$ROOT/docs/README.md" "$ROOT/docs/02_gaden_two_sources.md" 2>/dev/null | sed 's/^/    /'
