#!/usr/bin/env bash
# independent mass balance: temporarily load libfieldFunctionObjects, then restore
set +u
source /opt/openfoam12/etc/bashrc
cd /home/cdb/uav_dog_plume/cfd/site_100m_v8 || exit 1

python3 - <<'PY'
patches = ["inletW", "inletS", "outletE", "outletN", "top", "ground"]
head = """FoamFile
{
    version     2.0;
    format      ascii;
    class       dictionary;
    object      functions;
}
"""
body = []
for p in patches:
    body.append("""
flux_%s
{
    type            surfaceFieldValue;
    regionType      patch;
    name            %s;
    operation       sum;
    fields          (phi);
    writeFields     false;
    writeArea       false;
}
""" % (p, p))
open("system/functions", "w").write(head + "".join(body))
PY

cp system/controlDict system/controlDict.qcbak
sed -i 's|^libs .*|libs            ("libatmosphericModels.so" "libfieldFunctionObjects.so");|' system/controlDict
grep '^libs' system/controlDict

mkdir -p postProcessing
foamPostProcess -time 900 > /tmp/qc_flux.log 2>&1
echo "exit=$?"

echo "===== 各 patch 体积通量 sum(phi), m3/s ====="
python3 - <<'PY'
import glob
rows = []
for f in glob.glob("postProcessing/flux_*/900/surfaceFieldValue.dat"):
    p = f.split("flux_")[1].split("/")[0]
    last = open(f).read().strip().splitlines()[-1].split()
    rows.append((p, float(last[1])))
tot_in = tot_out = 0.0
for p, v in sorted(rows):
    print("  %-10s %+16.2f" % (p, v))
    if v > 0:
        tot_in += v
    else:
        tot_out += -v
print("\n  流入合计 %+.2f   流出合计 %+.2f   不平衡 %+.3e (%.2e 相对)"
      % (tot_in, tot_out, tot_in - tot_out, abs(tot_in - tot_out) / max(tot_in, 1e-9)))
PY

cp system/controlDict.qcbak system/controlDict
rm -f system/controlDict.qcbak
echo "controlDict restored:"
grep '^libs' system/controlDict
