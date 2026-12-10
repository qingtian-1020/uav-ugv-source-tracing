#!/usr/bin/env bash
# remove the malformed dictionary names left by the earlier CRLF episode
set -u
cd /home/cdb/uav_dog_plume/cfd/site_100m_v8/system || exit 1
python3 - <<'PY'
import os
keep = {'blockMeshDict', 'controlDict', 'decomposeParDict', 'fvSchemes',
        'fvSolution', 'snappyHexMeshDict', 'surfaceFeaturesDict'}
for f in os.listdir('.'):
    if f not in keep:
        os.remove(f)
        print('removed junk: %r' % f)
PY
echo '--- system/ now ---'
ls -1
echo '--- stray quote check ---'
ls -1b | grep "'" || echo clean
