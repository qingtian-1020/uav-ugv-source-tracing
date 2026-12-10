#!/bin/bash
# Fetch olfaction_msgs (ROS 2) -- required only by GADEN's optional simulated_* sensor nodes
set +u
export GIT_TERMINAL_PROMPT=0
DEST=$HOME/uav_dog_plume/third_party/olfaction_msgs
if [ -d "$DEST" ] && [ -f "$DEST/package.xml" ]; then
    echo "ALREADY_PRESENT"
    exit 0
fi
rm -rf "$DEST"
echo "=== clone ==="
timeout 120 git -c http.lowSpeedLimit=1000 -c http.lowSpeedTime=30 \
    clone --depth 1 https://github.com/tomlankhorst/olfaction_msgs.git "$DEST" 2>&1 | tail -20
rc=$?
echo "clone exit=$rc"
if [ $rc -ne 0 ]; then
    echo "OLFACTION_FAIL"
    exit 1
fi
echo "=== contents ==="
ls -1 "$DEST"
echo "OLFACTION_OK"
