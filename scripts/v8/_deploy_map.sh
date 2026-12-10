#!/usr/bin/env bash
# deploy the file-map document and tidy the pycache left by the launch test
set -u
BASE=/home/cdb/uav_dog_plume
SRC="/mnt/d/workbuddyhuancun/无人机与机器狗溯源/_work/v8"
cp "$SRC/06_v8_file_map.md" "$BASE/docs/06_v8_file_map.md"
rm -rf "$BASE/gaden_projects/plant_100m_v8/launch/__pycache__"
mkdir -p "/mnt/d/workbuddyhuancun/无人机与机器狗溯源/交付_v8"
cp "$SRC/06_v8_file_map.md" "/mnt/d/workbuddyhuancun/无人机与机器狗溯源/交付_v8/"
echo "--- docs ---"
ls -l "$BASE/docs/06_v8_file_map.md"
echo "--- launch ---"
ls -1 "$BASE/gaden_projects/plant_100m_v8/launch"
echo "--- 交付 ---"
ls -1 "/mnt/d/workbuddyhuancun/无人机与机器狗溯源/交付_v8"
