#!/bin/bash
# 构建交接包 handoff_v8/（给做溯源的队员）
set -e
BASE=$HOME/uav_dog_plume
H=$BASE/handoff_v8
ADMIN_SRC=/mnt/d/workbuddyhuancun/无人机与机器狗溯源/_work/v8

rm -rf "$H"
mkdir -p "$H/plume"

cp "$BASE"/plume_export_v8/*.npz "$H/plume/"
cp "$BASE"/plume_export_v8/summary.csv "$H/"
cp "$BASE"/cfd/wind_v8_at_cell_centers.csv "$H/"
cp "$ADMIN_SRC/plume_sampler.py" "$H/"

echo "--- 体积 ---"
du -sh "$H" "$H"/*
echo "--- npz 数量 ---"
ls "$H/plume" | wc -l
