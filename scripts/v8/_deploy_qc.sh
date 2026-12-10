#!/usr/bin/env bash
# deploy the QC report, tidy the probe scripts
set -u
V8=/home/cdb/uav_dog_plume/scripts/v8
WIN="/mnt/d/workbuddyhuancun/无人机与机器狗溯源"

mkdir -p "$V8/_scratch"
for f in _probe_occ.py _probe_axis.py _probe_slice.py _probe_levels.py; do
  [ -f "$V8/$f" ] && mv -f "$V8/$f" "$V8/_scratch/$f" && echo "moved $f -> _scratch/"
done

cp "$WIN/_work/v8/07_v8_qc_report.md" /home/cdb/uav_dog_plume/docs/07_v8_qc_report.md
mkdir -p "$WIN/交付_v8"
cp "$WIN/_work/v8/07_v8_qc_report.md" "$WIN/交付_v8/"

echo "--- docs ---"
ls -l /home/cdb/uav_dog_plume/docs/07_v8_qc_report.md
echo "--- scripts/v8 ---"
ls -1 "$V8" | tr '\n' ' '
echo
echo "--- _scratch ---"
ls -1 "$V8/_scratch" | tr '\n' ' '
echo
