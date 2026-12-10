#!/usr/bin/env bash
# group the one-off throwaway diagnostics under scripts/v8/_scratch/
set -u
V8=/home/cdb/uav_dog_plume/scripts/v8
mkdir -p "$V8/_scratch"
for f in _chk_snap.sh _chk_snap2.sh _clean_system.sh; do
  [ -f "$V8/$f" ] && mv -f "$V8/$f" "$V8/_scratch/$f" && echo "moved $f -> _scratch/"
done
rm -rf "$V8/__pycache__"
echo '--- scripts/v8 ---'
ls -1 "$V8"
echo '--- _scratch ---'
ls -1 "$V8/_scratch"
