#!/usr/bin/env bash
# reset_all_v8.sh -- v8 场景把三台平台挪回出生点（就地 set_pose，不重启场景）。
#   b2   → (43, 3, 0.35)   与 launch SCENES["v8"]["b2_at"] 一致
#   uav1 → (50, 70, 0.05)  与 SCENES["v8"]["uav1_at"] 一致
#   uav2 → (68, 55, 0.05)  与 SCENES["v8"]["uav2_at"] 一致
# v8 的 gz world 名是 chemical_plant（v4 是 chemical_plant_v4），写错会静默无效。
set +u
source /opt/ros/jazzy/setup.bash

WORLD=chemical_plant

put() {
  local name="$1" x="$2" y="$3" z="$4"
  gz service -s "/world/$WORLD/set_pose" \
    --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"$name\", position: {x: $x, y: $y, z: $z}, orientation: {x: 0, y: 0, z: 0, w: 1}" \
    > /dev/null 2>&1
  echo "[reset] $name → ($x, $y, $z)"
}

put b2    43   3   0.35
put uav1  50   70  0.05
put uav2  68   55  0.05

sleep 3
for m in b2 uav1 uav2; do
  echo -n "  $m: "
  gz model -m "$m" -p 2>/dev/null | tail -2 | tr '\n' ' '
  echo
done
