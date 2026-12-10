#!/usr/bin/env bash
# reset_all.sh -- 把三台平台一起挪回出生点，避免无人机停在地面的落点
# 挡住狗的目标点（fleet 的 _target_parked 会直接拒）。
#   b2   → (-4, -6, 0.45) yaw 0
#   uav1 → (-20, -20, 0.05)   挪离狗的活动区
#   uav2 → (10, -20, 0.05)
set +u
source /opt/ros/jazzy/setup.bash

put() {
  local name="$1" x="$2" y="$3" z="$4"
  gz service -s /world/chemical_plant_v4/set_pose \
    --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"$name\", position: {x: $x, y: $y, z: $z}, orientation: {x: 0, y: 0, z: 0, w: 1}" \
    > /dev/null 2>&1
  echo "[reset] $name → ($x, $y, $z)"
}

put b2   -4   -6   0.45
put uav1 -20  -20  0.05
put uav2  10  -20  0.05

sleep 3
for m in b2 uav1 uav2; do
  echo -n "  $m: "
  gz model -m "$m" -p 2>/dev/null | tail -2 | tr '\n' ' '
  echo
done
