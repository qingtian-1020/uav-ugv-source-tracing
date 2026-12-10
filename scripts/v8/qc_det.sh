#!/usr/bin/env bash
# determinism test: same input twice -> identical snapshots?
set +u
BASE=$HOME/uav_dog_plume
CFG=$BASE/gaden_projects/plant_100m_v8/environment_configurations/config1
SRC=$CFG/simulations/sim_s1_h2s
DET=$CFG/simulations/sim_s1_det
source /opt/ros/jazzy/setup.bash
source "$BASE/gaden_ws/install/setup.bash"

rm -rf "$DET"; mkdir -p "$DET"
# fast variant: no precalculated concentrations, 10 s of simulated time
sed -e 's/^preCalculateConcentrations:.*/preCalculateConcentrations: false/' \
    -e 's/^saveDeltaTime:.*/saveDeltaTime: 1.0/' \
    -e 's/^expectedNumIterations:.*/expectedNumIterations: 100/' \
    "$SRC/sim.yaml" > "$DET/sim.yaml"

for run in 1 2; do
  rm -rf "$DET/result"
  ros2 run gaden_filament_simulator filament_simulator --ros-args \
      -p projectPath:="$CFG" -p simulationID:=sim_s1_det \
      -p sim_time:=10.0 -p limitRate:=false > /tmp/det_$run.log 2>&1
  echo "run $run: $(ls "$DET/result" | wc -l) snapshots"
  ( cd "$DET/result" && md5sum * | md5sum ) > /tmp/det_$run.md5
done

cat /tmp/det_1.md5 /tmp/det_2.md5
if cmp -s /tmp/det_1.md5 /tmp/det_2.md5; then
  echo "RESULT: 两次运行逐字节一致 —— 确定性仿真"
else
  echo "RESULT: 两次运行不同 —— 存在未固定的随机源"
fi

grep -iE "error|fail" /tmp/det_1.log | head -3
rm -rf "$DET"
echo "临时目录已清理"
