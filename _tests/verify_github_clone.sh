#!/usr/bin/env bash
# verify_github_clone.sh -- 从 GitHub 干净 clone 一份，验证「链路上真正要的东西」都在。
#
# 为什么不用本地目录判断：本地产物里有大量未入仓的中间件（build/install/_backup），
# 本地能跑通不代表别人 clone 下来能跑通。这里只认 GitHub 上的那一份。
set +u

TARGET=${1:-/tmp/gh_check}
REPO=git@github.com:qingtian-1020/uav-ugv-source-tracing.git

rm -rf "$TARGET"
echo "== clone $REPO =="
git clone --quiet "$REPO" "$TARGET" || { echo "!! clone 失败"; exit 1; }
cd "$TARGET" || exit 1

echo "== 1. 提交与体积 =="
git log --oneline -1
echo "  跟踪文件数: $(git ls-files | wc -l)"
echo "  工作区体积: $(du -sh --exclude=.git . | cut -f1)"

echo "== 2. 关键链路文件（缺一个就跑不起来） =="
CHECKS=(
  "ros2_ws/src/click_nav_v8/click_nav_v8/click_nav_node.py"
  "ros2_ws/src/click_nav_v8/click_nav_v8/motion.py"
  "ros2_ws/src/click_nav_v8/click_nav_v8/map_connect.py"
  "ros2_ws/src/click_nav_v8/click_nav_v8/mapctl.py"
  "ros2_ws/src/click_nav_v8/config/platforms.json"
  "ros2_ws/src/click_nav_v8/config/platforms_v4.json"
  "ros2_ws/src/click_nav_v8/config/bridge.yaml"
  "ros2_ws/src/click_nav_v8/config/static_navigation_map_v8.json"
  "ros2_ws/src/click_nav_v8/config/static_navigation_map_v4.json"
  "ros2_ws/src/click_nav_v8/maps/candidates/v8/v8_gazebo_collision_15fd3e0e58d5/known.bin"
  "ros2_ws/src/click_nav_v8/maps/candidates/v4/v4_gazebo_collision_75923758e585/known.bin"
  "launch/click_nav_sim.launch.py"
  "worlds/chemical_plant_v8_gz.world"
  "worlds/chemical_plant_v4_gz.world"
  "gaden_projects/plant_100m_v8/environment_configurations/config1/scenes/scene1.yaml"
  "scripts/fetch_gaden_core.sh"
  "_tests/dog_uturn/http_uturn.py"
)
FAIL=0
for f in "${CHECKS[@]}"; do
  if [ -e "$f" ]; then echo "  [ OK ] $f"; else echo "  [MISS] $f"; FAIL=$((FAIL+1)); fi
done

echo "== 3. GADEN 播放入口（gaden_player 读的就是这里） =="
N=$(find gaden_projects -path '*simulations*' -name '*.csv' 2>/dev/null | wc -l)
echo "  simulations 下 csv 数: $N"
D=$(find gaden_projects -path '*simulations*' -type f 2>/dev/null | wc -l)
echo "  simulations 下文件总数: $D"

echo "== 4. 地图栅格 sha256 与本地对照 =="
for m in v8_gazebo_collision_15fd3e0e58d5 v4_gazebo_collision_75923758e585; do
  p=$(find ros2_ws/src/click_nav_v8/maps/candidates -name known.bin -path "*$m*" | head -1)
  if [ -n "$p" ]; then echo "  $(sha256sum "$p" | cut -c1-16)  $m"; else echo "  [MISS] $m"; fi
done

echo "== 5. third_party/gaden（LGPL 内核，进程级调用） =="
echo "  gaden 文件数: $(git ls-files third_party/gaden | wc -l)"
echo "  gaden_core 文件数: $(git ls-files | grep -c 'gaden_common/third_party/gaden_core')"

echo "== 6. 硬编码路径自检（换机器 clone 后最容易断的地方） =="
grep -rn "/home/cdb" --include='*.sh' --include='*.py' --include='*.yaml' --include='*.json' . 2>/dev/null \
  | grep -v '_tests/' | grep -v '^\./\.git/' | head -8
echo "  （上面若列出非 _tests 的绝对路径，clone 到别的用户名下会断）"

echo "== 结果 =="
if [ "$FAIL" -eq 0 ]; then echo "  LINK CHECK: PASS"; else echo "  LINK CHECK: FAIL（缺 $FAIL 项）"; fi
