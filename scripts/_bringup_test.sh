#!/bin/bash
# Run the full bring-up headless and verify the whole chain end to end.
#
# Checks, in order:
#   1. every expected ROS topic exists at the documented absolute name
#   2. /b2/odom actually moves (the dog does not wedge or fall through)
#   3. /plume/b2/gas_ppm goes non-zero when the dog walks into the plume
#   4. no repeated "does not exist" / bridge errors
set +u
BASE=$HOME/uav_dog_plume
LOG=/tmp/bringup.log
rm -f "$LOG"

source /opt/ros/jazzy/setup.bash
source "$BASE/gaden_ws/install/setup.bash"
source "$BASE/ros2_ws/install/setup.bash"

ros2 launch plume_bringup plant_sim.launch.py \
    headless:=true patrol:=true > "$LOG" 2>&1 &
LPID=$!
trap 'kill -INT $LPID 2>/dev/null; sleep 3; kill $LPID 2>/dev/null' EXIT

echo "waiting for /plume/b2/gas_ppm ..."
for i in $(seq 1 45); do
    ros2 topic list 2>/dev/null | grep -qx "/plume/b2/gas_ppm" && break
    sleep 1
done
echo "  up after ${i}s"

echo
echo "=== ROS topics ==="
ros2 topic list 2>/dev/null | sort

echo
echo "=== services ==="
ros2 service list 2>/dev/null | grep -E "odor|wind" | sort

echo
echo "=== topic rates ==="
for t in /b2/odom /b2/imu /plume/b2/pose /plume/b2/wind \
         /plume/b2/gas_ppm /plume/b2/detection; do
    printf '%-26s ' "$t"
    timeout 6 ros2 topic hz "$t" 2>/dev/null | grep -m1 "average rate" || echo "(no data)"
done

echo
echo "=== dog trajectory + sampled gas, one line every 5 s ==="
python3 - <<'PY'
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray, Bool

rclpy.init()
n = Node("verifier")
state = {}

n.create_subscription(Odometry, "/b2/odom", lambda m: state.update(
    pos=(m.pose.pose.position.x, m.pose.pose.position.y,
         m.pose.pose.position.z)), 10)
n.create_subscription(Float32MultiArray, "/plume/b2/gas_ppm", lambda m: state.update(
    gas=list(m.data), labels=[d.label for d in m.layout.dim]), 10)
n.create_subscription(Bool, "/plume/b2/detection",
                      lambda m: state.update(det=m.data), 10)

t0 = time.time()
last = 0.0
maxg = 0.0
hits = 0
while time.time() - t0 < 120:
    rclpy.spin_once(n, timeout_sec=0.2)
    el = time.time() - t0
    if "pos" in state and el - last >= 5.0:
        last = el
        x, y, z = state["pos"]
        gas = state.get("gas", [])
        labels = state.get("labels", [])
        s = " ".join("%s=%.3g" % (l, v) for l, v in zip(labels, gas)) or "-"
        print("  t=%4.0fs  pos=(%6.2f,%6.2f,%5.2f)  det=%-5s  %s"
              % (el, x, y, z, state.get("det"), s))
        if gas:
            maxg = max(maxg, max(gas))
            if max(gas) > 1.0:
                hits += 1
print("  max sampled concentration: %.4g ppm" % maxg)
print("  samples above 1 ppm: %d" % hits)
n.destroy_node()
rclpy.shutdown()
PY

echo
echo "=== launch log: errors only ==="
grep -iE "\[ERROR\]|does not exist|Failed|Exception" "$LOG" | sort | uniq -c | head -20
echo "(nothing above == clean)"

kill -INT $LPID 2>/dev/null
sleep 4
kill $LPID 2>/dev/null
pkill -f "gz sim" 2>/dev/null
echo done
