#!/bin/bash
# 语法与依赖检查（不启动 player，只验证文档里的代码能 import / 编译）
source /opt/ros/jazzy/setup.bash
source "$HOME/uav_dog_plume/gaden_ws/install/setup.bash"

echo "=== rclpy / gaden_msgs 可用性 ==="
python3 - <<'PY'
try:
    import rclpy
    print("rclpy OK")
except Exception as e:
    print("rclpy FAIL:", e)

try:
    from gaden_msgs.srv import GasPosition, WindPosition
    print("gaden_msgs.srv OK")
    print("  GasPosition request 字段:",
          [f.name for f in GasPosition.Request.get_fields_and_field_types().items()])
    print("  GasPositionClient 类型:", GasPosition.Request.__name__)
except Exception as e:
    print("gaden_msgs FAIL:", e)

try:
    from std_msgs.msg import Float32MultiArray
    print("std_msgs OK")
except Exception as e:
    print("std_msgs FAIL:", e)
PY

echo
echo "=== 桥接节点语法检查 ==="
python3 -m py_compile /mnt/d/workbuddyhuancun/无人机与机器狗溯源/_work/v8/sensor_bridge.py \
  && echo "sensor_bridge.py 语法 OK"
