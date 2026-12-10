#!/bin/bash
echo "=== network ==="
curl -sI -m 12 https://github.com | head -1
curl -sI -m 12 https://gitee.com | head -1
echo "=== deps present? ==="
for p in liboctomap-dev libyaml-cpp-dev libeigen3-dev libopencv-dev libboost-all-dev python3-yaml cmake build-essential; do
  s=$(dpkg -s $p 2>/dev/null | grep -m1 '^Status:' | awk '{print $4}')
  printf "%-22s %s\n" "$p" "${s:-NOT_INSTALLED}"
done
echo "=== headers ==="
for h in /usr/include/octomap/octomap.h /usr/include/yaml-cpp/yaml.h /usr/include/eigen3/Eigen/Core /usr/include/opencv4/opencv2/opencv.hpp; do
  [ -f "$h" ] && echo "OK  $h" || echo "MISS $h"
done
echo "=== python ==="
python3 -c "import numpy,yaml;print('numpy',numpy.__version__,'yaml ok')" 2>&1 | head -3
echo "=== ros ==="
echo "ROS_DISTRO=$ROS_DISTRO"
ls /opt/ros/jazzy/share | grep -E "^(cv_bridge|image_transport|ros_gz_sim|pcl_ros)$"
