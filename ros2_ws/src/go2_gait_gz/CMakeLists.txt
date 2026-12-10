cmake_minimum_required(VERSION 3.16)
project(go2_gait_gz CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(go2_gait_gz SHARED
  src/Go2GaitPlugin.cpp
  vendor/controller_common/src/FSM/BaseFixedStand.cpp
  vendor/controller_common/src/FSM/StateFixedDown.cpp
  vendor/controller_common/src/FSM/StatePassive.cpp
  vendor/unitree_guide_controller/src/control/BalanceCtrl.cpp
  vendor/unitree_guide_controller/src/control/Estimator.cpp
  vendor/unitree_guide_controller/src/control/LowPassFilter.cpp
  vendor/unitree_guide_controller/src/gait/FeetEndCalc.cpp
  vendor/unitree_guide_controller/src/gait/GaitGenerator.cpp
  vendor/unitree_guide_controller/src/gait/WaveGenerator.cpp
  vendor/unitree_guide_controller/src/robot/QuadrupedRobot.cpp
  vendor/unitree_guide_controller/src/robot/RobotLeg.cpp
  vendor/unitree_guide_controller/src/FSM/StateFixedStand.cpp
  vendor/unitree_guide_controller/src/FSM/StateFreeStand.cpp
  vendor/unitree_guide_controller/src/FSM/StateTrotting.cpp
  vendor/unitree_guide_controller/src/quadProgpp/Array.cc
  vendor/unitree_guide_controller/src/quadProgpp/QuadProg++.cc
)

target_include_directories(go2_gait_gz PRIVATE
  ${orocos_kdl_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/vendor/shim
  ${CMAKE_CURRENT_SOURCE_DIR}/vendor/controller_common/include
  ${CMAKE_CURRENT_SOURCE_DIR}/vendor/unitree_guide_controller/include
  ${CMAKE_CURRENT_SOURCE_DIR}/vendor/unitree_guide_controller/src
)

target_link_libraries(go2_gait_gz
  gz-sim8::gz-sim8
  gz-plugin2::register
  gz-transport13::gz-transport13
  rclcpp::rclcpp
  kdl_parser::kdl_parser
  ${orocos_kdl_LIBRARIES}
  Eigen3::Eigen
)

install(TARGETS go2_gait_gz
  LIBRARY DESTINATION lib
)
install(DIRECTORY urdf models launch
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()
