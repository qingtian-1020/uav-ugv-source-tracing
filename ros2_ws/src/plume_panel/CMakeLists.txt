cmake_minimum_required(VERSION 3.8)
project(plume_panel)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(std_srvs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

# PlumePanel 里有 Q_OBJECT，靠 AUTOMOC 生成 moc。
set(CMAKE_AUTOMOC ON)

add_library(${PROJECT_NAME} SHARED
  src/plume_panel.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
)

target_link_libraries(${PROJECT_NAME}
  rviz_common::rviz_common
  Qt5::Widgets
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  std_srvs
  pluginlib
)

# 让 RViz 的 pluginlib 能在 rviz_common 的搜索路径里找到这个面板。
pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(FILES plugins_description.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
