cmake_minimum_required(VERSION 3.8)

project(terrain_analyzer)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)

include_directories(
  include
)

rosidl_generate_interfaces(
  ${PROJECT_NAME}
  "msg/TerrainAnalysis.msg"
  "msg/SlopeRegions.msg"
  "msg/TunnelStatus.msg"
  DEPENDENCIES
  std_msgs
)

add_library(
  terrain_analyzer_core
  src/terrain_analyzer.cpp
)

target_include_directories(
  terrain_analyzer_core PUBLIC
  include
)

target_link_libraries(
  terrain_analyzer_core
  Eigen3::Eigen
)


target_link_libraries(
  terrain_analyzer_core
  Eigen3::Eigen
)

add_executable(
  terrain_analyzer_node
  src/terrain_analyzer_node.cpp
)

target_link_libraries(
  terrain_analyzer_node
  terrain_analyzer_core
  Eigen3::Eigen
)

ament_target_dependencies(
  terrain_analyzer_node
  rclcpp
  sensor_msgs
  std_msgs
  nav_msgs
  visualization_msgs
  tf2
  tf2_ros
  geometry_msgs
)

rosidl_get_typesupport_target(
  cpp_typesupport_target
  ${PROJECT_NAME}
  "rosidl_typesupport_cpp"
)

target_link_libraries(
  terrain_analyzer_node
  "${cpp_typesupport_target}"
)

install(
  TARGETS
    terrain_analyzer_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib
)

install(
  TARGETS
    terrain_analyzer_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include/
)

ament_export_dependencies(
  rosidl_default_runtime
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)
install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_package()