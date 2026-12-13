cmake_minimum_required(VERSION 3.21)
project(nav_goal_ros LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DirectionalCell.msg"
  "msg/Observation.msg"
  "msg/DebugTrajectory.msg"
  DEPENDENCIES geometry_msgs std_msgs)
rosidl_get_typesupport_target(cpp_types "${PROJECT_NAME}" "rosidl_typesupport_cpp")

# Build the same core as the offline replay, with no dependency on an overlay.
set(core_dir "${CMAKE_CURRENT_SOURCE_DIR}/../..")
# ament defaults to shared libraries. Keep the parent repository's core
# inside the executable, independent of the colcon build tree.
set(BUILD_SHARED_LIBS OFF)
add_subdirectory("${core_dir}" nav_goal_core EXCLUDE_FROM_ALL)
add_library(debug_adapter STATIC src/adapter.cpp src/node.cpp)
target_include_directories(debug_adapter PUBLIC include)
target_link_libraries(debug_adapter nav_goal "${cpp_types}")
ament_target_dependencies(debug_adapter rclcpp rcl_interfaces geometry_msgs std_msgs)
add_executable(debug_node src/main.cpp)
target_link_libraries(debug_node debug_adapter)
install(TARGETS debug_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS examples/flat_scan.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(rosgraph_msgs REQUIRED)
  ament_add_gtest(adapter_test test/adapter_test.cpp TIMEOUT 90)
  ament_target_dependencies(adapter_test rosgraph_msgs)
  target_include_directories(adapter_test PRIVATE "${core_dir}/apps")
  target_link_libraries(adapter_test debug_adapter)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
