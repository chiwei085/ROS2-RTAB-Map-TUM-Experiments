cmake_minimum_required(VERSION 3.8)
project(tum_dataset_tools)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)

add_executable(tum_xyz_feed
  src/tum_xyz_feed.cpp
)
target_include_directories(tum_xyz_feed PRIVATE include)
target_link_libraries(tum_xyz_feed ${OpenCV_LIBS})
ament_target_dependencies(tum_xyz_feed
  rclcpp
  rcl_interfaces
  sensor_msgs
  rosgraph_msgs
)

add_executable(tum_feed_inspector
  src/tum_feed_inspector.cpp
)
target_include_directories(tum_feed_inspector PRIVATE include)
ament_target_dependencies(tum_feed_inspector
  rclcpp
  rcl_interfaces
  sensor_msgs
)

install(
  TARGETS tum_xyz_feed tum_feed_inspector
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

ament_package()
