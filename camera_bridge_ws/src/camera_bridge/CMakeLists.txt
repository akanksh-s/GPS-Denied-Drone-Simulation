cmake_minimum_required(VERSION 3.8)
project(camera_bridge)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

# ---------------------------------
# First executable
# ---------------------------------
add_executable(gz_image_bridge
  src/gz_image_bridge.cpp
)

ament_target_dependencies(gz_image_bridge
  rclcpp
  sensor_msgs
)

target_link_libraries(gz_image_bridge
  gz-transport13::core
  gz-msgs10::core
)

# ---------------------------------
# Second executable
# ---------------------------------
add_executable(gz_image_bridge_double
  src/gz_image_bridge_double.cpp
)

ament_target_dependencies(gz_image_bridge_double
  rclcpp
  sensor_msgs
)

target_link_libraries(gz_image_bridge_double
  gz-transport13::core
  gz-msgs10::core
)

add_executable(gz_image_bridge_rt_left
  src/gz_image_bridge_rt_left.cpp
)

add_executable(gz_image_bridge_rt_right
  src/gz_image_bridge_rt_right.cpp
)

ament_target_dependencies(gz_image_bridge_rt_left
  rclcpp
  sensor_msgs
)

ament_target_dependencies(gz_image_bridge_rt_right
  rclcpp
  sensor_msgs
)

target_link_libraries(gz_image_bridge_rt_left
  gz-transport13::core
  gz-msgs10::core
)

target_link_libraries(gz_image_bridge_rt_right
  gz-transport13::core
  gz-msgs10::core
)


# ---------------------------------
# Install BOTH
# ---------------------------------
install(TARGETS
  gz_image_bridge
  gz_image_bridge_double
  gz_image_bridge_rt_left
  gz_image_bridge_rt_right
  DESTINATION lib/${PROJECT_NAME}
)

# ---------------------------------
# Install launch files
# ---------------------------------
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
