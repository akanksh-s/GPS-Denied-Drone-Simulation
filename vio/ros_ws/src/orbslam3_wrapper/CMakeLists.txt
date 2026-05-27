cmake_minimum_required(VERSION 3.8)
project(orbslam3_wrapper)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# =========================
# Dependencies
# =========================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(OpenCV REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)


find_package(Eigen3 REQUIRED)
find_package(OpenGL REQUIRED)
find_package(GLEW REQUIRED)

# =========================
# Paths
# =========================
set(ORB_SLAM3_ROOT /home/tejas/Drone/vio/ORB_SLAM3)
set(PANGOLIN_ROOT /home/tejas/Drone/vio/Pangolin/build)

# =========================
# Executable
# =========================
add_executable(orbslam3_node
  src/orbslam3_node.cpp
  src/orbslam3_output.cpp
)

# =========================
# Include dirs
# =========================
target_include_directories(orbslam3_node PRIVATE
  include

  # ORB-SLAM3
  ${ORB_SLAM3_ROOT}
  ${ORB_SLAM3_ROOT}/include
  ${ORB_SLAM3_ROOT}/include/CameraModels
  ${ORB_SLAM3_ROOT}/Thirdparty/Sophus
  ${ORB_SLAM3_ROOT}/Thirdparty/Sophus/sophus

  # Pangolin (NEW style)
  ${PANGOLIN_ROOT}/include

  # Other deps
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${OPENGL_INCLUDE_DIR}
  ${GLEW_INCLUDE_DIRS}
)

# =========================
# ROS deps
# =========================
ament_target_dependencies(orbslam3_node
  rclcpp
  sensor_msgs
  cv_bridge
  message_filters
  px4_msgs
  geometry_msgs
  nav_msgs
  tf2_ros
)

# =========================
# Library paths
# =========================
target_link_directories(orbslam3_node PRIVATE
  ${ORB_SLAM3_ROOT}/lib
  ${PANGOLIN_ROOT}
)

# =========================
# Link libraries (IMPORTANT)
# =========================
target_link_libraries(orbslam3_node
  ORB_SLAM3

  # Pangolin split libs
  pango_core
  pango_display
  pango_opengl
  pango_windowing
  pango_geometry
  pango_plot

  ${OpenCV_LIBS}
  ${OPENGL_LIBRARIES}
  ${GLEW_LIBRARIES}
  pthread
)

# =========================
# RPATH (runtime safety)
# =========================
set_target_properties(orbslam3_node PROPERTIES
  BUILD_RPATH "${PANGOLIN_ROOT}"
  INSTALL_RPATH "${PANGOLIN_ROOT}"
)

# =========================
# Install
# =========================
install(TARGETS orbslam3_node
  DESTINATION lib/${PROJECT_NAME}
)
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}/)
ament_package()
