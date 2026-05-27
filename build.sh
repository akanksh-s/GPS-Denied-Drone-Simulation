#!/bin/bash

# -------- Terminal 1: PX4 SITL --------
gnome-terminal --title="PX4 SITL" -- bash -c "
cd ~/Drone/PX4/PX4-Autopilot || exit;
make clean;
make px4_sitl gz_x500_depth_baylands;
exec bash
"

sleep 2

# -------- Terminal 2: QGroundControl --------
gnome-terminal --title="QGroundControl" -- bash -c "
cd ~/Downloads || exit;
./QGroundControl-x86_64.AppImage;
exec bash
"

sleep 2

# -------- Terminal 3: Micro XRCE Agent --------
gnome-terminal --title="MicroXRCEAgent" -- bash -c "
cd /usr/local/bin || exit;
MicroXRCEAgent udp4 -p 8888;
exec bash
"

sleep 2

# -------- Terminal 4: px4_ros_com launches --------
gnome-terminal --title="PX4 ROS COM" -- bash -c "
cd ~/Drone/px4_ws || exit;
source install/setup.bash;
ros2 launch px4_ros_com camera_imu.launch.py &
ros2 launch px4_ros_com imu.launch.py;
exec bash
"

sleep 2

# -------- Terminal 5: camera_bridge launches --------
gnome-terminal --title="Camera Bridge" -- bash -c "
cd ~/Drone/camera_bridge_ws || exit;
source install/setup.bash;
ros2 launch camera_bridge camera_left.launch.py &
ros2 launch camera_bridge camera_right.launch.py;
exec bash
"

sleep 2

# -------- Terminal 7: Robot State Publisher --------
gnome-terminal --title="Robot State Publisher" -- bash -c "
ros2 run robot_state_publisher robot_state_publisher \
/home/tejas/Drone/drone.urdf;
exec bash
"

sleep 2

# -------- Terminal 8: TF Tree Monitor --------
#gnome-terminal --title="TF Tree Monitor" -- bash -c "
#ros2 run tf2_tools view_frames
#exec bash
#"

sleep 30

# -------- Terminal 6: ORB-SLAM3 --------
gnome-terminal --title="ORB-SLAM3" -- bash -c "
cd ~/Drone/vio/ros_ws || exit;
source install/setup.bash;
ros2 launch orbslam3_wrapper orbslam3.launch.py;
exec bash
"

