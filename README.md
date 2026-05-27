<<<<<<< HEAD
# GPS-Denied-Drone-Simulation
=======
## Overview
This repository contains notes and helper scripts for integrating PX4 with ROS 2 using Micro XRCE-DDS.  
Environment used for these instructions:

- **OS:** Ubuntu 24.04  
- **ROS 2:** Jazzy  
- **PX4:** 1.17.0-40 (17891392) — built from `main`  
- **Micro XRCE-DDS Agent:** v2.4.3

---

## Installation & References

- PX4 ROS 2 integration guide (official):  
  https://docs.px4.io/main/en/ros2/user_guide

> **Note:** The Micro XRCE-DDS Agent version required may vary by ROS 2 distribution. Check the PX4 docs for recommended agent versions.

### ROS 2
Install the ROS 2 distribution that matches your OS:
- **Ubuntu 24.04 → ROS 2 Jazzy**: https://docs.ros.org/en/jazzy/index.html 

#### Manual Launch Order (Reference)

For the simulation to run correctly, start **QGroundControl** to provide the required MAVLink heartbeat. All vehicle control is then handled through ROS 2.

1. PX4 SITL + Gazebo  
2. QGroundControl / MAVProxy
3. Micro XRCE-DDS Agent  
4. PX4 ROS 2 communication  
5. Camera bridge (stereo)  
6. ORB-SLAM3  
7. Robot state publisher  

##### PX4 update:

- Updated the SDF file of the x500_depth Gazebo model to add a stereo camera. The relevant modified files are included.

###### NOTE
- For the simulation to run correctly, start QGroundControl to provide the required MAVLink heartbeat. All vehicle control is then handled through ROS2.
- If you are launching different gazebo model then first you need to : make clean and then launch the PX4 and gazebo. Also update the camera.launch.py file with the world model you choosed to launch gazebo with. 
- drone.urdf file is create for visualizing the TF in rviz2 between different coordinate frames. Launch rviz2 and add the TF option to visualize it.
- Modify build.sh file according to your folder path.
 
---

####### One-Command Multi-Terminal Launch

Copy and update the path accordingly into a terminal:

```bash
gnome-terminal \
-- bash -c "cd ../PX4-Autopilot && make clean && make px4_sitl gz_x500_depth_baylands; exec bash" \
-- bash -c "./QGroundControl-x86_64.AppImage; exec bash" \
-- bash -c "cd /usr/local/bin && MicroXRCEAgent udp4 -p 8888; exec bash" \
-- bash -c "cd ../px4_ws && source install/setup.bash && ros2 launch px4_ros_com camera_imu.launch.py; exec bash" \
-- bash -c "cd ../px4_ws && source install/setup.bash && ros2 launch px4_ros_com imu.launch.py; exec bash" \
-- bash -c "cd ../camera_bridge_ws && source install/setup.bash && ros2 launch camera_bridge camera_left.launch.py; exec bash" \
-- bash -c "cd ../camera_bridge_ws && source install/setup.bash && ros2 launch camera_bridge camera_right.launch.py; exec bash" \
-- bash -c "cd ../vio/ros_ws && source install/setup.bash && ros2 launch orbslam3 orbslam3.launch.py; exec bash" \
-- bash -c "ros2 run robot_state_publisher robot_state_publisher /home/tejas/Drone/drone.urdf; exec bash" \


>>>>>>> f69c146 (Initial commit of drone navigation project)
