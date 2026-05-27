from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock'
        ),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                # Gazebo -> ROS clock
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",

                # # Left camera
                # "/camera/left/image_raw"
                # "@sensor_msgs/msg/Image[gz.msgs.Image",

                # # Right camera
                # "/camera/right/image_raw"
                # "@sensor_msgs/msg/Image[gz.msgs.Image",

                # # IMU
                # "/world/baylands/model/x500_depth_0/link/base_link/sensor/imu_sensor/imu"
                # "@sensor_msgs/msg/Imu[gz.msgs.IMU",
            ],
            # remappings=[
            #     ("/world/baylands/model/x500_depth_0/link/camera_link/sensor/IMX214/image",
            #      "/camera/left/image_raw"),

            #     ("/world/baylands/model/x500_depth_0/link/camera_right_link/sensor/IMX214_right/image",
            #      "/camera/right/image_raw"),

            #     ("/world/baylands/model/x500_depth_0/link/base_link/sensor/imu_sensor/imu",
            #      "/imu"),
            # ],
            parameters=[
                {'use_sim_time': use_sim_time}
            ],
            output='screen'
        ),
    ])
