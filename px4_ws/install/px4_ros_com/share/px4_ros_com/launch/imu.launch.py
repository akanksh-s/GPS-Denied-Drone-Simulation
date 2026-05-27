from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    gz_topic = "/world/baylands/model/x500_depth_0/link/base_link/sensor/imu_sensor/imu"

    return LaunchDescription([
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                f"{gz_topic}@sensor_msgs/msg/Imu[gz.msgs.IMU"
            ],
            remappings=[
                (gz_topic, '/imu')
            ],
            parameters=[
                {'use_sim_time': True}
            ],
            output='screen'
        ),
    ])

