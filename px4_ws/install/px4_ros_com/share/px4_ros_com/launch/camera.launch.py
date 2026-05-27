from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    gz_topic = "/world/baylands/model/x500_depth_0/link/camera_link/sensor/IMX214/image"

    return LaunchDescription([
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                f"{gz_topic}@sensor_msgs/msg/Image[gz.msgs.Image"
            ],
            remappings=[
                (gz_topic, '/camera')
            ],
            output='screen'
        ),
    ])
