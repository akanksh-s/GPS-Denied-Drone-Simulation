from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='camera_bridge',
            executable='gz_image_bridge_double',
            name='gz_image_bridge_double',
            output='screen',
            parameters=[
                {'use_sim_time': True}
            ]
        ),
    ])
