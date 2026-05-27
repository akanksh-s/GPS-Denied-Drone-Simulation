from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([

        # ORB-SLAM3 wrapper
        Node(
            package='orbslam3_wrapper',
            executable='orbslam3_node',
            name='orbslam3',
            output='screen',
            parameters=[
                {
                    'vocab_path': '/home/tejas/Drone/vio/ORB_SLAM3/Vocabulary/ORBvoc.txt',
                    'config_path': '/home/tejas/Drone/vio/ros_ws/install/orbslam3_wrapper/share/orbslam3_wrapper/config/stereo_inertial.yaml',
                    'use_sim_time': True  
                }
            ]
        ),

        # Static TF: base_link → camera_link
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_camera_tf',
            arguments=[
                '0', '0', '0',
                '0', '0', '0',
                'base_link',
                'camera_link'
            ]
        )
    ])

