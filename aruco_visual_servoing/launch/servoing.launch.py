import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    aruco_params = os.path.join(
        get_package_share_directory('aruco_visual_servoing'),
        'config',
        'aruco_params.yaml'
    )

    # 1. Start the camera detection engine node
    aruco_node = Node(
        package='aruco_visual_servoing',
        executable='aruco_detector',  # Matches the console script key in setup.py
        parameters=[aruco_params, {'use_sim_time': True}],
        output='screen'
    )

    # 2. Start the autonomous tracking state machine node
    visual_servoing_node = Node(
        package='aruco_visual_servoing',
        executable='visual_servoing_node',  # Matches the console script key in setup.py
        name='sequential_aruco_chaser',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    return LaunchDescription([
        aruco_node,
        visual_servoing_node
    ])
