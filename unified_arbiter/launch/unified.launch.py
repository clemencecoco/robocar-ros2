"""Run the team's detectors together behind one arbiter.

The stop-sign and color detectors each open the OAK-D directly, and only
one process can own the camera, so pick one with camera_feature:=stop_sign|color|none.
LiDAR avoidance always runs. Start the VESC and LiDAR from ucsd_robocar_hub2 first.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('unified_arbiter'),
                          'config', 'arbiter.yaml')
    feature = DeclareLaunchArgument(
        'camera_feature', default_value='stop_sign',
        choices=['stop_sign', 'color', 'none'])

    return LaunchDescription([
        feature,
        Node(package='unified_arbiter', executable='unified_arbiter',
             name='unified_arbiter', parameters=[params], output='screen'),
        Node(package='final_project_batmobile', executable='constant_speed',
             name='constant_speed', output='screen'),
        Node(package='final_project_batmobile', executable='lidar_detection_final',
             name='lidar_detection_final', output='screen'),
        Node(package='final_project_batmobile', executable='stopsign_executable',
             name='stopsign_detector_node', output='screen',
             condition=LaunchConfigurationEquals('camera_feature', 'stop_sign')),
        Node(package='final_project_batmobile', executable='color_detector',
             name='color_detector', output='screen',
             condition=LaunchConfigurationEquals('camera_feature', 'color')),
    ])
