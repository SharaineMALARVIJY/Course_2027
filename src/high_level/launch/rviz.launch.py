#!/usr/bin/env python3
"""Ouvrir la vue RViz2 de cartographie et de navigation."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    fichier = Path(get_package_share_directory('high_level')) / 'config' / 'navigation.rviz'
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=str(fichier)),
        Node(package='pointcloud_to_laserscan', executable='laserscan_to_pointcloud_node',
             name='rviz_scan_cloud', output='screen',
             remappings=[('scan_in', '/scan'), ('cloud', '/rviz/scan_cloud')]),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', LaunchConfiguration('config')]),
    ])
