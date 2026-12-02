#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    rplidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('rplidar_ros'),
                'launch',
                'rplidar_c1_launch.py'
            )
        )
    )

    covapsy_node = Node(
        package='low_level',
        executable='bridge_stm32.py',
        # Le nom ROS reste celui du schéma YAML et des services de calibration.
        name='stm32_uart_bridge',
        output='screen',
        emulate_tty=True,
    )

    odom_node = Node(
        package='low_level',
        executable='odom',
        name='odom_node',
        output='screen',
        emulate_tty=True
    )

    static_tf_base_link = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_footprint_to_base_link',
        output='screen',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_footprint',
            '--child-frame-id', 'base_link'
        ]
    )

    static_tf_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_link_to_laser',
        output='screen',
        arguments=[
            '--x', '0.10',
            '--y', '0.0',
            '--z', '0.10',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '3.14159',
            '--frame-id', 'base_link',
            '--child-frame-id', 'laser'
        ]
    )

    return LaunchDescription([
        rplidar_launch,
        covapsy_node,
        static_tf_base_link,
        static_tf_laser,
        odom_node
    ])
