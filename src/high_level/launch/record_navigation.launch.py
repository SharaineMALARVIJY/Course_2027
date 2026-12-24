"""Enregistrer un essai Nav2. Arrêter avec Ctrl+C pour fermer le bag."""

from datetime import datetime
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


TOPICS = (
    '/stm32', '/odom', '/tf', '/tf_static', '/scan', '/range',
    '/initialpose', '/amcl_pose', '/pose', '/map', '/goal_pose', '/plan',
    '/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel', '/cmd_ackermann',
    '/cmd_vel_collision_checked', '/cmd_vel_backup', '/collision_monitor_state', '/cpu_usage',
    '/global_costmap/costmap', '/global_costmap/costmap_updates',
    '/global_costmap/published_footprint',
    '/local_costmap/costmap', '/local_costmap/costmap_updates',
    '/local_costmap/published_footprint',
)


def start_recording(context):
    output = Path(LaunchConfiguration('output').perform(context)).expanduser()
    output.parent.mkdir(parents=True, exist_ok=True)
    return [ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '-o', str(output), '--topics', *TOPICS],
        name='record_navigation', output='screen',
    )]


def generate_launch_description():
    name = datetime.now().strftime('navigation_%Y%m%d_%H%M%S_%f')
    default_output = Path.home() / 'ros2_ws' / 'bags' / name
    return LaunchDescription([
        DeclareLaunchArgument('output', default_value=str(default_output),
                              description='Dossier de sortie du rosbag'),
        OpaqueFunction(function=start_recording),
    ])
