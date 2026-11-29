"""Start the controller with the uploaded defaults and optional path overrides."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('mpc_controller')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'default.yaml')),
        DeclareLaunchArgument('track_csv', default_value=os.path.expanduser(
            '~/sim_ws/src/f1tenth_gym_ros/maps/Budapest_centerline.csv')),
        DeclareLaunchArgument('log_dir', default_value=os.path.expanduser(
            '~/sim_ws/src/mpc_controller/logs')),
        Node(package='mpc_controller', executable='mpc_controller',
             name='mpc_controller', output='screen',
             parameters=[LaunchConfiguration('config'), {
                 'track_csv': LaunchConfiguration('track_csv'),
                 'log_dir': LaunchConfiguration('log_dir'),
             }], remappings=[('odom', '/ego_racecar/odom'), ('drive', '/drive')]),
    ])
