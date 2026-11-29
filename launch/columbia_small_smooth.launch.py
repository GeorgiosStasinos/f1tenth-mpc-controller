"""Start the MPC controller for columbia_small_centerline_smooth (simulator must already be running)."""
import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('mpc_controller')
    run_id = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    return LaunchDescription([
        DeclareLaunchArgument(
            'config', default_value=os.path.join(share, 'config', 'columbia_small_smooth.yaml')),
        DeclareLaunchArgument(
            'track_csv', default_value=os.path.expanduser(
                '~/sim_ws/src/f1tenth_gym_ros/maps/columbia_small_centerline_smooth.csv')),
        DeclareLaunchArgument(
            'log_dir', default_value=os.path.expanduser(
                '~/mpc_runs/columbia_small_smooth/' + run_id)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mpc.launch.py')),
            launch_arguments={
                'config': LaunchConfiguration('config'),
                'track_csv': LaunchConfiguration('track_csv'),
                'log_dir': LaunchConfiguration('log_dir'),
            }.items()),
    ])
