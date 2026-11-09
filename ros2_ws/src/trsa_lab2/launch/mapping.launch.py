"""Launch file para SLAM Toolbox em modo online async usando config/slam.yaml."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def setup(context):
    trsa_lab2_dir = Path(get_package_share_directory('trsa_lab2'))
    slam_toolbox_dir = Path(get_package_share_directory('slam_toolbox'))

    slam_params_file = str(trsa_lab2_dir / 'config' / 'slam.yaml')
    slam_launch_file = str(slam_toolbox_dir / 'launch' / 'online_async_launch.py')

    use_sim_time = LaunchConfiguration('use_sim_time')

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch_file),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'slam_params_file': slam_params_file,
            }.items(),
        )
    ]


def generate_launch_description():
    defaults = {'use_sim_time': 'true'}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
                             + [OpaqueFunction(function=setup)])