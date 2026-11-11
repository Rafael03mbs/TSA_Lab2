# https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/
"""Inclui o navigation_launch.py instalado do nav2_bringup (use_composition:=False) com config/nav2.yaml.

O collision_monitor e o publicador final em /cmd_vel:
controller/behavior -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed -> collision_monitor -> /cmd_vel
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from trsa_warehouse.navigation_config import config_file


def setup(context):
    trsa_lab2_dir = Path(get_package_share_directory('trsa_lab2'))
    nav2_bringup_dir = Path(get_package_share_directory('nav2_bringup'))

    params = config_file(trsa_lab2_dir, LaunchConfiguration('params_file').perform(context), 'nav2.yaml')
    nav_launch_file = str(nav2_bringup_dir / 'launch' / 'navigation_launch.py')

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav_launch_file),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'params_file': params,
                'use_composition': 'False',
                'autostart': LaunchConfiguration('autostart'),
            }.items(),
        )
    ]


def generate_launch_description():
    defaults = {'use_sim_time': 'true', 'params_file': '', 'autostart': 'true'}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
                             + [OpaqueFunction(function=setup)])
