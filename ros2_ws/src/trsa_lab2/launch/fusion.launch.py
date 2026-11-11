# https://docs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/odom/setup_robot_localization/
"""Inicia o ekf_node do robot_localization como ekf_filter_node usando config/ekf.yaml.

Suporta os argumentos `publish_tf` (default false) e `output_odom_topic`
(default /odometry/filtered) para operar quer como EKF observador quer como
fonte ativa de odometria local (/odom + TF odom -> base_footprint).
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from trsa_warehouse.navigation_config import config_file


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('true', '1', 'yes')


def setup(context):
    trsa_lab2_dir = Path(get_package_share_directory('trsa_lab2'))
    params_arg = LaunchConfiguration('params_file').perform(context)
    params = config_file(trsa_lab2_dir, params_arg, 'ekf.yaml')

    use_sim_time = _as_bool(LaunchConfiguration('use_sim_time').perform(context))
    publish_tf = _as_bool(LaunchConfiguration('publish_tf').perform(context))
    output_odom_topic = LaunchConfiguration('output_odom_topic').perform(context)

    return [
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[
                params,
                {
                    'use_sim_time': use_sim_time,
                    'publish_tf': publish_tf,
                },
            ],
            remappings=[('odometry/filtered', output_odom_topic)],
        )
    ]


def generate_launch_description():
    defaults = {
        'use_sim_time': 'true',
        'publish_tf': 'false',
        'output_odom_topic': '/odometry/filtered',
        'params_file': '',
    }
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=setup)]
    )
