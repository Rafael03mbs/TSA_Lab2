"""Launch file para map_server + AMCL usando config/amcl.yaml (sem iniciar SLAM)."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from trsa_warehouse.navigation_config import config_file, validate_map


def setup(context):
    trsa_lab2_dir = Path(get_package_share_directory('trsa_lab2'))
    nav2_bringup_dir = Path(get_package_share_directory('nav2_bringup'))

    map_arg = LaunchConfiguration('map').perform(context)
    world_arg = LaunchConfiguration('world').perform(context)
    params_arg = LaunchConfiguration('params_file').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')

    validated_map = validate_map(map_arg, world_arg)
    validated_params = config_file(trsa_lab2_dir, params_arg, 'amcl.yaml')
    loc_launch_file = str(nav2_bringup_dir / 'launch' / 'localization_launch.py')

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(loc_launch_file),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'map': validated_map,
                'params_file': validated_params,
                'use_composition': 'False',
                'autostart': autostart,
            }.items(),
        )
    ]


def generate_launch_description():
    defaults = {
        'use_sim_time': 'true',
        'map': '',
        'world': '1',
        'params_file': '',
        'autostart': 'true',
    }
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=setup)]
    )
