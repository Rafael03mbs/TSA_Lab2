"""Bringup integrado: simulacao, EKF opcional (observador ou ativo), SLAM ou AMCL, e Nav2.

Tres modos de odometria suportados:
- odometry_source=wheel, use_ekf=false: baseline wheel-only
- odometry_source=wheel, use_ekf=true: controlo pelas rodas + EKF observador (/odometry/filtered)
- odometry_source=ekf,   use_ekf=true: EKF ativo publica /odom e a TF odom -> base_footprint
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('true', '1', 'yes')


def setup(context):
    trsa_lab2_dir = Path(get_package_share_directory('trsa_lab2'))
    trsa_warehouse_dir = Path(get_package_share_directory('trsa_warehouse'))

    get = lambda k: LaunchConfiguration(k).perform(context)
    mode = get('mode').strip().lower()
    map_arg = get('map')
    use_ekf = _as_bool(get('use_ekf'))
    odometry_source = get('odometry_source').strip().lower()
    navigation = _as_bool(get('navigation'))
    gui = get('gui')
    rviz = get('rviz')
    sensor_profile = get('sensor_profile')
    world = get('world')
    use_sim_time = get('use_sim_time')
    nav_params_file = get('nav_params_file')
    ekf_params_file = get('ekf_params_file')

    if mode not in ('mapping', 'slam', 'localization', 'off'):
        raise ValueError(f"Invalid mode '{mode}': expected mapping, localization, or off")
    if odometry_source not in ('wheel', 'ekf'):
        raise ValueError(f"Invalid odometry_source '{odometry_source}': expected wheel or ekf")
    if odometry_source == 'ekf' and not use_ekf:
        raise ValueError("odometry_source:='ekf' requires use_ekf:='true'")
    if navigation and mode == 'off':
        raise ValueError("navigation:='true' requires mode:='mapping' or mode:='localization'")

    publish_wheel_tf = 'true' if odometry_source == 'wheel' else 'false'
    rviz_config = (
        str(trsa_warehouse_dir / 'config' / 'navigation.rviz')
        if (navigation or mode in ('mapping', 'slam', 'localization'))
        else str(trsa_warehouse_dir / 'config' / 'warehouse.rviz')
    )

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(trsa_warehouse_dir / 'launch' / 'simulation.launch.py')),
            launch_arguments={
                'world': world,
                'gui': gui,
                'rviz': rviz,
                'rviz_config': rviz_config,
                'publish_wheel_tf': publish_wheel_tf,
                'sensor_profile': sensor_profile,
            }.items(),
        )
    ]

    if use_ekf:
        ekf_active = odometry_source == 'ekf'
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(trsa_lab2_dir / 'launch' / 'fusion.launch.py')),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'publish_tf': 'true' if ekf_active else 'false',
                    'output_odom_topic': '/odom' if ekf_active else '/odometry/filtered',
                    'params_file': ekf_params_file,
                }.items(),
            )
        )

    if mode in ('mapping', 'slam'):
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(trsa_lab2_dir / 'launch' / 'mapping.launch.py')),
                launch_arguments={'use_sim_time': use_sim_time}.items(),
            )
        )
    elif mode == 'localization':
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(trsa_lab2_dir / 'launch' / 'localization.launch.py')),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'map': map_arg,
                    'world': world,
                }.items(),
            )
        )

    if navigation:
        gate_cmd = ['ros2', 'run', 'trsa_warehouse', 'nav_check', '--startup']
        if not use_ekf:
            gate_cmd.append('--without-ekf')
        nav_gate = ExecuteProcess(cmd=gate_cmd, output='screen')
        nav_include = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(trsa_lab2_dir / 'launch' / 'navigation.launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'params_file': nav_params_file,
            }.items(),
        )
        actions.append(nav_gate)
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=nav_gate,
                    on_exit=lambda event, _ctx: [nav_include] if event.returncode == 0 else [],
                )
            )
        )

    return actions


def generate_launch_description():
    defaults = {
        'mode': 'mapping',
        'map': '',
        'use_ekf': 'false',
        'odometry_source': 'wheel',
        'navigation': 'true',
        'gui': 'true',
        'rviz': 'true',
        'sensor_profile': 'nominal',
        'world': '1',
        'use_sim_time': 'true',
        'nav_params_file': '',
        'ekf_params_file': '',
    }
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=setup)]
    )
