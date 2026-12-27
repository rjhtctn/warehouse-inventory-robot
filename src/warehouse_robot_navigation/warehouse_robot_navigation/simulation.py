"""Shared, stationary simulation for validation and future navigation launches."""
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

import yaml
from ament_index_python.packages import get_package_share_path
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULTS = {
    'world': 'warehouse_final',
    'robot_variant': 'industrial',
    'quality': 'performance',
    'x': '-2.8', 'y': '0.0', 'yaw': '0.0',
    'gui': 'false', 'rviz': 'true', 'camera': 'false',
    'lidar': 'true', 'imu': 'true', 'monitors': 'false',
}
CHOICES = {
    'world': ['warehouse_final', 'warehouse_stage2a', 'warehouse', 'test'],
    'robot_variant': ['industrial', 'legacy', 'auto'],
    'quality': ['performance', 'studio'],
}
# Keep the midterm mission flags private even when a parent launch sets them.
DISABLED = ('autonomous', 'patrol', 'inspection', 'reactive', 'obstacles', 'rviz')


def simulation_arguments():
    arguments = []
    for name, default in DEFAULTS.items():
        choices = ['true', 'false'] if default in ('true', 'false') else CHOICES.get(name)
        arguments.append(DeclareLaunchArgument(name, default_value=default, choices=choices))
    return arguments


def simulation_options(settings):
    return {**settings, **dict.fromkeys(DISABLED, 'false')}


def display_config(path, settings):
    """Preserve one RViz source and omit displays for disabled sensors."""
    config = yaml.safe_load(path.read_text())
    sensors = {'rviz_default_plugins/Image': 'camera', 'rviz_default_plugins/LaserScan': 'lidar'}
    manager = config['Visualization Manager']
    manager['Displays'] = [
        display for display in manager['Displays']
        if display['Class'] not in sensors or settings[sensors[display['Class']]] == 'true'
    ]
    return config


def start_simulation(context, rviz_file='validation.rviz', *, navigation_clock=False):
    settings = {key: LaunchConfiguration(key).perform(context) for key in DEFAULTS}
    source = get_package_share_path('warehouse_robot_sim') / 'launch' / 'simulation.launch.py'
    settings['navigation_clock'] = 'true' if navigation_clock else 'false'
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(source)),
        launch_arguments=simulation_options(settings).items(),
    )
    actions = [GroupAction(actions=[simulation])]
    if settings['rviz'] == 'true':
        share = get_package_share_path('warehouse_robot_navigation')
        config = display_config(share / 'rviz' / rviz_file, settings)
        with NamedTemporaryFile(mode='w', suffix='.rviz', delete=False) as stream:
            yaml.safe_dump(config, stream, sort_keys=False)
        path = Path(stream.name)

        def cleanup(context):
            path.unlink(missing_ok=True)

        actions.extend([
            RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
            Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                 arguments=['-d', str(path)], parameters=[{'use_sim_time': True}],
                 additional_env={'LP_NUM_THREADS': os.getenv('LP_NUM_THREADS', '1'),
                                 'QT_QPA_PLATFORM': 'xcb'}),
        ])
    return actions


def simulation_actions():
    return [*simulation_arguments(), OpaqueFunction(function=start_simulation)]

