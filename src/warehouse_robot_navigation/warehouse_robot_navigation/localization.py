"""Reusable map server, AMCL and lifecycle management for a stationary simulation."""
from pathlib import Path

from ament_index_python.packages import get_package_share_path
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def localization_arguments():
    share = get_package_share_path('warehouse_robot_navigation')
    return [
        DeclareLaunchArgument('map', default_value=str(share / 'maps' / 'warehouse_final.yaml'),
                              description='Saved occupancy map YAML'),
        DeclareLaunchArgument('amcl_params_file', default_value=str(share / 'config' / 'amcl.yaml'),
                              description='Parameters for the amcl node'),
        DeclareLaunchArgument('autostart', default_value='true', choices=['true', 'false'],
                              description='Activate map_server and amcl after sensor readiness'),
    ]


def localization_nodes(map_file, params_file, autostart):
    clock = {'use_sim_time': True}
    return [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[clock, {'yaml_filename': map_file, 'frame_id': 'map'}], output='screen'),
        Node(package='nav2_amcl', executable='amcl', name='amcl',
             parameters=[params_file, clock], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[clock, {'autostart': autostart, 'node_names': ['map_server', 'amcl']}]),
    ]


def start_localization(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    if value('lidar') != 'true':
        raise RuntimeError('AMCL requires lidar:=true')
    files = [Path(value(key)).expanduser().resolve() for key in ('map', 'amcl_params_file')]
    for path in files:
        if not path.is_file():
            raise FileNotFoundError(path)
    autostart = value('autostart') == 'true'
    gate = Node(package='warehouse_robot_navigation', executable='wait_for_scan',
                parameters=[{'use_sim_time': True}], output='screen')

    def after_scan(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            return [EmitEvent(event=Shutdown(reason='Localization sensor readiness failed'))]
        return localization_nodes(str(files[0]), str(files[1]), autostart)

    return [RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=after_scan)), gate]
