"""Launch stationary simulation and start async SLAM after TF is available."""
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler, EmitEvent,
)
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.ros_adapters import get_ros_node
from rclpy.parameter import Parameter

from warehouse_robot_navigation.simulation import simulation_arguments, start_simulation


def launch_mapping(context):
    if LaunchConfiguration('lidar').perform(context) != 'true':
        raise RuntimeError('Mapping requires lidar:=true')
    gate = Node(package='warehouse_robot_navigation', executable='wait_for_scan',
                parameters=[{'use_sim_time': True}], output='screen')
    source = get_package_share_path('slam_toolbox') / 'launch' / 'online_async_launch.py'

    def after_scan(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            return [EmitEvent(event=Shutdown(reason='Mapping sensor readiness failed'))]
        # SLAM lifecycle events use the launch adapter's own ROS node.
        get_ros_node(context).set_parameters([Parameter('use_sim_time', value=True)])
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(source)),
            launch_arguments={
                'use_sim_time': 'true', 'autostart': 'true',
                'use_lifecycle_manager': 'false',
                'slam_params_file': LaunchConfiguration('slam_params_file'),
            }.items(),
        )]

    return [
        *start_simulation(context, 'mapping.rviz'),
        RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=after_scan)),
        gate,
    ]


def generate_launch_description():
    share = get_package_share_path('warehouse_robot_navigation')
    return LaunchDescription([
        *simulation_arguments(),
        DeclareLaunchArgument('slam_params_file', default_value=str(share / 'config' / 'slam.yaml')),
        OpaqueFunction(function=launch_mapping),
    ])

