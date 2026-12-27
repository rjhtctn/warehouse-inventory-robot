"""Start the navigation servers only after explicit localization."""
from pathlib import Path

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler, TimerAction,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from nav2_msgs.srv import ManageLifecycleNodes
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions

from warehouse_robot_navigation.localization import localization_arguments, start_localization
from warehouse_robot_navigation.simulation import simulation_arguments, start_simulation


SERVERS = {
    'velocity_smoother': 'nav2_velocity_smoother',
    'planner_server': 'nav2_planner',
    'controller_server': 'nav2_controller',
    'behavior_server': 'nav2_behaviors',
    'bt_navigator': 'nav2_bt_navigator',
}


def stop_navigation(event, context):
    """Deactivate costmaps while Gazebo still supplies their simulation clock."""
    # A private context leaves the launch service in charge of SIGINT.
    ros_context = rclpy.Context()
    with rclpy.init(args=[], context=ros_context, signal_handler_options=SignalHandlerOptions.NO):
        node = rclpy.create_node('navigation_shutdown', context=ros_context, parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        executor = SingleThreadedExecutor(context=ros_context)
        executor.add_node(node)
        try:
            client = node.create_client(
                ManageLifecycleNodes, '/lifecycle_manager_nav2/manage_nodes')
            if client.wait_for_service(timeout_sec=4.0):
                request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN)
                future = client.call_async(request)
                executor.spin_until_future_complete(future, timeout_sec=8.0)
                if future.done() and future.result().success:
                    node.get_logger().info('Navigation stopped before simulation shutdown')
                    return
            node.get_logger().warning('No lifecycle shutdown confirmation. Using launch shutdown.')
        finally:
            executor.shutdown()
            node.destroy_node()


def navigation_nodes(params, autostart):
    # Both Nav2 command sources feed a single rate-limited Motion Guard input.
    remaps = {
        'controller_server': [('cmd_vel', 'cmd_vel_nav')],
        'behavior_server': [('cmd_vel', 'cmd_vel_nav')],
        'velocity_smoother': [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')],
    }
    nodes = [
        Node(package=package, executable=name, name=name, output='screen',
             parameters=[*params, {'use_sim_time': True}], remappings=remaps.get(name, []))
        for name, package in SERVERS.items()
    ]
    manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_nav2', output='screen',
        parameters=[{'use_sim_time': True, 'autostart': autostart, 'node_names': list(SERVERS)}])
    # Allow discovery of the new DDS service endpoints before the first get_state call.
    nodes.append(TimerAction(period=2.0, actions=[manager]))
    return [RegisterEventHandler(OnShutdown(on_shutdown=stop_navigation)), *nodes]


def launch_navigation(context):
    params = Path(LaunchConfiguration('nav_params_file').perform(context)).expanduser().resolve()
    if not params.is_file():
        raise FileNotFoundError(params)
    autostart = LaunchConfiguration('autostart').perform(context) == 'true'
    files = [str(params)]
    if LaunchConfiguration('local_avoidance_demo').perform(context) == 'true':
        share = get_package_share_path('warehouse_robot_navigation')
        files.append(str(share / 'config' / 'local_avoidance.yaml'))
    localization = start_localization(context)
    gate = Node(package='warehouse_robot_navigation', executable='wait_for_localization',
                parameters=[{'use_sim_time': True}], output='screen')

    def ready(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            return [EmitEvent(event=Shutdown(reason='Localization check failed'))]
        return navigation_nodes(files, autostart)

    return [*start_simulation(context, 'navigation.rviz', navigation_clock=True), *localization,
            RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=ready)), gate]


def generate_launch_description():
    share = get_package_share_path('warehouse_robot_navigation')
    return LaunchDescription([
        *simulation_arguments(),
        *localization_arguments(),
        DeclareLaunchArgument('nav_params_file', default_value=str(share / 'config' / 'nav2.yaml'),
                              description='Navigation server and costmap parameters'),
        DeclareLaunchArgument('local_avoidance_demo', default_value='false',
                              choices=['true', 'false'],
                              description='Static global map with local DWB obstacle avoidance'),
        OpaqueFunction(function=launch_navigation),
    ])
