"""Only navigation should opt into the lower-traffic Gazebo clock."""
import runpy

from ament_index_python.packages import get_package_share_path
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
import pytest


@pytest.mark.parametrize('mode, expected', [
    ('mapping', 'false'), ('localization', 'false'), ('navigation', 'true'),
])
def test_simulation_clock_scope(mode, expected):
    share = get_package_share_path('warehouse_robot_navigation')
    launch = runpy.run_path(str(share / 'launch' / f'{mode}.launch.py'))
    context = LaunchContext()
    for action in launch['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations['rviz'] = 'false'
    group = launch[f'launch_{mode}'](context)[0]
    simulation, = [action for action in group.get_sub_entities()
                   if isinstance(action, IncludeLaunchDescription)]
    assert dict(simulation.launch_arguments)['navigation_clock'] == expected

