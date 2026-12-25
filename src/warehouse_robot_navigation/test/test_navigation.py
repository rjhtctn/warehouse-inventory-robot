"""Check the installed navigation entry point, sensor geometry and command contracts."""
import json
import runpy

from ament_index_python.packages import get_package_share_path
from geometry_msgs.msg import PoseWithCovarianceStamped
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest
import yaml

from warehouse_robot_navigation.navigation_readiness import estimate_matches_request
from warehouse_robot_navigation.simulation import DEFAULTS, display_config


SHARE = get_package_share_path('warehouse_robot_navigation')
CONFIG = yaml.safe_load((SHARE / 'config' / 'nav2.yaml').read_text())


def params(name):
    config = CONFIG[name]
    return config.get(name, config)['ros__parameters']


def test_entry_point_and_missing_config():
    launch = runpy.run_path(str(SHARE / 'launch' / 'navigation.launch.py'))
    context = LaunchContext()
    for entity in launch['generate_launch_description']().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    values = context.launch_configurations
    assert all(values[name] == default for name, default in DEFAULTS.items())
    assert values['nav_params_file'] == str(SHARE / 'config' / 'nav2.yaml')
    assert values['autostart'] == 'true'
    assert all(params(name)['use_sim_time'] for name in launch['SERVERS'])
    values['nav_params_file'] = 'missing_nav_params.yaml'
    with pytest.raises(FileNotFoundError):
        launch['launch_navigation'](context)


def test_first_scan_can_precede_initial_pose():
    request = PoseWithCovarianceStamped()
    estimate = PoseWithCovarianceStamped()
    request.header.frame_id = estimate.header.frame_id = 'map'
    request.header.stamp.sec = estimate.header.stamp.sec = 18
    request.header.stamp.nanosec = 208000000
    estimate.header.stamp.nanosec = 200000000
    assert estimate_matches_request(request, estimate)
    estimate.header.stamp.sec -= 1
    assert not estimate_matches_request(request, estimate)
    estimate.header.stamp.sec += 2
    estimate.header.frame_id = 'odom'
    assert not estimate_matches_request(request, estimate)


@pytest.mark.parametrize('name, frame', [('local_costmap', 'odom'), ('global_costmap', 'map')])
def test_obstacle_source(name, frame):
    cost = params(name)
    assert cost['global_frame'] == frame and cost['robot_base_frame'] == 'base_footprint'
    assert cost['rolling_window'] == (frame == 'odom')
    assert cost['resolution'] == 0.04
    assert cost['plugins'][-2:] == ['obstacle_layer', 'inflation_layer']
    layer = cost['obstacle_layer']
    assert layer['footprint_clearing_enabled']
    scan = layer[layer['observation_sources']]
    assert scan['topic'] == '/scan' and scan['data_type'] == 'LaserScan'
    assert scan['marking'] and scan['clearing'] and scan['max_obstacle_height'] > 0.345
    assert 0.1 <= scan['obstacle_min_range'] < scan['obstacle_max_range']
    assert scan['obstacle_max_range'] < scan['raytrace_max_range'] <= 8.0


def test_planner_and_geometry():
    planner = params('planner_server')['GridBased']
    assert planner['plugin'] == 'nav2_navfn_planner::NavfnPlanner'
    assert planner['use_astar'] and not planner['allow_unknown']
    grid = params('global_costmap')
    assert grid['static_layer']['map_subscribe_transient_local'] and grid['track_unknown_space']
    assert 0.3266 < grid['robot_radius'] < grid['inflation_layer']['inflation_radius']
    local = params('local_costmap')
    assert json.loads(local['footprint']) == [
        [0.2075, 0.2], [0.2075, -0.2], [-0.2875, -0.2], [-0.2875, 0.2]]
    assert 0 < local['footprint_padding'] <= 0.03


def test_differential_drive_and_guard_input():
    for name in ['controller_server', 'behavior_server', 'velocity_smoother']:
        assert params(name)['enable_stamped_cmd_vel'] is False
    controller = params('controller_server')
    dwb = controller['FollowPath']
    assert dwb['plugin'] == 'dwb_core::DWBLocalPlanner'
    assert 'ObstacleFootprint' in dwb['critics'] and dwb['publish_local_plan']
    assert dwb['min_vel_y'] == dwb['max_vel_y'] == 0
    assert 0 < dwb['max_vel_x'] <= 0.30 and 0 < dwb['max_vel_theta'] <= 0.80
    assert 0 < dwb['acc_lim_x'] <= 0.50 and 0 < dwb['acc_lim_theta'] <= 1.50
    smoother = params('velocity_smoother')
    assert smoother['max_velocity'] == [dwb['max_vel_x'], 0., dwb['max_vel_theta']]
    assert smoother['max_accel'] == [dwb['acc_lim_x'], 0., dwb['acc_lim_theta']]
    assert smoother['smoothing_frequency'] >= controller['controller_frequency']


def test_rviz_navigation_tools_and_live_paths():
    config = display_config(SHARE / 'rviz' / 'navigation.rviz', DEFAULTS)
    manager = config['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'map'
    assert 'nav2_rviz_plugins/GoalTool' in {item['Class'] for item in manager['Tools']}
    assert 'nav2_rviz_plugins/Navigation 2' in {item['Class'] for item in config['Panels']}
    paths = {item['Topic']['Value'] for item in manager['Displays']
             if item['Enabled'] and item['Class'] == 'rviz_default_plugins/Path'}
    assert paths == {'/plan', '/local_plan'}
