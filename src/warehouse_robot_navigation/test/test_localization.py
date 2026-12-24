"""Contracts for the installed localization entry point and saved map."""
import math
import runpy

from ament_index_python.packages import get_package_share_path
from launch import LaunchContext
import pytest
from rclpy.time import Time
import yaml

from warehouse_robot_navigation.initial_pose import make_pose
from warehouse_robot_navigation.localization import localization_arguments, start_localization
from warehouse_robot_navigation.simulation import DEFAULTS, display_config


SHARE = get_package_share_path('warehouse_robot_navigation')


def test_launch_and_shared_defaults():
    launch = runpy.run_path(str(SHARE / 'launch' / 'localization.launch.py'))
    context = LaunchContext()
    context.launch_configurations.update({**DEFAULTS, 'rviz': 'false'})
    for arg in localization_arguments():
        arg.execute(context)
    assert context.launch_configurations['map'] == str(SHARE / 'maps' / 'warehouse_final.yaml')
    assert context.launch_configurations['autostart'] == 'true'
    assert len(launch['launch_localization'](context)) == 3
    assert context.launch_configurations['x'] == '-2.8'


def test_localization_needs_lidar_and_existing_map():
    context = LaunchContext()
    context.launch_configurations.update({**DEFAULTS, 'lidar': 'false'})
    with pytest.raises(RuntimeError, match='lidar'):
        start_localization(context)
    context.launch_configurations.update(lidar='true', map='missing_map.yaml',
                                         amcl_params_file='amcl.yaml')
    with pytest.raises(FileNotFoundError):
        start_localization(context)


def test_amcl_parameters():
    params = yaml.safe_load((SHARE / 'config' / 'amcl.yaml').read_text())['amcl']['ros__parameters']
    assert params['use_sim_time'] and params['tf_broadcast']
    assert not params['set_initial_pose'] and params['always_reset_initial_pose']
    assert [params[key + '_frame_id'] for key in ('global', 'odom', 'base')] == [
        'map', 'odom', 'base_footprint']
    assert params['scan_topic'] == '/scan' and params['laser_model_type'] == 'likelihood_field'
    assert (params['laser_min_range'], params['laser_max_range']) == (.1, 8.)
    assert params['robot_model_type'] == 'nav2_amcl::DifferentialMotionModel'
    assert all(params['alpha' + str(i)] > 0 for i in range(1, 5))
    assert 0 < params['min_particles'] <= params['max_particles']


def test_pose_stamp_quaternion_and_covariance():
    stamp = Time(seconds=13).to_msg()
    msg = make_pose(stamp, -4.90, -4.13, 1.88, .5, math.radians(15))
    assert msg.header.frame_id == 'map' and msg.header.stamp == stamp
    assert msg.pose.pose.position.x == -4.9 and msg.pose.pose.position.y == -4.13
    q = msg.pose.pose.orientation
    assert math.hypot(q.z, q.w) == pytest.approx(1.)
    assert 2 * math.atan2(q.z, q.w) == pytest.approx(1.88)
    assert msg.pose.covariance[0] == msg.pose.covariance[7] == .25
    assert msg.pose.covariance[35] == pytest.approx(.06853892)


@pytest.mark.parametrize('yaw,std', [(math.nan, .5), (0., 0.), (0., -1.), (0., math.inf)])
def test_invalid_initial_estimate(yaw, std):
    with pytest.raises(ValueError):
        make_pose(Time(seconds=10).to_msg(), 0., 0., yaw, std, .2)


def test_localization_rviz():
    view = display_config(SHARE / 'rviz' / 'localization.rviz', DEFAULTS)['Visualization Manager']
    assert view['Global Options']['Fixed Frame'] == 'map'
    displays = {d['Class']: d for d in view['Displays'] if d['Enabled']}
    assert displays['nav2_rviz_plugins/ParticleCloud']['Topic']['Value'] == '/particle_cloud'
    assert displays['rviz_default_plugins/PoseWithCovariance']['Topic']['Value'] == '/amcl_pose'
    assert displays['rviz_default_plugins/Map']['Topic']['Durability Policy'] == 'Transient Local'
    assert any(t['Class'].endswith('/SetInitialPose') and t['Topic']['Value'] == '/initialpose'
               for t in view['Tools'])


def test_demo_pose_is_free():
    meta = yaml.safe_load((SHARE / 'maps' / 'warehouse_final.yaml').read_text())
    with (SHARE / 'maps' / meta['image']).open('rb') as stream:
        assert stream.readline().strip() == b'P5'
        width, height = map(int, stream.readline().split())
        assert (width, height) == (554, 406)
        assert stream.readline().strip() == b'255'
        cells = stream.read()
    for x, y in [(-4.90, -4.13), (-5.50, -4.42), (-2.18, 1.56)]:
        col = math.floor((x - meta['origin'][0]) / meta['resolution'])
        row = math.floor((y - meta['origin'][1]) / meta['resolution'])
        assert cells[(height - 1 - row) * width + col] == 254
