"""Check stationary mapping, sensor contracts, and installed map data."""
import runpy

from types import SimpleNamespace

from ament_index_python.packages import get_package_share_path
from launch import LaunchContext
import pytest
import yaml

from warehouse_robot_navigation.simulation import DEFAULTS, display_config


SHARE = get_package_share_path('warehouse_robot_navigation')


def test_mapping_startup():
    launch = runpy.run_path(str(SHARE / 'launch' / 'mapping.launch.py'))
    arguments = launch['generate_launch_description']().entities
    assert 'slam_params_file' in {getattr(item, 'name', '') for item in arguments}
    context = LaunchContext()
    context.launch_configurations.update({**DEFAULTS, 'lidar': 'false'})
    with pytest.raises(RuntimeError, match='lidar'):
        launch['launch_mapping'](context)


def test_mapping_frames():
    config = yaml.safe_load((SHARE / 'config' / 'slam.yaml').read_text())
    params = config['slam_toolbox']['ros__parameters']
    assert params['mode'] == 'mapping' and params['use_sim_time']
    assert [params[name + '_frame'] for name in ('map', 'odom', 'base')] == [
        'map', 'odom', 'base_footprint']
    assert params['scan_topic'] == '/scan'
    assert .1 <= params['min_laser_range'] < .11
    assert params['max_laser_range'] == 8.
    assert params['do_loop_closing'] and params['use_scan_matching']


def test_mapping_displays():
    config = display_config(SHARE / 'rviz' / 'mapping.rviz', DEFAULTS)
    manager = config['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'map'
    displays = {d['Class'].split('/')[-1]: d for d in manager['Displays'] if d['Enabled']}
    assert set(displays) == {'Map', 'TF', 'RobotModel', 'Odometry', 'LaserScan'}
    topic = displays['Map']['Topic']
    assert topic['Value'] == '/map' and topic['Durability Policy'] == 'Transient Local'
    assert displays['LaserScan']['Topic']['Reliability Policy'] == 'Best Effort'


def test_saved_map_and_references():
    folder = SHARE / 'maps'
    meta = yaml.safe_load((folder / 'warehouse_final.yaml').read_text())
    assert meta['image'] == 'warehouse_final.pgm'
    assert meta['resolution'] == .04 and meta['mode'] == 'trinary'
    assert meta['free_thresh'] == .196 and meta['occupied_thresh'] == .65
    ox, oy, angle = meta['origin']
    assert angle == 0 and meta['negate'] == 0
    with (folder / meta['image']).open('rb') as stream:
        assert stream.readline().strip() == b'P5'
        line = stream.readline()
        while line.startswith(b'#'):
            line = stream.readline()
        width, height = map(int, line.split())
        assert int(stream.readline()) == 255
        pixels = stream.read()
    assert len(pixels) == width * height and set(pixels) == {0, 205, 254}
    refs = yaml.safe_load((SHARE / 'config' / 'warehouse_final_references.yaml').read_text())
    assert refs['frame'] == 'map' and len(refs['destinations']) == 6
    for pose in refs['destinations'].values():
        x = int((pose['x'] - ox) // meta['resolution'])
        y = int((pose['y'] - oy) // meta['resolution'])
        assert 0 <= x < width and 0 <= y < height
        assert pixels[(height - y - 1) * width + x] == 254


def test_shutdown_is_not_repeated():
    sim = get_package_share_path('warehouse_robot_sim')
    launch = runpy.run_path(str(sim / 'launch' / 'simulation.launch.py'))
    handler = launch['shutdown_on_exit']('Test exit')
    context = LaunchContext()
    assert len(handler(None, context)) == 1
    context = SimpleNamespace(is_shutdown=True)
    assert handler(None, context) == []
