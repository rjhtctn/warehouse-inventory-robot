"""Contract checks for the installed navigation infrastructure."""
from xml.etree import ElementTree

import pytest
import yaml
from ament_index_python.packages import get_package_share_path
from launch import LaunchContext

from warehouse_robot_navigation.simulation import (
    DEFAULTS, DISABLED, display_config, simulation_arguments, simulation_options,
    start_simulation,
)

SHARE = get_package_share_path('warehouse_robot_navigation')


def test_stationary_defaults():
    assert DEFAULTS['world'] == 'warehouse_final'
    assert DEFAULTS['robot_variant'] == 'industrial'
    assert DEFAULTS['quality'] == 'performance'
    assert {name for name, value in DEFAULTS.items() if value == 'true'} == {
        'rviz', 'lidar', 'imu'}
    assert {arg.name for arg in simulation_arguments()} == set(DEFAULTS)


def test_midterm_flags_cannot_leak_into_simulation():
    options = simulation_options({**DEFAULTS, **dict.fromkeys(DISABLED, 'true')})
    for key in ('autonomous', 'inspection', 'patrol', 'reactive', 'obstacles', 'rviz'):
        assert options[key] == 'false'
    assert DEFAULTS['rviz'] == 'true'


def test_no_rviz_only_includes_simulation():
    context = LaunchContext()
    context.launch_configurations.update({**DEFAULTS, 'rviz': 'false'})
    assert len(start_simulation(context)) == 1


@pytest.mark.parametrize('camera', ['true', 'false'])
@pytest.mark.parametrize('lidar', ['true', 'false'])
def test_standard_displays(camera, lidar):
    config = display_config(SHARE / 'rviz' / 'validation.rviz',
                            dict(DEFAULTS, camera=camera, lidar=lidar))
    manager = config['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'odom'
    classes = {display['Class'] for display in manager['Displays']}
    assert all(name.startswith('rviz_default_plugins/') for name in classes)
    assert ('rviz_default_plugins/Image' in classes) == (camera == 'true')
    assert ('rviz_default_plugins/LaserScan' in classes) == (lidar == 'true')
    for name in ('TF', 'RobotModel', 'Odometry'):
        assert 'rviz_default_plugins/' + name in classes


def test_velocity_contract():
    params = yaml.safe_load((SHARE / 'config' / 'velocity.yaml').read_text())
    assert params['/**']['ros__parameters']['use_sim_time'] is True
    assert params['/**']['ros__parameters']['enable_stamped_cmd_vel'] is False
    sim = get_package_share_path('warehouse_robot_sim')
    bridges = yaml.safe_load((sim / 'config' / 'bridge.yaml').read_text())
    command, = [b for b in bridges if b['direction'] == 'ROS_TO_GZ']
    assert command['ros_topic_name'] == '/drive/cmd_vel'
    assert command['ros_type_name'] == 'geometry_msgs/msg/Twist'
    assert command['gz_type_name'] == 'gz.msgs.Twist'


def test_installed_files():
    assert (SHARE / 'launch' / 'validation.launch.py').is_file()
    assert (SHARE / 'maps').is_dir()
    assert ElementTree.parse(SHARE / 'package.xml').findtext('name') == SHARE.name
    for name in ('nav2_bringup', 'navigation2', 'slam_toolbox', 'rqt_tf_tree'):
        assert (get_package_share_path(name) / 'package.xml').is_file()

