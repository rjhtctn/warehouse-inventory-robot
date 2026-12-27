"""Contracts for ordered navigation and temporary cargo management."""
from pathlib import Path
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_path
import pytest

from warehouse_robot_navigation.cargo import MODEL, spawn_request
from warehouse_robot_navigation.goal_sequence import Sequence, load_goals, make_goal, parse_pose


CONFIG = get_package_share_path('warehouse_robot_navigation') / 'config' / 'demo_goals.yaml'


def test_demo_goals():
    tour = load_goals(CONFIG, 'warehouse_tour', [])
    assert [name for name, pose in tour] == ['storage', 'maintenance', 'charging']
    assert len({pose[:2] for name, pose in tour}) == 3
    assert tour[0][1][2] < 0 < tour[1][1][2]


def test_mixed_goals():
    goals = load_goals(CONFIG, None, ['storage', '-1,2,0'])
    assert len(goals) == 2
    target = make_goal(goals[1][1]).pose
    assert target.header.frame_id == 'map'
    assert (target.pose.position.x, target.pose.position.y) == (-1., 2.)
    assert target.pose.orientation.w == 1.


@pytest.mark.parametrize('item', ['1,2', '1,2,nan', 'inf,1,2', [0, 0, 1, 2], 'unknown'])
def test_invalid_pose(item):
    with pytest.raises(ValueError):
        parse_pose(item)


def test_validate_all_before_moving(tmp_path):
    path = tmp_path / 'invalid.yaml'
    path.write_text('frame: odom')
    with pytest.raises(ValueError):
        load_goals(path, None, ['0,0,0'])
    with pytest.raises(ValueError):
        load_goals(CONFIG, None, ['maintenance', 'unknown'])
    with pytest.raises(KeyError):
        load_goals(CONFIG, 'missing', [])


def test_failure_stops_dispatch():
    class Clock:
        def now(self):
            return self

        nanoseconds = 1

    class Stub(Sequence):
        def __init__(self):
            self.node = self
            self.interrupted = False
            self.calls = []

        def get_clock(self):
            return Clock()

        def navigate(self, pose, timeout):
            self.calls.append(pose)
            return len(self.calls) == 1

    manager = Stub()
    poses = load_goals(CONFIG, 'warehouse_tour', [])
    assert not manager.run(poses, 30, 0)
    assert manager.calls == [pose for _, pose in poses[:2]]
    manager.interrupted = True
    assert not manager.run(poses, 30, 0)
    assert len(manager.calls) == 2


def test_temporary_collision():
    share = get_package_share_path('warehouse_robot_sim')
    model = ElementTree.parse(share / 'models' / 'demo_cargo' / 'model.sdf').find('model')
    assert model.get('name') == MODEL
    assert model.findtext('static') == 'true'
    size = model.findtext('link/collision/geometry/box/size')
    assert [float(x) for x in size.split()] == [.56, .56, .65]
    assert MODEL not in (share / 'worlds' / 'warehouse_final.sdf').read_text()
    request = spawn_request(Path('a b/model.sdf'), 1., -2., 0.)
    assert 'allow_renaming: false' in request and 'x: 1.0 y: -2.0' in request
    assert 'orientation { z: 0.0 w: 1.0 }' in request
    with pytest.raises(ValueError):
        spawn_request(Path('test.sdf'), float('nan'), 0., 0.)


def test_experiment_overrides_only_local_avoidance():
    import yaml

    share = get_package_share_path('warehouse_robot_navigation')
    overlay = yaml.safe_load((share / 'config' / 'local_avoidance.yaml').read_text())
    static = overlay['global_costmap']['global_costmap']['ros__parameters']
    assert static['plugins'] == ['static_layer', 'inflation_layer']
    assert set(overlay) == {'controller_server', 'local_costmap', 'global_costmap'}
    controller = overlay['controller_server']['ros__parameters']['FollowPath']
    assert 'ObstacleFootprint' in controller['critics']
    assert 'plugin' not in controller
    assert 'max_vel_x' not in controller


@pytest.mark.parametrize('accepted, status, error, succeeds', [
    (False, 0, 0, False),
    (True, 5, 0, False),
    (True, 6, 103, False),
    (True, 4, 0, True),
])
def test_terminal_status(accepted, status, error, succeeds):
    from types import SimpleNamespace
    from unittest.mock import Mock

    manager = Sequence.__new__(Sequence)
    manager.client = Mock()
    manager.interrupted = False
    manager.log = Mock()
    handle = Mock(accepted=accepted)
    handle.get_result_async.return_value.done.return_value = True
    handle.get_result_async.return_value.result.return_value = SimpleNamespace(
        status=status, result=SimpleNamespace(error_code=error, error_msg=''))
    manager.wait = Mock(return_value=handle)
    assert manager.navigate((1., 2., 0.), 5.) is succeeds
    assert handle.get_result_async.called == accepted

