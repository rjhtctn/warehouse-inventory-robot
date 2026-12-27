"""Submit map-frame poses in order. Nav2 owns all planning and motion."""
import argparse
import math
from pathlib import Path
import signal
import sys
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_path
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
import yaml


def parse_pose(value):
    if isinstance(value, str):
        value = value.split(',')
    if isinstance(value, dict):
        value = [value[key] for key in ('x', 'y', 'yaw')]
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f'Expected a name or x,y,yaw in metres and radians: {value}')
    pose = tuple(float(v) for v in value)
    if not all(math.isfinite(v) for v in pose):
        raise ValueError('Non-finite pose')
    return pose


def load_goals(path, sequence, goals):
    config = yaml.safe_load(path.read_text())
    if not isinstance(config, dict) or config.get('frame') != 'map':
        raise ValueError('Expected a map-frame configuration')
    names = config.get('destinations', {})
    items = config['sequences'][sequence] if sequence else goals
    if not isinstance(items, list) or not items:
        raise ValueError('Select a nonempty sequence or provide goals')
    result = []
    for item in items:
        value = names.get(item, item) if isinstance(item, str) else item
        result.append((str(item), parse_pose(value)))
    return result


def make_goal(pose):
    x, y, yaw = pose
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x = x
    goal.pose.pose.position.y = y
    goal.pose.pose.orientation.z = math.sin(yaw / 2)
    goal.pose.pose.orientation.w = math.cos(yaw / 2)
    return goal


class Sequence:
    def __init__(self, node):
        self.node = node
        self.client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        self.interrupted = False
        self.next_report = 0.

    def interrupt(self, signum, frame):
        self.interrupted = True

    def log(self, message):
        stamp = self.node.get_clock().now().nanoseconds * 1e-9
        print(f'{stamp:.3f} {message}', flush=True)

    def feedback(self, msg):
        if time.monotonic() >= self.next_report:
            self.next_report = time.monotonic() + 1.
            data = msg.feedback
            self.log(f'Remaining {data.distance_remaining:.2f} m, '
                     f'recoveries {data.number_of_recoveries}')

    def wait(self, future, seconds):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=seconds)
        if not future.done():
            raise TimeoutError('Action response missing. Check Nav2 and cancel any active goal.')
        return future.result()

    def navigate(self, pose, timeout):
        deadline = time.monotonic() + 20.
        while not self.client.wait_for_server(timeout_sec=0.2):
            if self.interrupted:
                return False
            if time.monotonic() >= deadline:
                raise TimeoutError('NavigateToPose unavailable. Check localization and lifecycle.')
        if self.interrupted:
            return False
        # Resolve acceptance even on Ctrl+C so we can cancel this specific goal.
        handle = self.wait(self.client.send_goal_async(
            make_goal(pose), feedback_callback=self.feedback), 10.)
        if not handle.accepted:
            self.log('REJECTED')
            return False
        self.log('ACCEPTED')
        result = handle.get_result_async()
        deadline = time.monotonic() + timeout
        while not result.done():
            if self.interrupted or time.monotonic() >= deadline:
                reason = 'Interrupted' if self.interrupted else 'Timeout'
                self.log(f'{reason}, canceling current goal')
                self.wait(handle.cancel_goal_async(), 5.)
                response = self.wait(result, 8.)
                self.log(f'Stopped sequence, terminal status {response.status}')
                return False
            rclpy.spin_once(self.node, timeout_sec=0.1)
        response = result.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code:
            self.log(f'FAILED status={response.status} error={response.result.error_code} '
                     f'{response.result.error_msg}')
            return False
        self.log('SUCCEEDED')
        return True

    def run(self, goals, timeout, pause):
        deadline = time.monotonic() + 10.
        while not self.node.get_clock().now().nanoseconds:
            if self.interrupted:
                return False
            if time.monotonic() >= deadline:
                raise TimeoutError('Simulation clock unavailable')
            rclpy.spin_once(self.node, timeout_sec=0.1)
        for index, (name, pose) in enumerate(goals, 1):
            if self.interrupted:
                return False
            self.next_report = 0.
            self.log(f'Goal {index}/{len(goals)} {name} {pose}')
            if not self.navigate(pose, timeout):
                return False
            if index < len(goals):
                until = time.monotonic() + pause
                while time.monotonic() < until and not self.interrupted:
                    rclpy.spin_once(self.node, timeout_sec=0.1)
        self.log('Sequence complete')
        return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    share = get_package_share_path('warehouse_robot_navigation')
    parser.add_argument('--config', type=Path, default=share / 'config' / 'demo_goals.yaml')
    parser.add_argument('--sequence', help='Named sequence from the YAML file')
    parser.add_argument('--timeout', type=float, default=150., help='Wall seconds per goal')
    parser.add_argument('--pause', type=float, default=2., help='Wall seconds between goals')
    parser.add_argument('goals', nargs='*', help='Names or x,y,yaw triples. Use -- before negatives.')
    args = parser.parse_args()
    if bool(args.sequence) == bool(args.goals):
        parser.error('Provide either --sequence NAME or one or more poses')
    if not (0 < args.timeout < math.inf and 0 <= args.pause < math.inf):
        parser.error('Expected a positive timeout and nonnegative pause')
    try:
        goals = load_goals(args.config, args.sequence, args.goals)
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        parser.error(f'Invalid goal configuration: {exc}')
    with rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO):
        node = rclpy.create_node('goal_sequence', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        sequence = Sequence(node)
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, sequence.interrupt)
        try:
            return 0 if sequence.run(goals, args.timeout, args.pause) else 1
        except (TimeoutError, RuntimeError) as exc:
            print(f'Sequence failed: {exc}', file=sys.stderr)
            return 1
        finally:
            node.destroy_node()
