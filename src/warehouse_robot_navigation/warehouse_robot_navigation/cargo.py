"""Place or remove the demonstration cargo using Gazebo's UserCommands services."""
import argparse
import json
import math
import subprocess
import sys

from ament_index_python.packages import get_package_share_path


MODEL = 'temporary_warehouse_cargo'


def spawn_request(path, x, y, yaw):
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        raise ValueError('Expected finite world coordinates and yaw')
    return (f'sdf_filename: {json.dumps(str(path))} name: "{MODEL}" allow_renaming: false '
            f'pose {{ position {{ x: {x} y: {y} z: 0 }} '
            f'orientation {{ z: {math.sin(yaw/2)} w: {math.cos(yaw/2)} }} }}')


def call_service(service, message_type, request):
    command = ['gz', 'service', '-s', '/world/warehouse/' + service,
               '--reqtype', 'gz.msgs.' + message_type, '--reptype', 'gz.msgs.Boolean',
               '--timeout', '5000', '--req', request]
    result = subprocess.run(command, capture_output=True, text=True, timeout=9)
    if result.returncode or 'data: true' not in result.stdout:
        raise RuntimeError(f'{service} failed: {result.stderr or result.stdout}')


def wait_for_plan():
    """Arm once in a fresh session and wait for a new, nonempty global plan."""
    import time

    from nav_msgs.msg import Path
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data

    with rclpy.init(args=[]):
        node = rclpy.create_node('cargo_trigger', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        plans = []
        announced = False
        node.create_subscription(Path, '/plan', plans.append, qos_profile_sensor_data)
        deadline = time.monotonic() + 90.
        try:
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.2)
                if plans and plans[-1].poses and plans[-1].header.frame_id == 'map':
                    return
                if not announced and node.count_publishers('/plan'):
                    print('Armed. Send the corridor goal now.', flush=True)
                    announced = True
            raise TimeoutError('No map-frame plan received in 90 seconds')
        finally:
            node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='operation', required=True)
    spawn = commands.add_parser('spawn', help='Use a verified clear site in Gazebo world coordinates')
    spawn.add_argument('--x', type=float, required=True)
    spawn.add_argument('--y', type=float, required=True)
    spawn.add_argument('--yaw', type=float, default=0.)
    spawn.add_argument('--after-plan', action='store_true',
                       help='Wait for the next /plan before creating the cargo')
    commands.add_parser('remove')
    args = parser.parse_args()
    try:
        if args.operation == 'spawn':
            path = get_package_share_path('warehouse_robot_sim') / 'models' / 'demo_cargo' / 'model.sdf'
            request = spawn_request(path.resolve(strict=True), args.x, args.y, args.yaw)
            if args.after_plan:
                wait_for_plan()
            call_service('create', 'EntityFactory', request)
        else:
            call_service('remove', 'Entity', f'name: "{MODEL}" type: MODEL')
    except (ValueError, RuntimeError, OSError, subprocess.TimeoutExpired) as exc:
        print(exc, file=sys.stderr)
        return 1
    print(f'Gazebo accepted {args.operation} for {MODEL}')
    return 0
