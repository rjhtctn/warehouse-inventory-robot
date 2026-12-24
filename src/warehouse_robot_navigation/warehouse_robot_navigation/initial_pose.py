"""Send one timestamped map-frame pose after lifecycle activation."""
import argparse
import math
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
import rclpy
from rclpy.parameter import Parameter


def make_pose(stamp, x, y, yaw, std_xy, std_yaw):
    if not all(map(math.isfinite, (x, y, yaw, std_xy, std_yaw))) or min(std_xy, std_yaw) <= 0:
        raise ValueError('Provide finite coordinates and positive standard deviations')
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = stamp
    pose = msg.pose.pose
    pose.position.x, pose.position.y = float(x), float(y)
    pose.orientation.z = math.sin(yaw / 2)
    pose.orientation.w = math.cos(yaw / 2)
    msg.pose.covariance[0] = msg.pose.covariance[7] = std_xy ** 2
    msg.pose.covariance[35] = std_yaw ** 2
    return msg


def send_pose(node, args):
    publisher = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
    client = node.create_client(GetState, '/amcl/get_state')
    # A one-shot volatile message must reach both AMCL and the optional Nav2 gate.
    discovery = time.monotonic() + 1.
    deadline = time.monotonic() + 45
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if not client.service_is_ready() or time.monotonic() < discovery:
            continue
        required = {'amcl'}
        if 'navigation_readiness' in node.get_node_names():
            required.add('navigation_readiness')
        listeners = node.get_subscriptions_info_by_topic('/initialpose')
        if not required.issubset({item.node_name for item in listeners}):
            continue
        if publisher.get_subscription_count() < len(required):
            continue
        future = client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=1.)
        if not future.done() or future.result().current_state.id != State.PRIMARY_STATE_ACTIVE:
            time.sleep(.2)
            continue
        now = node.get_clock().now()
        if now.nanoseconds > 0:
            msg = make_pose(now.to_msg(), args.x, args.y, args.yaw, args.std_xy, args.std_yaw)
            publisher.publish(msg)
            publisher.wait_for_all_acked(rclpy.duration.Duration(seconds=1))
            node.get_logger().info(f'Sent map pose at {now.nanoseconds * 1e-9:.3f} s')
            # Keep the volatile publisher alive during DDS discovery and report a missing gate.
            if 'navigation_readiness' in required:
                until = time.monotonic() + 5.
                while time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=.1)
                    if 'navigation_readiness' not in node.get_node_names():
                        return
                node.get_logger().warning('Still waiting for localization. Check /map, /scan and '
                                          'TF before repeating the estimate while stationary.')
            return
    raise RuntimeError('AMCL must be active with /clock and an /initialpose subscription')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('x', 'y', 'yaw'):
        parser.add_argument(name, type=float, help='Map coordinate in metres or yaw in radians')
    parser.add_argument('--std-xy', type=float, default=0.5, help='Position uncertainty in metres')
    parser.add_argument('--std-yaw', type=float, default=math.radians(15), help='Yaw uncertainty in radians')
    args = parser.parse_args()
    with rclpy.init(args=[]):
        node = rclpy.create_node('initial_pose_sender', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        try:
            send_pose(node, args)
        finally:
            node.destroy_node()
