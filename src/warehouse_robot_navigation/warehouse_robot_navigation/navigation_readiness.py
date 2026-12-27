"""Wait for a user-initialized AMCL pose and a recent, transformable scan."""
from collections import deque

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


# AMCL stamps its first estimate with a scan that may already be in flight.
MAX_SCAN_AGE_NS = 500_000_000


def estimate_matches_request(request, estimate):
    if request.header.frame_id != 'map' or estimate.header.frame_id != 'map':
        return False
    requested = Time.from_msg(request.header.stamp)
    measured = Time.from_msg(estimate.header.stamp)
    return (requested - measured).nanoseconds <= MAX_SCAN_AGE_NS


def main():
    with rclpy.init():
        node = rclpy.create_node('navigation_readiness')
        buffer = Buffer(node=node)
        listener = TransformListener(buffer, node)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        poses, maps, scans = deque(maxlen=1), deque(maxlen=1), deque(maxlen=8)
        initial = deque(maxlen=1)
        node.create_subscription(PoseWithCovarianceStamped, '/initialpose', initial.append, 5)
        node.create_subscription(OccupancyGrid, '/map', maps.append, latched)
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', poses.append, latched)
        node.create_subscription(LaserScan, '/scan', scans.append, qos_profile_sensor_data)
        node.get_logger().info('Waiting for the map and AMCL. Set 2D Pose Estimate in RViz '
                               'or run set_initial_pose. Verify the scan against the map.')
        try:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.2)
                if not initial or not poses or not maps or not maps[0].data:
                    continue
                if maps[0].header.frame_id != 'map' or not estimate_matches_request(
                        initial[0], poses[0]):
                    continue
                for scan in reversed(scans):
                    stamp = Time.from_msg(scan.header.stamp)
                    age = (node.get_clock().now() - stamp).nanoseconds
                    if scan.ranges and 0 <= age < MAX_SCAN_AGE_NS and buffer.can_transform(
                            'map', scan.header.frame_id, stamp):
                        node.get_logger().info('Map, AMCL and laser TF available. Starting Nav2. '
                                               'Check alignment before sending a goal.')
                        return 0
        except (KeyboardInterrupt, ExternalShutdownException):
            return 1
        finally:
            listener.unregister()
            node.destroy_node()
