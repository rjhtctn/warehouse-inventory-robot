"""Signal readiness only after TF covers a real, stamped laser scan."""
from collections import deque
from time import monotonic

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('mapping_readiness')
    buffer = Buffer(node=node)
    listener = TransformListener(buffer, node)
    # TF may arrive one cycle later than the corresponding scan.
    pending = deque(maxlen=10)
    node.create_subscription(LaserScan, '/scan', pending.append, qos_profile_sensor_data)
    deadline = monotonic() + 60
    try:
        while rclpy.ok() and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            for scan in reversed(pending):
                stamp = Time.from_msg(scan.header.stamp)
                if not scan.ranges or not stamp.nanoseconds:
                    continue
                if buffer.can_transform('odom', scan.header.frame_id, stamp):
                    node.get_logger().info('Laser scan and odom transform ready')
                    return 0
        node.get_logger().error('No laser scan with a matching odom transform in 60 seconds')
        return 1
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()

