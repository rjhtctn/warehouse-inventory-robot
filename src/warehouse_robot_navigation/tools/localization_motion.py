"""Short odometry-controlled motion for the clear demo lane, without navigation."""
import argparse
import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class DemoMotion:
    """Move straight, inspect both sides, and continue on the initial heading."""

    def __init__(self, node):
        self.node = node
        self.publisher = node.create_publisher(Twist, '/cmd_vel', 1)
        self.last = {}
        self.stamps = {}
        self.clearance = 0.
        node.create_subscription(Odometry, '/odom', self.odometry, qos_profile_sensor_data)
        node.create_subscription(LaserScan, '/scan', self.scan, qos_profile_sensor_data)

    def mark(self, key, message):
        stamp = message.header.stamp
        value = stamp.sec + stamp.nanosec * 1e-9
        if value > self.stamps.get(key, 0.):
            self.stamps[key] = value
            self.last[key] = time.monotonic()

    def odometry(self, msg):
        p = msg.pose.pose
        self.x, self.y = p.position.x, p.position.y
        self.heading = 2 * math.atan2(p.orientation.z, p.orientation.w)
        if msg.header.frame_id == 'odom' and all(map(math.isfinite, (self.x, self.y, self.heading))):
            self.mark('odom', msg)

    def scan(self, msg):
        hits = [r for r in msg.ranges if math.isfinite(r)]
        self.clearance = min(hits, default=0.)
        if msg.header.frame_id == 'lidar_link':
            self.mark('scan', msg)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=max(0., end-time.monotonic()))

    def ready(self):
        if self.node.count_publishers('/cmd_vel') != 1 or not self.publisher.get_subscription_count():
            return False
        return any(sub.node_name == 'motion_guard'
                   for sub in self.node.get_subscriptions_info_by_topic('/cmd_vel'))

    def check(self):
        if not self.ready():
            raise RuntimeError('Check Motion Guard and stop other command sources')
        if any(time.monotonic()-self.last.get(k, 0.) > .65 for k in ('odom', 'scan')):
            raise RuntimeError('Missing or stalled sensor')
        if self.clearance < .46:
            raise RuntimeError('Insufficient clearance')

    def stop(self):
        for _ in range(6):
            if rclpy.ok():
                self.publisher.publish(Twist())
                time.sleep(.05)

    def segment(self, length, turn):
        deadline = time.monotonic() + 23
        x, y = self.x, self.y
        while time.monotonic() < deadline:
            self.check()
            remaining = length - math.hypot(self.x-x, self.y-y)
            error = wrap(self.reference+turn-self.heading)
            if remaining <= .018 and abs(error) < .025:
                self.stop()
                self.spin(.3)
                print('Odom', self.x, self.y, self.heading, flush=True)
                return
            command = Twist()
            if remaining > .018 and abs(error) < .09:
                command.linear.x = min(.23, 1.6*remaining)
            command.angular.z = max(-.50, min(.50, 2.5*error))
            self.publisher.publish(command)
            self.spin(.05)
        raise RuntimeError('Motion timeout')

    def run(self, turn_only=False):
        # DDS discovery can take multiple seconds on WSL. Never drive during discovery.
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            self.spin(.2)
            if self.ready() and len(self.last) == 2:
                self.spin(.35)
                break
        self.check()
        self.reference = self.heading
        try:
            turns = [(0., 1.25), (0., -1.25), (0., 0.)]
            route = turns if turn_only else [(1.45, 0.), *turns, (.85, 0.)]
            for length, turn in route:
                self.segment(length, turn)
        finally:
            self.stop()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--turn-only', action='store_true', help='Look both ways in place')
    args = parser.parse_args()
    with rclpy.init():
        driver = rclpy.create_node('localization_motion', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        DemoMotion(driver).run(args.turn_only)
