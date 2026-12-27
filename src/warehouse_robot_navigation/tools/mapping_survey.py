"""Explicit Stage 4 survey for a fresh default industrial warehouse session."""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


# Waypoints in wheel odometry, relative to the default spawn. Back out of bays
# before turning. This fixed inspection route has no obstacle avoidance.
ROUTE = [
    ('entry', .325, 0), ('storage', .325, 3.70), ('rear', .325, 7.03),
    ('rear_west', -2.225, 7.03), ('central', -2.225, 0),
    ('west', -4.775, 0), ('rear_return', -4.775, 7.03),
    ('west_end', -7.37, 7.03), ('partial', -7.37, 0),
    ('charge_door', -5.6, 0), ('parking', -5.6, -4.4),
    ('charge_lane', -4.66, -4.4), ('charging', -4.66, -6.29),
    ('charge_exit', -4.66, -4.4, True), ('service', -.5, -4.4),
    ('maintenance', -.5, -5.99), ('revisit', -.5, 0, True),
    ('central_east', 2.875, 0), ('rear_east', 2.875, 7.03),
    ('east_turn', 5.425, 7.03), ('east_aisle', 5.425, 0),
    ('east_entry', 8., 0), ('quality_door', 8., 6.35),
    ('quality_control', 12.18, 6.35), ('inner_door', 11.2, 6.35, True),
    ('pack_entry', 11.2, 3), ('packing', 12.18, 3),
    ('pack_exit', 11.2, 3, True), ('east_corridor', 11.2, 0),
    ('dock_east', 11.2, -3.7), ('second_lane', 10.4, -3.7),
    ('second_dock', 10.4, -6.15), ('dock_return', 10.4, -3.7, True),
    ('first_lane', 5.85, -3.7), ('loading', 5.85, -5.43),
    ('first_dock', 5.85, -6.15), ('service_door', 5.85, -4.4, True),
    ('service_return', -.5, -4.4), ('hall', -.5, 0), ('finish', 0, 0),
]


# Short follow-up for the east wall, beginning near the survey finish.
EAST_INSPECTION = [
    ('east_approach', 11.2, 0), ('east_turn', 11.2, -4.02),
    ('east_close', 12.78, -4.02), ('east_profile', 12.78, -3.52),
    ('east_reverse', 12.78, -4.28, True), ('east_exit', 11.2, -4.02),
    ('east_corridor', 11.2, 0), ('return', 0, 0),
]

def timestamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class Survey:
    def __init__(self, node):
        self.node = node
        self.velocity = node.create_publisher(Twist, '/cmd_vel', 1)
        self.received = {}
        self.stamps = {}
        self.pose = None
        self.distance = 0.
        self.nearest = float('inf')
        node.create_subscription(Odometry, '/odom', self.odometry, qos_profile_sensor_data)
        node.create_subscription(LaserScan, '/scan', self.laser, qos_profile_sensor_data)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, '/map', self.grid, qos)

    def mark(self, key, msg):
        stamp = timestamp(msg)
        if stamp > self.stamps.get(key, 0):
            self.received[key] = time.monotonic()
            self.stamps[key] = stamp

    def grid(self, msg):
        if msg.header.frame_id == 'map' and msg.data:
            self.mark('map', msg)

    def odometry(self, msg):
        p = msg.pose.pose
        x, y = p.position.x, p.position.y
        yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
        if msg.header.frame_id != 'odom' or not all(map(math.isfinite, (x, y, yaw))):
            raise RuntimeError('Invalid odometry')
        if self.pose:
            self.distance += math.hypot(x-self.pose[0], y-self.pose[1])
        self.pose = (x, y, yaw)
        self.mark('odom', msg)

    def laser(self, msg):
        hits = [r for r in msg.ranges if math.isfinite(r)]
        if msg.header.frame_id != 'lidar_link' or not hits or min(hits) < .35:
            raise RuntimeError('Unsafe or invalid scan')
        self.nearest = min(self.nearest, min(hits))
        self.mark('scan', msg)

    def check(self):
        if self.node.count_publishers('/cmd_vel') != 1 or not self.velocity.get_subscription_count():
            raise RuntimeError('Check Motion Guard and stop other command sources')
        for key, limit in [('scan', 1.), ('odom', 1.), ('map', 15.)]:
            if time.monotonic() - self.received.get(key, 0) > limit:
                raise RuntimeError('Missing or stale ' + key)

    def command(self, speed=0., turn=0.):
        msg = Twist()
        msg.linear.x, msg.angular.z = speed, turn
        self.velocity.publish(msg)
        end = time.monotonic() + .05
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=max(0., end-time.monotonic()))

    def waypoint(self, name, x, y, reverse=False):
        deadline = time.monotonic() + 120
        while True:
            self.check()
            if time.monotonic() > deadline:
                raise RuntimeError('Timeout reaching ' + name)
            ox, oy, yaw = self.pose
            dx, dy = x-ox, y-oy
            distance = math.hypot(dx, dy)
            if distance < .033:
                break
            angle = math.atan2(dy, dx) - yaw + (math.pi if reverse else 0.)
            error = math.atan2(math.sin(angle), math.cos(angle))
            speed = min(.29, 1.22*distance) if abs(error) < .085 else 0.
            self.command(-speed if reverse else speed, max(-.64, min(.64, 2.1*error)))
        for _ in range(10):
            self.command()
        self.record(name)

    def record(self, name):
        print(name, 'wall', round(time.monotonic()-self.start, 2), 'sim',
              round(self.stamps['odom']-self.initial, 2), 'distance', round(self.distance, 3),
              'pose', *(round(v, 4) for v in self.pose), 'min', round(self.nearest, 3), flush=True)

    def run(self, waypoints):
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.1)
            if len(self.received) == 3 and time.monotonic() > deadline-17:
                break
        self.check()
        if max(map(abs, self.pose)) > .05:
            raise RuntimeError('Start from a fresh simulation')
        self.start = time.monotonic()
        self.initial = self.stamps['odom']
        self.record('start')
        try:
            for waypoint in waypoints:
                self.waypoint(*waypoint)
        finally:
            for _ in range(6):
                if rclpy.ok():
                    self.velocity.publish(Twist())
                    time.sleep(.05)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--short', action='store_true', help='Show the first aisle and rear turn only')
    mode.add_argument('--east', action='store_true',
                        help='Inspect the east loading wall after the main route')
    args = parser.parse_args()
    with rclpy.init():
        survey_node = rclpy.create_node('mapping_survey', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        route = EAST_INSPECTION if args.east else ROUTE
        Survey(survey_node).run(route[:4] if args.short else route)
