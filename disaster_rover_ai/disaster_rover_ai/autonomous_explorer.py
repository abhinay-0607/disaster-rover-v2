#!/usr/bin/env python3

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
import tf2_ros

from disaster_rover_ai.nav_helper import (
    Navigator,
    lookup_robot_pose,
    sector_clearances,
)


class Explorer(Node):

    def __init__(self):
        super().__init__('autonomous_explorer')

        self.state = "EXPLORE"
        self.scan_msg = None
        self.navigator = Navigator(self, inflation_radius=0.45)

        self.active_id = None
        self.rescued_ids = set()
        self.mission_complete_logged = False

        # Ordered clear-corridor routes to each unrescued survivor site
        self.routes = {
            "2": [(14.0, -10.0), (22.0, -18.0)],
            "3": [(-0.5, -15.5), (6.0, -2.0), (6.5, 11.0), (1.0, 22.0)],
            "1": [(-0.5, -15.5), (6.0, -2.0), (6.5, 11.0), (0.0, 24.5), (-21.0, 23.0)],
        }
        self.wp_idx = 0
        self.wp_start_time = time.monotonic()

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(String, '/mission_state', self.state_callback, 10)
        self.create_subscription(String, '/active_victim_id', self.active_id_callback, 10)
        self.create_subscription(Bool, '/ambulance_reached', self.ambulance_callback, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)

        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.explore)

    def active_id_callback(self, msg):
        vid = msg.data.strip()
        if vid in ("1", "2", "3"):
            self.active_id = vid

    def ambulance_callback(self, msg):
        if msg.data and self.active_id is not None:
            self.rescued_ids.add(self.active_id)
            self.active_id = None
            self.wp_idx = 0
            self.wp_start_time = time.monotonic()

    def state_callback(self, msg):
        if msg.data != self.state:
            self.state = msg.data
            if self.state == "EXPLORE":
                self.navigator.reset()
                self.wp_idx = 0
                self.wp_start_time = time.monotonic()

    def scan_callback(self, msg):
        self.scan_msg = msg

    def map_callback(self, msg):
        self.navigator.update_map(msg)

    def _current_route(self):
        for vid in ("2", "3", "1"):
            if vid not in self.rescued_ids:
                return self.routes[vid]
        return None

    def explore(self):
        if self.state != "EXPLORE":
            return

        route = self._current_route()
        if route is None:
            self.publisher_.publish(Twist())
            if not self.mission_complete_logged:
                self.get_logger().info("All 3 survivors rescued! Mission complete.")
                self.mission_complete_logged = True
            return

        pose = lookup_robot_pose(self.tf_buffer, 'map', 'base_link')
        if pose is None:
            front, left, right = sector_clearances(self.scan_msg)
            cmd = Twist()
            if front < 1.1:
                cmd.angular.z = 0.6 if left >= right else -0.6
            else:
                cmd.linear.x = 0.35
            self.publisher_.publish(cmd)
            return

        rx, ry, _ = pose
        if self.wp_idx >= len(route):
            self.wp_idx = 0

        gx, gy = route[self.wp_idx]
        dist = math.hypot(gx - rx, gy - ry)

        if dist < 2.8 or (time.monotonic() - self.wp_start_time) > 60.0:
            self.wp_idx = (self.wp_idx + 1) % len(route)
            self.wp_start_time = time.monotonic()
            self.navigator.reset()
            gx, gy = route[self.wp_idx]
            self.get_logger().info(f"Exploring next corridor waypoint ({gx:.1f}, {gy:.1f})")

        cmd = self.navigator.compute_cmd(pose, (gx, gy), self.scan_msg, use_astar=True)
        self.publisher_.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = Explorer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
