import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
import tf2_ros

from disaster_rover_ai.nav_helper import Navigator, lookup_robot_pose


class VictimApproach(Node):

    def __init__(self):
        super().__init__('victim_approach')

        self.state = ""
        self.victim_detected = False
        self.has_pose = False
        self.victim_x = 0.0
        self.victim_y = 0.0
        self.reached_sent = False

        self.scan_msg = None
        self.navigator = Navigator(self, inflation_radius=0.45)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(String, '/mission_state', self.state_callback, 10)
        self.create_subscription(Bool, '/victim_detected', self.victim_detected_callback, 10)
        self.create_subscription(PoseStamped, '/victim_pose', self.pose_callback, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.victim_reached_pub = self.create_publisher(Bool, '/victim_reached', 10)

        self.timer = self.create_timer(0.1, self.control_loop)

    def state_callback(self, msg):
        if msg.data != self.state:
            self.state = msg.data
            if self.state != "APPROACH_VICTIM":
                self.reached_sent = False
                self.navigator.reset()

    def victim_detected_callback(self, msg):
        self.victim_detected = msg.data

    def pose_callback(self, msg):
        self.victim_x = msg.pose.position.x
        self.victim_y = msg.pose.position.y
        self.has_pose = True

    def scan_callback(self, msg):
        self.scan_msg = msg

    def map_callback(self, msg):
        self.navigator.update_map(msg)

    def control_loop(self):
        if self.state != "APPROACH_VICTIM" or self.reached_sent:
            return
        if not self.has_pose:
            return

        pose = lookup_robot_pose(self.tf_buffer, 'map', 'base_link')
        if pose is None:
            return

        robot_x, robot_y, _ = pose
        distance = math.hypot(self.victim_x - robot_x, self.victim_y - robot_y)

        if distance < 1.35:
            self.cmd_pub.publish(Twist())
            reached = Bool()
            reached.data = True
            self.victim_reached_pub.publish(reached)
            self.reached_sent = True
            self.get_logger().info(f"Victim reached at distance {distance:.2f}m")
            return

        cmd = self.navigator.compute_cmd(
            pose, (self.victim_x, self.victim_y), self.scan_msg, use_astar=True
        )
        self.cmd_pub.publish(cmd)

        self.get_logger().info(
            f"Approaching victim ({self.victim_x:.2f}, {self.victim_y:.2f}) "
            f"from ({robot_x:.2f}, {robot_y:.2f}) dist={distance:.2f}m",
            throttle_duration_sec=2.0
        )


def main(args=None):
    rclpy.init(args=args)
    node = VictimApproach()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
