import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float64, String
import tf2_ros

from disaster_rover_ai.nav_helper import Navigator, lookup_robot_pose


class AmbulanceReacher(Node):

    def __init__(self):
        super().__init__('ambulance_reacher')

        self.state = ""
        # Safe dropoff point directly in front of triage_ambulance (-5, -25) inside barrier opening
        self.ambulance_x = -5.0
        self.ambulance_y = -21.5
        self.mission_done = False
        self.dropping = False
        self.drop_start_ns = None

        self.scan_msg = None
        self.navigator = Navigator(self, inflation_radius=0.45)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(String, '/mission_state', self.state_callback, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.ambulance_reached_pub = self.create_publisher(Bool, '/ambulance_reached', 10)
        self.backpack_attached_pub = self.create_publisher(Bool, '/backpack_attached', 10)
        self.shoulder_pub = self.create_publisher(Float64, '/shoulder_joint/cmd_pos', 10)
        self.elbow_pub = self.create_publisher(Float64, '/elbow_joint/cmd_pos', 10)
        self.wrist_pub = self.create_publisher(Float64, '/wrist_joint/cmd_pos', 10)
        self.left_finger_pub = self.create_publisher(Float64, '/left_finger_joint/cmd_pos', 10)
        self.right_finger_pub = self.create_publisher(Float64, '/right_finger_joint/cmd_pos', 10)

        self.timer = self.create_timer(0.1, self.control_loop)

    def state_callback(self, msg):
        if msg.data != self.state:
            self.state = msg.data
            if self.state != "GO_TO_AMBULANCE":
                self.mission_done = False
                self.dropping = False
                self.drop_start_ns = None
                self.navigator.reset()

    def scan_callback(self, msg):
        self.scan_msg = msg

    def map_callback(self, msg):
        self.navigator.update_map(msg)

    def _publish_arm(self, shoulder, elbow, wrist, finger=0.0):
        for pub, val in (
            (self.shoulder_pub, shoulder),
            (self.elbow_pub, elbow),
            (self.wrist_pub, wrist),
            (self.left_finger_pub, finger),
            (self.right_finger_pub, finger),
        ):
            msg = Float64()
            msg.data = float(val)
            pub.publish(msg)

    def control_loop(self):
        if self.state != "GO_TO_AMBULANCE" or self.mission_done:
            return

        now_ns = self.get_clock().now().nanoseconds

        if self.dropping:
            self.cmd_pub.publish(Twist())
            elapsed = (now_ns - self.drop_start_ns) / 1e9
            if elapsed < 1.8:
                self._publish_arm(1.15, 0.55, -0.20, finger=0.04)
                return
            if elapsed < 2.4:
                attached = Bool()
                attached.data = False
                self.backpack_attached_pub.publish(attached)
                self._publish_arm(0.0, 0.0, 0.0, finger=0.0)
                return

            reached = Bool()
            reached.data = True
            self.ambulance_reached_pub.publish(reached)
            self.get_logger().info("Backpack delivered to ambulance!")
            self.mission_done = True
            self.dropping = False
            return

        pose = lookup_robot_pose(self.tf_buffer, 'map', 'base_link')
        if pose is None:
            return

        robot_x, robot_y, _ = pose
        distance = math.hypot(self.ambulance_x - robot_x, self.ambulance_y - robot_y)

        if distance < 1.35:
            self.cmd_pub.publish(Twist())
            self.dropping = True
            self.drop_start_ns = now_ns
            self.get_logger().info("Arrived at ambulance, lowering arm to drop backpack...")
            return

        # Corridor waypoints back to ambulance (-5.0, -21.5) from all 3 survivor sites
        if robot_x < -8.0 and robot_y > 16.0:
            nav_goal = (0.0, 24.5)
        elif robot_y > 10.0:
            nav_goal = (6.5, 10.0)
        elif robot_y > -16.0:
            nav_goal = (-0.5, -16.0)
        elif robot_x > 2.5:
            nav_goal = (0.0, -20.5)
        else:
            nav_goal = (self.ambulance_x, self.ambulance_y)

        cmd = self.navigator.compute_cmd(
            pose, nav_goal, self.scan_msg, use_astar=True
        )
        self.cmd_pub.publish(cmd)

        self.get_logger().info(
            f"Going to ambulance ({self.ambulance_x:.1f}, {self.ambulance_y:.1f}) "
            f"from ({robot_x:.2f}, {robot_y:.2f}) dist={distance:.2f}m",
            throttle_duration_sec=2.0
        )


def main(args=None):
    rclpy.init(args=args)
    node = AmbulanceReacher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
