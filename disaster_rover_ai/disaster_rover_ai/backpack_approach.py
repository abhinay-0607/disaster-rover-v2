import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
import tf2_ros

from disaster_rover_ai.nav_helper import Navigator, lookup_robot_pose, normalize_angle


class BackpackApproach(Node):

    def __init__(self):
        super().__init__('backpack_approach')

        self.state = ""
        self.backpacks = [
            (-24.0, 22.0),
            (24.0, -20.0),
            (0.0, 28.0),
        ]
        self.has_target_pose = False
        self.target_x = 0.0
        self.target_y = 0.0
        self.reached_sent = False

        self.scan_msg = None
        self.navigator = Navigator(self, inflation_radius=0.35)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(String, '/mission_state', self.state_callback, 10)
        self.create_subscription(PoseStamped, '/backpack_pose', self.backpack_pose_callback, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.backpack_reached_pub = self.create_publisher(Bool, '/backpack_reached', 10)

        self.timer = self.create_timer(0.1, self.control_loop)

    def state_callback(self, msg):
        if msg.data != self.state:
            self.state = msg.data
            if self.state != "GO_TO_BACKPACK":
                self.reached_sent = False
                self.navigator.reset()

    def backpack_pose_callback(self, msg):
        self.target_x = msg.pose.position.x
        self.target_y = msg.pose.position.y
        self.has_target_pose = True

    def scan_callback(self, msg):
        self.scan_msg = msg

    def map_callback(self, msg):
        self.navigator.update_map(msg)

    def control_loop(self):
        if self.state != "GO_TO_BACKPACK" or self.reached_sent:
            return

        pose = lookup_robot_pose(self.tf_buffer, 'map', 'base_link')
        if pose is None:
            return

        robot_x, robot_y, robot_yaw = pose

        if not self.has_target_pose:
            bx, by = min(self.backpacks, key=lambda b: math.hypot(b[0] - robot_x, b[1] - robot_y))
        else:
            bx, by = self.target_x, self.target_y

        distance = math.hypot(bx - robot_x, by - robot_y)
        desired_yaw = math.atan2(by - robot_y, bx - robot_x)
        yaw_error = normalize_angle(desired_yaw - robot_yaw)

        # Position rover directly in front of the backpack (arm reach ~0.58m) and align heading
        if distance < 0.65:
            if abs(yaw_error) > 0.20:
                cmd = Twist()
                cmd.angular.z = 0.55 if yaw_error > 0 else -0.55
                self.cmd_pub.publish(cmd)
                return

            self.cmd_pub.publish(Twist())
            reached = Bool()
            reached.data = True
            self.backpack_reached_pub.publish(reached)
            self.reached_sent = True
            self.get_logger().info(
                f"Backpack reached and aligned at distance {distance:.2f}m"
            )
            return

        cmd = self.navigator.compute_cmd(pose, (bx, by), self.scan_msg, use_astar=True)
        self.cmd_pub.publish(cmd)

        self.get_logger().info(
            f"Approaching backpack ({bx:.2f}, {by:.2f}) "
            f"from ({robot_x:.2f}, {robot_y:.2f}) dist={distance:.2f}m",
            throttle_duration_sec=2.0
        )


def main(args=None):
    rclpy.init(args=args)
    node = BackpackApproach()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
