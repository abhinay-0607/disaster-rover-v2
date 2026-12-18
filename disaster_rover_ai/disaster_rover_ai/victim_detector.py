import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Bool, String
import tf2_ros

from disaster_rover_ai.nav_helper import lookup_robot_pose


class VictimDetector(Node):

    def __init__(self):
        super().__init__('victim_detector')

        # (id, person_name, person_x, person_y, backpack_x, backpack_y)
        self.victims = [
            ("1", "survivor_person_1", -23.5, 21.5, -24.0, 22.0),
            ("2", "survivor_person_2", 24.5, -19.0, 24.0, -20.0),
            ("3", "survivor_person_3", 0.8, 27.5, 0.0, 28.0),
        ]
        self.rescued_ids = set()
        self.active_id = None
        self.state = "EXPLORE"
        self.detection_radius = 15.0

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(String, '/mission_state', self.state_callback, 10)
        self.create_subscription(Bool, '/ambulance_reached', self.ambulance_callback, 10)

        self.detected_pub = self.create_publisher(Bool, '/victim_detected', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/victim_pose', 10)
        self.backpack_pose_pub = self.create_publisher(PoseStamped, '/backpack_pose', 10)
        self.active_id_pub = self.create_publisher(String, '/active_victim_id', 10)

        self.timer = self.create_timer(0.2, self.detect_victims)

    def state_callback(self, msg):
        self.state = msg.data

    def ambulance_callback(self, msg):
        if msg.data and self.active_id is not None and self.state == "GO_TO_AMBULANCE":
            self.rescued_ids.add(self.active_id)
            self.get_logger().info(
                f"Marked victim {self.active_id} as rescued "
                f"({len(self.rescued_ids)}/{len(self.victims)})"
            )
            self.active_id = None

    def _publish_pose(self, pub, x, y):
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = "map"
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0
        pub.publish(pose)

    def detect_victims(self):
        # If actively rescuing a victim, keep publishing its pose & backpack pose
        if self.active_id is not None and self.state != "EXPLORE":
            for vid, _, vx, vy, bx, by in self.victims:
                if vid == self.active_id:
                    self._publish_pose(self.pose_pub, vx, vy)
                    self._publish_pose(self.backpack_pose_pub, bx, by)
                    id_msg = String()
                    id_msg.data = vid
                    self.active_id_pub.publish(id_msg)
                    return

        pose = lookup_robot_pose(self.tf_buffer, 'map', 'base_link')
        if pose is None:
            return

        robot_x, robot_y, _ = pose

        nearest = None
        nearest_distance = float('inf')

        for entry in self.victims:
            vid, _, x, y, _, _ = entry
            if vid in self.rescued_ids:
                continue
            distance = math.hypot(x - robot_x, y - robot_y)
            if distance < nearest_distance:
                nearest = entry
                nearest_distance = distance

        detected = Bool()

        if nearest is not None and nearest_distance < self.detection_radius:
            vid, name, vx, vy, bx, by = nearest
            self.active_id = vid

            detected.data = True
            self.detected_pub.publish(detected)

            self._publish_pose(self.pose_pub, vx, vy)
            self._publish_pose(self.backpack_pose_pub, bx, by)

            id_msg = String()
            id_msg.data = vid
            self.active_id_pub.publish(id_msg)

            self.get_logger().info(
                f"Victim detected: {name} distance={nearest_distance:.2f}m | "
                f"Robot ({robot_x:.2f}, {robot_y:.2f}) -> ({vx:.2f}, {vy:.2f})",
                throttle_duration_sec=2.0
            )
        else:
            detected.data = False
            self.detected_pub.publish(detected)


def main(args=None):
    rclpy.init(args=args)
    node = VictimDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
