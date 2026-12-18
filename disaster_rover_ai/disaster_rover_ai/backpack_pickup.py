import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, String


class BackpackPickup(Node):

    def __init__(self):
        super().__init__('backpack_pickup')

        self.state = ""
        self.phase = 0
        self.phase_start_ns = None
        self.done = False

        self.create_subscription(String, '/mission_state', self.state_callback, 10)

        self.arm_base_pub = self.create_publisher(Float64, '/arm_base_joint/cmd_pos', 10)
        self.shoulder_pub = self.create_publisher(Float64, '/shoulder_joint/cmd_pos', 10)
        self.elbow_pub = self.create_publisher(Float64, '/elbow_joint/cmd_pos', 10)
        self.wrist_pub = self.create_publisher(Float64, '/wrist_joint/cmd_pos', 10)
        self.left_finger_pub = self.create_publisher(Float64, '/left_finger_joint/cmd_pos', 10)
        self.right_finger_pub = self.create_publisher(Float64, '/right_finger_joint/cmd_pos', 10)
        self.attached_pub = self.create_publisher(Bool, '/backpack_attached', 10)

        self.timer = self.create_timer(0.1, self.control_loop)

    def _publish_arm(self, base, shoulder, elbow, wrist, finger=None):
        for pub, val in (
            (self.arm_base_pub, base),
            (self.shoulder_pub, shoulder),
            (self.elbow_pub, elbow),
            (self.wrist_pub, wrist),
        ):
            msg = Float64()
            msg.data = float(val)
            pub.publish(msg)

        if finger is not None:
            for pub in (self.left_finger_pub, self.right_finger_pub):
                fmsg = Float64()
                fmsg.data = float(finger)
                pub.publish(fmsg)

    def state_callback(self, msg):
        if msg.data != self.state:
            self.state = msg.data
            if self.state != "PICKUP_BACKPACK":
                self.phase = 0
                self.phase_start_ns = None
                self.done = False

    def control_loop(self):
        if self.state != "PICKUP_BACKPACK" or self.done:
            return

        now_ns = self.get_clock().now().nanoseconds

        if self.phase == 0:
            # Reach forward and down to the backpack on the ground
            self._publish_arm(0.0, 1.25, 0.55, -0.20, finger=0.04)
            self.phase = 1
            self.phase_start_ns = now_ns
            self.get_logger().info("Moving arm down to backpack and opening gripper...")
            return

        elapsed_sec = (now_ns - self.phase_start_ns) / 1e9

        if self.phase == 1:
            self._publish_arm(0.0, 1.25, 0.55, -0.20, finger=0.04)
            if elapsed_sec >= 2.2:
                self.phase = 2
                self.phase_start_ns = now_ns
                self.get_logger().info("Closing gripper on backpack...")
            return

        if self.phase == 2:
            self._publish_arm(0.0, 1.25, 0.55, -0.20, finger=-0.015)
            if elapsed_sec >= 1.2:
                # Attach while arm is down, then lift so backpack visibly rises with arm
                attached = Bool()
                attached.data = True
                self.attached_pub.publish(attached)

                self._publish_arm(0.0, 0.05, 0.35, -0.40, finger=-0.015)
                self.phase = 3
                self.phase_start_ns = now_ns
                self.get_logger().info("Pulling backpack up into carry pose...")
            return

        if self.phase == 3:
            self._publish_arm(0.0, 0.05, 0.35, -0.40, finger=-0.015)
            if elapsed_sec >= 2.0:
                self.done = True
                self.get_logger().info("Backpack lifted and ready for transport")


def main(args=None):
    rclpy.init(args=args)
    node = BackpackPickup()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
