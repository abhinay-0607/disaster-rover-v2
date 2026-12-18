import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


class ObstacleAvoidance(Node):

    def __init__(self):
        super().__init__('obstacle_avoidance')
        self.pub = self.create_publisher(Bool, '/obstacle_detected', 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

    def scan_callback(self, msg):
        obstacle_detected = False
        angle = msg.angle_min
        valid_ranges = []

        for r in msg.ranges:
            if -0.52 <= angle <= 0.52:
                if math.isfinite(r) and msg.range_min < r < msg.range_max:
                    valid_ranges.append(r)
            angle += msg.angle_increment

        if valid_ranges and min(valid_ranges) < 1.1:
            obstacle_detected = True

        out = Bool()
        out.data = obstacle_detected
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    obstacle_avoidance = ObstacleAvoidance()
    rclpy.spin(obstacle_avoidance)
    obstacle_avoidance.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
