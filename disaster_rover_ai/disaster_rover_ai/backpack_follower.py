import math
import os
import threading
import time

os.environ.setdefault('GZ_IP', '127.0.0.1')

import gz.msgs10.boolean_pb2 as gz_bool_pb2
import gz.msgs10.pose_pb2 as gz_pose_pb2
import gz.msgs10.pose_v_pb2 as gz_pose_v_pb2
import gz.transport13 as gz_transport
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
import tf2_ros

from disaster_rover_ai.nav_helper import yaw_from_quaternion


class BackpackFollower(Node):

    def __init__(self):
        super().__init__('backpack_follower')

        self.attached = False
        self.was_attached = False
        self.backpack_name = "survivor_backpack_1"
        self.last_pose = None
        self.logged_follow = False
        self.gz_rover_pose = None
        self._pending_pose = None
        self._lock = threading.Lock()

        self.gz_node = gz_transport.Node()
        self.service_name = "/world/beach_disaster_world/set_pose"
        self.gz_node.subscribe(
            gz_pose_v_pb2.Pose_V,
            "/world/beach_disaster_world/pose/info",
            self._gz_pose_cb,
        )

        self.create_subscription(Bool, '/backpack_attached', self.attached_callback, 10)
        self.create_subscription(String, '/active_victim_id', self.victim_id_callback, 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self._worker = threading.Thread(target=self._pose_worker, daemon=True)
        self._worker.start()

        self.timer = self.create_timer(0.05, self.follow_backpack)

    def _gz_pose_cb(self, msg):
        for p in msg.pose:
            if p.name == "disaster_rover":
                with self._lock:
                    self.gz_rover_pose = (
                        p.position.x,
                        p.position.y,
                        p.position.z,
                        yaw_from_quaternion(p.orientation),
                    )
                break

    def victim_id_callback(self, msg):
        vid = msg.data.strip()
        if vid in ("1", "2", "3") and not self.attached:
            self.backpack_name = f"survivor_backpack_{vid}"

    def attached_callback(self, msg):
        self.attached = msg.data
        if self.was_attached and not self.attached and self.last_pose is not None:
            x, y, _, yaw = self.last_pose
            with self._lock:
                self._pending_pose = None
            self._set_gz_pose(self.backpack_name, x, y, 0.0, yaw)
            self.get_logger().info(f"Dropped {self.backpack_name} at ({x:.2f}, {y:.2f})")
            self.logged_follow = False
        self.was_attached = self.attached

    def _set_gz_pose(self, name, x, y, z, yaw=0.0):
        req = gz_pose_pb2.Pose()
        req.name = name
        req.position.x = float(x)
        req.position.y = float(y)
        req.position.z = float(z)
        req.orientation.z = math.sin(yaw * 0.5)
        req.orientation.w = math.cos(yaw * 0.5)
        try:
            ok, rep = self.gz_node.request(
                self.service_name, req, gz_pose_pb2.Pose, gz_bool_pb2.Boolean, 1000
            )
            return ok and rep.data
        except Exception as exc:
            self.get_logger().warn(f"set_pose failed: {exc}", throttle_duration_sec=2.0)
            return False

    def _pose_worker(self):
        while rclpy.ok():
            item = None
            with self._lock:
                if self._pending_pose is not None:
                    item = self._pending_pose
                    self._pending_pose = None
            if item is not None:
                name, x, y, z, yaw = item
                ok = self._set_gz_pose(name, x, y, z, yaw)
                if ok and not self.logged_follow:
                    self.get_logger().info(
                        f"Carrying {name} at ({x:.2f}, {y:.2f}, {z:.2f})"
                    )
                    self.logged_follow = True
            else:
                time.sleep(0.02)

    def follow_backpack(self):
        if not self.attached:
            return

        try:
            with self._lock:
                gz_pose = self.gz_rover_pose

            local_tf = self.tf_buffer.lookup_transform(
                'base_footprint',
                'gripper_base_link',
                rclpy.time.Time()
            )
            lx = local_tf.transform.translation.x + 0.06
            ly = local_tf.transform.translation.y
            lz = local_tf.transform.translation.z

            if gz_pose is not None:
                rx, ry, rz, ryaw = gz_pose
                c = math.cos(ryaw)
                s = math.sin(ryaw)
                x = rx + lx * c - ly * s
                y = ry + lx * s + ly * c
                # Hang backpack cleanly below gripper fingers (rises from ~0.06m up to ~0.58m!)
                z = max(0.02, rz + lz - 0.16)
                yaw = ryaw
            else:
                transform = self.tf_buffer.lookup_transform(
                    'map',
                    'gripper_base_link',
                    rclpy.time.Time()
                )
                t = transform.transform.translation
                yaw = yaw_from_quaternion(transform.transform.rotation)
                x = t.x + 0.06 * math.cos(yaw)
                y = t.y + 0.06 * math.sin(yaw)
                z = max(0.02, t.z - 0.16)

            self.last_pose = (x, y, z, yaw)
            with self._lock:
                self._pending_pose = (self.backpack_name, x, y, z, yaw)
        except Exception as exc:
            self.get_logger().warn(f"Pose lookup failed: {exc}", throttle_duration_sec=2.0)


def main(args=None):
    rclpy.init(args=args)
    node = BackpackFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
