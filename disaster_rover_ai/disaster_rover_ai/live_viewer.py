"""Launches Gazebo GUI (-g) only while /mission_state is in active_states (APPROACH_VICTIM)."""

import os
import signal
import subprocess
import threading
import time

os.environ.setdefault('GZ_IP', '127.0.0.1')

import gz.msgs10.boolean_pb2 as gz_bool_pb2
import gz.msgs10.stringmsg_pb2 as gz_str_pb2
import gz.msgs10.vector3d_pb2 as gz_vec_pb2
import gz.transport13 as gz_transport
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class LiveViewer(Node):

    def __init__(self):
        super().__init__('live_viewer')

        self.declare_parameter(
            'active_states',
            ['APPROACH_VICTIM', 'GO_TO_BACKPACK', 'PICKUP_BACKPACK', 'GO_TO_AMBULANCE'],
        )
        self.active_states = set(
            self.get_parameter('active_states').get_parameter_value().string_array_value
        )

        self.current_state = ""
        self.gui_proc = None
        self.gz_node = gz_transport.Node()
        self._lock = threading.Lock()
        self._follow_pending = False

        self.create_subscription(String, '/mission_state', self.state_callback, 10)
        self.timer = self.create_timer(0.5, self._follow_tick)

        self.get_logger().info(
            f"LiveViewer ready; viewer enabled only in states: {sorted(self.active_states)}"
        )

    def state_callback(self, msg):
        state = msg.data.strip()
        if state == self.current_state:
            return
        self.current_state = state

        if state in self.active_states:
            self._open_viewer()
        else:
            self._close_viewer()

    def _open_viewer(self):
        with self._lock:
            if self.gui_proc is not None and self.gui_proc.poll() is None:
                return
            env = {
                **os.environ,
                'DISPLAY': os.environ.get('DISPLAY', ':1'),
                'GZ_IP': '127.0.0.1',
            }
            self.gui_proc = subprocess.Popen(
                ['gz', 'sim', '-g'],
                env=env,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                preexec_fn=os.setsid,
            )
            self._follow_pending = True
            self.get_logger().info(f"Opened live Gazebo viewer (state={self.current_state})")

    def _close_viewer(self):
        with self._lock:
            proc = self.gui_proc
            self.gui_proc = None
            self._follow_pending = False
        if proc is None or proc.poll() is not None:
            return
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            proc.wait(timeout=3.0)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        self.get_logger().info(f"Closed live Gazebo viewer (state={self.current_state})")

    def _follow_tick(self):
        with self._lock:
            if not self._follow_pending or self.gui_proc is None or self.gui_proc.poll() is not None:
                return

        try:
            s_req = gz_str_pb2.StringMsg()
            s_req.data = 'disaster_rover'
            ok1, rep1 = self.gz_node.request(
                '/gui/follow', s_req, gz_str_pb2.StringMsg, gz_bool_pb2.Boolean, 300
            )
            v_req = gz_vec_pb2.Vector3d()
            v_req.x = -2.4
            v_req.y = -1.8
            v_req.z = 1.4
            ok2, rep2 = self.gz_node.request(
                '/gui/follow/offset', v_req, gz_vec_pb2.Vector3d, gz_bool_pb2.Boolean, 300
            )
            if ok1 and rep1.data and ok2 and rep2.data:
                with self._lock:
                    self._follow_pending = False
                self.get_logger().info("Camera follow locked onto disaster_rover")
        except Exception:
            pass

    def destroy_node(self):
        self._close_viewer()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LiveViewer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
