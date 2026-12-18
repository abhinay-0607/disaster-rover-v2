"""Shared TF, A* occupancy-grid planning, and LiDAR steering helpers."""

import heapq
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path


def yaw_from_quaternion(q):
    """Extract planar yaw angle (rad) from a geometry_msgs Quaternion."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle):
    """Wrap angle to [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def lookup_robot_pose(tf_buffer, target_frame='map', source_frame='base_link'):
    """Return (x, y, yaw) of source_frame in target_frame, or None if unavailable."""
    try:
        transform = tf_buffer.lookup_transform(
            target_frame,
            source_frame,
            rclpy.time.Time()
        )
        t = transform.transform.translation
        yaw = yaw_from_quaternion(transform.transform.rotation)
        return t.x, t.y, yaw
    except Exception:
        return None


def _is_valid_range(r, scan_msg):
    return math.isfinite(r) and scan_msg.range_min < r < scan_msg.range_max


def sector_clearances(scan_msg):
    """Compute min distances for front, left, and right LiDAR sectors."""
    if scan_msg is None or not scan_msg.ranges:
        return float('inf'), float('inf'), float('inf')

    front_min = float('inf')
    left_min = float('inf')
    right_min = float('inf')

    angle = scan_msg.angle_min
    inc = scan_msg.angle_increment

    for r in scan_msg.ranges:
        a = normalize_angle(angle)
        if _is_valid_range(r, scan_msg):
            if -0.52 <= a <= 0.52:
                if r < front_min:
                    front_min = r
            elif 0.52 < a <= 1.75:
                if r < left_min:
                    left_min = r
            elif -1.75 <= a < -0.52:
                if r < right_min:
                    right_min = r
        angle += inc

    return front_min, left_min, right_min


class AStarPlanner:
    """Lightweight 8-connected A* planner over a nav_msgs/OccupancyGrid."""

    def __init__(self, inflation_radius=0.45):
        self.inflation_radius = inflation_radius
        self._cached_stamp = None
        self._width = 0
        self._height = 0
        self._res = 0.1
        self._origin_x = 0.0
        self._origin_y = 0.0
        self._blocked = None

    def update_map(self, grid_msg):
        if grid_msg is None or not grid_msg.data:
            return
        stamp = (grid_msg.info.map_load_time.sec, grid_msg.info.map_load_time.nanosec, len(grid_msg.data))
        # Rebuild blocked grid when map updates
        self._width = grid_msg.info.width
        self._height = grid_msg.info.height
        self._res = grid_msg.info.resolution
        self._origin_x = grid_msg.info.origin.position.x
        self._origin_y = grid_msg.info.origin.position.y
        self._cached_stamp = stamp

        data = grid_msg.data
        w = self._width
        h = self._height
        blocked = bytearray(w * h)
        rad = max(1, int(math.ceil(self.inflation_radius / self._res)))
        rad_sq = rad * rad

        offsets = [
            (dx, dy)
            for dy in range(-rad, rad + 1)
            for dx in range(-rad, rad + 1)
            if dx * dx + dy * dy <= rad_sq
        ]

        for idx, val in enumerate(data):
            if val >= 50:
                cx = idx % w
                cy = idx // w
                for dx, dy in offsets:
                    nx = cx + dx
                    ny = cy + dy
                    if 0 <= nx < w and 0 <= ny < h:
                        blocked[ny * w + nx] = 1

        self._blocked = blocked

    def _world_to_grid(self, x, y):
        gx = int(math.floor((x - self._origin_x) / self._res))
        gy = int(math.floor((y - self._origin_y) / self._res))
        return gx, gy

    def _grid_to_world(self, gx, gy):
        x = self._origin_x + (gx + 0.5) * self._res
        y = self._origin_y + (gy + 0.5) * self._res
        return x, y

    def _in_bounds(self, gx, gy):
        return 0 <= gx < self._width and 0 <= gy < self._height

    def _nearest_free(self, gx, gy, max_radius_cells=20):
        if not self._in_bounds(gx, gy):
            return None
        w = self._width
        if not self._blocked[gy * w + gx]:
            return gx, gy
        for r in range(1, max_radius_cells + 1):
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if abs(dx) != r and abs(dy) != r:
                        continue
                    nx, ny = gx + dx, gy + dy
                    if self._in_bounds(nx, ny) and not self._blocked[ny * w + nx]:
                        return nx, ny
        return None

    def plan(self, start_xy, goal_xy, max_expansions=30000):
        if self._blocked is None:
            return None

        sg = self._world_to_grid(*start_xy)
        gg = self._world_to_grid(*goal_xy)

        if not self._in_bounds(*sg) or not self._in_bounds(*gg):
            return None

        start = self._nearest_free(*sg, max_radius_cells=10)
        goal = self._nearest_free(*gg, max_radius_cells=25)
        if start is None or goal is None:
            return None

        w = self._width
        blocked = self._blocked
        neighbors = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414),
        ]

        start_idx = start[1] * w + start[0]
        goal_idx = goal[1] * w + goal[0]

        g_score = {start_idx: 0.0}
        came_from = {}
        heap = [(math.hypot(goal[0] - start[0], goal[1] - start[1]), start_idx)]
        closed = set()
        expansions = 0

        while heap and expansions < max_expansions:
            _, cur = heapq.heappop(heap)
            if cur in closed:
                continue
            if cur == goal_idx:
                path = []
                node = cur
                while node in came_from:
                    path.append(self._grid_to_world(node % w, node // w))
                    node = came_from[node]
                path.append(self._grid_to_world(start[0], start[1]))
                path.reverse()
                return path
            closed.add(cur)
            expansions += 1

            cx = cur % w
            cy = cur // w
            cur_g = g_score[cur]

            for dx, dy, cost in neighbors:
                nx = cx + dx
                ny = cy + dy
                if not self._in_bounds(nx, ny):
                    continue
                n_idx = ny * w + nx
                if blocked[n_idx] or n_idx in closed:
                    continue
                tentative = cur_g + cost
                if tentative < g_score.get(n_idx, float('inf')):
                    came_from[n_idx] = cur
                    g_score[n_idx] = tentative
                    h = math.hypot(goal[0] - nx, goal[1] - ny)
                    heapq.heappush(heap, (tentative + h, n_idx))

        return None


class StuckTracker:
    """Detects lack of motion while driving and triggers brief backup-and-turn recovery."""

    def __init__(self, timeout_sec=4.0, min_move=0.18):
        self.timeout_sec = timeout_sec
        self.min_move = min_move
        self._anchor_pose = None
        self._anchor_time = None
        self._recover_until = 0.0
        self._recover_turn = 0.7

    def reset(self):
        self._anchor_pose = None
        self._anchor_time = None
        self._recover_until = 0.0

    def update(self, robot_x, robot_y, left_clear, right_clear):
        now = time.monotonic()
        if now < self._recover_until:
            cmd = Twist()
            cmd.linear.x = -0.25
            cmd.angular.z = self._recover_turn
            return cmd

        if self._anchor_pose is None:
            self._anchor_pose = (robot_x, robot_y)
            self._anchor_time = now
            return None

        dist = math.hypot(robot_x - self._anchor_pose[0], robot_y - self._anchor_pose[1])
        if dist >= self.min_move:
            self._anchor_pose = (robot_x, robot_y)
            self._anchor_time = now
            return None

        if now - self._anchor_time >= self.timeout_sec:
            self._recover_until = now + 1.6
            self._recover_turn = 0.75 if left_clear >= right_clear else -0.75
            self._anchor_pose = (robot_x, robot_y)
            self._anchor_time = now
            cmd = Twist()
            cmd.linear.x = -0.25
            cmd.angular.z = self._recover_turn
            return cmd

        return None


class Navigator:
    """Combines optional A* /map planning with LiDAR sector obstacle avoidance."""

    def __init__(self, node, inflation_radius=0.45):
        self.node = node
        self.planner = AStarPlanner(inflation_radius=inflation_radius)
        self.stuck = StuckTracker()
        self._last_plan_time = 0.0
        self._cached_path = None
        self._path_pub = node.create_publisher(Path, '/planned_path', 10)

    def update_map(self, grid_msg):
        self.planner.update_map(grid_msg)

    def reset(self):
        self._cached_path = None
        self.stuck.reset()

    def _pick_lookahead(self, robot_x, robot_y, path, lookahead_dist=1.6):
        if not path:
            return None
        for wx, wy in path:
            if math.hypot(wx - robot_x, wy - robot_y) >= lookahead_dist:
                return wx, wy
        return path[-1]

    def _publish_path(self, path):
        if not path:
            return
        msg = Path()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        for wx, wy in path[::3]:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self._path_pub.publish(msg)

    def _best_steer_angle(self, desired_rel_yaw, scan_msg, goal_dist):
        if scan_msg is None or not scan_msg.ranges:
            return desired_rel_yaw, float('inf')

        # Allow closer approach when very close to final goal
        safe_dist = 0.45 if goal_dist < 1.3 else 0.90

        # Build clearance per 10-deg bin in [-110 deg, +110 deg]
        bins = {}
        angle = scan_msg.angle_min
        inc = scan_msg.angle_increment
        for r in scan_msg.ranges:
            a = normalize_angle(angle)
            if -1.92 <= a <= 1.92:
                b = int(round(math.degrees(a) / 10.0)) * 10
                val = r if _is_valid_range(r, scan_msg) else scan_msg.range_max
                if b not in bins or val < bins[b]:
                    bins[b] = val
            angle += inc

        if not bins:
            return desired_rel_yaw, float('inf')

        best_angle = None
        best_cost = float('inf')
        front_clear = min(bins.get(b, 12.0) for b in (-20, -10, 0, 10, 20))

        for deg in range(-100, 101, 10):
            # Minimum clearance across a +/- 20 deg corridor around candidate heading
            corridor = min(bins.get(deg + off, 12.0) for off in (-20, -10, 0, 10, 20))
            if corridor < safe_dist:
                continue
            rad = math.radians(deg)
            heading_err = abs(normalize_angle(rad - desired_rel_yaw))
            # Prefer direction close to desired heading with good clearance
            cost = heading_err - 0.12 * min(corridor, 4.0)
            if cost < best_cost:
                best_cost = cost
                best_angle = rad

        if best_angle is not None:
            return best_angle, front_clear

        # No wide safe corridor: pick angle with maximum corridor clearance
        max_deg = max(
            range(-100, 101, 10),
            key=lambda d: min(bins.get(d + off, 12.0) for off in (-10, 0, 10))
        )
        return math.radians(max_deg), front_clear

    def compute_cmd(self, robot_pose, goal_xy, scan_msg, use_astar=True):
        robot_x, robot_y, robot_yaw = robot_pose
        goal_dist = math.hypot(goal_xy[0] - robot_x, goal_xy[1] - robot_y)

        front_clear, left_clear, right_clear = sector_clearances(scan_msg)
        recovery = self.stuck.update(robot_x, robot_y, left_clear, right_clear)
        if recovery is not None:
            return recovery

        target_xy = goal_xy
        if use_astar and goal_dist > 1.8:
            now = time.monotonic()
            if self._cached_path is None or (now - self._last_plan_time) > 1.2:
                self._cached_path = self.planner.plan((robot_x, robot_y), goal_xy)
                self._last_plan_time = now
                if self._cached_path:
                    self._publish_path(self._cached_path)
            if self._cached_path:
                lookahead = self._pick_lookahead(robot_x, robot_y, self._cached_path, 1.8)
                if lookahead is not None:
                    target_xy = lookahead

        desired_yaw = math.atan2(target_xy[1] - robot_y, target_xy[0] - robot_x)
        desired_rel = normalize_angle(desired_yaw - robot_yaw)

        steer_rel, front_cone = self._best_steer_angle(desired_rel, scan_msg, goal_dist)

        cmd = Twist()
        emergency_dist = 0.40 if goal_dist < 1.3 else 0.65
        if front_cone < emergency_dist:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.7 if left_clear >= right_clear else -0.7
            return cmd

        if abs(steer_rel) > 0.65:
            cmd.linear.x = 0.12
            cmd.angular.z = max(-0.95, min(0.95, 1.5 * steer_rel))
        else:
            speed = 0.70 if goal_dist > 2.5 else 0.40
            if front_cone < 1.3:
                speed = min(speed, 0.30)
            cmd.linear.x = speed
            cmd.angular.z = max(-0.95, min(0.95, 1.5 * steer_rel))

        return cmd
