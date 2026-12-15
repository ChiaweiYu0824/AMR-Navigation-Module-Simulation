#!/usr/bin/env python3


import heapq
import math
import pathlib
import re
import time
from typing import Optional

import numpy as np
from scipy.ndimage import distance_transform_edt

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, TransformException
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray
from amr_pkg.navigation.amr import Param
from amr_pkg.navigation.map_reload import register_map_service


def clamp(value, low, high):
    return max(low, min(high, value))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class LiteNavigator(Node):
    def __init__(self):
        super().__init__('navigator')
        self.declare_parameter('map', '')
        self.declare_parameter('goal_x', 1.6)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('goal_yaw', 0.0)
        self.declare_parameter('auto_start', False)
        self.declare_parameter('robot_radius', 0.20)  # 預設機器人規劃半徑m
        for name, value in Param().parameters().items():
            self.declare_parameter(name, value)
        self.declare_parameter('lidar_slow_distance', 0.50)  # 預設障礙減速距離m
        self.declare_parameter('lidar_stop_distance', 0.30)  # 預設障礙停止距離m
        self.declare_parameter('lidar_hard_stop_distance', 0.24)  # 預設障礙強制停止距離m
        self.declare_parameter('sensor_timeout', 0.50)  # 預設感測資料逾時門檻，秒
        self.declare_parameter('max_scan_age', 0.75)
        self.declare_parameter('failed_replan_period', 0.8)
        self.declare_parameter('path_lookahead', 0.35)  # 預設路徑前視距離m
        self.declare_parameter('dynamic_obstacle_range', 1.0)  # 預設動態障礙偵測範圍，m
        self.declare_parameter('dynamic_obstacle_margin', 0.025)  # 預設動態障礙額外安全距離，m
        self.declare_parameter('dynamic_update_hz', 4.0)  # 預設動態障礙地圖更新頻率Hz
        self.declare_parameter('base_frame', 'base_footprint')  # 預設機器人基準座標框架

        self.map_path = pathlib.Path(str(self.get_parameter('map').value)).expanduser().resolve()
        self.width, self.height, self.resolution, self.origin, self.blocked = self.load_map(self.map_path)
        register_map_service(self, self.reload_map)
        self.pose = None
        self.scan = None
        self.goal = None
        self.path = []
        self.path_index = 0
        self.finished = False
        self._stopped = False
        self._last_status = None
        self._front_distance = float('inf')
        self._last_localized_pose = None
        self._last_localized_wall = None
        self._last_scan_wall = None
        self._last_scan_stamp = None
        self._last_odom_wall = None
        self._odom_valid = False
        self._localized_valid = False
        self._static_inflated = None
        self._dynamic_hits = []
        self._dynamic_cells = ()
        self._dynamic_offsets = None
        self._inflation_params = None
        self._last_failed_replan = 0.0
        self._last_lidar_replan = 0.0
        self._blocked_since = None
        self._last_failed_cells = ()
        self._last_dynamic_update = 0.0
        self._body_hits = []
        self._scan_transform_valid = False
        self._planning_grid = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/amr/route_status', 10)
        self.path_pub = self.create_publisher(Path, '/lite_path', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/lite_goal', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/lite_waypoints', 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 20)
        self.create_subscription(PoseWithCovarianceStamped, '/amr/localized_pose', self.localized_callback, 10)
        self.create_subscription(LaserScan, '/scan_filtered', self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.create_subscription(Bool, '/amr/stop', self.stop_callback, 10)


        self.create_timer(0.2, self.control_loop)


        self.create_timer(1.0, self.publish_visuals)
        self.get_logger().info('Lite navigator: dynamic-obstacle A* + sparse map correction + LiDAR safety; no AMCL/Nav2')

    def load_map(self, yaml_path):
        values = {}
        for raw in yaml_path.read_text(encoding='utf-8').splitlines():
            line = raw.split('#', 1)[0].strip()
            if ':' in line:
                key, value = [part.strip() for part in line.split(':', 1)]
                values[key] = value.strip('"\'')
        origin = [float(v) for v in re.findall(r'[-+]?\d*\.?\d+', values.get('origin', '[0,0,0]'))]
        origin += [0.0] * (3 - len(origin))
        image = (yaml_path.parent / values['image']).resolve()
        raw = image.read_bytes()
        parts = raw.split(None, 3)
        magic, width, height, maxval = parts[0], int(parts[1]), int(parts[2]), int(parts[3].split(None, 1)[0])
        header_len = len(parts[0]) + 1 + len(parts[1]) + 1 + len(parts[2]) + 1 + len(str(maxval))
        while header_len < len(raw) and chr(raw[header_len]).isspace():
            header_len += 1
        if magic == b'P5':
            pixels = list(raw[header_len:header_len + width * height])
        else:
            pixels = [int(v) for v in re.findall(r'\d+', raw[header_len:].decode(errors='ignore'))]
        occupied_thresh = float(values.get('occupied_thresh', 0.65))
        free_thresh = float(values.get('free_thresh', 0.25))
        negate = int(values.get('negate', 0))
        grid = []
        for y in range(height):
            row = height - 1 - y
            for x in range(width):
                value = pixels[row * width + x] / maxval
                occ = value if negate else 1.0 - value
                grid.append(occ > occupied_thresh or occ >= free_thresh)
        return width, height, float(values.get('resolution', 0.05)), origin[:3], grid

    def inside(self, x, y):
        return 0 <= x < self.width and 0 <= y < self.height

    def index(self, x, y):
        return y * self.width + x

    def world_to_grid(self, x, y):
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        dx, dy = x - self.origin[0], y - self.origin[1]
        return math.floor((c * dx + s * dy) / self.resolution), math.floor((-s * dx + c * dy) / self.resolution)

    def grid_to_world(self, x, y):
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        dx, dy = (x + 0.5) * self.resolution, (y + 0.5) * self.resolution
        return self.origin[0] + c * dx - s * dy, self.origin[1] + s * dx + c * dy

    def reload_map(self, path):
        data = self.load_map(pathlib.Path(path))
        self.stop_callback(Bool(data=True))
        self.map_path = pathlib.Path(path)
        self.width, self.height, self.resolution, self.origin, self.blocked = data
        self._static_inflated = None
        self._planning_grid = None
        self._dynamic_hits = []
        self._dynamic_cells = ()
        self._dynamic_offsets = None
        self._inflation_params = None
        self._last_failed_replan = 0.0
        self._last_failed_cells = ()
        self._last_scan_stamp = None

    def nearest_free(self, point, blocked):
        if self.inside(*point) and not blocked[self.index(*point)]:
            return point
        for radius in range(1, 16):
            for dy in range(-radius, radius + 1):
                for dx in range(-radius, radius + 1):
                    candidate = (point[0] + dx, point[1] + dy)
                    if self.inside(*candidate) and not blocked[self.index(*candidate)]:
                        return candidate
        return point

    def make_blocked(self):
        return self.static_blocked()[:]

    def _ensure_inflation_params(self):
        params = (float(self.get_parameter('robot_radius').value),
                  float(self.get_parameter('dynamic_obstacle_margin').value))
        if self._inflation_params != params:
            self._inflation_params = params
            self._static_inflated = None
            self._dynamic_offsets = None
            self._planning_grid = None

    def static_blocked(self):
        self._ensure_inflation_params()
        if self._static_inflated is None:
            radius = max(1, int(math.ceil((float(self.get_parameter('robot_radius').value) + float(self.get_parameter('dynamic_obstacle_margin').value)) / self.resolution)))
            obstacles = np.asarray(self.blocked, dtype=bool).reshape(self.height, self.width)
            if not obstacles.any():
                self._static_inflated = [False] * (self.width * self.height)
            else:
                self._static_inflated = (distance_transform_edt(~obstacles) <= radius).ravel().tolist()
        return self._static_inflated

    def planning_grid(self):
        self._ensure_inflation_params()
        if self._planning_grid is not None:
            return self._planning_grid
        blocked = self.make_blocked()
        radius = math.ceil((float(self.get_parameter('robot_radius').value) +
                            float(self.get_parameter('dynamic_obstacle_margin').value)) / self.resolution)
        if self._dynamic_offsets is None:
            self._dynamic_offsets = [(dx, dy) for dy in range(-radius, radius + 1)
                                     for dx in range(-radius, radius + 1)
                                     if dx * dx + dy * dy <= radius * radius]
        for x, y in self._dynamic_cells:
            for dx, dy in self._dynamic_offsets:
                nx, ny = x + dx, y + dy
                if self.inside(nx, ny):
                    blocked[self.index(nx, ny)] = True
        self._planning_grid = blocked
        return blocked

    def segment_clear(self, start, end, blocked):
        length = math.hypot(end[0] - start[0], end[1] - start[1])
        steps = max(1, math.ceil(length / (self.resolution * 0.25)))
        ox, oy, theta = self.origin
        c, ss = math.cos(theta), math.sin(theta)
        dx, dy = end[0] - start[0], end[1] - start[1]
        previous = None
        for i in range(steps + 1):
            px = start[0] + dx * i / steps - ox
            py = start[1] + dy * i / steps - oy
            gx = math.floor((c * px + ss * py) / self.resolution)
            gy = math.floor((-ss * px + c * py) / self.resolution)
            if gx < 0 or gx >= self.width or gy < 0 or gy >= self.height or blocked[gy * self.width + gx]:
                return False
            if previous is not None and gx != previous[0] and gy != previous[1]:
                if blocked[previous[1] * self.width + gx] or blocked[gy * self.width + previous[0]]:
                    return False
            previous = (gx, gy)
        return True

    def replan(self, blocked=None, stop=False):
        if stop:
            self.cmd_pub.publish(Twist())
        self._planning_grid = blocked if blocked is not None else self.planning_grid()
        start = self.nearest_free(self.world_to_grid(*self.pose[:2]), self._planning_grid)
        goal = self.nearest_free(self.world_to_grid(*self.goal[:2]), self._planning_grid)
        self.path = self.smooth_path(self.astar(start, goal, self._planning_grid), self._planning_grid)
        if not self.path:
            self._last_failed_replan = time.monotonic()
            self._last_failed_cells = self._dynamic_cells
        else:
            self._last_failed_replan = 0.0
        self.path_index = 0
        self.publish_status('ROUTE_REPLANNED' if self.path else 'WAITING_FOR_ROUTE')
        self.publish_visuals()

    def smooth_path(self, path, blocked):
        if len(path) < 3:
            return path
        result = [path[0]]
        previous = (round((path[1][0] - path[0][0]) / self.resolution), round((path[1][1] - path[0][1]) / self.resolution))
        for index in range(1, len(path) - 1):
            direction = (round((path[index + 1][0] - path[index][0]) / self.resolution), round((path[index + 1][1] - path[index][1]) / self.resolution))
            if direction != previous:
                result.append(path[index])
            previous = direction
        result.append(path[-1])
        return result

    def astar(self, start, goal, blocked=None):
        blocked = self.planning_grid() if blocked is None else blocked

        if not self.inside(*start) or not self.inside(*goal) or blocked[self.index(*start)] or blocked[self.index(*goal)]:
            return []
        frontier = [(0.0, start)]
        parent, cost = {}, {start: 0.0}
        moves = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]
        while frontier:
            _, current = heapq.heappop(frontier)
            if current == goal:
                break
            for dx, dy in moves:
                nxt = (current[0] + dx, current[1] + dy)
                if not self.inside(*nxt) or blocked[self.index(*nxt)]:
                    continue
                if dx and dy and (blocked[self.index(current[0] + dx, current[1])] or blocked[self.index(current[0], current[1] + dy)]):
                    continue
                new_cost = cost[current] + (1.4142 if dx and dy else 1.0)
                if new_cost < cost.get(nxt, float('inf')):
                    cost[nxt] = new_cost
                    parent[nxt] = current
                    heuristic = math.hypot(goal[0] - nxt[0], goal[1] - nxt[1])
                    heapq.heappush(frontier, (new_cost + heuristic, nxt))
        if start != goal and goal not in parent:
            return []
        cells, current = [goal], goal
        while current != start:
            current = parent[current]
            cells.append(current)
        cells.reverse()
        return [self.grid_to_world(x, y) for x, y in cells]

    def odom_callback(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if not all(math.isfinite(v) for v in (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)):
            self.cmd_pub.publish(Twist())
            self.publish_status('INVALID_ODOM')
            self._odom_valid = False
            return
        self._odom_valid = True
        self._last_odom_wall = time.monotonic()


        if self._last_localized_pose is None:
            self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
        if self.goal is None and not self._stopped and bool(self.get_parameter('auto_start').value):
            self.set_goal(float(self.get_parameter('goal_x').value), float(self.get_parameter('goal_y').value), math.radians(float(self.get_parameter('goal_yaw').value)))

    def localized_callback(self, msg):
        q = msg.pose.pose.orientation
        localized = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        if not all(math.isfinite(v) for v in localized):
            self.cmd_pub.publish(Twist())
            self.publish_status('INVALID_LOCALIZATION')
            self._localized_valid = False
            return
        self._localized_valid = True
        self._last_localized_wall = time.monotonic()
        previous = self._last_localized_pose
        self._last_localized_pose = localized
        self.pose = localized
        if (previous is not None and self.goal is not None and not self.finished and
                math.hypot(localized[0] - previous[0], localized[1] - previous[1]) > 0.12):

            self._scan_transform_valid = False
            self.path = []
            self.cmd_pub.publish(Twist())

    def _reject_scan(self, status):
        self._scan_transform_valid = False
        self._body_hits = []
        self._front_distance = float('inf')
        self._last_scan_wall = None
        if getattr(self, 'goal', None) is not None and not getattr(self, 'finished', False):
            self.cmd_pub.publish(Twist())
            self.publish_status(status)

    def scan_callback(self, msg):
        self.scan = msg
        self._scan_transform_valid = False
        stamp_obj = getattr(msg.header, 'stamp', None)
        stamp = getattr(stamp_obj, 'sec', 0) * 1000000000 + getattr(stamp_obj, 'nanosec', 0)
        if stamp > 0:
            if getattr(self, '_last_scan_stamp', None) is not None and stamp <= self._last_scan_stamp:
                self._reject_scan('SCAN_STALE')
                return
            if hasattr(self, 'get_clock'):
                now_ns = self.get_clock().now().nanoseconds
                age_limit = float(self.get_parameter('max_scan_age').value)
                if now_ns > 0 and age_limit > 0 and now_ns - stamp > age_limit * 1e9:
                    self._reject_scan('SCAN_STALE')
                    return
        if self.pose is not None and msg.header.frame_id and msg.ranges:
            ranges = np.asarray(msg.ranges, dtype=float)
            valid = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < msg.range_max)
            if np.any(valid) or np.any(np.isposinf(ranges)):
                base = str(self.get_parameter('base_frame').value)
                try:
                    if msg.header.frame_id == base:
                        tx = ty = laser_yaw = 0.0
                    else:
                        tf = self.tf_buffer.lookup_transform(base, msg.header.frame_id, rclpy.time.Time()).transform
                        tx, ty = tf.translation.x, tf.translation.y
                        q = tf.rotation
                        laser_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                    now = time.monotonic()
                    update_dynamic = now - self._last_dynamic_update >= 1.0 / max(0.1, float(self.get_parameter('dynamic_update_hz').value))
                    indices = np.flatnonzero(valid)
                    distances = ranges[indices]
                    angles = laser_yaw + msg.angle_min + indices * msg.angle_increment
                    bx = tx + distances * np.cos(angles)
                    by = ty + distances * np.sin(angles)
                    self._body_hits = list(zip(np.arctan2(by, bx).tolist(), np.hypot(bx, by).tolist()))
                    if update_dynamic:
                        static = self.static_blocked()
                        limit = min(msg.range_max, float(self.get_parameter('dynamic_obstacle_range').value))
                        px, py, yaw = self.pose
                        c, ss = math.cos(yaw), math.sin(yaw)
                        hits = set()
                        for i in indices[distances < limit]:
                            distance = msg.ranges[int(i)]
                            angle = laser_yaw + msg.angle_min + int(i) * msg.angle_increment
                            xx = tx + distance * math.cos(angle)
                            yy = ty + distance * math.sin(angle)
                            cell = self.world_to_grid(px + c * xx - ss * yy, py + ss * xx + c * yy)
                            if self.inside(*cell) and not static[self.index(*cell)]:
                                hits.add(cell)
                        new_cells = tuple(sorted(hits))
                        if new_cells != self._dynamic_cells:
                            self._dynamic_cells = new_cells
                            self._dynamic_hits = [self.grid_to_world(*cell) for cell in new_cells]
                            self._planning_grid = None
                        self._last_dynamic_update = now
                    self._scan_transform_valid = True
                except TransformException:
                    pass
        if not self._scan_transform_valid:
            self._reject_scan('INVALID_SCAN')
            return
        self._last_scan_wall = time.monotonic()
        if stamp > 0:
            self._last_scan_stamp = stamp
        self._front_distance = self.directional_distance(0.0, math.radians(30))

    def directional_distance(self, body_angle, half_width=math.radians(18.0)):

        if self.scan is None:
            return float('inf')
        closest = float('inf')
        for angle, distance in self._body_hits:
            if abs(wrap(angle - body_angle)) <= half_width:
                closest = min(closest, distance)
        return closest

    def goal_callback(self, msg):
        q = msg.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.set_goal(msg.pose.position.x, msg.pose.position.y, yaw)

    def stop_callback(self, msg):
        if not msg.data:
            return
        self.goal = None
        self.path = []
        self.path_index = 0
        self.finished = True
        self._stopped = True
        self.cmd_pub.publish(Twist())
        self.publish_status('STOPPED')
        self.get_logger().info('Navigation stopped by /amr/stop; cmd_vel=0')

    def set_goal(self, x, y, yaw):
        if self.pose is None:
            return
        if (self.goal is not None and not self.finished and
                math.hypot(self.goal[0] - x, self.goal[1] - y) < 1e-3 and
                abs(wrap(self.goal[2] - yaw)) < 1e-3):
            return
        self.goal = (x, y, yaw)
        self._stopped = False
        self.path = []
        self._last_failed_replan = 0.0
        self.cmd_pub.publish(Twist())
        self.path_index = 0
        self.finished = False
        self.publish_status('WAITING_FOR_ROUTE')
        self.publish_visuals()

    def publish_status(self, value):
        if value == self._last_status:
            return
        self._last_status = value
        self.status_pub.publish(String(data=value))

    def front_distance(self):
        return self._front_distance

    def control_loop(self):
        if self.pose is None or self.goal is None or self.finished:
            self.cmd_pub.publish(Twist())
            return
        timeout = float(self.get_parameter('sensor_timeout').value)
        now = time.monotonic()
        if (not getattr(self, '_odom_valid', True) or not getattr(self, '_localized_valid', True) or
                self._last_odom_wall is None or now - self._last_odom_wall > timeout or
                self._last_localized_wall is None or now - self._last_localized_wall > timeout or
                self._last_scan_wall is None or now - self._last_scan_wall > timeout):
            self.cmd_pub.publish(Twist())
            self.publish_status('SENSOR_TIMEOUT')
            return
        if not self._scan_transform_valid:
            self.cmd_pub.publish(Twist())
            self.publish_status('WAITING_FOR_SCAN_TF')
            return
        grid = self.planning_grid()
        unsafe = False
        if self.path:
            current = self.path[self.path_index]
            unsafe = not self.segment_clear(self.pose[:2], current, grid)
            if not unsafe and self.path_index < len(self.path) - 1:
                near_current = math.hypot(current[0] - self.pose[0], current[1] - self.pose[1])
                if near_current < float(self.get_parameter('path_lookahead').value):
                    unsafe = not self.segment_clear(current, self.path[self.path_index + 1], grid)
        if unsafe or not self.path:
            period = max(0.2, float(self.get_parameter('failed_replan_period').value))
            if (unsafe or self._last_failed_replan == 0.0 or
                    now - self._last_failed_replan >= period or
                    self._dynamic_cells != self._last_failed_cells):
                self.replan(grid, stop=unsafe)
        if not self.path:
            self.cmd_pub.publish(Twist())
            self.publish_status('WAITING_FOR_ROUTE')
            return
        obstacle = self.front_distance()
        hard = float(self.get_parameter('lidar_hard_stop_distance').value)
        stop = float(self.get_parameter('lidar_stop_distance').value)
        slow = float(self.get_parameter('lidar_slow_distance').value)
        if obstacle < hard:
            if self._blocked_since is None:
                self._blocked_since = now
            if now - self._last_lidar_replan >= float(self.get_parameter('failed_replan_period').value):
                self.replan(grid, stop=True)
                self._last_lidar_replan = now
            command = Twist()
            if now - self._blocked_since > 0.8:
                command.linear.x = -0.08
            self.cmd_pub.publish(command)
            self.publish_status('LIDAR_HARD_STOP')
            return
        self._blocked_since = None
        x, y, yaw = self.pose
        waypoint_tolerance = max(self.resolution * 1.5, min(0.10, float(self.get_parameter('path_lookahead').value) * 0.3))
        while self.path_index < len(self.path) - 1:
            waypoint_distance = math.hypot(self.path[self.path_index][0] - x, self.path[self.path_index][1] - y)
            if waypoint_distance <= waypoint_tolerance:
                self.path_index += 1
                continue
            if (waypoint_distance < float(self.get_parameter('path_lookahead').value) and
                    self.segment_clear((x, y), self.path[self.path_index + 1], grid)):
                self.path_index += 1
                continue
            break
        target = self.goal[:2] if self.path_index == len(self.path) - 1 else self.path[self.path_index]
        dx, dy = target[0] - x, target[1] - y
        distance = math.hypot(dx, dy)
        if self.path_index == len(self.path) - 1 and distance < float(self.get_parameter('xy_tolerance').value):
            yaw_error = wrap(self.goal[2] - yaw)
            if abs(yaw_error) < float(self.get_parameter('yaw_tolerance').value):
                self.finished = True
                self.cmd_pub.publish(Twist())
                self.publish_status('GOAL_REACHED')
                return
            command = Twist()
            command.angular.z = clamp(yaw_error, -float(self.get_parameter('max_angular_speed').value), float(self.get_parameter('max_angular_speed').value))
            self.cmd_pub.publish(command)
            return
        forward = math.cos(yaw) * dx + math.sin(yaw) * dy
        lateral = -math.sin(yaw) * dx + math.cos(yaw) * dy
        travel_angle = math.atan2(lateral, forward) if math.hypot(forward, lateral) > 0.02 else 0.0
        obstacle = self.directional_distance(travel_angle)
        max_speed = float(self.get_parameter('max_linear_speed').value)
        if obstacle < stop:
            max_speed = 0.0
            if now - self._last_lidar_replan >= float(self.get_parameter('failed_replan_period').value):
                self.replan(grid, stop=True)
                self._last_lidar_replan = now
            self.publish_status('LIDAR_STOP')
        elif obstacle < slow:
            max_speed *= max(0.0, (obstacle - stop) / max(0.01, slow - stop))
        command = Twist()
        heading = wrap(math.atan2(dy, dx) - yaw)
        command.angular.z = clamp(1.0 * heading, -float(self.get_parameter('max_angular_speed').value), float(self.get_parameter('max_angular_speed').value))
        command.linear.x = clamp(0.9 * forward, 0.0, max_speed) if abs(heading) < math.radians(30.0) else 0.0
        command.linear.y = 0.0
        self.cmd_pub.publish(command)
        if max_speed > 0.0:
            self.publish_status('FOLLOWING')

    def publish_visuals(self):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'map'
        for x, y in self.path:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)
        if self.goal:
            goal = PoseStamped()
            goal.header = path.header
            goal.pose.position.x, goal.pose.position.y = self.goal[0], self.goal[1]
            goal.pose.orientation.w = math.cos(self.goal[2] / 2.0)
            goal.pose.orientation.z = math.sin(self.goal[2] / 2.0)
            self.goal_pub.publish(goal)
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        for idx, (x, y) in enumerate(self.path[::max(1, len(self.path) // 40)]):
            marker = Marker()
            marker.header = path.header
            marker.ns, marker.id, marker.type, marker.action = 'amr_lite_waypoints', idx, Marker.SPHERE, Marker.ADD
            marker.pose.position.x, marker.pose.position.y = x, y
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = marker.scale.z = 0.06
            marker.color.g, marker.color.a = 1.0, 1.0
            markers.markers.append(marker)
        self.marker_pub.publish(markers)


def main():
    rclpy.init()
    node = LiteNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
