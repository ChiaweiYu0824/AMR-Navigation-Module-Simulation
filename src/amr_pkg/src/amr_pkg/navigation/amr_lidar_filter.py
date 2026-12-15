#!/usr/bin/env python3


import copy
import math
import pathlib
import re
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from amr_pkg.navigation.map_reload import register_map_service


class LidarFilter(Node):
    def __init__(self):
        super().__init__('amr_lidar_filter')
        self.declare_parameter('map', '')
        self.map_data = self._load_map(str(self.get_parameter('map').value))
        register_map_service(self, self.reload_map)
        self.pose = None
        self._last_fallback_publish = 0.0
        self._last_fallback_ranges = None
        self.pub = self.create_publisher(LaserScan, '/scan_filtered', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.callback, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

    def reload_map(self, path):
        data = self._load_map(path)
        if data is None:
            raise ValueError('Invalid lidar map')
        self.map_data = data
        self._last_fallback_ranges = None

    def odom_callback(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def _load_map(self, map_name):
        if not map_name:
            return None
        try:
            yaml_path = pathlib.Path(map_name).expanduser().resolve()
            values = {}
            for raw in yaml_path.read_text(encoding='utf-8').splitlines():
                line = raw.split('#', 1)[0].strip()
                if ':' in line:
                    key, value = [part.strip() for part in line.split(':', 1)]
                    values[key] = value.strip('"\'')
            image = (yaml_path.parent / values['image']).resolve()
            raw = image.read_bytes()
            parts = raw.split(None, 3)
            magic, width, height = parts[0], int(parts[1]), int(parts[2])
            maxval = int(parts[3].split(None, 1)[0])
            header_len = len(parts[0]) + 1 + len(parts[1]) + 1 + len(parts[2]) + 1 + len(str(maxval))
            while header_len < len(raw) and chr(raw[header_len]).isspace():
                header_len += 1
            pixels = list(raw[header_len:header_len + width * height]) if magic == b'P5' else [int(v) for v in re.findall(r'\d+', raw[header_len:].decode(errors='ignore'))]
            threshold = float(values.get('occupied_thresh', 0.65))
            negate = int(values.get('negate', 0))
            blocked = []
            for y in range(height):
                row = height - 1 - y
                for x in range(width):
                    value = pixels[row * width + x] / maxval
                    occ = value if negate else 1.0 - value
                    blocked.append(occ > threshold)
            origin = [float(v) for v in re.findall(r'[-+]?\d*\.?\d+', values.get('origin', '[0,0,0]'))]
            return width, height, float(values.get('resolution', 0.05)), origin[:2], blocked
        except Exception as exc:
            self.get_logger().warning(f'LiDAR map fallback disabled: {exc}')
            return None

    def _fallback_scan(self, msg):
        if self.map_data is None or self.pose is None:
            return None
        width, height, resolution, origin, blocked = self.map_data
        x0, y0, yaw0 = self.pose
        max_range = min(float(msg.range_max), 10.0)
        step = max(0.02, resolution * 0.5)
        ranges = []
        for i in range(len(msg.ranges)):
            angle = yaw0 + msg.angle_min + i * msg.angle_increment
            distance = float(msg.range_min)
            while distance < max_range:
                x = x0 + distance * math.cos(angle)
                y = y0 + distance * math.sin(angle)
                gx = int(math.floor((x - origin[0]) / resolution))
                gy = int(math.floor((y - origin[1]) / resolution))
                if gx < 0 or gy < 0 or gx >= width or gy >= height or blocked[gy * width + gx]:
                    break
                distance += step
            ranges.append(min(distance, max_range))
        return ranges

    def callback(self, msg: LaserScan):
        out = copy.copy(msg)
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        values = list(msg.ranges)
        sentinel = sum(
            math.isfinite(value) and abs(value - msg.range_min) < 1e-4
            for value in values)
        all_sentinel = bool(values) and sentinel >= 0.8 * len(values)
        if all_sentinel:


            now = time.monotonic()
            if self._last_fallback_ranges is not None and now - self._last_fallback_publish < 0.05:
                return
            fallback = self._fallback_scan(msg)
            out.ranges = fallback if fallback is not None else [float('inf') if math.isfinite(value) else value for value in values]
            self._last_fallback_ranges = out.ranges
            self._last_fallback_publish = now
        else:
            out.ranges = values
            out.intensities = list(msg.intensities)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = LidarFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
