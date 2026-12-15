#!/usr/bin/env python3


import math
import pathlib
import re
from collections import deque
import time
import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster, Buffer, TransformListener, TransformException
from amr_pkg.navigation.map_reload import register_map_service


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class LiteLocalizer(Node):
    def __init__(self):
        super().__init__('localizer')
        self.declare_parameter('map', '')
        self.declare_parameter('update_hz', 10.0)  # 定位發布頻率Hz
        self.declare_parameter('match_hz', 2.0)  # 雷達匹配頻率Hz
        self.declare_parameter('scan_matching', True)
        self.declare_parameter('match_beams', 96)  # 定位每次抽樣光束數
        self.declare_parameter('match_sigma', 0.10)  # 雷達匹配距離尺度m
        self.declare_parameter('search_xy', 0.15)  # 位置搜尋範圍m
        self.declare_parameter('search_yaw_deg', 10.0)  # 角度搜尋範圍度
        self.declare_parameter('min_score', 0.20)  # 定位最低匹配分數
        self.declare_parameter('max_correction_xy', 0.04)  # 單次雷達位置修正上限m
        self.declare_parameter('max_correction_yaw_deg', 3.0)  # 單次雷達角度修正上限度
        self.declare_parameter('initial_x', 0.0)  # 預設起始X座標m
        self.declare_parameter('initial_y', 0.0)  # 預設起始Y座標m
        self.declare_parameter('initial_yaw_deg', 0.0)  # 預設起始朝向度
        self.map_data = self._load_map(str(self.get_parameter('map').value))
        self._prepare_field()
        register_map_service(self, self.reload_map)
        self.odom = None
        self._last_odom = None
        self.scan = None
        self.laser_pose = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.last_pose = None
        self.offset = None
        self._odom_history = deque(maxlen=300)
        self._last_match_wall = 0.0
        self._last_scan_stamp = None
        self.tf_broadcaster = TransformBroadcaster(self)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/amr/localized_pose', 10)

        self.compat_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/amcl_pose', 10)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)


        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self._initialpose_cb, 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        hz = max(1.0, float(self.get_parameter('update_hz').value))
        self.create_timer(1.0 / hz, self._update)
        self.get_logger().info('Lite localizer: sparse map scan matching enabled (no AMCL/Nav2)')

    def reload_map(self, path):
        data = self._load_map(path)
        if data is None:
            raise ValueError('Invalid localization map')
        self.map_data = data
        self._prepare_field()
        self.last_pose = None
        self.offset = None

    def _odom_cb(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._odom_history.append((stamp, self.odom))
        if self._last_odom is None:
            self._last_odom = self.odom
            pose = (
                float(self.get_parameter('initial_x').value),
                float(self.get_parameter('initial_y').value),
                math.radians(float(self.get_parameter('initial_yaw_deg').value)),
            )
            self.offset = self._offset_from_poses(pose, self.odom)
            self.last_pose = pose

    def _initialpose_cb(self, msg):
        q = msg.pose.pose.orientation
        map_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                    math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                               1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        if self.odom is not None:
            self.offset = self._offset_from_poses(map_pose, self.odom)
            self.last_pose = map_pose
            self._publish(map_pose)
            self.get_logger().info(
                f'Initial pose accepted: ({map_pose[0]:.2f}, {map_pose[1]:.2f}, '
                f'{math.degrees(map_pose[2]):.1f} deg)')

    def _scan_cb(self, msg):
        self.scan = msg
        self.laser_pose = None
        if msg.header.frame_id == 'base_footprint':
            self.laser_pose = (0., 0., 0.)
        elif msg.header.frame_id:
            try:
                tf = self.tf_buffer.lookup_transform('base_footprint', msg.header.frame_id, rclpy.time.Time()).transform
                q = tf.rotation
                self.laser_pose = (tf.translation.x, tf.translation.y,
                    math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
            except TransformException:
                pass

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
            pos = 0

            def token():
                nonlocal pos
                while pos < len(raw):
                    if raw[pos:pos + 1] == b'#':
                        pos = raw.find(b'\n', pos) + 1
                    elif chr(raw[pos]).isspace():
                        pos += 1
                    else:
                        break
                start = pos
                while pos < len(raw) and not chr(raw[pos]).isspace():
                    pos += 1
                return raw[start:pos].decode('ascii')

            magic, width, height, maxval = token(), int(token()), int(token()), int(token())
            while pos < len(raw) and chr(raw[pos]).isspace():
                pos += 1
            if magic == 'P5':
                pixels = list(raw[pos:pos + width * height])
            else:
                pixels = [int(v) for v in re.findall(r'\d+', raw[pos:].decode(errors='ignore'))]
            threshold = float(values.get('occupied_thresh', 0.65))
            negate = int(values.get('negate', 0))
            blocked = []
            for y in range(height):
                row = height - 1 - y
                for x in range(width):
                    value = pixels[row * width + x] / maxval
                    occupied = value if negate else 1.0 - value
                    blocked.append(occupied > threshold)
            origin = [float(v) for v in re.findall(r'[-+]?\d*\.?\d+', values.get('origin', '[0,0,0]'))]
            return width, height, float(values.get('resolution', 0.05)), origin[:2], blocked
        except Exception as exc:
            self.get_logger().error(f'Cannot load localization map: {exc}')
            return None

    def _prepare_field(self):
        self._distance_field = None
        if self.map_data is not None:
            width, height, resolution, _, blocked = self.map_data
            self._distance_field = distance_transform_edt(
                ~np.asarray(blocked, dtype=bool).reshape(height, width)) * resolution

    def _match(self, odom=None):
        if self.odom is None or self.scan is None or self.map_data is None:
            return self.odom
        if self.laser_pose is None or self._distance_field is None:
            return self._map_guess(odom)
        x0, y0, yaw0 = self._map_guess(odom)
        xy = float(self.get_parameter('search_xy').value)
        yaw = math.radians(float(self.get_parameter('search_yaw_deg').value))


        ranges = np.asarray(self.scan.ranges)
        max_beams = max(24, int(self.get_parameter('match_beams').value))
        indices = np.arange(0, len(ranges), max(1, math.ceil(len(ranges) / max_beams)))
        valid = np.isfinite(ranges[indices]) & (ranges[indices] > self.scan.range_min + 0.01) & (ranges[indices] < min(self.scan.range_max, 8.0))
        indices = indices[valid]
        if len(indices) < 12:
            return self._map_guess(odom)
        lx, ly, lyaw = self.laser_pose
        angles = self.scan.angle_min + indices * self.scan.angle_increment + lyaw
        bx = lx + ranges[indices] * np.cos(angles)
        by = ly + ranges[indices] * np.sin(angles)
        _, _, resolution, origin, _ = self.map_data
        sigma = max(0.02, float(self.get_parameter('match_sigma').value))

        def scores(poses):
            c, s = np.cos(poses[:, 2, None]), np.sin(poses[:, 2, None])
            gx = (poses[:, 0, None] + c*bx - s*by - origin[0]) / resolution - 0.5
            gy = (poses[:, 1, None] + s*bx + c*by - origin[1]) / resolution - 0.5
            distances = map_coordinates(self._distance_field, [gy.ravel(), gx.ravel()], order=1, mode='constant', cval=2.0).reshape(gx.shape)
            return np.mean(np.exp(-0.5 * (distances / sigma)**2), axis=1)

        best_pose = np.array([x0, y0, yaw0])
        best_score = scores(best_pose[None, :])[0]
        key = (xy, yaw)
        if getattr(self, '_search_offsets_key', None) != key:
            self._search_offsets_key = key
            self._search_offsets = []
            for scale, samples in ((1.0, 5), (0.5, 3), (0.25, 3), (0.125, 3)):
                a = np.linspace(-xy * scale, xy * scale, samples)
                b = np.linspace(-yaw * scale, yaw * scale, samples)
                offsets = np.array(np.meshgrid(a, a, b)).reshape(3, -1).T
                self._search_offsets.append(offsets)
        for offsets in self._search_offsets:
            candidates = best_pose + offsets
            values = scores(candidates)
            index = int(np.argmax(values))
            if values[index] > best_score + 1e-6:
                best_pose, best_score = candidates[index], values[index]
        minimum = float(self.get_parameter('min_score').value)
        return (float(best_pose[0]), float(best_pose[1]), wrap(float(best_pose[2]))) if best_score >= minimum else self._map_guess(odom)

    def _map_guess(self, odom=None):
        odom = self.odom if odom is None else odom
        if self.offset is None or odom is None:
            return odom
        tx, ty, tyaw = self.offset
        ox, oy, oyaw = odom
        return (tx + math.cos(tyaw) * ox - math.sin(tyaw) * oy,
                ty + math.sin(tyaw) * ox + math.cos(tyaw) * oy,
                wrap(tyaw + oyaw))

    @staticmethod
    def _offset_from_poses(map_pose, odom_pose):
        mx, my, myaw = map_pose
        ox, oy, oyaw = odom_pose
        yaw = wrap(myaw - oyaw)
        return (mx - (math.cos(yaw) * ox - math.sin(yaw) * oy),
                my - (math.sin(yaw) * ox + math.cos(yaw) * oy), yaw)

    def _publish(self, pose):
        x, y, yaw = pose
        if self.odom is None:
            return
        ox, oy, oyaw = self.odom
        dyaw = wrap(yaw - oyaw)
        tx = x - (math.cos(dyaw) * ox - math.sin(dyaw) * oy)
        ty = y - (math.sin(dyaw) * ox + math.cos(dyaw) * oy)
        stamp = self.get_clock().now().to_msg()
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id, tf.child_frame_id = 'map', 'odom'
        tf.transform.translation.x, tf.transform.translation.y = tx, ty
        tf.transform.rotation.z = math.sin(dyaw / 2.0)
        tf.transform.rotation.w = math.cos(dyaw / 2.0)
        self.tf_broadcaster.sendTransform(tf)
        self.offset = self._offset_from_poses(pose, self.odom)
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.04
        msg.pose.covariance[35] = math.radians(5.0) ** 2
        self.pose_pub.publish(msg)
        self.compat_pose_pub.publish(msg)

    def _update(self):
        if self.odom is None:
            return


        now = time.monotonic()
        if bool(self.get_parameter('scan_matching').value) and self.scan is not None:
            stamp = self.scan.header.stamp.sec + self.scan.header.stamp.nanosec * 1e-9
            if stamp != self._last_scan_stamp and now - self._last_match_wall >= 1.0 / max(1.0, float(self.get_parameter('match_hz').value)):
                odom = self._odom_at(stamp)
                if odom is not None:
                    matched = self._match(odom)
                    predicted = self._map_guess(odom)
                    dx, dy = matched[0] - predicted[0], matched[1] - predicted[1]
                    distance = math.hypot(dx, dy)
                    limit = max(0.0, float(self.get_parameter('max_correction_xy').value))
                    if distance > limit > 0.0:
                        dx, dy = dx * limit / distance, dy * limit / distance
                    yaw_limit = math.radians(max(0.0, float(self.get_parameter('max_correction_yaw_deg').value)))
                    yaw_delta = wrap(matched[2] - predicted[2])
                    yaw_delta = max(-yaw_limit, min(yaw_limit, yaw_delta))
                    matched = (predicted[0] + dx, predicted[1] + dy, wrap(predicted[2] + yaw_delta))
                    self.offset = self._offset_from_poses(matched, odom)
                    self._last_scan_stamp = stamp
                    self._last_match_wall = now
        pose = self._map_guess()
        if pose is None:
            return
        self.last_pose = pose
        self._publish(pose)
        self._last_odom = self.odom

    def _odom_at(self, stamp):
        history = list(self._odom_history)
        for (ta, a), (tb, b) in zip(history, history[1:]):
            if ta <= stamp <= tb and tb > ta:
                f = (stamp - ta) / (tb - ta)
                return (a[0] + f*(b[0]-a[0]), a[1] + f*(b[1]-a[1]), wrap(a[2] + f*wrap(b[2]-a[2])))
        if history and abs(history[-1][0] - stamp) < 0.08:
            return history[-1][1]
        return None


def main():
    rclpy.init()
    node = LiteLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
