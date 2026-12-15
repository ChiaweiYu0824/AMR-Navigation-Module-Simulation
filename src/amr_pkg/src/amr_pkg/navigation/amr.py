import math
import sys
import time
from dataclasses import dataclass, fields
from pathlib import Path
from typing import Optional

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rclpy.node import Node
from std_msgs.msg import Bool, String
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.parameter import Parameter
from nav_msgs.srv import LoadMap


def resolve_map_path(path):
    raw = str(path)
    resolved = Path(path).expanduser()
    if not resolved.is_absolute() and len(resolved.parts) > 1 and not raw.startswith(('./', '../')):
        resolved = Path(get_package_share_directory(resolved.parts[0])).joinpath(*resolved.parts[1:])
    resolved = resolved.resolve(strict=True)
    if not resolved.is_file():
        raise ValueError(f'Map must be a file: {resolved}')
    return str(resolved)


@dataclass(frozen=True)
class Param:
    linear_vel: float = 0.35  # 移動速度上限 m/s
    angular_vel: float = 1.0  # 旋轉速度上限 rad/s
    xy_tolerance: float = 0.10  # 位置容許誤差 m
    yaw_tolerance: float = 0.15  # 角度容許誤差 rad

    def __post_init__(self):
        for field in fields(self):
            value = float(getattr(self, field.name))
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{field.name} must be finite and positive')
            object.__setattr__(self, field.name, value)

    def parameters(self):
        return dict(max_linear_speed=self.linear_vel,
                    max_angular_speed=self.angular_vel,
                    xy_tolerance=self.xy_tolerance,
                    yaw_tolerance=self.yaw_tolerance)


class AMR:


    def __init__(self, node_name: str = 'amr_api', *, map_path=None, param=None):
        self._owns_rclpy = not rclpy.ok()
        if self._owns_rclpy:
            rclpy.init()
        self.node = Node(node_name)
        self.goal_pub = self.node.create_publisher(PoseStamped, '/goal_pose', 10)
        self.stop_pub = self.node.create_publisher(Bool, '/amr/stop', 10)
        self._status: Optional[str] = None
        self._pose = None
        self._map_ready = True
        self._settings_applied = False
        self.node.create_subscription(String, '/amr/route_status', self._status_cb, 10)
        self.node.create_subscription(PoseWithCovarianceStamped, '/amr/localized_pose', self._pose_cb, 10)
        if map_path is not None or param is not None:
            try:
                self.map(map_path)
                self.configure(param if param is not None else Param())
                self._settings_applied = True
                self.set_goal()
            except BaseException:
                self.close()
                raise

    def map(self, path=None):
        if path is None:
            return
        path = resolve_map_path(path)
        self.stop()
        self._map_ready = False
        for name in ('navigator', 'amr_lidar_filter',
                     'localizer', 'map_server'):
            client = self.node.create_client(LoadMap, name + '/load_map')
            try:
                if not client.wait_for_service(timeout_sec=5.0):
                    raise RuntimeError(f'{name}: load_map unavailable')
                future = client.call_async(LoadMap.Request(map_url=path))
                rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
                if not future.done():
                    future.cancel()
                    raise RuntimeError(f'{name}: load_map timed out')
                response = future.result()
                if response is None or response.result != LoadMap.Response.RESULT_SUCCESS:
                    raise RuntimeError(f'{name}: map rejected; navigation remains stopped')
            finally:
                self.node.destroy_client(client)
        self._pose = None
        self._map_ready = True

    def set_goal(self, x=0.0, y=0.0, r=0.0):
        if x == 'default':
            x, y, r = 0.0, 0.0, 0.0
        if x is None or y is None or r is None:
            raise ValueError('Initial pose requires x, y, r')
        x, y, r = map(float, (x, y, r))
        if not all(math.isfinite(v) for v in (x, y, r)):
            raise ValueError('Initial pose must be finite')
        if not self._settings_applied:
            settings = sys._getframe(1).f_globals
            param = settings.get('param', Param())
            if not isinstance(param, Param):
                raise TypeError('param must be Param')
            self.stop()
            self._map_ready = False
            try:
                self.map(settings.get('map_path'))
                self.configure(param)
            except BaseException:
                self._map_ready = False
                raise
            self._map_ready = True
            self._settings_applied = True
        self.stop()
        publisher = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        try:
            deadline = time.monotonic() + 5.0
            while rclpy.ok() and publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
                rclpy.spin_once(self.node, timeout_sec=0.05)
            if publisher.get_subscription_count() == 0:
                raise RuntimeError('Initial pose subscriber unavailable')
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = 'map'
            msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
            yaw = math.radians(r)
            msg.pose.pose.orientation.z = math.sin(yaw / 2)
            msg.pose.pose.orientation.w = math.cos(yaw / 2)
            msg.pose.covariance[0] = msg.pose.covariance[7] = 0.04
            msg.pose.covariance[35] = math.radians(5) ** 2
            deadline = time.monotonic() + 5.0
            while rclpy.ok() and time.monotonic() < deadline:
                self._pose = None
                msg.header.stamp = self.node.get_clock().now().to_msg()
                publisher.publish(msg)
                pose = self.current_pose(timeout=0.5)
                if pose is not None:
                    error = (pose[2] - r + 180) % 360 - 180
                    if math.hypot(pose[0] - x, pose[1] - y) < 0.05 and abs(error) < 3:
                        return
            raise RuntimeError('Initial localization was not confirmed')
        finally:
            self.node.destroy_publisher(publisher)

    def configure(self, param: Param) -> None:
        if not isinstance(param, Param):
            raise TypeError('param must be Param')
        client = self.node.create_client(
            SetParametersAtomically, 'navigator/set_parameters_atomically')
        try:
            if not client.wait_for_service(timeout_sec=3.0):
                raise RuntimeError('Navigator parameter service unavailable')
            request = SetParametersAtomically.Request()
            request.parameters = [Parameter(name, value=value).to_parameter_msg()
                                  for name, value in param.parameters().items()]
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=3.0)
            if not future.done():
                future.cancel()
                raise RuntimeError('Navigator parameter update timed out')
            response = future.result()
            if response is None or not response.result.successful:
                reason = response.result.reason if response else 'No response'
                raise RuntimeError(f'Navigator rejected parameters: {reason}')
        finally:
            self.node.destroy_client(client)

    def _pose_cb(self, msg: PoseWithCovarianceStamped) -> None:
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                      math.degrees(yaw))

    def current_pose(self, timeout: float = 1.0):

        end = time.monotonic() + float(timeout)
        while rclpy.ok() and self._pose is None and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return self._pose

    def _status_cb(self, msg: String) -> None:
        self._status = msg.data

    def move(self, x: float = 0.0, y: float = 0.0, r: float = 0.0,
             timeout: float = 180.0) -> bool:


        x, y, r, timeout = map(float, (x, y, r, timeout))
        if not all(math.isfinite(v) for v in (x, y, r, timeout)) or timeout <= 0:
            raise ValueError('move requires finite x/y/r and a positive finite timeout')
        x, y = x / 100.0, y / 100.0

        self._pose = None
        pose = self.current_pose(timeout=1.0)
        if pose is None or not all(math.isfinite(v) for v in pose):
            self.node.get_logger().warning('move: no fresh valid localized pose; no goal sent')
            return False
        px, py, heading = pose
        yaw = math.radians(heading)
        gx = px + x * math.cos(yaw) + y * math.sin(yaw)
        gy = py + x * math.sin(yaw) - y * math.cos(yaw)
        target_heading = (heading - r + 180.0) % 360.0 - 180.0
        target_yaw = math.radians(target_heading)
        reached = self.navigate(gx, gy, 0.0, 0.0, math.sin(target_yaw / 2), math.cos(target_yaw / 2), timeout=timeout)
        if not reached and rclpy.ok():
            self.stop()
        return reached

    def navigate(self, x_m: float, y_m: float, qx=None, qy=None, qz=None, qw=None,
                 *, timeout: float = 180.0) -> bool:
        if not self._map_ready:
            raise RuntimeError('Map update incomplete; reload all navigation maps first')
        x_m, y_m, timeout = map(float, (x_m, y_m, timeout))
        if not all(math.isfinite(v) for v in (x_m, y_m, timeout)) or timeout <= 0:
            raise ValueError('navigate requires finite x/y and a positive finite timeout')
        quaternion = (qx, qy, qz, qw)
        if all(v is None for v in quaternion):
            quaternion = (0.0, 0.0, 0.0, 1.0)
        elif any(v is None for v in quaternion):
            raise ValueError('navigate requires all four quaternion values: qx, qy, qz, qw; degrees are no longer accepted')
        quaternion = tuple(float(v) for v in quaternion)
        if not all(math.isfinite(v) for v in quaternion):
            raise ValueError('Quaternion must be finite')
        norm = math.hypot(*quaternion)
        if norm < 1e-12 or not math.isfinite(norm):
            raise ValueError('Quaternion must have a finite nonzero norm')
        qx, qy, qz, qw = (v / norm for v in quaternion)
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.pose.position.x = float(x_m)
        goal.pose.position.y = float(y_m)
        goal.pose.orientation.x = qx
        goal.pose.orientation.y = qy
        goal.pose.orientation.z = qz
        goal.pose.orientation.w = qw
        self._status = None


        discovery_deadline = time.monotonic() + 1.0
        while rclpy.ok() and self.goal_pub.get_subscription_count() == 0 and time.monotonic() < discovery_deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        for _ in range(3):
            if not rclpy.ok():
                return False
            goal.header.stamp = self.node.get_clock().now().to_msg()
            self.goal_pub.publish(goal)
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if self._status in ('ROUTE_READY', 'ROUTE_REPLANNED', 'WAITING_FOR_ROUTE', 'FOLLOWING', 'LIDAR_HARD_STOP', 'GOAL_REACHED'):
                break

        end = time.monotonic() + float(timeout)
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.10)
            if self._status in ('GOAL_REACHED', 'NO_ROUTE', 'STOPPED'):
                return self._status == 'GOAL_REACHED'
        if rclpy.ok():
            self.stop()
        return False

    def stop(self) -> None:

        msg = Bool(data=True)
        for _ in range(3):
            self.stop_pub.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def close(self) -> None:
        if self.node is not None:
            self.stop()
            self.node.destroy_node()
            self.node = None
        if self._owns_rclpy and rclpy.ok():
            rclpy.shutdown()

    def __enter__(self):
        return self

    def __exit__(self, *_args):
        self.close()


def __getattr__(name):
    if name == 'amr':
        globals()['amr'] = AMR()
        return globals()['amr']
    raise AttributeError(f'module {__name__!r} has no attribute {name!r}')
