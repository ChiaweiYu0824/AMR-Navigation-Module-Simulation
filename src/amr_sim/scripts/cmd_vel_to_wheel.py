#!/usr/bin/env python3
import math
import numpy as np
import time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
import tf2_ros
from geometry_msgs.msg import Twist, TransformStamped
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState, Imu
from nav_msgs.msg import Odometry
WHEEL_RADIUS = 0.048
WHEEL_XY_M = ((-0.13630, 0.0), (0.10879, 0.141505), (0.10879, -0.141505))
WHEEL_DRIVE_ANGLES = (math.pi / 2.0, -math.pi / 6.0, 7.0 * math.pi / 6.0)
MAX_WHEEL_SPEED = 40.0
MAX_LINEAR_SPEED = 0.30
MAX_ANGULAR_SPEED = 1.2
CONTROL_RATE = 50.0
MAX_WHEEL_TARGET_ACCEL = 30.0
WHEEL_COMMAND_SCALE = 1.14
ROTATION_COMMAND_SCALE = 2.36

WHEEL_JOINT_NAMES = [
    "wheel_front_joint",
    "wheel_left_joint",
    "wheel_right_joint",
]


def build_transform_matrix(n, wheel_radius, wheel_positions_xy):
    if n != len(wheel_positions_xy) or n < 3 or wheel_radius <= 0:
        raise ValueError('Invalid wheel geometry')
    tM = np.zeros((n, 3))
    for i, ((x, y), angle) in enumerate(zip(wheel_positions_xy, WHEEL_DRIVE_ANGLES)):
        tM[i, :] = (math.cos(angle) / wheel_radius,
                    math.sin(angle) / wheel_radius,
                    (x * math.sin(angle) - y * math.cos(angle)) / wheel_radius)
    return tM


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class CmdVelToWheel(Node):
    def __init__(self):
        super().__init__('cmd_vel_to_wheel')
        self.declare_parameter('command_timeout', 0.2)
        self.declare_parameter('use_ground_truth_odom', False)
        self._r = WHEEL_RADIUS
        self._max_omega = MAX_WHEEL_SPEED

        self._tM = build_transform_matrix(3, self._r, WHEEL_XY_M)
        self._tMI = np.linalg.pinv(self._tM)

        self._wheel_pub = self.create_publisher(Float64MultiArray, '/wheel_effort_controller/commands', 10)
        self._odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self._tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self._last_command_wall = None
        self._last_imu_wall = None

        self._cmd_vx = 0.0
        self._cmd_vy = 0.0
        self._cmd_wz = 0.0

        self._pos_x = 0.0
        self._pos_y = 0.0
        self._yaw = 0.0
        self._imu_wz = 0.0
        self._imu_ready = False
        self._hold_yaw = None
        self._last_time = None
        self._wheel_speeds = np.zeros(3)
        self._limited_targets = np.zeros(3)
        self._last_control_wall = None
        self._ground_truth_origin = None

        self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self._on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom_gz', self._on_ground_truth, qos_profile_sensor_data)
        self.create_timer(1.0 / CONTROL_RATE, self._control_step, clock=Clock(clock_type=ClockType.STEADY_TIME))

        self.get_logger().info(f'AMR wheel-feedback odometry ready r={self._r}')

    def _on_cmd_vel(self, msg):
        if not all(math.isfinite(v) for v in (msg.linear.x, msg.linear.y, msg.angular.z)):
            self._last_command_wall = None
            return
        self._last_command_wall = time.monotonic()
        self._cmd_vx = msg.linear.x
        self._cmd_vy = msg.linear.y
        self._cmd_wz = msg.angular.z

    def _control_step(self):
        now_wall = time.monotonic()
        if self._last_control_wall is None:
            self._last_control_wall = now_wall
            self._wheel_pub.publish(Float64MultiArray(data=[0., 0., 0.]))
            return
        dt_sim = now_wall - self._last_control_wall
        self._last_control_wall = now_wall
        if dt_sim <= 0 or dt_sim > 0.5:
            self._limited_targets.fill(0.0)
            self._wheel_pub.publish(Float64MultiArray(data=[0., 0., 0.]))
            return
        dt_sim = min(0.1, dt_sim)
        if (self._last_command_wall is None or
                now_wall - self._last_command_wall > self.get_parameter('command_timeout').value or
                not any((self._cmd_vx, self._cmd_vy, self._cmd_wz))):
            self._limited_targets.fill(0.0)
            self._wheel_pub.publish(Float64MultiArray(data=[0., 0., 0.]))
            return
        vx, vy, wz = self._cmd_vx, self._cmd_vy, self._cmd_wz

        speed = math.hypot(vx, vy)
        if speed > MAX_LINEAR_SPEED:
            scale = MAX_LINEAR_SPEED / speed
            vx *= scale
            vy *= scale
        wz = max(-MAX_ANGULAR_SPEED, min(MAX_ANGULAR_SPEED, wz))
        omegas = self._tM.dot(np.array([vx, vy, wz])) * WHEEL_COMMAND_SCALE
        omegas += self._tM[:, 2] * wz * WHEEL_COMMAND_SCALE * (ROTATION_COMMAND_SCALE - 1.0)
        max_abs = float(np.max(np.abs(omegas)))
        if max_abs > self._max_omega:
            omegas = omegas * (self._max_omega / max_abs)
        self._limited_targets = omegas
        self._wheel_pub.publish(Float64MultiArray(data=self._limited_targets.tolist()))

    def _imu_is_fresh(self, now_wall):
        return self._imu_ready and self._last_imu_wall is not None and 0 <= now_wall - self._last_imu_wall < 0.5

    def _on_imu(self, msg):
        if msg.orientation_covariance[0] < 0:
            return
        self._last_imu_wall = time.monotonic()
        q = msg.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self._yaw = math.atan2(siny, cosy)
        self._imu_wz = msg.angular_velocity.z
        self._imu_ready = True

    def _on_joint_states(self, msg):
        if not msg.velocity:
            return
        vel_map = dict(zip(msg.name, msg.velocity))
        if not all(j in vel_map and math.isfinite(vel_map[j]) for j in WHEEL_JOINT_NAMES):
            return
        wheel_speeds = np.zeros(3)
        for i, jname in enumerate(WHEEL_JOINT_NAMES):
            if jname in vel_map:
                wheel_speeds[i] = vel_map[jname]
        self._wheel_speeds = wheel_speeds

        if bool(self.get_parameter('use_ground_truth_odom').value):
            return

        if np.any(np.abs(wheel_speeds) > self._max_omega * 1.5):
            self._last_time = None
            return

        now = rclpy.time.Time.from_msg(msg.header.stamp)
        if self._last_time is None:
            self._last_time = now
            return
        dt = (now - self._last_time).nanoseconds * 1e-9
        self._last_time = now
        if dt <= 0.0 or dt > 0.5:
            return

        bv = self._tMI.dot(wheel_speeds)
        if not self._imu_is_fresh(time.monotonic()):
            self._imu_wz = -float(bv[2])
            self._yaw = wrap_angle(self._yaw + self._imu_wz * dt)
        c, s = math.cos(self._yaw), math.sin(self._yaw)
        self._pos_x += (c * bv[0] - s * bv[1]) * dt
        self._pos_y += (s * bv[0] + c * bv[1]) * dt
        self._publish_odom(now, bv[0], bv[1])

    def _on_ground_truth(self, msg):
        if not bool(self.get_parameter('use_ground_truth_odom').value):
            return
        yaw = math.atan2(2.0 * (msg.pose.pose.orientation.w * msg.pose.pose.orientation.z +
                                msg.pose.pose.orientation.x * msg.pose.pose.orientation.y),
                         1.0 - 2.0 * (msg.pose.pose.orientation.y ** 2 + msg.pose.pose.orientation.z ** 2))
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self._ground_truth_origin is None:
            self._ground_truth_origin = (x, y, yaw)
        ox, oy, oyaw = self._ground_truth_origin
        dx, dy = x - ox, y - oy
        c, s = math.cos(oyaw), math.sin(oyaw)
        self._pos_x = c * dx + s * dy
        self._pos_y = -s * dx + c * dy
        self._yaw = wrap_angle(yaw - oyaw)
        self._imu_wz = msg.twist.twist.angular.z
        self._publish_odom(rclpy.time.Time.from_msg(msg.header.stamp),
                           msg.twist.twist.linear.x, msg.twist.twist.linear.y)

    def _publish_odom(self, stamp, vx_body, vy_body):
        qz = math.sin(self._yaw / 2.0)
        qw = math.cos(self._yaw / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_footprint"
        odom.pose.pose.position.x = self._pos_x
        odom.pose.pose.position.y = self._pos_y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vx_body
        odom.twist.twist.linear.y = vy_body
        odom.twist.twist.angular.z = self._imu_wz
        self._odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = stamp.to_msg()
        tf.header.frame_id = "odom"
        tf.child_frame_id = "base_footprint"
        tf.transform.translation.x = self._pos_x
        tf.transform.translation.y = self._pos_y
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self._tf_broadcaster.sendTransform(tf)


def main():
    rclpy.init()
    node = CmdVelToWheel()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if rclpy.ok():
                node._wheel_pub.publish(Float64MultiArray(data=[0., 0., 0.]))
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
