#!/usr/bin/env python3


import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class CmdWatchdog(Node):
    def __init__(self):
        super().__init__('amr_cmd_watchdog')
        self.declare_parameter('timeout', 0.50)
        self.last_command = None
        self.last_time = None
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Twist, '/cmd_vel_raw', self.command_callback, 10)
        self.create_timer(0.10, self.relay)
        self.get_logger().info('Command watchdog: /cmd_vel_raw -> /cmd_vel')

    def command_callback(self, msg):
        self.last_command = msg
        self.last_time = time.monotonic()

    def relay(self):
        timeout = float(self.get_parameter('timeout').value)
        if self.last_command is None or self.last_time is None or time.monotonic() - self.last_time > timeout:
            self.pub.publish(Twist())
        else:
            self.pub.publish(self.last_command)


def main():
    rclpy.init()
    node = CmdWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    if rclpy.ok():
        node.pub.publish(Twist())
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
