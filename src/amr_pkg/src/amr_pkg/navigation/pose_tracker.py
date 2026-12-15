#!/usr/bin/env python3


import rclpy
import time
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from visualization_msgs.msg import Marker


class LitePoseTracker(Node):
    def __init__(self):
        super().__init__('pose_tracker')
        self.pose_pub = self.create_publisher(PoseStamped, '/amr_pose', 10)
        self.marker_pub = self.create_publisher(Marker, '/lite_robot', 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 20)
        self.create_subscription(PoseWithCovarianceStamped, '/amr/localized_pose', self.localized_callback, 10)
        self.logged = False
        self.last_publish = 0.0
        self.localized_seen = False

    def odom_callback(self, msg):
        if self.localized_seen:
            return
        self.publish_pose(msg.pose.pose, msg.header.stamp)

    def localized_callback(self, msg):
        self.localized_seen = True
        self.publish_pose(msg.pose.pose, msg.header.stamp)

    def publish_pose(self, source_pose, stamp):
        now = time.monotonic()
        if now - self.last_publish < 0.25:
            return
        self.last_publish = now
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'map'
        pose.pose = source_pose
        self.pose_pub.publish(pose)

        marker = Marker()
        marker.header = pose.header
        marker.ns = 'amr_lite_robot'
        marker.id = 0
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose = source_pose
        marker.scale.x, marker.scale.y, marker.scale.z = 0.42, 0.12, 0.10
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, 0.35, 0.05, 1.0
        self.marker_pub.publish(marker)
        if not self.logged:
            self.logged = True
            self.get_logger().info('Live /odom pose is publishing on /amr_pose and /lite_robot')


def main():
    rclpy.init()
    node = LitePoseTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
