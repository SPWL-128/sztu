#!/usr/bin/env python3
"""Project Gazebo odometry onto the 2D navigation TF chain."""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class OdomTfBridge(Node):
    def __init__(self):
        super().__init__('go2_2d_odom_tf_bridge')
        # CHAMP's leg-contact odometry can generate an invalid first update
        # while Gazebo and the contact estimator are starting.  The simulator
        # already publishes a stable ground-truth odometry source, so use it
        # for the simulated 2D navigation stack.
        self.declare_parameter('raw_odom_topic', '/odom/ground_truth')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_footprint_frame', 'base_footprint')
        self.declare_parameter('base_link_frame', 'base_link')

        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_footprint_frame = self.get_parameter('base_footprint_frame').value
        self.base_link_frame = self.get_parameter('base_link_frame').value

        raw_odom_topic = self.get_parameter('raw_odom_topic').value
        odom_topic = self.get_parameter('odom_topic').value

        self.tf_broadcaster = TransformBroadcaster(self)
        self.odom_publisher = self.create_publisher(Odometry, odom_topic, 10)
        self.create_subscription(Odometry, raw_odom_topic, self.odom_callback, 10)

        self.get_logger().info(
            f'2D odometry bridge: {raw_odom_topic} -> {odom_topic}, '
            f'TF {self.odom_frame} -> {self.base_footprint_frame} -> {self.base_link_frame}'
        )

    def odom_callback(self, message: Odometry):
        source_orientation = message.pose.pose.orientation
        sin_yaw = 2.0 * (
            source_orientation.w * source_orientation.z
            + source_orientation.x * source_orientation.y
        )
        cos_yaw = 1.0 - 2.0 * (
            source_orientation.y * source_orientation.y
            + source_orientation.z * source_orientation.z
        )
        yaw = math.atan2(sin_yaw, cos_yaw)

        odom = Odometry()
        odom.header.stamp = message.header.stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_footprint_frame
        odom.pose.pose.position.x = message.pose.pose.position.x
        odom.pose.pose.position.y = message.pose.pose.position.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.z = math.sin(yaw * 0.5)
        odom.pose.pose.orientation.w = math.cos(yaw * 0.5)
        odom.pose.covariance = message.pose.covariance
        odom.twist.twist.linear.x = message.twist.twist.linear.x
        odom.twist.twist.linear.y = message.twist.twist.linear.y
        odom.twist.twist.angular.z = message.twist.twist.angular.z
        odom.twist.covariance = message.twist.covariance
        self.odom_publisher.publish(odom)

        odom_to_footprint = TransformStamped()
        odom_to_footprint.header = odom.header
        odom_to_footprint.child_frame_id = self.base_footprint_frame
        odom_to_footprint.transform.translation.x = odom.pose.pose.position.x
        odom_to_footprint.transform.translation.y = odom.pose.pose.position.y
        odom_to_footprint.transform.translation.z = 0.0
        odom_to_footprint.transform.rotation = odom.pose.pose.orientation

        # Use the same Gazebo pose for the residual roll, pitch and height.
        # Mixing ground-truth planar odometry with CHAMP's independently
        # estimated body pose makes the ground oscillate in base_footprint
        # while walking, which turns VLP-16 floor returns into false obstacles.
        yaw_sin = math.sin(yaw * 0.5)
        yaw_cos = math.cos(yaw * 0.5)
        residual_x = yaw_cos * source_orientation.x + yaw_sin * source_orientation.y
        residual_y = yaw_cos * source_orientation.y - yaw_sin * source_orientation.x
        residual_z = yaw_cos * source_orientation.z - yaw_sin * source_orientation.w
        residual_w = yaw_cos * source_orientation.w + yaw_sin * source_orientation.z
        residual_norm = math.sqrt(
            residual_x * residual_x
            + residual_y * residual_y
            + residual_z * residual_z
            + residual_w * residual_w
        )

        footprint_to_base = TransformStamped()
        footprint_to_base.header.stamp = message.header.stamp
        footprint_to_base.header.frame_id = self.base_footprint_frame
        footprint_to_base.child_frame_id = self.base_link_frame
        footprint_to_base.transform.translation.z = message.pose.pose.position.z
        footprint_to_base.transform.rotation.x = residual_x / residual_norm
        footprint_to_base.transform.rotation.y = residual_y / residual_norm
        footprint_to_base.transform.rotation.z = residual_z / residual_norm
        footprint_to_base.transform.rotation.w = residual_w / residual_norm

        self.tf_broadcaster.sendTransform([odom_to_footprint, footprint_to_base])


def main(args=None):
    rclpy.init(args=args)
    node = OdomTfBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
