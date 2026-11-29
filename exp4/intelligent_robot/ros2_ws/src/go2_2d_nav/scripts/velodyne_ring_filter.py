#!/usr/bin/env python3
"""Keep a configurable band of VLP-16 rings before 2D projection."""

import struct

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField


class VelodyneRingFilter(Node):
    def __init__(self):
        super().__init__('velodyne_ring_filter')
        self.declare_parameter('input_topic', '/velodyne_points')
        self.declare_parameter('output_topic', '/velodyne_points_2d')
        self.declare_parameter('min_ring', 7)
        self.declare_parameter('max_ring', 9)

        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        self.min_ring = int(self.get_parameter('min_ring').value)
        self.max_ring = int(self.get_parameter('max_ring').value)

        if not 0 <= self.min_ring <= self.max_ring <= 15:
            raise ValueError('VLP-16 ring range must satisfy 0 <= min_ring <= max_ring <= 15')

        self.publisher = self.create_publisher(
            PointCloud2, output_topic, qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            PointCloud2, input_topic, self.cloud_callback, qos_profile_sensor_data)
        self.ring_offset = None

        self.get_logger().info(
            f'Filtering {input_topic} rings [{self.min_ring}, {self.max_ring}] '
            f'into {output_topic}')

    def cloud_callback(self, message: PointCloud2):
        if self.ring_offset is None:
            ring_field = next(
                (field for field in message.fields if field.name == 'ring'), None)
            if ring_field is None or ring_field.datatype != PointField.UINT16:
                self.get_logger().error(
                    'Input PointCloud2 must contain a UINT16 field named ring')
                return
            self.ring_offset = ring_field.offset

        unpack_format = '>H' if message.is_bigendian else '<H'
        source = memoryview(message.data)
        filtered = bytearray()

        for offset in range(0, len(source), message.point_step):
            ring = struct.unpack_from(
                unpack_format, source, offset + self.ring_offset)[0]
            if self.min_ring <= ring <= self.max_ring:
                filtered.extend(source[offset:offset + message.point_step])

        output = PointCloud2()
        output.header = message.header
        output.height = 1
        output.width = len(filtered) // message.point_step
        output.fields = message.fields
        output.is_bigendian = message.is_bigendian
        output.point_step = message.point_step
        output.row_step = len(filtered)
        output.data = bytes(filtered)
        output.is_dense = message.is_dense
        self.publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = VelodyneRingFilter()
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
