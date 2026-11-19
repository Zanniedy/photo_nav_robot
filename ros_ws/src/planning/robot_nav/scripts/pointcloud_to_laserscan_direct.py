#!/usr/bin/python3

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2


class DirectPointCloudToLaserScan(Node):
    def __init__(self):
        super().__init__('direct_pointcloud_to_laserscan')
        self.input_topic = self.declare_parameter(
            'input_topic', '/zhao_lio_x5/points/optimized').value
        self.output_topic = self.declare_parameter('output_topic', '/scan_direct').value
        self.angle_min = self.declare_parameter('angle_min', -math.pi).value
        self.angle_max = self.declare_parameter('angle_max', math.pi).value
        self.angle_increment = self.declare_parameter(
            'angle_increment', math.radians(0.1)).value
        self.min_range = self.declare_parameter('min_range', 0.15).value
        self.max_range = self.declare_parameter('max_range', 12.0).value
        self.min_height = self.declare_parameter('min_height', -1.5).value
        self.max_height = self.declare_parameter('max_height', 1.5).value
        self.publish_period = self.declare_parameter('diagnostic_period', 2.0).value

        if self.angle_increment <= 0.0:
            raise ValueError('angle_increment must be positive')
        if self.angle_max <= self.angle_min:
            raise ValueError('angle_max must be greater than angle_min')

        self.scan_size = int(math.ceil(
            (self.angle_max - self.angle_min) / self.angle_increment))
        self.publisher = self.create_publisher(
            LaserScan, self.output_topic, qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            PointCloud2, self.input_topic, self.cloud_callback, qos_profile_sensor_data)
        self.total_points = 0
        self.selected_points = 0
        self.published_scans = 0
        self.last_diagnostic = self.get_clock().now()

        self.get_logger().info(
            f'{self.input_topic} -> {self.output_topic}, '
            f'{self.scan_size} bins at {math.degrees(self.angle_increment):.3f} deg, '
            f'height [{self.min_height:.2f}, {self.max_height:.2f}] m, '
            f'no voxel downsampling')

    def cloud_callback(self, cloud):
        ranges = [math.inf] * self.scan_size
        total_points = 0
        selected_points = 0

        for point in point_cloud2.read_points(
                cloud, field_names=('x', 'y', 'z'), skip_nans=True):
            total_points += 1
            x, y, z = float(point[0]), float(point[1]), float(point[2])
            if z < self.min_height or z > self.max_height:
                continue
            distance = math.hypot(x, y)
            if distance < self.min_range or distance > self.max_range:
                continue
            angle = math.atan2(y, x)
            if angle < self.angle_min or angle >= self.angle_max:
                continue
            index = int((angle - self.angle_min) / self.angle_increment)
            if index < 0 or index >= self.scan_size:
                continue
            selected_points += 1
            if distance < ranges[index]:
                ranges[index] = distance

        scan = LaserScan()
        scan.header = cloud.header
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = self.angle_increment
        scan.time_increment = 0.0
        scan.scan_time = 0.0
        scan.range_min = self.min_range
        scan.range_max = self.max_range
        scan.ranges = ranges
        self.publisher.publish(scan)

        self.total_points += total_points
        self.selected_points += selected_points
        self.published_scans += 1
        now = self.get_clock().now()
        if (now - self.last_diagnostic).nanoseconds >= self.publish_period * 1e9:
            occupied_bins = sum(math.isfinite(value) for value in ranges)
            self.get_logger().info(
                f'scans={self.published_scans} points={total_points} '
                f'selected={selected_points} occupied_bins={occupied_bins}')
            self.last_diagnostic = now


def main(args=None):
    rclpy.init(args=args)
    node = DirectPointCloudToLaserScan()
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
