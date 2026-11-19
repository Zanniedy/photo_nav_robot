import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import Header

from robot_input.cloud import make_cloud, set_stamp


class SampleSource(Node):
    def __init__(self):
        super().__init__('mid70_sample_source')
        self.imu_pub = self.create_publisher(Imu, '/example/raw/imu', 200)
        self.lidar_pub = self.create_publisher(PointCloud2, '/example/raw/lidar', 10)
        self.imu_timer = self.create_timer(0.005, self.publish_imu)
        self.lidar_timer = self.create_timer(0.1, self.publish_lidar)
        self.device_ns = 1_000_000_000
        self.get_logger().warning('SYNTHETIC INPUT ONLY: no hardware, navigation, TF or motion commands.')

    def publish_imu(self):
        message = Imu()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'imu_link'
        message.linear_acceleration.z = 9.81
        message.orientation_covariance[0] = -1.0
        self.imu_pub.publish(message)

    def publish_lidar(self):
        header = Header(frame_id='mid70_link')
        set_stamp(header.stamp, self.device_ns)
        points = [(2.0, index * 0.02, 0.0, 100.0, index * 5_000_000, 0, 0)
                  for index in range(20)]
        self.lidar_pub.publish(make_cloud(header, points))
        self.device_ns += 100_000_000


def main(args=None):
    rclpy.init(args=args)
    node = SampleSource()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
