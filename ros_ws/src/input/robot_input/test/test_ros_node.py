import os
import time

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from livox_interfaces.msg import CustomMsg, CustomPoint

from robot_input.cloud import make_cloud, set_stamp, stamp_ns
from robot_input.node import InputNode


pytestmark = pytest.mark.skipif(os.environ.get('ROBOT_RUN_ROS_TESTS') != '1',
                                reason='explicit isolated-domain ROS test required')


def spin_until(executor, condition, timeout=5.0):
    deadline = time.monotonic() + timeout
    while not condition() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
    assert condition()


def test_input_topics_timestamps_rejection_and_no_motion():
    context = Context()
    rclpy.init(context=context)
    executor = SingleThreadedExecutor(context=context)
    node = InputNode(context=context, parameter_overrides=[
        Parameter('lidar_format', value='pointcloud2'),
        Parameter('imu_topic', value='/test_input/raw_imu'),
        Parameter('lidar_topic', value='/test_input/raw_lidar'),
        Parameter('imu_output', value='/test_input/imu'),
        Parameter('lidar_output', value='/test_input/lidar'),
    ])
    probe = Node('input_probe', context=context)
    executor.add_node(node)
    executor.add_node(probe)
    received_imu, received_cloud = [], []
    imu_pub = probe.create_publisher(Imu, '/test_input/raw_imu', 10)
    cloud_pub = probe.create_publisher(PointCloud2, '/test_input/raw_lidar', 10)
    probe.create_subscription(Imu, '/test_input/imu', received_imu.append, qos_profile_sensor_data)
    probe.create_subscription(PointCloud2, '/test_input/lidar', received_cloud.append, qos_profile_sensor_data)
    try:
        spin_until(executor, lambda: imu_pub.get_subscription_count() and cloud_pub.get_subscription_count()
                   and node.imu_pub.get_subscription_count() and node.lidar_pub.get_subscription_count())
        imu = Imu()
        imu.header.stamp = probe.get_clock().now().to_msg()
        imu.header.frame_id = 'imu_link'
        imu.linear_acceleration.z = 9.81
        imu.orientation_covariance[0] = -1.0
        imu_pub.publish(imu)
        header = Header(frame_id='mid70_link')
        set_stamp(header.stamp, 1_000_000_000)
        points = [(1.0, 2.0, 3.0, 42.0, 0, 0, 0),
                  (2.0, 3.0, 4.0, 43.0, 90_000_000, 0, 0)]
        cloud_pub.publish(make_cloud(header, points))
        spin_until(executor, lambda: received_imu and received_cloud)
        assert received_imu[0] == imu
        output = received_cloud[0]
        assert output.header.frame_id == 'mid70_link'
        assert abs(stamp_ns(output.header.stamp) - stamp_ns(imu.header.stamp)) < 200_000_000
        rows = list(point_cloud2.read_points(output, field_names=['offset_time', 'timestamp']))
        assert int(rows[1][0]) == 90_000_000
        assert float(rows[1][1]) - float(rows[0][1]) == pytest.approx(0.09, abs=1e-6)
        imu_pub.publish(imu)
        spin_until(executor, lambda: node.stats['imu']['rejected'] == 1)
        assert node.stats['imu']['published'] == 1
        assert 'not increasing' in node.stats['imu']['last_error']
        topics = dict(probe.get_topic_names_and_types())
        assert '/cmd_vel' not in topics
        assert '/tf' not in topics
    finally:
        executor.shutdown()
        node.destroy_node()
        probe.destroy_node()
        context.shutdown()


def test_serialized_livox_subscription_preserves_points_and_frame():
    context = Context()
    rclpy.init(context=context)
    executor = SingleThreadedExecutor(context=context)
    node = InputNode(context=context, parameter_overrides=[
        Parameter('lidar_topic', value='/test_cdr/raw_lidar'),
        Parameter('lidar_output', value='/test_cdr/lidar'),
    ])
    probe = Node('cdr_probe', context=context)
    executor.add_node(node)
    executor.add_node(probe)
    received = []
    publisher = probe.create_publisher(CustomMsg, '/test_cdr/raw_lidar', 10)
    probe.create_subscription(PointCloud2, '/test_cdr/lidar', received.append, qos_profile_sensor_data)
    try:
        spin_until(executor, lambda: publisher.get_subscription_count() and node.lidar_pub.get_subscription_count())
        message = CustomMsg()
        message.header.frame_id = 'mid70_link'
        message.timebase = 1_000_000_000
        message.point_num = 10000
        message.points = [CustomPoint(offset_time=index * 1000, x=1.0, y=2.0, z=3.0,
                                      reflectivity=42, tag=0, line=0) for index in range(10000)]
        publisher.publish(message)
        spin_until(executor, lambda: bool(received))
        assert received[0].width == 10000
        assert received[0].header.frame_id == 'mid70_link'
        assert node.stats['lidar']['rejected'] == 0
        message.timebase += 100_000_000
        message.header.frame_id = 'wrong_frame'
        publisher.publish(message)
        spin_until(executor, lambda: node.stats['lidar']['rejected'] == 1)
        assert 'frame' in node.stats['lidar']['last_error']
    finally:
        executor.shutdown()
        node.destroy_node()
        probe.destroy_node()
        context.shutdown()
