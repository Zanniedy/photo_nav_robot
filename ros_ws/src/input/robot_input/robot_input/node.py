from copy import copy, deepcopy
import math
import struct
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import Imu, PointCloud2
from std_srvs.srv import Trigger
from std_msgs.msg import Header

from robot_input.cloud import make_cloud, read_cloud, set_stamp, stamp_ns
from robot_input.livox_cdr import make_livox_cloud_cdr, read_livox_cdr
from robot_input.timing import TimeMapper


class InputNode(Node):
    def __init__(self, **kwargs):
        super().__init__('robot_input', **kwargs)
        defaults = {
            'imu_topic': '/robot/imu', 'lidar_topic': '/sensors/raw/lidar',
            'imu_output': '/input/imu', 'lidar_output': '/input/lidar',
            'lidar_format': 'livox_custom',
            'livox_message_type': 'livox_interfaces/msg/CustomMsg',
            'imu_frame': 'imu_link', 'lidar_frame': 'mid70_link',
            'imu_time_mode': 'preserve', 'lidar_time_mode': 'host_anchor',
            'imu_time_offset_sec': 0.0, 'lidar_time_offset_sec': 0.0,
            'max_age_sec': 0.5, 'max_future_sec': 0.1,
            'clock_jump_sec': 0.25, 'max_scan_duration_sec': 0.2,
            'stale_timeout_sec': 1.0, 'max_points': 100000,
            'imu_queue_depth': 200, 'lidar_queue_depth': 10,
            'auto_recover_clock_jump': True,
            'auto_recover_consecutive_rejects': 5,
        }
        self.config = {name: self.declare_parameter(name, value).value
                       for name, value in defaults.items()}
        if self.config['lidar_format'] not in ('livox_custom', 'pointcloud2'):
            raise ValueError('unsupported lidar_format')
        for name in ('max_age_sec', 'max_future_sec', 'clock_jump_sec',
                     'max_scan_duration_sec', 'stale_timeout_sec'):
            if not math.isfinite(self.config[name]) or self.config[name] <= 0:
                raise ValueError(f'{name} must be finite and positive')
        if min(self.config[name] for name in
               ('max_points', 'imu_queue_depth', 'lidar_queue_depth')) <= 0:
            raise ValueError('point and queue limits must be positive')
        self.mappers = {}
        for stream in ('imu', 'lidar'):
            if not math.isfinite(self.config[f'{stream}_time_offset_sec']):
                raise ValueError('time correction must be finite')
            self.mappers[stream] = TimeMapper(
                self.config[f'{stream}_time_mode'],
                int(self.config[f'{stream}_time_offset_sec'] * 1e9),
                int(self.config['max_age_sec'] * 1e9),
                int(self.config['max_future_sec'] * 1e9),
                int(self.config['clock_jump_sec'] * 1e9))
        self.stats = {stream: {'received': 0, 'published': 0, 'rejected': 0,
                               'last_error': '', 'last_steady_ns': None,
                               'source_ns': 0, 'received_ns': 0, 'output_ns': 0,
                               'offset_ns': 0} for stream in self.mappers}
        self._consec_rejects = {stream: 0 for stream in self.mappers}
        self._last_auto_reset_ns = 0
        self.epoch = 0
        imu_qos = QoSProfile(depth=self.config['imu_queue_depth'],
                            reliability=ReliabilityPolicy.BEST_EFFORT)
        lidar_qos = QoSProfile(depth=self.config['lidar_queue_depth'],
                              reliability=ReliabilityPolicy.BEST_EFFORT)
        self.imu_pub = self.create_publisher(Imu, self.config['imu_output'], imu_qos)
        self.lidar_pub = self.create_publisher(PointCloud2, self.config['lidar_output'], lidar_qos)
        self.diagnostic_pub = self.create_publisher(DiagnosticArray, '/input/status', 10)
        self.imu_sub = self.create_subscription(Imu, self.config['imu_topic'], self.on_imu, imu_qos)
        lidar_type = PointCloud2
        if self.config['lidar_format'] == 'livox_custom':
            lidar_type = get_message(self.config['livox_message_type'])
        self.lidar_sub = self.create_subscription(
            lidar_type, self.config['lidar_topic'], self.on_lidar, lidar_qos,
            raw=(self.config['lidar_format'] == 'livox_custom'
                 and self.config['livox_message_type'] == 'livox_interfaces/msg/CustomMsg'))
        if self.imu_sub.topic_name == self.imu_pub.topic_name or self.lidar_sub.topic_name == self.lidar_pub.topic_name:
            raise ValueError('input and output topics must differ')
        self.reset_srv = self.create_service(Trigger, '/input/reset_time', self.reset_time)
        self.timer = self.create_timer(0.5, self.publish_status)
        self.get_logger().warning('Host-clock prototype: timestamps are approximate; extrinsics are not applied.')

    def reject(self, stream, error):
        self.stats[stream]['rejected'] += 1
        self.stats[stream]['last_error'] = str(error)
        self._consec_rejects[stream] += 1

    def record(self, stream, aligned, steady_ns):
        self.stats[stream].update(vars(aligned))
        self.stats[stream]['published'] += 1
        self.stats[stream]['last_steady_ns'] = steady_ns
        self.stats[stream]['last_error'] = ''
        self._consec_rejects[stream] = 0

    def _align_with_recovery(self, stream, source_ns, received_ns, steady_ns, duration_ns=0):
        try:
            return self.mappers[stream].align(source_ns, received_ns, steady_ns, duration_ns)
        except ValueError as error:
            if not self.config['auto_recover_clock_jump']:
                raise
            err_msg = str(error)
            is_clock_jump = 'host clock jumped' in err_msg
            recoverable = is_clock_jump or any(
                key in err_msg for key in ('stale', 'in the future', 'not increasing')
            )
            threshold = max(1, int(self.config['auto_recover_consecutive_rejects']))
            should_reset = is_clock_jump or (
                recoverable and (self._consec_rejects[stream] + 1) >= threshold
            )
            # 1s 最小重置间隔防止损坏数据引发高频重置
            if not should_reset or (steady_ns - self._last_auto_reset_ns) < 1_000_000_000:
                raise
            self._last_auto_reset_ns = steady_ns
            for mapper in self.mappers.values():
                mapper.reset()
            for key in self._consec_rejects:
                self._consec_rejects[key] = 0
            self.epoch += 1
            self.get_logger().warning(
                f'[robot_input] 检测到 {stream} 时间戳异常 ({err_msg})，'
                f'已自动重置时间锚点 (epoch={self.epoch}) 避免点云/IMU 假掉线锁死'
            )
            return self.mappers[stream].align(source_ns, received_ns, steady_ns, duration_ns)

    def on_imu(self, message):
        received_ns, steady_ns = self.get_clock().now().nanoseconds, time.monotonic_ns()
        self.stats['imu']['received'] += 1
        try:
            if message.header.frame_id != self.config['imu_frame']:
                raise ValueError('unexpected IMU frame; do not relabel without a transform')
            values = [getattr(vector, axis) for vector in
                      (message.angular_velocity, message.linear_acceleration)
                      for axis in ('x', 'y', 'z')]
            if not all(math.isfinite(value) for value in values):
                raise ValueError('non-finite IMU measurement')
            aligned = self._align_with_recovery('imu', stamp_ns(message.header.stamp), received_ns, steady_ns)
            output = copy(message)
            output.header = Header(frame_id=message.header.frame_id)
            set_stamp(output.header.stamp, aligned.output_ns)
            self.imu_pub.publish(output)
            self.record('imu', aligned, steady_ns)
        except (ValueError, OverflowError) as error:
            self.reject('imu', error)

    def on_lidar(self, message):
        received_ns, steady_ns = self.get_clock().now().nanoseconds, time.monotonic_ns()
        self.stats['lidar']['received'] += 1
        try:
            if isinstance(message, bytes):
                header, source_ns, points, duration_ns = read_livox_cdr(
                    message, int(self.config['max_scan_duration_sec'] * 1e9), self.config['max_points'])
                cloud_builder = make_livox_cloud_cdr
            else:
                header = deepcopy(message.header)
                source_ns, points, duration_ns = read_cloud(
                    message, self.config['lidar_format'],
                    int(self.config['max_scan_duration_sec'] * 1e9), self.config['max_points'])
                cloud_builder = make_cloud
            if header.frame_id != self.config['lidar_frame']:
                raise ValueError('unexpected lidar frame; do not relabel without a transform')
            aligned = self._align_with_recovery('lidar', source_ns, received_ns, steady_ns, duration_ns)
            set_stamp(header.stamp, aligned.output_ns)
            self.lidar_pub.publish(cloud_builder(header, points))
            self.record('lidar', aligned, steady_ns)
        except (ValueError, OverflowError, AssertionError, struct.error) as error:
            self.reject('lidar', error)

    def reset_time(self, request, response):
        for mapper in self.mappers.values():
            mapper.reset()
        for stats in self.stats.values():
            stats['last_steady_ns'] = None
            stats['last_error'] = ''
        self.epoch += 1
        response.success = True
        response.message = 'Input anchors reset; reset downstream estimator before consuming the new epoch.'
        return response

    def publish_status(self):
        message = DiagnosticArray()
        message.header.stamp = self.get_clock().now().to_msg()
        steady_ns = time.monotonic_ns()
        for stream, stats in self.stats.items():
            status = DiagnosticStatus(name=f'input/{stream}', hardware_id='mid70_chassis')
            last_ns = stats['last_steady_ns']
            stale = last_ns is None or steady_ns - last_ns > self.config['stale_timeout_sec'] * 1e9
            status.level = DiagnosticStatus.ERROR if stale or stats['last_error'] else DiagnosticStatus.WARN
            status.message = stats['last_error'] or ('no fresh input' if stale else 'approximate host time; not hardware synchronized')
            status.values = [KeyValue(key=key, value=str(value)) for key, value in stats.items()]
            status.values.append(KeyValue(key='epoch', value=str(self.epoch)))
            message.status.append(status)
        self.diagnostic_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = InputNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
