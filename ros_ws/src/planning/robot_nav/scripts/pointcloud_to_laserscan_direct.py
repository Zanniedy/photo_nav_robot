#!/usr/bin/python3

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from sensor_msgs_py import point_cloud2


def _quat_to_rot_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-9:
        return np.eye(3, dtype=np.float32)
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    return np.array([
        [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
        [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
        [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
    ], dtype=np.float32)


def _extract_xyz_numpy(cloud: PointCloud2) -> np.ndarray:
    total = int(cloud.width) * int(cloud.height)
    if total <= 0 or len(cloud.data) < total * int(cloud.point_step):
        return np.empty((0, 3), dtype=np.float32)

    field_map = {f.name: f for f in cloud.fields}
    if (
        not cloud.is_bigendian
        and all(k in field_map for k in ('x', 'y', 'z'))
        and all(field_map[k].datatype == PointField.FLOAT32 for k in ('x', 'y', 'z'))
    ):
        dtype = np.dtype({
            'names': ['x', 'y', 'z'],
            'formats': ['<f4', '<f4', '<f4'],
            'offsets': [field_map['x'].offset, field_map['y'].offset, field_map['z'].offset],
            'itemsize': int(cloud.point_step),
        })
        arr = np.frombuffer(cloud.data, dtype=dtype, count=total)
        xyz = np.column_stack((arr['x'], arr['y'], arr['z']))
        valid = np.isfinite(xyz).all(axis=1)
        return xyz[valid]

    pts = [
        (float(p[0]), float(p[1]), float(p[2]))
        for p in point_cloud2.read_points(cloud, field_names=('x', 'y', 'z'), skip_nans=True)
    ]
    if not pts:
        return np.empty((0, 3), dtype=np.float32)
    return np.asarray(pts, dtype=np.float32)


class DirectPointCloudToLaserScan(Node):
    def __init__(self, *, context=None, parameter_overrides=None):
        super().__init__(
            'direct_pointcloud_to_laserscan',
            context=context,
            parameter_overrides=parameter_overrides,
        )
        self.input_topic = self.declare_parameter(
            'input_topic', '/zhao_lio_x5/points/optimized').value
        self.output_topic = self.declare_parameter('output_topic', '/scan_direct').value
        self.output_frame = str(self.declare_parameter('output_frame', '').value).strip()
        self.angle_min = float(self.declare_parameter('angle_min', -math.pi).value)
        self.angle_max = float(self.declare_parameter('angle_max', math.pi).value)
        self.angle_increment = float(self.declare_parameter(
            'angle_increment', math.radians(0.5)).value)
        self.min_range = float(self.declare_parameter('min_range', 0.30).value)
        self.max_range = float(self.declare_parameter('max_range', 10.0).value)
        self.min_height = float(self.declare_parameter('min_height', 0.18).value)
        self.max_height = float(self.declare_parameter('max_height', 1.40).value)
        self.publish_period = float(self.declare_parameter('diagnostic_period', 5.0).value)

        ext_t = list(self.declare_parameter('extrinsic_translation', [0.0, 0.0, 0.0]).value)
        ext_q = list(
            self.declare_parameter('extrinsic_quaternion_xyzw', [0.0, 0.0, 0.0, 1.0]).value
        )
        self._has_extrinsic = bool(self.output_frame) and len(ext_t) == 3 and len(ext_q) == 4
        if self._has_extrinsic:
            self._ext_R_T = _quat_to_rot_matrix(
                float(ext_q[0]), float(ext_q[1]), float(ext_q[2]), float(ext_q[3])
            ).T.copy()
            self._ext_t = np.asarray(ext_t, dtype=np.float32)
        else:
            self._ext_R_T = None
            self._ext_t = None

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
        self.published_scans = 0
        self.last_diagnostic = self.get_clock().now()

        frame_desc = self.output_frame if self._has_extrinsic else '原始雷达系'
        self.get_logger().info(
            f'[激光投影] {self.input_topic} -> {self.output_topic} (参考系={frame_desc}), '
            f'{self.scan_size} 格 ({math.degrees(self.angle_increment):.2f}°), '
            f'高度截取 [{self.min_height:.2f}, {self.max_height:.2f}] m')

    def cloud_callback(self, cloud: PointCloud2) -> None:
        xyz = _extract_xyz_numpy(cloud)
        total_points = int(len(xyz))
        ranges = np.full(self.scan_size, np.inf, dtype=np.float32)
        selected_points = 0

        if total_points > 0:
            if self._has_extrinsic:
                xyz = xyz @ self._ext_R_T + self._ext_t
            z = xyz[:, 2]
            mask_z = (z >= self.min_height) & (z <= self.max_height)
            pts = xyz[mask_z]
            if len(pts) > 0:
                dists = np.hypot(pts[:, 0], pts[:, 1])
                mask_r = (dists >= self.min_range) & (dists <= self.max_range)
                pts = pts[mask_r]
                dists = dists[mask_r]
                if len(pts) > 0:
                    angles = np.arctan2(pts[:, 1], pts[:, 0])
                    bins = np.floor((angles - self.angle_min) / self.angle_increment).astype(
                        np.int32
                    )
                    valid_bins = (bins >= 0) & (bins < self.scan_size)
                    bins = bins[valid_bins]
                    dists = dists[valid_bins]
                    selected_points = int(len(dists))
                    if selected_points > 0:
                        np.minimum.at(ranges, bins, dists)

        scan = LaserScan()
        scan.header.stamp = cloud.header.stamp
        scan.header.frame_id = self.output_frame if self._has_extrinsic else cloud.header.frame_id
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = self.angle_increment
        scan.time_increment = 0.0
        scan.scan_time = 0.0
        scan.range_min = self.min_range
        scan.range_max = self.max_range
        scan.ranges = ranges.tolist()
        self.publisher.publish(scan)

        self.published_scans += 1
        now = self.get_clock().now()
        if (now - self.last_diagnostic).nanoseconds >= self.publish_period * 1e9:
            occupied_bins = int(np.isfinite(ranges).sum())
            self.get_logger().info(
                f'[激光投影] 帧={self.published_scans} 总点={total_points} '
                f'非地面障碍点={selected_points} 占用扇区={occupied_bins}/{self.scan_size}')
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
