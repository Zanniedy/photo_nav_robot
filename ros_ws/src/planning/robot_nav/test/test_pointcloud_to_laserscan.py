import importlib.util
import math
from pathlib import Path
import struct
import time
from types import SimpleNamespace

import rclpy
from rclpy.context import Context
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2, PointField

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'pointcloud_to_laserscan_direct.py'
spec = importlib.util.spec_from_file_location('pointcloud_to_laserscan_direct', SCRIPT)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


def _pack_xyz_cloud(points: list[tuple[float, float, float]], frame_id: str = 'mid70_link') -> PointCloud2:
    msg = PointCloud2()
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = len(points)
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 16  # 12 bytes xyz + 4 bytes padding (matches real MID-70 / PointCloud2 stride)
    msg.row_step = msg.point_step * len(points)
    msg.is_dense = True
    msg.data = b''.join(struct.pack('<ffff', x, y, z, 10.0) for x, y, z in points)
    return msg


def test_extrinsic_leveling_removes_floor_and_projects_real_obstacles_fast():
    ctx = Context()
    rclpy.init(context=ctx)
    node = mod.DirectPointCloudToLaserScan(
        context=ctx,
        parameter_overrides=[
            Parameter('output_frame', value='base_link'),
            Parameter('min_height', value=0.18),
            Parameter('max_height', value=1.40),
            Parameter('min_range', value=0.30),
            Parameter('max_range', value=12.0),
            Parameter('extrinsic_translation', value=[0.0, 0.0, 1.20]),
            Parameter('extrinsic_quaternion_xyzw', value=[0.0, 0.0, 0.0, 1.0]),
        ],
    )
    scans = []
    node.publisher = SimpleNamespace(publish=lambda m: scans.append(m))
    try:
        # 9000 floor points at z_lidar = -1.20 (z_base = 0.0) + 500 ceiling points at z_lidar = +0.50 (z_base = 1.70)
        pts = [(2.0 + (i % 50) * 0.05, ((i % 40) - 20) * 0.05, -1.20) for i in range(9000)]
        pts.extend((3.0, (i - 250) * 0.01, 0.50) for i in range(500))

        t0 = time.perf_counter()
        node.cloud_callback(_pack_xyz_cloud(pts))
        elapsed_ms = (time.perf_counter() - t0) * 1000.0

        assert len(scans) == 1
        assert scans[0].header.frame_id == 'base_link'
        # Every single floor and ceiling point must be filtered out!
        assert sum(math.isfinite(r) for r in scans[0].ranges) == 0
        assert elapsed_ms < 40.0

        # Add a real wall point at x=2.5, y=0.0, z_lidar=-0.50 -> z_base=+0.70m
        pts.append((2.5, 0.0, -0.50))
        node.cloud_callback(_pack_xyz_cloud(pts))
        finite = [r for r in scans[-1].ranges if math.isfinite(r)]
        assert len(finite) == 1
        assert abs(finite[0] - 2.5) < 1e-3
    finally:
        node.destroy_node()
        ctx.shutdown()
