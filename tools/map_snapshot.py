#!/usr/bin/env python3
import argparse
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.parameter import parameter_value_to_python
from rcl_interfaces.srv import GetParameters
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
import yaml


def transient_qos():
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)


def stamp_value(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def xyz_points(cloud):
    fields = {field.name: field for field in cloud.fields}
    coordinates = []
    for name in ('x', 'y', 'z'):
        field = fields[name]
        if field.datatype != PointField.FLOAT32 or field.count != 1:
            raise ValueError('Snapshot PCD export requires scalar FLOAT32 XYZ')
        if field.offset + 4 > cloud.point_step:
            raise ValueError('Coordinate exceeds point record')
        coordinates.append(np.ndarray(
            (cloud.height, cloud.width), dtype='>f4' if cloud.is_bigendian else '<f4',
            buffer=cloud.data, offset=field.offset,
            strides=(cloud.row_step, cloud.point_step)).reshape(-1))
    return np.column_stack(coordinates).astype('<f4')


def write_pcd(path, points, stamp_ns):
    records = np.empty(len(points), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('timestamp', '<f8')])
    for axis, name in enumerate(('x', 'y', 'z')):
        records[name] = points[:, axis]
    records['timestamp'] = stamp_ns / 1e9
    header = (f'# timestamp_ns {stamp_ns}\n# timestamp field is map time, not point acquisition time\n'
              'VERSION .7\nFIELDS x y z timestamp\nSIZE 4 4 4 8\nTYPE F F F F\nCOUNT 1 1 1 1\n'
              f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
              f'POINTS {len(points)}\nDATA binary\n')
    path.write_bytes(header.encode('ascii') + records.tobytes())


def mapper_parameters(node, height_range):
    client = node.create_client(GetParameters, '/map_3d_to_2d/get_parameters')
    if not client.wait_for_service(timeout_sec=3.0):
        raise RuntimeError('Mapper parameter service unavailable; cannot save reproducible settings')
    names = ['input_topic', 'output_topic', 'resolution', 'padding', 'max_range',
             'occupancy_threshold', 'frame_id']
    future = client.call_async(GetParameters.Request(names=names))
    rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
    if not future.done() or future.result() is None:
        raise RuntimeError('Mapper parameter query timed out')
    parameters = {name: parameter_value_to_python(value)
                  for name, value in zip(names, future.result().values)}
    node.destroy_client(client)
    parameters.update(ground_z=height_range.z, z_min=height_range.x, z_max=height_range.y,
                      use_sim_time=False)
    return {'map_3d_to_2d': {'ros__parameters': parameters}}


def save_snapshot(node, args):
    received = {}
    topics = {'cloud': (PointCloud2, '/zhao_lio/map'),
              'grid': (OccupancyGrid, '/map2d'),
              'range': (Vector3, '/map_3d_to_2d/range'),
              'status': (String, '/map_3d_to_2d/status')}
    subscriptions = [node.create_subscription(
        message_type, topic, lambda message, key=key: received.update({key: message}), transient_qos())
        for key, (message_type, topic) in topics.items()]
    deadline = time.monotonic() + args.timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if len(received) != len(topics):
            continue
        cloud, grid = received['cloud'], received['grid']
        if (stamp_value(cloud.header) == stamp_value(grid.header) and
                cloud.header.frame_id == grid.header.frame_id):
            break
    else:
        raise RuntimeError(f'No matching cloud/grid snapshot; received {list(received)}')
    for subscription in subscriptions:
        node.destroy_subscription(subscription)
    cloud, grid, height_range = received['cloud'], received['grid'], received['range']
    points = xyz_points(cloud)
    if not len(points) or not np.isfinite(points).all():
        raise ValueError('Empty or non-finite map; not saved')
    cells = np.asarray(grid.data, dtype=np.int16).reshape(grid.info.height, grid.info.width)
    if not np.isin(cells, [-1, 0, 100]).all():
        raise ValueError('Only trinary grids can be exported losslessly to this PGM format')
    mapper_config = mapper_parameters(node, height_range)
    saved_at = datetime.now().astimezone()
    suffix = saved_at.strftime('%Y%m%d_%H%M%S_%f')
    directory = Path(args.output).resolve() / f'map_snapshot_{suffix}'
    directory.mkdir(parents=True, exist_ok=False)
    pcd = directory / f'map_3d_{suffix}.pcd'
    write_pcd(pcd, points, stamp_value(cloud.header))
    cloud_cdr = directory / f'cloud_{suffix}.cdr'
    grid_cdr = directory / f'grid_{suffix}.cdr'
    cloud_cdr.write_bytes(serialize_message(cloud))
    grid_cdr.write_bytes(serialize_message(grid))
    image = np.where(cells == 100, 0, np.where(cells == 0, 254, 205)).astype(np.uint8)
    pgm = directory / f'map_2d_{suffix}.pgm'
    pgm.write_bytes(f'P5\n{grid.info.width} {grid.info.height}\n255\n'.encode('ascii') +
                    np.flipud(image).tobytes())
    origin = grid.info.origin
    quaternion = origin.orientation
    yaw = math.atan2(2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                     1 - 2 * (quaternion.y ** 2 + quaternion.z ** 2))
    map_yaml = directory / f'map_2d_{suffix}.yaml'
    map_yaml.write_text(yaml.safe_dump({
        'image': pgm.name, 'mode': 'trinary', 'resolution': grid.info.resolution,
        'origin': [origin.position.x, origin.position.y, yaw],
        'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196,
    }, sort_keys=False))
    mapper_yaml = directory / 'mapper_saved.yaml'
    mapper_yaml.write_text(yaml.safe_dump(mapper_config, sort_keys=False))
    files = {'pcd': pcd.name, 'cloud_cdr': cloud_cdr.name, 'grid_cdr': grid_cdr.name,
             'pgm': pgm.name, 'map_yaml': map_yaml.name, 'mapper_config': mapper_yaml.name}
    metadata = {
        'saved_at': saved_at.isoformat(), 'ros_domain_id': os.environ.get('ROS_DOMAIN_ID', '0'),
        'frame_id': cloud.header.frame_id, 'cloud_stamp_ns': stamp_value(cloud.header),
        'grid_stamp_ns': stamp_value(grid.header), 'points': len(points),
        'xyz_min': points.min(axis=0).tolist(), 'xyz_max': points.max(axis=0).tolist(),
        'grid': {'width': grid.info.width, 'height': grid.info.height,
                 'resolution': grid.info.resolution,
                 'origin_xyz': [origin.position.x, origin.position.y, origin.position.z],
                 'occupied': int((cells == 100).sum()), 'free': int((cells == 0).sum()),
                 'unknown': int((cells == -1).sum())},
        'height_range': {'ground_z': height_range.z, 'z_min': height_range.x, 'z_max': height_range.y},
        'mapper_status': received['status'].data,
        'files': files,
        'sha256': {path.name: hashlib.sha256(path.read_bytes()).hexdigest()
                   for path in (pcd, cloud_cdr, grid_cdr, pgm, map_yaml, mapper_yaml)},
        'notes': ['PCD timestamp is the uniform map header time, not original per-point acquisition time.',
                  'Original ROS headers and full messages are retained in CDR files.',
                  'Height controls are sampled from a separate topic; avoid adjusting sliders while saving.',
                  'Occupancy projection is not a ray-traced navigable free-space map.'],
    }
    (directory / 'metadata.json').write_text(json.dumps(metadata, indent=2, ensure_ascii=False) + '\n')
    print(directory, flush=True)
    print(json.dumps(metadata, indent=2, ensure_ascii=False), flush=True)


def replay_snapshot(node, args):
    directory = Path(args.directory).resolve()
    metadata = json.loads((directory / 'metadata.json').read_text())
    filename = metadata['files']['cloud_cdr']
    payload = (directory / filename).read_bytes()
    if hashlib.sha256(payload).hexdigest() != metadata['sha256'][filename]:
        raise ValueError('Cloud checksum mismatch')
    cloud = deserialize_message(payload, PointCloud2)
    publisher = node.create_publisher(PointCloud2, '/zhao_lio/map', transient_qos())
    publisher.publish(cloud)
    timer = node.create_timer(1.0, lambda: publisher.publish(cloud))
    print(f'Publishing {cloud.width * cloud.height} points in {cloud.header.frame_id}; Ctrl-C to stop', flush=True)
    rclpy.spin(node)
    node.destroy_timer(timer)


def main():
    parser = argparse.ArgumentParser(description='Save matching LIO/2D maps, or republish a saved XYZ map.')
    commands = parser.add_subparsers(dest='command', required=True)
    save = commands.add_parser('save')
    save.add_argument('--output', default=str(Path(__file__).resolve().parents[1] / 'experiments/maps'))
    save.add_argument('--timeout', type=float, default=15.0)
    replay = commands.add_parser('replay')
    replay.add_argument('directory')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('map_snapshot_tool')
    try:
        if args.command == 'save':
            save_snapshot(node, args)
        else:
            replay_snapshot(node, args)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
