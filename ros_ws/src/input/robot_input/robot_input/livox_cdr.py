import struct

import numpy as np
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header

from robot_input.cloud import FIELDS, stamp_ns


def read_livox_cdr(data, max_duration_ns, max_points):
    if len(data) < 16 or data[:2] not in (b'\x00\x00', b'\x00\x01'):
        raise ValueError('unsupported or truncated Livox CDR encapsulation')
    endian = '<' if data[1] == 1 else '>'
    seconds, nanoseconds, frame_length = struct.unpack_from(endian + 'iII', data, 4)
    if nanoseconds >= 1_000_000_000 or not 1 <= frame_length <= 1024:
        raise ValueError('invalid Livox CDR header')
    frame_end = 16 + frame_length
    if frame_end > len(data) or data[frame_end - 1] != 0:
        raise ValueError('truncated Livox CDR frame')
    frame = bytes(data[16:frame_end - 1]).decode('utf-8')
    position = 4 + ((frame_end - 4 + 7) // 8) * 8
    if position + 20 > len(data):
        raise ValueError('truncated Livox CDR metadata')
    source_ns, point_num = struct.unpack_from(endian + 'QI', data, position)
    count = struct.unpack_from(endian + 'I', data, position + 16)[0]
    if count != point_num:
        raise ValueError('Livox point_num does not match points')
    if not 0 < count <= max_points:
        raise ValueError('invalid or excessive point count')
    position += 20
    required = (count - 1) * 20 + 19
    if len(data) - position < required or len(data) - position > required + 3:
        raise ValueError('Livox CDR point buffer does not match dimensions')
    dtype = np.dtype({
        'names': ['offset_time', 'x', 'y', 'z', 'intensity', 'tag', 'line'],
        'formats': [endian + 'u4', endian + 'f4', endian + 'f4', endian + 'f4', 'u1', 'u1', 'u1'],
        'offsets': [0, 4, 8, 12, 16, 17, 18],
        'itemsize': 19,
    })
    points = np.ndarray((count,), dtype=dtype, buffer=data, offset=position, strides=(20,))
    if any(not np.isfinite(points[field]).all() for field in ('x', 'y', 'z')):
        raise ValueError('non-finite point')
    duration_ns = int(points['offset_time'].max())
    if duration_ns > max_duration_ns:
        raise ValueError('point offset outside configured scan duration')
    header = Header(frame_id=frame)
    header.stamp.sec = seconds
    header.stamp.nanosec = nanoseconds
    return header, source_ns, points, duration_ns


def point_buffer(header, points):
    dtype = np.dtype({
        'names': [field.name for field in FIELDS],
        'formats': ['<f4', '<f4', '<f4', '<f4', '<u4', 'u1', 'u1', '<f8'],
        'offsets': [field.offset for field in FIELDS],
        'itemsize': 32,
    })
    output = np.zeros(len(points), dtype=dtype)
    for field in ('x', 'y', 'z', 'intensity', 'offset_time', 'tag', 'line'):
        output[field] = points[field]
    output['timestamp'] = (points['offset_time'].astype(np.int64) + stamp_ns(header.stamp)) * 1e-9
    return output.tobytes()


def make_livox_cloud(header, points):
    return PointCloud2(header=header, height=1, width=len(points), fields=FIELDS,
                       is_bigendian=False, point_step=32, row_step=len(points) * 32,
                       data=point_buffer(header, points), is_dense=True)


def make_livox_cloud_cdr(header, points):
    data = bytearray(b'\x00\x01\x00\x00')

    def align():
        data.extend(b'\x00' * (-(len(data) - 4) % 4))

    def string(value):
        encoded = value.encode('utf-8') + b'\x00'
        align()
        data.extend(struct.pack('<I', len(encoded)))
        data.extend(encoded)

    data.extend(struct.pack('<iI', header.stamp.sec, header.stamp.nanosec))
    string(header.frame_id)
    align()
    data.extend(struct.pack('<III', 1, len(points), len(FIELDS)))
    for field in FIELDS:
        string(field.name)
        align()
        data.extend(struct.pack('<IB', field.offset, field.datatype))
        align()
        data.extend(struct.pack('<I', field.count))
    data.append(0)
    align()
    data.extend(struct.pack('<III', 32, len(points) * 32, len(points) * 32))
    data.extend(point_buffer(header, points))
    data.append(1)
    return bytes(data)
