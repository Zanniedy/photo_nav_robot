import math

from sensor_msgs.msg import PointField
from sensor_msgs_py import point_cloud2


FIELDS = [
    PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
    PointField(name='offset_time', offset=16, datatype=PointField.UINT32, count=1),
    PointField(name='tag', offset=20, datatype=PointField.UINT8, count=1),
    PointField(name='line', offset=21, datatype=PointField.UINT8, count=1),
    PointField(name='timestamp', offset=24, datatype=PointField.FLOAT64, count=1),
]


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def set_stamp(stamp, nanoseconds):
    stamp.sec, stamp.nanosec = divmod(nanoseconds, 1_000_000_000)


def read_cloud(message, message_format, max_duration_ns, max_points):
    if message_format == 'livox_custom':
        if message.point_num != len(message.points):
            raise ValueError('Livox point_num does not match points')
        count = len(message.points)
        source_ns = int(message.timebase)
        rows = ((point.x, point.y, point.z, float(point.reflectivity),
                 int(point.offset_time), int(point.tag), int(point.line))
                for point in message.points)
    else:
        count = message.width * message.height
        source_ns = stamp_ns(message.header.stamp)
        if (message.point_step <= 0 or message.row_step < message.width * message.point_step
                or len(message.data) != message.row_step * message.height):
            raise ValueError('PointCloud2 buffer layout does not match dimensions')
        fields = {field.name: field for field in message.fields}
        if not {'x', 'y', 'z', 'offset_time'}.issubset(fields):
            raise ValueError('PointCloud2 requires x/y/z and uint32 offset_time in ns')
        if fields['offset_time'].datatype != PointField.UINT32:
            raise ValueError('offset_time must be UINT32 nanoseconds')
        for name in ('x', 'y', 'z', 'offset_time'):
            if fields[name].count != 1:
                raise ValueError('coordinate and time fields must be scalar')
        names = ['x', 'y', 'z', 'offset_time']
        names.extend(name for name in ('intensity', 'tag', 'line') if name in fields)
        rows = []
        if not 0 < count <= max_points:
            raise ValueError('invalid or excessive point count')
        for values in point_cloud2.read_points(message, field_names=names, skip_nans=False):
            point = dict(zip(names, values))
            rows.append((float(point['x']), float(point['y']), float(point['z']),
                         float(point.get('intensity', 0)), int(point['offset_time']),
                         int(point.get('tag', 0)), int(point.get('line', 0))))
    if not 0 < count <= max_points:
        raise ValueError('invalid or excessive point count')
    points = []
    duration_ns = 0
    for point in rows:
        if not all(math.isfinite(value) for value in point[:4]):
            raise ValueError('non-finite point')
        if not 0 <= point[4] <= max_duration_ns:
            raise ValueError('point offset outside configured scan duration')
        if not 0 <= point[5] <= 255 or not 0 <= point[6] <= 255:
            raise ValueError('invalid point tag/line')
        duration_ns = max(duration_ns, point[4])
        points.append(point)
    if len(points) != count:
        raise ValueError('point buffer does not match dimensions')
    return source_ns, points, duration_ns


def make_cloud(header, points):
    first_ns = stamp_ns(header.stamp)
    rows = [(point[0], point[1], point[2], point[3], point[4], point[5], point[6],
             (first_ns + point[4]) * 1e-9) for point in points]
    return point_cloud2.create_cloud(header, FIELDS, rows)
