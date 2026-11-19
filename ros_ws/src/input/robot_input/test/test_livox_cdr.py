import struct

from livox_interfaces.msg import CustomMsg, CustomPoint
import pytest
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

from robot_input.cloud import set_stamp
from robot_input.livox_cdr import make_livox_cloud, make_livox_cloud_cdr, read_livox_cdr


def message_with_points(frame='mid70_link', count=2):
    message = CustomMsg()
    message.header.frame_id = frame
    set_stamp(message.header.stamp, 1_700_000_000_000_000_000)
    message.timebase = 1_000_000_000
    message.point_num = count
    message.points = [CustomPoint(offset_time=index * 1000, x=1.0, y=2.0, z=3.0,
                                  reflectivity=42, tag=7, line=1) for index in range(count)]
    return message


@pytest.mark.parametrize('frame', ['', 'a', 'imu', 'mid70_link', 'longer_lidar_frame'])
@pytest.mark.parametrize('count', [1, 2, 10000])
def test_cdr_matches_ros_serialization_and_cloud_contract(frame, count):
    message = message_with_points(frame, count)
    header, source, points, duration = read_livox_cdr(serialize_message(message), 200_000_000, 100000)
    assert header == message.header
    assert source == message.timebase
    assert duration == (count - 1) * 1000
    cloud = make_livox_cloud(header, points)
    serialized_cloud = make_livox_cloud_cdr(header, points)
    assert deserialize_message(serialized_cloud, PointCloud2) == cloud
    assert cloud.width == count
    assert cloud.point_step == 32
    assert cloud.row_step == count * 32
    rows = list(point_cloud2.read_points(cloud, skip_nans=False))
    last = tuple(rows[-1])
    assert last[:7] == (1.0, 2.0, 3.0, 42.0, (count - 1) * 1000, 7, 1)
    assert last[7] == pytest.approx(1_700_000_000 + duration * 1e-9, abs=1e-6)


@pytest.mark.parametrize('length', [0, 3, 15, 20, 40, 60, 86])
def test_cdr_rejects_truncation(length):
    data = serialize_message(message_with_points())
    with pytest.raises(ValueError):
        read_livox_cdr(data[:length], 200_000_000, 100000)


def test_cdr_rejects_bad_count_and_nonfinite_points():
    message = message_with_points()
    message.point_num = 3
    with pytest.raises(ValueError, match='point_num'):
        read_livox_cdr(serialize_message(message), 200_000_000, 100000)
    message.point_num = 2
    message.points[0].x = float('nan')
    with pytest.raises(ValueError, match='non-finite'):
        read_livox_cdr(serialize_message(message), 200_000_000, 100000)


def test_cdr_rejects_excess_count_and_duration():
    data = serialize_message(message_with_points())
    with pytest.raises(ValueError, match='count'):
        read_livox_cdr(data, 200_000_000, 1)
    with pytest.raises(ValueError, match='offset'):
        read_livox_cdr(data, 999, 100000)


def test_cdr_rejects_unsupported_encoding():
    data = bytearray(serialize_message(message_with_points()))
    data[1] = 3
    with pytest.raises(ValueError, match='encapsulation'):
        read_livox_cdr(bytes(data), 200_000_000, 100000)


def test_cdr_accepts_big_endian():
    data = b'\x00\x00\x00\x00' + struct.pack('>iII', 1, 2, 4) + b'abc\x00'
    data += struct.pack('>QIB3sI', 123, 1, 0, b'\x00' * 3, 1)
    data += struct.pack('>IfffBBB', 100, 1.0, 2.0, 3.0, 42, 7, 1)
    header, source, points, duration = read_livox_cdr(data, 200_000_000, 100000)
    assert header.frame_id == 'abc'
    assert source == 123
    assert duration == 100
    assert float(points['x'][0]) == 1.0
