from types import SimpleNamespace

import pytest
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

from robot_input.cloud import FIELDS, make_cloud, read_cloud, set_stamp


def test_pointcloud_roundtrip_preserves_offsets_and_absolute_timestamps():
    header = Header(frame_id='mid70_link')
    set_stamp(header.stamp, 1_700_000_000_000_000_000)
    points = [(1.0, 2.0, 3.0, 12.0, 0, 0, 0),
              (4.0, 5.0, 6.0, 14.0, 90_000_000, 1, 2)]
    message = make_cloud(header, points)
    assert message.point_step == 32
    assert next(field for field in message.fields if field.name == 'timestamp').offset == 24
    source, decoded, duration = read_cloud(message, 'pointcloud2', 200_000_000, 100)
    assert source == 1_700_000_000_000_000_000
    assert decoded == points
    assert duration == 90_000_000
    timestamps = list(point_cloud2.read_points(message, field_names=['timestamp']))
    assert float(timestamps[1][0]) == pytest.approx(1_700_000_000.09, abs=1e-6)


def custom_message(offset=1000):
    point = SimpleNamespace(x=1.0, y=0.0, z=0.0, reflectivity=10,
                            offset_time=offset, tag=0, line=0)
    return SimpleNamespace(timebase=42, point_num=1, points=[point])


def test_livox_uses_timebase_not_header_or_receipt():
    source, points, duration = read_cloud(custom_message(), 'livox_custom', 200_000_000, 100)
    assert source == 42
    assert points[0][4] == duration == 1000


def test_livox_rejects_inconsistent_count():
    message = custom_message()
    message.point_num = 2
    with pytest.raises(ValueError, match='point_num'):
        read_cloud(message, 'livox_custom', 200_000_000, 100)


@pytest.mark.parametrize('offset', [-1, 300_000_000])
def test_rejects_invalid_point_times(offset):
    with pytest.raises(ValueError, match='offset'):
        read_cloud(custom_message(offset), 'livox_custom', 200_000_000, 100)


def test_rejects_nonfinite_coordinates():
    message = custom_message()
    message.points[0].x = float('nan')
    with pytest.raises(ValueError, match='non-finite'):
        read_cloud(message, 'livox_custom', 200_000_000, 100)


def test_rejects_pointcloud_without_point_times():
    message = point_cloud2.create_cloud(Header(), FIELDS[:3], [(1.0, 2.0, 3.0)])
    with pytest.raises(ValueError, match='requires'):
        read_cloud(message, 'pointcloud2', 200_000_000, 100)


def test_rejects_truncated_pointcloud_buffer():
    message = make_cloud(Header(), [(1.0, 2.0, 3.0, 1.0, 0, 0, 0)])
    message.data = message.data[:-1]
    with pytest.raises(ValueError, match='buffer layout'):
        read_cloud(message, 'pointcloud2', 200_000_000, 100)


def test_rejects_oversized_cloud_before_conversion():
    with pytest.raises(ValueError, match='count'):
        read_cloud(custom_message(), 'livox_custom', 200_000_000, 0)


def test_absolute_timestamp_field_is_float64():
    assert next(field for field in FIELDS if field.name == 'timestamp').datatype == 8
