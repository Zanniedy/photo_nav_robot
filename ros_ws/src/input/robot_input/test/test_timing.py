import pytest

from robot_input.timing import TimeMapper, TimeRejected


def test_imu_keeps_acquisition_stamp_and_applies_signed_correction():
    mapper = TimeMapper('preserve', correction_ns=-2_000_000)
    result = mapper.align(1_000_000_000, 1_010_000_000, 10_000_000)
    assert result.output_ns == 998_000_000
    assert result.received_ns == 1_010_000_000


def test_lidar_anchors_scan_end_not_start_to_receipt():
    mapper = TimeMapper('host_anchor')
    result = mapper.align(1_000_000, 10_000_000_000, 1_000_000, 90_000_000)
    assert result.output_ns == 9_910_000_000


def test_anchor_preserves_sensor_spacing_despite_receipt_jitter():
    mapper = TimeMapper('host_anchor')
    first = mapper.align(1_000_000, 10_000_000_000, 1_000_000, 90_000_000)
    second = mapper.align(101_000_000, 10_130_000_000, 131_000_000, 90_000_000)
    assert second.output_ns - first.output_ns == 100_000_000
    assert second.offset_ns == first.offset_ns


@pytest.mark.parametrize('stamp', [0, -1])
def test_rejects_missing_stamp(stamp):
    with pytest.raises(TimeRejected):
        TimeMapper('preserve').align(stamp, 1_000_000_000, 1)


@pytest.mark.parametrize('next_stamp', [999_000_000, 1_000_000_000])
def test_rejects_reordered_and_duplicate_samples(next_stamp):
    mapper = TimeMapper('preserve')
    mapper.align(1_000_000_000, 1_000_000_000, 1)
    with pytest.raises(TimeRejected, match='not increasing'):
        mapper.align(next_stamp, 1_010_000_000, 10_000_001)


def test_clock_jump_latches_fault_until_explicit_reset():
    mapper = TimeMapper('preserve')
    mapper.align(1_000_000_000, 1_000_000_000, 1)
    with pytest.raises(TimeRejected, match='clock jumped'):
        mapper.align(2_000_000_000, 2_000_000_000, 10_000_001)
    with pytest.raises(TimeRejected, match='clock jumped'):
        mapper.align(2_010_000_000, 2_010_000_000, 20_000_001)
    mapper.reset()
    assert mapper.align(2_020_000_000, 2_020_000_000, 30_000_001).output_ns == 2_020_000_000


@pytest.mark.parametrize('source', [1_000_000_000, 2_200_000_000])
def test_rejects_stale_and_future_imu(source):
    with pytest.raises(TimeRejected):
        TimeMapper('preserve').align(source, 2_000_000_000, 1)


def test_future_check_covers_last_point():
    with pytest.raises(TimeRejected, match='future'):
        TimeMapper('preserve').align(1_000_000_000, 1_000_000_000, 1, 200_000_000)


def test_invalid_sample_does_not_commit_anchor():
    mapper = TimeMapper('host_anchor', correction_ns=200_000_000)
    with pytest.raises(TimeRejected):
        mapper.align(1, 1_000_000_000, 1)
    assert mapper.anchor_ns is None


def test_reset_allows_device_restart():
    mapper = TimeMapper('host_anchor')
    mapper.align(1000, 1_000_000_000, 1)
    with pytest.raises(TimeRejected):
        mapper.align(1, 1_010_000_000, 10_000_001)
    mapper.reset()
    assert mapper.align(1, 1_020_000_000, 20_000_001).output_ns == 1_020_000_000


def test_invalid_mode():
    with pytest.raises(ValueError):
        TimeMapper('restamp_every_callback')
