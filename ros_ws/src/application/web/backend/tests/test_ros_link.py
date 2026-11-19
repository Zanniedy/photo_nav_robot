import pytest

pytest.importorskip("rclpy")
from ros_link import RosLink, face_tracks, person_distance, target_track


def test_person_distance():
    st = {"frame": "map", "tracks": [{"id": 1, "x": 3.0, "y": 4.0}, {"id": 2, "x": 1.0, "y": 0.0}]}
    assert person_distance(st, (0.0, 0.0, 0.0)) == 1.0
    assert person_distance({"frame": "map", "tracks": []}, (0, 0, 0)) is None
    assert person_distance(st, None) is None
    assert person_distance({**st, "frame": "odom"}, (0, 0, 0)) is None


def test_smoke_without_nav2():
    link = RosLink(nav_running=lambda: True, mapping=lambda: False, current_map_id=lambda: "office")
    try:
        assert link.current_map_id() == "office" and link.nav_running() and not link.mapping()
        assert link.pose() is None and link.loc_score() is None and link.nearest_person() is None
        got = []
        link.send_goal(1.0, 0.0, 0.0, lambda ok, msg: got.append((ok, msg)))
        assert got == [(False, "nav2 action server 不在线")]
        link.set_speed_limit(0.15)
        link.set_speed_limit(None)
        link.set_estop(False)
        link.cancel_goal()
    finally:
        link.shutdown()


def test_face_tracks_and_target_track():
    st = {"frame": "map", "tracks": [
        {"id": 1, "x": 3.0, "y": 0.0, "face_age": 0.5},
        {"id": 2, "x": 1.0, "y": 0.0, "face_age": 0.2, "target": True},
        {"id": 3, "x": 0.5, "y": 0.0, "face_age": None},
        {"id": 4, "x": 2.0, "y": 0.0, "face_age": 4.0}]}
    assert face_tracks(st, (0, 0, 0), 1.5) == [(2, 1.0), (1, 3.0)]
    assert target_track(st, (0, 0, 0)) == (2, 1.0)
    assert face_tracks({**st, "frame": "odom"}, (0, 0, 0), 1.5) == [] and target_track(st, None) is None
