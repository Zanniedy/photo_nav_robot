import importlib.util
from pathlib import Path

import numpy as np


module_path = Path(__file__).resolve().parents[1] / "scripts/xfeat_tracks.py"
spec = importlib.util.spec_from_file_location("xfeat_tracks", module_path)
tracks = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tracks)


def test_mutual_matching_handles_empty_input():
    assert tracks.mutual_matches(np.empty((0, 2)), np.eye(2)).shape == (0, 2)


def test_mutual_matching_is_unique_and_preserves_permutation():
    matches = tracks.mutual_matches(np.eye(3), np.eye(3)[[2, 0, 1]])
    np.testing.assert_array_equal(matches, [[0, 1], [1, 2], [2, 0]])


def test_mutual_matching_rejects_ambiguous_duplicate():
    matches = tracks.mutual_matches(np.array([[1.0, 0.0], [1.0, 0.0]]), np.eye(2))
    np.testing.assert_array_equal(matches, [[0, 0]])


def test_mutual_matching_applies_similarity_threshold():
    assert tracks.mutual_matches(np.eye(2), -np.eye(2)).shape == (0, 2)


def test_track_identity_and_age_survive_matching():
    identifiers, ages, next_identifier = tracks.assign_tracks(
        np.array([10, 11]), np.array([3, 4]), np.array([[1, 0]]), 3, 20)
    np.testing.assert_array_equal(identifiers, [11, 21, 22])
    np.testing.assert_array_equal(ages, [5, 1, 1])
    assert next_identifier == 23


def test_geometry_does_not_accept_unsupported_matches():
    matches = tracks.geometric_matches(np.zeros((7, 2), np.float32), np.zeros((7, 2), np.float32),
                                      np.column_stack((np.arange(7), np.arange(7))), np.eye(3), np.zeros(5), 1.5)
    assert matches.shape == (0, 2)


def test_replenishment_keeps_existing_tracks_and_separates_points():
    pixels, identifiers, ages, next_identifier = tracks.replenish_tracks(
        np.array([[20.0, 20.0]], np.float32), np.array([5]), np.array([8]),
        np.array([[21.0, 20.0], [100.0, 100.0]], np.float32), 10, (480, 640), 192)
    np.testing.assert_array_equal(identifiers, [5, 10])
    np.testing.assert_array_equal(ages, [8, 1])
    assert len(pixels) == 2
    assert next_identifier == 11


def test_replenishment_enforces_budget():
    pixels, _, _, _ = tracks.replenish_tracks(
        np.empty((0, 2), np.float32), np.empty(0, np.int64), np.empty(0, np.int64),
        np.array([[20.0, 20.0], [100.0, 100.0]], np.float32), 0, (480, 640), 1)
    assert len(pixels) == 1


def test_klt_handles_empty_history():
    result = tracks.klt_tracks(None, np.zeros((480, 640), np.uint8), np.empty((0, 2), np.float32),
                              np.empty(0, np.int64), np.empty(0, np.int64), np.eye(3), np.zeros(5), 1.5)
    assert result[0].shape == (0, 2)
    assert result[3] == 0
