"""Unit tests for FeatureTracker module."""

import numpy as np
import cv2
import pytest

from slam_mapping.feature_tracker import FeatureTracker


def create_pattern_frame(shift_x: int = 0, shift_y: int = 0) -> np.ndarray:
    """Creates a frame with corners shifted by (shift_x, shift_y)."""
    frame = np.zeros((360, 640, 3), dtype=np.uint8)
    for x in range(50, 600, 50):
        for y in range(50, 320, 50):
            pt = (x + shift_x, y + shift_y)
            cv2.circle(frame, pt, 6, (255, 255, 255), -1)
            cv2.drawMarker(frame, pt, (0, 0, 0), markerType=cv2.MARKER_CROSS, markerSize=6, thickness=2)
    return frame


def test_feature_tracker_initialization():
    tracker = FeatureTracker(max_features=100)
    frame1 = create_pattern_frame(0, 0)
    prev_pts, curr_pts, track_ids, status = tracker.track(frame1)

    assert status == "INITIALIZED"
    assert len(prev_pts) == 0
    assert len(curr_pts) == 0
    assert tracker.prev_pts is not None
    assert len(tracker.prev_pts) > 10


def test_feature_tracker_motion():
    tracker = FeatureTracker(max_features=150, min_features_threshold=30)
    frame1 = create_pattern_frame(0, 0)
    tracker.track(frame1)

    # Shift features by 3 pixels to the right
    frame2 = create_pattern_frame(3, 0)
    prev_pts, curr_pts, track_ids, status = tracker.track(frame2)

    assert "TRACKING_OK" in status or "REPLENISHED" in status
    assert len(curr_pts) > 10
    assert len(prev_pts) == len(curr_pts)

    # Displacement should be approximately (+3, 0)
    displacements = curr_pts - prev_pts
    mean_dx = np.mean(displacements[:, 0])
    mean_dy = np.mean(displacements[:, 1])

    assert abs(mean_dx - 3.0) < 0.5
    assert abs(mean_dy) < 0.5


def test_feature_tracker_reset():
    tracker = FeatureTracker()
    frame = create_pattern_frame(0, 0)
    tracker.track(frame)
    assert tracker.prev_gray is not None

    tracker.reset()
    assert tracker.prev_gray is None
    assert tracker.prev_pts is None
