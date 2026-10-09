"""Unit tests for Keyframe management."""

import numpy as np
import pytest

from slam_mapping.keyframe import Keyframe, KeyframeManager


def test_keyframe_creation():
    R = np.eye(3)
    t = np.zeros((3, 1))
    pts = np.array([[10, 20], [30, 40]], dtype=np.float32)
    tids = np.array([0, 1])

    kf = Keyframe(frame_id=1, timestamp=0.033, R_wc=R, t_wc=t, points_2d=pts, track_ids=tids)
    assert kf.frame_id == 1
    assert kf.timestamp == 0.033
    assert len(kf.points_2d) == 2


def test_keyframe_manager_insertion():
    mgr = KeyframeManager(min_parallax_px=15.0, min_frame_interval=5)

    # First frame should be accepted
    assert mgr.should_insert_keyframe(1, np.empty((0, 2)), np.empty((0, 2)), 0) is True

    R = np.eye(3)
    t = np.zeros((3, 1))
    kf1 = Keyframe(1, 0.033, R, t, np.zeros((10, 2)), np.arange(10))
    mgr.add_keyframe(kf1)

    # Immediate next frame should be rejected by min_frame_interval
    assert mgr.should_insert_keyframe(2, np.zeros((10, 2)), np.zeros((10, 2)), 30) is False

    # After min_frame_interval with high parallax (> 15 px)
    pts_prev = np.zeros((10, 2))
    pts_curr = np.full((10, 2), 20.0)  # ~28 px displacement
    assert mgr.should_insert_keyframe(7, pts_prev, pts_curr, 30) is True
