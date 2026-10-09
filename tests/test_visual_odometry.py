"""Unit tests for VisualOdometry module."""

import numpy as np
import pytest

from slam_mapping.visual_odometry import VisualOdometry


def test_vo_initial_state():
    vo = VisualOdometry()
    pos = vo.get_current_position()
    assert pos == (0.0, 0.0, 0.0)
    traj = vo.get_trajectory()
    assert len(traj) == 1
    assert traj[0]["status"] == "INITIALIZED"


def test_vo_stationary_handling():
    vo = VisualOdometry(min_mean_flow_px=1.0)
    # Generate static points
    pts = np.array([[100.0, 100.0], [200.0, 100.0], [300.0, 200.0], [200.0, 250.0]] * 10, dtype=np.float32)
    success, mask, status, metrics = vo.process_frame(pts, pts, frame_id=1, timestamp=0.033)

    assert success is True
    assert status == "STATIONARY_CAMERA"
    assert vo.get_current_position() == (0.0, 0.0, 0.0)


def test_vo_forward_motion():
    # Simulate forward motion (outward optical expansion from center cx=320, cy=180)
    vo = VisualOdometry(fx=500.0, fy=500.0, cx=320.0, cy=180.0, min_inliers_count=15)

    np.random.seed(42)
    # 3D points in front of camera
    X = np.random.uniform(-1.0, 1.0, 60)
    Y = np.random.uniform(-0.8, 0.8, 60)
    Z = np.random.uniform(2.0, 6.0, 60)

    # Frame 1 projection
    u1 = 500.0 * X / Z + 320.0
    v1 = 500.0 * Y / Z + 180.0
    pts1 = np.column_stack([u1, v1]).astype(np.float32)

    # Move camera forward along +Z by 0.1
    Z2 = Z - 0.1
    u2 = 500.0 * X / Z2 + 320.0
    v2 = 500.0 * Y / Z2 + 180.0
    pts2 = np.column_stack([u2, v2]).astype(np.float32)

    success, mask, status, metrics = vo.process_frame(pts1, pts2, frame_id=1, timestamp=0.033)

    assert success is True
    assert metrics["inliers"] > 15
    assert status == "TRACKING_OK"

    pos = vo.get_current_position()
    # In camera frame convention, +Z is forward into scene
    assert pos[2] > 0.0, f"Expected forward +Z motion, got {pos}"
