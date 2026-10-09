"""Unit tests for VisualSLAM integrated system."""

import numpy as np
import pytest

from slam_mapping.visual_slam import VisualSLAM


def test_visual_slam_initialization():
    slam = VisualSLAM(fx=500.0, fy=500.0, cx=320.0, cy=180.0)
    assert slam.total_frames == 0
    assert len(slam.kf_manager.keyframes) == 0
    assert len(slam.global_map.landmarks) == 0


def test_visual_slam_frame_processing():
    slam = VisualSLAM()

    # Create synthetic frame
    frame = np.zeros((360, 640, 3), dtype=np.uint8)
    for x in range(100, 550, 40):
        for y in range(80, 280, 40):
            frame[y-2:y+2, x-2:x+2] = (255, 255, 255)

    success, mask, status, metrics = slam.process_frame(frame, frame_id=1, timestamp=0.033)

    assert status == "INITIALIZED"
    assert metrics["is_keyframe"] is False
    assert slam.total_frames == 1

    # Map image generation check
    map_img = slam.get_occupancy_grid_image(out_size=(200, 200))
    assert map_img.shape == (200, 200, 3)
