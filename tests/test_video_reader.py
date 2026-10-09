"""Unit tests for VideoReader module."""

import os
import pytest
import numpy as np
import cv2

from slam_mapping.video_reader import VideoReader


@pytest.fixture
def dummy_video_file(tmp_path):
    video_path = str(tmp_path / "test_dummy.mp4")
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(video_path, fourcc, 30.0, (320, 240))
    for i in range(10):
        frame = np.full((240, 320, 3), i * 20, dtype=np.uint8)
        writer.write(frame)
    writer.release()
    return video_path


def test_video_reader_init(dummy_video_file):
    reader = VideoReader(dummy_video_file, target_width=160, target_height=120)
    assert reader.total_frames == 10
    assert reader.source_fps > 0
    reader.release()


def test_video_reader_read_frame(dummy_video_file):
    reader = VideoReader(dummy_video_file, target_width=160, target_height=120)
    ret, frame, fid, ts = reader.read_frame()
    assert ret is True
    assert frame is not None
    assert frame.shape == (120, 160, 3)
    assert fid == 1
    reader.release()


def test_video_reader_nonexistent_file():
    with pytest.raises(FileNotFoundError):
        _ = VideoReader("data/non_existent_file_12345.mp4")


def test_video_reader_iteration(dummy_video_file):
    reader = VideoReader(dummy_video_file, target_width=160, target_height=120)
    frames = list(reader.frames())
    assert len(frames) == 10
    reader.release()
