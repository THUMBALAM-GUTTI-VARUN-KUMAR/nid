"""Video Reader module for NIDAR AirMouse.

Provides robust, memory-efficient sequential reading from indoor video files
or live camera feeds with configurable downscaling and frame skipping.
"""

import os
import time
from typing import Optional, Tuple, Generator
import cv2
import numpy as np


class VideoReader:
    """Handles video decoding and frame preprocessing with CPU-friendly throttling."""

    def __init__(
        self,
        source: str,
        target_width: int = 640,
        target_height: int = 360,
        skip_frames: int = 0,
        max_fps: Optional[float] = None,
    ):
        """Initialize the video reader.

        Args:
            source: Path to video file or integer camera index (as string e.g. "0").
            target_width: Desired frame width in pixels.
            target_height: Desired frame height in pixels.
            skip_frames: Number of frames to skip between processed frames (decimation).
            max_fps: Maximum processing speed. If None or <= 0, process at full speed.
        """
        self.source = source
        self.target_width = target_width
        self.target_height = target_height
        self.skip_frames = max(0, skip_frames)
        self.max_fps = max_fps if (max_fps and max_fps > 0) else None

        self.cap: Optional[cv2.VideoCapture] = None
        self.total_frames = 0
        self.source_fps = 30.0
        self.frame_count = 0
        self.is_live = False
        self._last_frame_time = 0.0

        self._open()

    def _open(self) -> None:
        """Open the video capture source."""
        if str(self.source).isdigit():
            self.cap = cv2.VideoCapture(int(self.source))
            self.is_live = True
        else:
            if not os.path.exists(self.source):
                raise FileNotFoundError(f"Video file not found at: {self.source}")
            self.cap = cv2.VideoCapture(self.source)
            self.is_live = False

        if not self.cap.isOpened():
            raise RuntimeError(f"Failed to open video source: {self.source}")

        self.total_frames = int(self.cap.get(cv2.CAP_PROP_FRAME_COUNT))
        fps = self.cap.get(cv2.CAP_PROP_FPS)
        self.source_fps = fps if (fps and fps > 0) else 30.0
        self.frame_count = 0

    def restart(self) -> None:
        """Rewind video back to frame 0 for looping."""
        if self.cap is not None and not self.is_live:
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)

    def read_frame(self) -> Tuple[bool, Optional[np.ndarray], int, float]:
        """Read and preprocess the next frame.

        Returns:
            Tuple of (success, frame_bgr, frame_id, timestamp_seconds)
        """
        if self.cap is None or not self.cap.isOpened():
            return False, None, self.frame_count, 0.0

        # Frame skipping
        for _ in range(self.skip_frames):
            ret = self.cap.grab()
            if not ret:
                return False, None, self.frame_count, 0.0
            self.frame_count += 1

        ret, frame = self.cap.read()
        if not ret or frame is None:
            return False, None, self.frame_count, 0.0

        self.frame_count += 1
        timestamp = self.cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
        if timestamp <= 0:
            timestamp = self.frame_count / self.source_fps

        # Resize if dimensions differ
        h, w = frame.shape[:2]
        if (w != self.target_width or h != self.target_height) and (self.target_width > 0 and self.target_height > 0):
            frame = cv2.resize(frame, (self.target_width, self.target_height), interpolation=cv2.INTER_AREA)

        # Rate limiter if requested
        if self.max_fps:
            desired_interval = 1.0 / self.max_fps
            elapsed = time.time() - self._last_frame_time
            if elapsed < desired_interval:
                time.sleep(desired_interval - elapsed)
            self._last_frame_time = time.time()

        return True, frame, self.frame_count, timestamp

    def frames(self) -> Generator[Tuple[int, np.ndarray, float], None, None]:
        """Generator yielding (frame_id, frame_bgr, timestamp)."""
        while True:
            ret, frame, fid, ts = self.read_frame()
            if not ret or frame is None:
                break
            yield fid, frame, ts

    def release(self) -> None:
        """Release capture resources."""
        if self.cap is not None:
            self.cap.release()
            self.cap = None

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.release()
