"""Feature Tracking module for NIDAR AirMouse.

Implements high-performance, CPU-optimized temporal feature tracking using
Shi-Tomasi (Good Features to Track) and Lucas-Kanade pyramidal optical flow
with bidirectional consistency verification and adaptive replenishment.
"""

from typing import Tuple, Optional
import cv2
import numpy as np


class FeatureTracker:
    """Tracks visual features across consecutive frames with bidirectional check."""

    def __init__(
        self,
        max_features: int = 150,
        min_features_threshold: int = 60,
        quality_level: float = 0.01,
        min_distance: float = 12.0,
        win_size: Tuple[int, int] = (15, 15),
        max_level: int = 2,
        fb_threshold: float = 1.0,
    ):
        """Initialize the feature tracker.

        Args:
            max_features: Maximum number of features to track simultaneously (150 for CPU real-time).
            min_features_threshold: Replenish features if tracked count drops below this.
            quality_level: Parameter characterizing minimal accepted quality of corners.
            min_distance: Minimum distance between detected corners (in pixels).
            win_size: Size of search window at each pyramid level for Lucas-Kanade.
            max_level: 0-based maximal pyramid level number for Lucas-Kanade.
            fb_threshold: Forward-backward consistency threshold in pixels.
        """
        self.max_features = max_features
        self.min_features_threshold = min_features_threshold
        self.quality_level = quality_level
        self.min_distance = min_distance
        self.win_size = win_size
        self.max_level = max_level
        self.fb_threshold = fb_threshold

        self.lk_params = dict(
            winSize=self.win_size,
            maxLevel=self.max_level,
            criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 15, 0.02),
        )

        self.prev_gray: Optional[np.ndarray] = None
        self.prev_pts: Optional[np.ndarray] = None  # Shape (N, 1, 2)
        self.track_ids: Optional[np.ndarray] = None
        self._next_track_id = 0

    def reset(self) -> None:
        """Reset tracking state."""
        self.prev_gray = None
        self.prev_pts = None
        self.track_ids = None
        self._next_track_id = 0

    def detect_features(self, gray: np.ndarray, mask: Optional[np.ndarray] = None) -> np.ndarray:
        """Detect new Shi-Tomasi corners."""
        pts = cv2.goodFeaturesToTrack(
            gray,
            maxCorners=self.max_features,
            qualityLevel=self.quality_level,
            minDistance=self.min_distance,
            mask=mask,
        )
        if pts is None:
            return np.empty((0, 1, 2), dtype=np.float32)
        return pts.astype(np.float32)

    def track(
        self, frame_bgr: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, str]:
        """Track features from previous frame to current frame.

        Args:
            frame_bgr: Current video frame (BGR format).

        Returns:
            Tuple of:
            - matched_prev_pts: (N, 2) points in previous frame
            - matched_curr_pts: (N, 2) points in current frame
            - track_ids: (N,) unique track IDs
            - status_message: Diagnostic string (e.g., 'TRACKING_OK', 'REINITIALIZED', 'INSUFFICIENT_FEATURES')
        """
        curr_gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)

        # Initial frame
        if self.prev_gray is None or self.prev_pts is None or len(self.prev_pts) == 0:
            new_pts = self.detect_features(curr_gray)
            self.prev_gray = curr_gray
            self.prev_pts = new_pts
            self.track_ids = np.arange(self._next_track_id, self._next_track_id + len(new_pts), dtype=np.int32)
            self._next_track_id += len(new_pts)
            return (
                np.empty((0, 2), dtype=np.float32),
                np.empty((0, 2), dtype=np.float32),
                np.empty((0,), dtype=np.int32),
                "INITIALIZED",
            )

        # 1. Forward LK Optical Flow
        curr_pts, status, _ = cv2.calcOpticalFlowPyrLK(
            self.prev_gray, curr_gray, self.prev_pts, None, **self.lk_params
        )

        # 2. Backward LK Optical Flow for verification
        prev_pts_back, status_back, _ = cv2.calcOpticalFlowPyrLK(
            curr_gray, self.prev_gray, curr_pts, None, **self.lk_params
        )

        # 3. Filter valid points with Forward-Backward consistency
        if curr_pts is not None and prev_pts_back is not None:
            fb_err = np.linalg.norm(self.prev_pts - prev_pts_back, axis=2).ravel()
            valid_mask = (status.ravel() == 1) & (status_back.ravel() == 1) & (fb_err < self.fb_threshold)
        else:
            valid_mask = np.zeros(len(self.prev_pts), dtype=bool)

        matched_prev = self.prev_pts[valid_mask].reshape(-1, 2)
        matched_curr = curr_pts[valid_mask].reshape(-1, 2)
        matched_ids = self.track_ids[valid_mask] if self.track_ids is not None else np.arange(len(matched_prev))

        num_tracked = len(matched_curr)
        status_msg = "TRACKING_OK"

        # 4. Check if replenishment is needed
        if num_tracked < self.min_features_threshold:
            # Create exclusion mask around existing tracked points
            h, w = curr_gray.shape
            mask = np.full((h, w), 255, dtype=np.uint8)
            for pt in matched_curr:
                cv2.circle(mask, (int(pt[0]), int(pt[1])), int(self.min_distance), 0, -1)

            # Detect additional features
            needed = max(0, self.max_features - num_tracked)
            if needed > 0:
                new_pts = cv2.goodFeaturesToTrack(
                    curr_gray,
                    maxCorners=needed,
                    qualityLevel=self.quality_level,
                    minDistance=self.min_distance,
                    mask=mask,
                )
                if new_pts is not None and len(new_pts) > 0:
                    new_pts = new_pts.astype(np.float32)
                    new_ids = np.arange(self._next_track_id, self._next_track_id + len(new_pts), dtype=np.int32)
                    self._next_track_id += len(new_pts)

                    combined_pts = np.vstack([matched_curr.reshape(-1, 1, 2), new_pts])
                    combined_ids = np.concatenate([matched_ids, new_ids])
                else:
                    combined_pts = matched_curr.reshape(-1, 1, 2)
                    combined_ids = matched_ids
            else:
                combined_pts = matched_curr.reshape(-1, 1, 2)
                combined_ids = matched_ids

            status_msg = f"REPLENISHED ({num_tracked} -> {len(combined_pts)})"
            self.prev_pts = combined_pts
            self.track_ids = combined_ids
        else:
            self.prev_pts = matched_curr.reshape(-1, 1, 2)
            self.track_ids = matched_ids

        self.prev_gray = curr_gray

        if num_tracked < 10:
            status_msg = "TRACKING_FAILED_LOW_FEATURES"

        return matched_prev, matched_curr, matched_ids, status_msg
