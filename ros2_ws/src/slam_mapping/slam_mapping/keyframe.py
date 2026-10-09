"""Keyframe representation and management for NIDAR AirMouse Visual SLAM.

Manages temporal keyframes selected based on parallax displacement and feature distribution.
"""

from typing import Dict, Any, List, Optional
import numpy as np


class Keyframe:
    """Represents a keyframe in the Visual SLAM pose graph."""

    def __init__(
        self,
        frame_id: int,
        timestamp: float,
        R_wc: np.ndarray,
        t_wc: np.ndarray,
        points_2d: np.ndarray,
        track_ids: np.ndarray,
        descriptors: Optional[np.ndarray] = None,
    ):
        """Initialize a Keyframe.

        Args:
            frame_id: Monotonic frame identifier.
            timestamp: Video capture timestamp in seconds.
            R_wc: 3x3 camera-to-world rotation matrix.
            t_wc: 3x1 camera position in world coordinates.
            points_2d: (N, 2) feature coordinates observed in this frame.
            track_ids: (N,) track identifiers corresponding to points_2d.
            descriptors: Optional (N, 32) ORB descriptors for loop closure.
        """
        self.frame_id = frame_id
        self.timestamp = timestamp
        self.R_wc = R_wc.copy()
        self.t_wc = t_wc.copy()
        self.points_2d = points_2d.copy()
        self.track_ids = track_ids.copy()
        self.descriptors = descriptors.copy() if descriptors is not None else None

        # Triangulated 3D landmark points associated with this keyframe (track_id -> 3D point)
        self.landmarks_3d: Dict[int, np.ndarray] = {}

    def get_projection_matrix(self, K: np.ndarray) -> np.ndarray:
        """Compute 3x4 camera projection matrix P = K * [R_cw | t_cw]."""
        R_cw = self.R_wc.T
        t_cw = -R_cw @ self.t_wc
        T_cw = np.hstack([R_cw, t_cw])
        return K @ T_cw


class KeyframeManager:
    """Decides when to spawn new keyframes based on parallax and feature count."""

    def __init__(
        self,
        min_parallax_px: float = 20.0,
        min_frame_interval: int = 5,
        max_frame_interval: int = 40,
    ):
        self.min_parallax_px = min_parallax_px
        self.min_frame_interval = min_frame_interval
        self.max_frame_interval = max_frame_interval

        self.keyframes: List[Keyframe] = []
        self.last_keyframe_frame_id = -100

    def should_insert_keyframe(
        self,
        frame_id: int,
        matched_prev: np.ndarray,
        matched_curr: np.ndarray,
        inlier_count: int,
    ) -> bool:
        """Evaluate if current frame qualifies as a new keyframe."""
        if len(self.keyframes) == 0:
            return True

        frames_since_last = frame_id - self.last_keyframe_frame_id
        if frames_since_last < self.min_frame_interval:
            return False

        # Regular keyframe interval to guarantee multi-view baseline
        if frames_since_last >= 12:
            return True

        if len(matched_curr) == 0:
            return False

        # Check frame-to-frame optical flow motion
        displacements = np.linalg.norm(matched_curr - matched_prev, axis=1)
        mean_flow = float(np.mean(displacements))

        # If motion is significant (e.g. > 3.0 px) and enough frames elapsed
        return mean_flow >= 3.0

    def add_keyframe(self, keyframe: Keyframe) -> None:
        """Store newly created keyframe."""
        self.keyframes.append(keyframe)
        self.last_keyframe_frame_id = keyframe.frame_id

    def get_last_keyframe(self) -> Optional[Keyframe]:
        """Return most recent keyframe."""
        return self.keyframes[-1] if self.keyframes else None
