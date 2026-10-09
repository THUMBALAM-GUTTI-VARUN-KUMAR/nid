"""Visual Odometry module for NIDAR AirMouse.

Estimates relative camera motion (rotation and translation direction) from
monocular optical flow correspondences using the Essential Matrix and RANSAC.

NOTE ON SCALE AMBIGUITY:
In monocular vision without metric sensors (IMU, stereo baseline, or ground markers),
the recovered translation vector has unit norm (||t|| = 1).
All trajectory coordinates are relative / uncalibrated, NOT absolute meters.
"""

from typing import Dict, Any, List, Optional, Tuple
import numpy as np
import cv2


class VisualOdometry:
    """Monocular Visual Odometry estimator."""

    def __init__(
        self,
        fx: float = 500.0,
        fy: float = 500.0,
        cx: float = 320.0,
        cy: float = 180.0,
        ransac_prob: float = 0.999,
        ransac_threshold_px: float = 1.0,
        min_inliers_count: int = 25,
        min_inlier_ratio: float = 0.35,
        min_mean_flow_px: float = 0.8,
        step_scale: float = 0.05,
    ):
        """Initialize the Visual Odometry pipeline.

        Args:
            fx, fy: Focal lengths in pixels.
            cx, cy: Principal point coordinates in pixels.
            ransac_prob: Desired RANSAC confidence level.
            ransac_threshold_px: RANSAC epipolar distance threshold in pixels.
            min_inliers_count: Minimum RANSAC inliers to accept motion step.
            min_inlier_ratio: Minimum ratio of inliers to total tracked points.
            min_mean_flow_px: Minimum average pixel flow to compute translation (guards stationary frames).
            step_scale: Metric translation step scale per frame (default: 0.05m ~ 5cm for indoor drone).
        """
        self.K = np.array([
            [fx, 0.0, cx],
            [0.0, fy, cy],
            [0.0, 0.0, 1.0]
        ], dtype=np.float64)

        self.ransac_prob = ransac_prob
        self.ransac_threshold_px = ransac_threshold_px
        self.min_inliers_count = min_inliers_count
        self.min_inlier_ratio = min_inlier_ratio
        self.min_mean_flow_px = min_mean_flow_px
        self.step_scale = step_scale

        # Cumulative pose in World frame (Camera-to-World)
        # World convention: +X = Right, +Y = Down, +Z = Forward
        self.R_wc = np.eye(3, dtype=np.float64)
        self.t_wc = np.zeros((3, 1), dtype=np.float64)

        # Trajectory history: list of pose dicts
        self.trajectory: List[Dict[str, Any]] = []
        self.total_frames_processed = 0
        self.tracking_lost_count = 0

        # Initial pose at (0, 0, 0)
        self._record_pose(frame_id=0, timestamp=0.0, inliers=0, status="INITIALIZED")

    def reset(self) -> None:
        """Reset trajectory to origin."""
        self.R_wc = np.eye(3, dtype=np.float64)
        self.t_wc = np.zeros((3, 1), dtype=np.float64)
        self.trajectory.clear()
        self.total_frames_processed = 0
        self.tracking_lost_count = 0
        self._record_pose(frame_id=0, timestamp=0.0, inliers=0, status="RESET")

    def _record_pose(self, frame_id: int, timestamp: float, inliers: int, status: str) -> None:
        """Save pose to history."""
        self.trajectory.append({
            "frame_id": frame_id,
            "timestamp": timestamp,
            "x": float(self.t_wc[0, 0]),
            "y": float(self.t_wc[1, 0]),
            "z": float(self.t_wc[2, 0]),
            "R": self.R_wc.copy(),
            "inliers": inliers,
            "status": status,
            "scale_is_metric": False,
        })

    def process_frame(
        self,
        prev_pts: np.ndarray,
        curr_pts: np.ndarray,
        frame_id: int,
        timestamp: float,
    ) -> Tuple[bool, np.ndarray, str, Dict[str, Any]]:
        """Estimate camera pose update from matched 2D-2D correspondences.

        Args:
            prev_pts: (N, 2) matched points from previous frame.
            curr_pts: (N, 2) matched points from current frame.
            frame_id: Monotonic frame counter.
            timestamp: Frame timestamp in seconds.

        Returns:
            Tuple of:
            - success: True if pose successfully updated
            - inlier_mask: boolean mask for inlier points
            - status_msg: Diagnostic string
            - metrics: Dict with inlier count, flow magnitude, etc.
        """
        self.total_frames_processed += 1
        num_pts = len(curr_pts)

        empty_mask = np.zeros((num_pts,), dtype=bool)
        metrics = {
            "num_points": num_pts,
            "inliers": 0,
            "mean_flow": 0.0,
            "inlier_ratio": 0.0,
        }

        if num_pts < self.min_inliers_count:
            self.tracking_lost_count += 1
            status = f"TRACKING_LOST_LOW_FEATURES ({num_pts} < {self.min_inliers_count})"
            self._record_pose(frame_id, timestamp, 0, status)
            return False, empty_mask, status, metrics

        # Compute average optical flow magnitude
        displacements = curr_pts - prev_pts
        flow_mags = np.linalg.norm(displacements, axis=1)
        mean_flow = float(np.mean(flow_mags))
        metrics["mean_flow"] = mean_flow

        # If camera is stationary (parallax below threshold), do not estimate new E to avoid noise
        if mean_flow < self.min_mean_flow_px:
            status = "STATIONARY_CAMERA"
            self._record_pose(frame_id, timestamp, num_pts, status)
            return True, np.ones((num_pts,), dtype=bool), status, metrics

        # 1. Compute Essential Matrix with RANSAC
        E, inlier_mask_raw = cv2.findEssentialMat(
            curr_pts,
            prev_pts,
            self.K,
            method=cv2.RANSAC,
            prob=self.ransac_prob,
            threshold=self.ransac_threshold_px,
        )

        if E is None or inlier_mask_raw is None:
            self.tracking_lost_count += 1
            status = "ESSENTIAL_MATRIX_FAILED"
            self._record_pose(frame_id, timestamp, 0, status)
            return False, empty_mask, status, metrics

        inlier_mask = (inlier_mask_raw.ravel() == 1)
        inliers_count = int(np.sum(inlier_mask))
        inlier_ratio = inliers_count / float(num_pts) if num_pts > 0 else 0.0

        metrics["inliers"] = inliers_count
        metrics["inlier_ratio"] = inlier_ratio

        if inliers_count < self.min_inliers_count or inlier_ratio < self.min_inlier_ratio:
            self.tracking_lost_count += 1
            status = f"INSUFFICIENT_INLIERS ({inliers_count}/{num_pts}, ratio {inlier_ratio:.2f})"
            self._record_pose(frame_id, timestamp, inliers_count, status)
            return False, inlier_mask, status, metrics

        # 2. Decompose Essential Matrix via cv2.recoverPose
        # Recovers relative motion R_rel, t_rel from previous frame to current frame
        _, R_rel, t_rel, pose_mask = cv2.recoverPose(
            E,
            curr_pts,
            prev_pts,
            self.K,
            mask=inlier_mask_raw,
        )

        # Verify translation has valid values
        if np.isnan(t_rel).any() or np.isnan(R_rel).any():
            self.tracking_lost_count += 1
            status = "RECOVER_POSE_NAN"
            self._record_pose(frame_id, timestamp, 0, status)
            return False, inlier_mask, status, metrics

        # Relative unit translation in camera frame:
        # Note: in monocular VO without IMU scale, ||t_rel|| is normalized to 1.0 unit.
        # Scale step is scaled to step_scale (e.g. 0.05m per frame).
        step_scale = self.step_scale

        # Update World Pose:
        # t_wc(k) = t_wc(k-1) + R_wc(k-1) * (step_scale * t_rel)
        # R_wc(k) = R_wc(k-1) * R_rel^T
        self.t_wc = self.t_wc + self.R_wc @ (step_scale * t_rel)
        self.R_wc = self.R_wc @ R_rel.T

        status = "TRACKING_OK"
        self._record_pose(frame_id, timestamp, inliers_count, status)
        return True, inlier_mask, status, metrics

    def get_current_position(self) -> Tuple[float, float, float]:
        """Return current estimated (X, Y, Z) in relative units."""
        return float(self.t_wc[0, 0]), float(self.t_wc[1, 0]), float(self.t_wc[2, 0])

    def get_trajectory(self) -> List[Dict[str, Any]]:
        """Return full trajectory history."""
        return self.trajectory
