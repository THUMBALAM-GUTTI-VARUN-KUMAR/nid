"""Full Visual SLAM & 2D Occupancy Mapping System for NIDAR AirMouse.

Integrates:
- Fast KLT feature tracking
- Essential Matrix visual odometry
- Keyframe graph management
- Multi-view 3D landmark triangulation
- Continuous 2D occupancy grid mapping
- Visual loop closure detection
"""

from typing import Dict, Any, Tuple, Optional, List
import numpy as np
import cv2

from slam_mapping.feature_tracker import FeatureTracker
from slam_mapping.visual_odometry import VisualOdometry
from slam_mapping.keyframe import Keyframe, KeyframeManager
from slam_mapping.mapping import GlobalMap
from slam_mapping.loop_closure import LoopClosureDetector


class VisualSLAM:
    """End-to-end Visual SLAM and 2D Occupancy Mapping pipeline."""

    def __init__(
        self,
        fx: float = 500.0,
        fy: float = 500.0,
        cx: float = 320.0,
        cy: float = 180.0,
        max_features: int = 350,
        min_features: int = 120,
        keyframe_parallax_px: float = 18.0,
        grid_resolution: float = 0.35,
        step_scale: float = 0.05,
    ):
        self.K = np.array([
            [fx, 0.0, cx],
            [0.0, fy, cy],
            [0.0, 0.0, 1.0]
        ], dtype=np.float64)

        self.tracker = FeatureTracker(
            max_features=max_features,
            min_features_threshold=min_features,
        )

        self.vo = VisualOdometry(
            fx=fx, fy=fy, cx=cx, cy=cy,
            step_scale=step_scale,
        )

        self.kf_manager = KeyframeManager(
            min_parallax_px=keyframe_parallax_px,
        )

        self.global_map = GlobalMap(
            K=self.K,
            grid_resolution=grid_resolution,
        )

        self.loop_detector = LoopClosureDetector()

        self.total_frames = 0
        self.loop_closure_count = 0

    def process_frame(
        self,
        frame_bgr: np.ndarray,
        frame_id: int,
        timestamp: float,
    ) -> Tuple[bool, np.ndarray, str, Dict[str, Any]]:
        """Process incoming camera frame through the full SLAM pipeline.

        Returns:
            Tuple of:
            - success: True if tracking/pose estimation succeeded
            - inlier_mask: boolean mask for verified 2D feature points
            - status_msg: Diagnostic string
            - metrics: Comprehensive SLAM telemetry dictionary
        """
        self.total_frames += 1
        frame_gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)

        # 1. Optical flow feature tracking
        matched_prev, matched_curr, track_ids, track_status = self.tracker.track(frame_bgr)

        inliers_count = 0
        inlier_mask = None
        vo_status = track_status

        # 2. Visual Odometry pose estimation
        if len(matched_curr) > 0 and len(matched_prev) > 0:
            vo_success, inlier_mask, vo_status, vo_metrics = self.vo.process_frame(
                matched_prev, matched_curr, frame_id, timestamp
            )
            inliers_count = vo_metrics["inliers"]
        else:
            vo_success = False

        current_pos = self.vo.get_current_position()
        R_wc = self.vo.R_wc
        t_wc = self.vo.t_wc

        # 3. Keyframe insertion & 3D triangulation
        is_keyframe = False
        new_landmarks = 0
        loop_detected = False

        if vo_success and inliers_count >= 25:
            if self.kf_manager.should_insert_keyframe(frame_id, matched_prev, matched_curr, inliers_count):
                is_keyframe = True

                # Compute ORB descriptors for loop closure indexing
                descs = self.loop_detector.compute_descriptors(frame_gray, matched_curr)

                # Create new keyframe
                new_kf = Keyframe(
                    frame_id=frame_id,
                    timestamp=timestamp,
                    R_wc=R_wc,
                    t_wc=t_wc,
                    points_2d=matched_curr,
                    track_ids=track_ids,
                    descriptors=descs,
                )

                # Multi-view triangulation with previous keyframe
                last_kf = self.kf_manager.get_last_keyframe()
                if last_kf is not None:
                    new_landmarks = self.global_map.triangulate_between_keyframes(last_kf, new_kf)

                # Loop closure search
                if len(self.kf_manager.keyframes) > 15:
                    loop_match = self.loop_detector.detect_loop(
                        new_kf, self.kf_manager.keyframes, self.K
                    )
                    if loop_match is not None:
                        loop_detected = True
                        self.loop_closure_count += 1
                        vo_status = f"LOOP_CLOSED (KF #{loop_match[0].frame_id})"

                self.kf_manager.add_keyframe(new_kf)

        # Compile telemetry metrics
        grid_stats = self.global_map.occupancy_grid.get_stats()
        metrics = {
            "num_features": len(matched_curr),
            "inliers": inliers_count,
            "position": current_pos,
            "is_keyframe": is_keyframe,
            "total_keyframes": len(self.kf_manager.keyframes),
            "total_3d_landmarks": len(self.global_map.landmarks),
            "new_landmarks": new_landmarks,
            "loop_closures": self.loop_closure_count,
            "grid_explored_pct": grid_stats["explored_percentage"],
            "grid_free_cells": grid_stats["free_cells"],
            "grid_obs_cells": grid_stats["occupied_cells"],
        }

        return vo_success, inlier_mask, vo_status, metrics

    def get_occupancy_grid_image(self, out_size: Tuple[int, int] = (360, 360)) -> np.ndarray:
        """Render current 2D occupancy grid map."""
        pos = self.vo.get_current_position()
        traj = self.vo.get_trajectory()
        return self.global_map.occupancy_grid.render_map_image(
            current_pose=(pos[0], pos[2]),
            trajectory=traj,
            out_size=out_size,
        )

    def get_trajectory(self) -> List[Dict[str, Any]]:
        """Return full estimated trajectory history."""
        return self.vo.get_trajectory()

    def get_current_position(self) -> Tuple[float, float, float]:
        """Return current estimated relative position (X, Y, Z)."""
        return self.vo.get_current_position()
