"""Global 3D Landmark Mapping and Multi-View Triangulation for NIDAR AirMouse.

Maintains persistent 3D world landmark points triangulated from keyframe baselines,
filters points by cheirality and reprojection error, and feeds the 2D occupancy grid.
"""

from typing import List, Dict, Any, Optional, Tuple
import numpy as np
import cv2

from slam_mapping.keyframe import Keyframe
from slam_mapping.occupancy_grid import OccupancyGrid2D


class GlobalMap:
    """Stores persistent 3D landmarks, survivor records, and the 2D occupancy grid."""

    def __init__(
        self,
        K: np.ndarray,
        max_reprojection_err_px: float = 6.0,
        max_depth_rel: float = 250.0,
        grid_resolution: float = 1.0,
    ):
        """Initialize the Global Map.

        Args:
            K: 3x3 camera intrinsic matrix.
            max_reprojection_err_px: Maximum acceptable reprojection error in pixels.
            max_depth_rel: Maximum relative depth to accept (rejects points near infinity).
            grid_resolution: Relative world units per cell for the 2D occupancy grid.
        """
        self.K = K
        self.max_reprojection_err_px = max_reprojection_err_px
        self.max_depth_rel = max_depth_rel

        # Persistent landmarks: track_id -> 3D point (X, Y, Z) in world frame
        self.landmarks: Dict[int, np.ndarray] = {}

        # 2D Occupancy Grid (covering 300x300 relative units)
        self.occupancy_grid = OccupancyGrid2D(
            width_cells=300,
            height_cells=300,
            resolution_units=grid_resolution,
        )

        # Registered survivor detections
        self.survivor_detections: List[Dict[str, Any]] = []

    def triangulate_between_keyframes(
        self,
        kf1: Keyframe,
        kf2: Keyframe,
    ) -> int:
        """Triangulate 3D points from matched 2D observations between two keyframes.

        Returns:
            Number of newly added 3D landmarks.
        """
        # Find shared track IDs
        ids1 = set(kf1.track_ids)
        ids2 = set(kf2.track_ids)
        common_ids = list(ids1.intersection(ids2))

        if len(common_ids) < 8:
            return 0

        # Build matched point arrays
        idx1 = {tid: i for i, tid in enumerate(kf1.track_ids)}
        idx2 = {tid: i for i, tid in enumerate(kf2.track_ids)}

        pts1 = np.array([kf1.points_2d[idx1[tid]] for tid in common_ids], dtype=np.float32)
        pts2 = np.array([kf2.points_2d[idx2[tid]] for tid in common_ids], dtype=np.float32)

        # Projection matrices P = K * [R_cw | t_cw]
        P1 = kf1.get_projection_matrix(self.K)
        P2 = kf2.get_projection_matrix(self.K)

        # OpenCV linear triangulation
        pts4d_hom = cv2.triangulatePoints(P1, P2, pts1.T, pts2.T)
        pts3d_world = (pts4d_hom[:3] / (pts4d_hom[3] + 1e-8)).T

        newly_added = 0
        valid_points_for_grid = []

        R_cw1 = kf1.R_wc.T
        t_cw1 = -R_cw1 @ kf1.t_wc
        R_cw2 = kf2.R_wc.T
        t_cw2 = -R_cw2 @ kf2.t_wc

        for i, tid in enumerate(common_ids):
            w = pts4d_hom[3, i]
            if abs(w) < 1e-7:
                continue

            pt_w = pts4d_hom[:3, i] / w

            # 1. Cheirality check (positive depth Z in both camera frames)
            pt_cam1 = R_cw1 @ pt_w.reshape(3, 1) + t_cw1
            pt_cam2 = R_cw2 @ pt_w.reshape(3, 1) + t_cw2

            z1 = pt_cam1[2, 0]
            z2 = pt_cam2[2, 0]

            # If both depths are negative, point was projected with inverted W
            if z1 < 0 and z2 < 0:
                pt_w = -pt_w
                pt_cam1 = -pt_cam1
                pt_cam2 = -pt_cam2
                z1 = -z1
                z2 = -z2

            if z1 <= 0.1 or z2 <= 0.1 or z1 > self.max_depth_rel or z2 > self.max_depth_rel:
                continue

            # 2. Reprojection error check on both keyframes
            u1_proj = float(self.K[0, 0] * pt_cam1[0, 0] / z1 + self.K[0, 2])
            v1_proj = float(self.K[1, 1] * pt_cam1[1, 0] / z1 + self.K[1, 2])
            err1 = np.hypot(pts1[i, 0] - u1_proj, pts1[i, 1] - v1_proj)

            u2_proj = float(self.K[0, 0] * pt_cam2[0, 0] / z2 + self.K[0, 2])
            v2_proj = float(self.K[1, 1] * pt_cam2[1, 0] / z2 + self.K[1, 2])
            err2 = np.hypot(pts2[i, 0] - u2_proj, pts2[i, 1] - v2_proj)

            if err1 > self.max_reprojection_err_px or err2 > self.max_reprojection_err_px:
                continue

            # Valid point! Store in persistent map
            self.landmarks[tid] = pt_w
            kf2.landmarks_3d[tid] = pt_w
            valid_points_for_grid.append(pt_w)
            newly_added += 1

        # Feed newly validated 3D points into 2D Occupancy Grid
        if valid_points_for_grid:
            pts_array = np.array(valid_points_for_grid)
            cam_pos = (float(kf2.t_wc[0, 0]), float(kf2.t_wc[1, 0]), float(kf2.t_wc[2, 0]))
            self.occupancy_grid.add_landmarks(cam_pos, pts_array)

        return newly_added

    def get_all_landmarks(self) -> np.ndarray:
        """Return all persistent 3D points as (M, 3) array."""
        if not self.landmarks:
            return np.empty((0, 3), dtype=np.float64)
        return np.array(list(self.landmarks.values()), dtype=np.float64)

    def register_survivor_detection(
        self,
        detection_id: str,
        bbox: Tuple[int, int, int, int],
        confidence: float,
        timestamp: float,
        camera_pose: Dict[str, Any],
        estimated_depth_rel: Optional[float] = None,
    ) -> Dict[str, Any]:
        """Interface for Raksha's Survivor Detection Module.

        Back-projects bounding box center into 3D world coordinates and marks occupancy grid.
        """
        u_center = float((bbox[0] + bbox[2]) / 2.0)
        v_center = float((bbox[1] + bbox[3]) / 2.0)

        # 1. Back-project into unit ray in Camera Frame
        fx = float(self.K[0, 0])
        fy = float(self.K[1, 1])
        cx = float(self.K[0, 2])
        cy = float(self.K[1, 2])

        ray_cam = np.array([
            (u_center - cx) / fx,
            (v_center - cy) / fy,
            1.0,
        ], dtype=np.float64)
        ray_cam = ray_cam / max(1e-6, np.linalg.norm(ray_cam))

        # 2. Transform optical ray to World Frame
        R_wc = camera_pose.get("R", np.eye(3))
        ray_world = (R_wc @ ray_cam.reshape(3, 1)).flatten()

        # 3. Camera Position in World Frame
        cam_x = float(camera_pose.get("x", 0.0))
        cam_y = float(camera_pose.get("y", 0.0))
        cam_z = float(camera_pose.get("z", 0.0))
        cam_pos = np.array([cam_x, cam_y, cam_z], dtype=np.float64)

        # 4. Estimated 3D Survivor Position (default nominal depth: 2.0m ahead)
        depth = float(estimated_depth_rel) if estimated_depth_rel is not None else 2.0
        survivor_3d = cam_pos + depth * ray_world

        # 5. Pin Survivor onto 2D Ground Plane Grid (X, Z)
        self.occupancy_grid.pin_survivor(survivor_3d[0], survivor_3d[2])

        record = {
            "detection_id": detection_id,
            "timestamp": timestamp,
            "bbox": bbox,
            "center_pixel": (u_center, v_center),
            "confidence": confidence,
            "camera_position": (cam_x, cam_y, cam_z),
            "survivor_3d_position": (float(survivor_3d[0]), float(survivor_3d[1]), float(survivor_3d[2])),
            "bearing_ray_world": (float(ray_world[0]), float(ray_world[1]), float(ray_world[2])),
            "depth_m": depth,
            "status": "LOCALIZED_3D",
        }

        self.survivor_detections.append(record)
        return record
