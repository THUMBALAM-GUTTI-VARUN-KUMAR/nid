"""Mapping module interface for NIDAR AirMouse.

Provides sparse visual landmark management and outlines the requirements for
metric 2D occupancy grid mapping.

=============================================================================
CRITICAL ARCHITECTURAL NOTE: MONOCULAR VIDEO VS OCCUPANCY GRID MAPPING
=============================================================================
A trajectory plot alone is NOT an occupancy map.
Monocular camera video alone has inherent limitations:
1. Scale Ambiguity:
   The scene depth and translation magnitude are recovered only up to an
   unknown scale factor s > 0.
2. Sparse vs Dense Geometry:
   Visual feature tracking yields sparse landmark points, not solid obstacles.
3. Converting to a true Metric 2D Occupancy Grid requires:
   - Metric scale recovery: via IMU fusion (VIO), drone altitude sonar/barometer,
     or known reference markers.
   - Ground plane estimation: homography / RANSAC plane fitting on floor points.
   - Obstacle raycasting: converting free space vs occupied voxels into a 2D grid.
"""

from typing import List, Dict, Any, Optional, Tuple
import numpy as np


class SparseMap:
    """Manages sparse 3D landmarks and survivor location reprojection interfaces."""

    def __init__(self):
        # 3D points stored as (M, 3) relative coordinates
        self.landmarks_3d: List[np.ndarray] = []
        self.survivor_detections: List[Dict[str, Any]] = []

    def add_landmarks(self, points_3d: np.ndarray) -> None:
        """Add newly triangulated 3D points to sparse map."""
        if points_3d is not None and len(points_3d) > 0:
            self.landmarks_3d.append(points_3d)

    def register_survivor_detection(
        self,
        detection_id: str,
        bbox: Tuple[int, int, int, int],
        confidence: float,
        timestamp: float,
        camera_pose: Dict[str, Any],
        estimated_depth_rel: Optional[float] = None,
    ) -> Dict[str, Any]:
        """Interface for Survivor Detection Module (Raksha's module integration).

        Args:
            detection_id: Unique survivor detection ID.
            bbox: (x_min, y_min, x_max, y_max) bounding box in image pixels.
            confidence: Detection confidence [0.0 - 1.0].
            timestamp: Frame timestamp.
            camera_pose: Camera pose at this timestamp.
            estimated_depth_rel: Estimated depth along camera optical axis (if available).

        Returns:
            Dict containing registered survivor world record and status.
        """
        # Note: Without metric depth or multiple triangulating camera views,
        # an image bounding box defines a viewing ray in 3D, NOT a single point.
        u_center = (bbox[0] + bbox[2]) / 2.0
        v_center = (bbox[1] + bbox[3]) / 2.0

        record = {
            "detection_id": detection_id,
            "timestamp": timestamp,
            "bbox": bbox,
            "center_pixel": (u_center, v_center),
            "confidence": confidence,
            "camera_position_rel": (camera_pose.get("x", 0.0), camera_pose.get("y", 0.0), camera_pose.get("z", 0.0)),
            "metric_scale_available": camera_pose.get("scale_is_metric", False),
            "status": "RAY_ESTIMATED" if estimated_depth_rel is None else "POSITION_ESTIMATED_RELATIVE",
        }

        self.survivor_detections.append(record)
        return record
