"""Trajectory and Frame Visualizer for NIDAR AirMouse.

Provides real-time side-by-side visualization of:
1. Video frame with tracked features, optical flow vectors, and diagnostic telemetry.
2. 2D top-down trajectory canvas (X-Z plane) showing camera path and heading.
"""

import os
import csv
from typing import List, Dict, Any, Optional, Tuple
import cv2
import numpy as np


class TrajectoryVisualizer:
    """Renders real-time telemetry, feature tracking, and 2D trajectory map."""

    def __init__(
        self,
        canvas_width: int = 480,
        canvas_height: int = 360,
        scale_factor: float = 8.0,
    ):
        """Initialize the visualizer.

        Args:
            canvas_width: Width of top-down trajectory canvas in pixels.
            canvas_height: Height of top-down trajectory canvas in pixels.
            scale_factor: Pixels per relative translation unit on the map.
        """
        self.canvas_width = canvas_width
        self.canvas_height = canvas_height
        self.scale_factor = scale_factor

        self.center_x = canvas_width // 2
        self.center_y = int(canvas_height * 0.75)  # Start towards bottom for forward motion
        self.map_canvas = np.zeros((self.canvas_height, self.canvas_width, 3), dtype=np.uint8)

        self._init_canvas()

    def _init_canvas(self) -> None:
        """Draw background grid and coordinate axes on trajectory canvas."""
        self.map_canvas.fill(24)  # Dark slate background

        # Subtle grid lines (every 50 pixels)
        for gx in range(0, self.canvas_width, 50):
            cv2.line(self.map_canvas, (gx, 0), (gx, self.canvas_height), (40, 40, 40), 1)
        for gy in range(0, self.canvas_height, 50):
            cv2.line(self.map_canvas, (0, gy), (self.canvas_width, gy), (40, 40, 40), 1)

        # Origin marker
        cv2.drawMarker(
            self.map_canvas,
            (self.center_x, self.center_y),
            (0, 165, 255),
            markerType=cv2.MARKER_CROSS,
            markerSize=12,
            thickness=2,
        )
        cv2.putText(
            self.map_canvas,
            "Origin (0,0)",
            (self.center_x + 8, self.center_y - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.38,
            (160, 160, 160),
            1,
            cv2.LINE_AA,
        )

        # Scale notice banner
        cv2.putText(
            self.map_canvas,
            "Top-Down Trajectory (X-Z Plane)",
            (12, 22),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        cv2.putText(
            self.map_canvas,
            "[Relative Scale / Uncalibrated]",
            (12, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.38,
            (0, 180, 255),
            1,
            cv2.LINE_AA,
        )

    def draw_features(
        self,
        frame: np.ndarray,
        prev_pts: np.ndarray,
        curr_pts: np.ndarray,
        inlier_mask: Optional[np.ndarray] = None,
    ) -> np.ndarray:
        """Overlay optical flow vectors and tracked feature points on camera frame."""
        vis_frame = frame.copy()
        if len(curr_pts) == 0:
            return vis_frame

        for i, pt_curr in enumerate(curr_pts):
            c_x, c_y = int(pt_curr[0]), int(pt_curr[1])
            is_inlier = inlier_mask[i] if (inlier_mask is not None and i < len(inlier_mask)) else True

            if is_inlier:
                color = (0, 255, 80)  # Bright green for inliers
            else:
                color = (0, 0, 255)   # Red for outliers

            cv2.circle(vis_frame, (c_x, c_y), 3, color, -1)

            if len(prev_pts) > i:
                p_x, p_y = int(prev_pts[i][0]), int(prev_pts[i][1])
                cv2.line(vis_frame, (p_x, p_y), (c_x, c_y), (0, 220, 220), 1)

        return vis_frame

    def update_map(self, trajectory: List[Dict[str, Any]]) -> np.ndarray:
        """Render trajectory path and current orientation on the top-down canvas."""
        self._init_canvas()
        if len(trajectory) < 2:
            return self.map_canvas

        pts_2d: List[Tuple[int, int]] = []
        for pose in trajectory:
            x_val = pose["x"]
            z_val = pose["z"]  # +Z is forward
            px = int(self.center_x + x_val * self.scale_factor)
            py = int(self.center_y - z_val * self.scale_factor)  # invert Y for top-down forward
            pts_2d.append((px, py))

        # Draw trajectory polyline
        for i in range(1, len(pts_2d)):
            p1 = pts_2d[i - 1]
            p2 = pts_2d[i]
            # Clip within canvas boundaries
            if (
                0 <= p1[0] < self.canvas_width and 0 <= p1[1] < self.canvas_height and
                0 <= p2[0] < self.canvas_width and 0 <= p2[1] < self.canvas_height
            ):
                cv2.line(self.map_canvas, p1, p2, (255, 180, 0), 2, cv2.LINE_AA)

        # Draw current camera head & heading direction
        last_px, last_py = pts_2d[-1]
        if 0 <= last_px < self.canvas_width and 0 <= last_py < self.canvas_height:
            cv2.circle(self.map_canvas, (last_px, last_py), 5, (0, 255, 0), -1)

            # Heading arrow from rotation matrix
            last_pose = trajectory[-1]
            R = last_pose.get("R")
            if R is not None:
                # Forward vector in camera coordinates is [0, 0, 1]
                fwd_cam = np.array([0.0, 0.0, 1.0])
                fwd_world = R @ fwd_cam
                arrow_len = 20.0
                arrow_dx = int(fwd_world[0] * arrow_len)
                arrow_dy = int(-fwd_world[2] * arrow_len)
                target_pt = (last_px + arrow_dx, last_py + arrow_dy)
                cv2.arrowedLine(self.map_canvas, (last_px, last_py), target_pt, (0, 255, 255), 2, tipLength=0.3)

        return self.map_canvas

    def create_composite_dashboard(
        self,
        video_frame: np.ndarray,
        trajectory: List[Dict[str, Any]],
        fps: float,
        frame_id: int,
        status: str,
        inliers_count: int,
        total_features: int,
    ) -> np.ndarray:
        """Create a single unified dashboard showing live video and trajectory side-by-side."""
        # 1. Update map canvas
        map_img = self.update_map(trajectory)

        # 2. Add telemetry header to video frame
        telemetry_frame = video_frame.copy()

        # Telemetry panel background
        h, w = telemetry_frame.shape[:2]
        overlay = telemetry_frame.copy()
        cv2.rectangle(overlay, (0, 0), (w, 55), (15, 15, 15), -1)
        cv2.addWeighted(overlay, 0.65, telemetry_frame, 0.35, 0, telemetry_frame)

        # Status indicator color
        if "TRACKING_OK" in status:
            stat_color = (0, 255, 80)
        elif "STATIONARY" in status or "REPLENISHED" in status or "INITIALIZED" in status:
            stat_color = (0, 215, 255)
        else:
            stat_color = (0, 0, 255)

        cv2.putText(
            telemetry_frame,
            f"Frame: {frame_id} | FPS: {fps:.1f}",
            (10, 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        cv2.putText(
            telemetry_frame,
            f"Status: {status}",
            (10, 42),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            stat_color,
            1,
            cv2.LINE_AA,
        )
        cv2.putText(
            telemetry_frame,
            f"Features: {total_features} (Inliers: {inliers_count})",
            (w - 240, 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.42,
            (200, 200, 200),
            1,
            cv2.LINE_AA,
        )

        curr_x, curr_y, curr_z = (0.0, 0.0, 0.0)
        if trajectory:
            last = trajectory[-1]
            curr_x, curr_y, curr_z = last["x"], last["y"], last["z"]
        cv2.putText(
            telemetry_frame,
            f"Pos: [{curr_x:+.2f}, {curr_y:+.2f}, {curr_z:+.2f}] (rel)",
            (w - 240, 42),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.40,
            (0, 200, 255),
            1,
            cv2.LINE_AA,
        )

        # 3. Warning banner if tracking failed
        if "FAILED" in status or "LOST" in status:
            cv2.rectangle(telemetry_frame, (10, h - 35), (w - 10, h - 8), (0, 0, 180), -1)
            cv2.putText(
                telemetry_frame,
                f"WARNING: {status}",
                (20, h - 16),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )

        # Ensure both images have the same height for clean horizontal concatenation
        target_h = max(h, self.canvas_height)
        if telemetry_frame.shape[0] != target_h:
            telemetry_frame = cv2.resize(telemetry_frame, (int(w * target_h / h), target_h))
        if map_img.shape[0] != target_h:
            map_img = cv2.resize(map_img, (int(self.canvas_width * target_h / self.canvas_height), target_h))

        # Horizontal side-by-side composite
        dashboard = np.hstack([telemetry_frame, map_img])
        return dashboard

    def save_trajectory_csv(self, trajectory: List[Dict[str, Any]], filepath: str) -> bool:
        """Export estimated trajectory to CSV."""
        try:
            os.makedirs(os.path.dirname(filepath), exist_ok=True)
            with open(filepath, mode="w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(["frame_id", "timestamp_sec", "x_rel", "y_rel", "z_rel", "inliers", "status"])
                for pose in trajectory:
                    writer.writerow([
                        pose["frame_id"],
                        f"{pose['timestamp']:.4f}",
                        f"{pose['x']:.5f}",
                        f"{pose['y']:.5f}",
                        f"{pose['z']:.5f}",
                        pose["inliers"],
                        pose["status"],
                    ])
            return True
        except Exception as e:
            print(f"Error saving trajectory CSV: {e}")
            return False
