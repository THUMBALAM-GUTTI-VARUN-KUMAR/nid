#!/usr/bin/env python3
"""Run Visual SLAM with Separate Native OpenCV Desktop Windows.

Launches individual, independent desktop windows for each component:
1. [Window 1] "NIDAR - Camera & Optical Flow": Full resolution video with KLT points & vectors
2. [Window 2] "NIDAR - 2D Trajectory Map": Top-down camera path (X-Z ground plane)
3. [Window 3] "NIDAR - 2D Occupancy Grid": Continuous navigable free space & obstacle map
4. [Window 4] "NIDAR - Telemetry HUD": Real-time status, FPS, inliers, 3D landmarks, position

Usage:
    python scripts/run_separate_windows.py --video data/indoor_test.mp4 --loop
    python scripts/run_separate_windows.py --video 0  # for live webcam
"""

import argparse
import os
import sys
import time
from typing import Dict, Any
import cv2
import numpy as np
import yaml

# Ensure project root is on sys.path
PROJECT_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from slam_mapping.video_reader import VideoReader
from slam_mapping.visual_slam import VisualSLAM
from slam_mapping.trajectory_visualizer import TrajectoryVisualizer


def load_config(config_path: str) -> Dict[str, Any]:
    if os.path.exists(config_path):
        with open(config_path, "r", encoding="utf-8") as f:
            return yaml.safe_load(f) or {}
    return {}


def render_hud_window(state: Dict[str, Any], width: int = 420, height: int = 360) -> np.ndarray:
    """Draws a dedicated telemetry HUD window."""
    hud = np.zeros((height, width, 3), dtype=np.uint8)
    hud.fill(20)  # Dark background

    # Border & Header
    cv2.rectangle(hud, (0, 0), (width - 1, height - 1), (50, 50, 50), 1)
    cv2.rectangle(hud, (0, 0), (width - 1, 45), (32, 36, 45), -1)
    cv2.putText(hud, "NIDAR AIRMOUSE - TELEMETRY", (14, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 210, 255), 2, cv2.LINE_AA)

    # Status color
    status = state.get("status", "INITIALIZING")
    status_col = (0, 230, 118) if "OK" in status else ((0, 215, 255) if "REPLENISHED" in status or "STATIONARY" in status else (60, 60, 255))

    rows = [
        ("Status", status, status_col),
        ("Frame Rate", f"{state.get('fps', 0.0):.1f} FPS", (0, 230, 118)),
        ("Tracked Inliers", f"{state.get('inliers', 0)} / {state.get('features', 0)}", (255, 255, 255)),
        ("3D Landmarks", f"{state.get('landmarks', 0)} pts", (0, 210, 255)),
        ("Keyframes", f"{state.get('keyframes', 0)} KFs", (255, 255, 255)),
        ("Floor Explored", f"{state.get('explored', 0.0):.1f} %", (0, 230, 118)),
        ("Pos X (Lateral)", f"{state.get('pos', [0,0,0])[0]:+.2f} m", (200, 200, 200)),
        ("Pos Y (Vertical)", f"{state.get('pos', [0,0,0])[1]:+.2f} m", (200, 200, 200)),
        ("Pos Z (Forward)", f"{state.get('pos', [0,0,0])[2]:+.2f} m", (0, 210, 255)),
    ]

    y = 75
    for label, val, col in rows:
        cv2.putText(hud, label, (16, y), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (140, 140, 140), 1, cv2.LINE_AA)
        cv2.putText(hud, val, (width - 170, y), cv2.FONT_HERSHEY_SIMPLEX, 0.46, col, 1, cv2.LINE_AA)
        cv2.line(hud, (14, y + 8), (width - 14, y + 8), (35, 35, 35), 1)
        y += 28

    cv2.putText(hud, "[SPACE] Pause  [r] Reset  [q] Quit", (16, height - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (100, 100, 100), 1, cv2.LINE_AA)
    return hud


def main():
    parser = argparse.ArgumentParser(description="NIDAR Separate Windows Visual SLAM Runner")
    parser.add_argument("--video", type=str, default="data/indoor_test.mp4", help="Video source or camera index")
    parser.add_argument("--config", type=str, default="config/camera_config.yaml", help="Path to config YAML")
    parser.add_argument("--loop", action="store_true", default=True, help="Loop playback continuously")
    args = parser.parse_args()

    config = load_config(args.config)
    cam_cfg = config.get("camera", {})
    track_cfg = config.get("tracking", {})

    target_w = cam_cfg.get("width", 640)
    target_h = cam_cfg.get("height", 360)

    # Initialize components
    reader = VideoReader(
        source=args.video,
        target_width=target_w,
        target_height=target_h,
        skip_frames=0,
        max_fps=30.0,
    )

    slam = VisualSLAM(
        fx=cam_cfg.get("fx", 500.0),
        fy=cam_cfg.get("fy", 500.0),
        cx=cam_cfg.get("cx", target_w / 2.0),
        cy=cam_cfg.get("cy", target_h / 2.0),
        max_features=track_cfg.get("max_features", 350),
        min_features=track_cfg.get("min_features_threshold", 120),
    )

    visualizer = TrajectoryVisualizer(
        canvas_width=360,
        canvas_height=360,
        scale_factor=10.0,
    )

    # Window Names
    WIN_CAMERA = "1. NIDAR - Camera & Optical Flow"
    WIN_TRAJ = "2. NIDAR - Top-Down Trajectory Map"
    WIN_OCC = "3. NIDAR - 2D Occupancy Grid"
    WIN_HUD = "4. NIDAR - Telemetry HUD"

    cv2.namedWindow(WIN_CAMERA, cv2.WINDOW_AUTOSIZE)
    cv2.namedWindow(WIN_TRAJ, cv2.WINDOW_AUTOSIZE)
    cv2.namedWindow(WIN_OCC, cv2.WINDOW_AUTOSIZE)
    cv2.namedWindow(WIN_HUD, cv2.WINDOW_AUTOSIZE)

    # Arrange windows cleanly across desktop
    cv2.moveWindow(WIN_CAMERA, 40, 50)
    cv2.moveWindow(WIN_TRAJ, 700, 50)
    cv2.moveWindow(WIN_OCC, 1080, 50)
    cv2.moveWindow(WIN_HUD, 700, 460)

    print("\n=======================================================")
    print("  Launched 4 Separate Native Desktop Windows:")
    print("  - [1] Camera & Optical Flow")
    print("  - [2] Top-Down Trajectory Map")
    print("  - [3] 2D Occupancy Grid")
    print("  - [4] Telemetry HUD")
    print("  Keys: [SPACE] Pause | [r] Reset Path | [q] Quit")
    print("=======================================================\n")

    prev_time = time.time()
    fps = 0.0
    paused = False

    try:
        while True:
            if not paused:
                ret, frame, frame_id, ts = reader.read_frame()
                if not ret or frame is None:
                    if args.loop and not reader.is_live:
                        reader.restart()
                        continue
                    else:
                        break

                curr_time = time.time()
                dt = curr_time - prev_time
                prev_time = curr_time
                if dt > 0:
                    fps = 0.9 * fps + 0.1 * (1.0 / dt) if fps > 0 else 1.0 / dt

                success, inlier_mask, final_status, metrics = slam.process_frame(frame, frame_id, ts)

                # Render 4 separate views
                pts_prev = slam.tracker.prev_pts.reshape(-1, 2) if slam.tracker.prev_pts is not None else np.empty((0, 2))
                vis_cam = visualizer.draw_features(frame, pts_prev, pts_prev, inlier_mask)
                vis_traj = visualizer.update_map(slam.get_trajectory())
                vis_occ = slam.get_occupancy_grid_image(out_size=(360, 360))

                pos = slam.get_current_position()
                hud_state = {
                    "status": final_status,
                    "fps": fps,
                    "inliers": metrics["inliers"],
                    "features": metrics["num_features"],
                    "landmarks": metrics["total_3d_landmarks"],
                    "keyframes": metrics["total_keyframes"],
                    "explored": metrics["grid_explored_pct"],
                    "pos": pos,
                }
                vis_hud = render_hud_window(hud_state)

                # Display each window independently
                cv2.imshow(WIN_CAMERA, vis_cam)
                cv2.imshow(WIN_TRAJ, vis_traj)
                cv2.imshow(WIN_OCC, vis_occ)
                cv2.imshow(WIN_HUD, vis_hud)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            elif key == ord(' '):
                paused = not paused
            elif key == ord('r'):
                slam.reset()
                print("[INFO] Trajectory & Mapping reset.")

    finally:
        reader.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
