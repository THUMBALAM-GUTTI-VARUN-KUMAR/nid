#!/usr/bin/env python3
"""Run Visual SLAM & 2D Occupancy Mapping for NIDAR AirMouse.

Executes the full Phase 3 Visual SLAM pipeline:
- Feature tracking & Essential Matrix VO
- Parallax-based keyframe management
- Multi-view 3D landmark triangulation
- Continuous 2D occupancy grid mapping (raycasting free space vs obstacles)
- Visual loop closure detection

Usage:
    python scripts/run_slam.py --video data/indoor_test.mp4 --loop
    python scripts/run_slam.py --video 0
"""

import argparse
import os
import sys
import time
from typing import Dict, Any
import cv2
import numpy as np
import yaml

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


def main():
    parser = argparse.ArgumentParser(description="NIDAR AirMouse - Visual SLAM & 2D Mapping")
    parser.add_argument("--video", type=str, required=True, help="Path to video file or camera index (e.g. 0)")
    parser.add_argument("--config", type=str, default="config/camera_config.yaml", help="Config YAML path")
    parser.add_argument("--no-display", action="store_true", help="Run in headless mode without GUI")
    parser.add_argument("--loop", action="store_true", help="Loop video playback continuously")
    parser.add_argument("--output-csv", type=str, default="data/slam_trajectory.csv", help="Path to export trajectory CSV")
    parser.add_argument("--max-frames", type=int, default=None, help="Stop after processing N frames")
    args = parser.parse_args()

    config = load_config(args.config)
    cam_cfg = config.get("camera", {})
    track_cfg = config.get("tracking", {})

    target_w = cam_cfg.get("width", 640)
    target_h = cam_cfg.get("height", 360)
    fx = cam_cfg.get("fx", 500.0)
    fy = cam_cfg.get("fy", 500.0)
    cx = cam_cfg.get("cx", target_w / 2.0)
    cy = cam_cfg.get("cy", target_h / 2.0)

    print("=" * 70)
    print("      NIDAR AirMouse — Visual SLAM & Continuous 2D Mapping (Phase 3)")
    print("=" * 70)
    print(f"Input source      : {args.video}")
    print(f"Target resolution : {target_w}x{target_h}")
    print(f"Mapping pipeline  : Multi-View Triangulation + 2D Occupancy Grid + Loop Closure")
    print(f"Controls          : [SPACE] Pause/Resume | [q/ESC] Quit")
    print("=" * 70)

    try:
        reader = VideoReader(
            source=args.video,
            target_width=target_w,
            target_height=target_h,
            skip_frames=0,
            max_fps=30.0,
        )
    except Exception as e:
        print(f"Error opening video source: {e}")
        sys.exit(1)

    slam = VisualSLAM(
        fx=fx,
        fy=fy,
        cx=cx,
        cy=cy,
        max_features=track_cfg.get("max_features", 350),
        min_features=track_cfg.get("min_features_threshold", 120),
        grid_resolution=0.35,
    )

    visualizer = TrajectoryVisualizer(
        canvas_width=360,
        canvas_height=360,
        scale_factor=10.0,
    )

    window_name = "NIDAR AirMouse — Visual SLAM & 2D Occupancy Grid"
    if not args.no_display:
        cv2.namedWindow(window_name, cv2.WINDOW_AUTOSIZE)

    paused = False
    prev_time = time.time()
    fps = 0.0
    processed_count = 0

    try:
        while True:
            if not paused:
                ret, frame, frame_id, ts = reader.read_frame()
                if not ret or frame is None:
                    if args.loop and not reader.is_live:
                        reader.restart()
                        continue
                    print("\nReached end of video stream. Press any key in window to exit.")
                    if not args.no_display:
                        cv2.waitKey(0)
                    break

                processed_count += 1
                curr_time = time.time()
                dt = curr_time - prev_time
                prev_time = curr_time
                if dt > 0:
                    fps = 0.9 * fps + 0.1 * (1.0 / dt) if fps > 0 else 1.0 / dt

                # Process frame through full SLAM pipeline
                success, inlier_mask, status, metrics = slam.process_frame(frame, frame_id, ts)

                # 1. Video frame with tracked features overlay
                pts_prev = slam.tracker.prev_pts.reshape(-1, 2) if slam.tracker.prev_pts is not None else np.empty((0, 2))
                vis_cam = visualizer.draw_features(frame, pts_prev, pts_prev, inlier_mask)

                # Overlay SLAM HUD Telemetry
                cv2.rectangle(vis_cam, (0, 0), (target_w, 65), (18, 20, 28), -1)
                cv2.putText(vis_cam, f"Frame: {frame_id} | FPS: {fps:.1f} | Keyframes: {metrics['total_keyframes']}",
                            (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
                cv2.putText(vis_cam, f"Landmarks: {metrics['total_3d_landmarks']} (3D) | Loops: {metrics['loop_closures']}",
                            (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 215, 255), 1, cv2.LINE_AA)
                cv2.putText(vis_cam, f"Status: {status}",
                            (10, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 255, 80) if "OK" in status else (0, 200, 255), 1, cv2.LINE_AA)

                # 2. Top-down trajectory canvas
                map_traj = visualizer.update_map(slam.get_trajectory())

                # 3. 2D Occupancy Grid map
                occupancy_map = slam.get_occupancy_grid_image(out_size=(360, 360))

                # Composite view: Video (640x360) + Trajectory (360x360) + Occupancy Grid (360x360)
                # Resize all to height 360
                h_target = 360
                composite = np.hstack([vis_cam, map_traj, occupancy_map])

                if not args.no_display:
                    cv2.imshow(window_name, composite)

                if args.max_frames and processed_count >= args.max_frames:
                    print(f"\nReached max frames limit: {args.max_frames}")
                    break

            wait_time = 0 if paused else 1
            if not args.no_display:
                key = cv2.waitKey(wait_time) & 0xFF
                if key in [ord('q'), 27]:
                    print("\nUser requested exit.")
                    break
                elif key == ord(' '):
                    paused = not paused
                    print("\n[PAUSED]" if paused else "\n[RESUMED]")

    except KeyboardInterrupt:
        print("\nInterrupted by user.")
    finally:
        reader.release()
        if not args.no_display:
            cv2.destroyAllWindows()

        # Save trajectory
        traj = slam.get_trajectory()
        visualizer.save_trajectory_csv(traj, args.output_csv)
        print(f"\nSLAM trajectory saved to: {args.output_csv}")
        pos = slam.get_current_position()
        print(f"Final Position: X={pos[0]:.2f}, Y={pos[1]:.2f}, Z={pos[2]:.2f}")
        print(f"Total 3D Landmarks Triangulated: {len(slam.global_map.landmarks)}")
        grid_stats = slam.global_map.occupancy_grid.get_stats()
        print(f"Occupancy Grid Explored Area: {grid_stats['explored_percentage']}% (Free: {grid_stats['free_cells']}, Obstacles: {grid_stats['occupied_cells']})")
        print("Visual SLAM session ended cleanly.")


if __name__ == "__main__":
    main()
