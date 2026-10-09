#!/usr/bin/env python3
"""Run Video Odometry Script for NIDAR AirMouse.

Executes the lightweight monocular Visual Odometry pipeline on an indoor video
file or live camera stream, rendering real-time tracked features and the estimated
top-down trajectory.

Usage:
    python scripts/run_video_odometry.py --video data/indoor_test.mp4
    python scripts/run_video_odometry.py --video 0  # for webcam
"""

import argparse
import os
import sys
import time
from typing import Dict, Any
import cv2
import yaml

# Ensure project root is on sys.path
PROJECT_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from slam_mapping.video_reader import VideoReader
from slam_mapping.feature_tracker import FeatureTracker
from slam_mapping.visual_odometry import VisualOdometry
from slam_mapping.trajectory_visualizer import TrajectoryVisualizer


def load_config(config_path: str) -> Dict[str, Any]:
    """Load YAML configuration or return defaults."""
    if os.path.exists(config_path):
        with open(config_path, "r", encoding="utf-8") as f:
            return yaml.safe_load(f) or {}
    print(f"Warning: Config file {config_path} not found. Using default parameters.")
    return {}


def main():
    parser = argparse.ArgumentParser(description="NIDAR AirMouse - Video Visual Odometry Prototype")
    parser.add_argument("--video", type=str, required=True, help="Path to input video file or camera index (e.g. 0)")
    parser.add_argument("--config", type=str, default="config/camera_config.yaml", help="Path to configuration YAML")
    parser.add_argument("--no-display", action="store_true", help="Run in headless mode without GUI window")
    parser.add_argument("--loop", action="store_true", help="Loop video playback continuously")
    parser.add_argument("--output-csv", type=str, default=None, help="Path to export estimated trajectory CSV")
    parser.add_argument("--output-video", type=str, default=None, help="Optional path to record output dashboard video")
    parser.add_argument("--max-frames", type=int, default=None, help="Stop after processing N frames")

    args = parser.parse_args()

    config = load_config(args.config)
    cam_cfg = config.get("camera", {})
    proc_cfg = config.get("processing", {})
    track_cfg = config.get("tracking", {})
    vo_cfg = config.get("odometry", {})
    vis_cfg = config.get("visualization", {})

    target_w = cam_cfg.get("width", 640)
    target_h = cam_cfg.get("height", 360)
    fx = cam_cfg.get("fx", 500.0)
    fy = cam_cfg.get("fy", 500.0)
    cx = cam_cfg.get("cx", target_w / 2.0)
    cy = cam_cfg.get("cy", target_h / 2.0)

    skip_frames = proc_cfg.get("skip_frames", 0)
    max_fps = proc_cfg.get("max_fps", 30.0)

    csv_out_path = args.output_csv or vis_cfg.get("trajectory_output_path", "data/trajectory_output.csv")
    csv_out_path = os.path.join(PROJECT_ROOT, csv_out_path) if not os.path.isabs(csv_out_path) else csv_out_path

    print("=" * 65)
    print("      NIDAR AirMouse - Monocular Visual Odometry Prototype")
    print("=" * 65)
    print(f"Input source      : {args.video}")
    print(f"Target resolution : {target_w}x{target_h}")
    print(f"Tracking method   : {track_cfg.get('method', 'GFTT_KLT')}")
    print(f"Trajectory scale  : Relative / Uncalibrated (Monocular limitation)")
    print(f"Controls          : [SPACE] Pause/Resume | [r] Reset path | [q/ESC] Quit")
    print("=" * 65)

    try:
        reader = VideoReader(
            source=args.video,
            target_width=target_w,
            target_height=target_h,
            skip_frames=skip_frames,
            max_fps=max_fps,
        )
    except Exception as e:
        print(f"Error opening video source: {e}")
        sys.exit(1)

    tracker = FeatureTracker(
        max_features=track_cfg.get("max_features", 350),
        min_features_threshold=track_cfg.get("min_features_threshold", 120),
        quality_level=track_cfg.get("quality_level", 0.01),
        min_distance=track_cfg.get("min_distance", 10.0),
        win_size=tuple(track_cfg.get("klt_win_size", [21, 21])),
        max_level=track_cfg.get("klt_max_level", 3),
    )

    vo = VisualOdometry(
        fx=fx,
        fy=fy,
        cx=cx,
        cy=cy,
        ransac_prob=vo_cfg.get("ransac_prob", 0.999),
        ransac_threshold_px=vo_cfg.get("ransac_threshold_px", 1.0),
        min_inliers_count=vo_cfg.get("min_inliers_count", 25),
        min_inlier_ratio=vo_cfg.get("min_inlier_ratio", 0.35),
        min_mean_flow_px=vo_cfg.get("min_mean_flow_px", 0.8),
    )

    visualizer = TrajectoryVisualizer(
        canvas_width=vis_cfg.get("map_canvas_size", [480, 360])[0],
        canvas_height=vis_cfg.get("map_canvas_size", [480, 360])[1],
        scale_factor=vis_cfg.get("trajectory_scale_factor", 10.0),
    )

    video_writer = None
    output_video_path = args.output_video

    paused = False
    prev_time = time.time()
    fps = 0.0
    processed_count = 0

    window_name = "NIDAR AirMouse - Visual Odometry & Trajectory"
    if not args.no_display:
        cv2.namedWindow(window_name, cv2.WINDOW_AUTOSIZE)

    try:
        while True:
            if not paused:
                ret, frame, frame_id, ts = reader.read_frame()
                if not ret or frame is None:
                    if args.loop and not reader.is_live:
                        reader.restart()
                        continue
                    print("\nReached end of video stream. Press any key in the display window or ESC to exit.")
                    if not args.no_display:
                        cv2.waitKey(0)
                    break

                processed_count += 1
                curr_time = time.time()
                dt = curr_time - prev_time
                prev_time = curr_time
                if dt > 0:
                    fps = 0.9 * fps + 0.1 * (1.0 / dt) if fps > 0 else 1.0 / dt

                # Track features
                matched_prev, matched_curr, track_ids, track_status = tracker.track(frame)

                # Estimate visual odometry
                inliers_count = 0
                inlier_mask = None
                if len(matched_curr) > 0 and len(matched_prev) > 0:
                    vo_success, inlier_mask, vo_status, metrics = vo.process_frame(
                        matched_prev, matched_curr, frame_id, ts
                    )
                    inliers_count = metrics["inliers"]
                    final_status = vo_status
                else:
                    final_status = track_status

                # Render overlays and dashboard
                vis_camera = visualizer.draw_features(frame, matched_prev, matched_curr, inlier_mask)
                dashboard = visualizer.create_composite_dashboard(
                    video_frame=vis_camera,
                    trajectory=vo.get_trajectory(),
                    fps=fps,
                    frame_id=frame_id,
                    status=final_status,
                    inliers_count=inliers_count,
                    total_features=len(matched_curr),
                )

                if output_video_path is not None:
                    if video_writer is None:
                        os.makedirs(os.path.dirname(os.path.abspath(output_video_path)), exist_ok=True)
                        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                        dash_h, dash_w = dashboard.shape[:2]
                        video_writer = cv2.VideoWriter(output_video_path, fourcc, 25.0, (dash_w, dash_h))
                    video_writer.write(dashboard)

                if not args.no_display:
                    cv2.imshow(window_name, dashboard)

                if args.max_frames and processed_count >= args.max_frames:
                    print(f"\nReached max frames limit: {args.max_frames}")
                    break

            # Handle interactive user inputs
            wait_time = 0 if paused else 1
            if not args.no_display:
                key = cv2.waitKey(wait_time) & 0xFF
                if key in [ord('q'), 27]:  # 'q' or ESC
                    print("\nUser requested exit.")
                    break
                elif key == ord(' '):  # SPACE
                    paused = not paused
                    print("\n[PAUSED]" if paused else "\n[RESUMED]")
                elif key == ord('r'):  # Reset
                    print("\nResetting odometry path...")
                    tracker.reset()
                    vo.reset()
            else:
                # In headless mode, allow running without GUI delay
                pass

    except KeyboardInterrupt:
        print("\nProcess interrupted by user.")
    finally:
        reader.release()
        if video_writer is not None:
            video_writer.release()
        if not args.no_display:
            cv2.destroyAllWindows()

        # Save trajectory output
        traj = vo.get_trajectory()
        if visualizer.save_trajectory_csv(traj, csv_out_path):
            print(f"Trajectory saved to: {csv_out_path} ({len(traj)} poses recorded)")

        pos = vo.get_current_position()
        print(f"Final Relative Position: X={pos[0]:.2f}, Y={pos[1]:.2f}, Z={pos[2]:.2f} (relative units)")
        print("Visual Odometry session completed cleanly.")


if __name__ == "__main__":
    main()
