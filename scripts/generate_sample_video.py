#!/usr/bin/env python3
"""Generate a synthetic indoor corridor test video for NIDAR AirMouse.

Renders a 3D textured indoor hallway with posters and geometric features,
simulating forward drone motion and mild lateral yaw. Allows immediate testing
without needing external downloads or drone hardware.

Usage:
    python scripts/generate_sample_video.py --output data/indoor_test.mp4 --frames 150
"""

import argparse
import os
import numpy as np
import cv2


def generate_hallway_video(output_path: str, num_frames: int = 150, width: int = 640, height: int = 360, fps: float = 30.0):
    os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(output_path, fourcc, fps, (width, height))

    if not writer.isOpened():
        raise RuntimeError(f"Could not open VideoWriter for {output_path}")

    # Generate 3D landmark points in a hallway
    # Hallway dimensions: X in [-1.5, 1.5], Y (height) in [-1.0, 1.0], Z in [1.0, 30.0]
    np.random.seed(42)
    num_points = 600

    # Points on left wall (X = -1.5), right wall (X = 1.5), floor (Y = 1.0), ceiling (Y = -1.0)
    pts_left = np.column_stack([np.full(num_points // 4, -1.5), np.random.uniform(-1.0, 1.0, num_points // 4), np.random.uniform(1.0, 25.0, num_points // 4)])
    pts_right = np.column_stack([np.full(num_points // 4, 1.5), np.random.uniform(-1.0, 1.0, num_points // 4), np.random.uniform(1.0, 25.0, num_points // 4)])
    pts_floor = np.column_stack([np.random.uniform(-1.5, 1.5, num_points // 4), np.full(num_points // 4, 1.0), np.random.uniform(1.0, 25.0, num_points // 4)])
    pts_ceil = np.column_stack([np.random.uniform(-1.5, 1.5, num_points // 4), np.full(num_points // 4, -1.0), np.random.uniform(1.0, 25.0, num_points // 4)])
    all_3d_pts = np.vstack([pts_left, pts_right, pts_floor, pts_ceil])

    # Assign random colors and shapes
    pt_colors = np.random.randint(60, 255, size=(len(all_3d_pts), 3), dtype=np.uint8)

    fx, fy = 500.0, 500.0
    cx, cy = width / 2.0, height / 2.0

    print(f"Generating {num_frames} frames of synthetic indoor drone footage to {output_path}...")

    for i in range(num_frames):
        # Camera trajectory: moving along +Z, with mild sinusoidal sway in X and yaw
        cam_z = 0.05 * i
        cam_x = 0.15 * np.sin(0.05 * i)
        cam_y = 0.05 * np.cos(0.04 * i)
        yaw = 0.04 * np.sin(0.05 * i)  # radians

        # Rotation matrix around Y axis
        cos_y, sin_y = np.cos(yaw), np.sin(yaw)
        R_cam = np.array([
            [cos_y, 0, sin_y],
            [0, 1, 0],
            [-sin_y, 0, cos_y]
        ])

        # Canvas background: perspective gradient simulating hallway depth
        frame = np.full((height, width, 3), 30, dtype=np.uint8)

        # Draw corridor perspective guidelines
        vanishing_pt = (int(cx - cam_x * 100), int(cy - cam_y * 100))
        cv2.line(frame, (0, 0), vanishing_pt, (60, 60, 60), 1)
        cv2.line(frame, (width - 1, 0), vanishing_pt, (60, 60, 60), 1)
        cv2.line(frame, (0, height - 1), vanishing_pt, (60, 60, 60), 1)
        cv2.line(frame, (width - 1, height - 1), vanishing_pt, (60, 60, 60), 1)

        # Transform 3D points into camera frame
        pts_rel = all_3d_pts - np.array([cam_x, cam_y, cam_z])
        pts_cam = (R_cam @ pts_rel.T).T

        # Sort by depth for correct painter's order
        valid_idx = np.where(pts_cam[:, 2] > 0.4)[0]
        sorted_valid = valid_idx[np.argsort(-pts_cam[valid_idx, 2])]

        for idx in sorted_valid:
            X, Y, Z = pts_cam[idx]
            u = int(fx * X / Z + cx)
            v = int(fy * Y / Z + cy)

            if 2 <= u < width - 2 and 2 <= v < height - 2:
                # Point size scales with proximity
                radius = max(2, int(8.0 / Z))
                color = tuple(int(c) for c in pt_colors[idx])
                cv2.circle(frame, (u, v), radius, color, -1)
                # Feature texture crosshair
                cv2.drawMarker(frame, (u, v), (255, 255, 255), markerType=cv2.MARKER_CROSS, markerSize=radius * 2, thickness=1)

        # Add artificial subtle camera grain/noise for realism
        noise = np.random.normal(0, 3, frame.shape).astype(np.int16)
        frame = np.clip(frame.astype(np.int16) + noise, 0, 255).astype(np.uint8)

        # Simulation watermark
        cv2.putText(frame, f"NIDAR Indoor Sim Frame {i+1:03d}", (15, height - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (180, 180, 180), 1, cv2.LINE_AA)

        writer.write(frame)

    writer.release()
    print(f"Generated video successfully: {output_path} ({num_frames} frames, {width}x{height})")


def main():
    parser = argparse.ArgumentParser(description="Generate synthetic indoor corridor video")
    parser.add_argument("--output", type=str, default="data/indoor_test.mp4", help="Output file path")
    parser.add_argument("--frames", type=int, default=150, help="Number of frames to generate")
    args = parser.parse_args()

    generate_hallway_video(output_path=args.output, num_frames=args.frames)


if __name__ == "__main__":
    main()
