#!/usr/bin/env python3
"""Interactive Camera Calibration Tool for NIDAR AirMouse.

Calibrates the drone or webcam intrinsics (fx, fy, cx, cy) and lens distortion (k1, k2, p1, p2)
using an OpenCV checkerboard pattern (default 9x6 inner corners).
Automatically updates config/camera_config.yaml upon successful calibration.

Usage:
    python scripts/calibrate_camera.py --camera 0 --rows 6 --cols 9 --square-size 0.025
"""

import argparse
import os
import sys
import time
import numpy as np
import cv2
import yaml

PROJECT_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def calibrate(camera_id: int, checkerboard: tuple, square_size_m: float, config_path: str):
    cols, rows = checkerboard
    print("=" * 65)
    print("      NIDAR AirMouse — Camera Intrinsics Calibration")
    print("=" * 65)
    print(f"Target Checkerboard  : {cols}x{rows} inner corners")
    print(f"Square Size (meters) : {square_size_m} m")
    print(f"Controls             : [SPACE] Capture sample | [c] Calibrate | [q] Exit")
    print("=" * 65)

    # 3D world coordinates for checkerboard corners (Z = 0)
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_size_m

    objpoints = []  # 3D points in real world space
    imgpoints = []  # 2D points in image plane

    cap = cv2.VideoCapture(camera_id)
    if not cap.isOpened():
        print(f"Error: Could not open camera {camera_id}")
        return

    # Set initial target resolution
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 360)

    samples_captured = 0
    window_name = "Camera Calibration (Press SPACE to capture, 'c' to finish)"
    cv2.namedWindow(window_name, cv2.WINDOW_AUTOSIZE)

    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    while True:
        ret, frame = cap.read()
        if not ret or frame is None:
            break

        # Resize to 640x360 if necessary
        if frame.shape[1] != 640 or frame.shape[0] != 360:
            frame = cv2.resize(frame, (640, 360))

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        display_frame = frame.copy()

        # Find checkerboard corners
        found, corners = cv2.findChessboardCorners(
            gray, (cols, rows),
            cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_FAST_CHECK + cv2.CALIB_CB_NORMALIZE_IMAGE
        )

        status_text = f"Samples Captured: {samples_captured} | Pattern Found: {'YES' if found else 'NO'}"
        cv2.putText(display_frame, status_text, (15, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (0, 255, 0) if found else (0, 0, 255), 2, cv2.LINE_AA)

        if found and corners is not None:
            cv2.drawChessboardCorners(display_frame, (cols, rows), corners, found)

        cv2.imshow(window_name, display_frame)
        key = cv2.waitKey(1) & 0xFF

        if key in [ord('q'), 27]:
            print("\nCalibration canceled by user.")
            cap.release()
            cv2.destroyAllWindows()
            return
        elif key == ord(' '):  # SPACE to capture
            if found and corners is not None:
                corners_subpix = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
                objpoints.append(objp)
                imgpoints.append(corners_subpix)
                samples_captured += 1
                print(f"[CAPTURE #{samples_captured}] Corner geometry captured cleanly!")
            else:
                print("Warning: Checkerboard pattern not cleanly detected. Hold still and try again.")
        elif key == ord('c'):  # Finish and calibrate
            if samples_captured < 5:
                print(f"Please capture at least 5-10 distinct angles (currently {samples_captured}).")
            else:
                break

    cap.release()
    cv2.destroyAllWindows()

    print(f"\nComputing camera calibration using {samples_captured} samples...")
    h, w = 360, 640
    ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(objpoints, imgpoints, (w, h), None, None)

    fx = float(mtx[0, 0])
    fy = float(mtx[1, 1])
    cx = float(mtx[0, 2])
    cy = float(mtx[1, 2])
    dist_coeffs = [float(k) for k in dist.ravel()[:5]]

    print("\n" + "=" * 65)
    print("           CALIBRATION RESULTS SUCCESSFUL")
    print("=" * 65)
    print(f"Reprojection Error (RMS) : {ret:.4f} pixels")
    print(f"Focal Length (fx, fy)    : ({fx:.2f}, {fy:.2f})")
    print(f"Principal Point (cx, cy) : ({cx:.2f}, {cy:.2f})")
    print(f"Distortion Coefficients  : {dist_coeffs}")
    print("=" * 65)

    # Save to config/camera_config.yaml
    if os.path.exists(config_path):
        with open(config_path, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f) or {}
    else:
        cfg = {}

    if "camera" not in cfg:
        cfg["camera"] = {}

    cfg["camera"]["width"] = w
    cfg["camera"]["height"] = h
    cfg["camera"]["fx"] = round(fx, 2)
    cfg["camera"]["fy"] = round(fy, 2)
    cfg["camera"]["cx"] = round(cx, 2)
    cfg["camera"]["cy"] = round(cy, 2)
    cfg["camera"]["distortion_coefficients"] = [round(c, 6) for c in dist_coeffs]

    with open(config_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(cfg, f, default_flow_style=False)

    print(f"Updated intrinsics in: {config_path}")


def main():
    parser = argparse.ArgumentParser(description="Camera calibration tool")
    parser.add_argument("--camera", type=int, default=0, help="Camera index")
    parser.add_argument("--cols", type=int, default=9, help="Number of inner corners horizontally")
    parser.add_argument("--rows", type=int, default=6, help="Number of inner corners vertically")
    parser.add_argument("--square-size", type=float, default=0.025, help="Square side in meters")
    parser.add_argument("--config", type=str, default="config/camera_config.yaml", help="Config file path")
    args = parser.parse_args()

    calibrate(args.camera, (args.cols, args.rows), args.square_size, args.config)


if __name__ == "__main__":
    main()
