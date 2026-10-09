#!/usr/bin/env python3
"""Camera Video Recorder Tool for NIDAR AirMouse.

Records real camera feeds (webcam or USB drone feed) into MP4 clips
at 640x360 30 FPS for offline Visual Odometry and SLAM testing.

Usage:
    python scripts/record_camera.py --camera 0 --output data/room_test.mp4
"""

import argparse
import os
import time
import cv2


def record(camera_id: int, output_path: str, width: int = 640, height: int = 360, fps: float = 30.0):
    os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
    cap = cv2.VideoCapture(camera_id)
    if not cap.isOpened():
        print(f"Error: Could not open camera {camera_id}")
        return

    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(output_path, fourcc, fps, (width, height))

    print("=" * 65)
    print("      NIDAR AirMouse — Camera Flight Recording Tool")
    print("=" * 65)
    print(f"Recording to : {output_path}")
    print(f"Resolution   : {width}x{height} @ {fps} FPS")
    print(f"Controls     : [SPACE] Pause/Resume | [q/ESC] Stop & Save")
    print("=" * 65)

    window_name = "Camera Recorder [SPACE to pause, 'q' to stop & save]"
    cv2.namedWindow(window_name, cv2.WINDOW_AUTOSIZE)

    frame_count = 0
    paused = False

    while True:
        if not paused:
            ret, frame = cap.read()
            if not ret or frame is None:
                break

            if frame.shape[1] != width or frame.shape[0] != height:
                frame = cv2.resize(frame, (width, height))

            writer.write(frame)
            frame_count += 1

            disp = frame.copy()
            cv2.circle(disp, (25, 25), 8, (0, 0, 255), -1)
            cv2.putText(disp, f"REC | Frames: {frame_count}", (45, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2, cv2.LINE_AA)
            cv2.imshow(window_name, disp)

        key = cv2.waitKey(1) & 0xFF
        if key in [ord('q'), 27]:
            break
        elif key == ord(' '):
            paused = not paused
            print("[PAUSED RECORDING]" if paused else "[RESUMED RECORDING]")

    cap.release()
    writer.release()
    cv2.destroyAllWindows()
    print(f"\nRecording saved cleanly to: {output_path} ({frame_count} frames)")


def main():
    parser = argparse.ArgumentParser(description="Record camera to MP4")
    parser.add_argument("--camera", type=int, default=0, help="Camera index")
    parser.add_argument("--output", type=str, default="data/room_test.mp4", help="Output file path")
    args = parser.parse_args()

    record(args.camera, args.output)


if __name__ == "__main__":
    main()
