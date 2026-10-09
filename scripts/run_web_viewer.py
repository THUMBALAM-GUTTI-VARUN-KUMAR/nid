#!/usr/bin/env python3
"""Web-Based Telemetry & Trajectory Viewer for NIDAR AirMouse.

Provides an accessible, zero-config browser interface (http://localhost:8080)
that streams real-time feature tracking, 2D trajectory mapping, and telemetry.
Eliminates any desktop window or display server issues on Windows.

Usage:
    python scripts/run_web_viewer.py --video data/indoor_test.mp4 --port 8080
"""

import argparse
import os
import sys
import time
import threading
from typing import Dict, Any, Optional
import cv2
import numpy as np
import yaml
from flask import Flask, Response, render_template_string, jsonify, request

# Ensure project root is on sys.path
PROJECT_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from slam_mapping.video_reader import VideoReader
from slam_mapping.visual_slam import VisualSLAM
from slam_mapping.trajectory_visualizer import TrajectoryVisualizer

app = Flask(__name__)

# Global pipeline state
lock = threading.Lock()
current_frame_bytes: Optional[bytes] = None
pipeline_state = {
    "frame_id": 0,
    "fps": 0.0,
    "status": "INITIALIZING",
    "inliers": 0,
    "total_features": 0,
    "position": [0.0, 0.0, 0.0],
    "keyframes": 0,
    "landmarks_3d": 0,
    "grid_explored_pct": 0.0,
    "loop_closures": 0,
    "paused": False,
    "running": True,
    "source": "data/indoor_test.mp4",
}

reader: Optional[VideoReader] = None
slam: Optional[VisualSLAM] = None
visualizer: Optional[TrajectoryVisualizer] = None
config: Dict[str, Any] = {}


def pipeline_worker():
    """Background worker continuously running Visual SLAM & Occupancy Grid Mapping."""
    global current_frame_bytes, pipeline_state, reader, slam, visualizer

    prev_time = time.time()
    fps = 0.0

    while pipeline_state["running"]:
        if pipeline_state["paused"]:
            time.sleep(0.05)
            continue

        with lock:
            if reader is None or slam is None:
                time.sleep(0.05)
                continue

            ret, frame, frame_id, ts = reader.read_frame()
            if not ret or frame is None:
                if not reader.is_live:
                    reader.restart()
                    time.sleep(0.02)
                    continue
                else:
                    time.sleep(0.05)
                    continue

            curr_time = time.time()
            dt = curr_time - prev_time
            prev_time = curr_time
            if dt > 0:
                fps = 0.9 * fps + 0.1 * (1.0 / dt) if fps > 0 else 1.0 / dt

            # Process frame through full SLAM pipeline
            success, inlier_mask, final_status, metrics = slam.process_frame(frame, frame_id, ts)

            # 1. Video frame with tracked features overlay
            pts_prev = slam.tracker.prev_pts.reshape(-1, 2) if slam.tracker.prev_pts is not None else np.empty((0, 2))
            vis_camera = visualizer.draw_features(frame, pts_prev, pts_prev, inlier_mask)

            # 2. Top-down trajectory map
            map_traj = visualizer.update_map(slam.get_trajectory())

            # 3. 2D Occupancy Grid map
            occupancy_map = slam.get_occupancy_grid_image(out_size=(360, 360))

            # Composite: Video (640x360) + Trajectory (360x360) + 2D Occupancy Grid (360x360)
            composite = np.hstack([vis_camera, map_traj, occupancy_map])

            # Update telemetry state
            pos = slam.get_current_position()
            pipeline_state["frame_id"] = frame_id
            pipeline_state["fps"] = round(fps, 1)
            pipeline_state["status"] = final_status
            pipeline_state["inliers"] = metrics["inliers"]
            pipeline_state["total_features"] = metrics["num_features"]
            pipeline_state["position"] = [round(pos[0], 2), round(pos[1], 2), round(pos[2], 2)]
            pipeline_state["keyframes"] = metrics["total_keyframes"]
            pipeline_state["landmarks_3d"] = metrics["total_3d_landmarks"]
            pipeline_state["grid_explored_pct"] = metrics["grid_explored_pct"]
            pipeline_state["loop_closures"] = metrics["loop_closures"]

            # Encode JPEG for MJPEG stream
            ret_enc, buffer = cv2.imencode(".jpg", composite, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ret_enc:
                current_frame_bytes = buffer.tobytes()

        time.sleep(0.005)


HTML_TEMPLATE = """
<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>NIDAR AirMouse — Visual Odometry Dashboard</title>
    <link href="https://fonts.googleapis.com/css2?family=JetBrains+Mono:wght@400;600;700&family=Inter:wght@400;600;700&display=swap" rel="stylesheet">
    <style>
        :root {
            --bg-dark: #0f1117;
            --panel-bg: #181b24;
            --border-color: #2b3040;
            --accent-cyan: #00d2ff;
            --accent-green: #00e676;
            --accent-yellow: #ffd600;
            --accent-red: #ff3d00;
            --text-main: #e0e6ed;
            --text-muted: #8b949e;
        }
        * { box-sizing: border-box; margin: 0; padding: 0; }
        body {
            background: var(--bg-dark);
            color: var(--text-main);
            font-family: 'Inter', -apple-system, sans-serif;
            min-height: 100vh;
            display: flex;
            flex-direction: column;
            overflow-x: hidden;
        }
        header {
            background: rgba(24, 27, 36, 0.95);
            backdrop-filter: blur(8px);
            border-bottom: 1px solid var(--border-color);
            padding: 12px 24px;
            display: flex;
            align-items: center;
            justify-content: space-between;
        }
        .header-title {
            display: flex;
            align-items: center;
            gap: 12px;
        }
        .badge {
            background: rgba(0, 210, 255, 0.15);
            color: var(--accent-cyan);
            border: 1px solid rgba(0, 210, 255, 0.4);
            font-family: 'JetBrains Mono', monospace;
            font-size: 0.75rem;
            padding: 3px 8px;
            border-radius: 4px;
            font-weight: 600;
        }
        .container {
            display: flex;
            flex-direction: column;
            align-items: center;
            padding: 20px;
            gap: 20px;
            max-width: 1400px;
            margin: 0 auto;
            width: 100%;
        }
        .telemetry-bar {
            display: grid;
            grid-template-columns: repeat(auto-fit, minmax(180px, 1fr));
            gap: 16px;
            width: 100%;
        }
        .card {
            background: var(--panel-bg);
            border: 1px solid var(--border-color);
            border-radius: 8px;
            padding: 14px 18px;
            display: flex;
            flex-direction: column;
            gap: 6px;
            box-shadow: 0 4px 12px rgba(0,0,0,0.25);
        }
        .card-label {
            font-size: 0.78rem;
            color: var(--text-muted);
            text-transform: uppercase;
            letter-spacing: 0.05em;
            font-weight: 600;
        }
        .card-value {
            font-family: 'JetBrains Mono', monospace;
            font-size: 1.25rem;
            font-weight: 700;
            color: var(--text-main);
        }
        .viewport-wrapper {
            width: 100%;
            background: #000;
            border: 1px solid var(--border-color);
            border-radius: 8px;
            overflow: hidden;
            display: flex;
            justify-content: center;
            box-shadow: 0 8px 24px rgba(0,0,0,0.4);
        }
        .video-stream {
            width: 100%;
            max-height: 520px;
            object-fit: contain;
            display: block;
        }
        .controls-panel {
            display: flex;
            align-items: center;
            gap: 12px;
            background: var(--panel-bg);
            border: 1px solid var(--border-color);
            border-radius: 8px;
            padding: 12px 20px;
            width: 100%;
            justify-content: space-between;
        }
        .btn-group {
            display: flex;
            gap: 10px;
        }
        button {
            background: #252a38;
            color: #fff;
            border: 1px solid var(--border-color);
            padding: 8px 16px;
            border-radius: 6px;
            font-size: 0.88rem;
            font-weight: 600;
            cursor: pointer;
            transition: all 0.15s ease;
            display: inline-flex;
            align-items: center;
            gap: 6px;
        }
        button:hover {
            background: #32384a;
            border-color: var(--accent-cyan);
            color: var(--accent-cyan);
        }
        button.active {
            background: var(--accent-cyan);
            color: #000;
        }
        .notice-banner {
            font-size: 0.82rem;
            color: var(--text-muted);
            background: rgba(255, 214, 0, 0.08);
            border: 1px solid rgba(255, 214, 0, 0.25);
            border-radius: 6px;
            padding: 10px 16px;
            width: 100%;
            line-height: 1.4;
        }
        .notice-banner strong {
            color: var(--accent-yellow);
        }
    </style>
</head>
<body>
    <header>
        <div class="header-title">
            <h1 style="font-size: 1.15rem; font-weight: 700;">NIDAR AirMouse — Visual SLAM & 2D Occupancy Dashboard</h1>
            <span class="badge">PHASE 3 COMPLETE</span>
        </div>
        <div id="live-indicator" style="display:flex; align-items:center; gap:8px; font-size:0.85rem; font-family:'JetBrains Mono';">
            <span style="width:10px; height:10px; border-radius:50%; background:var(--accent-green); display:inline-block; box-shadow:0 0 8px var(--accent-green);"></span>
            SLAM STREAMING
        </div>
    </header>

    <div class="container">
        <div class="telemetry-bar">
            <div class="card">
                <span class="card-label">Tracking Status</span>
                <span id="tel-status" class="card-value" style="color:var(--accent-green); font-size:0.95rem;">INITIALIZING</span>
            </div>
            <div class="card">
                <span class="card-label">Processing Rate</span>
                <span id="tel-fps" class="card-value">0.0 FPS</span>
            </div>
            <div class="card">
                <span class="card-label">Features / Inliers</span>
                <span id="tel-features" class="card-value">0 / 0</span>
            </div>
            <div class="card">
                <span class="card-label">Keyframes / 3D Points</span>
                <span id="tel-slam" class="card-value" style="color:var(--accent-cyan);">0 / 0</span>
            </div>
            <div class="card">
                <span class="card-label">2D Grid Explored</span>
                <span id="tel-grid" class="card-value" style="color:var(--accent-yellow);">0.0%</span>
            </div>
            <div class="card">
                <span class="card-label">Position [X, Y, Z]</span>
                <span id="tel-pos" class="card-value" style="color:var(--accent-cyan); font-size:0.92rem;">[0.0, 0.0, 0.0]</span>
            </div>
        </div>

        <div class="viewport-wrapper">
            <img class="video-stream" src="/video_feed" alt="Real-time Visual SLAM & Occupancy Grid Stream">
        </div>

        <div class="controls-panel">
            <div class="btn-group">
                <button id="btn-pause" onclick="togglePause()">⏸ Pause</button>
                <button onclick="resetPath()">🔄 Reset SLAM</button>
            </div>
            <div style="font-size: 0.85rem; color: var(--text-muted); font-family: 'JetBrains Mono';">
                Layout: <span style="color:var(--text-main);">Camera + Features | Trajectory (X-Z) | 2D Occupancy Grid</span>
            </div>
        </div>

        <div class="notice-banner">
            <strong>Continuous 2D Occupancy Mapping:</strong> 3D landmarks triangulated from keyframes are raycast onto the floor plane (Gray = Free Space, Orange = Obstacles, Dark Navy = Unexplored). Loop closures verified via ORB RANSAC.
        </div>
    </div>

    <script>
        let isPaused = false;

        function togglePause() {
            fetch('/api/pause', { method: 'POST' })
                .then(r => r.json())
                .then(data => {
                    isPaused = data.paused;
                    document.getElementById('btn-pause').innerHTML = isPaused ? '▶ Resume' : '⏸ Pause';
                });
        }

        function resetPath() {
            fetch('/api/reset', { method: 'POST' });
        }

        // Poll telemetry every 200ms
        setInterval(() => {
            fetch('/api/telemetry')
                .then(r => r.json())
                .then(data => {
                    document.getElementById('tel-status').innerText = data.status;
                    if (data.status.includes('OK')) {
                        document.getElementById('tel-status').style.color = 'var(--accent-green)';
                    } else if (data.status.includes('REPLENISHED') || data.status.includes('STATIONARY') || data.status.includes('LOOP')) {
                        document.getElementById('tel-status').style.color = 'var(--accent-yellow)';
                    } else {
                        document.getElementById('tel-status').style.color = 'var(--accent-red)';
                    }
                    document.getElementById('tel-fps').innerText = data.fps + ' FPS';
                    document.getElementById('tel-features').innerText = data.total_features + ' (' + data.inliers + ' in)';
                    document.getElementById('tel-slam').innerText = data.keyframes + ' KF | ' + data.landmarks_3d + ' pts';
                    document.getElementById('tel-grid').innerText = data.grid_explored_pct + '%';
                    document.getElementById('tel-pos').innerText = '[' + data.position.join(', ') + ']';
                })
                .catch(() => {});
        }, 200);
    </script>
</body>
</html>
"""


@app.route("/")
def index():
    return render_template_string(HTML_TEMPLATE)


def generate_mjpeg():
    global current_frame_bytes
    while pipeline_state["running"]:
        if current_frame_bytes is not None:
            yield (b"--frame\r\n"
                   b"Content-Type: image/jpeg\r\n\r\n" + current_frame_bytes + b"\r\n")
        time.sleep(0.03)


@app.route("/video_feed")
def video_feed():
    return Response(generate_mjpeg(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/api/telemetry")
def get_telemetry():
    return jsonify(pipeline_state)


@app.route("/api/pause", methods=["POST"])
def toggle_pause():
    pipeline_state["paused"] = not pipeline_state["paused"]
    return jsonify({"paused": pipeline_state["paused"]})


@app.route("/api/reset", methods=["POST"])
def reset_trajectory():
    global tracker, vo
    with lock:
        if tracker is not None:
            tracker.reset()
        if vo is not None:
            vo.reset()
    return jsonify({"status": "RESET_OK"})


def init_pipeline(video_source: str, config_path: str = "config/camera_config.yaml"):
    global reader, slam, visualizer, config, pipeline_state

    if os.path.exists(config_path):
        with open(config_path, "r", encoding="utf-8") as f:
            config = yaml.safe_load(f) or {}

    cam_cfg = config.get("camera", {})
    track_cfg = config.get("tracking", {})

    target_w = cam_cfg.get("width", 640)
    target_h = cam_cfg.get("height", 360)

    pipeline_state["source"] = video_source

    reader = VideoReader(
        source=video_source,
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


def main():
    parser = argparse.ArgumentParser(description="Web Telemetry Viewer for NIDAR Visual Odometry")
    parser.add_argument("--video", type=str, default="data/indoor_test.mp4", help="Video source")
    parser.add_argument("--port", type=int, default=8080, help="Port to run web server on")
    parser.add_argument("--config", type=str, default="config/camera_config.yaml", help="Config YAML path")
    args = parser.parse_args()

    init_pipeline(args.video, args.config)

    worker_thread = threading.Thread(target=pipeline_worker, daemon=True)
    worker_thread.start()

    print(f"\n=======================================================")
    print(f"  NIDAR AirMouse Web Dashboard running!")
    print(f"  Open in your browser: http://localhost:{args.port}")
    print(f"=======================================================\n")

    app.run(host="0.0.0.0", port=args.port, debug=False, threaded=True)


if __name__ == "__main__":
    main()
