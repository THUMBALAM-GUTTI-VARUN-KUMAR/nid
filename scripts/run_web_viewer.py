#!/usr/bin/env python3
"""Modular Multi-UI Web Telemetry & Visual SLAM Dashboard for NIDAR AirMouse.

Provides independent, separate UI views and video streams:
- /             : Master Mission Control (Multi-panel grid with all views & tabs)
- /camera       : Dedicated Camera & Feature Tracking Feed
- /trajectory   : Dedicated Top-Down 2D Trajectory Map
- /occupancy    : Dedicated 2D Continuous Occupancy Grid Map
- /survivor     : Dedicated Survivor Detection & Target Pinning Console (Raksha's Module)
- /telemetry    : Dedicated Ground Station Telemetry & Diagnostics HUD

Streams:
- /stream/camera     : Pure camera feed with KLT optical flow points & inlier overlay
- /stream/trajectory : 2D trajectory canvas (X-Z plane)
- /stream/occupancy  : 2D continuous occupancy grid canvas
- /stream/composite  : Composite view (for unified overview)
"""

import argparse
import os
import sys
import time
import threading
from typing import Dict, Any, Optional, List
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

# Thread-safe pipeline frames
lock = threading.Lock()
camera_bytes: Optional[bytes] = None
trajectory_bytes: Optional[bytes] = None
occupancy_bytes: Optional[bytes] = None
composite_bytes: Optional[bytes] = None

pipeline_state: Dict[str, Any] = {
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
    "survivors": [],
}

reader: Optional[VideoReader] = None
slam: Optional[VisualSLAM] = None
visualizer: Optional[TrajectoryVisualizer] = None
config: Dict[str, Any] = {}
survivor_counter = 0


def pipeline_worker():
    """Continuously runs Visual SLAM and generates individual frames."""
    global camera_bytes, trajectory_bytes, occupancy_bytes, composite_bytes, pipeline_state
    prev_time = time.time()
    fps = 0.0
    _VIS_EVERY = 2        # Only re-render trajectory/occupancy every N frames (heavy renders)
    _frame_count = 0

    while pipeline_state["running"]:
        if pipeline_state["paused"]:
            time.sleep(0.03)
            continue

        # --- Read frame outside lock so API requests are never blocked by webcam I/O ---
        if reader is None or slam is None or visualizer is None:
            time.sleep(0.03)
            continue
        ret, frame, frame_id, ts = reader.read_frame()

        if not ret or frame is None:
            if not reader.is_live:
                reader.restart()
                time.sleep(0.01)
            else:
                time.sleep(0.03)
            continue

        curr_time = time.time()
        dt = curr_time - prev_time
        prev_time = curr_time
        if dt > 0:
            fps = 0.9 * fps + 0.1 * (1.0 / dt) if fps > 0 else 1.0 / dt

        # --- SLAM processing (CPU-heavy, done outside global lock) ---
        success, inlier_mask, final_status, metrics = slam.process_frame(frame, frame_id, ts)

        # --- Camera frame: draw features (every frame, fast) ---
        pts_prev = slam.tracker.prev_pts.reshape(-1, 2) if slam.tracker.prev_pts is not None else np.empty((0, 2))
        vis_camera = visualizer.draw_features(frame, pts_prev, pts_prev, inlier_mask)

        # Encode camera JPEG at lower quality for speed
        ret_cam, buf_cam = cv2.imencode(".jpg", vis_camera, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ret_cam:
            camera_bytes = buf_cam.tobytes()

        _frame_count += 1
        if _frame_count % _VIS_EVERY == 0:
            # --- Trajectory & occupancy (heavy renders — throttled) ---
            map_traj = visualizer.update_map(slam.get_trajectory())
            occupancy_map = slam.get_occupancy_grid_image(out_size=(320, 320))

            ret_traj, buf_traj = cv2.imencode(".jpg", map_traj, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ret_traj:
                trajectory_bytes = buf_traj.tobytes()

            ret_occ, buf_occ = cv2.imencode(".jpg", occupancy_map, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ret_occ:
                occupancy_bytes = buf_occ.tobytes()

            # Composite: scale camera down to match occupancy size for fast hstack
            cam_small = cv2.resize(vis_camera, (320, 320))
            traj_small = cv2.resize(map_traj, (320, 320))
            composite = np.hstack([cam_small, traj_small, occupancy_map])
            ret_comp, buf_comp = cv2.imencode(".jpg", composite, [cv2.IMWRITE_JPEG_QUALITY, 65])
            if ret_comp:
                composite_bytes = buf_comp.tobytes()

        # --- Update telemetry state ---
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


# ==============================================================================
# UI Styles & Header Component
# ==============================================================================
COMMON_HEAD = """
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <link href="https://fonts.googleapis.com/css2?family=JetBrains+Mono:wght@400;600;700&family=Inter:wght@400;500;600;700&display=swap" rel="stylesheet">
    <style>
        :root {
            --bg-dark: #0a0c10;
            --panel-bg: #12161f;
            --card-bg: #181d28;
            --border-color: #262c3d;
            --accent-cyan: #00d2ff;
            --accent-green: #00e676;
            --accent-yellow: #ffd600;
            --accent-red: #ff3d00;
            --accent-purple: #b388ff;
            --text-main: #f0f4f8;
            --text-muted: #8b98a5;
        }
        * { box-sizing: border-box; margin: 0; padding: 0; }
        body {
            background: var(--bg-dark);
            color: var(--text-main);
            font-family: 'Inter', -apple-system, sans-serif;
            min-height: 100vh;
            display: flex;
            flex-direction: column;
        }
        header {
            background: rgba(18, 22, 31, 0.98);
            backdrop-filter: blur(10px);
            border-bottom: 1px solid var(--border-color);
            padding: 12px 24px;
            display: flex;
            align-items: center;
            justify-content: space-between;
            position: sticky;
            top: 0;
            z-index: 100;
        }
        .brand {
            display: flex;
            align-items: center;
            gap: 12px;
        }
        .brand h1 {
            font-size: 1.15rem;
            font-weight: 700;
            letter-spacing: -0.02em;
        }
        .badge {
            background: rgba(0, 210, 255, 0.12);
            color: var(--accent-cyan);
            border: 1px solid rgba(0, 210, 255, 0.35);
            font-family: 'JetBrains Mono', monospace;
            font-size: 0.72rem;
            padding: 3px 8px;
            border-radius: 4px;
            font-weight: 600;
        }
        .badge.green {
            background: rgba(0, 230, 118, 0.12);
            color: var(--accent-green);
            border-color: rgba(0, 230, 118, 0.35);
        }
        .badge.red {
            background: rgba(255, 61, 0, 0.15);
            color: var(--accent-red);
            border-color: rgba(255, 61, 0, 0.4);
        }
        .nav-tabs {
            display: flex;
            gap: 8px;
        }
        .nav-link {
            color: var(--text-muted);
            text-decoration: none;
            font-size: 0.85rem;
            font-weight: 500;
            padding: 6px 14px;
            border-radius: 6px;
            border: 1px solid transparent;
            transition: all 0.2s ease;
        }
        .nav-link:hover {
            color: var(--text-main);
            background: rgba(255, 255, 255, 0.04);
        }
        .nav-link.active {
            color: var(--accent-cyan);
            background: rgba(0, 210, 255, 0.12);
            border-color: rgba(0, 210, 255, 0.3);
            font-weight: 600;
        }
        .btn {
            font-family: 'JetBrains Mono', monospace;
            font-size: 0.82rem;
            font-weight: 600;
            padding: 7px 16px;
            border-radius: 6px;
            cursor: pointer;
            border: 1px solid transparent;
            display: inline-flex;
            align-items: center;
            gap: 6px;
            transition: all 0.2s;
            text-decoration: none;
        }
        .btn-primary {
            background: var(--accent-cyan);
            color: #000;
        }
        .btn-primary:hover {
            background: #33dcff;
            box-shadow: 0 0 12px rgba(0, 210, 255, 0.4);
        }
        .btn-secondary {
            background: rgba(255, 255, 255, 0.06);
            color: var(--text-main);
            border-color: var(--border-color);
        }
        .btn-secondary:hover {
            background: rgba(255, 255, 255, 0.1);
        }
        .btn-alert {
            background: rgba(255, 61, 0, 0.15);
            color: var(--accent-red);
            border-color: rgba(255, 61, 0, 0.4);
        }
        .btn-alert:hover {
            background: rgba(255, 61, 0, 0.25);
            box-shadow: 0 0 12px rgba(255, 61, 0, 0.3);
        }
        .content-area {
            flex: 1;
            padding: 20px;
            max-width: 1440px;
            margin: 0 auto;
            width: 100%;
            display: flex;
            flex-direction: column;
            gap: 20px;
        }
        .card {
            background: var(--panel-bg);
            border: 1px solid var(--border-color);
            border-radius: 10px;
            padding: 16px 20px;
            display: flex;
            flex-direction: column;
            gap: 8px;
            box-shadow: 0 4px 16px rgba(0, 0, 0, 0.3);
        }
        .card-header {
            display: flex;
            align-items: center;
            justify-content: space-between;
            border-bottom: 1px solid rgba(255, 255, 255, 0.05);
            padding-bottom: 8px;
            margin-bottom: 4px;
        }
        .card-title {
            font-size: 0.92rem;
            font-weight: 600;
            color: var(--text-main);
            display: flex;
            align-items: center;
            gap: 8px;
        }
        .popout-link {
            color: var(--accent-cyan);
            text-decoration: none;
            font-size: 0.75rem;
            display: inline-flex;
            align-items: center;
            gap: 4px;
        }
        .popout-link:hover { text-decoration: underline; }
        .stream-view {
            width: 100%;
            border-radius: 8px;
            background: #000;
            border: 1px solid var(--border-color);
            display: block;
            object-fit: contain;
        }
        .mono {
            font-family: 'JetBrains Mono', monospace;
        }
    </style>
"""

NAV_BAR = """
<header>
    <div class="brand">
        <h1>NIDAR AirMouse</h1>
        <span class="badge" id="top-badge">SLAM ACTIVE</span>
        <span class="badge green" id="top-fps">-- FPS</span>
    </div>
    <nav class="nav-tabs">
        <a href="/" class="nav-link {active_all}">🎛️ Master Control</a>
        <a href="/camera" class="nav-link {active_cam}">📷 Camera Feed</a>
        <a href="/trajectory" class="nav-link {active_traj}">🧭 2D Trajectory</a>
        <a href="/occupancy" class="nav-link {active_occ}">🗺️ Occupancy Grid</a>
        <a href="/survivor" class="nav-link {active_surv}">🎯 Survivor Console</a>
        <a href="/telemetry" class="nav-link {active_tel}">📊 Diagnostics</a>
    </nav>
    <div style="display: flex; gap: 8px;">
        <button class="btn btn-secondary" id="btn-pause" onclick="togglePause()">⏸ Pause</button>
        <button class="btn btn-secondary" onclick="resetPath()">↺ Reset</button>
    </div>
</header>
"""


# ==============================================================================
# HTML Pages
# ==============================================================================

PAGE_MASTER = """
<!DOCTYPE html>
<html lang="en">
<head>
    <title>NIDAR AirMouse — Master Mission Control</title>
    """ + COMMON_HEAD + """
    <style>
        .stats-grid {
            display: grid;
            grid-template-columns: repeat(auto-fit, minmax(180px, 1fr));
            gap: 12px;
        }
        .stat-card {
            background: var(--card-bg);
            border: 1px solid var(--border-color);
            border-radius: 8px;
            padding: 12px 16px;
            display: flex;
            flex-direction: column;
            gap: 4px;
        }
        .stat-label {
            font-size: 0.72rem;
            color: var(--text-muted);
            text-transform: uppercase;
            font-weight: 600;
            letter-spacing: 0.04em;
        }
        .stat-val {
            font-family: 'JetBrains Mono', monospace;
            font-size: 1.25rem;
            font-weight: 700;
            color: var(--accent-cyan);
        }
        .ui-grid {
            display: grid;
            grid-template-columns: 1.2fr 1fr 1fr;
            gap: 16px;
        }
        @media (max-width: 1100px) {
            .ui-grid { grid-template-columns: 1fr; }
        }
        .survivor-table {
            width: 100%;
            border-collapse: collapse;
            font-size: 0.82rem;
            margin-top: 8px;
        }
        .survivor-table th {
            text-align: left;
            padding: 8px;
            background: rgba(255,255,255,0.03);
            color: var(--text-muted);
            font-weight: 600;
        }
        .survivor-table td {
            padding: 8px;
            border-bottom: 1px solid rgba(255,255,255,0.05);
            font-family: 'JetBrains Mono', monospace;
        }
    </style>
</head>
<body>
    """ + NAV_BAR.format(active_all="active", active_cam="", active_traj="", active_occ="", active_surv="", active_tel="") + """
    <div class="content-area">
        <!-- Top Stats Row -->
        <div class="stats-grid">
            <div class="stat-card">
                <span class="stat-label">Tracking Status</span>
                <span class="stat-val" id="stat-status" style="font-size: 1.05rem;">INITIALIZING</span>
            </div>
            <div class="stat-card">
                <span class="stat-label">Frame Rate</span>
                <span class="stat-val" id="stat-fps">-- FPS</span>
            </div>
            <div class="stat-card">
                <span class="stat-label">Optical Inliers</span>
                <span class="stat-val" id="stat-inliers">--</span>
            </div>
            <div class="stat-card">
                <span class="stat-label">3D Landmarks / KFs</span>
                <span class="stat-val" id="stat-landmarks">--</span>
            </div>
            <div class="stat-card">
                <span class="stat-label">Explored Floor</span>
                <span class="stat-val" id="stat-grid">--%</span>
            </div>
            <div class="stat-card">
                <span class="stat-label">Drone Metric Pos [X, Y, Z]</span>
                <span class="stat-val" id="stat-pos" style="font-size: 0.95rem;">[0.0, 0.0, 0.0]</span>
            </div>
        </div>

        <!-- 3 Separate Video UIs Side-by-Side -->
        <div class="ui-grid">
            <!-- UI 1: Camera -->
            <div class="card">
                <div class="card-header">
                    <span class="card-title">📷 1. Camera & Optical Flow</span>
                    <a href="/camera" target="_blank" class="popout-link">↗ Pop Out</a>
                </div>
                <img src="/stream/camera" class="stream-view" alt="Camera Feed">
                <p style="font-size: 0.75rem; color: var(--text-muted);">Shi-Tomasi corners + forward-backward KLT tracking</p>
            </div>

            <!-- UI 2: 2D Trajectory -->
            <div class="card">
                <div class="card-header">
                    <span class="card-title">🧭 2. Top-Down Trajectory Map</span>
                    <a href="/trajectory" target="_blank" class="popout-link">↗ Pop Out</a>
                </div>
                <img src="/stream/trajectory" class="stream-view" alt="Trajectory Map">
                <p style="font-size: 0.75rem; color: var(--text-muted);">Continuous camera path & heading on X-Z ground plane</p>
            </div>

            <!-- UI 3: Occupancy Grid -->
            <div class="card">
                <div class="card-header">
                    <span class="card-title">🗺️ 3. 2D Continuous Occupancy</span>
                    <a href="/occupancy" target="_blank" class="popout-link">↗ Pop Out</a>
                </div>
                <img src="/stream/occupancy" class="stream-view" alt="Occupancy Grid">
                <p style="font-size: 0.75rem; color: var(--text-muted);">Bresenham raycasted free space + obstacle boundary</p>
            </div>
        </div>

        <!-- Survivor Integration & Actions Panel -->
        <div class="card">
            <div class="card-header">
                <span class="card-title">🎯 Survivor Detection Console (Raksha's Module Integration)</span>
                <div style="display: flex; gap: 8px;">
                    <a href="/survivor" target="_blank" class="popout-link">↗ Open Standalone Console</a>
                    <button class="btn btn-alert" onclick="simulateSurvivor()">🚨 Simulate Detection (Raksha)</button>
                </div>
            </div>
            <div id="survivor-container">
                <table class="survivor-table">
                    <thead>
                        <tr>
                            <th>ID</th>
                            <th>Class</th>
                            <th>Confidence</th>
                            <th>3D World Location (X, Y, Z)</th>
                            <th>Estimated Depth</th>
                            <th>Status</th>
                        </tr>
                    </thead>
                    <tbody id="survivor-tbody">
                        <tr><td colspan="6" style="color: var(--text-muted); text-align: center;">No survivor detections yet. Click "Simulate Detection" to test the pipeline!</td></tr>
                    </tbody>
                </table>
            </div>
        </div>
    </div>

    <script>
        let isPaused = false;
        function togglePause() {
            fetch('/api/pause', { method: 'POST' })
                .then(r => r.json())
                .then(d => {
                    isPaused = d.paused;
                    document.getElementById('btn-pause').innerText = isPaused ? '▶ Resume' : '⏸ Pause';
                });
        }
        function resetPath() { fetch('/api/reset', { method: 'POST' }); }
        function simulateSurvivor() {
            fetch('/api/simulate_survivor', { method: 'POST' })
                .then(r => r.json())
                .then(d => {
                    alert('Simulated Survivor [' + d.record.detection_id + '] pinned at 3D pos: ' + JSON.stringify(d.record.survivor_3d_position));
                });
        }

        setInterval(() => {
            fetch('/api/telemetry')
                .then(r => r.json())
                .then(data => {
                    document.getElementById('stat-status').innerText = data.status;
                    document.getElementById('stat-status').style.color = data.status.includes('OK') ? 'var(--accent-green)' : 'var(--accent-yellow)';
                    document.getElementById('top-badge').innerText = data.status;
                    document.getElementById('stat-fps').innerText = data.fps + ' FPS';
                    document.getElementById('top-fps').innerText = data.fps + ' FPS';
                    document.getElementById('stat-inliers').innerText = data.inliers + ' / ' + data.total_features;
                    document.getElementById('stat-landmarks').innerText = data.landmarks_3d + ' (' + data.keyframes + ' KFs)';
                    document.getElementById('stat-grid').innerText = data.grid_explored_pct + '%';
                    document.getElementById('stat-pos').innerText = '[' + data.position.join(', ') + ']';

                    if (data.survivors && data.survivors.length > 0) {
                        const tbody = document.getElementById('survivor-tbody');
                        tbody.innerHTML = data.survivors.map(s => `
                            <tr>
                                <td style="color: var(--accent-red); font-weight:700;">${s.detection_id}</td>
                                <td>${s.class || 'human_survivor'}</td>
                                <td style="color: var(--accent-green);">${(s.confidence * 100).toFixed(0)}%</td>
                                <td style="color: var(--accent-cyan); font-weight:600;">[${s.survivor_3d_position.map(v => v.toFixed(2)).join(', ')}]</td>
                                <td>${s.depth_m.toFixed(2)} m</td>
                                <td><span class="badge red">PINNED_3D</span></td>
                            </tr>
                        `).join('');
                    }
                });
        }, 500);
    </script>
</body>
</html>
"""


PAGE_CAMERA = """
<!DOCTYPE html>
<html lang="en">
<head>
    <title>NIDAR AirMouse — Dedicated Camera & Optical Flow UI</title>
    """ + COMMON_HEAD + """
    <style>
        .view-container {
            display: flex;
            flex-direction: column;
            align-items: center;
            gap: 16px;
        }
        .full-stream {
            width: 100%;
            max-width: 960px;
            border-radius: 10px;
            border: 2px solid var(--border-color);
            background: #000;
            box-shadow: 0 10px 30px rgba(0, 0, 0, 0.6);
        }
        .stats-ribbon {
            display: flex;
            gap: 20px;
            background: var(--card-bg);
            border: 1px solid var(--border-color);
            border-radius: 8px;
            padding: 10px 24px;
        }
        .ribbon-item {
            display: flex;
            flex-direction: column;
            gap: 2px;
        }
        .ribbon-label { font-size: 0.7rem; color: var(--text-muted); text-transform: uppercase; font-weight: 600; }
        .ribbon-val { font-family: 'JetBrains Mono', monospace; font-size: 1.1rem; color: var(--accent-cyan); font-weight: 700; }
    </style>
</head>
<body>
    """ + NAV_BAR.format(active_all="", active_cam="active", active_traj="", active_occ="", active_surv="", active_tel="") + """
    <div class="content-area view-container">
        <div class="card" style="width: 100%; max-width: 960px;">
            <div class="card-header">
                <span class="card-title">📷 Dedicated Monocular Video Feed & Feature Tracker</span>
                <span class="badge" id="cam-status">ACTIVE</span>
            </div>
            <img src="/stream/camera" class="full-stream" alt="Dedicated Camera View">
        </div>

        <div class="stats-ribbon">
            <div class="ribbon-item">
                <span class="ribbon-label">Processing Speed</span>
                <span class="ribbon-val" id="cam-fps">-- FPS</span>
            </div>
            <div class="ribbon-item">
                <span class="ribbon-label">Tracked Inliers</span>
                <span class="ribbon-val" id="cam-inliers" style="color: var(--accent-green);">--</span>
            </div>
            <div class="ribbon-item">
                <span class="ribbon-label">Resolution</span>
                <span class="ribbon-val">640 × 360</span>
            </div>
            <div class="ribbon-item">
                <span class="ribbon-label">KLT Pyramids</span>
                <span class="ribbon-val">3 Levels</span>
            </div>
            <div class="ribbon-item">
                <span class="ribbon-label">Bidirectional Check</span>
                <span class="ribbon-val" style="color: var(--accent-green);">1.0 px Filter</span>
            </div>
        </div>
    </div>
    <script>
        setInterval(() => {
            fetch('/api/telemetry').then(r => r.json()).then(d => {
                document.getElementById('top-badge').innerText = d.status;
                document.getElementById('top-fps').innerText = d.fps + ' FPS';
                document.getElementById('cam-status').innerText = d.status;
                document.getElementById('cam-fps').innerText = d.fps + ' FPS';
                document.getElementById('cam-inliers').innerText = d.inliers + ' / ' + d.total_features;
            });
        }, 500);
        function togglePause() { fetch('/api/pause', { method: 'POST' }); }
        function resetPath() { fetch('/api/reset', { method: 'POST' }); }
    </script>
</body>
</html>
"""


PAGE_TRAJECTORY = """
<!DOCTYPE html>
<html lang="en">
<head>
    <title>NIDAR AirMouse — Dedicated 2D Trajectory UI</title>
    """ + COMMON_HEAD + """
    <style>
        .view-container {
            display: flex;
            flex-direction: column;
            align-items: center;
            gap: 16px;
        }
        .full-map {
            width: 100%;
            max-width: 640px;
            aspect-ratio: 1;
            border-radius: 10px;
            border: 2px solid var(--border-color);
            background: #111;
            box-shadow: 0 10px 30px rgba(0, 0, 0, 0.6);
        }
        .pos-grid {
            display: grid;
            grid-template-columns: repeat(3, 1fr);
            gap: 12px;
            width: 100%;
            max-width: 640px;
        }
        .pos-card {
            background: var(--card-bg);
            border: 1px solid var(--border-color);
            border-radius: 8px;
            padding: 12px;
            text-align: center;
        }
        .pos-axis { font-size: 0.75rem; color: var(--text-muted); font-weight: 700; text-transform: uppercase; }
        .pos-coord { font-family: 'JetBrains Mono', monospace; font-size: 1.5rem; font-weight: 700; color: var(--accent-cyan); }
    </style>
</head>
<body>
    """ + NAV_BAR.format(active_all="", active_cam="", active_traj="active", active_occ="", active_surv="", active_tel="") + """
    <div class="content-area view-container">
        <div class="card" style="width: 100%; max-width: 640px;">
            <div class="card-header">
                <span class="card-title">🧭 Dedicated Top-Down Trajectory Map (X-Z Ground Plane)</span>
                <button class="btn btn-secondary" onclick="resetPath()">↺ Reset Path</button>
            </div>
            <img src="/stream/trajectory" class="full-map" alt="Trajectory Map">
        </div>

        <div class="pos-grid">
            <div class="pos-card">
                <div class="pos-axis">X Position (Lateral)</div>
                <div class="pos-coord" id="pos-x">0.00</div>
            </div>
            <div class="pos-card">
                <div class="pos-axis">Y Position (Vertical)</div>
                <div class="pos-coord" id="pos-y">0.00</div>
            </div>
            <div class="pos-card">
                <div class="pos-axis">Z Position (Forward)</div>
                <div class="pos-coord" id="pos-z">0.00</div>
            </div>
        </div>
    </div>
    <script>
        setInterval(() => {
            fetch('/api/telemetry').then(r => r.json()).then(d => {
                document.getElementById('top-badge').innerText = d.status;
                document.getElementById('top-fps').innerText = d.fps + ' FPS';
                document.getElementById('pos-x').innerText = d.position[0].toFixed(2);
                document.getElementById('pos-y').innerText = d.position[1].toFixed(2);
                document.getElementById('pos-z').innerText = d.position[2].toFixed(2);
            });
        }, 500);
        function togglePause() { fetch('/api/pause', { method: 'POST' }); }
        function resetPath() { fetch('/api/reset', { method: 'POST' }); }
    </script>
</body>
</html>
"""


PAGE_OCCUPANCY = """
<!DOCTYPE html>
<html lang="en">
<head>
    <title>NIDAR AirMouse — Dedicated Occupancy Grid UI</title>
    """ + COMMON_HEAD + """
    <style>
        .view-container {
            display: flex;
            flex-direction: column;
            align-items: center;
            gap: 16px;
        }
        .full-grid {
            width: 100%;
            max-width: 640px;
            aspect-ratio: 1;
            border-radius: 10px;
            border: 2px solid var(--border-color);
            background: #111;
            box-shadow: 0 10px 30px rgba(0, 0, 0, 0.6);
        }
        .legend-card {
            display: flex;
            gap: 20px;
            background: var(--card-bg);
            border: 1px solid var(--border-color);
            border-radius: 8px;
            padding: 12px 20px;
            width: 100%;
            max-width: 640px;
            justify-content: space-around;
        }
        .legend-item { display: flex; align-items: center; gap: 8px; font-size: 0.8rem; }
        .legend-dot { width: 12px; height: 12px; border-radius: 3px; }
    </style>
</head>
<body>
    """ + NAV_BAR.format(active_all="", active_cam="", active_traj="", active_occ="active", active_surv="", active_tel="") + """
    <div class="content-area view-container">
        <div class="card" style="width: 100%; max-width: 640px;">
            <div class="card-header">
                <span class="card-title">🗺️ Dedicated 2D Continuous Occupancy Grid Map</span>
                <span class="badge green" id="grid-pct">--% Explored</span>
            </div>
            <img src="/stream/occupancy" class="full-grid" alt="Occupancy Grid Map">
        </div>

        <div class="legend-card">
            <div class="legend-item">
                <div class="legend-dot" style="background: #ffffff; border: 1px solid #aaa;"></div>
                <span>Free Space (Navigable)</span>
            </div>
            <div class="legend-item">
                <div class="legend-dot" style="background: #000000; border: 1px solid #444;"></div>
                <span>Obstacles (Triangulated)</span>
            </div>
            <div class="legend-item">
                <div class="legend-dot" style="background: #7f7f7f;"></div>
                <span>Unknown / Unexplored</span>
            </div>
            <div class="legend-item">
                <div class="legend-dot" style="background: #ff3d00;"></div>
                <span>Survivor Pin</span>
            </div>
        </div>
    </div>
    <script>
        setInterval(() => {
            fetch('/api/telemetry').then(r => r.json()).then(d => {
                document.getElementById('top-badge').innerText = d.status;
                document.getElementById('top-fps').innerText = d.fps + ' FPS';
                document.getElementById('grid-pct').innerText = d.grid_explored_pct + '% Explored';
            });
        }, 500);
        function togglePause() { fetch('/api/pause', { method: 'POST' }); }
        function resetPath() { fetch('/api/reset', { method: 'POST' }); }
    </script>
</body>
</html>
"""


PAGE_SURVIVOR = """
<!DOCTYPE html>
<html lang="en">
<head>
    <title>NIDAR AirMouse — Survivor Detection Console</title>
    """ + COMMON_HEAD + """
    <style>
        .survivor-header-card {
            display: flex;
            align-items: center;
            justify-content: space-between;
            background: linear-gradient(135deg, rgba(255, 61, 0, 0.12), rgba(18, 22, 31, 0.8));
            border: 1px solid rgba(255, 61, 0, 0.35);
            border-radius: 10px;
            padding: 20px;
        }
        .survivor-list {
            display: flex;
            flex-direction: column;
            gap: 12px;
        }
        .survivor-card {
            background: var(--card-bg);
            border: 1px solid var(--border-color);
            border-left: 4px solid var(--accent-red);
            border-radius: 8px;
            padding: 16px;
            display: grid;
            grid-template-columns: 1fr 1fr 1.5fr 1fr;
            gap: 12px;
            align-items: center;
        }
    </style>
</head>
<body>
    """ + NAV_BAR.format(active_all="", active_cam="", active_traj="", active_occ="", active_surv="active", active_tel="") + """
    <div class="content-area">
        <div class="survivor-header-card">
            <div>
                <h2 style="font-size: 1.3rem; margin-bottom: 4px;">🎯 Survivor Detection & Target Pinning Console</h2>
                <p style="color: var(--text-muted); font-size: 0.85rem;">Interface for Raksha's Computer Vision module (YOLO / Classifier → 3D Metric Coordinates)</p>
            </div>
            <button class="btn btn-alert" onclick="simulateSurvivor()" style="font-size: 0.95rem; padding: 10px 20px;">
                🚨 Trigger Simulated Survivor
            </button>
        </div>

        <div class="card">
            <div class="card-header">
                <span class="card-title">Live Target Detections List</span>
                <span class="badge red" id="target-count">0 Targets Confirmed</span>
            </div>
            <div id="survivor-feed" class="survivor-list">
                <p style="color: var(--text-muted); text-align: center; padding: 24px;">No detections reported yet. Click "Trigger Simulated Survivor" to simulate an incoming detection from Raksha's module.</p>
            </div>
        </div>
    </div>
    <script>
        function simulateSurvivor() {
            fetch('/api/simulate_survivor', { method: 'POST' })
                .then(r => r.json())
                .then(d => {
                    updateList();
                });
        }
        function updateList() {
            fetch('/api/telemetry').then(r => r.json()).then(d => {
                document.getElementById('top-badge').innerText = d.status;
                document.getElementById('top-fps').innerText = d.fps + ' FPS';
                document.getElementById('target-count').innerText = (d.survivors ? d.survivors.length : 0) + ' Targets Confirmed';
                if (d.survivors && d.survivors.length > 0) {
                    const container = document.getElementById('survivor-feed');
                    container.innerHTML = d.survivors.map(s => `
                        <div class="survivor-card">
                            <div>
                                <span style="font-size: 0.72rem; color: var(--text-muted); text-transform: uppercase;">Detection ID</span>
                                <div style="font-family: 'JetBrains Mono'; font-size: 1.15rem; color: var(--accent-red); font-weight:700;">${s.detection_id}</div>
                            </div>
                            <div>
                                <span style="font-size: 0.72rem; color: var(--text-muted); text-transform: uppercase;">Confidence</span>
                                <div style="font-family: 'JetBrains Mono'; font-size: 1.15rem; color: var(--accent-green); font-weight:700;">${(s.confidence * 100).toFixed(0)}%</div>
                            </div>
                            <div>
                                <span style="font-size: 0.72rem; color: var(--text-muted); text-transform: uppercase;">3D Metric Coordinates [X, Y, Z]</span>
                                <div style="font-family: 'JetBrains Mono'; font-size: 1.15rem; color: var(--accent-cyan); font-weight:700;">[${s.survivor_3d_position.map(v => v.toFixed(2)).join(', ')}]</div>
                            </div>
                            <div>
                                <span class="badge red">PINNED_TO_MAP</span>
                            </div>
                        </div>
                    `).join('');
                }
            });
        }
        setInterval(updateList, 400);
        function togglePause() { fetch('/api/pause', { method: 'POST' }); }
        function resetPath() { fetch('/api/reset', { method: 'POST' }); }
    </script>
</body>
</html>
"""


PAGE_TELEMETRY = """
<!DOCTYPE html>
<html lang="en">
<head>
    <title>NIDAR AirMouse — Ground Station Diagnostics</title>
    """ + COMMON_HEAD + """
    <style>
        .grid-2 { display: grid; grid-template-columns: 1fr 1fr; gap: 16px; }
        @media (max-width: 900px) { .grid-2 { grid-template-columns: 1fr; } }
        .hud-row {
            display: flex;
            justify-content: space-between;
            padding: 10px 0;
            border-bottom: 1px solid rgba(255,255,255,0.06);
            font-size: 0.88rem;
        }
        .hud-key { color: var(--text-muted); font-weight: 500; }
        .hud-val { font-family: 'JetBrains Mono', monospace; font-weight: 700; color: var(--accent-cyan); }
    </style>
</head>
<body>
    """ + NAV_BAR.format(active_all="", active_cam="", active_traj="", active_occ="", active_surv="", active_tel="active") + """
    <div class="content-area">
        <div class="grid-2">
            <div class="card">
                <div class="card-header">
                    <span class="card-title">📊 Visual Odometry & SLAM Diagnostics</span>
                </div>
                <div class="hud-row">
                    <span class="hud-key">Tracking Pipeline Status</span>
                    <span class="hud-val" id="tel-status">--</span>
                </div>
                <div class="hud-row">
                    <span class="hud-key">Computation Speed</span>
                    <span class="hud-val" id="tel-fps">-- FPS</span>
                </div>
                <div class="hud-row">
                    <span class="hud-key">Active Tracked Inliers</span>
                    <span class="hud-val" id="tel-inliers">--</span>
                </div>
                <div class="hud-row">
                    <span class="hud-key">Total Features Detected</span>
                    <span class="hud-val" id="tel-features">--</span>
                </div>
                <div class="hud-row">
                    <span class="hud-key">Keyframes Registered</span>
                    <span class="hud-val" id="tel-keyframes">--</span>
                </div>
                <div class="hud-row">
                    <span class="hud-key">Triangulated 3D Landmarks</span>
                    <span class="hud-val" id="tel-landmarks">--</span>
                </div>
                <div class="hud-row">
                    <span class="hud-key">Loop Closures Corrected</span>
                    <span class="hud-val" id="tel-loops">0</span>
                </div>
            </div>

            <div class="card">
                <div class="card-header">
                    <span class="card-title">🖥️ Hardware & Metric Constraints</span>
                </div>
                <div class="hud-row">
                    <span class="hud-key">Host Platform</span>
                    <span class="hud-val">Windows 11 + WSL2 Ubuntu 24.04</span>
                </div>
                <div class="hud-row">
                    <span class="hud-key">GPU Architecture</span>
                    <span class="hud-val">Intel UHD Graphics (Integrated)</span>
                </div>
                <div class="hud-row">
                    <span class="hud-key">Execution Mode</span>
                    <span class="hud-val" style="color: var(--accent-green);">CPU-First Optimized</span>
                </div>
                <div class="hud-row">
                    <span class="hud-key">Scale Mode</span>
                    <span class="hud-val">Relative / Calibrated Room Steps</span>
                </div>
                <div class="hud-row">
                    <span class="hud-key">Floor Grid Resolution</span>
                    <span class="hud-val">100 × 100 cells (5.0 cm/cell)</span>
                </div>
                <div class="hud-row">
                    <span class="hud-key">Occupancy Exploration</span>
                    <span class="hud-val" id="tel-explored">--%</span>
                </div>
                <div class="hud-row">
                    <span class="hud-key">Survivors Registered</span>
                    <span class="hud-val" id="tel-surv-count" style="color: var(--accent-red);">0</span>
                </div>
            </div>
        </div>
    </div>
    <script>
        setInterval(() => {
            fetch('/api/telemetry').then(r => r.json()).then(d => {
                document.getElementById('top-badge').innerText = d.status;
                document.getElementById('top-fps').innerText = d.fps + ' FPS';
                document.getElementById('tel-status').innerText = d.status;
                document.getElementById('tel-fps').innerText = d.fps + ' FPS';
                document.getElementById('tel-inliers').innerText = d.inliers;
                document.getElementById('tel-features').innerText = d.total_features;
                document.getElementById('tel-keyframes').innerText = d.keyframes;
                document.getElementById('tel-landmarks').innerText = d.landmarks_3d;
                document.getElementById('tel-loops').innerText = d.loop_closures;
                document.getElementById('tel-explored').innerText = d.grid_explored_pct + '%';
                document.getElementById('tel-surv-count').innerText = d.survivors ? d.survivors.length : 0;
            });
        }, 500);
        function togglePause() { fetch('/api/pause', { method: 'POST' }); }
        function resetPath() { fetch('/api/reset', { method: 'POST' }); }
    </script>
</body>
</html>
"""


# ==============================================================================
# Flask Routes: Web Pages
# ==============================================================================
@app.route("/")
def page_index():
    return render_template_string(PAGE_MASTER)

@app.route("/camera")
def page_camera():
    return render_template_string(PAGE_CAMERA)

@app.route("/trajectory")
def page_trajectory():
    return render_template_string(PAGE_TRAJECTORY)

@app.route("/occupancy")
def page_occupancy():
    return render_template_string(PAGE_OCCUPANCY)

@app.route("/survivor")
def page_survivor():
    return render_template_string(PAGE_SURVIVOR)

@app.route("/telemetry")
def page_telemetry():
    return render_template_string(PAGE_TELEMETRY)


# ==============================================================================
# Flask Routes: Video Streams
# ==============================================================================
def stream_generator(frame_buffer_attr: str, min_interval: float = 0.04):
    last_sent = None
    try:
        while pipeline_state["running"]:
            data = globals().get(frame_buffer_attr)
            if data is not None and data is not last_sent:
                last_sent = data
                yield (b"--frame\r\n"
                       b"Content-Type: image/jpeg\r\n\r\n" + data + b"\r\n")
                time.sleep(min_interval)
            else:
                time.sleep(0.015)
    except (GeneratorExit, ConnectionResetError, BrokenPipeError):
        pass

@app.route("/stream/camera")
def stream_camera():
    return Response(stream_generator("camera_bytes", min_interval=0.04), mimetype="multipart/x-mixed-replace; boundary=frame")

@app.route("/stream/trajectory")
def stream_trajectory():
    return Response(stream_generator("trajectory_bytes", min_interval=0.10), mimetype="multipart/x-mixed-replace; boundary=frame")

@app.route("/stream/occupancy")
def stream_occupancy():
    return Response(stream_generator("occupancy_bytes", min_interval=0.12), mimetype="multipart/x-mixed-replace; boundary=frame")

@app.route("/stream/composite")
@app.route("/video_feed")
def stream_composite():
    return Response(stream_generator("composite_bytes", min_interval=0.05), mimetype="multipart/x-mixed-replace; boundary=frame")


# ==============================================================================
# Flask Routes: APIs
# ==============================================================================
@app.route("/api/telemetry")
def get_telemetry():
    return jsonify(pipeline_state)

@app.route("/api/survivors")
def get_survivors():
    return jsonify(pipeline_state.get("survivors", []))

@app.route("/api/pause", methods=["POST"])
def toggle_pause():
    pipeline_state["paused"] = not pipeline_state["paused"]
    return jsonify({"paused": pipeline_state["paused"]})

@app.route("/api/reset", methods=["POST"])
def reset_trajectory():
    global slam
    with lock:
        if slam is not None:
            slam.reset()
    pipeline_state["survivors"] = []
    return jsonify({"status": "RESET_OK"})

@app.route("/api/simulate_survivor", methods=["POST"])
def simulate_survivor():
    """Simulates an incoming detection from Raksha's Survivor Detection Module."""
    global survivor_counter, slam, pipeline_state
    survivor_counter += 1
    det_id = f"survivor_{survivor_counter:02d}"

    with lock:
        if slam is None:
            return jsonify({"error": "SLAM not initialized"}), 500

        pos = slam.get_current_position()
        R_cw = slam.vo.R_cw if hasattr(slam, "vo") else np.eye(3)
        R_wc = R_cw.T

        # Simulated bounding box near center with slight offset
        bbox = (260 + (survivor_counter % 3) * 20, 140, 380, 320)
        conf = 0.92 - (survivor_counter * 0.03)

        pose_dict = {
            "R": R_wc,
            "x": float(pos[0]),
            "y": float(pos[1]),
            "z": float(pos[2]),
        }

        record = slam.map.register_survivor_detection(
            detection_id=det_id,
            bbox=bbox,
            confidence=max(0.70, conf),
            timestamp=float(pipeline_state["frame_id"]) / 30.0,
            camera_pose=pose_dict,
            estimated_depth_rel=2.2,
        )

        pipeline_state["survivors"].append({
            "detection_id": record["detection_id"],
            "class": "human_survivor",
            "confidence": record["confidence"],
            "survivor_3d_position": list(record["survivor_3d_position"]),
            "depth_m": record["depth_m"],
        })

    return jsonify({"status": "REGISTERED", "record": record})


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
    parser = argparse.ArgumentParser(description="Multi-UI Web Dashboard for NIDAR Visual SLAM")
    parser.add_argument("--video", type=str, default="data/indoor_test.mp4", help="Video source")
    parser.add_argument("--port", type=int, default=8080, help="Port to run web server on")
    parser.add_argument("--config", type=str, default="config/camera_config.yaml", help="Config YAML path")
    args = parser.parse_args()

    init_pipeline(args.video, args.config)

    worker_thread = threading.Thread(target=pipeline_worker, daemon=True)
    worker_thread.start()

    print("\n=======================================================")
    print("  NIDAR AirMouse Multi-UI Dashboard running!")
    print("  ---------------------------------------------------")
    print(f"  [1] Master Dashboard : http://localhost:{args.port}/")
    print(f"  [2] Camera UI        : http://localhost:{args.port}/camera")
    print(f"  [3] Trajectory UI    : http://localhost:{args.port}/trajectory")
    print(f"  [4] Occupancy UI     : http://localhost:{args.port}/occupancy")
    print(f"  [5] Survivor Console : http://localhost:{args.port}/survivor")
    print(f"  [6] Diagnostics HUD  : http://localhost:{args.port}/telemetry")
    print("=======================================================\n")

    app.run(host="0.0.0.0", port=args.port, debug=False, threaded=True)


if __name__ == "__main__":
    main()
