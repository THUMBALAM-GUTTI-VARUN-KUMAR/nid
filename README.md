# NIDAR AirMouse — Visual SLAM & 2D Mapping

**Module:** Camera-Based Visual SLAM, Localization, and Continuous 2D Mapping  
**Developer:** Varun  
**Competition:** NIDAR AirMouse  
**Target Hardware:** Low-end Windows Laptop (Intel UHD Graphics, ~8 GB RAM)  
**Sensors:** Monocular Camera (prerecorded videos & live feed; no LiDAR/NIDAR)  
**Completed Milestones:** Phase 1 (Inspection), Phase 2 (Odometry), Phase 3 (Visual SLAM & 2D Mapping)  
**Detailed Progress Report:** [docs/PROGRESS_REPORT.md](docs/PROGRESS_REPORT.md)

---

## 1. System & Environment Inspection (Phase 1)

Inspected system configuration:
- **Operating System:** Windows 11 Home Single Language (64-bit, Build 10.0.26200)
- **Python Version:** 3.13.3 (64-bit)
- **Hardware Profile:**
  - **RAM:** 7.63 GB Visible (~1.0 GB Available)
  - **GPU:** Intel(R) UHD Graphics (Integrated, shared VRAM)
- **Git:** Git 2.53.0.windows.1
- **Computer Vision Libraries:** `opencv-python` 4.13.0, `numpy` 2.4.2, `pyyaml` 6.0.3, `matplotlib` 3.10.8
- **WSL Status:** WSL2 enabled with **Ubuntu 24.04.4 LTS (Noble Numbat)** installed.
- **ROS 2 Status:** Not yet installed. When ready for Phase 4, ROS 2 **Jazzy Jalisco** (official LTS for Ubuntu 24.04) will be configured in WSL2.

### Resource-Constrained Engineering Strategy
1. **CPU-First Processing:** Uses classical OpenCV KLT (Shi-Tomasi + Lucas-Kanade optical flow) and RANSAC 5-point/8-point Essential Matrix estimation instead of heavy deep-learning networks.
2. **Configurable Resolution:** Frames default to 640×360, maintaining 30–60+ FPS on Intel integrated graphics.
3. **Decoupled Architecture:** Standalone Windows prototype (Phase 2) first, followed by ROS 2 bridge (Phase 4) in WSL2 without disrupting the host Windows setup.

---

## 2. Theoretical Notice: Monocular Scale & Mapping Limitations

> [!WARNING]
> **Monocular Scale Ambiguity:**  
> A single camera cannot distinguish between a small object moving nearby and a large object moving far away. The translation vector recovered from the Essential matrix $\mathbf{E}$ is normalized to unit length ($||\mathbf{t}|| = 1$).  
> All coordinates in this prototype are **relative / uncalibrated units**, NOT metric meters.

> [!NOTE]
> **Trajectory vs 2D Occupancy Map:**  
> A trajectory plot is **not** an occupancy map. To build a true metric 2D occupancy grid for drone navigation:
> 1. Metric scale must be fused from IMU accelerometers, drone ultrasonic/barometric altitude, or known ground markers.
> 2. Dense or semi-dense obstacle points must be triangulated and projected onto a 2D floor plane grid.
> 3. Free space raycasting is required to mark navigable vs occupied grid cells.

---

## 3. Project Structure

```text
nidar/
├── README.md                           # Master documentation
├── requirements.txt                    # Lightweight dependencies
├── config/
│   └── camera_config.yaml              # Camera intrinsics, KLT & VO tuning
├── data/
│   ├── README.md                       # Dataset guide and scale notice
│   ├── indoor_test.mp4                 # Synthetic 3D corridor test sequence
│   ├── trajectory_output.csv           # Recorded poses from odometry
│   └── dashboard_output.mp4            # Recorded telemetry video
├── scripts/
│   ├── inspect_environment.py          # Checks system RAM, GPU, Python, WSL
│   ├── generate_sample_video.py        # Generates synthetic 3D indoor videos
│   ├── run_video_odometry.py           # Native OpenCV desktop VO runner
│   └── run_web_viewer.py               # Zero-config Browser/Web Telemetry Dashboard
├── slam_mapping/
│   ├── __init__.py
│   ├── video_reader.py                 # Resizing & frame generator with rate limiter
│   ├── feature_tracker.py              # KLT optical flow with bidirectional verification
│   ├── visual_odometry.py              # Essential Matrix RANSAC & relative pose accumulation
│   ├── trajectory_visualizer.py        # Unified live video + top-down map UI
│   └── mapping.py                      # Sparse map & survivor detection interface
└── tests/
    ├── test_video_reader.py            # Tests for video decoding and downscaling
    ├── test_feature_tracker.py         # Tests for feature tracking and corner detection
    └── test_visual_odometry.py         # Tests for pose estimation and stationary handling
```

---

## 4. Quick Start & Execution (Phase 2 Milestone)

### Step 1: Inspect System Environment
```bash
python scripts/inspect_environment.py
```

### Step 2: Run Automated Unit Tests
```bash
python -m pytest -v
```
*(All 10 tests verify video reading, KLT optical flow, bidirectional consistency, stationary camera gating, and forward motion recovery).*

### Option A: Interactive Browser Dashboard (Instant & Recommended)
We created a zero-config, low-latency web dashboard for remote & headless execution:
```bash
python scripts/run_web_viewer.py --video data/indoor_test.mp4 --port 8080
```
Open **[http://localhost:8080](http://localhost:8080)** in any browser. It displays the live camera stream with optical flow points, real-time telemetry cards (FPS, Inliers, Position), and the top-down 2D trajectory.

### Option B: Native OpenCV Desktop Window
To launch the native OpenCV GUI window directly on your Windows desktop, open your local terminal / PowerShell in `c:\nidar` and run:
```bash
python scripts/run_video_odometry.py --video data/indoor_test.mp4 --loop
```
To run on your webcam:
```bash
python scripts/run_video_odometry.py --video 0
```

To record an output video of the dashboard:
```bash
python scripts/run_video_odometry.py --video data/indoor_test.mp4 --output-video data/dashboard_output.mp4
```

### Interactive Keyboard Controls
- `SPACE`: Pause / Resume playback.
- `r`: Reset trajectory back to origin `(0, 0, 0)`.
- `q` or `ESC`: Quit safely and export `data/trajectory_output.csv`.

---

## 5. Interface for Survivor Detection (Raksha's Module)

In `slam_mapping/mapping.py`, the `SparseMap.register_survivor_detection()` method defines the contract between Raksha's detection module and the localization engine:

### Input from Survivor Detection:
- `detection_id`: Unique identifier (e.g. `"survivor_01"`)
- `bbox`: `[x_min, y_min, x_max, y_max]` in image coordinates
- `confidence`: Detection score (`0.0` – `1.0`)
- `timestamp`: Video frame timestamp

### Output from SLAM / Odometry:
- `camera_position_rel`: Camera location `(X, Y, Z)` at that timestamp
- `metric_scale_available`: `False` (in monocular VO mode)
- `center_pixel`: Optical bearing ray to the detected survivor

---

## 6. Next Steps (Phases 3–6)
1. **Phase 3 — Lightweight Visual SLAM & Loop Closure:**
   Evaluate CPU-friendly keyframe graph optimization (e.g. pySLAM / ORB-SLAM3 monocular baseline) to correct long-term trajectory drift.
2. **Phase 4 — ROS 2 Package (`slam_mapping`):**
   Install ROS 2 Jazzy Jalisco in WSL2 Ubuntu 24.04 and expose publishers:
   - `/camera/image_raw` (Sub)
   - `/visual_slam/pose` (Pub: `geometry_msgs/PoseStamped`)
   - `/visual_slam/trajectory` (Pub: `nav_msgs/Path`)
   - `/visual_slam/status` (Pub: `diagnostic_msgs/DiagnosticStatus`)
3. **Phase 5 — RViz2 Integration:**
   Visualize odometry path and point markers in 3D using ROS 2 RViz2.
4. **Phase 6 — Multi-View Triangulation for Survivor Localization:**
   Intersect bearing rays across multiple drone keyframes to estimate true 3D survivor coordinates without LiDAR.
