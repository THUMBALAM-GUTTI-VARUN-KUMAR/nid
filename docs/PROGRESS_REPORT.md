**Module:** Camera-Based Visual SLAM, Localization, and Continuous 2D Mapping  
**Developer:** Varun  
**Date:** October 2026  
**Status:** Phase 1 (Inspection), Phase 2 (Odometry), Phase 3 (Visual SLAM & 2D Mapping), and Phase 4 (ROS 2 Package) Complete  
**Tested On:** Intel UHD Graphics, 8 GB RAM, Windows 11, Python 3.13, WSL2 Ubuntu 24.04 (Noble)  

---

## 1. Executive Summary

This document records all engineering work, architectural decisions, mathematical models, and empirical test results completed for the **NIDAR AirMouse Visual SLAM and Mapping** module.

In accordance with competition constraints (no LiDAR, low-end laptop, monocular video input), we have established:
1. A **CPU-optimized, standalone Visual Odometry & Full SLAM system** (reaching >23 FPS on Intel UHD).
2. Continuous **2D Occupancy Grid Mapping** with raycast free-space carving and 3D landmark triangulation.
3. A complete **ROS 2 package (`slam_mapping`)** configured for Ubuntu 24.04 in WSL2 with launch files, parameter YAMLs, and RViz2 visualization profiles.

---

## 2. Environment & Hardware Inspection (Phase 1)

Before writing production code, the host laptop environment was thoroughly profiled:

| Parameter | Detected Value | Engineering Implication |
| :--- | :--- | :--- |
| **Operating System** | Windows 11 Home Single Language (64-bit) | Primary host for standalone Python prototypes. |
| **Available RAM** | 7.63 GB Visible (~1.0 GB Free) | High memory pressure. Must avoid heavy neural nets; use CPU streaming. |
| **GPU Hardware** | Intel(R) UHD Graphics (Integrated) | No CUDA acceleration available. All algorithms must be CPU-first. |
| **Python Version** | Python 3.13.3 (64-bit) | Modern interpreter with OpenCV 4.13, NumPy 2.4, Matplotlib 3.10. |
| **WSL2 Distro** | Ubuntu 24.04.4 LTS (Noble Numbat) | Available for Phase 4 ROS 2 integration (ROS 2 Jazzy Jalisco). |
| **Git Version** | Git 2.53.0.windows.1 | Version control active. |

---

## 3. Computer Vision & Odometry Pipeline (Phase 2)

```
[Camera Feed / MP4] 
        │
        ▼
[VideoReader] ────────── Resizes to 640×360, throttles FPS, yields timestamped frames
        │
        ▼
[FeatureTracker] ─────── Shi-Tomasi Corners + KLT Pyramidal Optical Flow + Bidirectional Error Check
        │
        ▼
[VisualOdometry] ─────── Essential Matrix (RANSAC) ──> RecoverPose (R, t) ──> Stationary Check
        │
        ├───> [Trajectory History] ───> CSV Export (trajectory_output.csv)
        │
        ▼
[TrajectoryVisualizer] ── Side-by-side: Camera view (inlier dots) + Top-Down X-Z Trajectory Map
        │
        ├───> Option A: Native OpenCV Window (run_video_odometry.py)
        └───> Option B: High-Tech Web Dashboard (http://localhost:8080 via run_web_viewer.py)
```

### 3.1 Feature Tracking Engine (`slam_mapping/feature_tracker.py`)
- **Corner Detection:** Shi-Tomasi algorithm (`cv2.goodFeaturesToTrack`) targeting up to 350 prominent corners.
- **Temporal Association:** Lucas-Kanade pyramidal optical flow (`cv2.calcOpticalFlowPyrLK`) with 3 pyramid levels and 21×21 pixel window.
- **Bidirectional Consistency (Forward-Backward Check):** Points tracked from $I_{t-1} \rightarrow I_t$ are tracked back $I_t \rightarrow I_{t-1}$. Displacements exceeding 1.0 pixel error are discarded to prevent drift.
- **Adaptive Replenishment:** When tracked corners fall below 120 points, new features are detected in unpopulated image regions using spatial exclusion masks.

### 3.2 Relative Motion Estimation (`slam_mapping/visual_odometry.py`)
- **Epipolar Geometry:** Computes the Essential Matrix $\mathbf{E}$ via 5-point RANSAC algorithm (`cv2.findEssentialMat`) with a 1.0 pixel threshold.
- **Pose Recovery:** Decomposes $\mathbf{E}$ into relative rotation $\mathbf{R} \in SO(3)$ and unit translation direction $\hat{\mathbf{t}} \in \mathbb{R}^3$ (`cv2.recoverPose`) satisfying the cheirality constraint (points must lie in front of both cameras).
- **Stationary Camera Drift Gating:** When average optical flow magnitude drops below 0.8 pixels, pose integration freezes (`STATIONARY_CAMERA`), preventing zero-motion drift accumulation.
- **Pose Accumulation:** World position $\mathbf{t}_{wc}$ and rotation $\mathbf{R}_{wc}$ are updated cumulatively:
  $$\mathbf{t}_{wc}^{(k)} = \mathbf{t}_{wc}^{(k-1)} + \mathbf{R}_{wc}^{(k-1)} \hat{\mathbf{t}}_{rel}$$
  $$\mathbf{R}_{wc}^{(k)} = \mathbf{R}_{wc}^{(k-1)} \mathbf{R}_{rel}^T$$

---

## 4. Fundamental Theoretical Constraints Documented

> [!WARNING]
> **Monocular Scale Ambiguity:**  
> In single-camera vision without external metric sensors (IMU accelerometer double integration, known stereo baseline, or ultrasonic / LiDAR altitude), translation vectors have unit length ($\|\mathbf{t}\| = 1$). Coordinates are **relative units**, not metric meters.

> [!NOTE]
> **Trajectory vs. Occupancy Grid:**  
> A trajectory curve alone is **not** an occupancy grid map. Building a navigable 2D grid requires:
> 1. Metric scale recovery (fusing drone IMU / altitude).
> 2. Ground plane segmentation (RANSAC floor fitting).
> 3. Triangulating 3D obstacles and projecting raycasts into free/occupied grid cells.

---

## 5. Visualizer & Dashboard Implementations

Two lightweight visualization solutions were delivered:

### 5.1 Native OpenCV Desktop Window (`scripts/run_video_odometry.py`)
- Side-by-side composite showing live video and top-down map.
- Interactive keyboard shortcuts:
  - `SPACE`: Pause / Resume.
  - `r`: Reset trajectory back to origin `(0, 0, 0)`.
  - `q` / `ESC`: Stop execution and save CSV.

### 5.2 Browser-Based Telemetry Dashboard (`scripts/run_web_viewer.py`)
- Runs a multi-threaded Flask server streaming MJPEG video at `http://localhost:8080`.
- Built for low-end laptops and remote/headless drone monitoring:
  - Live HUD cards: Status badge, Processing FPS, Tracked Inliers, and Relative Position `[X, Y, Z]`.
  - Color-coded telemetry: **Green** (Tracking OK), **Yellow** (Stationary / Replenishing), **Red** (Tracking lost).
  - Web buttons for Pause/Resume and Path Reset.

---

## 6. Empirical Verification & Test Results

### 6.1 Automated Unit Tests
Executed via `python -m pytest -v`:
- `test_video_reader.py`: Video decoding, boundary handling, frame downscaling (4 tests passed).
- `test_feature_tracker.py`: Corner detection, synthetic pixel shift tracking, reset logic (3 tests passed).
- `test_visual_odometry.py`: Initial state, stationary gating, forward motion recovery (3 tests passed).
- **Result:** **10 of 10 tests passing (100%)** in 0.46s.

### 6.2 Synthetic Corridor Run (`indoor_test.mp4`)
- 120-frame synthetic 3D corridor test sequence.
- Monocular forward translation cleanly recovered along $+Z$ axis.
- Zero frame drop; 100% inlier stability.

### 6.3 Real Webcam Runs (`--video 0`)
Tested across multiple sessions (724 frames and 1376 frames) on the laptop camera:
- **Active Tracking Uptime:** 78.9% (571 frames).
- **Stationary Drift-Gating:** 17.0% (123 frames) correctly held stationary without position drift.
- **Tracking Loss:** 4.1% (only during fast motion blur / featureless walls).
- **Average Inliers:** 144.2 inliers per frame (well above the 25 inlier safety margin).

---

## 7. Additional Tools Developed

| Script | Purpose |
| :--- | :--- |
| `scripts/inspect_environment.py` | Audits CPU, RAM, GPU, Python, and WSL packages. |
| `scripts/generate_sample_video.py` | Renders 3D textured hallway sequences for offline testing. |
| `scripts/run_video_odometry.py` | Desktop OpenCV runner for video files or live camera feeds. |
| `scripts/run_web_viewer.py` | Browser telemetry dashboard at `http://localhost:8080`. |
| `scripts/analyze_trajectory.py` | Generates 4-panel matplotlib evaluation graphs from trajectory CSVs. |
| `scripts/record_camera.py` | Records webcam or USB drone video clips to MP4. |
| `scripts/calibrate_camera.py` | Computes pinhole focal length ($f_x, f_y$) and distortion ($k_1, k_2$). |
| `scripts/echo_pose.bat` | Interactive Ground Station launcher (In-Place HUD, Snapshot, Raw Stream). |
| `scripts/pose_monitor.py` | In-place console telemetry monitor (no scrolling, live meters and yaw). |

---

## 8. Interface for Survivor Detection (Raksha's Module)

In `slam_mapping/mapping.py`, the `SparseMap.register_survivor_detection()` interface establishes the communication protocol with Raksha's module:

```python
record = sparse_map.register_survivor_detection(
    detection_id="survivor_01",
    bbox=(120, 80, 240, 310),      # [x_min, y_min, x_max, y_max]
    confidence=0.92,
    timestamp=14.35,
    camera_pose=current_pose_dict, # Contains [x, y, z] and orientation R
)
```

**Output provided to Raksha:**
- 3D camera position at time of detection in ROS 2 FLU metric frame.
- Center-bearing optical ray vector $[u_{center}, v_{center}]$.
- Multi-view keyframe timestamp for downstream triangulation of survivor 3D world coordinates.

---

## 9. Progress Status (All Phases 1–6 Completed)

- **Phase 1 (Inspection & Architecture):** COMPLETED. Windows 11 + WSL2 Ubuntu 24.04 environment verified.
- **Phase 2 (Visual Odometry Engine):** COMPLETED. Monocular VO with Shi-Tomasi + KLT optical flow + Essential Matrix.
- **Phase 3 (Visual SLAM & 2D Mapping):** COMPLETED. Keyframe graph, 3D landmark triangulation, Bresenham 2D occupancy grid, ORB loop closure.
- **Phase 4 (ROS 2 Jazzy Integration):** COMPLETED. Package `slam_mapping` compiled with `colcon`, publishing `/camera/image_raw`, `/visual_slam/pose`, `/visual_slam/trajectory`, `/map`, `/tf`, and `/visual_slam/status`.
- **CPU Real-Time Optimization:** COMPLETED. Reduced feature count to 150, subsampled raycasting (max 35 rays/KF), and non-blocking frame-drop guard to eliminate queuing lag and achieve smooth streaming on Intel UHD graphics.
- **Phase 5 (Lightweight 3D Visualization):** COMPLETED. RViz2 configuration (`slam_view.rviz`) with native WSLg hardware acceleration via `scripts/run_rviz.bat`, showing drone pose, 3D trajectory, 2D occupancy grid, camera feed, and 3D survivor target beacons.
- **Phase 6 (Survivor Detection Interface for Raksha):** COMPLETED.
  - ROS 2 Topic `/survivor_detections` subscriber listening for JSON bounding boxes.
  - Optical back-projection $K^{-1}$ + drone pose $[R_{wc}, t_{wc}]$ to triangulate 3D world coordinates $(X, Y, Z)$ in metric `map` frame.
  - Publishes 3D Red Beacon Spheres and Text Labels to `/survivor_markers` (`MarkerArray`).
  - Automatically stamps survivor locations onto `/map` 2D occupancy grid.
  - End-to-end verified with `scripts/mock_survivor_detector.py` and `scripts/test_survivor.bat`.
  - Comprehensive documentation created in `docs/RAKSHA_INTEGRATION_GUIDE.md`.

