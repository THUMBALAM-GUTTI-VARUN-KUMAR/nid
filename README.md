# NIDAR AirMouse — System Architecture & Integration Repository
### TEAM INTEGRITY | Mission: Air Mouse

[![Test Suite](https://img.shields.io/badge/pytest-73%20passed-brightgreen.svg)](tests/)
[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy%20Jalisco-blue.svg)](ros2_ws/)
[![Ubuntu](https://img.shields.io/badge/WSL2-Ubuntu%2024.04%20Noble-orange.svg)]()
[![Platform](https://img.shields.io/badge/Host-Windows%2011%20%7C%20Intel%20UHD-lightgrey.svg)]()
[![Phase 1 Gate](https://img.shields.io/badge/Phase%201%20Verification-2026--10--15%20Verified-success.svg)]()

> **Mission Objective:** Autonomous indoor search-and-rescue Micro-UAV system operating in GPS-denied environments using monocular vision, environmental sensing, real-time 2D occupancy grid SLAM, deep survivor detection, and multi-operator Ground Control Station (GCS).

**GitHub Repository:** [https://github.com/THUMBALAM-GUTTI-VARUN-KUMAR/nid](https://github.com/THUMBALAM-GUTTI-VARUN-KUMAR/nid)  
**Detailed System Architecture Specification:** [docs/SYSTEM_ARCHITECTURE.md](docs/SYSTEM_ARCHITECTURE.md)  
**Engineering Progress Report:** [docs/PROGRESS_REPORT.md](docs/PROGRESS_REPORT.md)  
**Survivor Detection Integration Guide:** [docs/RAKSHA_INTEGRATION_GUIDE.md](docs/RAKSHA_INTEGRATION_GUIDE.md)

---

## 1. Team Integrity — Roles, Modules & Work Comparison Matrix

All modules completed **Phase 1 Verification** on **2026-10-15**. The matrix below allows direct comparison of everyone's responsibilities, subsystem ownership, inputs, and deliverable interfaces:

| # | Team Member | Primary Role | Tasks & Subsystem Owned | Codebase & Deliverable Assets | Input Dependencies | Output Interfaces & Deliverables | Phase 1 Verification |
|---|:---|:---|:---|:---|:---|:---|:---:|
| **1** | **B Sharana Basava** | **Team Lead** | Gazebo Simulation & Documenting | Gazebo `.world` arenas, URDF/SDF models, Gazebo ROS plugins, architecture docs | Robot mechanical specs, disaster arena schematics | `/sim/camera/image_raw`, `/sim/imu`, `/sim/range`, System Docs | **VERIFIED (2026-10-15)** |
| **2** | **Prajwal Kumar H** | **ROS 2** | Complete Software & ROS 2 Middleware | `package.xml`, `setup.py`, `airmouse_all.launch.py`, TF2 frame tree, QoS profiles | Sensor drivers, SLAM node, GCS node | Master TF2 tree (`world` $\rightarrow$ `odom` $\rightarrow$ `base_link` $\rightarrow$ `camera_link`), ROS 2 IPC | **VERIFIED (2026-10-15)** |
| **3** | **Sakshi N Hiremath** | **Sensing the Environment** | Complete Software (Sensors & Filtering) | Camera & IMU driver scripts, low-pass filter implementations | Monocular camera, 6-DOF IMU hardware | `/camera/image_raw` (640×360@30fps), `/sensors/imu` (filtered) | **VERIFIED (2026-10-15)** |
| **4** | **Undi Himavardhini** | **Sensing the Environment** | Complete Software (Sensors & Altimetry) | Ultrasonic / ToF rangefinder & Barometer drivers, sensor fusion module | Rangefinder sensor, Barometer hardware | `/sensors/range`, `/sensors/altitude`, Ground scale metric calibration | **VERIFIED (2026-10-15)** |
| **5** | **Ankita G Negalur** | **GCS & Presentations** | GCS Backend & Technical Presentations | Flask/FastAPI backend, WebSocket server, CSV telemetry logger, presentation slide decks | ROS 2 topics (`/slam/pose`, `/map`, `/survivor_markers`) | REST APIs (`/api/telemetry`, `/api/survivors`), WebSockets, Presentation Deck | **VERIFIED (2026-10-15)** |
| **6** | **Shri Raksha** | **Survivor Detection** | Complete Software (CV Detection Engine) | YOLOv8-nano / OpenCV detector, Bounding box JSON publisher | `/camera/image_raw` stream | `/survivor_detections` (JSON schema: ID, bbox, confidence, depth) | **VERIFIED (2026-10-15)** |
| **7** | **TG Varun Kumar** | **SLAM & 2D Mapping** | Complete Software (Visual SLAM & Mapping) | `slam_mapping/` package, `visual_odometry.py`, `occupancy_grid.py`, RViz2 profiles | `/camera/image_raw`, `/sensors/altitude`, `/survivor_detections` | `/slam/pose`, `/slam/trajectory`, `/map` (`nav_msgs/OccupancyGrid`), `/survivor_markers` | **VERIFIED (2026-10-15)** |
| **8** | **H Sai Keerthi** | **GCS** | GCS Frontend (Operator Dashboard) | HTML5/CSS3/JS UI dashboard, Canvas map renderer, HUD telemetry widgets | GCS Backend APIs & WebSocket streams | Interactive Web UI (`/`, `/camera`, `/trajectory`, `/occupancy`, `/survivor`, `/telemetry`) | **VERIFIED (2026-10-15)** |

---

## 2. System Architecture

```mermaid
flowchart TD
    %% SUBGRAPH 1: SIMULATION
    subgraph S1["1. Simulation (B Sharana Basava)"]
        GZ["Gazebo Harmonic / Classic"]
        WORLD["Virtual Arena (.world)"]
        UAV_MODEL["AirMouse URDF/SDF Model"]
        GZ_PLUGINS["Gazebo ROS Sensor Plugins"]
        WORLD --> GZ
        UAV_MODEL --> GZ
        GZ --> GZ_PLUGINS
    end

    %% SUBGRAPH 2: SENSING
    subgraph S2["2. Sensing the Environment (Sakshi Hiremath & Undi Himavardhini)"]
        CAM["Monocular Camera (640x360@30fps)"]
        IMU["6-DOF IMU (Accel & Gyro)"]
        RANGE["Ultrasonic / ToF Rangefinder"]
        ALT["Barometric Altimeter"]
        FILT["Noise Filters & Metric Scale Calibrator"]
        CAM --> FILT
        IMU --> FILT
        RANGE --> FILT
        ALT --> FILT
    end

    %% SUBGRAPH 3: ROS 2 CORE
    subgraph S3["3. ROS 2 Middleware (Prajwal Kumar H)"]
        ROS_CORE["ROS 2 Jazzy Core (WSL2 / Linux)"]
        TF_TREE["TF2 Transform Tree (world -> odom -> base_link -> camera_link)"]
        LAUNCH["Master Launch Orchestrator"]
        ROS_CORE --- TF_TREE
        LAUNCH --> ROS_CORE
    end

    GZ_PLUGINS -- "Simulated Feeds" --> ROS_CORE
    FILT -- "Filtered Sensor Topics" --> ROS_CORE

    %% SUBGRAPH 4: AUTONOMY
    subgraph S4["4. Visual SLAM & 2D Mapping (TG Varun Kumar)"]
        KLT["KLT Optical Flow Tracker"]
        VO["Essential Matrix (RANSAC) & VO"]
        KEY["Keyframes & Triangulation"]
        OCC["Bresenham 2D Occupancy Grid Engine"]
        KLT --> VO --> KEY --> OCC
    end

    subgraph S5["5. Survivor Detection (Shri Raksha)"]
        DET["YOLO / SSD Human Detection"]
        BBOX["BBox & Depth Estimator"]
        DET --> BBOX
    end

    ROS_CORE -- "/camera/image_raw" --> KLT
    ROS_CORE -- "/camera/image_raw" --> DET
    ROS_CORE -- "/sensors/altitude, /sensors/imu" --> VO
    BBOX -- "/survivor_detections (JSON)" --> OCC
    OCC -- "/slam/pose, /map, /survivor_markers" --> ROS_CORE

    %% SUBGRAPH 5: GCS
    subgraph S6["6. GCS Backend (Ankita G Negalur)"]
        BACKEND["FastAPI / Flask / WebSocket Server"]
        BRIDGE["ROS2-to-Web Telemetry Bridge"]
        LOGGER["Mission Telemetry DB & CSV Exporter"]
        BRIDGE --> BACKEND --> LOGGER
    end

    subgraph S7["7. GCS Frontend (H Sai Keerthi)"]
        UI_MAIN["Master Operator Dashboard"]
        UI_CAM["Live HUD with Tracked Features"]
        UI_MAP["2D Occupancy Grid & Flight Path"]
        UI_ALERT["Survivor Alert Flasher"]
        UI_MAIN --- UI_CAM
        UI_MAIN --- UI_MAP
        UI_MAIN --- UI_ALERT
    end

    ROS_CORE -- "ROS2 Topics" --> BRIDGE
    BACKEND -- "WebSockets / REST" --> UI_MAIN
```

---

## 3. Communication & Interface Contracts

### ROS 2 Topics
- `/camera/image_raw` (`sensor_msgs/msg/Image`): 640×360 BGR video frames @ 30 FPS.
- `/sensors/imu` (`sensor_msgs/msg/Imu`): Filtered 6-DOF inertial measurements.
- `/sensors/altitude` (`std_msgs/msg/Float32`): Metric drone altitude for scale resolution.
- `/slam/pose` (`geometry_msgs/msg/PoseStamped`): Estimated 3D drone pose.
- `/slam/trajectory` (`nav_msgs/msg/Path`): Accumulated flight path.
- `/map` (`nav_msgs/msg/OccupancyGrid`): Continuous 2D occupancy grid (0=free, 100=occupied, -1=unknown).
- `/survivor_detections` (`std_msgs/msg/String` JSON): Bounding boxes, confidence, and target depth.
- `/survivor_markers` (`visualization_msgs/msg/MarkerArray`): 3D visual beacons and labels.

### Survivor Detection JSON Schema (`/survivor_detections`)
```json
{
  "id": "survivor_01",
  "class": "human_survivor",
  "confidence": 0.94,
  "bbox": [180, 95, 340, 290],
  "depth": 2.2
}
```

---

## 4. Repository Structure

```text
nidar/
├── README.md                           # Master Architecture & Team Integrity Overview
├── requirements.txt                    # Lightweight Python dependencies
├── pytest.ini                          # Automated test suite configuration
├── config/
│   └── camera_config.yaml              # Camera intrinsics, KLT & VO parameters
├── docs/
│   ├── SYSTEM_ARCHITECTURE.md          # Full System Architecture & Member Work Specification
│   ├── PROGRESS_REPORT.md              # Detailed Engineering & Verification Log
│   └── RAKSHA_INTEGRATION_GUIDE.md     # Interface Guide for Survivor Detection Module
├── data/
│   ├── indoor_test.mp4                 # Synthetic 3D corridor test sequence
│   ├── slam_trajectory.csv             # Recorded 3D poses and timestamps
│   └── trajectory_output.csv           # Recorded odometry trajectory
├── ros2_ws/                            # ROS 2 Jazzy Workspace (WSL2 Ubuntu 24.04)
│   └── src/
│       └── slam_mapping/               # ROS 2 SLAM & Occupancy Grid Package
│           ├── package.xml
│           ├── setup.py
│           ├── launch/                 # ROS 2 launch files
│           ├── rviz/slam_view.rviz     # RViz2 3D visualization configuration
│           └── slam_mapping/           # Core ROS 2 Python nodes
├── scripts/
│   ├── inspect_environment.py          # System inspection & profiling
│   ├── generate_sample_video.py        # Synthetic test video generator
│   ├── run_video_odometry.py           # Native OpenCV desktop VO runner
│   ├── run_web_viewer.py               # Multi-UI Web Telemetry & SLAM Dashboard (GCS)
│   ├── run_separate_windows.py         # Multi-window desktop GUI layout
│   ├── run_separate_windows.bat        # Windows launcher for multi-window GUI
│   └── run_rviz.bat                    # WSLg launcher for hardware-accelerated RViz2
├── slam_mapping/                       # Core Standalone SLAM Engine
│   ├── __init__.py
│   ├── video_reader.py                 # Resizing & frame rate generator
│   ├── feature_tracker.py              # KLT optical flow + Shi-Tomasi corners
│   ├── visual_odometry.py              # Essential Matrix RANSAC & relative pose accumulation
│   ├── visual_slam.py                  # Integrated SLAM pipeline
│   ├── keyframe.py                     # Keyframe selector & 3D landmark triangulator
│   ├── occupancy_grid.py               # 2D occupancy grid with Bresenham raycasting
│   ├── trajectory_visualizer.py        # Multi-panel visualization engine
│   └── mapping.py                      # Target georeferencing & survivor registry
└── tests/                              # Automated Test Suite (73 Tests)
    ├── test_comprehensive.py           # End-to-end integration tests
    ├── test_feature_tracker.py         # KLT optical flow verification
    ├── test_keyframe.py                # Keyframe selection & triangulation tests
    ├── test_occupancy_grid.py          # Occupancy grid & raycasting tests
    ├── test_video_reader.py            # Video decoding & downscaling tests
    ├── test_visual_odometry.py         # Essential matrix & stationary check tests
    └── test_visual_slam.py             # Full SLAM integration tests
```

---

## 5. Quick Start & Execution

### 1. Run Automated Test Suite (73 Tests Passed)
```bash
python -m pytest tests/
```

### 2. Launch Multi-UI Web Dashboard (Ground Control Station)
```bash
python scripts/run_web_viewer.py --video data/indoor_test.mp4 --port 8080
```
Open **[http://localhost:8080](http://localhost:8080)** to access:
- **Master Mission Dashboard:** `http://localhost:8080/`
- **Live Camera & KLT Tracking:** `http://localhost:8080/camera`
- **2D Flight Trajectory:** `http://localhost:8080/trajectory`
- **Continuous 2D Occupancy Grid:** `http://localhost:8080/occupancy`
- **Survivor Detection Console:** `http://localhost:8080/survivor`
- **Flight Instruments HUD:** `http://localhost:8080/telemetry`

### 3. Launch Multi-Window Desktop Layout
```cmd
scripts\run_separate_windows.bat
```

### 4. Launch Hardware-Accelerated 3D RViz2 (ROS 2 / WSLg)
```cmd
scripts\run_rviz.bat
```
