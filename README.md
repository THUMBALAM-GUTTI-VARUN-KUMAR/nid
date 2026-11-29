# NIDAR AirMouse — System Architecture & Integration Repository
### Mission: Air Mouse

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

## 1. System Architecture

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

## 2. Subsystem Architecture Overview

### 2.1 Simulation & Virtual Prototyping
- **Gazebo Environment:** Virtual disaster arena models with debris and obstacle collision geometry.
- **Drone Dynamics:** Micro-UAV quadrotor aerodynamics and inertial simulation.
- **Sensor Plugins:** Simulated video capture, 6-DOF IMU, and downward rangefinder feeds broadcasting to ROS 2.

### 2.2 ROS 2 Core Middleware & Frame Transforms
- **ROS 2 Jazzy (Ubuntu 24.04):** Core message routing, high-reliability and sensor-data QoS policies.
- **TF2 Coordinate Tree:** Continuous broadcast of `world` $\rightarrow$ `odom` $\rightarrow$ `base_link` $\rightarrow$ `camera_link`.
- **Launch Orchestration:** Multi-node lifecycle startup with centralized configuration parameters.

### 2.3 Environmental Sensing Suite
- **Sensor Drivers:** Monocular camera acquisition (640×360 @ 30 FPS), 6-DOF IMU, Ultrasonic/ToF rangefinder, and barometric altimeter.
- **Preprocessing & Filtering:** Low-pass filtering on inertial signals, outlier rejection on rangefinder readings, and ground-scale height calibration.

### 2.4 Visual SLAM & Continuous 2D Mapping
- **Optical Flow Tracking:** Shi-Tomasi corners + Lucas-Kanade pyramidal optical flow with bidirectional consistency check.
- **Relative Odometry:** Essential Matrix estimation with RANSAC outlier rejection, camera pose recovery, and scale integration.
- **2D Occupancy Grid Mapping:** 3D sparse landmark triangulation, floor plane projection, and Bresenham free-space raycasting.

### 2.5 Survivor Detection Engine
- **Target Detection:** Vision-based human/survivor classifier outputting bounding box coordinates, class labels, and detection confidence.
- **Payload Streaming:** Encapsulates detections into `/survivor_detections` JSON payloads for 3D georeferencing and map marker pinning.

### 2.6 Ground Control Station (GCS) Backend
- **Telemetry Server:** WebSockets and REST APIs streaming drone poses, velocities, battery/health metrics, and detection logs.
- **Bridge Layer:** Bi-directional conversion between native ROS 2 topics and web client protocols.
- **Mission Persistence:** Automated logging of flight trajectories and survivor coordinates for mission debriefs.

### 2.7 Ground Control Station (GCS) Frontend
- **Mission Dashboard:** Responsive multi-panel operator cockpit.
- **Live Visual Displays:** Heads-up camera overlay, top-down 2D trajectory canvas, and continuous occupancy grid viewer.
- **Tactical Alerts:** Visual survivor alert notifications with spatial coordinates and detection snapshots.

---

## 3. Communication & Interface Contracts

### ROS 2 Topics
| Topic Name | Message Type | Description |
| :--- | :--- | :--- |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | 640×360 BGR video frames @ 30 FPS. |
| `/sensors/imu` | `sensor_msgs/msg/Imu` | Filtered 6-DOF inertial measurements. |
| `/sensors/altitude` | `std_msgs/msg/Float32` | Metric drone altitude for scale resolution. |
| `/slam/pose` | `geometry_msgs/msg/PoseStamped` | Estimated 3D drone pose. |
| `/slam/trajectory` | `nav_msgs/msg/Path` | Accumulated flight path. |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Continuous 2D occupancy grid (0=free, 100=occupied, -1=unknown). |
| `/survivor_detections` | `std_msgs/msg/String` (JSON) | Bounding boxes, confidence, and target depth. |
| `/survivor_markers` | `visualization_msgs/msg/MarkerArray` | 3D visual beacons and labels. |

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
├── README.md                           # Master Architecture Overview
├── requirements.txt                    # Lightweight Python dependencies
├── pytest.ini                          # Automated test suite configuration
├── config/
│   └── camera_config.yaml              # Camera intrinsics, KLT & VO parameters
├── docs/
│   ├── SYSTEM_ARCHITECTURE.md          # Full System Architecture Specification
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
