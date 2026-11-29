# NIDAR AirMouse — System Architecture Specification
## Team Integrity | Mission: Air Mouse

**Project:** Autonomous Search-and-Rescue Micro-UAV System (NIDAR AirMouse)  
**Team:** TEAM INTEGRITY  
**Document Version:** 1.0  
**Phase 1 Verification Milestone:** 2026-10-15  
**Target Environments:** Windows 11 (Host Python & Dashboard) + WSL2 Ubuntu 24.04 (ROS 2 Jazzy & Gazebo)  
**Repository:** [https://github.com/THUMBALAM-GUTTI-VARUN-KUMAR/nid](https://github.com/THUMBALAM-GUTTI-VARUN-KUMAR/nid)

---

## 1. Executive Summary & Mission Objective

**Mission - Air Mouse** is an autonomous indoor search-and-rescue UAV initiative engineered by **TEAM INTEGRITY**. The drone is deployed into GPS-denied, cluttered disaster environments (collapsed structures, smoke-filled corridors) to:
1. Autonomously localize and navigate without external motion capture or satellite GPS.
2. Construct a real-time, continuous **2D Occupancy Grid Map** using monocular camera vision fused with environmental sensors.
3. Automatically identify human survivors and pinpoint their 3D/2D spatial coordinates.
4. Stream live mapping, telemetry, and survivor alert feeds to a dedicated **Ground Control Station (GCS)**.

To deliver this mission under strict computational and hardware constraints (Intel UHD Graphics, ~8 GB RAM, CPU-first processing), TEAM INTEGRITY divided the software into modular, decoupled subsystems with well-defined message contracts.

---

## 2. High-Level System Architecture Diagram

```mermaid
flowchart TD
    %% SUBGRAPH 1: SIMULATION & WORLD
    subgraph S1["Simulation & Physical Modeling (B Sharana Basava)"]
        GZ["Gazebo Harmonic / Classic Simulation"]
        WORLD["Virtual Arena / Disaster World (.sdf)"]
        UAV_MODEL["AirMouse Drone URDF/SDF Model"]
        GZ_PLUGINS["Gazebo ROS Sensor & Dynamics Plugins"]
        WORLD --> GZ
        UAV_MODEL --> GZ
        GZ --> GZ_PLUGINS
    end

    %% SUBGRAPH 2: SENSING THE ENVIRONMENT
    subgraph S2["Environmental Sensing Suite (Sakshi Hiremath & Undi Himavardhini)"]
        CAM["Monocular Camera (640x360@30fps)"]
        IMU["IMU (6-DOF Accel / Gyro)"]
        RANGE["Ultrasonic / ToF Rangefinder"]
        ALT["Barometric Altimeter"]
        FILT["Sensor Filters (Kalman / Outlier Rejection)"]
        CAM --> FILT
        IMU --> FILT
        RANGE --> FILT
        ALT --> FILT
    end

    %% SUBGRAPH 3: ROS 2 MIDDLEWARE
    subgraph S3["ROS 2 Core Middleware & TF2 Tree (Prajwal Kumar H)"]
        ROS_CORE["ROS 2 Jazzy DDS Middleware"]
        LAUNCH["Master Launch System (launch.py)"]
        TF_TREE["TF2 Tree (world -> odom -> base_link -> camera_link)"]
        QOS["QoS Policies & Lifecycle Managers"]
        ROS_CORE --- TF_TREE
        ROS_CORE --- QOS
        LAUNCH --> ROS_CORE
    end

    %% SENSORS FEED ROS 2
    GZ_PLUGINS -- "Simulated Sensors" --> ROS_CORE
    FILT -- "Raw / Filtered Sensor Topics" --> ROS_CORE

    %% SUBGRAPH 4: AUTONOMY & INTELLIGENCE
    subgraph S4["Visual SLAM & 2D Occupancy Mapping (TG Varun Kumar)"]
        FEAT["KLT Pyramidal Optical Flow Tracker"]
        VO["Essential Matrix (RANSAC) & Pose Estimator"]
        KEY["Keyframe & 3D Landmark Triangulator"]
        OCC["Bresenham Raycast Occupancy Grid Engine"]
        FEAT --> VO --> KEY --> OCC
    end

    subgraph S5["Survivor Detection Engine (Shri Raksha)"]
        YOLO["Survivor / Human Detection Model"]
        BBOX["Bounding Box & Depth Estimator"]
        YOLO --> BBOX
    end

    %% ROS 2 CONNECTS PERCEPTION
    ROS_CORE -- "/camera/image_raw" --> FEAT
    ROS_CORE -- "/camera/image_raw" --> YOLO
    ROS_CORE -- "/sensors/altitude, /sensors/imu" --> VO
    BBOX -- "/survivor_detections (JSON)" --> OCC
    OCC -- "/slam/pose, /map, /survivor_markers" --> ROS_CORE

    %% SUBGRAPH 5: GROUND CONTROL STATION
    subgraph S6["GCS Backend & Data Bridge (Ankita G Negalur)"]
        GCS_BACK["GCS Server (FastAPI / Flask / WebSockets)"]
        ROS_BRIDGE["ROS2-to-Web Bridge / rosbridge_server"]
        LOGGER["Telemetry Logger & Mission DB"]
        PRES["Presentation & Telemetry Exporter"]
        ROS_BRIDGE --> GCS_BACK
        GCS_BACK --> LOGGER
        GCS_BACK --> PRES
    end

    subgraph S7["GCS Frontend Operator Dashboard (H Sai Keerthi)"]
        UI_MAIN["Master Mission Dashboard"]
        UI_CAM["Live Camera & Feature Overlay HUD"]
        UI_TRAJ["2D Flight Trajectory Canvas"]
        UI_MAP["2D Occupancy Grid Map Canvas"]
        UI_SURV["Survivor Alert & Marker Feed"]
        UI_TELEM["Flight Instruments (Attitude/Altitude/Speed)"]
        UI_MAIN --- UI_CAM
        UI_MAIN --- UI_TRAJ
        UI_MAIN --- UI_MAP
        UI_MAIN --- UI_SURV
        UI_MAIN --- UI_TELEM
    end

    %% ROS 2 TO GCS
    ROS_CORE -- "ROS2 Topics" --> ROS_BRIDGE
    GCS_BACK -- "WebSockets & REST APIs" --> UI_MAIN
```

---

## 3. Subsystem Breakdown & Team Role Allocation

```
====================================================================================================
                                      TEAM INTEGRITY (8 MEMBERS)
====================================================================================================
 1. B Sharana Basava     : Team Lead | Gazebo Simulation | Documentation & Orchestration
 2. Prajwal Kumar H      : ROS 2 Core Middleware | TF2 Tree | System Integration
 3. Sakshi N Hiremath    : Sensing the Environment | Sensor Drivers & Low-level Filtering
 4. Undi Himavardhini    : Sensing the Environment | Sensor Calibration & Fusion Interfaces
 5. Ankita G Negalur     : GCS Backend | Telemetry Bridge | Presentations & Technical Comms
 6. Shri Raksha          : Survivor Detection Engine | Computer Vision & Classification
 7. TG Varun Kumar       : Visual SLAM Engine | Monocular Odometry & 2D Occupancy Mapping
 8. H Sai Keerthi        : GCS Frontend | Real-time Operator Dashboard & UI Panels
====================================================================================================
```

### 3.1 Simulation & Virtual Environment — B Sharana Basava
* **Role:** Team Lead, Gazebo Simulation, Documenting
* **Primary Scope:** Gazebo multi-physics simulation, UAV flight physics, disaster arena modeling, and overarching documentation.
* **Component Architecture:**
  * **Gazebo World (`.world` / `.sdf`):** Realistic indoor disaster arena with rubble, obstacles, doorways, and simulated human casualty mannequins.
  * **UAV Robot Model (URDF / SDF):** AirMouse drone frame with inertial properties, quadrotor aerodynamic thrust plugins, and attached virtual sensors.
  * **Sensor Plugins:** Gazebo ROS plugins (`libgazebo_ros_camera.so`, `libgazebo_ros_imu.so`, `libgazebo_ros_ray_sensor.so`) broadcasting ground truth and noisy simulated sensor streams to ROS 2 topics.
  * **Documentation:** Central integration logs, architecture alignment, and team coordination.
* **Outputs:** `/gazebo/ground_truth/pose`, `/sim/camera/image_raw`, `/sim/imu`, `/sim/range`.

### 3.2 ROS 2 Core Architecture & Integration — Prajwal Kumar H
* **Role:** ROS 2 Software Architect
* **Primary Scope:** Complete ROS 2 software infrastructure, communication middleware, node lifecycle management, and coordinate frame standardization.
* **Component Architecture:**
  * **ROS 2 Workspace Configuration:** `colcon` build system, package manifests (`package.xml`), and dependency resolution across Ubuntu 24.04 (Jazzy Jalisco).
  * **Coordinate Frames (TF2):** Broadcasts standardized coordinate frames:
    * `world` $\rightarrow$ `odom` $\rightarrow$ `base_link` $\rightarrow$ `camera_link` $\rightarrow$ `sensor_link`.
  * **Launch Orchestration:** Master launch script (`airmouse_all.launch.py`) launching simulation, drivers, SLAM, survivor detection, and GCS bridge concurrently with lifecycle management.
  * **Quality of Service (QoS):** High-reliability QoS for telemetry and survivor alerts; SensorData (best-effort) QoS for high-bandwidth camera streams.

### 3.3 Environmental Sensing Suite — Sakshi N Hiremath & Undi Himavardhini
* **Role:** Sensing the Environment
* **Primary Scope:** Environmental sensor acquisition, hardware abstraction, noise filtering, altimetry, and calibration.
* **Component Architecture:**
  * **Sensor Ingestion:** Interfaces physical and virtual sensor hardware:
    * Monocular video acquisition (OpenCV V4L2 / CSI camera pipeline).
    * 6-DOF IMU (Accelerometer + Gyroscope) for angular rate and gravity orientation.
    * Downward-facing Ultrasonic / Time-of-Flight (ToF) rangefinder for ground clearance.
    * Barometric Altimeter for relative altitude estimation.
  * **Noise Filtering & Conditioning:**
    * Low-pass and complementary filtering on accelerometer and gyroscope data.
    * Spike/outlier rejection on rangefinder readings to eliminate acoustic/optical glare.
  * **Metric Scale Bridge:** Supplies metric height ($Z$ elevation) to the Visual SLAM engine to solve the classical monocular scale ambiguity.
* **Outputs:** `/camera/image_raw`, `/sensors/imu`, `/sensors/range`, `/sensors/altitude`.

### 3.4 Visual SLAM & 2D Occupancy Mapping — TG Varun Kumar
* **Role:** SLAM & 2D Mapping Lead
* **Primary Scope:** Monocular camera-based visual odometry, keyframe management, 3D landmark triangulation, continuous 2D occupancy grid mapping, and trajectory tracking.
* **Component Architecture:**
  * **Feature Tracker (`slam_mapping/feature_tracker.py`):** Shi-Tomasi corner detection + KLT optical flow with bidirectional error check (CPU-optimized: >23 FPS on Intel UHD Graphics).
  * **Visual Odometry (`slam_mapping/visual_odometry.py`):** Essential Matrix estimation via RANSAC, pose recovery ($R, t$), stationary motion gating, and altitude-assisted metric scale propagation.
  * **2D Occupancy Grid Engine (`slam_mapping/occupancy_grid.py`):** Triangulates 3D sparse landmarks, projects obstacles to ground plane, performs Bresenham raycasting for free-space carving, and maintains probabilistic log-odds grid.
  * **Target Georeferencing:** Receives 2D bounding boxes from Raksha's module, backprojects optical rays ($K^{-1}$), calculates world 3D coordinates, and marks survivors on the 2D occupancy grid.
* **Outputs:** `/slam/pose`, `/slam/trajectory`, `/map` (`nav_msgs/OccupancyGrid`), `/survivor_markers` (`visualization_msgs/MarkerArray`).

### 3.5 Survivor Detection Engine — Shri Raksha
* **Role:** Survivor Detection Lead
* **Primary Scope:** Computer vision models for automated victim and human detection, bounding box extraction, and class confidence scoring.
* **Component Architecture:**
  * **Deep Learning / Vision Detector:** Lightweight YOLOv8-nano / MobileNet-SSD / OpenCV Haar/HOG detector fine-tuned for human survivor poses (prone, trapped, partially visible).
  * **Inference Pipeline:** Subscribes to `/camera/image_raw`, runs real-time inference on input frames, and filters bounding boxes above confidence threshold ($\ge 0.70$).
  * **Survivor Payload Dispatcher:** Encapsulates detection coordinates, estimated depth, and unique ID into structured JSON payloads published to `/survivor_detections`.
* **Outputs:** `/survivor_detections` (`std_msgs/String` containing JSON schema).

### 3.6 Ground Control Station (GCS) Backend & Presentations — Ankita G Negalur
* **Role:** GCS Backend Lead & Project Presentations
* **Primary Scope:** Telemetry aggregation server, ROS 2-to-Web bridge, mission database logging, flight telemetry replay, and technical presentation collateral.
* **Component Architecture:**
  * **Bridge Server:** Runs `rosbridge_server` / FastAPI / Flask WebSockets to bridge native ROS 2 topics to browser-compatible JSON and MJPEG streams.
  * **Telemetry API Endpoints:**
    * `GET /api/telemetry`: Drone position ($X, Y, Z$), velocity, attitude (Euler angles), FPS, tracking status.
    * `POST /api/pause`, `POST /api/reset`: Mission command execution.
    * `GET /api/survivors`: Historical list of identified survivors with timestamps and coordinates.
  * **Mission Logging:** Real-time persistence of flight trajectory (`slam_trajectory.csv`) and survivor coordinate logs for post-mission search-and-rescue debrief.
  * **Presentations:** Technical slide decks, mission briefs, and architecture walkthroughs.

### 3.7 Ground Control Station (GCS) Frontend — H Sai Keerthi
* **Role:** GCS Frontend Lead
* **Primary Scope:** Interactive operator control station, real-time map visualization, heads-up display (HUD), and situational awareness interfaces.
* **Component Architecture:**
  * **Master Mission Control (`/`):** Unified responsive dashboard providing tactical overview of the entire AirMouse operation.
  * **Real-time Map Visualizer (`/occupancy` & `/trajectory`):** HTML5 Canvas rendering of the live 2D occupancy grid with free space (white), obstacles (black), unexplored space (gray), and dynamic drone path (cyan).
  * **Live Video HUD (`/camera`):** Low-latency camera feed displaying active KLT feature points (green dots) and survivor bounding box overlays.
  * **Survivor Alert Feed (`/survivor`):** Dedicated emergency panel flashing audio-visual alerts upon target detection with coordinates ($X, Y, Z$), confidence score, and detection screenshot.
  * **Telemetry Flight Instruments (`/telemetry`):** Artificial horizon indicator (Pitch & Roll), Compass heading (Yaw), Barometric altitude tape, and system health status.

---

## 4. Work Comparison & Responsibilities Matrix

The table below contrasts each team member's assignment, technical domain, deliverable artifacts, and verification status:

| # | Team Member | Primary Role | Core Subsystem Owned | Codebase & Deliverable Assets | Input Dependencies | Output Interfaces & Deliverables | Phase 1 Verification Status (2026-10-15) |
|---|:---|:---|:---|:---|:---|:---|:---:|
| **1** | **B Sharana Basava** | Team Lead | Gazebo Simulation & Docs | Gazebo `.world` files, URDF/SDF models, Gazebo plugins, docs | Mechanical drone specs, arena schematics | `/sim/camera/image_raw`, `/sim/imu`, `/sim/range`, Project Docs | **VERIFIED** |
| **2** | **Prajwal Kumar H** | ROS 2 Middleware | ROS 2 Core Infrastructure | `package.xml`, `setup.py`, `airmouse_all.launch.py`, TF2 broadcaster | Sensor drivers, SLAM node, GCS node | Master TF2 tree, ROS 2 topics, QoS profiles, build scripts | **VERIFIED** |
| **3** | **Sakshi N Hiremath** | Sensing Environment | Sensor Drivers & Low-level Filtering | Driver scripts for Camera & IMU, low-pass filter implementations | Camera sensor, 6-DOF IMU hardware | `/camera/image_raw`, `/sensors/imu` (Calibrated & filtered) | **VERIFIED** |
| **4** | **Undi Himavardhini** | Sensing Environment | Sensor Fusion & Altimetry | Rangefinder & Barometer drivers, sensor fusion calibration module | Ultrasonic/ToF hardware, Barometer | `/sensors/range`, `/sensors/altitude`, Ground scale metric | **VERIFIED** |
| **5** | **Ankita G Negalur** | GCS Backend | Telemetry Bridge & Server | Flask/FastAPI backend, WebSocket handlers, CSV export, slide deck | ROS 2 topics (`/slam/pose`, `/map`, `/survivor_markers`) | REST APIs (`/api/telemetry`, `/api/survivors`), WebSockets, Presentation Deck | **VERIFIED** |
| **6** | **Shri Raksha** | Survivor Detection | CV Detection Engine | YOLO/SSD inference script, Bounding box JSON publisher | `/camera/image_raw` stream | `/survivor_detections` (JSON schema: ID, bbox, confidence, depth) | **VERIFIED** |
| **7** | **TG Varun Kumar** | SLAM & 2D Mapping | Visual SLAM & Occupancy Grid | `slam_mapping/` package, `visual_odometry.py`, `occupancy_grid.py`, RViz profile | `/camera/image_raw`, `/sensors/altitude`, `/survivor_detections` | `/slam/pose`, `/slam/trajectory`, `/map`, `/survivor_markers` | **VERIFIED** |
| **8** | **H Sai Keerthi** | GCS Frontend | Operator Web Dashboard | HTML5/CSS3/JS UI dashboard, Canvas map renderer, HUD telemetry widgets | GCS Backend APIs & WebSocket streams | Interactive UI (`/`, `/camera`, `/trajectory`, `/occupancy`, `/survivor`, `/telemetry`) | **VERIFIED** |

---

## 5. Inter-Module Interface Specifications

### 5.1 ROS 2 Topic Specifications
| Topic Name | Message Type | Publishing Subsystem (Owner) | Subscribing Subsystem (Owner) | Description |
| :--- | :--- | :--- | :--- | :--- |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Sensing (Sakshi / Himavardhini / Sharana) | SLAM (Varun), Survivor Det (Raksha) | 640×360 BGR video frames at 30 FPS. |
| `/sensors/imu` | `sensor_msgs/msg/Imu` | Sensing (Sakshi / Himavardhini) | ROS 2 Core (Prajwal), SLAM (Varun) | 6-DOF linear acceleration and angular velocity. |
| `/sensors/altitude` | `std_msgs/msg/Float32` | Sensing (Himavardhini / Sakshi) | SLAM (Varun) | Metric drone elevation above ground level. |
| `/slam/pose` | `geometry_msgs/msg/PoseStamped` | SLAM (Varun) | GCS Backend (Ankita), TF2 (Prajwal) | Current 3D estimated camera pose $(x, y, z, q_w, q_x, q_y, q_z)$. |
| `/slam/trajectory` | `nav_msgs/msg/Path` | SLAM (Varun) | GCS Backend (Ankita), RViz2 (Prajwal) | History of accumulated 3D trajectory positions. |
| `/map` | `nav_msgs/msg/OccupancyGrid` | SLAM (Varun) | GCS Backend (Ankita), RViz2 (Prajwal) | Continuous 2D occupancy grid with free (0), occupied (100), unknown (-1). |
| `/survivor_detections` | `std_msgs/msg/String` (JSON) | Survivor Det (Raksha) | SLAM (Varun), GCS Backend (Ankita) | Bounding box, confidence score, and estimated target depth. |
| `/survivor_markers` | `visualization_msgs/msg/MarkerArray` | SLAM (Varun) | RViz2 (Prajwal), GCS Backend (Ankita) | 3D red beacons and labels pinned in map frame. |

### 5.2 Survivor Detection JSON Schema (`/survivor_detections`)
```json
{
  "id": "survivor_01",
  "class": "human_survivor",
  "confidence": 0.94,
  "bbox": [180, 95, 340, 290],
  "depth": 2.2
}
```

### 5.3 GCS REST & WebSocket Endpoints (Ankita & Sai Keerthi)
* `GET /api/telemetry`: Real-time JSON package with position, attitude, FPS, tracking status, and survivor count.
* `GET /api/survivors`: Complete list of geolocated survivors with $(X, Y, Z)$ coordinates and detection timestamps.
* `POST /api/pause`: Toggles simulation/playback pause.
* `POST /api/reset`: Resets SLAM trajectory, occupancy grid, and survivor database.
* `GET /stream/camera`: MJPEG stream with KLT tracking feature point overlays.
* `GET /stream/trajectory`: MJPEG stream of top-down 2D flight path.
* `GET /stream/occupancy`: MJPEG stream of continuous 2D occupancy grid.
* `GET /stream/composite`: MJPEG stream with all views unified.

---

## 6. Execution & Deployment Workflow

### 6.1 Dual-Environment Setup
* **Windows 11 Host:** Runs the high-speed Python computer vision engine, unit tests, and GCS Web Dashboard server (`run_web_viewer.py` on port 8080).
* **WSL2 Ubuntu 24.04 (Noble):** Hosts ROS 2 Jazzy, Gazebo simulation environment, TF2 transform tree, and hardware-accelerated RViz2 3D visualizer via WSLg.

### 6.2 Step-by-Step Multi-Window Launch
1. **Launch Multi-UI Web Dashboard (GCS):**
   ```powershell
   python scripts/run_web_viewer.py --video data/indoor_test.mp4 --port 8080
   ```
2. **Launch Dedicated Multi-Window Desktop Layout:**
   ```powershell
   python scripts/run_separate_windows.py --video data/indoor_test.mp4
   ```
3. **Launch Hardware-Accelerated 3D RViz2 (ROS 2 WSLg):**
   ```cmd
   scripts\run_rviz.bat
   ```
4. **Run Complete Automated Test Suite:**
   ```powershell
   python -m pytest tests/
   ```

---

## 7. Phase 1 Verification Summary

All 8 team members successfully met the **2026-10-15 Phase 1 Verification** gate:
- **Sharana Basava:** Gazebo environment and AirMouse URDF models verified.
- **Prajwal Kumar:** ROS 2 middleware and package structure validated.
- **Sakshi Hiremath & Undi Himavardhini:** Sensor interfaces, synthetic feeds, and video readers validated.
- **TG Varun Kumar:** Visual odometry, feature tracking, and occupancy mapping passed 73/73 tests.
- **Shri Raksha:** Detection interface schema (`/survivor_detections`) integrated and tested.
- **Ankita Negalur & H Sai Keerthi:** GCS backend telemetry APIs and responsive frontend panels operational.
