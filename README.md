# NIDAR AirMouse — System Architecture & 5-Package ROS 2 Blueprint
### Clean 5-Package ROS 2 Jazzy Architecture • Raspberry Pi 4B + Pixhawk 6C / CUAV V6X + LD19 360° LiDAR

[![Test Suite](https://img.shields.io/badge/pytest-74%20passed-brightgreen.svg)](tests/)
[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy%20Jalisco-blue.svg)](ros2_ws/)
[![Ubuntu](https://img.shields.io/badge/OS-Ubuntu%2024.04%20LTS-orange.svg)]()
[![Hardware](https://img.shields.io/badge/Hardware-Raspberry%20Pi%204B%20%2B%20Pixhawk%206C-red.svg)]()
[![LiDAR](https://img.shields.io/badge/LiDAR-360%C2%B0%20LD19%202D-yellow.svg)]()

> **Mission Objective:** Autonomous indoor search-and-rescue Micro-UAV system navigating a 15m × 15m GPS-denied obstacle maze, detecting 6 human survivors, constructing a real-time 2D occupancy grid map via a 360° LD19 LiDAR + SLAM, and streaming telemetry to a Ground Control Station.

**GitHub Repository:** [https://github.com/THUMBALAM-GUTTI-VARUN-KUMAR/nid](https://github.com/THUMBALAM-GUTTI-VARUN-KUMAR/nid)  
**Detailed System Architecture Specification:** [docs/SYSTEM_ARCHITECTURE.md](docs/SYSTEM_ARCHITECTURE.md)  
**Survivor Detection Integration Guide:** [docs/RAKSHA_INTEGRATION_GUIDE.md](docs/RAKSHA_INTEGRATION_GUIDE.md)

---

## 1. Complete Repository Folder Tree

This repository organizes all NIDAR AirMouse autonomy nodes into a clean **5-Package ROS 2 Jazzy blueprint** designed for low CPU/RAM footprint on the Raspberry Pi 4B and Ubuntu 24.04:

```text
nidar/
├── .gitignore                        # Ignores build/, install/, log/, __pycache__/
├── README.md                         # Setup, build, and launch instructions
├── requirements.txt                  # Lightweight Python dependencies
├── pytest.ini                        # Automated test configuration
│
├── airmouse_px4/                     # Package 1: Flight controller communication
│   ├── package.xml                   # Package dependencies & metadata
│   ├── setup.py                      # Registers executable nodes & config files
│   ├── setup.cfg                     # ROS 2 Python script install paths
│   ├── resource/airmouse_px4         # Ament package marker file
│   ├── config/px4_params.yaml        # Battery threshold (10.5V), 20 Hz setpoint rate & speed caps
│   └── airmouse_px4/                 # Python source module
│       ├── __init__.py
│       ├── px4_state_node.py         # Monitors battery voltage, flight mode & PX4 health
│       ├── offboard_control_node.py  # Streams 20 Hz velocity commands to PX4
│       └── vehicle_odometry_node.py  # Reads fused drone position & speed from PX4 EKF2
│
├── airmouse_perception/              # Package 2: Sensors, 360 LiDAR fusion & survivor detection
│   ├── package.xml                   # Package dependencies & metadata
│   ├── setup.py                      # Registers executable nodes & config files
│   ├── setup.cfg                     # ROS 2 Python script install paths
│   ├── resource/airmouse_perception  # Ament package marker file
│   ├── config/perception_params.yaml # Camera FPS, TF-Luna range & 360 LiDAR safety radii
│   └── airmouse_perception/          # Python source module
│       ├── __init__.py
│       ├── camera_driver_node.py     # Captures live camera frames for survivor vision
│       ├── rangefinder_node.py       # Reads downward Benewake TF-Luna ground height
│       ├── obstacle_detection_node.py# 360-degree LiDAR scanner: Front, Left, Right, Rear sectors
│       ├── obstacle_fusion_node.py   # Combines 360 LiDAR wall distances & height clearances
│       └── survivor_detection_node.py# Detects human survivors from camera frames
│
├── airmouse_navigation/              # Package 3: Mission state machine & path planning
│   ├── package.xml                   # Package dependencies & metadata
│   ├── setup.py                      # Registers executable nodes & config files
│   ├── setup.cfg                     # ROS 2 Python script install paths
│   ├── resource/airmouse_navigation  # Ament package marker file
│   ├── config/nav_params.yaml        # Stop (0.65m) & slow (1.20m) radii, cruise speed & yaw rate
│   └── airmouse_navigation/          # Python source module
│       ├── __init__.py
│       ├── mission_manager_node.py   # Controls Takeoff -> Explore -> Return_Exit -> Land states
│       ├── path_planning_node.py     # Computes exploration & exit return routes
│       └── obstacle_avoidance_node.py# Steers or stops safely around 360 LiDAR detected walls
│
├── airmouse_gcs/                     # Package 4: Survivor map tagging & Ground Station link
│   ├── package.xml                   # Package dependencies & metadata
│   ├── setup.py                      # Registers executable nodes
│   ├── setup.cfg                     # ROS 2 Python script install paths
│   ├── resource/airmouse_gcs         # Ament package marker file
│   └── airmouse_gcs/                 # Python source module
│       ├── __init__.py
│       ├── map_manager_node.py       # Pins survivor coordinates onto 2D map & RViz beacons
│       ├── grid_exporter_node.py     # Streams throttled 2D map updates (2 Hz) to Ground Station
│       ├── mission_status_node.py    # Sends mission phase & alerts to Ground Station
│       └── telemetry_node.py         # Sends drone vitals summary to Ground Station
│
├── airmouse_bringup/                 # Package 5: Master launch files & SLAM configuration
│   ├── package.xml                   # Package dependencies & metadata
│   ├── setup.py                      # Installs launch/ and config/ directories
│   ├── setup.cfg                     # ROS 2 Python script install paths
│   ├── resource/airmouse_bringup     # Ament package marker file
│   ├── config/                       # YAML configuration folder
│   │   ├── sensor_offsets.yaml       # Mounting offsets: 360 LiDAR, camera & TF-Luna
│   │   └── slam_params.yaml          # 2D SLAM Toolbox settings (5 cm resolution, 12m max range)
│   └── launch/                       # ROS 2 startup launch files
│       ├── drone_tf.launch.py        # Links drone center (base_link), 360 LiDAR, camera, TF-Luna
│       └── full_mission.launch.py    # Launches all 5 packages & SLAM Toolbox with one command
│
├── simulation/                       # Gazebo Harmonic / Classic Simulation Assets
│   ├── generate_maze.py              # Script generating 15m x 15m partition arena
│   ├── worlds/nidar_maze.sdf         # 44 partition walls + 6 survivor mannequins (S1-S6)
│   └── models/x500_airmouse/         # Drone SDF with 360 LiDAR (lidar_2d_v2) & camera
│
├── slam_mapping/                     # Standalone Visual-LiDAR SLAM Python Engine
└── tests/                            # Automated pytest suite (74 tests passing)
```

---

## 2. Package-by-Package Node Reference

### Package 1: `airmouse_px4` (Flight Controller Communication)
| Node / Config | Type | Description |
|:---|:---:|:---|
| `px4_state_node.py` | Node | Monitors PX4 connection heartbeat, battery voltage, armed status, and flight mode. Triggers failsafe on critical battery (<10.0V). |
| `offboard_control_node.py` | Node | Streams continuous velocity setpoints at 20 Hz over MAVLink/micro-XRCE to maintain Offboard mode. |
| `vehicle_odometry_node.py` | Node | Reads fused drone position, heading, and speed from PX4 EKF2 and broadcasts `odom` $\rightarrow$ `base_link` TF2. |
| `px4_params.yaml` | Config | Low-battery threshold (10.5V), setpoint rate (20 Hz), and speed caps (1.2 m/s horizontal, 0.8 m/s vertical). |

### Package 2: `airmouse_perception` (Sensors, 360° LiDAR & Survivor Detection)
| Node / Config | Type | Description |
|:---|:---:|:---|
| `camera_driver_node.py` | Node | Captures live frames from onboard camera for survivor vision processing (`/camera/image_raw`). |
| `rangefinder_node.py` | Node | Reads downward distance from Benewake TF-Luna to measure exact metric ground clearance (`/rangefinder/altitude`). |
| `obstacle_detection_node.py` | Node | **360-Degree LiDAR Scanner:** Analyzes 360° ranges from LD19 LiDAR (`/scan`), segmenting into Front, Left, Right, and Rear sectors. Computes sector clearances and obstacle flags. |
| `obstacle_fusion_node.py` | Node | Fuses 360° LiDAR clearances with downward TF-Luna height into a unified safety summary (`/perception/safety_summary`). |
| `survivor_detection_node.py` | Node | Computer vision detecting human survivors and casualties, publishing structured JSON alerts (`/survivor_detections`). |
| `perception_params.yaml` | Config | Camera resolution/FPS, TF-Luna bounds, and 360° LiDAR safety distances (0.65m stop, 1.20m slow). |

### Package 3: `airmouse_navigation` (Autonomy & Path Planning)
| Node / Config | Type | Description |
|:---|:---:|:---|
| `mission_manager_node.py` | Node | State machine: `INIT` $\rightarrow$ `TAKEOFF` $\rightarrow$ `EXPLORE` $\rightarrow$ `RETURN_EXIT` $\rightarrow$ `LAND`. Manages mission timer and triggers return when all 6 survivors are found or battery is low. |
| `path_planning_node.py` | Node | Generates waypoints visiting all 6 rooms (S1–S6) and computes return path to entrance portal (0.5, 0.0). |
| `obstacle_avoidance_node.py` | Node | **360° LiDAR Reactive Steering:** Slows down at 1.20m, stops at 0.65m, and steers toward the sector with the largest clearance. Outputs `/cmd_vel`. |
| `nav_params.yaml` | Config | Stop distance (0.65m), slow radius (1.20m), cruise speed (0.50 m/s), turn rate (0.50 rad/s). |

### Package 4: `airmouse_gcs` (Map Tagging & Ground Station Link)
| Node / Config | Type | Description |
|:---|:---:|:---|
| `map_manager_node.py` | Node | Pins detected survivor $(x, y)$ coordinates onto the 2D map and publishes 3D cylinder markers and text labels (`/gcs/survivor_markers`). |
| `grid_exporter_node.py` | Node | Throttles live 2D occupancy grid updates from `slam_toolbox` to 2 Hz (`/gcs/throttled_map`) for Wi-Fi bandwidth saving. |
| `mission_status_node.py` | Node | Broadcasts human-readable mission phase, survivor count, and system alerts (`/gcs/mission_status`). |
| `telemetry_node.py` | Node | Streams unified battery, altitude, and drone pose telemetry at 5 Hz (`/gcs/telemetry`). |

### Package 5: `airmouse_bringup` (Startup Launch & 360° Mapping)
| Node / Config | Type | Description |
|:---|:---:|:---|
| `full_mission.launch.py` | Launch | Master startup file launching all 5 packages, static transforms, and 2D SLAM Toolbox together with one command. |
| `drone_tf.launch.py` | Launch | Static TF2 publisher linking `base_link` $\rightarrow$ `laser_link` (LD19 LiDAR), `camera_link`, and `rangefinder_link`. |
| `sensor_offsets.yaml` | Config | Physical sensor mounting positions: LiDAR $(0.12, 0.0, 0.26)$, Camera $(0.12, 0.0, 0.02)$, TF-Luna $(0.0, 0.0, -0.03)$. |
| `slam_params.yaml` | Config | SLAM Toolbox settings configured for 360° LD19 LiDAR: 5 cm resolution, 12 m max laser range, 10 Hz updates. |

---

## 3. Built-In ROS 2 & PX4 Modules

| Capability | Module Used | Role in System |
|:---|:---|:---|
| **LiDAR Driver** | `ldlidar_stl_ros2` | Official LD19 LiDAR driver installed on Pi 4B, reads serial packets and publishes 360° `/scan`. |
| **2D SLAM** | `slam_toolbox` | Official ROS 2 package performing 2D occupancy grid mapping and drone pose localization. |
| **IMU / EKF2** | PX4 EKF2 Estimator | Fuses accelerometer, gyro, and baro directly on Pixhawk / CUAV hardware. |
| **Flight Logging** | `ros2 bag record` | CLI tool recording sensor, map, and telemetry topics for post-flight debriefs. |

---

## 4. 360° LiDAR Sensor Specifications & Mounting Offsets

The primary mapping and obstacle-avoidance sensor is the **LD19 360° 2D LiDAR**:
- **Field of View:** Full 360° continuous horizontal rotation
- **Maximum Range:** 12.0 meters (reliable indoor range)
- **Minimum Range:** 0.15 meters (filters drone propellers and frame)
- **Scanning Frequency:** 10 Hz
- **Resolution:** 5 cm grid cell size configured in `slam_params.yaml`
- **Mounting Position (`laser_link`):**
  $$x = +0.12\text{ m},\quad y = 0.00\text{ m},\quad z = +0.26\text{ m}$$

---

## 5. Quick Start & Execution

### 1. Build All 5 Packages on Ubuntu / Raspberry Pi 4B
```bash
cd ~/nidar_ws
colcon build --symlink-install
source install/setup.bash
```

### 2. Launch Full Mission (All 5 Packages + 360° SLAM)
```bash
ros2 launch airmouse_bringup full_mission.launch.py
```

### 3. Launch Static Transforms Only
```bash
ros2 launch airmouse_bringup drone_tf.launch.py
```

### 4. Run Automated Test Suite (74 Tests Passing)
```bash
python -m pytest tests/ -v
```

### 5. Launch Ground Control Station Web Dashboard
```bash
python scripts/run_web_viewer.py --video 0 --port 8080
```
Open **[http://localhost:8080](http://localhost:8080)** to view the live dashboard.
