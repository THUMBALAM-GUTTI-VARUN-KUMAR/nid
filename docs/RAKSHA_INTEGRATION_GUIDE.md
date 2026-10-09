# NIDAR AirMouse — Survivor Detection Integration Guide (Raksha's Module)

This document describes how Raksha's Computer Vision / Survivor Detection module integrates seamlessly with the **NIDAR AirMouse Visual SLAM & Localization Engine**.

---

## 1. ROS 2 Communication Architecture

```
+------------------------------------+             +-----------------------------------------+
|   Raksha's Detection Module        |             |   NIDAR Visual SLAM & Mapping Node      |
|   (YOLO / SSD / OpenCV Classifier) |             |   (slam_node.py in WSL2)                |
+------------------------------------+             +-----------------------------------------+
                  |                                                     |
                  |  Topic: /survivor_detections (std_msgs/String JSON) |
                  +---------------------------------------------------->|
                                                                        |-- Back-projects 2D bbox to 3D ray via K^-1
                                                                        |-- Triangulates 3D world coords (X, Y, Z)
                                                                        |-- Pins survivor onto 2D Occupancy Grid
                                                                        |-- Publishes /survivor_markers (MarkerArray)
                                                                        |   (Visible in RViz2 as 3D Red Beacon & Label)
```

---

## 2. Topic Specification

- **Topic Name:** `/survivor_detections`
- **Message Type:** `std_msgs/msg/String`
- **Format:** JSON payload with bounding box and confidence.

### JSON Payload Schema:
```json
{
  "id": "survivor_01",
  "class": "human_survivor",
  "confidence": 0.94,
  "bbox": [xmin, ymin, xmax, ymax],
  "depth": 2.2
}
```

| Field | Type | Description |
| :--- | :--- | :--- |
| `id` | string | Unique detection identifier (e.g., `"survivor_1"`, `"person_A"`). |
| `class` | string | Target class name (e.g., `"human_survivor"`). |
| `confidence` | float | Model detection confidence score ($0.0 \dots 1.0$). |
| `bbox` | list[int] | Bounding box pixel coordinates `[x_min, y_min, x_max, y_max]` in $640 \times 360$ image. |
| `depth` | float *(optional)* | Estimated depth in meters (if known from bounding box geometry or sensor; default $2.0\text{ m}$). |

---

## 3. Minimal Python Snippet for Raksha

Whenever your YOLO / object detection loop identifies a survivor in the drone camera frame, call:

```python
import json
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class SurvivorPublisher(Node):
    def __init__(self):
        super().__init__('survivor_publisher')
        self.pub = self.create_publisher(String, '/survivor_detections', 10)

    def report_survivor(self, detection_id, bbox, confidence=0.92, depth_m=2.0):
        """Call this function when your detector finds a person!"""
        payload = {
            "id": detection_id,
            "class": "human_survivor",
            "confidence": float(confidence),
            "bbox": [int(x) for x in bbox], # [xmin, ymin, xmax, ymax]
            "depth": float(depth_m),
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.pub.publish(msg)
        print(f"[REPORTED] {detection_id} sent to SLAM engine.")
```

---

## 4. What Happens Automatically Upon Detection

1. **3D World Coordinate Localization:**
   The SLAM engine calculates the survivor's exact $(X, Y, Z)$ coordinates in the global metric room frame (`map`).
2. **2D Occupancy Grid Pinning:**
   The survivor's coordinates are stamped onto the `/map` 2D grid as a high-priority obstacle/target cell, allowing autonomous navigation algorithms to plot an approach path.
3. **3D RViz2 Beacons:**
   A bright red beacon sphere and a 3D yellow floating text label appear immediately on `/survivor_markers` for operator ground station situational awareness.
