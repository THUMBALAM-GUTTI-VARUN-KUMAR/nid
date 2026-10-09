#!/usr/bin/env python3
"""
NIDAR AirMouse - Mock Survivor Detector for Raksha's Module
Publishes simulated YOLO/vision bounding box detections to /survivor_detections.
Allows testing 3D survivor triangulation and RViz/map marker visualization.
"""

import sys
import json
import time

try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
except ImportError:
    print("Error: ROS 2 environment not sourced.")
    sys.exit(1)


class MockSurvivorDetector(Node):
    def __init__(self):
        super().__init__('mock_survivor_detector')
        self.pub = self.create_publisher(String, '/survivor_detections', 10)
        self.count = 0

        self.get_logger().info("Mock Survivor Detector ready.")
        self.get_logger().info("Publishing simulated detections to /survivor_detections...")

    def send_detection(self, survivor_id: str = "survivor_A", confidence: float = 0.94):
        self.count += 1
        # Simulated bounding box near image center [xmin, ymin, xmax, ymax]
        payload = {
            "id": survivor_id,
            "class": "human_survivor",
            "confidence": confidence,
            "bbox": [220, 110, 420, 310],
            "depth": 2.2, # Optional estimated distance in meters
        }

        msg = String()
        msg.data = json.dumps(payload)
        self.pub.publish(msg)
        print(f"[{time.strftime('%H:%M:%S')}] Published Survivor Detection: {payload['id']} (Conf: {int(confidence*100)}%, BBox: {payload['bbox']})")


def main():
    rclpy.init()
    node = MockSurvivorDetector()

    # Send 2 test detections with 3s delay
    time.sleep(1.0)
    node.send_detection("survivor_alpha", 0.96)
    time.sleep(3.0)
    node.send_detection("survivor_bravo", 0.89)
    time.sleep(1.0)

    node.destroy_node()
    rclpy.shutdown()
    print("Mock survivor detector finished.")


if __name__ == '__main__':
    main()
