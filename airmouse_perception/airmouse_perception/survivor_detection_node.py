#!/usr/bin/env python3
"""Survivor Detection Node for NIDAR AirMouse.

Runs lightweight computer vision on incoming camera frames to detect human survivors,
casualties, and red targets in the disaster arena, publishing structured detection alerts.
"""

import json
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
import cv2
import numpy as np


class SurvivorDetectionNode(Node):
    def __init__(self):
        super().__init__('survivor_detection_node')

        self.declare_parameter('confidence_threshold', 0.65)
        self.declare_parameter('detection_cooldown_s', 2.0)

        self.conf_thresh = self.get_parameter('confidence_threshold').value
        self.cooldown_s = self.get_parameter('detection_cooldown_s').value

        self.survivor_count = 0
        self.last_det_time = 0.0

        # Subscriber: Camera feed
        self.img_sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10
        )

        # Publisher: Standard JSON survivor alert matching Raksha's guide
        self.det_pub = self.create_publisher(String, '/survivor_detections', 10)

        self.get_logger().info('Survivor Detection Node active (monitoring for human casualties).')

    def image_callback(self, msg: Image):
        # Throttle inference to prevent CPU spikes on Pi / low-end laptop
        now = time.time()
        if (now - self.last_det_time) < self.cooldown_s:
            return

        # Decode image buffer
        try:
            h, w = msg.height, msg.width
            if msg.encoding in ['bgr8', 'rgb8']:
                frame = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 3))
                if msg.encoding == 'rgb8':
                    frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            else:
                return
        except Exception:
            return

        # Color and contour analysis for red/orange survivor vests/mannequins in simulation/real
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        # Red has wrap-around in HSV: [0-10] and [170-180]
        mask1 = cv2.inRange(hsv, np.array([0, 100, 70]), np.array([12, 255, 255]))
        mask2 = cv2.inRange(hsv, np.array([168, 100, 70]), np.array([180, 255, 255]))
        mask = mask1 | mask2

        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        for cnt in contours:
            area = cv2.contourArea(cnt)
            # Area threshold matching survivor target size at 1.5 - 3.5m distance
            if area > 1200:
                x, y, bw, bh = cv2.boundingRect(cnt)
                aspect = float(bw) / float(bh)
                # Survivor prone or standing aspect ratio check
                if 0.3 < aspect < 3.2:
                    self.survivor_count += 1
                    self.last_det_time = now

                    det_payload = {
                        'id': f'survivor_{self.survivor_count:02d}',
                        'class': 'human_survivor',
                        'confidence': min(0.96, 0.70 + (area / 10000.0)),
                        'bbox': [int(x), int(y), int(x + bw), int(y + bh)],
                        'depth': round(float(2.2 * (4000.0 / (area + 1000.0))), 2)
                    }

                    out = String()
                    out.data = json.dumps(det_payload)
                    self.det_pub.publish(out)
                    self.get_logger().info(
                        f'SURVIVOR DETECTED: {det_payload["id"]} at bbox={det_payload["bbox"]}, '
                        f'conf={det_payload["confidence"]:.2f}, depth={det_payload["depth"]}m'
                    )
                    break


def main(args=None):
    rclpy.init(args=args)
    node = SurvivorDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
