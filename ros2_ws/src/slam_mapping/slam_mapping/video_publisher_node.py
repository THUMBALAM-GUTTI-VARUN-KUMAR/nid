#!/usr/bin/env python3
"""ROS 2 Node: Video and Camera Publisher for testing slam_mapping.

Reads video file or webcam and publishes /camera/image_raw at 30 FPS.
"""

import os
import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

try:
    from cv_bridge import CvBridge
except ImportError:
    CvBridge = None

import cv2
import numpy as np


class VideoPublisherNode(Node):
    """Publishes video or webcam stream to /camera/image_raw."""

    def __init__(self):
        super().__init__('video_publisher_node')

        self.declare_parameter('video_source', 'data/indoor_test.mp4')
        self.declare_parameter('fps', 30.0)
        self.declare_parameter('loop', True)

        src = self.get_parameter('video_source').value
        fps = self.get_parameter('fps').value
        self.loop = self.get_parameter('loop').value

        # Resolve relative path if needed
        if not str(src).isdigit() and not os.path.isabs(src):
            repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
            src = os.path.join(repo_root, src)

        self.source = src
        self.is_cam = str(src).isdigit()

        if self.is_cam:
            self.cap = cv2.VideoCapture(int(src))
        else:
            self.cap = cv2.VideoCapture(src)

        if not self.cap.isOpened():
            self.get_logger().error(f"Failed to open video source: {self.source}")
            sys.exit(1)

        self.publisher_ = self.create_publisher(Image, '/camera/image_raw', 10)
        self.timer = self.create_timer(1.0 / max(1.0, fps), self.timer_callback)
        self.bridge = CvBridge() if CvBridge else None
        self.frame_id = 0

        self.get_logger().info(f"Publishing /camera/image_raw from: {self.source} @ {fps} FPS")

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret or frame is None:
            if self.loop and not self.is_cam:
                self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                return
            else:
                self.get_logger().info("End of video stream reached.")
                return

        self.frame_id += 1
        # Downscale to 640x360 for high FPS throughput
        if frame.shape[1] != 640 or frame.shape[0] != 360:
            frame = cv2.resize(frame, (640, 360))

        if self.bridge:
            msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        else:
            msg = Image()
            msg.height, msg.width = frame.shape[:2]
            msg.encoding = 'bgr8'
            msg.step = msg.width * 3
            msg.data = frame.tobytes()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_optical_frame'

        self.publisher_.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = VideoPublisherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
