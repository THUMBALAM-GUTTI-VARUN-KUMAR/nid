#!/usr/bin/env python3
"""Camera Driver Node for NIDAR AirMouse.

Captures live frames from the onboard camera or simulation and publishes
standard sensor_msgs/msg/Image on /camera/image_raw.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import cv2
import numpy as np


class CameraDriverNode(Node):
    def __init__(self):
        super().__init__('camera_driver_node')

        self.declare_parameter('camera_width', 640)
        self.declare_parameter('camera_height', 360)
        self.declare_parameter('camera_fps', 15.0)
        self.declare_parameter('camera_device_id', 0)
        self.declare_parameter('use_sim_camera', False)

        self.width = self.get_parameter('camera_width').value
        self.height = self.get_parameter('camera_height').value
        fps = self.get_parameter('camera_fps').value
        device_id = self.get_parameter('camera_device_id').value
        self.use_sim = self.get_parameter('use_sim_camera').value

        self.image_pub = self.create_publisher(Image, '/camera/image_raw', 10)

        if self.use_sim:
            # Subscribe to Gazebo simulation camera and relay
            self.sim_sub = self.create_subscription(
                Image, '/airmouse/camera/image_raw', self.sim_image_callback, 10
            )
            self.get_logger().info('Camera Driver Node connected to Gazebo simulation feed.')
        else:
            self.cap = cv2.VideoCapture(device_id)
            if not self.cap.isOpened():
                self.get_logger().warn(f'Could not open physical camera {device_id}. Operating in standby / bridge mode.')
            self.timer = self.create_timer(1.0 / max(1.0, fps), self.capture_frame)
            self.get_logger().info(f'Camera Driver Node active at {fps} FPS ({self.width}x{self.height}).')

    def sim_image_callback(self, msg: Image):
        self.image_pub.publish(msg)

    def capture_frame(self):
        if not hasattr(self, 'cap') or not self.cap.isOpened():
            return
        ret, frame = self.cap.read()
        if not ret or frame is None:
            return

        frame = cv2.resize(frame, (self.width, self.height))
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_link'
        msg.height = self.height
        msg.width = self.width
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = self.width * 3
        msg.data = frame.tobytes()
        self.image_pub.publish(msg)

    def destroy_node(self):
        if hasattr(self, 'cap') and self.cap.isOpened():
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
