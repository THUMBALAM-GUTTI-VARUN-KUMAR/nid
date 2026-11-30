#!/usr/bin/env python3
"""Mission Status Node for NIDAR AirMouse.

Broadcasts human-readable mission phase, survivor count, and system alerts
to the Ground Station operator dashboard.
"""

import json
from typing import Dict, Any
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class MissionStatusNode(Node):
    def __init__(self):
        super().__init__('mission_status_node')

        self.status: Dict[str, Any] = {
            'phase': 'INIT',
            'elapsed_time_s': 0.0,
            'survivors_mapped': 0,
            'battery_ok': True,
            'safety_status': 'NORMAL',
            'alert_level': 'INFO',
            'latest_alert': 'System initialized. Ready for takeoff.'
        }

        # Subscribers
        self.state_sub = self.create_subscription(
            String, '/mission/state', self.mission_state_callback, 10
        )
        self.safety_sub = self.create_subscription(
            String, '/perception/safety_summary', self.safety_callback, 10
        )
        self.surv_sub = self.create_subscription(
            String, '/survivor_detections', self.surv_callback, 10
        )

        # Publisher for GCS UI
        self.status_pub = self.create_publisher(String, '/gcs/mission_status', 10)
        self.timer = self.create_timer(1.0, self.publish_status)

        self.get_logger().info('Mission Status Node active (monitoring alerts & phases).')

    def mission_state_callback(self, msg: String):
        try:
            d = json.loads(msg.data)
            self.status['phase'] = d.get('state', 'INIT')
            self.status['elapsed_time_s'] = d.get('elapsed_s', 0.0)
            self.status['survivors_mapped'] = d.get('survivors_found', 0)
        except Exception:
            pass

    def safety_callback(self, msg: String):
        try:
            d = json.loads(msg.data)
            self.status['safety_status'] = d.get('action', 'PROCEED')
            if d.get('front_blocked'):
                self.status['alert_level'] = 'WARNING'
                self.status['latest_alert'] = 'Obstacle detected within 0.65m safety boundary!'
            elif self.status['alert_level'] == 'WARNING':
                self.status['alert_level'] = 'INFO'
        except Exception:
            pass

    def surv_callback(self, msg: String):
        try:
            d = json.loads(msg.data)
            sid = d.get('id', 'Survivor')
            self.status['alert_level'] = 'SUCCESS'
            self.status['latest_alert'] = f"SURVIVOR FOUND: {sid} ({d.get('confidence', 0)*100:.0f}% confidence)"
        except Exception:
            pass

    def publish_status(self):
        msg = String()
        msg.data = json.dumps(self.status)
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MissionStatusNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
