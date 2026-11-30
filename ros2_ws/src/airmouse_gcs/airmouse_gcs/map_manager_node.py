#!/usr/bin/env python3
"""Map Manager Node for NIDAR AirMouse.

Records detected survivor coordinates (x, y) in the map frame and publishes
visual 3D/2D grid beacon markers and text labels for RViz2 and the Ground Station.
"""

import json
from typing import Dict, List, Any
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray


class MapManagerNode(Node):
    def __init__(self):
        super().__init__('map_manager_node')

        self.survivors: Dict[str, Dict[str, Any]] = {}
        self.drone_pos = [0.0, 0.0, 1.2]
        self.drone_yaw = 0.0

        # Subscribers
        self.surv_sub = self.create_subscription(
            String, '/survivor_detections', self.survivor_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/vehicle_odometry', self.odom_callback, 10
        )

        # Publishers
        self.marker_pub = self.create_publisher(MarkerArray, '/gcs/survivor_markers', 10)
        self.list_pub = self.create_publisher(String, '/gcs/survivor_list', 10)
        self.timer = self.create_timer(1.0, self.publish_markers)

        self.get_logger().info('Map Manager Node active (tagging survivor beacons on 2D map).')

    def odom_callback(self, msg: Odometry):
        self.drone_pos[0] = msg.pose.pose.position.x
        self.drone_pos[1] = msg.pose.pose.position.y
        self.drone_pos[2] = msg.pose.pose.position.z

    def survivor_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
            sid = data.get('id', 'survivor_unknown')
            if sid not in self.survivors:
                depth = float(data.get('depth', 2.0))
                # Project forward along drone's position
                world_x = round(self.drone_pos[0] + depth, 2)
                world_y = round(self.drone_pos[1], 2)

                self.survivors[sid] = {
                    'id': sid,
                    'class': data.get('class', 'human_survivor'),
                    'confidence': data.get('confidence', 0.85),
                    'map_x': world_x,
                    'map_y': world_y,
                    'timestamp': self.get_clock().now().to_msg().sec
                }
                self.get_logger().info(f'PINNED SURVIVOR {sid} at MAP coordinates ({world_x:.2f}, {world_y:.2f}).')
        except Exception:
            pass

    def publish_markers(self):
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()

        for i, (sid, item) in enumerate(self.survivors.items()):
            # Sphere Beacon Marker
            m = Marker()
            m.header.stamp = now
            m.header.frame_id = 'map'
            m.ns = 'survivors'
            m.id = i * 2
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = float(item['map_x'])
            m.pose.position.y = float(item['map_y'])
            m.pose.position.z = 0.35
            m.scale.x = 0.5
            m.scale.y = 0.5
            m.scale.z = 0.7
            m.color.r = 1.0
            m.color.g = 0.1
            m.color.b = 0.1
            m.color.a = 0.9
            ma.markers.append(m)

            # Text Label Marker
            t = Marker()
            t.header.stamp = now
            t.header.frame_id = 'map'
            t.ns = 'survivor_labels'
            t.id = i * 2 + 1
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x = float(item['map_x'])
            t.pose.position.y = float(item['map_y'])
            t.pose.position.z = 0.95
            t.scale.z = 0.3
            t.color.r = 1.0
            t.color.g = 1.0
            t.color.b = 1.0
            t.color.a = 1.0
            t.text = f"{sid} ({item['confidence']*100:.0f}%)"
            ma.markers.append(t)

        self.marker_pub.publish(ma)

        out = String()
        out.data = json.dumps(list(self.survivors.values()))
        self.list_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = MapManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
