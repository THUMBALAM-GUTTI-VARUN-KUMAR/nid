#!/usr/bin/env python3
"""Mission Manager Node for NIDAR AirMouse.

Orchestrates the autonomous search-and-rescue mission state machine:
INIT -> TAKEOFF -> EXPLORE -> RETURN_EXIT -> LAND
"""

import time
import json
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from geometry_msgs.msg import PoseStamped


class MissionManagerNode(Node):
    STATES = ['INIT', 'TAKEOFF', 'EXPLORE', 'RETURN_EXIT', 'LAND', 'COMPLETED']

    def __init__(self):
        super().__init__('mission_manager_node')

        self.declare_parameter('max_mission_time_s', 600.0)
        self.declare_parameter('target_survivor_count', 6)
        self.declare_parameter('takeoff_height_m', 1.2)

        self.max_time = self.get_parameter('max_mission_time_s').value
        self.target_survivors = self.get_parameter('target_survivor_count').value
        self.takeoff_h = self.get_parameter('takeoff_height_m').value

        self.current_state = 'INIT'
        self.start_time = time.time()
        self.detected_survivors = []
        self.battery_failsafe = False

        # Subscribers
        self.surv_sub = self.create_subscription(
            String, '/survivor_detections', self.survivor_callback, 10
        )
        self.px4_state_sub = self.create_subscription(
            String, '/airmouse/px4/state', self.px4_callback, 10
        )

        # Publishers
        self.state_pub = self.create_publisher(String, '/mission/state', 10)
        self.timer = self.create_timer(1.0, self.state_machine_step)

        self.get_logger().info('Mission Manager Node initialized in state INIT.')

    def survivor_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
            sid = data.get('id')
            if sid and sid not in self.detected_survivors:
                self.detected_survivors.append(sid)
                self.get_logger().info(f'Mission progress: {len(self.detected_survivors)}/{self.target_survivors} survivors found.')
        except Exception:
            pass

    def px4_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
            if data.get('failsafe', False):
                self.battery_failsafe = True
                if self.current_state == 'EXPLORE':
                    self.current_state = 'RETURN_EXIT'
                    self.get_logger().warn('BATTERY FAILSAFE: Switching state to RETURN_EXIT immediately.')
        except Exception:
            pass

    def state_machine_step(self):
        elapsed = time.time() - self.start_time

        if self.current_state == 'INIT':
            # 2 second warmup then takeoff
            if elapsed > 2.0:
                self.current_state = 'TAKEOFF'
                self.get_logger().info('Transition: INIT -> TAKEOFF')

        elif self.current_state == 'TAKEOFF':
            # Stabilize at 1.2m
            if elapsed > 6.0:
                self.current_state = 'EXPLORE'
                self.get_logger().info('Transition: TAKEOFF -> EXPLORE')

        elif self.current_state == 'EXPLORE':
            # Return if all survivors located or time expiring
            if len(self.detected_survivors) >= self.target_survivors or elapsed > (self.max_time - 60.0):
                self.current_state = 'RETURN_EXIT'
                self.get_logger().info('Transition: EXPLORE -> RETURN_EXIT (All survivors mapped or time expiring).')

        elif self.current_state == 'RETURN_EXIT':
            # Once return portal is reached, land
            if elapsed > (self.max_time - 20.0):
                self.current_state = 'LAND'
                self.get_logger().info('Transition: RETURN_EXIT -> LAND')

        elif self.current_state == 'LAND':
            if elapsed > self.max_time:
                self.current_state = 'COMPLETED'
                self.get_logger().info('Mission COMPLETED successfully.')

        status = {
            'state': self.current_state,
            'elapsed_s': round(elapsed, 1),
            'survivors_found': len(self.detected_survivors),
            'target_survivors': self.target_survivors,
            'battery_failsafe': self.battery_failsafe,
        }
        msg = String()
        msg.data = json.dumps(status)
        self.state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MissionManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
