#!/usr/bin/env python3
"""Generate NIDAR AirMouse 15x15m Maze Simulation World for Gazebo."""

import os

WALL_H = 2.44  # 8 ft vertical clearance per rulebook
WALL_T = 0.08  # 8 cm partition wall thickness

# Walls defined as (x1, y1, x2, y2) in meters relative to bottom-left corner of maze (0,0)
# Launch pad is at (0.5, -0.6), entry portal is x=[0.0, 1.0] at y=0.0
walls = [
    # Outer 15m x 15m perimeter (leaving x=[0, 1.0] open at y=0 for entry/exit)
    (1.0, 0.0, 15.0, 0.0),    # South wall
    (15.0, 0.0, 15.0, 15.0),  # East wall
    (0.0, 15.0, 15.0, 15.0),  # North wall
    (0.0, 0.0, 0.0, 15.0),    # West wall

    # Entry corridor & S1 (2m x 2m room at x=[1,3], y=[1,3])
    (1.0, 0.0, 1.0, 2.0),
    (1.0, 3.0, 4.0, 3.0),
    (3.0, 1.0, 3.0, 3.0),
    (0.0, 4.0, 3.0, 4.0),

    # South-Central S2 (2m x 2m room at x=[6,8], y=[0,2])
    (4.0, 0.0, 4.0, 2.0),
    (5.0, 1.0, 5.0, 4.0),
    (5.0, 2.0, 7.0, 2.0),
    (8.0, 0.0, 8.0, 3.0),
    (6.0, 3.0, 10.0, 3.0),

    # South-East S3 (2m x 2m room at x=[11,13], y=[1,3])
    (10.0, 1.0, 10.0, 4.0),
    (11.0, 1.0, 14.0, 1.0),
    (13.0, 1.0, 13.0, 3.0),
    (11.0, 3.0, 12.0, 3.0),
    (14.0, 2.0, 14.0, 5.0),

    # West-Central S4 (2m x 2m room at x=[1,3], y=[8,10])
    (1.0, 5.0, 4.0, 5.0),
    (2.0, 6.0, 2.0, 8.0),
    (1.0, 8.0, 1.0, 11.0),
    (1.0, 10.0, 3.0, 10.0),
    (3.0, 7.0, 3.0, 9.0),
    (4.0, 6.0, 4.0, 11.0),

    # Center S5 (2m x 2m room at x=[7,9], y=[7,9])
    (5.0, 5.0, 9.0, 5.0),
    (6.0, 6.0, 6.0, 10.0),
    (7.0, 7.0, 9.0, 7.0),
    (9.0, 6.0, 9.0, 9.0),
    (7.0, 9.0, 8.0, 9.0),
    (10.0, 5.0, 10.0, 10.0),

    # East-Central S6 (2m x 2m room at x=[12,14], y=[9,11])
    (11.0, 6.0, 14.0, 6.0),
    (11.0, 7.0, 11.0, 11.0),
    (12.0, 9.0, 14.0, 9.0),
    (14.0, 9.0, 14.0, 12.0),
    (12.0, 11.0, 13.0, 11.0),

    # North Corridor & Dead-End Branches (y=[11,15])
    (0.0, 12.0, 3.0, 12.0),
    (2.0, 13.0, 2.0, 15.0),   # Dead-end pocket
    (4.0, 12.0, 4.0, 14.0),
    (5.0, 11.0, 9.0, 11.0),
    (6.0, 12.0, 6.0, 15.0),
    (7.0, 13.0, 10.0, 13.0),
    (10.0, 12.0, 10.0, 14.0),
    (11.0, 13.0, 14.0, 13.0),
    (13.0, 13.0, 13.0, 15.0), # Dead-end pocket
]

# 6 Survivor coordinates (x, y) placed inside the 2m x 2m rooms (shifted so drone spawns at 0,0)
OX, OY = -0.5, 0.6

survivors = [
    ("S1", 2.0, 2.0),
    ("S2", 7.0, 1.0),
    ("S3", 12.0, 2.0),
    ("S4", 2.0, 9.0),
    ("S5", 8.0, 8.0),
    ("S6", 13.0, 10.0),
]

def generate_sdf(output_path: str):
    wall_xml = []
    for i, (x1, y1, x2, y2) in enumerate(walls):
        cx = (x1 + x2) / 2.0 + OX
        cy = (y1 + y2) / 2.0 + OY
        length = max(abs(x2 - x1), abs(y2 - y1)) + WALL_T
        yaw = 0.0 if abs(x2 - x1) >= abs(y2 - y1) else 1.570796
        wall_xml.append(f"""
        <model name="maze_wall_{i}">
          <static>true</static>
          <pose>{cx:.3f} {cy:.3f} {WALL_H/2:.3f} 0 0 {yaw:.6f}</pose>
          <link name="link">
            <collision name="col"><geometry><box><size>{length:.3f} {WALL_T} {WALL_H}</size></box></geometry></collision>
            <visual name="vis">
              <geometry><box><size>{length:.3f} {WALL_T} {WALL_H}</size></box></geometry>
              <material><ambient>0.85 0.85 0.88 1</ambient><diffuse>0.85 0.85 0.88 1</diffuse></material>
            </visual>
          </link>
        </model>""")

    surv_xml = []
    for name, sx, sy in survivors:
        wx, wy = sx + OX, sy + OY
        surv_xml.append(f"""
        <model name="survivor_{name}">
          <static>true</static>
          <pose>{wx:.3f} {wy:.3f} 0.35 0 0 0</pose>
          <link name="link">
            <collision name="col"><geometry><cylinder><radius>0.22</radius><length>0.70</length></cylinder></geometry></collision>
            <visual name="vis">
              <geometry><cylinder><radius>0.22</radius><length>0.70</length></cylinder></geometry>
              <material><ambient>0.9 0.15 0.15 1</ambient><diffuse>0.9 0.15 0.15 1</diffuse></material>
            </visual>
          </link>
        </model>""")

    sdf_content = f"""<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <world name="nidar_maze">
    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <plugin name="gz::sim::systems::Physics" filename="gz-sim-physics-system"/>
    <plugin name="gz::sim::systems::UserCommands" filename="gz-sim-user-commands-system"/>
    <plugin name="gz::sim::systems::SceneBroadcaster" filename="gz-sim-scene-broadcaster-system"/>
    <plugin name="gz::sim::systems::Sensors" filename="gz-sim-sensors-system">
      <render_engine>ogre</render_engine>
    </plugin>
    <plugin name="gz::sim::systems::Imu" filename="gz-sim-imu-system"/>
    <plugin name="gz::sim::systems::Magnetometer" filename="gz-sim-magnetometer-system"/>
    <plugin name="gz::sim::systems::AirPressure" filename="gz-sim-air-pressure-system"/>
    <plugin name="gz::sim::systems::NavSat" filename="gz-sim-navsat-system"/>

    <light name="sun" type="directional">
      <cast_shadows>false</cast_shadows>
      <pose>7 7 15 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 -0.3 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="col"><geometry><plane><normal>0 0 1</normal></plane></geometry></collision>
        <visual name="vis">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>0.25 0.25 0.28 1</ambient><diffuse>0.25 0.25 0.28 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- Exterior 2ft x 2ft Launch Pad at (0, 0) -->
    <model name="launch_pad">
      <static>true</static>
      <pose>0 0 0.005 0 0 0</pose>
      <link name="link">
        <visual name="vis">
          <geometry><box><size>0.61 0.61 0.01</size></box></geometry>
          <material><ambient>0.1 0.8 0.2 1</ambient><diffuse>0.1 0.8 0.2 1</diffuse></material>
        </visual>
      </link>
    </model>

    {"".join(wall_xml)}
    {"".join(surv_xml)}
  </world>
</sdf>
"""
    os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
    with open(output_path, "w", encoding="utf-8") as f:
        f.write(sdf_content)
    print(f"Generated {output_path} with {len(walls)} walls and {len(survivors)} survivors.")


if __name__ == "__main__":
    generate_sdf("simulation/worlds/nidar_maze.sdf")
