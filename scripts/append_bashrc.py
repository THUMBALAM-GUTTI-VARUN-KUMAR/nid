with open('/etc/bash.bashrc', 'a', encoding='utf-8') as f:
    f.write('\n# Auto-source ROS 2 Jazzy and slam_mapping\nsource /opt/ros/jazzy/setup.bash\nsource /mnt/c/nidar/ros2_ws/install/setup.bash\n')
print("Successfully added ROS 2 auto-source to /etc/bash.bashrc!")
