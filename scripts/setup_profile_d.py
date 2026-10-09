with open('/etc/profile.d/ros.sh', 'w', encoding='utf-8') as f:
    f.write('source /opt/ros/jazzy/setup.bash\nsource /mnt/c/nidar/ros2_ws/install/setup.bash\n')
print("Created /etc/profile.d/ros.sh!")
