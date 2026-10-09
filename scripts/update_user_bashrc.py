path = '/home/tgvarun/.bashrc'
with open(path, 'r', encoding='utf-8') as f:
    content = f.read()

source_lines = '\nsource /opt/ros/jazzy/setup.bash\nsource /mnt/c/nidar/ros2_ws/install/setup.bash\n'
if source_lines not in content:
    with open(path, 'w', encoding='utf-8') as f:
        f.write(source_lines + content)
print("Updated /home/tgvarun/.bashrc successfully!")
