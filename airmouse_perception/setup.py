from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'airmouse_perception'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='THUMBALAM-GUTTI-VARUN-KUMAR',
    maintainer_email='varuntg4567@gmail.com',
    description='Package 2: Sensors, 360 LiDAR Obstacle Fusion & Survivor Detection for NIDAR AirMouse',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_driver_node = airmouse_perception.camera_driver_node:main',
            'rangefinder_node = airmouse_perception.rangefinder_node:main',
            'obstacle_detection_node = airmouse_perception.obstacle_detection_node:main',
            'obstacle_fusion_node = airmouse_perception.obstacle_fusion_node:main',
            'survivor_detection_node = airmouse_perception.survivor_detection_node:main',
        ],
    },
)
