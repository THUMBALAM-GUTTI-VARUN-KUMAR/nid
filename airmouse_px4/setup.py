from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'airmouse_px4'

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
    description='Package 1: Flight Controller Communication (Pixhawk / CUAV) for NIDAR AirMouse',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'px4_state_node = airmouse_px4.px4_state_node:main',
            'offboard_control_node = airmouse_px4.offboard_control_node:main',
            'vehicle_odometry_node = airmouse_px4.vehicle_odometry_node:main',
        ],
    },
)
