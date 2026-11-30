from setuptools import find_packages, setup

package_name = 'airmouse_gcs'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='THUMBALAM-GUTTI-VARUN-KUMAR',
    maintainer_email='varuntg4567@gmail.com',
    description='Package 4: Survivor Map Tagging & Ground Control Station Link for NIDAR AirMouse',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'map_manager_node = airmouse_gcs.map_manager_node:main',
            'grid_exporter_node = airmouse_gcs.grid_exporter_node:main',
            'mission_status_node = airmouse_gcs.mission_status_node:main',
            'telemetry_node = airmouse_gcs.telemetry_node:main',
        ],
    },
)
