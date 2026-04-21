from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'pioneer_nav'
setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Pioneer navigation package',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'astar_planner = pioneer_nav.astar_planner:main',
            'dwa_controller = pioneer_nav.dwa_controller:main',
            'ariaNode = pioneer_nav.ariaNode:main',
            'cone_detector = pioneer_nav.cone_detector:main',
            'waypoint_nav = pioneer_nav.waypoint_nav:main'
        ],
    },
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # This line captures ALL launch files in the folder
        ('share/' + package_name + '/launch', glob(os.path.join('launch', '*.launch.py'))),
        ('share/' + package_name + '/config', glob(os.path.join('config', '*.yaml'))),
        # If you have an rviz folder, add this too:
        # ('share/' + package_name + '/rviz', glob(os.path.join('rviz', '*.rviz'))),
    ],
)