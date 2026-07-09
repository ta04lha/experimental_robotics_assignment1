from setuptools import setup
import os
from glob import glob

package_name = 'aruco_visual_servoing'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Talha',
    maintainer_email='s4969341@studenti.unige.com',
    description='Autonomous sequential visual servoing with modern ArUco tracking for ROS 2 Jazzy.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'visual_servoing_node = aruco_visual_servoing.visual_servoing_node:main',
            'aruco_detector = aruco_visual_servoing.aruco_detector_node:main',
            'aruco_generator = aruco_visual_servoing.aruco_generate_markers:main',
        ],
    },
)
