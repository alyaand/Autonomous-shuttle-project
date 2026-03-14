from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'nift_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='kane',
    maintainer_email='kaichi@umich.edu',
    description='Control and planning nodes for NiFT autonomous shuttle',
    license='Apache License 2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'can_node = nift_control.can_node:main',
            'control_node = nift_control.control_node:main',
            'test_can_node = nift_control._demo_can_node:main',
            'control_gui = nift_control.control_gui:main',
            'planner_node = nift_control.planner_node:main',
            'pid_logger = nift_control._pid_logger:main',
            'pid_grapher = nift_control._pid_grapher:main',
        ],
    },
)