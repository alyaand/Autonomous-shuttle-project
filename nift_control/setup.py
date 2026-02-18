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
        # This line installs your config folder and the yaml files inside
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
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
            'demo_can_node = nift_control._demo_can_node:main',
            'planner_node = nift_control.planner_node:main',
            'planner_testing = nift_control.planner_node_testing:main',
        ],
    },
)