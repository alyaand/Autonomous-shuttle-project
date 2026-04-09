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
    install_requires=[
        'setuptools',
        'numpy',
        # cvxpy and casadi removed since CBF node was archived
    ],
    zip_safe=True,
    maintainer='kane',
    maintainer_email='kaichi@umich.edu',
    description='Control System for NiFT autonomous shuttle',
    license='Apache License 2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'control_node = nift_control.control_node:main',      
            'control_gui = nift_control.control_gui:main',
            'pid_grapher = nift_control.utils._pid_grapher:main'        
        ],
    },
)