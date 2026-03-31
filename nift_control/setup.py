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
        'cvxpy',
        'casadi'  # Add it here
    ],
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
            'control_node = nift_control.control_node_ADRC_only:main',      # Tuning the param first
            'control_gui = nift_control.control_gui:main',
            'pid_grapher = nift_control.utils._pid_grapher:main',
            'control_node_adv = nift_control.control_node_with_cbf:main',
            'planner_system = nift_control.planner_system:main'             # Testing (directly bypassing planner node)
        ],
    },
)