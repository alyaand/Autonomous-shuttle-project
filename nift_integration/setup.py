import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'nift_integration'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # This tells ROS 2 to install your launch files so they can be run
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kane',
    maintainer_email='kaichi@umich.edu',
    description='Integration and TF bringup for the NiFT shuttle',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'shuttle_tf_node = nift_integration.shuttle_tf_node:main'
        ],
    },
)
