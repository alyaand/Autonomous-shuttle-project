from setuptools import find_packages, setup

package_name = 'shuttle_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kane',
    maintainer_email='kaichi@umich.edu',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'waypoint_visualizer = shuttle_navigation.waypoint_visualizer:main',
            'waypoint_follower = shuttle_navigation.waypoint_follower:main',
        ],
    },
)
