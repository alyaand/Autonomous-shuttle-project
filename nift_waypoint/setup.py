from setuptools import setup

package_name = 'nift_waypoint'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/maps', ['../maps/lanelet2_mcity.osm']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mcity',
    maintainer_email='chunhw@umich.edu',
    description='Lanelet2 waypoint planner',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'waypoint_node = nift_waypoint.waypoint_node:main',
        ],
    },
)
