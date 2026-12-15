from glob import glob

from setuptools import setup

package_name = 'drone_autonomy'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yashasvi',
    maintainer_email='yashasvi23611@iiitd.ac.in',
    description='Flight control, navigation and vision nodes for the Hector drone.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'flight_controller = drone_autonomy.flight_controller_node:main',
            'go_to_goal = drone_autonomy.go_to_goal_node:main',
            'vehicle_detector = drone_autonomy.vehicle_detector_node:main',
            'vehicle_follower = drone_autonomy.vehicle_follower_node:main',
            'path_driver = drone_autonomy.path_driver_node:main',
        ],
    },
)
