from setuptools import find_packages, setup
from glob import glob

package_name = 'amr_basics'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),

    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),

        ('share/' + package_name,
            ['package.xml']),

        ('share/' + package_name + '/launch',
            glob('launch/*.launch.py')),

        ('share/' + package_name + '/urdf',
            glob('urdf/*.urdf')),

        ('share/' + package_name + '/models',
            glob('models/*.sdf')),

        ('share/' + package_name + '/worlds',
            glob('worlds/*.sdf')),

        ('share/' + package_name + '/rviz',
            glob('rviz/*.rviz')),
        ('share/' + package_name + '/maps',
            glob('maps/*.yaml') + glob('maps/*.pgm')),

        ('share/' + package_name + '/config',
            glob('config/*.yaml')),

    ],

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bhagyesh',
    maintainer_email='bhagyesh@todo.todo',
    description='Autonomous mobile robot navigation using ROS 2 and Gazebo',
    license='TODO: License declaration',

    extras_require={
        'test': [
            'pytest',
        ],
    },

    entry_points={
        'console_scripts': [
            'distance_sensor = amr_basics.distance_sensor:main',
            'obstacle_controller = amr_basics.obstacle_controller:main',
            'wheel_velocity_node = amr_basics.wheel_velocity_node:main',
            'lidar_distance_node = amr_basics.lidar_distance_node:main',
        ],
    },
)