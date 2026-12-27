from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([

        Node(
            package='amr_basics',
            executable='distance_sensor',
            name='distance_sensor',
            output='screen'
        ),

        Node(
            package='amr_basics',
            executable='obstacle_controller',
            name='obstacle_controller',
            output='screen'
        ),

        Node(
            package='amr_basics',
            executable='wheel_velocity_node',
            name='wheel_velocity_node',
            output='screen'
        )

    ])