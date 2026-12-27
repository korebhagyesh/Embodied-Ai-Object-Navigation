from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():

    package_dir = Path(
        get_package_share_directory('amr_basics')
    )

    nav2_dir = Path(
        get_package_share_directory('nav2_bringup')
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(package_dir / 'launch' / 'warehouse_sim.launch.py')
        ),
        launch_arguments={
            'world': 'warehouse',
            'enable_controller': 'false',
            'rviz_config': 'warehouse_navigation.rviz',
        }.items()
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(nav2_dir / 'launch' / 'bringup_launch.py')
        ),
        launch_arguments={
            'slam': 'False',
            'use_sim_time': 'True',
            'autostart': 'True',
            'use_composition': 'False',
            'map': str(package_dir / 'maps' / 'warehouse_map.yaml'),
            'params_file': str(
                package_dir / 'config' / 'warehouse_nav2.yaml'
            ),
        }.items()
    )

    return LaunchDescription([
        simulation,
        TimerAction(
            period=15.0,
            actions=[navigation]
        )
    ])
