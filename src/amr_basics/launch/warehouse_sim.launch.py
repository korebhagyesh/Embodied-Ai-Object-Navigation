from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    TimerAction
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context):

    package_dir = Path(
        get_package_share_directory('amr_basics')
    )

    # Select the simulation environment
    world_name = LaunchConfiguration('world').perform(context)

    world_file = (
        package_dir / 'worlds' / f'{world_name}.sdf'
    )

    model_file = (
        package_dir / 'models' / 'warehouse_robot.sdf'
    )

    urdf_file = (
        package_dir / 'urdf' / 'warehouse_robot.urdf'
    )

    rviz_file = (
        package_dir / 'rviz' / LaunchConfiguration('rviz_config').perform(context)
    )

    robot_description = ParameterValue(
        urdf_file.read_text(encoding='utf-8'),
        value_type=str
    )

    # Gazebo simulation
    gazebo = ExecuteProcess(
        cmd=[
            'gz', 'sim',
            '-v', '4',
            '-r',
            str(world_file)
        ],
        additional_env={
            'QT_QPA_PLATFORM': 'xcb'
        },
        output='screen'
    )

    # Spawn robot
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', world_name,
            '-file', str(model_file),
            '-name', 'warehouse_robot',
            '-z', '0.02'
        ],
        output='screen'
    )

    delayed_spawn = TimerAction(
        period=5.0,
        actions=[spawn_robot]
    )

    # ROS-Gazebo communication
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',

            '/inventory_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/inventory_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/inventory_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'
        ],
        output='screen'
    )

    # LiDAR distance processing
    lidar_distance = Node(
        package='amr_basics',
        executable='lidar_distance_node',
        name='lidar_distance_node',
        output='screen'
    )

    # Optional obstacle controller
    obstacle_controller = Node(
        package='amr_basics',
        executable='obstacle_controller',
        name='obstacle_controller',
        condition=IfCondition(
            LaunchConfiguration('enable_controller')
        ),
        output='screen'
    )

    # Robot description and transformations
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }],
        output='screen'
    )

    # LiDAR mounting transformation
    lidar_transform = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='lidar_static_transform',
        arguments=[
            '--x', '0.10',
            '--y', '0.0',
            '--z', '0.075',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id',
            'warehouse_robot/base_link/lidar_sensor'
        ],
        parameters=[{
            'use_sim_time': True
        }],
        output='screen'
    )

    # Wheel joint visualization
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        parameters=[{
            'use_sim_time': True
        }],
        output='screen'
    )

    # RViz
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=[
            '-d', str(rviz_file)
        ],
        parameters=[{
            'use_sim_time': True
        }],
        output='screen'
    )

    return [
        gazebo,
        bridge,
        lidar_distance,
        obstacle_controller,
        robot_state_publisher,
        lidar_transform,
        joint_state_publisher,
        delayed_spawn,
        rviz
    ]


def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz_config',
            default_value='lidar_navigation.rviz',
            description='RViz configuration filename'
        ),

        DeclareLaunchArgument(
            'world',
            default_value='lidar_test',
            choices=['lidar_test', 'warehouse'],
            description='Gazebo simulation environment'
        ),

        DeclareLaunchArgument(
            'enable_controller',
            default_value='true',
            choices=['true', 'false'],
            description='Enable reactive obstacle controller'
        ),

        OpaqueFunction(function=launch_setup)
    ])