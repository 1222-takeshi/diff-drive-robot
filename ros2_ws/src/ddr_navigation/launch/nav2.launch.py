from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav2_params = PathJoinSubstitution([
        FindPackageShare('ddr_navigation'), 'config', 'nav2_params.yaml'
    ])
    lidar_params = PathJoinSubstitution([
        FindPackageShare('ddr_navigation'), 'config', 'ydlidar_x4_params.yaml'
    ])
    map_file = LaunchConfiguration('map')

    declare_map = DeclareLaunchArgument(
        'map',
        default_value=PathJoinSubstitution([
            FindPackageShare('ddr_navigation'), 'maps', 'map.yaml'
        ]),
        description='Full path to map yaml file',
    )

    lidar_node = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        parameters=[lidar_params],
        output='screen',
    )

    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('nav2_bringup'), 'launch', 'bringup_launch.py'
            ])
        ),
        launch_arguments={
            'params_file': nav2_params,
            'map': map_file,
        }.items(),
    )

    return LaunchDescription([
        declare_map,
        lidar_node,
        nav2_bringup,
    ])
