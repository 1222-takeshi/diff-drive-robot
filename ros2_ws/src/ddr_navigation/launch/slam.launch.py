from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    slam_params = PathJoinSubstitution([
        FindPackageShare('ddr_navigation'), 'config', 'slam_params.yaml'
    ])
    lidar_params = PathJoinSubstitution([
        FindPackageShare('ddr_navigation'), 'config', 'ydlidar_x4_params.yaml'
    ])

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0.05', '0', '0.05', '0', '0', '0', 'base_link', 'laser_frame'],
    )

    lidar_node = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        parameters=[lidar_params],
        output='screen',
    )

    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[slam_params],
        output='screen',
    )

    return LaunchDescription([
        static_tf,
        lidar_node,
        slam_node,
    ])
