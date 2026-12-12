from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_params = PathJoinSubstitution([
        FindPackageShare('ddr_navigation'), 'config', 'slam_params.yaml'
    ])
    lidar_params = PathJoinSubstitution([
        FindPackageShare('ddr_navigation'), 'config', 'ydlidar_x4_params.yaml'
    ])

    # Use the same ROS clock setting for both nodes started by this launch.
    lidar_node = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        parameters=[lidar_params, {'use_sim_time': use_sim_time}],
        output='screen',
    )

    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[slam_params, {'use_sim_time': use_sim_time}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        lidar_node,
        slam_node,
    ])
