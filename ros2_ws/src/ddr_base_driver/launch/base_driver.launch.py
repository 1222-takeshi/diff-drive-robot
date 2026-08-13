from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params_file = PathJoinSubstitution([
        FindPackageShare('ddr_base_driver'), 'config', 'params.yaml'
    ])

    return LaunchDescription([
        Node(
            package='ddr_base_driver',
            executable='base_driver_node',
            name='base_driver',
            parameters=[params_file],
            output='screen',
        ),
    ])
