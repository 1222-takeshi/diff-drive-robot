from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ddr_base_driver',
            executable='base_driver_node',
            name='base_driver',
            parameters=['$(find ddr_base_driver)/config/params.yaml'],
            output='screen',
        ),
    ])
