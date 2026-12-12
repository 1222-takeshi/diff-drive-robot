from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from ddr_base_driver.config import driver_parameter_overrides


def launch_driver(context):
    overrides = driver_parameter_overrides(
        LaunchConfiguration('use_sim_time').perform(context),
        LaunchConfiguration('pico_tcp').perform(context),
    )
    return [
        Node(
            package='ddr_base_driver',
            executable='base_driver_node',
            name='base_driver',
            parameters=[LaunchConfiguration('params_file'), overrides],
            # The resolved launch argument controls TCP for this process.
            additional_env={'PICO_TCP': ''},
            output='screen',
        ),
    ]


def generate_launch_description():
    params_file = PathJoinSubstitution([
        FindPackageShare('ddr_base_driver'), 'config', 'params.yaml'
    ])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('params_file', default_value=params_file),
        DeclareLaunchArgument(
            'pico_tcp', default_value=EnvironmentVariable('PICO_TCP', default_value=''),
            description='host:port of the Pico TCP endpoint; empty uses the serial port'),
        OpaqueFunction(function=launch_driver),
    ])
