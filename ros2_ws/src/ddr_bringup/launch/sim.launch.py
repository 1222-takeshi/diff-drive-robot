import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Simulation always runs on sim time with the sim params; only the
    # endpoint stays configurable (see the pico_tcp argument below).
    # The base_driver parameters file can be replaced per session
    # (Issue #293): the params_file argument's default is the
    # DDR_PARAMS_BASE_DRIVER environment variable when the session
    # runner supplied one, and the registered sim parameters
    # otherwise, so an unsupplied session runs exactly as before.
    supplied_params = os.environ.get('DDR_PARAMS_BASE_DRIVER')
    if supplied_params:
        params_default = supplied_params
    else:
        params_default = PathJoinSubstitution([
            FindPackageShare('ddr_base_driver'), 'config', 'params_sim.yaml'
        ])
    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ddr_bringup'), 'launch', 'robot.launch.py'
            ])
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'params_file': LaunchConfiguration('params_file'),
            'pico_tcp': LaunchConfiguration('pico_tcp'),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'pico_tcp',
            default_value=EnvironmentVariable(
                'PICO_TCP', default_value='host.docker.internal:9000'),
            description='host:port of the simulated Pico TCP endpoint'),
        DeclareLaunchArgument(
            'params_file',
            default_value=params_default,
            description='Full path to the base_driver parameters file'),
        robot_launch,
    ])
