from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Simulation always runs on sim time with the sim params; only the
    # endpoint stays configurable (see the pico_tcp argument below).
    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ddr_bringup'), 'launch', 'robot.launch.py'
            ])
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'params_file': PathJoinSubstitution([
                FindPackageShare('ddr_base_driver'), 'config', 'params_sim.yaml'
            ]),
            'pico_tcp': LaunchConfiguration('pico_tcp'),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'pico_tcp',
            default_value=EnvironmentVariable(
                'PICO_TCP', default_value='host.docker.internal:9000'),
            description='host:port of the simulated Pico TCP endpoint'),
        robot_launch,
    ])
