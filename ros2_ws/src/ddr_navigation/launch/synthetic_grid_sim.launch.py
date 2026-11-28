from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Synthetic occupancy grid for the Sim Cam verification: composes
    # a grid from RTAB-Map's point cloud, the ultrasonic ranges and
    # the robot's corrected trajectory (see grid_core.py).
    #
    # Start order: DDPlayer, then ddr_bringup's sim.launch.py, then
    # rtabmap_sim.launch.py, then this file. Kept separate from the
    # Nav2 sim configuration; the two are not started together.
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('ddr_navigation'), 'config',
            'synthetic_grid_params_sim.yaml'
        ]),
        description='Full path to the synthetic grid parameters file',
    )
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock when true',
    )

    synthetic_grid_node = Node(
        package='ddr_navigation',
        executable='synthetic_grid_node',
        name='synthetic_grid',
        output='screen',
        parameters=[
            params_file,
            {'use_sim_time': use_sim_time},
        ],
    )

    return LaunchDescription([
        declare_params_file,
        declare_use_sim_time,
        synthetic_grid_node,
    ])
