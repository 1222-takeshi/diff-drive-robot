from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Synthetic occupancy grid for the real robot (MN6/MN7):
    # composes a grid from RTAB-Map's point cloud, the ultrasonic
    # ranges and the robot's corrected trajectory (see grid_core.py).
    #
    # Start order: ddr_bringup's robot.launch.py, then
    # rtabmap.launch.py, then this file.
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('ddr_navigation'), 'config',
            'synthetic_grid_params.yaml'
        ]),
        description='Full path to the synthetic grid parameters file',
    )
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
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
