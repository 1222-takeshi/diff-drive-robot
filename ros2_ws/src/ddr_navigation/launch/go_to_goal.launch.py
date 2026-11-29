from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Lightweight go-to-goal for the real robot (MN7): drives to
    # PoseStamped goals on /go_to_goal/goal using the synthetic grid
    # and the corrected pose, with the ultrasonic emergency stop
    # (see go_to_goal_core.py). The stop acts only on received
    # ranges, so confirm the sonar topics before sending a goal.
    #
    # Start order: ddr_bringup's robot.launch.py, then
    # rtabmap.launch.py, then synthetic_grid.launch.py, then this
    # file.
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('ddr_navigation'), 'config',
            'go_to_goal_params.yaml'
        ]),
        description='Full path to the go-to-goal parameters file',
    )
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock when true',
    )

    go_to_goal_node = Node(
        package='ddr_navigation',
        executable='go_to_goal_node',
        name='go_to_goal',
        output='screen',
        parameters=[
            params_file,
            {'use_sim_time': use_sim_time},
        ],
    )

    return LaunchDescription([
        declare_params_file,
        declare_use_sim_time,
        go_to_goal_node,
    ])
