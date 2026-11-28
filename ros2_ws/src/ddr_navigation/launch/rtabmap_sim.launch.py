from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # RTAB-Map for the Unity simulator (Sim Cam verification):
    # monocular camera plus external odometry. The camera model in
    # the simulator publishes /camera/image_raw and
    # /camera/camera_info; odometry comes from base_driver's /odom
    # topic (wheel odometry in the simulator, the fused odometry in
    # the real configuration). RTAB-Map's visual odometry is not
    # used: the node consumes the odometry topic and provides loop
    # closure detection, graph optimization and the map->odom
    # correction on top of it.
    #
    # This launch is separate from the Nav2 sim bringup
    # (nav2_sim.launch.py); the two stacks are not started together.
    # Start order: DDPlayer, then ddr_bringup's sim.launch.py, then
    # this file. The container needs the RTAB-Map packages installed
    # once (see the ddr_navigation README).
    #
    # The database is deleted on start so every sim run maps from
    # scratch; database_path can be overridden to keep a run's
    # database for inspection.
    params_file = LaunchConfiguration('params_file')
    database_path = LaunchConfiguration('database_path')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('ddr_navigation'), 'config', 'rtabmap_params_sim.yaml'
        ]),
        description='Full path to the RTAB-Map parameters file',
    )
    declare_database_path = DeclareLaunchArgument(
        'database_path',
        default_value='/tmp/rtabmap_sim.db',
        description='Where the RTAB-Map database of the run is saved',
    )
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock when true',
    )

    rtabmap_node = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        namespace='rtabmap',
        output='screen',
        parameters=[
            params_file,
            {
                'database_path': database_path,
                'use_sim_time': use_sim_time,
            },
        ],
        remappings=[
            ('rgb/image', '/camera/image_raw'),
            ('rgb/camera_info', '/camera/camera_info'),
            ('odom', '/odom'),
        ],
        arguments=['--delete_db_on_start'],
    )

    return LaunchDescription([
        declare_params_file,
        declare_database_path,
        declare_use_sim_time,
        rtabmap_node,
    ])
