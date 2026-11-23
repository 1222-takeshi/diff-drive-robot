from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Full Nav2 bringup for the Unity simulator: localization
    # (map_server with maps/map_sim.yaml plus AMCL) and the navigation
    # stack on sim time, as one launch. This is a thin wrapper over
    # nav2_bringup's bringup_launch.py with simulator defaults
    # (slam=false, use_sim_time=true, params_file=
    # config/nav2_params_sim.yaml). Unlike the real-robot
    # nav2.launch.py, no LiDAR driver is started here; /scan comes
    # from the simulator through the base driver chain. Start order:
    # DDPlayer, then ddr_bringup's sim.launch.py, then this file.
    #
    # use_composition is False on purpose. With composition, the
    # lifecycle manager activates a costmap about 0.2 s after the
    # node is constructed, while DDS discovery of /tf into the
    # container's TF buffer takes seconds in this environment, so
    # the bringup intermittently aborted in costmap activation
    # ("transform from base_link to odom did not become available").
    # As separate processes, the nodes spend seconds starting up and
    # being discovered by the lifecycle manager before activation is
    # requested, which gives the TF buffers time to fill. The same
    # nodes activated cleanly when triggered manually after startup.
    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')

    declare_map = DeclareLaunchArgument(
        'map',
        default_value=PathJoinSubstitution([
            FindPackageShare('ddr_navigation'), 'maps', 'map_sim.yaml'
        ]),
        description='Full path to map yaml file',
    )
    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('ddr_navigation'), 'config', 'nav2_params_sim.yaml'
        ]),
        description='Full path to the ROS2 parameters file for all Nav2 nodes',
    )
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock when true',
    )
    declare_autostart = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically start the Nav2 stack',
    )

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('nav2_bringup'), 'launch', 'bringup_launch.py'
            ])
        ),
        launch_arguments={
            'map': map_file,
            'params_file': params_file,
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            # bringup_launch.py evaluates slam inside a
            # PythonExpression, so it must be the Python literal
            # 'False', not the launch-style 'false' (which raises
            # "name 'false' is not defined").
            'slam': 'False',
            'use_composition': 'False',
        }.items(),
    )

    return LaunchDescription([
        declare_map,
        declare_params_file,
        declare_use_sim_time,
        declare_autostart,
        bringup,
    ])
