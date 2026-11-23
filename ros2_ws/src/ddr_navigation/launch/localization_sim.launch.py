from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Localization for the Unity simulator: map_server with the
    # generated room map (maps/map_sim.yaml) plus AMCL, both on sim
    # time. This is a thin wrapper over nav2_bringup's
    # localization_launch.py with simulator defaults, so that the
    # full simulator bringup can include this file as-is and the
    # localization stack stays identical between standalone and
    # integrated runs. No LiDAR driver is started here; /scan comes
    # from the simulator through the base driver chain.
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
        description='Full path to the ROS2 parameters file for the localization nodes',
    )
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock when true',
    )
    declare_autostart = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically start the localization stack',
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('nav2_bringup'), 'launch', 'localization_launch.py'
            ])
        ),
        launch_arguments={
            'map': map_file,
            'params_file': params_file,
            'use_sim_time': use_sim_time,
            'autostart': autostart,
        }.items(),
    )

    return LaunchDescription([
        declare_map,
        declare_params_file,
        declare_use_sim_time,
        declare_autostart,
        localization,
    ])
