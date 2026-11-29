from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # RTAB-Map for the real robot (MN6/MN7): monocular camera plus
    # external odometry. The Raspberry Pi Camera driver publishes
    # /camera/image_raw and /camera/camera_info (frame_id
    # camera_frame); odometry is the fused wheel + IMU odometry on
    # base_driver's /odom topic. RTAB-Map's visual odometry is not
    # used: the node consumes the odometry topic and provides loop
    # closure detection, graph optimization and the map->odom
    # correction on top of it.
    #
    # Start order: ddr_bringup's robot.launch.py first, then this
    # file. The camera driver is not started by this launch.
    #
    # On the real robot the database is the accumulated map, so it
    # is never deleted on start. To restart mapping from scratch,
    # delete the database file manually while the node is stopped.
    # The default path is under /tmp (provisional); pass a
    # persistent absolute database_path to keep the map.
    params_file = LaunchConfiguration('params_file')
    database_path = LaunchConfiguration('database_path')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('ddr_navigation'), 'config', 'rtabmap_params.yaml'
        ]),
        description='Full path to the RTAB-Map parameters file',
    )
    declare_database_path = DeclareLaunchArgument(
        'database_path',
        default_value='/tmp/rtabmap.db',
        description='Where the RTAB-Map database (the map) is stored',
    )
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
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
    )

    return LaunchDescription([
        declare_params_file,
        declare_database_path,
        declare_use_sim_time,
        rtabmap_node,
    ])
