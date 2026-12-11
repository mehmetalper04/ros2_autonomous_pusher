from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():
    default_map = PathJoinSubstitution([
        FindPackageShare('pushbot_bringup'), 'maps', 'competition_map.yaml'
    ])
    default_params = PathJoinSubstitution([
        FindPackageShare('pushbot_bringup'), 'config', 'nav2_params.yaml'
    ])

    # Localization is the standard Nav2 AMCL + map_server launch.
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('nav2_bringup'), 'launch', 'localization_launch.py'
        ])),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': 'True',
            'params_file': LaunchConfiguration('params_file'),
            'autostart': 'True',
            'use_composition': 'False',
        }.items(),
    )

    # Application-specific Nav2 launch: no docking server is launched or
    # registered with the navigation lifecycle manager.
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('pushbot_bringup'), 'launch', 'navigation_no_docking.launch.py'
        ])),
        launch_arguments={
            'use_sim_time': 'True',
            'params_file': LaunchConfiguration('params_file'),
            'autostart': 'True',
            'use_respawn': 'False',
        }.items(),
    )

    velocity_mux = Node(
        package='pushbot_autonomy',
        executable='cmd_vel_mux',
        name='cmd_vel_mux',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value=default_map,
            description='SLAM Toolbox ile kaydedilmiş occupancy-grid YAML dosyası',
        ),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='Nav2 parametre dosyası; harita tipine uygun AMCL başlangıç pozu içermelidir',
        ),
        velocity_mux,
        localization,
        navigation,
    ])
