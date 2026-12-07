from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_map = PathJoinSubstitution([FindPackageShare('pushbot_bringup'), 'maps', 'reference_map.yaml'])
    params_file = PathJoinSubstitution([FindPackageShare('pushbot_bringup'), 'config', 'nav2_params.yaml'])
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch', 'bringup_launch.py'])),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': 'True',
            'params_file': params_file,
            'autostart': 'True',
        }.items())
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map, description='Occupancy grid YAML file'),
        nav2,
    ])
