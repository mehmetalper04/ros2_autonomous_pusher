import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_map = PathJoinSubstitution(
        [FindPackageShare('pushbot_bringup'), 'maps', 'competition_map.yaml'])
    default_params = PathJoinSubstitution(
        [FindPackageShare('pushbot_bringup'), 'config', 'nav2_params.yaml'])
    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')

    # Localization is started directly (not through nav2_bringup's launch file) so
    # that the saved map is guaranteed to reach map_server as 'yaml_filename'.
    map_server = Node(
        package='nav2_map_server', executable='map_server', name='map_server',
        output='screen',
        parameters=[params_file,
                    {'yaml_filename': ParameterValue(map_file, value_type=str),
                     'use_sim_time': True}])
    amcl = Node(
        package='nav2_amcl', executable='amcl', name='amcl', output='screen',
        parameters=[params_file, {'use_sim_time': True}])
    lifecycle_localization = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_localization', output='screen',
        parameters=[{'use_sim_time': True, 'autostart': True,
                     'node_names': ['map_server', 'amcl']}])

    # Navigation servers without the unused docking server.
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('pushbot_bringup'), 'launch', 'navigation_no_docking.launch.py'])),
        launch_arguments={
            'use_sim_time': 'True',
            'params_file': params_file,
            'autostart': 'True',
            'use_respawn': 'False',
        }.items())

    velocity_mux = Node(
        package='pushbot_autonomy', executable='cmd_vel_mux', name='cmd_vel_mux',
        output='screen', parameters=[{'use_sim_time': True}])

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map,
                              description='Kaydedilmiş occupancy-grid YAML dosyası'),
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Nav2 parametre dosyası (AMCL başlangıç pozu haritaya uygun olmalı)'),
        velocity_mux, map_server, amcl, lifecycle_localization, navigation,
    ])
