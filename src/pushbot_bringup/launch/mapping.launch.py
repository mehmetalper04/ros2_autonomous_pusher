from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    slam_params = PathJoinSubstitution([
        FindPackageShare('pushbot_bringup'), 'config', 'slam_toolbox.yaml'
    ])
    slam_launch = PathJoinSubstitution([
        FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py'
    ])

    # Use the upstream SLAM Toolbox lifecycle launch file. It automatically
    # configures and activates the async mapper through lifecycle launch events.
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            launch_arguments={
                'use_sim_time': 'True',
                'slam_params_file': slam_params,
            }.items(),
        )
    ])
