from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare('pushbot_bringup'), 'config', 'slam_toolbox.yaml'])
    slam = Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
        output='screen', parameters=[params, {'use_sim_time': True}])
    return LaunchDescription([slam])
