"""Nav2 Jazzy navigation servers without the unused OpenNav Docking Server.

This mirrors the non-composed Jazzy navigation bringup but deliberately omits
`docking_server` from both the launched processes and lifecycle manager. The
competition robot has no charging-dock task, so starting that server only adds
an unnecessary lifecycle dependency.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    bringup_dir = get_package_share_directory('nav2_bringup')
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')

    configured_params = RewrittenYaml(
        source_file=params_file,
        root_key=namespace,
        param_rewrites={'autostart': autostart},
        convert_types=True,
    )

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'velocity_smoother',
        'bt_navigator',
        'waypoint_follower',
    ]

    common = {
        'output': 'screen',
        'respawn': use_respawn,
        'respawn_delay': 2.0,
        'parameters': [configured_params],
        'arguments': ['--ros-args', '--log-level', log_level],
    }

    nodes = [
        SetParameter('use_sim_time', use_sim_time),
        Node(package='nav2_controller', executable='controller_server',
             name='controller_server', remappings=remappings + [('cmd_vel', 'cmd_vel_nav')], **common),
        Node(package='nav2_smoother', executable='smoother_server',
             name='smoother_server', remappings=remappings, **common),
        Node(package='nav2_planner', executable='planner_server',
             name='planner_server', remappings=remappings, **common),
        Node(package='nav2_behaviors', executable='behavior_server',
             name='behavior_server', remappings=remappings + [('cmd_vel', 'cmd_vel_nav')], **common),
        Node(package='nav2_bt_navigator', executable='bt_navigator',
             name='bt_navigator', remappings=remappings, **common),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower',
             name='waypoint_follower', remappings=remappings, **common),
        # The controller and behavior server publish cmd_vel_nav.  The smoother
        # must subscribe to that exact topic and publish cmd_vel_smoothed;
        # cmd_vel_mux consumes the latter and owns the simulator /cmd_vel.
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother',
             remappings=remappings + [('cmd_vel', 'cmd_vel_nav')], **common),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             arguments=['--ros-args', '--log-level', log_level],
             parameters=[{'autostart': autostart}, {'node_names': lifecycle_nodes}]),
    ]

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(bringup_dir, 'params', 'nav2_params.yaml')),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('use_respawn', default_value='False'),
        DeclareLaunchArgument('log_level', default_value='info'),
        *nodes,
    ])
