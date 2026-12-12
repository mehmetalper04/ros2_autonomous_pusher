from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# Competition start pose (PDF section 2): robot centre (-2.4, -1.4), yaw 0.
# base_link is the wheel-axle midpoint, 0.05 m above the floor; spawn 1 cm higher.
START_X, START_Y, START_Z, START_YAW = '-2.4', '-1.4', '0.06', '0.0'


def generate_launch_description():
    world = LaunchConfiguration('world')
    world_default = PathJoinSubstitution(
        [FindPackageShare('pushbot_bringup'), 'worlds', 'competition_world.sdf'])
    xacro_file = PathJoinSubstitution(
        [FindPackageShare('pushbot_description'), 'urdf', 'pushbot.urdf.xacro'])
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file], on_stderr='warn'), value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': ['-r ', world]}.items())

    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ])

    odom_tf = Node(
        package='pushbot_autonomy', executable='odom_tf_broadcaster',
        name='odom_tf_broadcaster', output='screen', parameters=[{'use_sim_time': True}])
    detector = Node(
        package='pushbot_autonomy', executable='color_detector',
        name='color_detector', output='screen', parameters=[{'use_sim_time': True}])

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', 'competition_world', '-topic', 'robot_description',
                   '-name', 'pushbot', '-x', START_X, '-y', START_Y, '-z', START_Z,
                   '-Y', START_YAW])

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=world_default,
                              description='Gazebo SDF world file'),
        gazebo, state_publisher, bridge, odom_tf, detector,
        TimerAction(period=5.0, actions=[spawn]),
    ])
