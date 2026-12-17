import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    Command,
    PythonExpression,
)
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_erl2 = get_package_share_directory('assignment2_erl')
    pkg_ros2_navigation = get_package_share_directory('ros2_navigation')

    gazebo_models_path, _ = os.path.split(pkg_erl2)
    gz_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    os.environ['GZ_SIM_RESOURCE_PATH'] = gz_path + os.pathsep + gazebo_models_path

    sim_arg = DeclareLaunchArgument(
        'sim', default_value='false',
        description='Avvia i nodi Gazebo e RSP/EKF locali (false sul robot reale).'
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Usa /clock simulato (false sul robot reale).'
    )
    rviz_launch_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Open RViz.'
    )

    x_arg = DeclareLaunchArgument('x', default_value='0.0', description='Spawn x')
    y_arg = DeclareLaunchArgument('y', default_value='0.0', description='Spawn y')
    yaw_arg = DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn yaw')

    model_arg = DeclareLaunchArgument(
        'model', default_value='my_robot.urdf',
        description='Name of the URDF description to load'
    )

    first_waypoint_arg = DeclareLaunchArgument(
        'first_waypoint',
        default_value='a',
        description='First clue waypoint (a, b, c or d).',
    )

    robot_number_arg = DeclareLaunchArgument(
        'robot_number',
        default_value='2',
        description='Numero del robot (prefisso /rosbot_<n> sui topic).',
    )

    sim = LaunchConfiguration('sim')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_sim_time_bool = ParameterValue(use_sim_time, value_type=bool)
    robot_number = LaunchConfiguration('robot_number')

    # Doppio prefisso solo sul robot reale 2 (non in simulazione)
    is_double_prefix_expr = [
        "('", sim, "'.strip().lower() not in ('true', '1') and '",
        robot_number, "'.strip() == '2')"
    ]

    sensor_prefix = PythonExpression([
        "'/rosbot_' + '", robot_number, "'.strip() + '/rosbot_' + '",
        robot_number, "'.strip() if ",
        *is_double_prefix_expr,
        " else '/rosbot_' + '", robot_number, "'.strip()"
    ])

    depth_suffix = PythonExpression([
        "'/camera/depth/image' if ",
        *is_double_prefix_expr,
        " else '/camera/rgb/depth_image'"
    ])

    urdf_file_path = PathJoinSubstitution([
        pkg_erl2,
        'urdf',
        LaunchConfiguration('model')
    ])

    navigation_container_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_erl2, 'launch', 'navigation_container.launch.py'),
        ),
        launch_arguments={
            'first_waypoint': LaunchConfiguration('first_waypoint'),
            'use_sim_time': use_sim_time,
        }.items(),
    )

    mapping_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros2_navigation, 'launch', 'mapping.launch.py'),
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
        }.items(),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_erl2, 'rviz', 'urdf.rviz')],
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[
            {'use_sim_time': use_sim_time_bool},
        ],
        output='screen',
    )

    # --- Nodi solo simulazione ---
    spawn_urdf_node = Node(
        package='ros_gz_sim',
        executable='create',
        condition=IfCondition(sim),
        arguments=[
            '-name', 'my_robot',
            '-topic', ['/rosbot_', robot_number, '/robot_description'],
            '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
            '-z', '0.5', '-Y', LaunchConfiguration('yaw')
        ],
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time_bool},
        ]
    )

    gz_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        condition=IfCondition(sim),
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/camera_joint/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/scan/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ],
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time_bool},
        ]
    )

    gz_image_bridge_node = Node(
        package='ros_gz_image',
        executable='image_bridge',
        condition=IfCondition(sim),
        arguments=[
            '/camera/image',
        ],
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time_bool,
             'camera.image.compressed.jpeg_quality': 75},
        ],
    )

    # Disabilitati sul robot reale perché girano già /rosbot_<n>/robot_state_publisher e /rosbot_<n>/ekf_node
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        condition=IfCondition(sim),
        output='screen',
        parameters=[
            {'robot_description': Command(['xacro', ' ', urdf_file_path]),
             'use_sim_time': use_sim_time_bool},
        ],
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        condition=IfCondition(sim),
        output='screen',
        parameters=[
            os.path.join(pkg_erl2, 'config', 'ekf.yaml'),
            {'use_sim_time': use_sim_time_bool},
        ]
    )

    aruco_node = Node(
        package='aruco_opencv',
        executable='aruco_tracker_autostart',
        name='aruco_tracker',
        output='screen',
        parameters=[
            {
                'cam_base_topic': '/camera/image',
                'marker_dict': 'ARUCO_ORIGINAL',
                'marker_size': 0.2,
                'image_is_rectified': False,
                'image_sub_compressed': False,
                'image_sub_qos.reliability': 2,
                'image_sub_qos.durability': 2,
                'image_sub_qos.depth': 1,
                'publish_tf': True,
                'output_frame': '',
                'use_sim_time': use_sim_time_bool,
            }
        ],
    )

    launchDescriptionObject = LaunchDescription()

    launchDescriptionObject.add_action(sim_arg)
    launchDescriptionObject.add_action(use_sim_time_arg)
    launchDescriptionObject.add_action(rviz_launch_arg)
    launchDescriptionObject.add_action(model_arg)
    launchDescriptionObject.add_action(first_waypoint_arg)
    launchDescriptionObject.add_action(robot_number_arg)
    launchDescriptionObject.add_action(x_arg)
    launchDescriptionObject.add_action(y_arg)
    launchDescriptionObject.add_action(yaw_arg)

    # Remap comuni con prefisso singolo /rosbot_<robot_number>/ (/clock resta globale)
    launchDescriptionObject.add_action(SetRemap(src='/tf', dst=['/rosbot_', robot_number, '/tf']))
    launchDescriptionObject.add_action(SetRemap(src='/tf_static', dst=['/rosbot_', robot_number, '/tf_static']))
    launchDescriptionObject.add_action(SetRemap(src='/robot_description', dst=['/rosbot_', robot_number, '/robot_description']))
    launchDescriptionObject.add_action(SetRemap(src='robot_description', dst=['/rosbot_', robot_number, '/robot_description']))
    launchDescriptionObject.add_action(SetRemap(src='/cmd_vel', dst=['/rosbot_', robot_number, '/cmd_vel']))
    launchDescriptionObject.add_action(SetRemap(src='/odom', dst=['/rosbot_', robot_number, '/odom']))
    launchDescriptionObject.add_action(SetRemap(src='/odometry/filtered', dst=['/rosbot_', robot_number, '/odometry/filtered']))
    launchDescriptionObject.add_action(SetRemap(src='/joint_states', dst=['/rosbot_', robot_number, '/joint_states']))
    launchDescriptionObject.add_action(SetRemap(src='/imu', dst=['/rosbot_', robot_number, '/imu']))
    launchDescriptionObject.add_action(SetRemap(src='/scan/points', dst=['/rosbot_', robot_number, '/scan/points']))
    launchDescriptionObject.add_action(SetRemap(src='/camera_joint/cmd_pos', dst=['/rosbot_', robot_number, '/camera_joint/cmd_pos']))
    launchDescriptionObject.add_action(SetRemap(src='/ground_truth/odom', dst=['/rosbot_', robot_number, '/ground_truth/odom']))
    launchDescriptionObject.add_action(SetRemap(src='/camera/points', dst=['/rosbot_', robot_number, '/camera/rgb/points']))
    launchDescriptionObject.add_action(SetRemap(src='/aruco_detections', dst=['/rosbot_', robot_number, '/aruco_detections']))
    launchDescriptionObject.add_action(SetRemap(src='/aruco_info', dst=['/rosbot_', robot_number, '/aruco_info']))
    launchDescriptionObject.add_action(SetRemap(src='/fsm_status', dst=['/rosbot_', robot_number, '/fsm_status']))
    launchDescriptionObject.add_action(SetRemap(src='/maneuver_complete', dst=['/rosbot_', robot_number, '/maneuver_complete']))
    launchDescriptionObject.add_action(SetRemap(src='/marker_reached', dst=['/rosbot_', robot_number, '/marker_reached']))
    launchDescriptionObject.add_action(SetRemap(src='/marker_image', dst=['/rosbot_', robot_number, '/marker_image']))

    # Remap sensori: doppio prefisso solo se robot_number == 2 e sim == false
    launchDescriptionObject.add_action(SetRemap(src='/scan', dst=[sensor_prefix, '/scan']))
    launchDescriptionObject.add_action(SetRemap(src='/camera/image', dst=[sensor_prefix, '/camera/rgb/image_raw']))
    launchDescriptionObject.add_action(SetRemap(src='/camera/image/compressed', dst=[sensor_prefix, '/camera/rgb/image_raw/compressed']))
    launchDescriptionObject.add_action(SetRemap(src='/camera/camera_info', dst=[sensor_prefix, '/camera/rgb/camera_info']))
    launchDescriptionObject.add_action(SetRemap(src='/camera/depth_image', dst=[sensor_prefix, depth_suffix]))

    launchDescriptionObject.add_action(mapping_launch)
    launchDescriptionObject.add_action(navigation_container_launch)
    launchDescriptionObject.add_action(rviz_node)
    launchDescriptionObject.add_action(spawn_urdf_node)
    launchDescriptionObject.add_action(robot_state_publisher_node)
    launchDescriptionObject.add_action(gz_bridge_node)
    launchDescriptionObject.add_action(gz_image_bridge_node)
    launchDescriptionObject.add_action(aruco_node)
    launchDescriptionObject.add_action(ekf_node)

    return launchDescriptionObject