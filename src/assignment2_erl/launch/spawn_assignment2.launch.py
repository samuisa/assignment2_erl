import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node
from ament_index_python.packages import get_package_prefix, get_package_share_directory


def log_prefix(log_dir: Path, log_file: str) -> str:
    return f"bash -c 'exec \"$@\" > \"{log_dir / log_file}\" 2>&1' --"


def generate_launch_description():
    pkg_erl2 = get_package_share_directory('assignment2_erl')

    gazebo_models_path, _ = os.path.split(pkg_erl2)
    gz_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    os.environ['GZ_SIM_RESOURCE_PATH'] = gz_path + os.pathsep + gazebo_models_path

    workspace_root = Path(get_package_prefix('assignment2_erl')).resolve().parents[1]
    database_path = str(workspace_root / 'src' / 'assignment2_erl' / 'maps' / 'rtabmap.db')
    if not os.path.isfile(database_path):
        database_path = os.path.join(pkg_erl2, 'maps', 'rtabmap.db')

    log_dir = workspace_root / 'src' / 'assignment2_erl' / 'log'
    log_dir.mkdir(parents=True, exist_ok=True)

    rviz_launch_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Open RViz.'
    )

    world_arg = DeclareLaunchArgument(
        'world', default_value='treasure_world.sdf',
        description='Name of the Gazebo world file to load'
    )

    x_arg = DeclareLaunchArgument('x', default_value='0.0', description='Spawn x')
    y_arg = DeclareLaunchArgument('y', default_value='-2.0', description='Spawn y')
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

    urdf_file_path = PathJoinSubstitution([
        pkg_erl2,
        'urdf',
        LaunchConfiguration('model')
    ])

    world_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_erl2, 'launch', 'world.launch.py'),
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
        }.items()
    )

    navigation_container_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_erl2, 'launch', 'navigation_container.launch.py'),
        ),
        launch_arguments={
            'first_waypoint': LaunchConfiguration('first_waypoint'),
        }.items(),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_erl2, 'rviz', 'urdf.rviz')],
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[
            {'use_sim_time': True},
        ],
        prefix=log_prefix(log_dir, 'rviz2.log'),
        output='screen',
    )

    spawn_urdf_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'my_robot',
            '-topic', 'robot_description',
            '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
            '-z', '0.5', '-Y', LaunchConfiguration('yaw')
        ],
        prefix=log_prefix(log_dir, 'spawn_my_robot.log'),
        output='screen',
        parameters=[
            {'use_sim_time': True},
        ]
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        prefix=log_prefix(log_dir, 'robot_state_publisher.log'),
        output='screen',
        parameters=[
            {'robot_description': Command(['xacro', ' ', urdf_file_path]),
             'use_sim_time': True},
        ],
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static')
        ]
    )

    gz_image_bridge_node = Node(
        package='ros_gz_image',
        executable='image_bridge',
        arguments=[
            '/camera/image',
        ],
        prefix=log_prefix(log_dir, 'image_bridge.log'),
        output='screen',
        parameters=[
            {'use_sim_time': True,
             'camera.image.compressed.jpeg_quality': 75},
        ],
    )

    aruco_node = Node(
        package='aruco_opencv',
        executable='aruco_tracker_autostart',
        name='aruco_tracker',
        prefix=log_prefix(log_dir, 'aruco_tracker.log'),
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
                'use_sim_time': True,
            }
        ],
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        prefix=log_prefix(log_dir, 'ekf_filter_node.log'),
        output='screen',
        parameters=[
            os.path.join(pkg_erl2, 'config', 'ekf.yaml'),
            {'use_sim_time': True},
        ]
    )

    rtabmap_node = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        prefix=log_prefix(log_dir, 'rtabmap.log'),
        output='screen',
        parameters=[
            {
                'frame_id': 'link_chassis',
                'database_path': database_path,
                'use_sim_time': True,
                'Mem/IncrementalMemory': 'false',
                'Mem/InitWMWithAllNodes': 'true',
                'initial_pose': '0.0 0.0 0.0 0.0 0.0 0.0',
                'subscribe_depth': True,
                'subscribe_rgb': True,
                'subscribe_scan_cloud': True,
                'gen_depth': False,
                'gen_depth_decimation': 1,
                'gen_depth_fill_holes_size': 3,
                'approx_sync': True,
                'topic_queue_size': 30,
                'sync_queue_size': 30,
                'Reg/Force3DoF': 'true',
                'Reg/Strategy': '1',
                'RGBD/LinearUpdate': '0.01',
                'RGBD/AngularUpdate': '0.05',
                'RGBD/NeighborLinkRefining': 'False',
                'RGBD/ProximityBySpace': 'true',
                'RGBD/ProximityMaxGraphDepth': '0',
                'RGBD/ProximityPathMaxNeighbors': '10',
                'RGBD/OptimizeMaxError': '0.5',
                'Icp/VoxelSize': '0.05',
                'Icp/MaxCorrespondenceDistance': '0.5',
                'Icp/PointToPlane': 'false',
                'Vis/MinInliers': '5',
                'Grid/Sensor': '2',
                'Grid/RangeMin': '0.40',
                'Grid/RangeMax': '15.0',
                'Grid/MaxGroundHeight': '-0.02',
                'Grid/MaxObstacleHeight': '1.5',
                'wait_for_transform': 0.5,
            }
        ],
        remappings=[
            ('rgb/image', '/camera/image'),
            ('rgb/camera_info', '/camera/camera_info'),
            ('scan_cloud', '/scan/points'),
            ('odom', '/odometry/filtered'),
            ('depth/image', '/camera/depth_image'),
        ],
    )

    gz_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/camera_joint/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/scan/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
        ],
        prefix=log_prefix(log_dir, 'parameter_bridge.log'),
        output='screen',
        parameters=[
            {'use_sim_time': True},
        ]
    )

    launchDescriptionObject = LaunchDescription()

    launchDescriptionObject.add_action(rviz_launch_arg)
    launchDescriptionObject.add_action(world_arg)
    launchDescriptionObject.add_action(model_arg)
    launchDescriptionObject.add_action(first_waypoint_arg)
    launchDescriptionObject.add_action(x_arg)
    launchDescriptionObject.add_action(y_arg)
    launchDescriptionObject.add_action(yaw_arg)
    launchDescriptionObject.add_action(world_launch)
    launchDescriptionObject.add_action(navigation_container_launch)
    launchDescriptionObject.add_action(rviz_node)
    launchDescriptionObject.add_action(spawn_urdf_node)
    launchDescriptionObject.add_action(robot_state_publisher_node)
    launchDescriptionObject.add_action(gz_bridge_node)
    launchDescriptionObject.add_action(gz_image_bridge_node)
    launchDescriptionObject.add_action(aruco_node)
    launchDescriptionObject.add_action(ekf_node)
    launchDescriptionObject.add_action(rtabmap_node)

    return launchDescriptionObject