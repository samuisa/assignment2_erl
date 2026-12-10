import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from pathlib import Path
from ament_index_python.packages import get_package_prefix

def generate_launch_description():

    sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='True', description='Flag to enable use_sim_time'
    )

    workspace_root = Path(get_package_prefix('ros2_navigation')).resolve().parents[1]
    db_path = str(workspace_root / 'rtabmap.db')
    
    rtabmap_node = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        parameters=[
            {
                'frame_id': 'link_chassis',
                'database_path': db_path,
                'use_sim_time': LaunchConfiguration('use_sim_time'),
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
                'RGBD/ProximityBySpace': 'false',
                'RGBD/OptimizeMaxError': '0.1',
                'Icp/MaxCorrespondenceDistance': '0.3',
                'Icp/PointToPlane': 'false',
                'Vis/MinInliers': '15',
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
        # arguments=['--delete_db_on_start'],
    )

    launchDescriptionObject = LaunchDescription()
    launchDescriptionObject.add_action(sim_time_arg)
    launchDescriptionObject.add_action(rtabmap_node)

    return launchDescriptionObject