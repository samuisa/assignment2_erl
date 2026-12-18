import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

# just to have yellow logs
YELLOW_ENV = {
    'RCUTILS_COLORIZED_OUTPUT': '1',
    'RCUTILS_CONSOLE_OUTPUT_FORMAT': '\033[93m[{severity}] [{time}] [{name}]: {message}\033[0m',
}

def generate_launch_description():
    pkg_treasure = get_package_share_directory('treasure_hunt')
    pkg_erl1 = get_package_share_directory('erl1')
    pkg_nav2 = get_package_share_directory('ros2_navigation')
    pkg_aruco = get_package_share_directory('aruco_opencv')

    # Percorsi ai tuoi file in treasure_hunt
    domain_file = os.path.join(pkg_treasure, 'pddl', 'treasure_domain.pddl')
    locations_file = os.path.join(pkg_treasure, 'config', 'locations.yaml')
    map_file = os.path.join(pkg_treasure, 'maps', 'treasure_map.yaml')  
    rviz_config_file = os.path.join(pkg_treasure, 'rviz', 'treasure_hunt.rviz')
    aruco_params_file = os.path.join(pkg_aruco,'config','aruco_tracker.yaml')

    # 1. Simulazione Gazebo + Robot (da erl1)
    spawn_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_erl1, 'launch', 'spawn_assignment2.launch.py')
        ),
        launch_arguments={
            'rviz_config': rviz_config_file,
        }.items()
    )

    # 2. Localization + Navigation (Nav2)
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2, 'launch', 'localization.launch.py')
        ),
        launch_arguments={
            'map': map_file,
            'use_sim_time': 'true',
        }.items()
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2, 'launch', 'navigation.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
        }.items()
    )

    # 3. Oracle (dal tuo pacchetto treasure_hunt)
    oracle = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_treasure, 'launch', 'oracle.launch.py')
        )
    )

    # 4. PlanSys2 Distributed (4 nodi separati + lifecycle_manager)
    params_file = os.path.join(
        get_package_share_directory('plansys2_bringup'), 'params', 'plansys2_params.yaml'
    )
    action_bt_file = os.path.join(
        get_package_share_directory('plansys2_executor'),
        'behavior_trees', 'plansys2_action_bt.xml'
    )
    start_action_bt_file = os.path.join(
        get_package_share_directory('plansys2_executor'),
        'behavior_trees', 'plansys2_start_action_bt.xml'
    )
    end_action_bt_file = os.path.join(
        get_package_share_directory('plansys2_executor'),
        'behavior_trees', 'plansys2_end_action_bt.xml'
    )

    domain_expert_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_domain_expert'),
            'launch', 'domain_expert_launch.py')),
        launch_arguments={
            'model_file': domain_file,
            'namespace': '',
            'params_file': params_file,
        }.items()
    )

    problem_expert_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_problem_expert'),
            'launch', 'problem_expert_launch.py')),
        launch_arguments={
            'model_file': domain_file,
            'problem_file': '',
            'namespace': '',
            'params_file': params_file,
        }.items()
    )

    planner_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_planner'),
            'launch', 'planner_launch.py')),
        launch_arguments={
            'namespace': '',
            'params_file': params_file,
        }.items()
    )

    executor_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_executor'),
            'launch', 'executor_launch.py')),
        launch_arguments={
            'namespace': '',
            'params_file': params_file,
            'default_action_bt_xml_filename': action_bt_file,
            'default_start_action_bt_xml_filename': start_action_bt_file,
            'default_end_action_bt_xml_filename': end_action_bt_file,
            'bt_builder_plugin': 'SimpleBTBuilder',
        }.items()
    )

    lifecycle_manager_cmd = Node(
        package='plansys2_lifecycle_manager',
        executable='lifecycle_manager_node',
        name='lifecycle_manager_node',
        namespace='',
        output='screen',
        parameters=[]
    )

    # 5. I 5 nodi Action Executor (partono insieme a PlanSys2)
    move_to_node = Node(
        package='treasure_hunt',
        executable='move_to_action_node',
        name='move_to_action_node',
        output='screen',
        additional_env=YELLOW_ENV,
        parameters=[
            {'locations_file': locations_file},
            {'use_sim_time': True},
        ]
    )

    search_marker_node = Node(
        package='treasure_hunt',
        executable='search_marker_action_node',
        name='search_marker_action_node',
        output='screen',
        additional_env=YELLOW_ENV,
        parameters=[{'use_sim_time': True}]
    )

    read_clue_node = Node(
        package='treasure_hunt',
        executable='read_clue_action_node',
        name='read_clue_action_node',
        output='screen',
        additional_env=YELLOW_ENV,
        parameters=[{'use_sim_time': True}]
    )

    pick_key_node = Node(
        package='treasure_hunt',
        executable='pick_key_action_node',
        name='pick_key_action_node',
        output='screen',
        additional_env=YELLOW_ENV,
        parameters=[{'use_sim_time': True}]
    )

    claim_treasure_node = Node(
        package='treasure_hunt',
        executable='claim_treasure_action_node',
        name='claim_treasure_action_node',
        output='screen',
        additional_env=YELLOW_ENV,
        parameters=[{'use_sim_time': True}]
    )

    # 6. Mission Controller (lo ritardiamo leggermente per dare tempo a tutto di salire)
    mission_controller_node = Node(
        package='treasure_hunt',
        executable='mission_controller',
        name='mission_controller',
        output='screen',
        additional_env=YELLOW_ENV,
        parameters=[{'use_sim_time': True}]
    )

    #7. Aruco tracker
    aruco_tracker_node = Node(
        package='aruco_opencv',
        executable='aruco_tracker_autostart',
        name='aruco_tracker',
        output='screen',
        parameters=[
            aruco_params_file,
            {'use_sim_time': True},]
    )

    return LaunchDescription([
        spawn_sim,
        oracle,
        localization,
        navigation,
        domain_expert_cmd,
        problem_expert_cmd,
        planner_cmd,
        executor_cmd,
        lifecycle_manager_cmd,
        aruco_tracker_node,
        TimerAction(
            period=5.0,
            actions=[
                move_to_node,
                search_marker_node,
                read_clue_node,
                pick_key_node,
                claim_treasure_node,
            ]
        ),
        TimerAction(
            period=10.0,
            actions=[mission_controller_node]
        ),
    ])