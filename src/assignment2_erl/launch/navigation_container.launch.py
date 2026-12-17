import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def log_prefix(log_dir: Path, log_file: str) -> str:
    return f"bash -c 'exec \"$@\" > \"{log_dir / log_file}\" 2>&1' --"


def generate_launch_description():
    treasure_hunt_share = get_package_share_directory('treasure_hunt')
    plansys2_share = get_package_share_directory('plansys2_bringup')
    navigation_share = get_package_share_directory('ros2_navigation')

    workspace_root = Path(get_package_prefix('assignment2_erl')).resolve().parents[1]
    log_dir = workspace_root / 'src' / 'assignment2_erl' / 'log'
    log_dir.mkdir(parents=True, exist_ok=True)

    first_waypoint_arg = DeclareLaunchArgument(
        'first_waypoint',
        default_value='a',
        description='First clue waypoint (a, b, c or d).',
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Usa /clock simulato (false sul robot reale).',
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_sim_time_bool = ParameterValue(use_sim_time, value_type=bool)

    plansys2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(plansys2_share, 'launch', 'plansys2_bringup_launch_monolithic.py')
        ),
        launch_arguments={
            'model_file': os.path.join(treasure_hunt_share, 'pddl', 'treasure_domain.pddl'),
            'problem_file': os.path.join(treasure_hunt_share, 'pddl', 'treasure_problem.pddl'),
        }.items(),
    )

    oracle_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(treasure_hunt_share, 'launch', 'oracle.launch.py')
        )
    )

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(navigation_share, 'launch', 'navigation.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    mission_controller_node = Node(
        package='assignment2_erl',
        executable='mission_controller',
        name='mission_controller',
        parameters=[
            {
                'first_waypoint': LaunchConfiguration('first_waypoint'),
                'use_sim_time': use_sim_time_bool,
            }
        ],
        prefix=log_prefix(log_dir, 'mission_controller.log'),
        output='screen',
    )

    delayed_mission_controller = TimerAction(
        period=5.0,
        actions=[mission_controller_node],
    )

    nodes = [
        Node(
            package='assignment2_erl',
            executable='image_detection_node',
            name='image_detection_node',
            parameters=[{'use_sim_time': use_sim_time_bool}],
            prefix=log_prefix(log_dir, 'image_detection.log'),
            output='screen',
        ),
        # Decommenta solo se image_annotator.cpp è un eseguibile separato in CMakeLists.txt
        # Node(
        #     package='assignment2_erl',
        #     executable='image_annotator',
        #     name='image_annotator',
        #     parameters=[{'use_sim_time': use_sim_time_bool}],
        #     prefix=log_prefix(log_dir, 'image_annotator.log'),
        #     output='screen',
        # ),
        Node(
            package='assignment2_erl',
            executable='move_to_action',
            name='move_to_action',
            parameters=[
                {
                    'locations_file': os.path.join(
                        treasure_hunt_share, 'config', 'locations.yaml'
                    ),
                    'use_sim_time': use_sim_time_bool,
                }
            ],
            prefix=log_prefix(log_dir, 'move_to_action.log'),
            output='screen',
        ),
        Node(
            package='assignment2_erl',
            executable='search_marker_action',
            name='search_marker_action',
            parameters=[{'use_sim_time': use_sim_time_bool}],
            prefix=log_prefix(log_dir, 'search_marker_action.log'),
            output='screen',
        ),
        Node(
            package='assignment2_erl',
            executable='read_clue_action',
            name='read_clue_action',
            parameters=[{'use_sim_time': use_sim_time_bool}],
            prefix=log_prefix(log_dir, 'read_clue_action.log'),
            output='screen',
        ),
        Node(
            package='assignment2_erl',
            executable='pick_key_action',
            name='pick_key_action',
            parameters=[{'use_sim_time': use_sim_time_bool}],
            prefix=log_prefix(log_dir, 'pick_key_action.log'),
            output='screen',
        ),
        Node(
            package='assignment2_erl',
            executable='claim_treasure_action',
            name='claim_treasure_action',
            parameters=[{'use_sim_time': use_sim_time_bool}],
            prefix=log_prefix(log_dir, 'claim_treasure_action.log'),
            output='screen',
        ),
        delayed_mission_controller,
    ]

    return LaunchDescription(
        [first_waypoint_arg, use_sim_time_arg, plansys2_launch, oracle_launch, navigation_launch, *nodes]
    )