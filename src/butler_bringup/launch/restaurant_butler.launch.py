import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_stack(context):
    pkg_nav = get_package_share_directory('butler_navigation')
    params_file = LaunchConfiguration('butler_params_file').perform(context)
    gazebo_gui = LaunchConfiguration('gazebo_gui').perform(context)
    software_gl = LaunchConfiguration('software_gl').perform(context)
    use_rviz = LaunchConfiguration('use_rviz').perform(context)
    map_yaml = LaunchConfiguration('map').perform(context)
    use_mock_raw = LaunchConfiguration('use_mock_nav').perform(context).strip().lower()
    use_mock_nav = use_mock_raw == 'true'
    mock_delay_sec = float(LaunchConfiguration('mock_delay_sec').perform(context))
    sim_time_raw = LaunchConfiguration('use_sim_time').perform(context).strip().lower()
    use_sim_time = (not use_mock_nav) if not sim_time_raw else (sim_time_raw == 'true')
    sim_time_str = 'true' if use_sim_time else 'false'

    locations_file = LaunchConfiguration('locations_file').perform(context)
    confirm_mode_raw = LaunchConfiguration('confirm_mode').perform(context).strip()
    readiness_mode_raw = LaunchConfiguration('readiness_mode').perform(context).strip()
    confirm_raw = LaunchConfiguration('confirm_timeout_sec').perform(context).strip()
    kitchen_raw = LaunchConfiguration('kitchen_timeout_sec').perform(context).strip()
    table_raw = LaunchConfiguration('table_timeout_sec').perform(context).strip()
    policy_raw = LaunchConfiguration('table_order_policy').perform(context).strip()
    retries_raw = LaunchConfiguration('max_nav_retries').perform(context).strip()

    overrides = {
        'use_sim_time': use_sim_time,
        'locations_file': locations_file,
    }
    if confirm_mode_raw:
        overrides['confirm_mode'] = confirm_mode_raw
    if readiness_mode_raw:
        overrides['readiness_mode'] = readiness_mode_raw
    if confirm_raw:
        overrides['confirm_timeout_sec'] = float(confirm_raw)
        if not kitchen_raw:
            overrides['kitchen_timeout_sec'] = -1.0
        if not table_raw:
            overrides['table_timeout_sec'] = -1.0
    if kitchen_raw:
        overrides['kitchen_timeout_sec'] = float(kitchen_raw)
    if table_raw:
        overrides['table_timeout_sec'] = float(table_raw)
    if policy_raw:
        overrides['table_order_policy'] = policy_raw
    if retries_raw:
        overrides['max_nav_retries'] = int(retries_raw)

    actions = []
    if use_mock_nav:
        actions.append(
            Node(
                package='butler_core',
                executable='mock_nav_server',
                name='mock_nav_server',
                output='screen',
                parameters=[
                    {
                        'use_sim_time': use_sim_time,
                        'arrival_delay_sec': mock_delay_sec,
                    }
                ],
            )
        )
    else:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_nav, 'launch', 'navigation.launch.py')
                ),
                launch_arguments={
                    'use_gazebo': 'true',
                    'gazebo_gui': gazebo_gui,
                    'software_gl': software_gl,
                    'use_rviz': use_rviz,
                    'use_sim_time': sim_time_str,
                    'map': map_yaml,
                }.items(),
            )
        )

    actions.append(
        Node(
            package='butler_core',
            executable='butler_node',
            name='butler_node',
            output='screen',
            parameters=[params_file, overrides],
        )
    )
    return actions


def generate_launch_description():
    pkg_nav = get_package_share_directory('butler_navigation')
    pkg_core = get_package_share_directory('butler_core')

    default_map = os.path.join(pkg_nav, 'maps', 'restaurant_map.yaml')
    default_locations = os.path.join(pkg_nav, 'config', 'locations.yaml')
    default_butler_params = os.path.join(pkg_core, 'config', 'butler_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'gazebo_gui',
            default_value='true',
            description='Start Gazebo Classic 11 client GUI.',
        ),
        DeclareLaunchArgument(
            'software_gl',
            default_value='false',
            description='Force Mesa software OpenGL fallback for Gazebo/OGRE GUI.',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Start RViz2 with Nav2 displays.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='',
            description='Override use_sim_time (defaults to false with use_mock_nav, else true).',
        ),
        DeclareLaunchArgument(
            'use_mock_nav',
            default_value='false',
            description='Use mock NavigateToPose server instead of Gazebo + Nav2.',
        ),
        DeclareLaunchArgument(
            'mock_delay_sec',
            default_value='0.15',
            description='Delay in seconds before mock NavigateToPose reports arrival.',
        ),
        DeclareLaunchArgument(
            'butler_params_file',
            default_value=default_butler_params,
            description='Path to butler_node ROS parameters YAML.',
        ),
        DeclareLaunchArgument(
            'confirm_mode',
            default_value='',
            description=(
                'Optional confirmation policy override '
                '("manual", "auto", "kitchen_only", "table_only").'
            ),
        ),
        DeclareLaunchArgument(
            'readiness_mode',
            default_value='',
            description=(
                'Optional startup readiness check mode '
                '("auto", "full", "action_only", "disabled").'
            ),
        ),
        DeclareLaunchArgument(
            'confirm_timeout_sec',
            default_value='',
            description='Optional fallback override for confirmation timeouts (seconds).',
        ),
        DeclareLaunchArgument(
            'kitchen_timeout_sec',
            default_value='',
            description='Optional override for kitchen confirmation timeout (seconds).',
        ),
        DeclareLaunchArgument(
            'table_timeout_sec',
            default_value='',
            description='Optional override for table confirmation timeout (seconds).',
        ),
        DeclareLaunchArgument(
            'table_order_policy',
            default_value='',
            description='Optional table order policy ("shortest" or "received").',
        ),
        DeclareLaunchArgument(
            'max_nav_retries',
            default_value='',
            description='Optional max navigation retries per leg on abort.',
        ),
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description='Path to occupancy grid map YAML.',
        ),
        DeclareLaunchArgument(
            'locations_file',
            default_value=default_locations,
            description='Path to named locations YAML.',
        ),

        OpaqueFunction(function=_build_stack),
    ])
