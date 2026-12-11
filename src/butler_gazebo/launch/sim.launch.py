import os
import socket
import struct

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _check_gui_display(context):
    gui_val = LaunchConfiguration('gui').perform(context).strip().lower()
    if gui_val != 'true':
        return []

    messages = []
    display = os.environ.get('DISPLAY', '')
    if not display:
        messages.append(
            LogInfo(
                msg=(
                    '[GUI WARNING] DISPLAY is empty while gui:=true. '
                    'Set DISPLAY=:0 in WSL2 or launch with gazebo_gui:=false.'
                )
            )
        )
        return messages

    wl_sock = '/mnt/wslg/runtime-dir/wayland-0'
    if os.path.exists(wl_sock):
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(0.5)
        try:
            sock.connect(wl_sock)
            sock.sendall(struct.pack('III', 1, (12 << 16) | 1, 2))
            data = sock.recv(1024)
            if not data:
                raise TimeoutError('Empty response from WSLg wayland-0')
        except OSError as exc:
            messages.append(
                LogInfo(
                    msg=(
                        '[GUI ERROR] WSLg Weston compositor (/mnt/wslg/runtime-dir/wayland-0) '
                        f'is unresponsive ({exc}). Gazebo/RViz windows may stay IsUnMapped '
                        'until you run "wsl --shutdown" from Windows PowerShell and relaunch.'
                    )
                )
            )
        finally:
            sock.close()
    return messages


def generate_launch_description():
    pkg_gazebo = get_package_share_directory('butler_gazebo')
    pkg_description = get_package_share_directory('butler_description')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    default_world = os.path.join(pkg_gazebo, 'worlds', 'restaurant.world')
    models_dir = os.path.join(pkg_gazebo, 'models')
    xacro_file = os.path.join(pkg_description, 'urdf', 'butler_robot.urdf.xacro')

    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    software_gl = LaunchConfiguration('software_gl')
    use_sim_time = LaunchConfiguration('use_sim_time')
    spawn_x = LaunchConfiguration('x')
    spawn_y = LaunchConfiguration('y')
    spawn_z = LaunchConfiguration('z')
    spawn_yaw = LaunchConfiguration('yaw')

    robot_description_content = Command([
        FindExecutable(name='xacro'),
        ' ',
        xacro_file,
    ])
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=default_world,
            description='Full path to the Gazebo Classic restaurant world file.',
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Start Gazebo client GUI (set false for headless).',
        ),
        DeclareLaunchArgument(
            'software_gl',
            default_value='false',
            description='Force Mesa LIBGL_ALWAYS_SOFTWARE=1 fallback for Gazebo/OGRE GUI.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock (/clock).',
        ),
        DeclareLaunchArgument('x', default_value='-4.5', description='Robot spawn X (Home).'),
        DeclareLaunchArgument('y', default_value='-3.6', description='Robot spawn Y (Home).'),
        DeclareLaunchArgument('z', default_value='0.02', description='Robot spawn Z.'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Robot spawn yaw (rad).'),

        SetEnvironmentVariable(
            name='GAZEBO_MODEL_DATABASE_URI',
            value='',
        ),

        SetEnvironmentVariable(
            name='QT_X11_NO_MITSHM',
            value='1',
            condition=IfCondition(gui),
        ),

        SetEnvironmentVariable(
            name='LIBGL_ALWAYS_SOFTWARE',
            value='1',
            condition=IfCondition(software_gl),
        ),

        AppendEnvironmentVariable(
            name='GAZEBO_MODEL_PATH',
            value=models_dir,
        ),

        OpaqueFunction(function=_check_gui_display),

        GroupAction(
            scoped=True,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
                    ),
                    launch_arguments={
                        'world': world,
                        'pause': 'false',
                        'params_file': '',
                        'server_required': 'true',
                    }.items(),
                ),
            ],
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
            ),
            condition=IfCondition(gui),
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[
                robot_description,
                {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
            ],
        ),

        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            name='spawn_butler_robot',
            output='screen',
            arguments=[
                '-topic', 'robot_description',
                '-entity', 'butler_robot',
                '-x', spawn_x,
                '-y', spawn_y,
                '-z', spawn_z,
                '-Y', spawn_yaw,
            ],
        ),
    ])
