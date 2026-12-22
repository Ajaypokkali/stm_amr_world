"""ros2 launch stm_amr_world world.launch.py [headless:=true] [robot:=false] [x:=-18 y:=1.4 yaw:=0] [cctv:=2]"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('stm_amr_world')
    world = os.path.join(pkg, 'worlds', 'world_university.sdf')
    flags = PythonExpression(
        ["'-r -s --headless-rendering ' if '", LaunchConfiguration('headless'), "' == 'true' else '-r --gui-config ",
         os.path.join(pkg, 'config', 'gui.config'), " '"])

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', description='run without the GUI'),
        DeclareLaunchArgument('robot', default_value='true', description='spawn guide_bot'),
        DeclareLaunchArgument('x', default_value='-18.0'),
        DeclareLaunchArgument('y', default_value='1.4'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('cctv', default_value='0', description='open a window showing this camera, 1-13'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': [flags, world], 'on_exit_shutdown': 'true'}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml')}]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             condition=IfCondition(LaunchConfiguration('robot')),
             arguments=['-world', 'world_university', '-name', 'guide_bot',
                        '-file', os.path.join(pkg, 'models', 'guide_bot.sdf'),
                        '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'), '-z', '0.15',
                        '-Y', LaunchConfiguration('yaw')]),
        ExecuteProcess(
            cmd=['ros2', 'run', 'rqt_image_view', 'rqt_image_view',
                 ['/cctv/cam_', LaunchConfiguration('cctv'), '/image']],
            output='log',
            condition=IfCondition(PythonExpression(["'", LaunchConfiguration('cctv'), "' != '0'"]))),
    ])
