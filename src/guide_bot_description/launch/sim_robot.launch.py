import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg = get_package_share_directory('guide_bot_description')
    xacro_file = os.path.join(pkg, 'urdf', 'guide_bot.urdf.xacro')
    world_arg = DeclareLaunchArgument('world', default_value='test_corridor.sdf')
    world_file = PathJoinSubstitution([pkg, 'worlds', LaunchConfiguration('world')])
    bridge_cfg = os.path.join(pkg, 'config', 'bridge.yaml')

    robot_desc = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': ['-r ', world_file]}.items()
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
        output='screen'
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'guide_bot', '-topic', 'robot_description', '-x', '0.5', '-y', '0.0', '-z', '0.02'],
        output='screen'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
        output='screen'
    )

    return LaunchDescription([
        world_arg,gz_sim, rsp, spawn, bridge])
