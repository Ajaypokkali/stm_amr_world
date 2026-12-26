import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bot_pkg = get_package_share_directory("guide_bot_description")
    uni_pkg = get_package_share_directory("stm_amr_world")
    bench_dir = os.path.expanduser("~/guide_robot_ws/benchmarks")

    xacro_file = os.path.join(bot_pkg, "urdf", "guide_bot.urdf.xacro")
    world_file = os.path.join(uni_pkg, "worlds", "world_university.sdf")
    bot_bridge_cfg = os.path.join(bot_pkg, "config", "bridge.yaml")
    cctv_bridge_cfg = os.path.join(bench_dir, "uni_cctv_bridge.yaml")

    x_arg = DeclareLaunchArgument("x", default_value="-20.0")
    y_arg = DeclareLaunchArgument("y", default_value="2.0")
    yaw_arg = DeclareLaunchArgument("yaw", default_value="0.0")

    # Ensure Gazebo finds stm_amr_world meshes and floor/sign label textures
    gz_res = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=os.path.join(uni_pkg, "worlds") + ":" + os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
    )

    robot_desc = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": f"-r {world_file}", "on_exit_shutdown": "true"}.items(),
    )

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_desc, "use_sim_time": True}],
        output="screen",
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name", "guide_bot",
            "-topic", "robot_description",
            "-x", LaunchConfiguration("x"),
            "-y", LaunchConfiguration("y"),
            "-z", "0.05",
            "-Y", LaunchConfiguration("yaw"),
        ],
        output="screen",
    )

    bot_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="bot_bridge",
        parameters=[{"config_file": bot_bridge_cfg, "use_sim_time": True}],
        output="screen",
    )

    cctv_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="cctv_bridge",
        parameters=[{"config_file": cctv_bridge_cfg, "use_sim_time": True}],
        output="screen",
    )

    return LaunchDescription([
        x_arg, y_arg, yaw_arg, gz_res, gz_sim, rsp, spawn, bot_bridge, cctv_bridge
    ])
