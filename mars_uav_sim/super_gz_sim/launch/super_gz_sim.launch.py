import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("super_gz_sim")
    bridge_cfg = os.path.join(pkg_share, "config", "bridge.yaml")
    ctrl_cfg = os.path.join(pkg_share, "config", "super_gz_controller.yaml")
    planner_cfg = os.path.join(pkg_share, "config", "super_gz_planner.yaml")
    rviz_cfg = os.path.join(pkg_share, "rviz", "super_gz.rviz")

    world_name = LaunchConfiguration("world").perform(context)
    headless = LaunchConfiguration("headless").perform(context).lower() == "true"
    use_rviz = LaunchConfiguration("rviz").perform(context).lower() == "true"
    spawn_x = LaunchConfiguration("spawn_x").perform(context)
    spawn_y = LaunchConfiguration("spawn_y").perform(context)
    spawn_z = LaunchConfiguration("spawn_z").perform(context)

    world_sdf = world_name if world_name.endswith(".sdf") else f"{world_name}.sdf"
    world_key = os.path.splitext(os.path.basename(world_sdf))[0]

    if spawn_x == "auto" or spawn_y == "auto":
        default_xy = [0.0, 0.0]
        srv_cfg = os.environ.get("GZ_SIM_SERVER_CONFIG_PATH", "")
        spawns_yaml = os.path.join(os.path.dirname(srv_cfg), "worlds", "world_spawns.yaml") if srv_cfg else ""
        if spawns_yaml and os.path.exists(spawns_yaml):
            with open(spawns_yaml, encoding="utf-8") as f:
                spawns_data = yaml.safe_load(f) or {}
            default_xy = spawns_data.get(world_key, [0.0, 0.0])
        if spawn_x == "auto":
            spawn_x = str(default_xy[0])
        if spawn_y == "auto":
            spawn_y = str(default_xy[1])

    gz_args = ["-r", world_sdf]
    if headless:
        gz_args = ["-s", "-r", "--headless-rendering", world_sdf]

    gz_sim = ExecuteProcess(
        cmd=["gz", "sim", *gz_args],
        output="screen",
    )

    spawn_uav = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name", "super_uav",
            "-file", "model://super_uav_lidar_3d",
            "-x", spawn_x,
            "-y", spawn_y,
            "-z", spawn_z,
        ],
        output="screen",
    )

    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{
            "config_file": bridge_cfg,
            "use_sim_time": True,
        }],
        output="screen",
    )

    lidar_to_world = Node(
        package="super_gz_sim",
        executable="lidar_to_world_node",
        parameters=[{
            "use_sim_time": True,
            "lidar_offset_xyz": [0.0, 0.0, 0.080],
        }],
        output="screen",
    )

    se3_controller = Node(
        package="super_gz_sim",
        executable="se3_controller_node",
        parameters=[ctrl_cfg, {"use_sim_time": True}],
        output="screen",
    )

    super_planner = Node(
        package="super_planner",
        executable="fsm_node",
        parameters=[{
            "use_sim_time": True,
            "config_name": planner_cfg,
        }],
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_cfg],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(str(use_rviz).lower()),
        output="screen",
    )

    return [
        gz_sim,
        spawn_uav,
        gz_bridge,
        lidar_to_world,
        se3_controller,
        super_planner,
        rviz_node,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="forest",
                              description="World name in simulation/gz/worlds (forest, city, maze, pillars, walls, default, or any world-collection map)"),
        DeclareLaunchArgument("headless", default_value="false",
                              description="Run Gazebo server headless with ogre2 rendering"),
        DeclareLaunchArgument("rviz", default_value="true",
                              description="Launch RViz2"),
        DeclareLaunchArgument("spawn_x", default_value="auto"),
        DeclareLaunchArgument("spawn_y", default_value="auto"),
        DeclareLaunchArgument("spawn_z", default_value="0.14"),
        OpaqueFunction(function=_launch_setup),
    ])
