import atexit
import math
import os
import tempfile
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _is_truthy(val: str) -> bool:
    return val.strip().lower() in ("1", "true", "yes", "on")


def _parse_max_vel(raw: str) -> float:
    s = raw.strip()
    if not s:
        return 5.0
    try:
        val = float(s)
    except ValueError as exc:
        raise ValueError(f"Invalid max_vel {raw!r}: expected finite float in [0.5, 25.0]") from exc
    if not math.isfinite(val) or not (0.5 <= val <= 25.0):
        raise ValueError(f"Invalid max_vel {val!r}: must be in [0.5, 25.0] m/s")
    return val


def _parse_decay_time(raw: str) -> float:
    s = raw.strip()
    if not s:
        return 2.0
    try:
        val = float(s)
    except ValueError as exc:
        raise ValueError(f"Invalid decay_time {raw!r}: expected finite float > 0") from exc
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f"Invalid decay_time {val!r}: must be > 0 s")
    return val


def _parse_controller(raw: str) -> str:
    val = raw.strip().lower() or "ommpc"
    if val not in ("ommpc", "se3"):
        raise ValueError(f"Invalid controller {raw!r}: expected 'ommpc' or 'se3'")
    return val


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("super_gz_sim")
    bridge_cfg = os.path.join(pkg_share, "config", "bridge.yaml")
    ctrl_cfg = os.path.join(pkg_share, "config", "super_gz_controller.yaml")
    ommpc_cfg = os.path.join(pkg_share, "config", "super_gz_ommpc.yaml")
    planner_cfg = os.path.join(pkg_share, "config", "super_gz_planner.yaml")

    world_name = LaunchConfiguration("world").perform(context)
    headless = LaunchConfiguration("headless").perform(context).lower() == "true"
    use_rviz = LaunchConfiguration("rviz").perform(context).lower() == "true"
    no_follow = _is_truthy(LaunchConfiguration("no_follow").perform(context))
    follow_x = float(LaunchConfiguration("follow_offset_x").perform(context))
    follow_y = float(LaunchConfiguration("follow_offset_y").perform(context))
    follow_z = float(LaunchConfiguration("follow_offset_z").perform(context))
    spawn_x = LaunchConfiguration("spawn_x").perform(context)
    spawn_y = LaunchConfiguration("spawn_y").perform(context)
    spawn_z = LaunchConfiguration("spawn_z").perform(context)
    max_vel = _parse_max_vel(LaunchConfiguration("max_vel").perform(context))
    controller_kind = _parse_controller(LaunchConfiguration("controller").perform(context))
    temporal_decay = _is_truthy(LaunchConfiguration("temporal_decay").perform(context))
    decay_time = _parse_decay_time(LaunchConfiguration("decay_time").perform(context))

    ctrl_params = [ctrl_cfg, {"use_sim_time": True}]
    if max_vel != 5.0 or temporal_decay:
        with open(planner_cfg, encoding="utf-8") as f:
            cfg = yaml.safe_load(f)
        if temporal_decay:
            cfg["rog_map"]["temporal_decay"] = {"enable": True, "decay_time": decay_time}
        cfg["traj_opt"]["boundary"]["max_vel"] = max_vel
        if max_vel > 5.0:
            t = min(1.0, (max_vel - 5.0) / 15.0)
            max_acc = 8.0 + 12.0 * t
            planning_horizon = 10.0 + 20.0 * t
            # Keep sliding map half-width > planning_horizon so A* hits horizon before OUT_OF_MAP.
            map_xy = max(50, int(math.ceil(2.0 * planning_horizon + 20.0)))
            cfg["traj_opt"]["boundary"]["max_acc"] = max_acc
            cfg["traj_opt"]["boundary"]["max_omg"] = 4.0
            cfg["traj_opt"]["boundary"]["max_acc_thr"] = 22.0 + 3.0 * t
            cfg["super_planner"]["safe_corridor_line_max_length"] = 999.0
            cfg["super_planner"]["planning_horizon"] = planning_horizon
            cfg["super_planner"]["receding_dis"] = 5.0 + 10.0 * t
            cfg["rog_map"]["map_size"][0] = map_xy
            cfg["rog_map"]["map_size"][1] = map_xy
            cfg["super_planner"]["corridor_bound_dis"] = 1.0 + 2.0 * t
            cfg["super_planner"]["corridor_line_max_length"] = 1.2 + 1.8 * t
            cfg["super_planner"]["replan_forward_dt"] = 0.1 + 0.1 * t
            cfg["traj_opt"]["exp_traj"]["penna_scale"] = 1.0 + t
            ctrl_params.append({
                "max_tilt_deg": max(45.0, min(64.0, math.degrees(math.atan(max_acc / 9.81)) + 4.0)),
            })
        tmp = tempfile.NamedTemporaryFile(
            mode="w",
            prefix=f"super_gz_planner_{os.getpid()}_",
            suffix=".yaml",
            delete=False,
            encoding="utf-8",
        )
        yaml.safe_dump(cfg, tmp, sort_keys=False)
        tmp.close()
        atexit.register(lambda p=tmp.name: os.unlink(p) if os.path.exists(p) else None)
        planner_cfg = tmp.name

    rviz_cfg = os.path.join(
        pkg_share, "rviz", "super_gz.rviz" if no_follow else "super_gz_follow.rviz"
    )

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

    if controller_kind == "ommpc":
        controller_node = Node(
            package="super_gz_sim",
            executable="ommpc_controller_node",
            parameters=[ommpc_cfg, {"use_sim_time": True}],
            output="screen",
        )
    else:
        controller_node = Node(
            package="super_gz_sim",
            executable="se3_controller_node",
            parameters=ctrl_params,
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

    actions = [
        gz_sim,
        spawn_uav,
        gz_bridge,
        lidar_to_world,
        controller_node,
        super_planner,
        rviz_node,
    ]

    if not headless and not no_follow:
        follow_script = "\n".join([
            "import subprocess, time",
            "t0 = time.time()",
            "while time.time() - t0 < 25.0:",
            "    r = subprocess.run(['gz', 'topic', '-i', '-t', '/gui/track'], capture_output=True, text=True)",
            "    lines = [l.strip() for l in r.stdout.splitlines()]",
            "    idx = next((i for i, l in enumerate(lines) if 'Subscribers' in l), None)",
            "    if idx is not None and any(lines[idx + 1:]):",
            "        break",
            "    time.sleep(0.5)",
            "time.sleep(0.5)",
            f"msg = \"track_mode: FOLLOW, follow_target: {{name: 'super_uav'}}, follow_offset: {{x: {follow_x}, y: {follow_y}, z: {follow_z}}}, follow_pgain: 0.2, track_pgain: 0.25\"",
            "cmd = ['gz', 'topic', '-t', '/gui/track', '-m', 'gz.msgs.CameraTrack', '-p', msg]",
            "subprocess.run(cmd, check=False)",
            "time.sleep(0.5)",
            "subprocess.run(cmd, check=False)",
            f"print('[super_gz_sim] Camera follow enabled for super_uav (offset: {follow_x}, {follow_y}, {follow_z})', flush=True)",
        ])
        follow_camera = ExecuteProcess(
            cmd=["python3", "-c", follow_script],
            output="screen",
        )
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=spawn_uav,
                    on_exit=[follow_camera],
                )
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="forest",
                              description="World name in simulation/gz/worlds (forest, city, maze, pillars, walls, default, or any world-collection map)"),
        DeclareLaunchArgument("headless", default_value="false",
                              description="Run Gazebo server headless with ogre2 rendering"),
        DeclareLaunchArgument("rviz", default_value="true",
                              description="Launch RViz2"),
        DeclareLaunchArgument("no_follow",
                              default_value=os.environ.get("NO_FOLLOW", os.environ.get("SUPER_GZ_NO_FOLLOW", "0")),
                              description="Disable camera follow in Gazebo GUI and RViz2 (or set env NO_FOLLOW=1)"),
        DeclareLaunchArgument("follow_offset_x",
                              default_value=os.environ.get("FOLLOW_OFFSET_X", os.environ.get("SUPER_GZ_FOLLOW_OFFSET_X", "-2.0")),
                              description="Gazebo camera follow X offset in meters"),
        DeclareLaunchArgument("follow_offset_y",
                              default_value=os.environ.get("FOLLOW_OFFSET_Y", os.environ.get("SUPER_GZ_FOLLOW_OFFSET_Y", "-2.0")),
                              description="Gazebo camera follow Y offset in meters"),
        DeclareLaunchArgument("follow_offset_z",
                              default_value=os.environ.get("FOLLOW_OFFSET_Z", os.environ.get("SUPER_GZ_FOLLOW_OFFSET_Z", "2.0")),
                              description="Gazebo camera follow Z offset in meters"),
        DeclareLaunchArgument("spawn_x", default_value="auto"),
        DeclareLaunchArgument("spawn_y", default_value="auto"),
        DeclareLaunchArgument("spawn_z", default_value="0.14"),
        DeclareLaunchArgument(
            "max_vel",
            default_value=os.environ.get("MAX_VEL") or "5.0",
            description="Maximum planner velocity in m/s [0.5, 25.0] (or set env MAX_VEL=<float>)",
        ),
        DeclareLaunchArgument(
            "controller",
            default_value=os.environ.get("CONTROLLER", "ommpc"),
            description="Trajectory tracking controller: ommpc (default) or se3",
        ),
        DeclareLaunchArgument(
            "temporal_decay",
            default_value="false",
            description="Enable ROG-Map t_hit temporal decay for dynamic obstacles",
        ),
        DeclareLaunchArgument(
            "decay_time",
            default_value="2.0",
            description="ROG-Map t_hit expiration time in seconds when temporal_decay is true",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
