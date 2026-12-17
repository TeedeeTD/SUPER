import atexit
import math
import os
import re
import shutil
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
    val = 5.0 if not s else float(s)
    if not math.isfinite(val) or not (0.5 <= val <= 25.0):
        raise ValueError(f"Invalid max_vel {val!r}: must be in [0.5, 25.0] m/s")
    return val


def _resolve_world_file(world_sdf: str, super_gz_dir: str) -> str:
    if os.path.isabs(world_sdf) and os.path.exists(world_sdf):
        return world_sdf
    candidate = os.path.join(super_gz_dir, "worlds", world_sdf)
    if os.path.exists(candidate):
        return candidate
    for p in os.environ.get("GZ_SIM_RESOURCE_PATH", "").split(":"):
        c = os.path.join(p, world_sdf)
        if p and os.path.exists(c):
            return c
    return world_sdf


def _extract_sdf_world_name(sdf_path: str, fallback: str) -> str:
    if os.path.exists(sdf_path):
        with open(sdf_path, encoding="utf-8", errors="ignore") as f:
            head = f.read(4096)
        m = re.search(r"<world\s+name=['\"]([^'\"]+)['\"]", head)
        if m:
            return m.group(1)
    return fallback


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("super_gz_sim")
    bridge_cfg = os.path.join(pkg_share, "config", "bridge_px4.yaml")
    ommpc_cfg = os.path.join(pkg_share, "config", "super_px4_ommpc.yaml")
    planner_cfg = os.path.join(pkg_share, "config", "super_gz_planner.yaml")

    world_name = LaunchConfiguration("world").perform(context)
    headless = _is_truthy(LaunchConfiguration("headless").perform(context))
    use_rviz = _is_truthy(LaunchConfiguration("rviz").perform(context))
    no_follow = _is_truthy(LaunchConfiguration("no_follow").perform(context))
    follow_x = float(LaunchConfiguration("follow_offset_x").perform(context))
    follow_y = float(LaunchConfiguration("follow_offset_y").perform(context))
    follow_z = float(LaunchConfiguration("follow_offset_z").perform(context))
    spawn_x = LaunchConfiguration("spawn_x").perform(context)
    spawn_y = LaunchConfiguration("spawn_y").perform(context)
    spawn_z = LaunchConfiguration("spawn_z").perform(context)
    max_vel = _parse_max_vel(LaunchConfiguration("max_vel").perform(context))
    px4_dir = LaunchConfiguration("px4_dir").perform(context)
    launch_px4 = _is_truthy(LaunchConfiguration("launch_px4").perform(context))
    launch_mavros = _is_truthy(LaunchConfiguration("launch_mavros").perform(context))
    fcu_url = LaunchConfiguration("fcu_url").perform(context)

    if max_vel != 5.0:
        with open(planner_cfg, encoding="utf-8") as f:
            cfg = yaml.safe_load(f)
        cfg["traj_opt"]["boundary"]["max_vel"] = max_vel
        if max_vel > 5.0:
            t = min(1.0, (max_vel - 5.0) / 15.0)
            max_acc = 8.0 + 12.0 * t
            planning_horizon = 10.0 + 20.0 * t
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
        tmp = tempfile.NamedTemporaryFile(
            mode="w",
            prefix=f"super_px4_planner_{os.getpid()}_",
            suffix=".yaml",
            delete=False,
            encoding="utf-8",
        )
        yaml.safe_dump(cfg, tmp, sort_keys=False)
        tmp.close()
        atexit.register(lambda p=tmp.name: os.unlink(p) if os.path.exists(p) else None)
        planner_cfg = tmp.name

    srv_cfg_env = os.environ.get("GZ_SIM_SERVER_CONFIG_PATH", "")
    super_gz_dir = os.path.dirname(srv_cfg_env) if srv_cfg_env else ""
    world_sdf = world_name if world_name.endswith(".sdf") else f"{world_name}.sdf"
    world_key = os.path.splitext(os.path.basename(world_sdf))[0]
    world_path = _resolve_world_file(world_sdf, super_gz_dir)
    sdf_world_name = _extract_sdf_world_name(world_path, world_key)

    if spawn_x == "auto" or spawn_y == "auto":
        default_xy = [0.0, 0.0]
        spawns_yaml = os.path.join(super_gz_dir, "worlds", "world_spawns.yaml") if super_gz_dir else ""
        if spawns_yaml and os.path.exists(spawns_yaml):
            with open(spawns_yaml, encoding="utf-8") as f:
                spawns_data = yaml.safe_load(f) or {}
            default_xy = spawns_data.get(world_key, [0.0, 0.0])
        if spawn_x == "auto":
            spawn_x = str(default_xy[0])
        if spawn_y == "auto":
            spawn_y = str(default_xy[1])

    px4_server_cfg = os.path.join(px4_dir, "Tools", "simulation", "gz", "server.config")
    gz_env = {}
    if os.path.exists(px4_server_cfg):
        gz_env["GZ_SIM_SERVER_CONFIG_PATH"] = px4_server_cfg
    px4_gz_plugins = os.path.join(
        px4_dir, "build", "px4_sitl_default", "build_gz-sim", "src", "modules", "simulation", "gz_plugins"
    )
    if os.path.isdir(px4_gz_plugins):
        prev_plug = os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")
        gz_env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = f"{px4_gz_plugins}:{prev_plug}" if prev_plug else px4_gz_plugins

    gz_args = ["-r", world_path]
    if headless:
        gz_args = ["-s", "-r", "--headless-rendering", world_path]

    gz_sim = ExecuteProcess(
        cmd=["gz", "sim", *gz_args],
        additional_env=gz_env,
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

    controller_node = Node(
        package="super_gz_sim",
        executable="ommpc_controller_node",
        parameters=[ommpc_cfg, {"use_sim_time": True}],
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

    rviz_cfg = os.path.join(
        pkg_share, "rviz", "super_gz.rviz" if no_follow else "super_gz_follow.rviz"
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

    if launch_px4:
        px4_workdir = tempfile.mkdtemp(prefix=f"px4_super_sitl_{os.getpid()}_")
        atexit.register(lambda d=px4_workdir: shutil.rmtree(d, ignore_errors=True))
        px4_bin = os.path.join(px4_dir, "build", "px4_sitl_default", "bin", "px4")
        px4_etc = os.path.join(px4_dir, "build", "px4_sitl_default", "etc")
        px4_proc = ExecuteProcess(
            cmd=[px4_bin, "-d", px4_etc, "-w", px4_workdir],
            additional_env={
                "PX4_GZ_STANDALONE": "1",
                "PX4_GZ_MODEL_NAME": "super_uav",
                "PX4_GZ_WORLD": sdf_world_name,
                "PX4_SIM_MODEL": "gz_x500",
                "PX4_SYS_AUTOSTART": "4001",
                "PX4_HOME_LAT": "47.397971057728974",
                "PX4_HOME_LON": "8.546163739800146",
                "PX4_HOME_ALT": "488.0",
            },
            output="screen",
        )
        actions.append(
            RegisterEventHandler(
                OnProcessExit(target_action=spawn_uav, on_exit=[px4_proc])
            )
        )

    if launch_mavros:
        mavros_proc = ExecuteProcess(
            cmd=["ros2", "launch", "mavros", "px4.launch", f"fcu_url:={fcu_url}"],
            output="screen",
        )
        actions.append(mavros_proc)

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
        ])
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=spawn_uav,
                    on_exit=[ExecuteProcess(cmd=["python3", "-c", follow_script], output="screen")],
                )
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="default"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("no_follow", default_value=os.environ.get("NO_FOLLOW", "0")),
        DeclareLaunchArgument("follow_offset_x", default_value=os.environ.get("FOLLOW_OFFSET_X", "-2.5")),
        DeclareLaunchArgument("follow_offset_y", default_value=os.environ.get("FOLLOW_OFFSET_Y", "-2.5")),
        DeclareLaunchArgument("follow_offset_z", default_value=os.environ.get("FOLLOW_OFFSET_Z", "1.8")),
        DeclareLaunchArgument("spawn_x", default_value="auto"),
        DeclareLaunchArgument("spawn_y", default_value="auto"),
        DeclareLaunchArgument("spawn_z", default_value="0.25"),
        DeclareLaunchArgument("max_vel", default_value=os.environ.get("MAX_VEL", "5.0")),
        DeclareLaunchArgument(
            "px4_dir",
            default_value=os.environ.get("PX4_DIR", "/home/teedee/4_TEST_UAV_SIM_CONTROL/src_code_PX4/PX4"),
        ),
        DeclareLaunchArgument("launch_px4", default_value="true"),
        DeclareLaunchArgument("launch_mavros", default_value="true"),
        DeclareLaunchArgument("fcu_url", default_value="udp://:14540@127.0.0.1:14580"),
        OpaqueFunction(function=_launch_setup),
    ])
