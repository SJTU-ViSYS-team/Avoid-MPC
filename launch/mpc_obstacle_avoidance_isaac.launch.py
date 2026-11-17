"""Isaac Arena launch: one MPC/controller pair per simulator environment."""

import os
import shlex
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    share = Path(get_package_share_directory("avoid_mpc"))
    value = lambda name: LaunchConfiguration(name).perform(context)
    num_envs = int(os.environ.get("ISAAC_ARENA_NUM_ENVS") or value("num_envs"))
    if num_envs < 1:
        raise ValueError("num_envs must be positive")
    with open(value("mpc_params"), encoding="utf-8") as stream:
        mpc = yaml.safe_load(stream)["avoid_mpc"]["ros__parameters"]
    with open(share / "config/isaac_depth2cost_camera.yaml", encoding="utf-8") as stream:
        mpc.update(yaml.safe_load(stream)["avoid_mpc"]["ros__parameters"])
    with open(share / "config/bfctrl_config.yaml", encoding="utf-8") as stream:
        ctrl = yaml.safe_load(stream)["bfctrl"]["ros__parameters"]
    # The evaluation bridge publishes an ENU frame with each terrain's XY origin
    # removed. Both controllers must consume that same frame (including height).
    # DiffLab resets on the ground. Let bfctrl finish its automatic ascent
    # before MPC takes over, using the requested flight height for both.
    ctrl.update(use_global_odom=True, auto_takeoff_height=float(value("height")))
    history_encoder = share / "models/depth2cost_history_encoder.onnx"
    current_encoder = share / "models/depth2cost_current_encoder.onnx"
    use_cacheable_encoder = history_encoder.is_file() and current_encoder.is_file()
    mpc.update(
        task=value("task"), height=float(value("height")),
        goal_x=float(value("goal_x")), 
        visualize=False, only_trust_vel=False,
        mpc_so=str(
            share
            / "so/acados_mpc_collision_cost_v1/libavoid_mpc_acados.so"
        ),
        depth_cost_encoder_onnx=str(
            history_encoder
            if use_cacheable_encoder
            else share / "models/depth2cost_encoder.onnx"
        ),
        depth_cost_current_encoder_onnx=(
            str(current_encoder) if use_cacheable_encoder else ""
        ),
        depth_cost_mlp_onnx=str(share / "models/depth2cost_mlp.onnx"),
    )
    if value("speed"):
        mpc["speed"] = float(value("speed"))
    if value("collision_cost_weight"):
        mpc["collision_cost_weight"] = float(value("collision_cost_weight"))
    required_model_paths = [
        "mpc_so",
        "depth_cost_encoder_onnx",
        "depth_cost_mlp_onnx",
    ]
    if mpc["depth_cost_current_encoder_onnx"]:
        required_model_paths.append("depth_cost_current_encoder_onnx")
    for key in required_model_paths:
        if not Path(mpc[key]).is_file():
            raise FileNotFoundError(mpc[key])
    nodes = [Node(
        package="avoid_mpc", executable="isaac_arena_bridge.py",
        prefix=[shlex.quote(value("bridge_python"))],
        name="arena_bridge", output="screen", parameters=[{
            "ws_host": value("ws_host"), "ws_port": int(value("ws_port")),
            "expected_num_envs": num_envs,
            "map_seed": value("seed"),
        }],
        additional_env={
            "no_proxy": ",".join([value("ws_host"), "localhost", "127.0.0.1",
                                   os.environ.get("no_proxy", os.environ.get("NO_PROXY", ""))]),
        },
    )]
    for i in range(num_envs):
        prefix = f"/drone_{i}"
        common = [(f"/bfctrl/{topic}", f"{prefix}/bfctrl/{topic}") for topic in
                  ("cmd", "statue", "takeoff_land", "des", "home", "traj_start_trigger")]
        common += [("/mavros/imu/data", f"{prefix}/imu")]
        nodes += [
            Node(package="betaflight_ctrl", executable="bfctrl_node",
                 name=f"bfctrl_{i}", output="screen", parameters=[ctrl],
                 remappings=common + [
                     ("/odom", f"{prefix}/odom"),
                     ("/takeoff_land", f"{prefix}/bfctrl/takeoff_land"),
                     ("/bfctrl/local_odom", f"{prefix}/bfctrl/local_odom"),
                     ("/mavros/setpoint_raw/attitude", f"{prefix}/mavros/setpoint_raw/attitude"),
                 ]),
            Node(package="avoid_mpc", executable="mpc_obstacle_avoidance_node",
                 name=f"avoid_mpc_{i}", output="screen", parameters=[mpc],
                 remappings=common + [
                     ("/bfctrl/local_odom", f"{prefix}/odom"),
                     ("/depth", f"{prefix}/depth"),
                     ("/global_goal", f"{prefix}/global_goal"),
                     ("/Path", f"{prefix}/mpc_path"),
                     ("/mpc/reference", f"{prefix}/mpc/reference"),
                     ("/avoid_mpc/tau_fit/status", f"{prefix}/tau_fit/status"),
                 ]),
        ]
    return nodes


def generate_launch_description():
    share = get_package_share_directory("avoid_mpc")
    defaults = {
        "seed": os.environ.get("ISAAC_ARENA_SEED", ""),
        "num_envs": "5",
        "ws_host": os.environ.get("ISAAC_ARENA_WS_HOST", "localhost"),
        "ws_port": os.environ.get("ISAAC_ARENA_WS_PORT", "9090"),
        # Keep the controller target beyond the x=30 m evaluation plane so
        # terminal braking cannot settle just before the success boundary.
        "height": "1.2", "goal_x": "31.0", "speed": "",
        "task": "forward",
        "collision_cost_weight": "",
        "mpc_params": os.path.join(share, "config/mpc_parameters_latest.yaml"),
        "bridge_python": "/home/zlz/ros2_venv/bin/python3",
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        OpaqueFunction(function=launch_setup),
    ])
