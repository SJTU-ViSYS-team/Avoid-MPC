"""B-spline generation, depth-aware MPC and Arena tracking instrumentation."""

import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    share = Path(get_package_share_directory("avoid_mpc"))
    with open(value("mpc_params"), encoding="utf-8") as stream:
        mpc = yaml.safe_load(stream)["avoid_mpc"]["ros__parameters"]
    speed = float(value("speed") or mpc["speed"])
    height = float(value("height") or mpc["height"])
    num_envs = int(os.environ.get("ISAAC_ARENA_NUM_ENVS") or value("num_envs"))
    if num_envs < 1:
        raise ValueError("num_envs must be positive")
    if value("generate").lower() == "true" and not Path(value("point_file")).is_file():
        raise FileNotFoundError(value("point_file"))
    if value("repeat").lower() == "true" and value("evaluate").lower() == "true":
        raise ValueError("repeat mode requires evaluate:=false (no finite Arena mission)")
    with open(Path(get_package_share_directory("bsplinefollow")) / "config/config.yaml",
              encoding="utf-8") as stream:
        generator = yaml.safe_load(stream)["bsplinefollow"]["ros__parameters"]
    generator.update(
        point_file=value("point_file"), max_speed=speed,
        max_acceleration=float(value("max_acceleration")),
        start_height=height, start_delay=float(value("start_delay")),
        random=value("random").lower() == "true",
        repeat=value("repeat").lower() == "true",
    )
    forwarded = ("num_envs", "mpc_params", "seed", "collision_cost_weight",
                 "ws_host", "ws_port", "bridge_python", "system_identification",
                 "identification_params", "identification_python")
    nodes = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch/mpc_obstacle_avoidance_isaac.launch.py")),
        launch_arguments={**{k: value(k) for k in forwarded},
                          "task": "reference", "speed": str(speed), "height": str(height)}.items())]
    for i in range(num_envs):
        prefix = f"/drone_{i}"
        trajectory_topic = f"{prefix}/bsplinefollow/trajectory"
        nodes += [
            Node(package="bsplinefollow", executable="traj_gen_node",
                 name=f"bsplinefollow_{i}", output="screen",
                 condition=IfCondition(LaunchConfiguration("generate")),
                 parameters=[generator, {"odom_topic": f"{prefix}/odom",
                                         "trajectory_topic": trajectory_topic}],
                 remappings=[("/bfctrl/statue", f"{prefix}/bfctrl/statue")]),
            Node(package="bsplinefollow", executable="mpc_reference_node",
                 name=f"bspline_reference_{i}", namespace=f"drone_{i}", output="screen",
                 parameters=[{"goal_hold_seconds": float(value("goal_hold_seconds")),
                              "publish_evaluation": value("evaluate").lower() == "true",
                              "mpc_N": int(mpc["mpc_N"]), "mpc_dt": float(mpc["mpc_dt"]),
                              "publish_period": float(mpc.get("con_dt", 0.033)),
                              "reference_delay": float(mpc.get("decay", 0.002)),
                              "reference_topic": f"{prefix}/mpc/reference",
                              "trajectory_topic": trajectory_topic}]),
        ]
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory("avoid_mpc"))
    defaults = {
        "num_envs": "1", "height": "", "speed": "",
        "max_acceleration": "3.0", "start_delay": "3.0",
        "collision_cost_weight": "",
        "point_file": str(share / "config/bspline_arena_slalom.xy"),
        "random": "false", "repeat": "false", "evaluate": "true", "generate": "true",
        "goal_hold_seconds": "3.0",
        "mpc_params": str(share / "config/mpc_parameters_bspline.yaml"),
        "seed": os.environ.get("ISAAC_ARENA_SEED", ""),
        "ws_host": os.environ.get("ISAAC_ARENA_WS_HOST", "localhost"),
        "ws_port": os.environ.get("ISAAC_ARENA_WS_PORT", "9090"),
        "bridge_python": "/home/zlz/ros2_venv/bin/python3",
        "system_identification": "false",
        "identification_params": str(share / "config/system_identification.yaml"),
        "identification_python": "/home/zlz/ros2_venv/bin/python3",
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        OpaqueFunction(function=launch_setup),
    ])
