"""Run avoid_mpc + bfctrl against an already running AirSim scene."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    share = Path(get_package_share_directory("avoid_mpc"))
    value = lambda name: LaunchConfiguration(name).perform(context)

    def parameters(path, node):
        with open(path, encoding="utf-8") as stream:
            return yaml.safe_load(stream)[node]["ros__parameters"]

    mpc = parameters(value("mpc_params"), "avoid_mpc")
    mpc["system_identification_enable"] = value("system_identification").lower() == "true"
    ctrl = parameters(share / "config/bfctrl_config.yaml", "bfctrl")
    ctrl.update(parameters(value("bfctrl_params"), "bfctrl"))
    height = float(mpc["height"])
    speed = float(mpc["speed"])
    if height <= 0.0 or speed <= 0.0:
        raise ValueError("height and speed must be positive")
    # Both controllers use bfctrl's takeoff-relative FLU frame.
    ctrl.update(auto_takeoff_height=height, use_sim_time=False)
    # Preserve every configured MPC value. Only fill missing/empty asset paths;
    # an explicit asset-path argument takes precedence when supplied by the user.
    assets = {
        "mpc_so": "so/acados_mpc_collision_cost_v1/libavoid_mpc_acados.so",
        "depth_cost_encoder_onnx": "models/depth2cost_history_encoder.onnx",
        "depth_cost_current_encoder_onnx": "models/depth2cost_current_encoder.onnx",
        "depth_cost_mlp_onnx": "models/depth2cost_mlp.onnx",
    }
    for key, default in assets.items():
        if value(key):
            mpc[key] = value(key)
        elif key != "depth_cost_current_encoder_onnx" and not mpc.get(key):
            mpc[key] = str(share / default)
    # A current encoder is needed only for the default split history encoder.
    if (not mpc.get("depth_cost_current_encoder_onnx") and
            mpc["depth_cost_encoder_onnx"] == str(share / assets["depth_cost_encoder_onnx"])):
        mpc["depth_cost_current_encoder_onnx"] = str(share / assets["depth_cost_current_encoder_onnx"])
    for key in assets:
        if mpc.get(key) and not Path(mpc[key]).is_file():
            raise FileNotFoundError(f"{key}: {mpc[key]}")

    wrapper = parameters(value("airsim_params"), "airsim_node")
    if value("vehicle_name"):
        wrapper["vehicle_name"] = value("vehicle_name")
    if value("initial_yaw_offset_deg"):
        wrapper["initial_yaw_offset_deg"] = float(value("initial_yaw_offset_deg"))
    depth_topic = value("depth_topic") or f"/{wrapper['vehicle_name']}/front_center/DepthPlanar"
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch/system_identification.launch.py")),
            condition=IfCondition(LaunchConfiguration("system_identification")),
            launch_arguments={
                "mpc_params": value("mpc_params"),
                "identification_params": value("identification_params"),
                "identification_python": value("identification_python"),
            }.items()),
        Node(
            condition=IfCondition(LaunchConfiguration("start_airsim_wrapper")),
            package="airsim_ros2_pkgs", executable="airsim_node",
            name="airsim_node", output="screen", parameters=[wrapper],
        ),
        Node(
            package="betaflight_ctrl", executable="bfctrl_node",
            name="bfctrl", output="screen", parameters=[ctrl],
            remappings=[("/odom", "/mavros/local/odom"),
                        ("/takeoff_land", "/bfctrl/takeoff_land")],
        ),
        Node(
            package="avoid_mpc", executable="mpc_obstacle_avoidance_node",
            name="avoid_mpc", output="screen", parameters=[mpc],
            remappings=[("/depth", depth_topic)],
        ),
        Node(
            condition=IfCondition(str(mpc.get("visualize", False)).lower()),
            package="rviz2", executable="rviz2", name="rviz",
            output="screen", arguments=["-d", str(share / "config/rviz_obstacle_sim.rviz")],
        ),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory("avoid_mpc"))
    airsim_share = Path(get_package_share_directory("airsim_ros2_pkgs"))
    defaults = {
        "start_airsim_wrapper": "true",
        "vehicle_name": "",
        "initial_yaw_offset_deg": "130",
        "depth_topic": "",
        "airsim_params": str(airsim_share / "config/airsim_parameters.yaml"),
        "bfctrl_params": str(share / "config/bfctrl_airsim.yaml"),
        "mpc_params": str(share / "config/mpc_parameters_airsim.yaml"),
        "mpc_so": "",
        "depth_cost_encoder_onnx": "",
        "depth_cost_current_encoder_onnx": "",
        "depth_cost_mlp_onnx": "",
        "system_identification": "false",
        "identification_params": str(share / "config/system_identification.yaml"),
        "identification_python": "/home/zlz/ros2_venv/bin/python3",
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default)
          for name, default in defaults.items()],
        OpaqueFunction(function=launch_setup),
    ])
