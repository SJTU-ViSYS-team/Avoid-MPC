"""Standalone trajectory identification for an existing MPC/controller pair."""

import shlex
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    with open(value("identification_params"), encoding="utf-8") as stream:
        params = yaml.safe_load(stream)["system_identification"]["ros__parameters"]
    with open(value("mpc_params"), encoding="utf-8") as stream:
        mpc = yaml.safe_load(stream)["avoid_mpc"]["ros__parameters"]
    params["initial_tau"] = [float(mpc[f"tau_a_{axis}"]) for axis in "xyz"]
    for target, source in (("initial_drag", "system_identification_initial_drag"),
                           ("world_frame", "system_identification_world_frame"),
                           ("tau_min", "system_identification_tau_min"),
                           ("tau_max", "system_identification_tau_max"),
                           ("drag_max", "system_identification_drag_max"),
                           ("max_position_rmse", "system_identification_max_position_rmse"),
                           ("max_velocity_rmse", "system_identification_max_velocity_rmse")):
        if source in mpc:
            params[target] = mpc[source]
    for name in ("command_topic", "odom_topic", "status_topic", "world_frame"):
        if value(name):
            params[name] = value(name)
    return [Node(package="avoid_mpc", executable="system_identification_node.py",
                 name="system_identification", namespace=value("namespace"), output="screen",
                 prefix=[shlex.quote(value("identification_python"))], parameters=[params],
                 remappings=[("~/parameters", value("parameters_topic"))])]


def generate_launch_description():
    share = Path(get_package_share_directory("avoid_mpc"))
    defaults = {
        "identification_params": str(share / "config/system_identification.yaml"),
        "mpc_params": str(share / "config/mpc_parameters.yaml"),
        "identification_python": "/home/zlz/ros2_venv/bin/python3",
        "namespace": "", "parameters_topic": "/system_identification/parameters",
        "command_topic": "", "odom_topic": "", "status_topic": "", "world_frame": "",
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()],
        OpaqueFunction(function=launch_setup),
    ])
