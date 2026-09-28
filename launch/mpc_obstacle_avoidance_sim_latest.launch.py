from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    avoid_share = FindPackageShare("avoid_mpc")
    installed_share = Path(get_package_share_directory("avoid_mpc"))
    common_launch = PathJoinSubstitution(
        [avoid_share, "launch", "_mpc_obstacle_avoidance_sim_common.launch.py"]
    )
    latest_encoder = PathJoinSubstitution(
        [avoid_share, "models", "depth2cost_encoder.onnx"]
    )
    cacheable_history = installed_share / "models/depth2cost_history_encoder.onnx"
    cacheable_current = installed_share / "models/depth2cost_current_encoder.onnx"
    use_cacheable = cacheable_history.is_file() and cacheable_current.is_file()
    selected_encoder = str(cacheable_history) if use_cacheable else latest_encoder
    selected_current_encoder = str(cacheable_current) if use_cacheable else ""
    latest_mlp = PathJoinSubstitution(
        [avoid_share, "models", "depth2cost_mlp.onnx"]
    )
    default_mpc_so = PathJoinSubstitution(
        [
            avoid_share,
            "so",
            "acados_mpc_collision_cost_v1",
            "libavoid_mpc_acados.so",
        ]
    )
    latest_mpc_params = PathJoinSubstitution(
        [avoid_share, "config", "mpc_parameters_latest.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("mpc_so", default_value=default_mpc_so),
            DeclareLaunchArgument("mpc_params", default_value=latest_mpc_params),
            DeclareLaunchArgument(
                "depth_cost_encoder_onnx", default_value=selected_encoder
            ),
            DeclareLaunchArgument(
                "depth_cost_current_encoder_onnx",
                default_value=selected_current_encoder,
            ),
            DeclareLaunchArgument("depth_cost_mlp_onnx", default_value=latest_mlp),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(common_launch),
                launch_arguments={
                    "mpc_so": LaunchConfiguration("mpc_so"),
                    "mpc_params": LaunchConfiguration("mpc_params"),
                    "depth_cost_encoder_onnx": LaunchConfiguration(
                        "depth_cost_encoder_onnx"
                    ),
                    "depth_cost_current_encoder_onnx": LaunchConfiguration(
                        "depth_cost_current_encoder_onnx"
                    ),
                    "depth_cost_mlp_onnx": LaunchConfiguration(
                        "depth_cost_mlp_onnx"
                    ),
                }.items(),
            ),
        ]
    )
