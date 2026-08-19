from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    avoid_share = FindPackageShare("avoid_mpc")
    common_launch = PathJoinSubstitution(
        [avoid_share, "launch", "_mpc_obstacle_avoidance_sim_common.launch.py"]
    )
    latest_cnn = PathJoinSubstitution(
        [avoid_share, "models", "local_sdf_direction", "depth2sdf_cnn.onnx"]
    )
    latest_mlp = PathJoinSubstitution(
        [avoid_share, "models", "local_sdf_direction", "depth2sdf_mlp.onnx"]
    )
    latest_adjustment_mlp = PathJoinSubstitution(
        [
            avoid_share,
            "models",
            "local_sdf_direction",
            "depth2sdf_adjustment_mlp.onnx",
        ]
    )
    default_mpc_so = PathJoinSubstitution(
        [avoid_share, "so", "mpc_obstacle_v2.so"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("mpc_so", default_value=default_mpc_so),
            DeclareLaunchArgument("depth_cost_cnn_onnx", default_value=latest_cnn),
            DeclareLaunchArgument("depth_cost_mlp_onnx", default_value=latest_mlp),
            DeclareLaunchArgument(
                "depth_cost_adjustment_mlp_onnx",
                default_value=latest_adjustment_mlp,
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(common_launch),
                launch_arguments={
                    "mpc_so": LaunchConfiguration("mpc_so"),
                    "depth_cost_cnn_onnx": LaunchConfiguration(
                        "depth_cost_cnn_onnx"
                    ),
                    "depth_cost_mlp_onnx": LaunchConfiguration(
                        "depth_cost_mlp_onnx"
                    ),
                    "depth_cost_adjustment_mlp_onnx": LaunchConfiguration(
                        "depth_cost_adjustment_mlp_onnx"
                    ),
                }.items(),
            ),
        ]
    )
