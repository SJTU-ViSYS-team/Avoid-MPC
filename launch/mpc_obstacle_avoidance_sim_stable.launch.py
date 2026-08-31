from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


DEFAULT_STABLE_MODEL_DIR = "/home/zlz/depth2cost/exps/collision_cost2/run6/"


def generate_launch_description():
    avoid_share = FindPackageShare("avoid_mpc")
    common_launch = PathJoinSubstitution(
        [avoid_share, "launch", "_mpc_obstacle_avoidance_sim_common.launch.py"]
    )
    stable_model_dir = LaunchConfiguration("stable_model_dir")
    stable_cnn = PathJoinSubstitution(
        [stable_model_dir, "depth2cost_cnn.onnx"]
    )
    stable_mlp = PathJoinSubstitution(
        [stable_model_dir, "depth2cost_mlp.onnx"]
    )
    stable_adjustment_cnn = PathJoinSubstitution(
        [stable_model_dir, "depth2cost_adjustment_cnn.onnx"]
    )
    stable_adjustment_mlp = PathJoinSubstitution(
        [stable_model_dir, "depth2cost_adjustment_mlp.onnx"]
    )
    default_mpc_so = PathJoinSubstitution(
        [avoid_share, "so", "mpc_collision_cost_v1.so"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "stable_model_dir", default_value=DEFAULT_STABLE_MODEL_DIR
            ),
            DeclareLaunchArgument("mpc_so", default_value=default_mpc_so),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(common_launch),
                launch_arguments={
                    "mpc_so": LaunchConfiguration("mpc_so"),
                    "depth_cost_cnn_onnx": stable_cnn,
                    "depth_cost_mlp_onnx": stable_mlp,
                    "depth_cost_adjustment_cnn_onnx": stable_adjustment_cnn,
                    "depth_cost_adjustment_mlp_onnx": stable_adjustment_mlp,
                    "depth_cost_temporal_onnx": "",
                }.items(),
            ),
        ]
    )
