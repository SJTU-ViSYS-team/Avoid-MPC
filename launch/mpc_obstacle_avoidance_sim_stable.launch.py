from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


DEFAULT_STABLE_MODEL_DIR = "/home/zlz/depth2cost/exps/vit_waypoint_attention/run24/"


def generate_launch_description():
    avoid_share = FindPackageShare("avoid_mpc")
    common_launch = PathJoinSubstitution(
        [avoid_share, "launch", "_mpc_obstacle_avoidance_sim_common.launch.py"]
    )
    stable_model_dir = LaunchConfiguration("stable_model_dir")
    stable_encoder = PathJoinSubstitution(
        [stable_model_dir, "depth2cost_encoder.onnx"]
    )
    stable_mlp = PathJoinSubstitution(
        [stable_model_dir, "depth2cost_mlp.onnx"]
    )
    stable_adjustment_mlp = PathJoinSubstitution(
        [stable_model_dir, "depth2cost_adjustment_mlp.onnx"]
    )
    default_mpc_so = PathJoinSubstitution(
        [
            avoid_share,
            "so",
            "acados_mpc_collision_cost_v1",
            "libavoid_mpc_acados.so",
        ]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "stable_model_dir", default_value=DEFAULT_STABLE_MODEL_DIR
            ),
            DeclareLaunchArgument("mpc_so", default_value=default_mpc_so),
            DeclareLaunchArgument(
                "depth_cost_encoder_onnx", default_value=stable_encoder
            ),
            DeclareLaunchArgument("depth_cost_mlp_onnx", default_value=stable_mlp),
            DeclareLaunchArgument(
                "depth_cost_adjustment_mlp_onnx",
                default_value=stable_adjustment_mlp,
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(common_launch),
                launch_arguments={
                    "mpc_so": LaunchConfiguration("mpc_so"),
                    "depth_cost_encoder_onnx": LaunchConfiguration(
                        "depth_cost_encoder_onnx"
                    ),
                    "depth_cost_mlp_onnx": LaunchConfiguration("depth_cost_mlp_onnx"),
                    "depth_cost_adjustment_mlp_onnx": LaunchConfiguration("depth_cost_adjustment_mlp_onnx"),
                }.items(),
            ),
        ]
    )
