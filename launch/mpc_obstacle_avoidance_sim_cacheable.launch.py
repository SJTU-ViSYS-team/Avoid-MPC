from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    avoid_share = FindPackageShare("avoid_mpc")
    model = lambda filename: PathJoinSubstitution(
        [avoid_share, "models", filename]
    )
    common_launch = PathJoinSubstitution(
        [avoid_share, "launch", "_mpc_obstacle_avoidance_sim_common.launch.py"]
    )
    default_mpc_so = PathJoinSubstitution(
        [avoid_share, "so", "acados_mpc_collision_cost_v1", "libavoid_mpc_acados.so"]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("mpc_so", default_value=default_mpc_so),
            DeclareLaunchArgument(
                "mpc_params", default_value=PathJoinSubstitution(
                    [avoid_share, "config", "mpc_parameters_latest.yaml"]
                ),
            ),
            DeclareLaunchArgument(
                "depth_cost_encoder_onnx",
                default_value=model("depth2cost_history_encoder.onnx"),
            ),
            DeclareLaunchArgument(
                "depth_cost_current_encoder_onnx",
                default_value=model("depth2cost_current_encoder.onnx"),
            ),
            DeclareLaunchArgument(
                "depth_cost_mlp_onnx",
                default_value=model("depth2cost_mlp.onnx"),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(common_launch),
                launch_arguments={
                    name: LaunchConfiguration(name)
                    for name in (
                        "mpc_so",
                        "mpc_params",
                        "depth_cost_encoder_onnx",
                        "depth_cost_current_encoder_onnx",
                        "depth_cost_mlp_onnx",
                    )
                }.items(),
            ),
        ]
    )
