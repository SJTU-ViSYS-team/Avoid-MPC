from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    output = LaunchConfiguration("output")
    publish_clock = LaunchConfiguration("publish_clock")
    visualize = LaunchConfiguration("visualize")
    mpc_so = LaunchConfiguration("mpc_so")
    depth_cost_encoder_onnx = LaunchConfiguration("depth_cost_encoder_onnx")
    depth_cost_current_encoder_onnx = LaunchConfiguration(
        "depth_cost_current_encoder_onnx"
    )
    depth_cost_mlp_onnx = LaunchConfiguration("depth_cost_mlp_onnx")
    task = LaunchConfiguration("task")

    avoid_share = FindPackageShare("avoid_mpc")
    default_mpc_params = PathJoinSubstitution(
        [avoid_share, "config", "mpc_parameters.yaml"]
    )
    mpc_params = LaunchConfiguration("mpc_params")
    bfctrl_params = PathJoinSubstitution([avoid_share, "config", "bfctrl_config.yaml"])
    rviz_config = PathJoinSubstitution(
        [avoid_share, "config", "rviz_obstacle_sim.rviz"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("output", default_value="screen"),
            DeclareLaunchArgument("publish_clock", default_value="false"),
            DeclareLaunchArgument("visualize", default_value="false"),
            DeclareLaunchArgument("mpc_so"),
            DeclareLaunchArgument("mpc_params", default_value=default_mpc_params),
            DeclareLaunchArgument("depth_cost_encoder_onnx"),
            DeclareLaunchArgument(
                "depth_cost_current_encoder_onnx", default_value=""
            ),
            DeclareLaunchArgument("depth_cost_mlp_onnx"),
            DeclareLaunchArgument("task", default_value="forward"),
            DeclareLaunchArgument("system_identification", default_value="false"),
            DeclareLaunchArgument("identification_python", default_value="/home/zlz/ros2_venv/bin/python3"),
            DeclareLaunchArgument("identification_params", default_value=PathJoinSubstitution(
                [avoid_share, "config", "system_identification.yaml"])),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution(
                    [avoid_share, "launch", "system_identification.launch.py"])),
                condition=IfCondition(LaunchConfiguration("system_identification")),
                launch_arguments={
                    "mpc_params": mpc_params,
                    "identification_params": LaunchConfiguration("identification_params"),
                    "identification_python": LaunchConfiguration("identification_python"),
                }.items()),
            Node(
                package="airsim_ros2_pkgs",
                executable="airsim_node",
                name="airsim_node",
                output=output,
                parameters=[
                    {
                        "is_vulkan": False,
                        "update_airsim_img_response_every_n_sec": 0.033,
                        "update_airsim_control_every_n_sec": 0.01,
                        "update_lidar_every_n_sec": 0.0,
                        "publish_clock": publish_clock,
                        "host_ip": "127.0.0.1",
                        "angle_rate_kp": 0.02,
                        "angle_rate_ki": 0.01,
                        "angle_rate_kd": 0.00055,
                        "angle_kp": 7.0,
                        "angle_ki": 10.0,
                        "angle_kd": 0.00008,
                        "depth_std_dev": 0.02,
                        "vehicle_name": "drone_1",
                        "max_randow_start_x": 0.5,
                        "max_randow_start_y": 0.5,
                    }
                ],
            ),
            Node(
                package="betaflight_ctrl",
                executable="bfctrl_node",
                name="bfctrl",
                output="screen",
                parameters=[bfctrl_params],
                remappings=[("odom", "/mavros/local/odom")],
            ),
            Node(
                package="avoid_mpc",
                executable="mpc_obstacle_avoidance_node",
                name="avoid_mpc",
                output="screen",
                parameters=[
                    mpc_params,
                    {
                        "mpc_so": mpc_so,
                        "depth_cost_encoder_onnx": depth_cost_encoder_onnx,
                        "depth_cost_current_encoder_onnx": (
                            depth_cost_current_encoder_onnx
                        ),
                        "depth_cost_mlp_onnx": depth_cost_mlp_onnx,
                        "task": task,
                        "visualize": visualize,
                        "system_identification_enable": ParameterValue(
                            LaunchConfiguration("system_identification"), value_type=bool),
                    },
                ],
                remappings=[
                    ("odom", "/bfctrl/local_odom"),
                    ("cmd", "/bfctrl/cmd"),
                    ("/depth", "/drone_1/front_center/DepthPlanar"),
                ],
            ),
            Node(
                condition=IfCondition(visualize),
                package="rviz2",
                executable="rviz2",
                name="rviz",
                output="screen",
                arguments=["-d", rviz_config],
            ),
        ]
    )
