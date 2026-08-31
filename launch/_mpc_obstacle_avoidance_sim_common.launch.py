from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    output = LaunchConfiguration("output")
    publish_clock = LaunchConfiguration("publish_clock")
    visualize = LaunchConfiguration("visualize")
    mpc_so = LaunchConfiguration("mpc_so")
    depth_cost_cnn_onnx = LaunchConfiguration("depth_cost_cnn_onnx")
    depth_cost_mlp_onnx = LaunchConfiguration("depth_cost_mlp_onnx")
    depth_cost_adjustment_cnn_onnx = LaunchConfiguration(
        "depth_cost_adjustment_cnn_onnx"
    )
    depth_cost_adjustment_mlp_onnx = LaunchConfiguration(
        "depth_cost_adjustment_mlp_onnx"
    )
    depth_cost_temporal_onnx = LaunchConfiguration("depth_cost_temporal_onnx")
    con_dt = LaunchConfiguration("con_dt")
    task = LaunchConfiguration("task")
    tau_fit_enable = LaunchConfiguration("tau_fit_enable")

    avoid_share = FindPackageShare("avoid_mpc")
    mpc_params = PathJoinSubstitution([avoid_share, "config", "mpc_parameters.yaml"])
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
            DeclareLaunchArgument("depth_cost_cnn_onnx"),
            DeclareLaunchArgument("depth_cost_mlp_onnx"),
            DeclareLaunchArgument("depth_cost_adjustment_cnn_onnx"),
            DeclareLaunchArgument("depth_cost_adjustment_mlp_onnx"),
            DeclareLaunchArgument("depth_cost_temporal_onnx", default_value=""),
            DeclareLaunchArgument("con_dt", default_value="0.033"),
            DeclareLaunchArgument("task", default_value="forward"),
            DeclareLaunchArgument("tau_fit_enable", default_value="true"),
            Node(
                package="airsim_ros2_pkgs",
                executable="airsim_node",
                name="airsim_node",
                output=output,
                parameters=[
                    {
                        "is_vulkan": False,
                        "update_airsim_img_response_every_n_sec": 0.066,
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
                        "con_dt": con_dt,
                        "mpc_so": mpc_so,
                        "depth_cost_cnn_onnx": depth_cost_cnn_onnx,
                        "depth_cost_mlp_onnx": depth_cost_mlp_onnx,
                        "depth_cost_adjustment_cnn_onnx": (
                            depth_cost_adjustment_cnn_onnx
                        ),
                        "depth_cost_adjustment_mlp_onnx": (
                            depth_cost_adjustment_mlp_onnx
                        ),
                        "depth_cost_temporal_onnx": depth_cost_temporal_onnx,
                        "task": task,
                        "visualize": visualize,
                        "tau_fit_enable": tau_fit_enable,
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
