# AirSim / ModularAsiantown

场景已经运行时，在同一个终端加载两个工作空间，然后启动：

```bash
source /opt/ros/jazzy/setup.bash
source /home/zlz/airsim-roswrapper/roswrapper/ros2/install/setup.bash
source /home/zlz/avoid-mpc-ws/install/setup.bash
ros2 launch avoid_mpc mpc_obstacle_avoidance_airsim.launch.py
```

该 launch 启动 `airsim_node`、`bfctrl` 和 `avoid_mpc`，连接本机 AirSim RPC。
wrapper 参数统一放在
`/home/zlz/airsim-roswrapper/roswrapper/ros2/src/airsim_ros2_pkgs/config/airsim_parameters.yaml`。
两个 launch 均默认加载这一份 YAML，包含机名、初始旋转、等待时间、发布频率、
PID 和深度噪声等。`initial_yaw_offset_deg` 保留当前配置的 0°，
`initial_pose_settle_sec` 为 2 秒。需要旋转 150° 时直接修改 YAML，
也可以显式传入 launch 参数：

```bash
ros2 launch avoid_mpc mpc_obstacle_avoidance_airsim.launch.py initial_yaw_offset_deg:=150.0
```

wrapper 设置初始位姿并等待 YAML 指定的时间后，再解锁无人机并启用话题发布定时器。
bfctrl 会以旋转后的朝向建立本地坐标系。MPC 完全使用
AirSim 专用的 `config/mpc_parameters_airsim.yaml` 中的控制、任务和相机参数；launch
只补齐缺失或为空的模型、求解器路径。bfctrl 的起飞高度跟随 MPC YAML 的
`height`。此文件从当前 `mpc_parameters_latest.yaml` 复制，参数值保持一致，
之后可独立调整。修改 AirSim 的 MPC 参数请直接编辑此文件，或指定另一份配置：

```bash
ros2 launch avoid_mpc mpc_obstacle_avoidance_airsim.launch.py mpc_params:=/absolute/path/mpc.yaml
```

如果 wrapper 已经单独启动，增加 `start_airsim_wrapper:=false`，避免重复实例。
`vehicle_name` 默认读取 AirSim YAML（`drone_1`）；`depth_topic` 可覆盖默认的
`/<vehicle_name>/front_center/DepthPlanar`。主 YAML 的 `visualize: true` 同时启动 RViz。
用 `--show-args` 查看模型路径、参数文件等其余选项。

`airsim_params:=/absolute/path/airsim.yaml` 可指定另一份 wrapper YAML。
`config/bfctrl_airsim.yaml` 单独保存 AirSim 场景的 bfctrl 参数，
可由 `bfctrl_params` 指定。`T_b_c` 和视场参数直接使用主 MPC YAML。

数据链路为 `/mavros/local/odom` → bfctrl → `/bfctrl/local_odom` → MPC，
`/mavros/imu/data` 同时进入两个控制器，MPC 深度来自
`/drone_1/front_center/DepthPlanar`。MPC 发布 `/bfctrl/cmd`，bfctrl 发布
`/mavros/setpoint_raw/attitude`，wrapper 将其转换成 AirSim 控制指令。
使用 wrapper 的 MAVROS FLU 接口，不要再启用其 ENU 转换。

首次添加 launch 后在工作空间根目录安装：

```bash
colcon build --packages-select avoid_mpc --symlink-install
```
