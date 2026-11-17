# B 样条跟踪与深度避障

包名为 `avoid_mpc`。`mpc_bspline_isaac.launch.py` 一次启动 Arena bridge、
每个环境的 bfctrl、`task=reference` 的 MPC、bsplinefollow 生成器和采样发布节点。
B 样条插值、计时、结束后重复发送末点和评测参考全部在 bsplinefollow 中处理。
MPC 只接收通用的预测时域 P/V/A 参考，继续使用 depth2cost ONNX 和 acados 避障代价。
不需要另外启动 `traj_gen.launch.py`。

B 样条独立使用 `config/mpc_parameters_bspline.yaml`；前进任务继续使用
`mpc_parameters_latest.yaml`。修改 B 样条的 MPC 权重、预测时域、响应参数等，
直接编辑独立文件即可。初始数值沿用此前 B 样条启动时的有效配置，未做额外调参。
`speed`、`height`、`collision_cost_weight` 的 launch 参数留空时读取该文件，
显式传参时覆盖文件；生成器也使用解析后的同一速度和高度。

```bash
cd /home/zlz/avoid-mpc-ws
source /opt/ros/jazzy/setup.bash
source /home/zlz/bf_ctrl/install/setup.bash
colcon build --packages-select bsplinefollow avoid_mpc --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

先在终端 1 启动仿真，等待 `Ready for bridge`：

```bash
bash src/avoid_mpc/tools/start_isaac.sh --num_envs 1 --seed 42 \
  --ws-port 9090 --obstacle-density 0.10
# 批量测试可加 --headless；无障碍跟踪测试使用 --obstacle-density 0
```

终端 2 加载同样的 ROS 和工作空间环境后启动：

```bash
ros2 launch avoid_mpc mpc_bspline_isaac.launch.py num_envs:=1 ws_port:=9090
# 自定义 bsplinefollow 控制点文件（每行 x y z yaw，世界坐标，米/弧度）：
ros2 launch avoid_mpc mpc_bspline_isaac.launch.py \
  point_file:=/absolute/path/points.xy speed:=2.0
```

默认控制点为 `config/bspline_arena_slalom.xy`：沿 x 从 0 到 24 m、y 约 ±1 m、
z=1.2 m 的前进曲线，末端停止，避免越过原生 x=30 m 成功平面而提前终止轨迹测试。
生成器从实测位置接入，默认等待 3 秒再开始轨迹，为 MPC 的启动和深度编码预留时间。
`height` 控制高度门控，修改它时也应修改文件中的 z；文件坐标不会随参数自动缩放。
`speed` 同时设置生成器每轴速度限制和 MPC 感知速度尺度，不是严格的三维速度模长上限。
`max_acceleration` 默认 3 m/s²，`start_delay` 默认 3 秒。
`collision_cost_weight` 在独立文件中默认为 1.5，可显式传参覆盖。
修改权重不保证能消除碰撞，实测结果见文末链接。

每个环境使用独立话题：

| 话题 | 用途 |
| --- | --- |
| `/drone_N/bsplinefollow/trajectory` | MultiDOFJointTrajectory，reliable/transient_local |
| `/drone_N/odom`、`/drone_N/depth` | 同一世界坐标系中的里程计和米制深度 |
| `/drone_N/mpc/reference` | bsplinefollow 持续发送的 N 个 P/V/A 参考点，供 MPC 直接使用 |
| `/drone_N/bfctrl/cmd` | MPC 发给 bfctrl 的加速度命令，轨迹结束后仍由 MPC 控制 |
| `/drone_N/reference_odom`、`/drone_N/reference_path` | 由输入 B 样条采样的评测参考 |
| `/drone_N/tracking_finished` | 轨迹时间结束并保持 3 秒，成功由 Arena 独立判断 |

`num_envs` 必须与仿真一致；Arena 自动提供的 `ISAAC_ARENA_NUM_ENVS` 优先。
已有外部 bsplinefollow 时设置 `generate:=false`，将其 `odom_topic`、
`trajectory_topic` 和 `/bfctrl/statue` 分别连接到上述环境话题。
持续循环可设置 `repeat:=true evaluate:=false`；`evaluate:=false` 只关闭评测话题，采样发布节点仍然运行。

bsplinefollow 的 `mpc_reference_node` 使用独立 MPC 参数文件中的 `mpc_N`、
`mpc_dt`、`con_dt` 和 `decay`，按控制周期发送已经采样好的预测时域。
轨迹结束后，所有 N 个点都保持最后位置，速度、加速度均为零；每个周期继续发送，
不会因 `tracking_finished=true` 而停止，直到下一条轨迹开始或节点退出。
收到未来起始时间的新轨迹时，等待期间仍继续发送上一条轨迹的参考和末点。
MPC 不接收完整 B 样条、不插值、不判断轨迹完成，也不切换 bfctrl 位置模式。
`goal_hold_seconds` 仅控制 Arena 评测结束时刻。Arena 在测试结束后会停止整组 ROS 节点。

通用 MPC 接口为 `task=reference`、`reference_topic=/mpc/reference`（Arena 按环境 remap）。
消息类型是 `trajectory_msgs/MultiDOFJointTrajectory`，`world` 坐标系、1 个 joint，
恰好 N 个点；第 i 个点的 `time_from_start=(i+1)*mpc_dt`，包含位置、速度、加速度。
MPC 仅校验并直接使用这些点，不按消息时间重采样。连续 0.5 秒收不到有效参考时减速，
可用 `reference_timeout` 调整该超时。任何满足这一接口的规划器都可供给 MPC。

单独使用 `ros2 launch bsplinefollow traj_gen.launch.py` 也会同时启动生成器和采样发布节点，
通过 `mpc_N`、`mpc_dt`、`publish_period` 参数匹配 MPC；`reference_topic` 可以自定义。

Arena 使用只读的 `obstacle_tracking` 任务，直接订阅 bsplinefollow 发布的
`reference_odom` 进行评分，不需要发布开关或轨迹形状参数。可以使用完整配置启动：

```bash
# 在工作空间根目录运行，仿真端使用 9090 端口、1 个环境。
bash src/avoid_mpc/tools/run_isaac_arena.sh \
  --config src/avoid_mpc/config/isaac_arena_bspline.yaml \
  --comment bspline_reference_fixed
```

`obstacle_tracking` 的 `task_params` 可以为空；可设置 `reference_topic`、`done_topic`、
误差容限和最大插值间隔。任务不订阅 `reference_path`，评分范围以收到的 reference topic
首末有效时间戳为准，包含终点等待期间外部提供者继续发布的参考。
旧配置中的 `publish_reference`、周期、圈数、幅度、发布频率、路径采样、终点等待等
生成参数已从任务中移除；终点等待仍可用 launch 的 `goal_hold_seconds` 设置，由 bsplinefollow 处理。
可将 `config/isaac_arena_bspline.yaml` 的内容传给 Arena 的 `validate_experiment` 和
`start_experiment`，或在 Arena 配置界面填写对应参数。评测时不要再手动启动 ROS launch。
完成判据要求无碰撞、完整轨迹时长、实际移动至少 1 m、末点误差不超过 0.5 m；
联合成功还要求整段跟踪 RMSE 不超过 0.5 m。避障允许偏离参考，因此两个成功率分开报告。
仿真密度由仿真启动参数决定，launch 不改变密度；reset 回执中的实际场景用于核对。

bsplinefollow 的评测参考按里程计时间戳采样，与其 MPC 参考共用五次插值和末端保持逻辑。
当前 Isaac bridge 使用 ROS 系统时间，生成器、MPC、观测器使用同一时钟。
轨迹 yaw 保留在原始输入中，MPC 仍按其通用的速度方向航向控制器控制 yaw。

2026-10-19 的无障碍、有障碍和权重复测结果见
[完整测试记录](../../../benchmarks/bspline_isaac_20261019/README.md)。
采样与末点保持迁移到 bsplinefollow 后的验证见
[参考流回归测试](../../../benchmarks/bspline_external_reference_20261019/README.md)。
