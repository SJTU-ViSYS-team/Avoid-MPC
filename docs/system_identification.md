# 在线轨迹系统辨识

独立 ROS 2 节点 `system_identification_node.py` 订阅实际发布的加速度指令、里程计和
bfctrl 状态，通过 CasADi 计算轨迹残差及其参数雅可比，再用 SciPy 有界最小二乘
（soft-L1 鲁棒损失）更新三轴 tau 与线性阻力系数。

**仅在收到新鲜的 `BFCTRL_STATUS_CMD` 时采集和辨识**。退出 CMD、状态超时
（默认 0.5 s）或 ROS 时间回退会清空窗口，取消后台拟合并丢弃未发布结果。
重新进入 CMD 后重新积累完整窗口。MPC 也只在 CMD 下接收和应用参数。

## 动力学与数据对齐

辨识和 acados 生成器共同调用 `tools/mpc_dynamics.py`，采用四个 RK4 子步：

```text
x = [p, v, a]
dp/dt = v
dv/dt = a - diag(drag) v
da/dt = diag(tau) (u - [0, 0, 9.81] - a)
```

`u` 为世界坐标系实际发送的加速度指令，Z 轴含重力。`a` 为扣除重力、尚未扣除阻力的
执行器响应，净加速度为 `a - diag(drag) v`。tau 是响应速率（`1/s`），对应时间常数
为 `1/tau`；drag 同为 `1/s`。六个参数均定义于固定 ENU 世界坐标轴。
本模型扩展原 MPC 的线性阻力项，不辨识机体系二次阻力；实际存在二次阻力时，辨识值
为当前速度范围内的等效线性系数。

每次 MPC 求解将 tau、drag 对角矩阵通过 Horizon yaw 旋转到求解坐标系，保留各向异性
产生的交叉项。实测和参考净加速度先转换为模型状态，预测输出再转换回净加速度。
辨识只比较整段预测和实测的位置、速度；窗口初始 `a` 作为三个附加变量一起优化，
避免将速度微分或 IMU 净加速度直接当作执行器状态。

指令采用 Header 时间加 `command_delay`，在每次指令变化处精确切分积分区间。
只有真实里程计时刻参与残差；指令边界插值仅用于对齐和显示。指令断流、里程计间断
或数据过期时不拟合。每轴须满足指令变化量、速度 RMS、消除初始加速度影响后的
雅可比敏感度要求，且求解收敛、轨迹 RMSE 合格，才标记为有效轴。悬停或缺少激励时
保留原参数。MPC 在 CMD 模式直接接收辨识节点发布的完整参数向量，
不再复核有效轴、时间、坐标系、范围或 RMSE，保留低通与变化率限制。

MPC 内置的旧 tau 辨识器已彻底移除。启用独立辨识后停用输出端额外的
`rotor_drag_coefficients` / `rotor_drag_quadratic_coefficients` 补偿，阻力由 MPC
预测模型处理，使优化输入与实际发布指令一致。未启用独立辨识时，MPC 使用配置的固定参数。

## 编译和启动

Python 必须同时提供 ROS、CasADi、NumPy、SciPy。本机可用以下命令：

```bash
/home/zlz/ros2_venv/bin/python3 -m pip install -r tools/requirements-system-identification.txt
source /opt/ros/jazzy/setup.bash
source /home/zlz/avoid-mpc-ws/install/setup.bash

# 新模型有运行时阻力和旋转参数，需重新生成一次 solver bundle。
/home/zlz/miniconda3/envs/depth2cost/bin/python tools/mpc_obstacle_acados.py \
  --yaml config/mpc_parameters_latest.yaml
cd /home/zlz/avoid-mpc-ws
colcon build --packages-select avoid_mpc --cmake-args \
  -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DAVOID_MPC_IDENTIFICATION_PYTHON=/home/zlz/ros2_venv/bin/python3
source install/setup.bash

ros2 launch avoid_mpc mpc_obstacle_avoidance_isaac.launch.py \
  num_envs:=1 system_identification:=true
```

`mpc_bspline_isaac.launch.py`、`mpc_obstacle_avoidance_sim_latest.launch.py` 和
`mpc_obstacle_avoidance_airsim.launch.py` 也支持 `system_identification:=true`，默认关闭。
可通过 `identification_python`、`identification_params` 指定解释器和配置。
Isaac 每架无人机具有独立节点、输入和结果话题。

已有 MPC 可设置 `system_identification_enable: true` 后重启，然后单独启动辨识：

```bash
ros2 launch avoid_mpc system_identification.launch.py \
  mpc_params:=/absolute/path/to/mpc.yaml
```

独立节点不会修改运行中 MPC 的启用开关。旧 solver bundle 在功能关闭时仍可运行；
启用时缺少 `avoid_mpc_acados_set_dynamics` 会明确报错。部署需复制新生成的整个
`so/acados_mpc_collision_cost_v1` 目录。

## 配置与话题

配置在 `config/system_identification.yaml`。默认使用最近 0.5 s 的轨迹，每 0.5 s 拟合。
窗口按时间选取，不再要求固定 120 段；积分段数随实际指令与观测时刻变化。所有 Header
必须使用同一 ROS 时钟；仿真中各节点的 `use_sim_time` 设置应一致。输入不自动转换
frame_id；不同世界坐标系请先转换。`odom_velocity_frame: world` 匹配当前 bfctrl/Isaac，
其他遵循子坐标系 twist 约定的来源应设置为 `body`。

| 用途 | 默认话题 | 类型 |
|---|---|---|
| 实际指令 | `/bfctrl/cmd` | `quadrotor_msgs/Command` |
| 实际轨迹 | `/bfctrl/local_odom` | `nav_msgs/Odometry` |
| 模式门控 | `/bfctrl/statue` | `quadrotor_msgs/BfctrlStatue` |
| 辨识结果 | `/system_identification/parameters` | `avoid_mpc/DynamicsParameters` |
| 预测 / 实际路径 | `/system_identification/{predicted_path,actual_path}` | `nav_msgs/Path` |
| 诊断 | `/system_identification/status` | `diagnostic_msgs/DiagnosticArray` |

结果包含最新测量时间、世界 frame_id、tau[3]、drag[3]、valid_axes[3] 和位置/速度 RMSE。
结果不使用 transient-local，避免新加入的 MPC 接收旧实验参数。Isaac 话题增加
`/drone_i` 前缀，实际轨迹来自 `/drone_i/odom`。

MPC YAML 参数均带 `system_identification_` 前缀：`enable`、`topic`、`world_frame`、
`initial_drag`、`tau_min`（默认 0.1）、`tau_max`（默认 100）、`drag_max`、
`apply_time_constant`（2 s）、`max_tau_rate`（2 /s²）、`max_drag_rate`（0.2 /s²）、
`max_position_rmse`（0.5 m）、`max_velocity_rmse`（0.5 m/s）。初始 tau 使用原
`tau_a_x/y/z`。启动文件将初值和辨识设置传给独立节点；范围和 RMSE 限制仅由辨识节点使用，
MPC 不检查这些辨识限制。辨识初值须位于配置的优化范围内，不自动裁剪。
独立 launch 还支持 `command_topic`、`odom_topic`、`status_topic`、`parameters_topic`。

## 验证

```bash
colcon test --packages-select avoid_mpc --event-handlers console_direct+
colcon test-result --verbose
```

测试使用独立矩阵指数仿真验证参数恢复，覆盖无激励、断流、延迟对齐、控制模式门控、
超时、时间回退、结果取消，以及生成的 MPC 在旋转坐标系下使用新参数的预测。
真实飞行的延迟、激励和误差阈值仍需通过飞行数据确认。

本次验证：编译、独立 launch 启动、新增辨识/门控/话题收发/坐标旋转测试通过。
全包回归发现三组既有问题：`test_isaac_arena_bridge` 缺少 `isaac_arena` 环境依赖，
`test_velocity_yaw_controller` 与现有控制实现不一致，`test_acados_mpc_adapter` 中
原有整段位移测试失败（现有 `GetPredictedPositionDelta()` 取 x_1 而非 x_N）。
本改动未修改这些原有行为。
