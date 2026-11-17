# 使用 Isaac Arena 评测避障

B 样条跟踪与避障可使用一键入口 `mpc_bspline_isaac.launch.py`，
详见 [B 样条 Isaac 使用说明](bspline_isaac.md)。

从跟踪任务切回 `obstacle_avoidance` 时，`task_params` 应为 `{}`。
Arena 界面在任务名称改变时清空上一任务的参数；本包运行入口也会清理历史配置中残留的
`publish_reference` 等跟踪专用参数。旧结果目录不会因此重算，比较不同任务时应使用新 comment。

使用 `/home/zlz/bf_ctrl/src/isaac_arena` 的 `obstacle_avoidance` task。
控制桥接沿用 `drop_planner` 的 `ros2_difflab_bridge`，在本仓库内扩展米制深度图和终态消息。DiffLab 的 `obstacle_avoidance/depth2cost_camera_env.py` 提供与已部署 depth2cost run28 对齐的相机配置；Arena 和原始 ROS 桥接包无需修改。

## 编译

使用 ROS Jazzy 的 Python 3.12 环境；Isaac 仿真使用单独的 Isaac Lab Python 3.11 环境。

```bash
source /opt/ros/jazzy/setup.bash
source /home/zlz/bf_ctrl/install/setup.bash
source /home/zlz/avoid-mpc-ws/install/setup.bash
source /home/zlz/ros2_venv/bin/activate
cd /home/zlz/avoid-mpc-ws
colcon build --packages-select avoid_mpc --symlink-install
colcon test --packages-select avoid_mpc
colcon test-result --verbose
```

ROS Python 环境需要 `rclpy`、`websocket-client`、`rich`、`textual`、`PyYAML`，并能导入 `isaac_arena` 和 `ros2_difflab_bridge`。
MPC 使用本工程随包部署的 acados `.so` bundle 和最新三个 ONNX 模型；
控制节点运行时不再依赖 CasADi。

## 启动仿真

在一个终端运行，等待 `[Arena] Ready for bridge`：

带界面的启动方式默认使用无人机跟随视角：相机位于机后 `3 m`、上方 `1.8 m`，随位置和航向移动。默认跟随环境 0，多环境时可用 `--follow-env` 选择：

```bash
cd /home/zlz/avoid-mpc-ws/src/avoid_mpc
bash tools/start_isaac.sh
# 两个环境，观察环境 1：
bash tools/start_isaac.sh --num_envs 2 --follow-env 1
```

无界面批量评测可继续使用 `--headless`，此时不启用视角跟随：

```bash
cd /home/zlz/avoid-mpc-ws/src/avoid_mpc
export PYTHONPATH="/home/zlz/DiffLab:/home/zlz/DiffLab/extensions/diff.lab:/home/zlz/DiffLab/extensions/diff.lab_assets:/home/zlz/DiffLab/extensions/diff.lab_tasks${PYTHONPATH:+:$PYTHONPATH}"
/home/zlz/miniconda3/envs/env_isaaclab/bin/python tools/isaac_obstacle_sim.py \
  --headless --num_envs 1 --seed 42 --obstacle-density 0.10
```

此入口加载 DiffLab 的 `DiffLab-Quadcopter-CTBR-Obstacle-Avoidance-Depth2Cost-v0`。该配置继承原始避障任务的飞机、控制参数、障碍物分布和目标到达判据，并从地面起飞；初始支撑接触的处理见下文。任务成功平面为 `x=30 m`，ROS MPC 的默认 `goal_x=31 m`，使控制器在穿过成功平面后再制动；地形长度为 `34 m`。每次 Arena 启动桥接器时请求 reset；仿真器为每个 env 重新生成障碍物，更新 USD/PhysX 碰撞体与深度相机的 Warp 网格，再同步重置飞机和目标。每个 env 使用独立的固定区域，不再从预生成的 50 块地图中选图。训练环境的自动 reset 被禁用，终态保持到下一轮；不会把自动开始的下一回合混入同一次评测。该评测配置没有仿真时限或越界终止项。

适配项：输入 CTBR 使用物理单位，增加带重力偏置的 IMU。相机按训练网格原生渲染 `64×48`，水平/垂直半视场正切为 `1.0/0.75`，轴向最大深度 `24 m`，相机相对机体平移为零、标称安装俯仰为 10°。重新导出的 ONNX 直接接收 `64×48`，传输及模型中均没有 resize；保留训练的逆深度变换和 `2×2 MaxPool`。深度以 `32FC1` 米制数据经 zlib 无损压缩传输。原示例的 JPEG 链路不能用于深度避障。

深度传感器挂载到 `Robot/body`，外参直接相对机体 FLU 坐标系应用；ROS 光学坐标轴为右、下、前。Isaac launch 用 `config/isaac_depth2cost_camera.yaml` 同步覆盖 MPC 的 `T_b_c` 和视场参数。不能挂到 USD 自带的 `Robot/camera` 节点再使用同一外参，该节点已有安装旋转，会使深度图侧转。跟随视角只控制观察窗口；深度图仍随真实机体姿态变化。更新后应同时重启仿真和 ROS 控制节点。

相机回归检查需在上述 Isaac Lab 环境中运行（沿用上面的 `PYTHONPATH`）：

```bash
/home/zlz/miniconda3/envs/env_isaaclab/bin/python -u test/check_isaac_depth_camera.py --headless
```

检查实际传感器在水平及带滚转、俯仰、偏航姿态下的光学外参是否匹配 `config/isaac_depth2cost_camera.yaml`，同时核验内参、训练射线网格和相机配置以外的飞机参数。`data/isaac_arena/depth_camera_check/` 保存旧挂载和修复后同场景的原始 `48×64` 深度 `.npy`、同尺寸预览 `.png` 及检查结果 `validation.json`。此项依赖 Isaac Lab/GPU，未纳入 ROS 的 `colcon test`。原生输入的导出和验证见 [相机对齐记录](depth2cost_camera_alignment.md)。

与成功案例相同，底层角速度控制器每个物理步更新：`decimation=1`，保留原避障场景 `sim.dt=0.01 s`，深度更新周期仍为 `0.03 s`。原训练配置 `decimation=3` 会让物理 CTBR 力矩保持过久，联调中在 MPC 接管前便发散。无穷/NaN 状态会停止该环境并保留为 `INCOMPLETE`。

场景从地面静止初始化：机体 root 高于地面 `0.03 m`，不再随机化初始高度、滚转、俯仰和速度，保留 XY 与偏航随机化。bfctrl 自动上升，起飞相对高度跟随 launch 的 `height`（默认 `1.2 m`）；桥接保留实际高度，MPC 接管后跟踪绝对高度 `height`，两者仅相差初始几厘米的地面余量。深度接收持续运行；检测到上升速度超过 `0.1 m/s` 后开始积累关键帧，避免静止等待阶段提前填满初始队列；空中初始化（高度已达到 `0.6 × height`）则直接开始。进入 TASK 时保留已有历史与 KV 缓存，队列不足 10 帧时继续等待预热。

Depth2Cost 变体仅在起点半径 `0.3 m` 内、root 离地不超过 `0.15 m` 且机身保持直立时允许起飞前的地面支撑接触；达到离地高度、偏离起点或倾斜超过约 18° 后锁存启用原接触碰撞判据，后续落地也按碰撞处理。每轮 reset 清除该锁存。原始训练任务仍使用空中初始化和原碰撞判据。目标相对地形起点为 `(30, 0, 0)`；桥接输出只减去各环境地形原点的 XY 偏移。

## 运行评测

另一个终端：

```bash
cd /home/zlz/avoid-mpc-ws/src/avoid_mpc
tools/run_isaac_arena.sh --no-tui --count 5 --envs 1 \
  --comment avoid_mpc_seed42
```

入口加载 `config/isaac_arena_obstacle_avoidance.yaml`，默认 Arena 单轮墙钟超时 `120 s`。省略 `--no-tui` 可打开配置界面。`--envs` 必须与仿真端的 `--num_envs` 一致；不同环境拥有独立的 MPC、控制器及话题。更换机器时设置 `ARENA_WORKSPACE`、`MPC_WORKSPACE`、`ROS_PYTHON_ENV`，并通过 `--save-base` 指定结果目录。

此入口复用 Arena 的 CLI、TUI 和 `TestManager`，在测试线程完成后退出 ROS spin。当前安装的原始 `ArenaSession` 输出汇总后仍保持 spin，需要手动 Ctrl+C；这里已避免该问题。

单独联调 ROS 节点：

```bash
source /home/zlz/bf_ctrl/install/setup.bash
source /home/zlz/avoid-mpc-ws/install/setup.bash
source /home/zlz/ros2_venv/bin/activate
ros2 launch avoid_mpc mpc_obstacle_avoidance_isaac.launch.py num_envs:=1
```

launch 可覆盖 `speed`（留空采用 `mpc_params` 中的值）、`task`、`height`、`goal_x`、`mpc_params`、`ws_host`、`ws_port`。修改高度、目标或相机参数时需同步仿真场景，否则控制目标与评测目标不一致。Arena CLI 不转发 launch 参数，批量评测默认值由该 launch 决定。

批量评测可通过 `ISAAC_ARENA_WS_HOST` 和 `ISAAC_ARENA_WS_PORT` 指定仿真地址；例如 `ISAAC_ARENA_WS_PORT=9091 tools/run_isaac_arena.sh --no-tui --envs 2` 对应仿真端 `--num_envs 2 --ws-port 9091`。

## 输出与判据

结果位于 `data/isaac_arena/<comment>/`：

- `iter_N/terminal.log`：本轮所有 ROS 节点日志。
- `iter_N/param_snapshot.json`：Arena 采集的节点参数。
- `iter_N/bridge_state.jsonl`：重置握手和原始里程计/IMU，用于排查轨迹。
- `iter_N/metrics.json`：本轮及各环境的分类结果、成功率、平均速度和最大速度。
- `iter_N/report_*.md`：本轮 Markdown 报告，包含逐环境结果和速度统计。
- `merged_metrics.json`：所有轮次的结构化汇总。
- `merged_report.md`：最终 Markdown 报告，包含成功率、结果分布、平均/最大速度和逐轮明细。

评测完成后，命令行直接打印 `merged_report.md` 的内容和结果目录，不展开打印
`merged_metrics.json`。

`SUCCESS` 表示所有环境无碰撞穿过 `x=30 m` 平面；`COLLISION` 表示任一环境发生接触碰撞；非有限状态或终点前持续停止记为 `INCOMPLETE`。持续停止指飞机已进入 `BFCTRL_STATUS_CMD`、飞行超过 1 m，随后三轴速度模长连续 3 秒不超过 0.1 m/s。该判据由 Arena 根据 ROS 里程计判断，不依赖 DiffLab 的仿真时限或越界终止项。碰撞优先于结束。Arena 等所有环境进入终态后再等待 2 秒收集消息。终端每轮显示成功率、平均速度和最大速度，最终显示总体环境成功率以及全程平均/最大速度。速度只统计 `/drone_N/bfctrl/statue` 为 `BFCTRL_STATUS_CMD`（COMMAND，值为 4）期间的里程计，并截断进入终态后的样本；多环境中已结束飞机被冻结等待其他环境，其尾段不计入飞行速度。

障碍物数量按 `--obstacle-density × 34 m × 10 m` 四舍五入计算；默认密度为
`0.10 个/m²`，即每个 env 的区域生成 34 个障碍物，`0` 表示无障碍物。

地图由 `(基础种子, 1-based 测试轮次, env_id, 地形配置)` 确定，使用独立的 NumPy RNG。
相同种子与配置下，第 N 轮的 env i 始终得到相同地图，与先前的飞行时长、随机数消耗、
reset 调用顺序无关；不同轮次和 env 分别生成新地图（密度为 0 时仅有地面）。
基础种子可在 Arena TUI 的 `Seed (all iterations)` 填写（如 `42`），也可使用
`run_isaac_arena.sh --seed 42` 或 YAML `seed: 42`，配置会保存并随每轮 reset 传给仿真器。
留空时使用仿真启动参数 `--seed`（默认 `42`）。高级配置 `seeds` 可指定每轮不同种子，
与共享的 `seed` 二选一。基础种子控制地图生成；每轮还会派生一个独立种子重置飞机初态。

桥接器从 `iter_N/iteration.json` 读取实际轮次 N 并随 reset 发送。使用新的 `--comment`
结果目录从第 1 轮开始，即可在同一个仿真进程中重新评测相同地图序列；向已有目录追加时，
继续使用该目录的轮次编号。没有 Arena 编号的手动 reset 从 `--start-iteration`（默认 1）
开始计数；显式发送 `seed` 而不发送 `iteration` 会将地图序列重置到第 1 轮。
每轮 `bridge_state.jsonl` 的 reset 记录包含 `iteration`、`seed`、
`map_generation: fresh_per_reset_v1`，以及各 env 的 `map_seed` 和 `geometry_sha256`。
哈希在飞机局部坐标系计算，便于直接比较不同算法的地图。

更新代码后需要重启仿真器；ROS bridge/launch 通过 symlink-install 使用更新后的源文件。
比较算法时需保持模型、速度、相机配置、障碍物密度、种子和轮次一致。
仿真不自动退出，评测结束后可用 Ctrl+C 关闭。

实测回归（5 个 env，检查碰撞体与相机射线一致、跨轮新图、重播地图/初态/深度）：

```bash
PYTHONPATH=/home/zlz/DiffLab:/home/zlz/DiffLab/extensions/diff.lab:/home/zlz/DiffLab/extensions/diff.lab_assets:/home/zlz/DiffLab/extensions/diff.lab_tasks \
  /home/zlz/miniconda3/envs/env_isaaclab/bin/python -u test/check_isaac_fresh_maps.py --headless
```
