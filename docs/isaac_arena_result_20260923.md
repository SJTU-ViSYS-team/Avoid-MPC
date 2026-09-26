# Isaac Arena 避障评测记录（2026-09-23）

> 2026-09-24 更正：本次运行的深度相机错误地挂载到 USD 自带旋转的 `Robot/camera` 节点，实际外参与 MPC 的 `T_b_c` 不一致。下面保留原始运行记录，但这五轮结果不能作为有效避障基线。已改为挂载 `Robot/body`，后续评测需使用修复后的入口重新运行。

已在 `feat/isaac-arena-obstacle-evaluation` 分支完成接入和实际评测。
使用工作区现有的最新 MPC 参数及 ONNX 模型，未调参以改变评测结果；原有未提交改动保留。

历史运行记录：**5 轮均为 `COLLISION`，没有成功轮次。**
由于上述相机外参错误，这些结果不能用于判断当前 MPC 的避障能力。

| 项目 | 配置 |
| --- | --- |
| Arena task | `obstacle_avoidance` |
| 仿真场景 | `DiffLab-Quadcopter-CTBR-Obstacle-Avoidance-v0` |
| 场景种子 | `42`，重新启动仿真后连续运行 5 轮 |
| 环境数 | `1` |
| MPC 目标速度 | `8 m/s` |
| 目标 / 飞行高度 | 前方 `8 m` / `1.2 m` |
| 物理步 / 底层控制更新 | `0.01 s` / 每物理步 |
| 相机 | `640×480`，最大深度 `24 m`，米制无损传输 |
| Arena 墙钟超时 | `120 s` |

五轮均收到原生接触碰撞判据，碰撞前后保存的里程计、姿态、速度和 IMU 加速度均为有限值；所有轮次进入 MPC 求解阶段，未发现模型初始化失败或桥接协议错误。终态位置的局部 X 约在 `1.20–1.42 m`，尚未到达目标。这里不对失败原因做进一步归因，也未修改模型或权重进行避障优化。

正式结果目录：[`data/isaac_arena/avoid_mpc_seed42_20260923/`](../data/isaac_arena/avoid_mpc_seed42_20260923/)。

- [`merged_metrics.json`](../data/isaac_arena/avoid_mpc_seed42_20260923/merged_metrics.json)：原生 Arena 汇总，包含全部五轮分类。
- 每轮 `metrics.json`、`param_snapshot.json`、`terminal.log`、`bridge_state.jsonl`：分类、参数、节点日志和状态轨迹。
- [`simulator.log`](../data/isaac_arena/avoid_mpc_seed42_20260923/simulator.log)：碰撞判据及仿真终态位置。
- [`manifest.json`](../data/isaac_arena/avoid_mpc_seed42_20260923/manifest.json)：仓库版本、工作区状态、模型/求解器/配置/接入代码 SHA-256。
- [`validation.json`](../data/isaac_arena/avoid_mpc_seed42_20260923/validation.json)：各轮数据完整性核验摘要。

额外验证：双环境实际联调完成，两套 MPC 独立运行，Arena 同时记录环境 0 和 1 的 `COLLISION`；未出现非有限状态。编译、现有 C++ 测试及新增 5 个桥接契约测试通过，`colcon test-result` 汇总为 `20 tests, 0 errors, 0 failures`（其中 Python 测试组由一个 ament 测试入口汇总）。

复现命令和仿真适配说明见 [运行说明](isaac_arena.md)。本次启动的仿真及 ROS 评测进程已关闭。详细运行产物未加入 Git，避免提交日志和轨迹数据。
