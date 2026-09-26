# depth2cost run28 原生 64×48 输入（2026-09-24）

已将 `/home/zlz/depth2cost/exps/vit_waypoint_attention/run28/model_final.pth` 重新导出到本工程 `models/`。DiffLab、ROS 深度话题、MPC 接收端和 encoder ONNX 统一使用 **64×48** 米制深度，移除了此前复制为 640×480 再缩小的适配。飞行速度、加速度边界、质量、惯量、控制增益和随机化参数保持不变。

## 相机与训练对齐

| 项目 | run28 训练 | 当前 Isaac 评测 |
| --- | --- | --- |
| 原生深度网格 | 64×48（32×24，sr=2） | 64×48 |
| 水平/垂直半视场正切 | 1.0 / 0.75 | 1.0 / 0.75 |
| 水平/垂直视场 | 90° / 约 73.74° | 相同 |
| 原生内参 | fx=fy=32，cx=32，cy=24 | 相同 |
| 安装点 | 机体原点 | Robot/body，零平移 |
| 安装俯仰 | 0°，训练每场景有约 1° 标准差扰动 | 固定标称值 0° |
| 深度含义 | 沿相机前向轴的米制深度 | distance_to_image_plane，32FC1 |
| 最大有效深度 | 预处理裁剪至 24 m | 传感器裁剪至 24 m |
| 下游网络图像 | 32×24 | 相同 |

CUDA 渲染器在射线斜率中额外减去 `1e-5`，标准针孔模型未重复该数值偏置；回归检查容许这一约 `1e-5` 的斜率差。MPC launch 加载 `config/isaac_depth2cost_camera.yaml` 对齐外参和视场。

DiffLab 原始 `obstacle_avoidance_env.py` 的相机也已由 96×72 改为相同的 64×48 标定。避障 PPO 配置同步改为 `(48,64)`，`VisionActorCritic` 的卷积后线性层按分辨率确定输入维度，同时保留其他任务的 `(72,96)` 支持。原 72×96 的 PPO checkpoint 与新的避障输入维度不同，不能直接沿用；此次导出的 depth2cost run28 权重不受影响。

评测入口仍选择 `DiffLab-Quadcopter-CTBR-Obstacle-Avoidance-Depth2Cost-v0`，该变体保留原生米制深度观测，不施加 PPO 的归一化/噪声。机器人、地形及终止判据继承原任务。run28 使用合成运动轨迹，未规定特定质量、惯量或角速度环增益，本次未据此改动物理模型。

## 当前模型接口

`raw_depth` 图像输入形状为 `[batch,frames,1,48,64]`，部署使用五帧；`frame_context` 为 `[batch,5,7]`。直接检查 ONNX 图，**Resize 算子数量为 0**。预处理为：

```text
64×48 原始米制深度
→ 无效值（非有限值或 ≤0）替换为 24 m
→ clamp [0.3,24]
→ 3 / depth - 0.6
→ 2×2 MaxPool，得到 32×24
→ 时序编码器 → 代价 / 航点调整查询头
```

尺寸书写顺序为宽×高，张量维度为高×宽。C++ 接收端支持 `48×64` 的 32FC1 米制图和 16UC1 毫米图，会拒绝旧的 640×480 输入；初始化时也会检查 encoder 输入尺寸。每帧未压缩数据由 1,228,800 字节减少为 12,288 字节。

此前高分辨率最近邻缩小只抽取行/列 `0,10,20,...`，可能漏掉细杆，并相对训练原生像素中心产生采样偏移；新链路已去掉这一步。原生 64×48 射线网格本身仍可能漏掉射线之间的细障碍物，与训练设置的限制相同。

## 导出与验证

导出工具 `/home/zlz/depth2cost/export_depth2cost_onnx.py` 已修正：输入与训练原生分辨率相同时不导出 resize，manifest 根据实际参数写入输入尺寸，`resize` 为 `null`。run28 历史目录里的 checkpoint、导出代码及旧 ONNX 均未修改。导出使用的当前 `model.py` 与 run28 备份的 SHA-256 相同。

复现导出：

```bash
/home/zlz/miniconda3/bin/python /home/zlz/depth2cost/export_depth2cost_onnx.py \
  --checkpoint /home/zlz/depth2cost/exps/vit_waypoint_attention/run28/model_final.pth \
  --training_args /home/zlz/depth2cost/exps/vit_waypoint_attention/run28/vit_waypoint_attention.args \
  --raw_depth_h 48 --raw_depth_w 64 \
  --onnx_dir /home/zlz/avoid-mpc-ws/src/avoid_mpc/models
```

产物及旧模型备份：[`data/isaac_arena/native64_export_20260924`](../data/isaac_arena/native64_export_20260924/)。三个新 ONNX 的 SHA-256 记录在 `models/depth2cost_model.json` 中。

- 实际 Isaac 相机的水平/转动姿态、内参、训练射线网格检查通过。
- 实际深度帧及 NaN/Inf/负值/近远裁剪边界：预处理与训练实现最大绝对误差 **0**。
- 新 encoder 与旧模型输入整数复制图的输出最大绝对误差 **0**。
- 与 run28 原始 PyTorch 权重比较：KV 最大误差小于 **4.3e-6**，代价查询头小于 **4.9e-6**，航点调整头小于 **1.1e-7**。
- 原生单像素细杆在两种列位置均通过逆深度 MaxPool 保留，无 resize 抽样丢失。
- 实际 ROS 话题收到 `width=64, height=48, step=256, encoding=32FC1`，每帧 `12,288` 字节，MPC 完成 580 次求解，未出现深度尺寸或 ONNX 推理错误。
- 编译成功，`colcon test-result` 为 `20 tests, 0 errors, 0 failures`；避障 PPO 48×64 和既有 72×96 的策略/价值前向计算均通过。

先按 `isaac_arena.md` 运行相机检查，再验证当前模型：

```bash
/home/zlz/miniconda3/bin/python test/check_depth2cost_preprocessing.py \
  --depth data/isaac_arena/depth_camera_check/after.npy \
  --output data/isaac_arena/depth_camera_check/onnx_validation.json
```

修改后需重新编译 `avoid_mpc`，并同时重启仿真和 ROS 控制节点。以上核验说明相机、传输、预处理及推理接口一致，不代表新的避障成功率评测；此次短时联调仍出现越界终止，未调参改变飞行行为。
