# depth2cost 原生 64×48 输入与缓存编码接口（2026-09-28）

DiffLab、ROS 深度话题、MPC 接收端和 ONNX encoder 统一使用 64×48 米制深度，不再先复制到 640×480 后缩小。当前部署包只包含历史 encoder、当前帧 encoder 和碰撞代价查询头。

## 相机与训练对齐

| 项目 | 训练 | 当前 Isaac 评测 |
| --- | --- | --- |
| 原生深度网格 | 64×48（32×24，sr=2） | 64×48 |
| 水平/垂直半视场正切 | 1.0 / 0.75 | 1.0 / 0.75 |
| 原生内参 | fx=fy=32，cx=32，cy=24 | 相同 |
| 安装点 | 机体原点 | Robot/body，零平移 |
| 深度含义 | 沿相机前向轴的米制深度 | distance_to_image_plane，32FC1 |
| 最大有效深度 | 预处理裁剪至 24 m | 传感器裁剪至 24 m |

预处理完全位于两个 encoder ONNX 内：

```text
64×48 原始米制深度
→ 无效值（非有限值或 ≤0）替换为 24 m
→ clamp [0.3,24]
→ 3 / depth - 0.6
→ 2×2 MaxPool，得到 32×24
→ 深度 patch token
```

C++ 接收端支持 48×64 的 `32FC1` 米制图和 `16UC1` 毫米图，并拒绝旧的 640×480 输入。原生单帧未压缩数据为 12,288 字节。

## 当前模型接口

```text
depth2cost_history_encoder.onnx
  raw_depth:     [batch,4,1,48,64]
  frame_context: [batch,4,7]
  history_keys/history_values:
                 [batch,transformer_layers,192,96]

depth2cost_current_encoder.onnx
  raw_depth:     [batch,1,1,48,64]
  frame_context: [batch,1,7]
  history_keys/history_values: 同上
  scene_keys/scene_values: [batch,48,96]

depth2cost_mlp.onnx
  scene_keys/scene_values: [batch,48,96]
  waypoint:                [batch,8]
  cost_factors:            [batch,28]
```

部署端的 token 特征维度由模型包决定。MPC 参数 `depth_cost_feature_dim`
必须与导出清单中的 `cacheable_frame_encoder.feature_dim` 一致；模型加载时会
核对 ONNX 张量末维。latest 配置使用 96 维；当前帧和历史帧均使用原始
6×8 patch 网格，每帧 48 个 token。原始相机输入为 64×48。
旧 80-token 权重加载时丢弃边界位置参数，需要重新导出为 48-token 模型包。
移除边界改变当前帧内部注意力，转换权重应重新验证或微调。

历史图只在新关键帧插入时运行；当前帧图每次处理深度时运行。最新关键帧的位姿是相对位置基准，但它的深度不进入 encoder。查询直接以原 MPC 参考路径为条件，不生成或应用航点偏移。

启动或重置后，历史队列从空开始，逐帧收集 10 帧，未满时无视重叠阈值且每次只插入当前这一帧。前 9 帧不运行 encoder、不进行 MPC 查询或发布 command；第 10 帧填满队列并成功完成编码后才开始控制。队列满后，当前帧与队列中全部关键帧逐一比较视场体积重叠率，只有所有重叠率都严格低于 `depth_cost_keyframe_overlap_threshold` 才插入新关键帧。任一重叠率大于或等于阈值时不插入，当前帧仍正常编码并用于查询。插入日志中的 `max_overlap` 记录本次比较的最大重叠率。

关键帧管理独立于 ONNX 推理，位于 `include/KeyframeManager.h` 和 `src/KeyframeManager.cpp`。管理器使用 `std::deque`，从队尾插入新帧并从队首淘汰最旧帧，通过 `FrameAtAge` 读取历史帧（age 0 为最新帧）。`DepthCostInference` 在 encoder 互斥锁内调用管理器，并按 age 9、6、4、2 打包历史输入。

航点输入为 `[水平系位置 xyz, 水平系速度 xyz, r_q, normalized_max_speed]`。
第八维为 `clamp(speed / (6.0 * depth_cost_speed_mtp), 0, 1)`，配置中的
`speed` 同时作为实际速度限值。网络输出的 `q,g,b` 先还原为 `Q,g,B`，
再将全部 28 个多项式系数乘实际 `speed` 后送入 MPC。旧 7 维模型包需重新训练。

## 导出与验证

使用训练目录内的 checkpoint 和 `.args` 自动导出并发布：

```bash
python /home/zlz/depth2cost/export_depth2cost_onnx.py \
  --onnx_dir /home/zlz/depth2cost/exps/vit_waypoint_attention_cam10/run5 \
  --deploy_dir /home/zlz/avoid-mpc-ws/src/avoid_mpc/models
```

导出器会检查 cost 输出为 28 维，并在 `depth2cost_model.json` 中记录三个 ONNX 文件的 SHA-256。发布时会删除旧的 `depth2cost_adjustment_*.onnx`，避免 launch 或人工测试误用已经退出控制链的模型。

当前验证项目：

- PyTorch 单元测试覆盖缓存等价性、历史依赖、参考深度隔离和 cost head；
- ONNX 导出完成并由 C++ split-encoder 集成测试实际加载；
- `DepthCostInference` 测试确认每次只向 cost head 传递当前帧的 48 个 token；
- ROS 2 包完成 `colcon build --packages-select avoid_mpc --symlink-install`。

这些检查证明相机、预处理和推理契约一致，不替代闭环避障成功率评测。
