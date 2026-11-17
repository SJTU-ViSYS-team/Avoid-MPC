# Cost-only ONNX deployment

The deployed query accepts exactly `scene_keys`, `scene_values`, and `waypoint`,
and returns only `cost_factors [queries,28]`. It evaluates the original reference
positions. No displacement head, boolean control input, runtime graph rewriting,
or Protobuf dependency is used by `avoid_mpc`.

Deploy the split encoder/query bundle together:

- `depth2cost_history_encoder.onnx`
- `depth2cost_current_encoder.onnx`
- `depth2cost_mlp.onnx`
- `depth2cost_model.json` (checkpoint, preprocessing contract and model hashes)

The exporter `/home/zlz/depth2cost/export_depth2cost_onnx.py` always builds a
cost-only query. When loading a legacy displacement checkpoint, it loads only
the cost backbone; displacement weights are not instantiated or serialized.
Original training checkpoints are preserved.

```bash
/home/zlz/miniconda3/envs/depth2cost/bin/python \
  /home/zlz/depth2cost/export_depth2cost_onnx.py \
  --onnx_dir /home/zlz/depth2cost/exps/vit_waypoint_attention_cam10/run22 \
  --deploy_dir /home/zlz/avoid-mpc-ws/src/avoid_mpc/models
```

The runtime borrows one immutable scene K/V snapshot for the waypoint batch.
Queries use the trained live Horizon frame, while coefficients may be rotated
directly into the encoder reference Horizon used by MPC. The original
references define the stage targets, warm starts and collision-cost centres.
The existing speed normalization and squared-max-speed cost weighting remain.

The 2026-10-19 re-export and numerical validation are in
`model_exports/cost_only_20261019/`. Normal and invalid-depth inputs and query
batches of 1, 3 and 50 produce identical outputs to the previous run22 bundle.
The encoder and cost outputs also match the PyTorch checkpoint.
