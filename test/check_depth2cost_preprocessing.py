#!/usr/bin/env python3
"""Audit the deployed ONNX preprocessing against its saved training run."""

import argparse
import hashlib
import importlib.util
import json
from pathlib import Path

import numpy as np
import onnx
import onnxruntime as ort
import torch
import torch.nn.functional as F


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--depth", type=Path, required=True, help="Native 48x64 Isaac depth .npy")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--models", type=Path, default=root / "models")
    parser.add_argument("--old-models", type=Path,
                        help="Optional 640x480 model directory for migration parity")
    args = parser.parse_args()
    manifest = json.loads((args.models / "depth2cost_model.json").read_text())
    checkpoint = Path(manifest["checkpoint"])
    training_run = checkpoint.parent
    torch.set_num_threads(2)
    torch.backends.mha.set_fastpath_enabled(False)
    for filename, expected in manifest["files"].items():
        assert hashlib.sha256((args.models / filename).read_bytes()).hexdigest() == expected

    graph = onnx.load(args.models / "depth2cost_encoder.onnx")
    onnx.checker.check_model(graph)
    assert not any(node.op_type == "Resize" for node in graph.graph.node)
    assert [d.dim_value for d in graph.graph.input[0].type.tensor_type.shape.dim][-3:] == [1, 48, 64]
    assert manifest["depth_preprocessing"]["resize"] is None
    assert manifest["shared_frame_temporal_encoder"]["raw_depth_shape"][-2:] == [48, 64]
    pool = next(node for node in graph.graph.node if node.op_type == "MaxPool")
    graph.graph.output.extend([
        onnx.helper.make_tensor_value_info(pool.output[0], onnx.TensorProto.FLOAT, [None, 1, 24, 32]),
    ])
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 2
    opts.inter_op_num_threads = 1
    session = ort.InferenceSession(graph.SerializeToString(), sess_options=opts,
                                   providers=["CPUExecutionProvider"])
    heads = {name: ort.InferenceSession(str(args.models / filename), sess_options=opts,
                                       providers=["CPUExecutionProvider"])
             for name, filename in (("cost", "depth2cost_mlp.onnx"),
                                    ("adjustment", "depth2cost_adjustment_mlp.onnx"))}
    previous = None
    if args.old_models:
        previous = ort.InferenceSession(str(args.old_models / "depth2cost_encoder.onnx"),
                                        sess_options=opts, providers=["CPUExecutionProvider"])
    spec = importlib.util.spec_from_file_location("run28_model", training_run / "model.py")
    training_model = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(training_model)
    model = training_model.DepthWaypointCostNet().eval()
    saved = torch.load(checkpoint, map_location="cpu", weights_only=True)
    model.load_state_dict(saved.get("state_dict", saved), strict=True)
    context = np.zeros((1, 5, 7), dtype=np.float32)
    context[:, :, 2] = 1.0  # Level body Z, coincident capture positions, yaw=0.
    native = np.asarray(np.load(args.depth), dtype=np.float32)
    assert native.shape == (48, 64)
    native = np.broadcast_to(native, (1, 5, 1, 48, 64)).copy()
    edge_cases = native.copy()
    edge_cases[0, 0, 0, 0, :8] = [0, -1, np.nan, np.inf, -np.inf, .1, .3, 100]
    results = {}
    waypoint = np.array([[3., .2, .1, 2., .1, 0., .6]], dtype=np.float32)
    for name, depth in (("isaac_frame", native), ("invalid_and_clipping", edge_cases)):
        keys, values, preprocessed = session.run(
            None, {"raw_depth": depth, "frame_context": context})
        tensor = torch.from_numpy(depth.reshape(5, 1, 48, 64))
        cleaned = training_model.replace_invalid_depth(tensor, 24.)
        reference = F.max_pool2d(3. / cleaned.clamp(.3, 24.) - .6, 2, 2)
        np.testing.assert_allclose(preprocessed, reference.numpy(), atol=1e-6, rtol=1e-6)
        with torch.no_grad():
            reference_keys, reference_values = model.encoder.encode_kv(
                reference.reshape(1, 5, 1, 24, 32), torch.from_numpy(context))
        np.testing.assert_allclose(keys, reference_keys.numpy(), atol=2e-4, rtol=2e-4)
        np.testing.assert_allclose(values, reference_values.numpy(), atol=2e-4, rtol=2e-4)
        results[name] = {
            "preprocessing_max_abs_error": float(np.max(np.abs(preprocessed - reference.numpy()))),
            "keys_max_abs_error": float(np.max(np.abs(keys - reference_keys.numpy()))),
            "values_max_abs_error": float(np.max(np.abs(values - reference_values.numpy()))),
        }
        if previous is not None:
            packed = depth.repeat(10, axis=-2).repeat(10, axis=-1)
            old_keys, old_values = previous.run(None, {"raw_depth": packed, "frame_context": context})
            np.testing.assert_allclose(keys, old_keys, atol=1e-6, rtol=1e-6)
            np.testing.assert_allclose(values, old_values, atol=1e-6, rtol=1e-6)
            results[name]["previous_encoder_max_abs_error"] = float(max(
                np.max(np.abs(keys - old_keys)), np.max(np.abs(values - old_values))))
        with torch.no_grad():
            references = {
                "cost": model.query_cost(reference_keys, reference_values, torch.from_numpy(waypoint)),
                "adjustment": model.query_adjustment(reference_keys, reference_values, torch.from_numpy(waypoint)),
            }
        for head_name, head in heads.items():
            prediction = head.run(None, {"scene_keys": keys, "scene_values": values,
                                         "waypoint": waypoint})[0]
            reference_head = references[head_name].numpy()
            np.testing.assert_allclose(prediction, reference_head, atol=2e-4, rtol=2e-4)
            results[name][f"{head_name}_max_abs_error"] = float(np.max(np.abs(prediction - reference_head)))

    # Native single-pixel poles reach inverse-depth pooling without subsampling.
    for column in (5, 10):
        raw = np.full((1, 5, 1, 48, 64), 24., dtype=np.float32)
        raw[..., column] = 1.
        pooled = session.run([pool.output[0]], {"raw_depth": raw, "frame_context": context})[0]
        near_pixels = int(np.count_nonzero(pooled[0] > 1.))
        assert near_pixels == 24
        results[f"one_pixel_pole_at_column_{column}"] = {"near_pixels_after_pooling": near_pixels}

    results["resize_operator_count"] = 0
    results["checkpoint"] = str(checkpoint)
    results["encoder_sha256"] = manifest["files"]["depth2cost_encoder.onnx"]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(results, indent=2) + "\n")
    print(json.dumps(results, indent=2))
    print("PASS: native 64x48 ONNX, preprocessing, both query heads and migration parity")


if __name__ == "__main__":
    main()
