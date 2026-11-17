#!/usr/bin/env python3
"""Audit the deployed split ONNX bundle against its PyTorch checkpoint."""

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import onnx
import onnxruntime as ort
import torch
import torch.nn.functional as F


def main():
    root = Path(__file__).resolve().parents[1]
    training_root = Path("/home/zlz/depth2cost")
    if str(training_root) not in sys.path:
        sys.path.insert(0, str(training_root))
    from model import DepthWaypointCostNet, replace_invalid_depth
    from export_depth2cost_onnx import find_training_args, read_training_heads

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--depth", type=Path, required=True, help="Native 48x64 depth .npy"
    )
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--models", type=Path, default=root / "models")
    args = parser.parse_args()

    manifest = json.loads((args.models / "depth2cost_model.json").read_text())
    feature_dim = manifest["cacheable_frame_encoder"].get("feature_dim")
    if not isinstance(feature_dim, int) or feature_dim <= 0:
        raise AssertionError(
            f"invalid deployed token feature dimension: {feature_dim}"
        )
    expected_files = {
        "depth2cost_history_encoder.onnx",
        "depth2cost_current_encoder.onnx",
        "depth2cost_mlp.onnx",
    }
    if set(manifest["files"]) != expected_files:
        raise AssertionError(f"unexpected model bundle: {sorted(manifest['files'])}")
    for filename, expected_digest in manifest["files"].items():
        path = args.models / filename
        actual_digest = hashlib.sha256(path.read_bytes()).hexdigest()
        assert actual_digest == expected_digest
        onnx.checker.check_model(onnx.load(path))

    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 2
    opts.inter_op_num_threads = 1
    providers = ["CPUExecutionProvider"]
    history_session = ort.InferenceSession(
        str(args.models / "depth2cost_history_encoder.onnx"),
        sess_options=opts,
        providers=providers,
    )
    current_session = ort.InferenceSession(
        str(args.models / "depth2cost_current_encoder.onnx"),
        sess_options=opts,
        providers=providers,
    )
    cost_session = ort.InferenceSession(
        str(args.models / "depth2cost_mlp.onnx"),
        sess_options=opts,
        providers=providers,
    )

    checkpoint = Path(manifest["checkpoint"])
    saved = torch.load(checkpoint, map_location="cpu", weights_only=True)
    saved_args = saved.get("args", {})
    heads = saved_args.get("transformer_heads")
    if heads is None:
        heads = read_training_heads(find_training_args(checkpoint.parent))
    model = DepthWaypointCostNet(feature_dim=feature_dim, transformer_heads=heads).eval()
    from export_depth2cost_onnx import load_compatible_state_dict
    state_dict = saved.get("state_dict", saved)
    if saved.get("checkpoint_type") == "terminal_waypoint_dp":
        state_dict = {k.removeprefix("backbone."): v for k, v in state_dict.items()
                      if k.startswith("backbone.")}
    load_compatible_state_dict(model, state_dict)
    torch.set_num_threads(2)
    torch.backends.mha.set_fastpath_enabled(False)

    native = np.asarray(np.load(args.depth), dtype=np.float32)
    assert native.shape == (48, 64)
    history_context = np.zeros((1, 4, 7), dtype=np.float32)
    current_context = np.zeros((1, 1, 7), dtype=np.float32)
    history_context[..., 2] = 1.0
    current_context[..., 2] = 1.0
    base_history = np.broadcast_to(native, (1, 4, 1, 48, 64)).copy()
    base_current = native.reshape(1, 1, 1, 48, 64).copy()
    invalid_history = base_history.copy()
    invalid_current = base_current.copy()
    edge_values = [0, -1, np.nan, np.inf, -np.inf, 0.1, 0.3, 100]
    invalid_history[0, 0, 0, 0, :8] = edge_values
    invalid_current[0, 0, 0, 0, :8] = edge_values
    waypoint = np.array([[3.0, 0.2, 0.1, 2.0, 0.1, 0.0, 0.6, 2.0 / 12.0]], dtype=np.float32)

    results = {}
    cases = {
        "native": (base_history, base_current),
        "invalid_and_clipping": (invalid_history, invalid_current),
    }
    for name, (history_depth, current_depth) in cases.items():
        history_keys, history_values = history_session.run(
            None,
            {"raw_depth": history_depth, "frame_context": history_context},
        )
        scene_keys, scene_values = current_session.run(
            None,
            {
                "raw_depth": current_depth,
                "frame_context": current_context,
                "history_keys": history_keys,
                "history_values": history_values,
            },
        )
        query_inputs = {
                "scene_keys": scene_keys,
                "scene_values": scene_values,
                "waypoint": waypoint,
        }
        outputs = cost_session.run(None, query_inputs)
        factors = outputs[0]

        history_tensor = torch.from_numpy(history_depth).flatten(0, 1)
        current_tensor = torch.from_numpy(current_depth).flatten(0, 1)
        history_clean = replace_invalid_depth(history_tensor, 24.0)
        current_clean = replace_invalid_depth(current_tensor, 24.0)
        clamp_min, clamp_max = manifest["depth_preprocessing"]["clamp"]
        history_input = F.max_pool2d(
            3.0 / history_clean.clamp(clamp_min, clamp_max) - 0.6, 2, 2
        ).reshape(1, 4, 1, 24, 32)
        current_input = F.max_pool2d(
            3.0 / current_clean.clamp(clamp_min, clamp_max) - 0.6, 2, 2
        ).reshape(1, 1, 1, 24, 32)
        with torch.no_grad():
            reference_history_keys, reference_history_values = (
                model.encode_history_kv(
                    history_input, torch.from_numpy(history_context)
                )
            )
            reference_scene_keys, reference_scene_values = model.encode_current_kv(
                current_input,
                torch.from_numpy(current_context),
                reference_history_keys,
                reference_history_values,
            )
            reference_waypoint = torch.from_numpy(waypoint).clone()
            reference_factors = model.query_cost(
                reference_scene_keys,
                reference_scene_values,
                reference_waypoint,
            )

        comparisons = {
            "history_keys": (history_keys, reference_history_keys.numpy()),
            "history_values": (history_values, reference_history_values.numpy()),
            "scene_keys": (scene_keys, reference_scene_keys.numpy()),
            "scene_values": (scene_values, reference_scene_values.numpy()),
            "cost_factors": (factors, reference_factors.numpy()),
        }
        results[name] = {}
        for output_name, (actual, expected) in comparisons.items():
            np.testing.assert_allclose(actual, expected, atol=2e-4, rtol=2e-4)
            results[name][f"{output_name}_max_abs_error"] = float(
                np.max(np.abs(actual - expected))
            )

    results["checkpoint"] = str(checkpoint)
    results["transformer_heads"] = heads
    results["files"] = manifest["files"]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(results, indent=2) + "\n")
    print(json.dumps(results, indent=2))
    print("PASS: split encoders, preprocessing, and cost head match PyTorch")


if __name__ == "__main__":
    main()
