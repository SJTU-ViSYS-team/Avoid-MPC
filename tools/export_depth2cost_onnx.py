import argparse
import os
import sys


def export_split_onnx(checkpoint, output_dir, depth_h, depth_w, waypoint_dim, opset):
    import torch

    depth2cost_root = os.environ.get(
        "DEPTH2COST_ROOT", os.path.expanduser("~/depth2cost")
    )
    if depth2cost_root not in sys.path:
        sys.path.insert(0, depth2cost_root)
    from model import DepthWaypointCostNet

    os.makedirs(output_dir, exist_ok=True)
    model = DepthWaypointCostNet(waypoint_dim=waypoint_dim).cpu()
    try:
        ckpt = torch.load(checkpoint, map_location="cpu", weights_only=True)
    except TypeError:
        ckpt = torch.load(checkpoint, map_location="cpu")
    state_dict = ckpt.get("state_dict", ckpt) if isinstance(ckpt, dict) else ckpt
    model_state = model.state_dict()
    compatible = {
        key: value
        for key, value in state_dict.items()
        if key in model_state and model_state[key].shape == value.shape
    }
    skipped = sorted(set(state_dict) - set(compatible))
    model.load_state_dict(compatible, strict=False)
    if skipped:
        print(
            "warning: skipped incompatible checkpoint tensors: "
            + ", ".join(skipped)
        )
    model.eval()

    cnn_path = os.path.join(output_dir, "depth2cost_cnn.onnx")
    mlp_path = os.path.join(output_dir, "depth2cost_mlp.onnx")
    with torch.no_grad():
        depth = torch.randn(1, 1, depth_h, depth_w)
        torch.onnx.export(
            model.cnn,
            depth,
            cnn_path,
            input_names=["depth"],
            output_names=["scene_feature"],
            dynamic_axes={"depth": {0: "batch"}, "scene_feature": {0: "batch"}},
            opset_version=opset,
        )
        feature = model.cnn(depth)
        waypoint = torch.randn(1, waypoint_dim)
        torch.onnx.export(
            model.mlp,
            (feature, waypoint),
            mlp_path,
            input_names=["scene_feature", "waypoint"],
            output_names=["cost_coeff"],
            dynamic_axes={
                "scene_feature": {0: "batch"},
                "waypoint": {0: "batch"},
                "cost_coeff": {0: "batch"},
            },
            opset_version=opset,
        )
    print(f"exported cnn: {cnn_path}")
    print(f"exported mlp: {mlp_path}")


def build_parser():
    default_depth2cost_root = os.environ.get(
        "DEPTH2COST_ROOT", os.path.expanduser("~/depth2cost")
    )
    parser = argparse.ArgumentParser(description="Export split depth2cost ONNX models.")
    parser.add_argument(
        "--checkpoint",
        default=os.path.join(
            default_depth2cost_root, "exps/collision_cost/run13/model_final.pth"
        ),
    )
    parser.add_argument(
        "--onnx_dir",
        default=os.path.join(os.path.dirname(__file__), "../models"),
    )
    parser.add_argument("--onnx_depth_h", type=int, default=12)
    parser.add_argument("--onnx_depth_w", type=int, default=16)
    parser.add_argument("--waypoint_dim", type=int, default=10)
    parser.add_argument("--opset", type=int, default=17)
    return parser


def main():
    args = build_parser().parse_args()
    export_split_onnx(
        args.checkpoint,
        args.onnx_dir,
        args.onnx_depth_h,
        args.onnx_depth_w,
        args.waypoint_dim,
        args.opset,
    )


if __name__ == "__main__":
    main()
