#!/usr/bin/env python3
"""Check the actual Isaac camera against MPC extrinsics; requires Isaac Lab."""

import argparse
import copy
import json
from pathlib import Path


def main():
    from isaaclab.app import AppLauncher

    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path,
                        default=root / "data/isaac_arena/depth_camera_check")
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    app = AppLauncher(args).app
    env = None
    try:
        import cv2
        import gymnasium as gym
        import numpy as np
        import torch
        import yaml
        import diff.lab_tasks  # noqa: F401
        from isaaclab.utils import math as math_utils
        from isaaclab_tasks.utils import parse_env_cfg
        from diff.lab_tasks.tasks.obstacle_avoidance.depth2cost_camera_env import (
            TASK_ID, GROUND_START_HEIGHT,
        )
        import diff.lab_tasks.tasks.obstacle_avoidance.mdp as obstacle_mdp

        task = TASK_ID
        cfg = parse_env_cfg(task, device=args.device, num_envs=1)
        base = parse_env_cfg("DiffLab-Quadcopter-CTBR-Obstacle-Avoidance-v0",
                             device=args.device, num_envs=1)
        for name in ("actions", "sim", "commands"):
            assert getattr(cfg, name).to_dict() == getattr(base, name).to_dict(), name
        expected_events = copy.deepcopy(base.events)
        expected_events.reset_base = copy.deepcopy(cfg.events.reset_base)
        assert cfg.events.to_dict() == expected_events.to_dict()
        expected_terminations = copy.deepcopy(base.terminations)
        expected_terminations.collision.func = obstacle_mdp.GroundTakeoffCollision
        assert cfg.terminations.to_dict() == expected_terminations.to_dict()
        assert cfg.scene.robot.to_dict() == base.scene.robot.to_dict()
        assert cfg.decimation == base.decimation
        assert (base.scene.front_camera.pattern_cfg.width,
                base.scene.front_camera.pattern_cfg.height) == (64, 48)
        cfg.seed = cfg.scene.terrain.terrain_generator.seed = 42
        # Reproduce the old mount in the same scene for a direct comparison.
        cfg.scene.legacy_camera = copy.deepcopy(cfg.scene.front_camera)
        cfg.scene.legacy_camera.prim_path = "{ENV_REGEX_NS}/Robot/camera"
        env = gym.make(task, cfg=cfg).unwrapped
        selected_tiles = []
        for _ in range(4):
            env.reset()
            terrain = env.scene.terrain
            tile = (int(terrain.terrain_levels[0].item()),
                    int(terrain.terrain_types[0].item()))
            if selected_tiles:
                assert tile != selected_tiles[-1], (
                    f"obstacle tile did not change across reset: {tile}")
            selected_tiles.append(tile)
            origin = terrain.env_origins[0]
            position_offset = env.scene["robot"].data.root_pos_w[0] - origin
            flight_height = cfg.scene.terrain.terrain_generator.sub_terrains["obstacle_field"].flight_height
            position_offset[2] += flight_height - GROUND_START_HEIGHT
            assert torch.all(position_offset.abs() <= torch.tensor(
                [0.151, 0.151, 0.101], device=env.device)), position_offset
            expected_goal = origin + torch.tensor(
                cfg.commands.goal.goal_offset, device=env.device)
            torch.testing.assert_close(
                env.command_manager.get_term("goal").command_w[0], expected_goal)
        robot = env.scene["robot"]
        goal = env.command_manager.get_term("goal").command_w[0]
        plane_results = []
        for x_offset, expected_result in ((-0.01, False), (0.01, True)):
            pose = robot.data.root_link_pose_w.clone()
            # A large lateral/vertical miss must not affect plane crossing.
            pose[0, :3] = goal + torch.tensor(
                [x_offset, 2.0, 1.0], device=env.device)
            robot.write_root_link_pose_to_sim(pose)
            result = bool(obstacle_mdp.crossed_goal_plane(env, "goal")[0].item())
            assert result is expected_result, (x_offset, result)
            plane_results.append({"x_offset": x_offset, "success": result})
        flight_volume_results = []
        for x_offset, expected_outside in ((1.49, False), (1.51, True)):
            pose = robot.data.root_link_pose_w.clone()
            pose[0, :3] = goal + torch.tensor(
                [x_offset, 0.0, 0.0], device=env.device)
            robot.write_root_link_pose_to_sim(pose)
            outside = bool(obstacle_mdp.outside_flight_volume(env)[0].item())
            assert outside is expected_outside, (x_offset, outside)
            flight_volume_results.append({
                "x_offset": x_offset,
                "outside": outside,
            })
        camera = env.scene["front_camera"]
        legacy = env.scene["legacy_camera"]
        with (root / "config/isaac_depth2cost_camera.yaml").open() as stream:
            params = yaml.safe_load(stream)["avoid_mpc"]["ros__parameters"]
        expected = np.asarray(params["T_b_c"]).reshape(4, 4)
        args.output.mkdir(parents=True, exist_ok=True)
        checks = []
        for name, angles in (("level", (0., 0., 0.)),
                             ("rotated", (0.2, -0.3, 0.7))):
            pose = robot.data.root_link_pose_w.clone()
            pose[:, :3] = env.scene.env_origins
            pose[:, 3:] = math_utils.quat_from_euler_xyz(
                *(torch.tensor([value], device=env.device) for value in angles))
            robot.write_root_link_pose_to_sim(pose)
            robot.write_root_velocity_to_sim(torch.zeros((1, 6), device=env.device))
            # Propagate the articulation pose to the sensor's rigid-body view.
            env.sim.step(render=False)
            env.scene.update(cfg.sim.dt)
            for sensor in (camera, legacy):
                sensor.reset()  # Invalidate the frame cached by env.reset().
                sensor.update(cfg.sim.dt, force_recompute=True)
            pos, quat = math_utils.subtract_frame_transforms(
                robot.data.root_link_pos_w, robot.data.root_link_quat_w,
                camera.data.pos_w, camera.data.quat_w_ros)
            actual = np.eye(4)
            actual[:3, :3] = math_utils.matrix_from_quat(quat)[0].cpu().numpy()
            actual[:3, 3] = pos[0].cpu().numpy()
            np.testing.assert_allclose(actual, expected, atol=1e-5, rtol=0)
            np.testing.assert_allclose(
                camera.data.intrinsic_matrices[0].cpu().numpy(),
                [[32., 0., 32.], [0., 32., 24.], [0., 0., 1.]], atol=1e-4)
            # Compare every native ray to run28's quadsim renderer formula.
            rows, cols = np.mgrid[:48, :64]
            reference_rays = np.stack([
                np.ones_like(rows), -(2 * (cols + .5) / 64 - 1) + 1e-5,
                -(2 * (rows + .5) / 48 - 1) * .75 + 1e-5], axis=-1)
            actual_rays = camera.ray_directions[0].cpu().numpy().reshape(48, 64, 3)
            actual_rays = actual_rays / actual_rays[:, :, :1]
            # The training CUDA renderer includes a 1e-5 slope epsilon.
            np.testing.assert_allclose(actual_rays, reference_rays, atol=1.1e-5, rtol=0)
            checks.append({"pose": name, "T_b_c": actual.tolist(),
                           "max_error": float(np.max(np.abs(actual - expected)))})
            if name == "level":
                for label, sensor in (("before", legacy), ("after", camera)):
                    depth = sensor.data.output["distance_to_image_plane"][0, :, :, 0].cpu().numpy()
                    assert depth.shape == (48, 64)
                    assert np.isfinite(depth).all()
                    np.save(args.output / f"{label}.npy", depth)
                    gray = (np.clip(depth / 24., 0., 1.) * 255).astype(np.uint8)
                    assert cv2.imwrite(str(args.output / f"{label}.png"), gray)
        (args.output / "validation.json").write_text(json.dumps({
            "reset_terrain_tiles": selected_tiles,
            "goal_plane_checks": plane_results,
            "flight_volume_checks": flight_volume_results,
            "camera_checks": checks,
        }, indent=2) + "\n")
        print(f"PASS: obstacle tiles changed on every reset; camera extrinsics and intrinsics match; "
              f"images: {args.output}", flush=True)
    finally:
        if env is not None:
            env.close()
    # SimulationApp.close may terminate Python; do not hide assertion failures.
    app.close()


if __name__ == "__main__":
    main()
