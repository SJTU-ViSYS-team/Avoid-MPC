#!/usr/bin/env python3
"""Verify live collider/depth-map replacement and numbered-map replay in Isaac."""

import argparse
import json
from pathlib import Path


def main():
    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("/tmp/isaac_fresh_maps_validation.json"))
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    app = AppLauncher(args).app
    env = None
    try:
        import gymnasium as gym
        import numpy as np
        import torch
        import diff.lab_tasks  # noqa: F401
        from isaaclab.sensors import RayCaster
        from isaaclab.utils.warp import raycast_mesh
        from isaaclab_tasks.utils import parse_env_cfg
        from diff.lab_tasks.tasks.obstacle_avoidance.depth2cost_camera_env import TASK_ID
        from diff.lab_tasks.tasks.obstacle_avoidance.fresh_terrain import configure_fresh_obstacle_maps
        from omni.physx import get_physx_scene_query_interface

        cfg = parse_env_cfg(TASK_ID, device=args.device, num_envs=5)
        cfg.seed = cfg.scene.terrain.terrain_generator.seed = 42
        cfg.sim.enable_scene_query_support = True
        cfg.actions.ctbr.sim2real_test = True
        cfg.decimation = 1
        maps = configure_fresh_obstacle_maps(cfg, 42)
        env = gym.make(TASK_ID, cfg=cfg).unwrapped
        terrain = env.scene.terrain
        camera = env.scene["front_camera"]
        snapshots = {}
        checks = []

        def reset(seed, iteration):
            maps.set_sequence(seed, iteration)
            env.reset(seed=maps.reset_seed)
            assert len(maps.records) == 5, "reset event and server must share the same map sequence"
            assert len({r["geometry_sha256"] for r in maps.records}) == 5
            assert camera.meshes[camera.cfg.mesh_prim_paths[0]] is terrain.diff_warp_meshes["terrain"]
            return {
                "records": [dict(r) for r in maps.records],
                "vertices": terrain.diff_meshes["terrain"].vertices.copy(),
                "faces": terrain.diff_meshes["terrain"].faces.copy(),
                "state": env.scene["robot"].data.root_state_w.clone(),
                "depth": camera.data.output["distance_to_image_plane"].clone(),
            }

        def check_collision_geometry():
            # PhysX sees USD changes on its next simulation tick. Probe away from
            # the aircraft and compare the cooked collider to camera's Warp mesh.
            env.sim.step(render=False)
            rng = np.random.default_rng(17)
            starts = []
            for origin in terrain.env_origins.cpu().numpy():
                offsets = np.column_stack((rng.uniform(2., 28., 80), rng.uniform(-4., 4., 80),
                                           np.full(80, 5. - origin[2])))
                starts.extend(origin + offsets)
            starts = torch.tensor(np.asarray(starts), dtype=torch.float32, device=env.device)
            directions = torch.zeros_like(starts)
            directions[:, 2] = -1.
            _, distances, _, _ = raycast_mesh(starts.unsqueeze(0), directions.unsqueeze(0), terrain.diff_warp_meshes["terrain"],
                                             max_dist=10., return_distance=True)
            physics = []
            hits = []
            for start in starts.cpu().tolist():
                hit = get_physx_scene_query_interface().raycast_closest(start, (0., 0., -1.), 10.)
                assert hit["hit"], ("PhysX missed new ground", start)
                physics.append(hit["distance"])
                hits.append(hit)
            errors = np.abs(np.asarray(physics) - distances.cpu().numpy().reshape(-1))
            worst = int(errors.argmax())
            assert errors.max() < 0.002, ("stale/mismatched collider", errors.max(),
                                         starts[worst].tolist(), float(distances.reshape(-1)[worst]), hits[worst])
            assert sum(np.asarray(physics) < 4.9) > 0, "rays must exercise obstacles, not just ground"
            return {"ray_count": len(physics), "max_physx_warp_error_m": float(errors.max())}

        for iteration in (1, 2, 51):
            snapshots[iteration] = reset(42, iteration)
            checks.append({"iteration": iteration, **check_collision_geometry()})
        assert snapshots[1]["records"] != snapshots[2]["records"]
        assert not torch.equal(snapshots[1]["depth"], snapshots[2]["depth"])
        # Consume unrelated randomness and steps, then replay both map and initial state.
        np.random.uniform(size=1000)
        torch.rand(1000, device=env.device)
        replay = reset(42, 1)
        assert replay["records"] == snapshots[1]["records"]
        np.testing.assert_array_equal(replay["vertices"], snapshots[1]["vertices"])
        np.testing.assert_array_equal(replay["faces"], snapshots[1]["faces"])
        torch.testing.assert_close(replay["state"], snapshots[1]["state"], rtol=0, atol=1e-6)
        # PhysX reports poses in float32. Tiny reset-pose roundoff is amplified
        # on distant camera rays; geometry itself must remain exactly equal.
        torch.testing.assert_close(replay["depth"], snapshots[1]["depth"], rtol=0, atol=1e-3)
        checks.append({"iteration": 1, "replay": True, **check_collision_geometry()})
        other_seed = reset(43, 1)
        assert other_seed["records"][0]["geometry_sha256"] != replay["records"][0]["geometry_sha256"]
        output = {"passed": True, "num_envs": 5, "collision_checks": checks,
                  "first_iteration_maps": replay["records"], "seed_change_verified": True,
                  "max_depth_replay_error_m": float((replay["depth"] - snapshots[1]["depth"]).abs().max()),
                  "map_initial_state_depth_replay_verified": True}
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(output, indent=2) + "\n")
        print("FRESH_MAP_VALIDATION " + json.dumps(output), flush=True)
    except Exception:
        import traceback
        traceback.print_exc()
        args.output.write_text(json.dumps({"passed": False, "traceback": traceback.format_exc()}, indent=2) + "\n")
        raise
    finally:
        if env is not None:
            env.close()
        app.close()


if __name__ == "__main__":
    main()
