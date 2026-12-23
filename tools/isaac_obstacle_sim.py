#!/usr/bin/env python3
"""Run DiffLab's obstacle task with the metric-depth/Arena protocol.

Run with the Isaac Lab Python environment and DiffLab on PYTHONPATH. The
simulator stays alive across Arena iterations; each bridge requests a reset.
"""

import argparse
import base64
import json
import math
import queue
import threading
import time
import zlib


def main():
    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--num_envs", type=int, default=1)
    parser.add_argument("--ws-port", type=int, default=9090)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--start-iteration", type=int, default=1,
                        help="First 1-based map iteration when no Arena iteration is supplied")
    parser.add_argument("--camera-width", type=int, default=None,
                        help="Depth ray width (default: task configuration); YOPO training: 160")
    parser.add_argument("--camera-height", type=int, default=None,
                        help="Depth ray height (default: task configuration); YOPO training: 90")
    parser.add_argument("--camera-fov-h", type=float, default=None,
                        help="Horizontal FOV in degrees (default: task configuration, 90)")
    parser.add_argument("--camera-fov-v", type=float, default=None,
                        help="Vertical FOV in degrees (default: square pixels, fy=fx)")
    parser.add_argument(
        "--obstacle-density", "--obstacle_density",
        dest="obstacle_density", type=float, default=None,
        help="Obstacle density in obstacles/m^2 (task default: 0.10)",
    )
    parser.add_argument("--follow-env", type=int, default=0,
                        help="Environment whose drone the viewport follows (default: 0)")
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    if args.seed < 0 or args.start_iteration < 1:
        parser.error("--seed must be non-negative and --start-iteration must be positive")
    for name in ("camera_width", "camera_height"):
        dimension = getattr(args, name)
        if dimension is not None and not 0 < dimension <= 4096:
            parser.error(f"--{name.replace('_', '-')} must be in [1, 4096]")
    for name in ("camera_fov_h", "camera_fov_v"):
        fov = getattr(args, name)
        if fov is not None and (not math.isfinite(fov) or not 0.0 < fov < 180.0):
            parser.error(f"--{name.replace('_', '-')} must be finite and between 0 and 180")
    if args.num_envs < 1:
        parser.error("--num_envs must be positive")
    if args.obstacle_density is not None and (
        not math.isfinite(args.obstacle_density) or args.obstacle_density < 0.0
    ):
        parser.error("--obstacle-density must be a finite, non-negative value")
    if not 0 <= args.follow_env < args.num_envs:
        parser.error("--follow-env must be between 0 and --num_envs - 1")
    app = AppLauncher(args).app

    import gymnasium as gym
    import numpy as np
    import torch
    import diff.lab_tasks  # noqa: F401 - registers DiffLab gym tasks
    from diff.lab_tasks.tasks.obstacle_avoidance.depth2cost_camera_env import (
        TASK_ID,
    )
    from diff.lab.sensors.imu import HifiImuCfg
    from isaaclab_tasks.utils import parse_env_cfg
    from standalone.ros2.websocket_bridge import Ros2WebSocketServer
    from standalone.ros2.camera_follower import EntityCameraFollower, ViewportCameraFollowerCfg
    from diff.lab_tasks.tasks.obstacle_avoidance.fresh_terrain import configure_fresh_obstacle_maps

    task = TASK_ID
    cfg = parse_env_cfg(task, device=args.device, num_envs=args.num_envs)
    camera_calibration = cfg.configure_depth_camera(
        width=args.camera_width, height=args.camera_height,
        horizontal_fov_deg=args.camera_fov_h, vertical_fov_deg=args.camera_fov_v,
    )
    cfg.seed = args.seed
    cfg.actions.ctbr.sim2real_test = True
    # As in drop_planner's scene, update the body-rate loop at every physics
    # tick. Holding its torque for the training decimation (3 ticks) destabilizes
    # this physical CTBR controller before the MPC can take over.
    cfg.decimation = 1
    cfg.sim.render_interval = 1
    cfg.scene.terrain.terrain_generator.seed = args.seed
    obstacle_field_cfg = cfg.scene.terrain.terrain_generator.sub_terrains[
        "obstacle_field"
    ]
    # Robot positions are relative to the terrain origin at flight_height.
    # Start 0.1 m above the ground, including on every Arena reset.
    start_z = 0.1 - obstacle_field_cfg.flight_height
    cfg.scene.robot.init_state.pos = (*cfg.scene.robot.init_state.pos[:2], start_z)
    cfg.events.reset_base.params["pose_range"]["z"] = (start_z, start_z)
    if args.obstacle_density is not None:
        obstacle_field_cfg.obstacle_density = args.obstacle_density
    obstacle_density = float(obstacle_field_cfg.obstacle_density)
    maps = configure_fresh_obstacle_maps(cfg, args.seed, args.start_iteration)
    cfg.scene.hifi_imu = HifiImuCfg(
        prim_path="{ENV_REGEX_NS}/Robot/body", gravity_bias=(0.0, 0.0, 9.81),
        update_period=cfg.sim.dt,
    )
    # The configured ray grid is rendered at source resolution. Calibration is
    # sent with reset ACKs so sensor snapshots reflect the actual camera.
    resets = queue.Queue()

    class ArenaServer(Ros2WebSocketServer):
        def _on_message_received(self, client, server, message):
            data = json.loads(message)
            if data.get("type") != "reset":
                return super()._on_message_received(client, server, message)
            seed, iteration = data.get("seed"), data.get("iteration")
            if ((seed is not None and (type(seed) is not int or seed < 0))
                    or (iteration is not None and (type(iteration) is not int or iteration < 1))):
                self._send_message(client, {"type": "error", "message": "invalid reset seed/iteration"})
                return
            # All PhysX/GPU operations happen on the simulation thread.
            request = {"done": threading.Event(), "error": None, "seed": seed, "iteration": iteration}
            resets.put(request)
            if not request["done"].wait(30.0) or request["error"]:
                self._send_message(client, {"type": "error", "message": "reset failed"})
                return
            self._send_message(client, {
                "type": "reset", "num_envs": self.num_envs,
                "protocol": "avoid_mpc_arena_v2",
                "task": task, "seed": request["base_seed"],
                "iteration": request["applied_iteration"],
                "map_generation": "fresh_per_reset_v1",
                "terrain_tiles": request.get("terrain_tiles", []),
                "obstacle_density_per_m2": obstacle_density,
                "physics_dt": cfg.sim.dt, "decimation": cfg.decimation,
                "episode_length_s": cfg.episode_length_s,
                "camera": camera_calibration,
            })

    env = None
    server = None
    try:
        env = gym.make(task, cfg=cfg).unwrapped
        camera_follower = EntityCameraFollower(
            env,
            cfg=ViewportCameraFollowerCfg(
                entity_name="robot", env_id=args.follow_env,
                camera_offset=(-3.0, 0.0, 1.8), target_offset=(0.0, 0.0, 0.2),
            ),
            enabled=not args.headless,
        )
        server = ArenaServer(num_envs=args.num_envs, port=args.ws_port, num_actions=4)
        robot = env.scene["robot"]
        imu = env.scene["hifi_imu"]
        camera = env.scene["front_camera"]
        outcomes = [None] * args.num_envs
        native_compute = env.termination_manager.compute

        def compute_outcomes():
            done = native_compute()
            invalid = ~torch.isfinite(robot.data.root_state_w).all(dim=-1)
            collision = env.termination_manager.get_term("collision").cpu().tolist()
            goal = env.termination_manager.get_term("reached_goal").cpu().tolist()
            for i, ended in enumerate((done | invalid).cpu().tolist()):
                if outcomes[i] is None and ended:
                    # Crossing the finish plane defines success, including the
                    # edge case where contact is reported in the same step.
                    if goal[i]:
                        outcomes[i] = "SUCCESS"
                    elif collision[i]:
                        outcomes[i] = "COLLISION"
                    else:
                        outcomes[i] = "INCOMPLETE"
                    reasons = [name for name in env.termination_manager.active_terms
                               if env.termination_manager.get_term(name)[i].item()]
                    if invalid[i].item():
                        outcomes[i] = "INCOMPLETE"
                        reasons.append("nonfinite_state")
                    print(f"[Arena] env {i}: {outcomes[i]}, reasons={reasons}, "
                          f"position={robot.data.root_pos_w[i].tolist()}", flush=True)
            # Arena owns reset boundaries. Prevent the training environment from
            # silently starting a new episode and erasing the terminal state.
            return torch.zeros_like(done)

        env.termination_manager.compute = compute_outcomes
        ready = False
        running = False
        frozen = None
        last_depth = 0.0

        def publish():
            nonlocal last_depth
            if not ready:
                return
            origins = env.scene.env_origins
            for i in range(args.num_envs):
                pos = robot.data.root_pos_w[i].clone()
                pos[:2] -= origins[i, :2]
                server.publish_state(
                    i, pos, robot.data.root_quat_w[i], robot.data.root_lin_vel_w[i],
                    imu.data.ang_vel_b[i], imu.data.lin_acc_b[i],
                )
                server.broadcast_message({
                    "type": "arena_status", "env_id": i,
                    "collision": outcomes[i] == "COLLISION",
                    "finished": outcomes[i] == "SUCCESS",
                    "incomplete": outcomes[i] == "INCOMPLETE",
                })
            now = time.monotonic()
            if now - last_depth >= 0.03:
                depth = camera.data.output["distance_to_image_plane"].cpu().numpy()
                for i in range(args.num_envs):
                    pixels = np.asarray(depth[i, :, :, 0], dtype="<f4")
                    server.broadcast_message({
                        "type": "depth", "env_id": i, "encoding": "32FC1",
                        "is_bigendian": 0, "height": pixels.shape[0], "width": pixels.shape[1],
                        "compression": "zlib",
                        "data": base64.b64encode(zlib.compress(pixels.tobytes(), 1)).decode("ascii"),
                    })
                last_depth = now

        print(
            f"[Arena] Ready for bridge on port {args.ws_port}; task={task}, "
            f"seed={args.seed}, obstacle_density={obstacle_density:g}/m^2, "
            f"camera={camera_calibration['width']}x{camera_calibration['height']}, "
            f"FOV={camera_calibration['fov_h_deg']:.4f}x{camera_calibration['fov_v_deg']:.4f}",
            flush=True,
        )
        while app.is_running():
            started = time.monotonic()
            stepped = False
            try:
                request = resets.get_nowait()
            except queue.Empty:
                request = None
            if request is not None:
                try:
                    ready = running = False
                    with server.cmd_lock:
                        server.current_cmds.clear()
                    outcomes[:] = [None] * args.num_envs
                    base_seed = maps.base_seed if request["seed"] is None else request["seed"]
                    iteration = request["iteration"]
                    if iteration is None:
                        iteration = maps.next_iteration if request["seed"] is None else 1
                    maps.set_sequence(base_seed, iteration)
                    with torch.inference_mode():
                        env.reset(seed=maps.reset_seed)
                    request["base_seed"] = base_seed
                    request["applied_iteration"] = iteration
                    request["terrain_tiles"] = maps.records
                    print(f"[Arena] generated fresh maps: {maps.records}", flush=True)
                    frozen = robot.data.root_state_w.clone()
                    ready = True
                except Exception as exc:
                    request["error"] = str(exc)
                    raise
                finally:
                    request["done"].set()
            if ready and server.connected_clients:
                with server.cmd_lock:
                    running = running or all(
                        server.current_cmds.get(i, {}).get("thrust", 0.0) > 0.0
                        for i in range(args.num_envs))
                if running:
                    with torch.inference_mode():
                        active = [i for i, outcome in enumerate(outcomes) if outcome is None]
                        # Freeze completed episodes while other environments finish.
                        ended = [i for i, outcome in enumerate(outcomes) if outcome is not None]
                        if ended:
                            ids = torch.tensor(ended, device=env.device)
                            robot.write_root_pose_to_sim(frozen[ids, :7], env_ids=ids)
                            robot.write_root_velocity_to_sim(torch.zeros_like(frozen[ids, 7:13]), env_ids=ids)
                        if active:
                            previous = robot.data.root_state_w.clone()
                            env.step(server.get_commands())
                            stepped = True
                            for i in active:
                                if outcomes[i] is not None:
                                    state = robot.data.root_state_w[i]
                                    frozen[i] = state if torch.isfinite(state).all() else previous[i]
                publish()
            else:
                running = False
            camera_follower.update()
            if not stepped:
                # Keep the GUI responsive without advancing episodes before a
                # controller is connected, between iterations, or after completion.
                env.sim.render()
            time.sleep(max(0.0, (env.step_dt if running else 0.01) - (time.monotonic() - started)))
    finally:
        if server is not None:
            server.close()
        if env is not None:
            env.close()
        app.close()


if __name__ == "__main__":
    main()
