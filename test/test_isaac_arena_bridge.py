"""Exercise the real ROS bridge against the external Arena outcome contract."""

import base64
import importlib.util
from pathlib import Path
import struct
import unittest
import zlib
from unittest.mock import patch

import rclpy
from isaac_arena.tasks.obstacle_avoidance.task import ObstacleAvoidanceTask
from ros2_difflab_bridge.bridge_node import ROS2BridgeClient

spec = importlib.util.spec_from_file_location(
    "isaac_arena_bridge", Path(__file__).parents[1] / "tools/isaac_arena_bridge.py")
bridge_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge_module)


class ArenaBridgeTest(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        with patch.object(ROS2BridgeClient, "_connect"):
            self.bridge = bridge_module.ArenaBridge()

    def tearDown(self):
        self.bridge.shutdown()
        rclpy.shutdown()

    def reset(self, **overrides):
        message = {"type": "reset", "num_envs": 1, "protocol": bridge_module.PROTOCOL}
        message.update(overrides)
        self.bridge._on_message(None, message)

    def test_metric_depth_preserves_metres_and_invalid_pixels(self):
        payload = struct.pack("<4f", 0.3, 12.5, 24.0, float("inf"))
        data = {"encoding": "32FC1", "is_bigendian": 0, "width": 2, "height": 2,
                "data": base64.b64encode(payload).decode()}
        self.assertEqual(bridge_module.decode_depth(data), (2, 2, payload))
        compressed = {**data, "compression": "zlib",
                      "data": base64.b64encode(zlib.compress(payload)).decode()}
        self.assertEqual(bridge_module.decode_depth(compressed), (2, 2, payload))
        with self.assertRaises(ValueError):
            bridge_module.decode_depth({**data, "width": 3})
        with self.assertRaises(ValueError):
            bridge_module.decode_depth({**data, "encoding": "jpeg"})

    def test_missing_protocol_and_wrong_environment_count_never_initialize(self):
        self.reset(protocol="stock_bridge")
        self.assertFalse(self.bridge.is_init)
        self.reset(num_envs=2)
        self.assertFalse(self.bridge.is_init)
        self.assertFalse(self.bridge.terminal_publishers)

    def test_collision_latches_and_wins_over_finished(self):
        self.reset()
        self.bridge._on_message(None, {"type": "arena_status", "env_id": 0,
                                      "collision": True, "finished": False,
                                      "incomplete": False})
        self.bridge._on_message(None, {"type": "arena_status", "env_id": 0,
                                      "collision": False, "finished": True,
                                      "incomplete": False})
        self.assertEqual(self.bridge.terminal[0], {
            "collision": True, "finished": True, "incomplete": False})
        task = ObstacleAvoidanceTask(num_envs=1)
        data = {key: {0: [value]} for key, value in self.bridge.terminal[0].items()}
        self.assertEqual(task.on_iteration_finished(data, "", 1)["result"], "COLLISION")
        self.reset()
        self.assertEqual(self.bridge.terminal[0], {
            "collision": False, "finished": False, "incomplete": False})

    def test_incomplete_is_a_terminal_outcome(self):
        self.reset()
        self.bridge._on_message(None, {"type": "arena_status", "env_id": 0,
                                      "collision": False, "finished": False,
                                      "incomplete": True})
        task = ObstacleAvoidanceTask(num_envs=1)
        data = {key: {0: [value]} for key, value in self.bridge.terminal[0].items()}
        self.assertTrue(task.is_iteration_complete(data))
        self.assertEqual(task.on_iteration_finished(data, "", 1)["result"], "INCOMPLETE")

    def test_every_environment_is_required_and_no_signal_means_incomplete(self):
        task = ObstacleAvoidanceTask(num_envs=2)
        data = {"finished": {0: [True], 1: [False]}}
        self.assertFalse(task.is_iteration_complete(data))
        self.assertEqual(task.on_iteration_finished(data, "", 1)["result"], "INCOMPLETE")
        data["finished"][1] = [True]
        self.assertTrue(task.is_iteration_complete(data))
        self.assertEqual(task.on_iteration_finished(data, "", 1)["result"], "SUCCESS")

    def test_only_per_environment_control_subscriptions(self):
        self.reset()
        self.assertEqual(list(self.bridge.sub_attitude), [0])
        self.assertEqual(list(self.bridge.sub_extra_cmd), [0])
        self.assertEqual(self.bridge.depth_publishers[0].topic_name, "/drone_0/depth")

    def test_reset_requests_numbered_map_and_seed(self):
        self.bridge.expected_iteration = 7
        self.bridge.expected_seed = 42
        with patch.object(self.bridge, "_send_message") as send:
            self.bridge.reset_environment()
        self.assertEqual(send.call_args.args[0], {"type": "reset", "iteration": 7, "seed": 42})

    def test_wrong_iteration_or_seed_never_initializes(self):
        self.bridge.expected_iteration = 7
        self.bridge.expected_seed = 42
        self.reset(iteration=6, seed=42)
        self.assertFalse(self.bridge.is_init)
        self.reset(iteration=7, seed=43)
        self.assertFalse(self.bridge.is_init)
        self.reset(iteration=7, seed=42)
        self.assertTrue(self.bridge.is_init)


if __name__ == "__main__":
    unittest.main()
