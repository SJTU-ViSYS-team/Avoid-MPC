"""Verify bfctrl ascends before the ground-start Isaac evaluation."""

import importlib.util
import os
from pathlib import Path
import unittest
from unittest.mock import patch

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location(
    "isaac_launch", ROOT / "launch/mpc_obstacle_avoidance_isaac.launch.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class IsaacTakeoffTest(unittest.TestCase):
    def test_flight_height_reaches_every_controller(self):
        for height in ("1.2", "2.0"):
            with self.subTest(height=height), patch.dict(os.environ, {}, clear=True), patch.object(
                    module, "get_package_share_directory", return_value=str(ROOT)):
                context = LaunchContext()
                for action in module.generate_launch_description().entities:
                    if isinstance(action, DeclareLaunchArgument):
                        action.execute(context)
                context.launch_configurations.update(num_envs="2", height=height)
                with patch.object(module, "Node", side_effect=lambda **kwargs: kwargs):
                    nodes = module.launch_setup(context)
            controllers = [node for node in nodes if node["package"] == "betaflight_ctrl"]
            planners = [node for node in nodes if node["executable"] == "mpc_obstacle_avoidance_node"]
            self.assertEqual(len(controllers), 2)
            self.assertEqual(len(planners), 2)
            for node in controllers:
                self.assertTrue(node["parameters"][0]["use_global_odom"])
                self.assertEqual(node["parameters"][0]["auto_takeoff_height"], float(height))
            for node in planners:
                self.assertEqual(node["parameters"][0]["height"], float(height))


if __name__ == "__main__":
    unittest.main()
