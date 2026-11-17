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
    def test_identification_is_isolated_per_drone_and_reads_controller_status(self):
        with patch.dict(os.environ, {}, clear=True), patch.object(
                module, "get_package_share_directory", return_value=str(ROOT)):
            context = LaunchContext()
            for action in module.generate_launch_description().entities:
                if isinstance(action, DeclareLaunchArgument):
                    action.execute(context)
            context.launch_configurations.update(num_envs="2", system_identification="true")
            with patch.object(module, "Node", side_effect=lambda **kwargs: kwargs):
                nodes = module.launch_setup(context)
        identifiers = [n for n in nodes if n["executable"] == "system_identification_node.py"]
        planners = [n for n in nodes if n["executable"] == "mpc_obstacle_avoidance_node"]
        self.assertEqual(len(identifiers), 2)
        for i, (identifier, planner) in enumerate(zip(identifiers, planners)):
            prefix = f"/drone_{i}"
            self.assertEqual(identifier["namespace"], f"drone_{i}")
            params = identifier["parameters"][1]
            self.assertEqual(params["status_topic"], f"{prefix}/bfctrl/statue")
            self.assertEqual(params["command_topic"], f"{prefix}/bfctrl/cmd")
            self.assertEqual(params["odom_topic"], f"{prefix}/odom")
            identification = identifier["parameters"][0]
            initial_tau = [planner["parameters"][0][f"tau_a_{axis}"] for axis in "xyz"]
            self.assertEqual(identification["initial_tau"], initial_tau)
            for tau in initial_tau:
                self.assertGreaterEqual(tau, identification["tau_min"])
                self.assertLessEqual(tau, identification["tau_max"])
            self.assertTrue(planner["parameters"][0]["system_identification_enable"])
            self.assertEqual(planner["parameters"][1]["system_identification_topic"],
                             f"{prefix}/system_identification/parameters")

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
