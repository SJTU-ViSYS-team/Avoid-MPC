"""Check external reference publisher wiring."""
import importlib.util
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

spec = importlib.util.spec_from_file_location('bspline_launch', sys.argv.pop(1))
launch_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launch_module)


class ReferenceConfigurationTest(unittest.TestCase):
    def test_sampler_is_in_bsplinefollow_even_when_evaluation_is_disabled(self):
        context = LaunchContext()
        with patch.dict(os.environ, {}, clear=True), patch.object(
                launch_module, 'get_package_share_directory',
                side_effect=lambda package: str(Path(__file__).resolve().parents[2] / package)):
            for action in launch_module.generate_launch_description().entities:
                if isinstance(action, DeclareLaunchArgument):
                    action.execute(context)
            context.launch_configurations['evaluate'] = 'false'
            context.launch_configurations['generate'] = 'false'
            with patch.object(launch_module, 'Node', side_effect=lambda **kwargs: kwargs):
                actions = launch_module.launch_setup(context)
        sampler = actions[-1]
        self.assertEqual(sampler['package'], 'bsplinefollow')
        self.assertEqual(sampler['executable'], 'mpc_reference_node')
        self.assertNotIn('condition', sampler)
        params = sampler['parameters'][0]
        self.assertFalse(params['publish_evaluation'])
        self.assertEqual(params['reference_topic'], '/drone_0/mpc/reference')
        self.assertEqual(params['mpc_N'], 50)
        self.assertEqual(params['mpc_dt'], 0.02)


if __name__ == '__main__':
    unittest.main()
