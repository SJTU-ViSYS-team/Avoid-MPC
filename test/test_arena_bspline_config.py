import importlib.util
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest

spec = importlib.util.spec_from_file_location('arena_bspline_config', sys.argv.pop(1))
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class BsplineConfigTest(unittest.TestCase):
    def config(self, directory, params=None):
        return SimpleNamespace(package_name='avoid_mpc', launch_file='mpc_bspline_isaac.launch.py',
                               task_name='obstacle_tracking', task_params=params or {},
                               save_base=directory, comment='bspline_run1')

    def test_ui_empty_params_are_already_valid(self):
        cfg = self.config('/unused')
        self.assertEqual(module.prepare_arena_config(cfg), [])
        self.assertEqual(cfg.task_params, {})

    def test_corrected_configuration_is_idempotent_and_keeps_other_params(self):
        cfg = self.config('/unused', {'goal_tolerance_m': 0.3})
        self.assertEqual(module.prepare_arena_config(cfg), [])
        self.assertEqual(cfg.task_params['goal_tolerance_m'], 0.3)

    def test_legacy_publication_parameters_are_removed_for_any_tracking_launch(self):
        cfg = self.config('/unused', {'publish_reference': True, 'period': 8.0,
                                     'path_topic': '/old/path', 'goal_tolerance_m': 0.3})
        cfg.launch_file = 'other_tracking.launch.py'
        self.assertTrue(module.prepare_arena_config(cfg))
        self.assertEqual(cfg.task_params, {'goal_tolerance_m': 0.3})
        self.assertEqual(module.prepare_arena_config(cfg), [])

    def test_mixed_reference_history_is_preserved_in_separate_directory(self):
        with tempfile.TemporaryDirectory() as directory:
            old = Path(directory) / 'bspline_run1/iter_11'
            old.mkdir(parents=True)
            path = old / 'metrics.json'
            original = json.dumps({'task_parameters': {'publish_reference': True}})
            path.write_text(original)
            (Path(directory) / 'bspline_run1_reference_fixed').mkdir()
            cfg = self.config(directory)
            module.prepare_arena_config(cfg)
            self.assertEqual(cfg.comment, 'bspline_run1_reference_fixed_2')
            self.assertEqual(path.read_text(), original)

    def test_unrelated_launch_and_task_are_unchanged(self):
        cfg = self.config('/unused')
        cfg.launch_file = 'mpc_obstacle_avoidance_isaac.launch.py'
        self.assertEqual(module.prepare_arena_config(cfg), [])
        self.assertEqual(cfg.task_params, {})

    def test_switch_to_obstacle_avoidance_removes_tracking_parameters(self):
        cfg = self.config('/unused', {'publish_reference': False, 'period': 10.0})
        cfg.task_name = 'obstacle_avoidance'
        cfg.launch_file = 'mpc_obstacle_avoidance_isaac.launch.py'
        self.assertTrue(module.prepare_arena_config(cfg))
        self.assertEqual(cfg.task_params, {})
        self.assertEqual(module.prepare_arena_config(cfg), [])

    def test_unknown_avoidance_parameters_remain_for_arena_validation(self):
        cfg = self.config('/unused', {'publish_reference': False, 'typo': 1})
        cfg.task_name = 'obstacle_avoidance'
        module.prepare_arena_config(cfg)
        self.assertEqual(cfg.task_params, {'typo': 1})


if __name__ == '__main__':
    unittest.main()
