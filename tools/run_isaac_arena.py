#!/usr/bin/env python3
"""Use Arena's CLI/config/task manager and exit when its campaign completes.

The installed ArenaSession leaves rclpy.spin running after printing the report.
This entry point bounds spinning by the lifetime of the campaign thread.
"""

import threading
from pathlib import Path

import rclpy
from isaac_arena.cli.main import _resolve_config
from isaac_arena.cli.session import sys_ros_args
from isaac_arena.cli.tui import auto_save_config
from isaac_arena.manager.test_manager import TestManager
from arena_bspline_config import prepare_arena_config


def main():
    config = _resolve_config()
    if config is None:
        return 2
    corrections = prepare_arena_config(config)
    for message in corrections:
        print(message, flush=True)
    if corrections:
        auto_save_config(config)
    result_directory = Path(config.save_path())
    result_directory.mkdir(parents=True, exist_ok=True)
    config.save_yaml(str(result_directory / "effective_config.yaml"))
    rclpy.init(args=sys_ros_args())
    manager = TestManager.from_config(config)
    worker = threading.Thread(target=manager.run_all_tests)
    interrupted = False
    try:
        worker.start()
        while worker.is_alive() and rclpy.ok():
            rclpy.spin_once(manager, timeout_sec=0.1)
    except KeyboardInterrupt:
        interrupted = True
        manager.abort()
    finally:
        worker.join(timeout=30.0)
        manager.kill_launch()
        manager.shutdown_services()
        manager.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    results_path = Path(config.save_path())
    report_path = results_path / "merged_report.md"
    try:
        print(report_path.read_text(encoding="utf-8").rstrip())
    except OSError as exc:
        print(f"Unable to read final report {report_path}: {exc}")
    print(f"Results: {results_path}")
    if interrupted:
        return 130
    return 0 if len(manager.iter_results) == config.test_count else 2


if __name__ == "__main__":
    raise SystemExit(main())
