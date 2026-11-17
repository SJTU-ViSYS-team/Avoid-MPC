"""Normalize task-specific settings before Arena constructs its services."""
import json
from pathlib import Path


REMOVED_TRACKING_PARAMETERS = frozenset({
    "publish_reference", "period", "cycles", "amplitude_x", "amplitude_y",
    "publish_rate", "path_dt", "goal_hold_seconds", "wait_for_command", "frame_id", "path_topic",
})
TRACKING_PARAMETERS = REMOVED_TRACKING_PARAMETERS | frozenset({
    "goal_tolerance_m", "tracking_tolerance_m", "min_travel_m", "max_reference_gap",
    "reference_topic", "done_topic",
})


def prepare_arena_config(config):
    messages = []
    if config.task_name == "obstacle_tracking":
        removed = sorted(REMOVED_TRACKING_PARAMETERS.intersection(config.task_params))
        if removed:
            config.task_params = {key: value for key, value in config.task_params.items()
                                  if key not in REMOVED_TRACKING_PARAMETERS}
            messages.append("Removed obsolete reference-generation settings from obstacle_tracking: "
                            + ", ".join(removed))
    if config.task_name == "obstacle_avoidance":
        stale = sorted(TRACKING_PARAMETERS.intersection(config.task_params))
        if stale:
            config.task_params = {key: value for key, value in config.task_params.items()
                                  if key not in TRACKING_PARAMETERS}
            return ["Removed tracking-only parameters from obstacle_avoidance: "
                    + ", ".join(stale)]
        return []
    if (config.package_name, config.launch_file, config.task_name) != (
        "avoid_mpc", "mpc_bspline_isaac.launch.py", "obstacle_tracking"
    ):
        return messages

    # A corrected flight cannot make mixed-reference historical metrics valid.
    # Keep those results intact and start a separate output directory.
    output = Path(config.save_base) / config.comment
    incompatible = False
    for path in output.glob("iter_*/metrics.json"):
        try:
            metrics = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if metrics.get("task_parameters", {}).get("publish_reference") is True:
            incompatible = True
            break
    if incompatible:
        old_comment = config.comment
        stem = old_comment + "_reference_fixed"
        config.comment = stem
        index = 2
        while (Path(config.save_base) / config.comment).exists():
            config.comment = f"{stem}_{index}"
            index += 1
        messages.append(f"Historical results use a different reference; preserved {old_comment} "
                        f"and selected new output {config.comment}.")
    return messages
