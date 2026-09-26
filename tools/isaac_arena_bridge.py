#!/usr/bin/env python3
"""Extend the drop_planner bridge with metric depth and Arena terminal signals."""

import base64
import json
import os
from pathlib import Path
import zlib

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from ros2_difflab_bridge.bridge_node import ROS2BridgeClient
from sensor_msgs.msg import Image
from std_msgs.msg import Bool

PROTOCOL = "avoid_mpc_arena_v2"
TERMINAL_KEYS = ("collision", "finished", "incomplete")


def decode_depth(data):
    """Validate a lossless little-endian float32 image in metres."""
    if data.get("encoding") != "32FC1" or data.get("is_bigendian") != 0:
        raise ValueError("depth must be little-endian 32FC1 in metres")
    width, height = int(data["width"]), int(data["height"])
    if not (0 < width <= 4096 and 0 < height <= 4096):
        raise ValueError("invalid depth dimensions")
    payload = base64.b64decode(data["data"], validate=True)
    if data.get("compression") == "zlib":
        payload = zlib.decompress(payload)
    elif data.get("compression") not in (None, "none"):
        raise ValueError("unknown depth compression")
    if len(payload) != width * height * 4:
        raise ValueError("depth payload size does not match dimensions")
    return width, height, payload


class ArenaBridge(ROS2BridgeClient):
    def __init__(self):
        self.depth_publishers = {}
        self.terminal_publishers = {}
        self.terminal = {}
        self.record = None
        super().__init__()
        self.terminal_timer = self.create_timer(0.1, self.publish_terminal)

    def _connect(self):
        # The base constructor connects before returning.
        self.expected_num_envs = self.declare_parameter("expected_num_envs", 1).value
        output_dir = os.environ.get("ISAAC_ARENA_SAVE_DIR")
        if output_dir:
            Path(output_dir).mkdir(parents=True, exist_ok=True)
            self.record = open(Path(output_dir) / "bridge_state.jsonl", "w", encoding="utf-8")
        super()._connect()

    def create_publishers(self, num_envs):
        super().create_publishers(num_envs)
        # Remove the upstream compatibility alias: evaluations use only env topics.
        for subscriptions, key in ((self.sub_attitude, "default"),
                                   (self.sub_extra_cmd, "default_extra")):
            if key in subscriptions:
                self.destroy_subscription(subscriptions.pop(key))
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for i in range(num_envs):
            self.depth_publishers[i] = self.create_publisher(
                Image, f"/drone_{i}/depth", self.qos_profile_sensor)
            self.terminal_publishers[i] = {
                key: self.create_publisher(Bool, f"/drone_{i}/{key}", qos)
                for key in TERMINAL_KEYS
            }
            self.terminal[i] = {key: False for key in TERMINAL_KEYS}

    def _on_message(self, ws, message):
        try:
            data = json.loads(message) if isinstance(message, (str, bytes)) else message
            kind = data.get("type")
            if kind == "reset":
                if data.get("protocol") != PROTOCOL:
                    raise ValueError("Use tools/isaac_obstacle_sim.py; the stock simulator lacks metric depth and outcomes")
                if data.get("num_envs") != self.expected_num_envs:
                    raise ValueError("Simulator num_envs does not match ISAAC_ARENA_NUM_ENVS")
                for state in self.terminal.values():
                    state.update({key: False for key in TERMINAL_KEYS})
            if kind in ("arena_status", "depth"):
                if not self.is_init:
                    return
                env_id = data["env_id"]
                if env_id not in self.terminal:
                    raise ValueError(f"unexpected env_id {env_id}")
                if kind == "arena_status":
                    for key in TERMINAL_KEYS:
                        if type(data.get(key)) is not bool:
                            raise ValueError(f"{key} must be a boolean")
                        self.terminal[env_id][key] |= data[key]
                    self.publish_terminal()
                else:
                    width, height, payload = decode_depth(data)
                    msg = Image()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = f"drone_{env_id}_camera_optical"
                    msg.width, msg.height = width, height
                    msg.encoding, msg.is_bigendian, msg.step = "32FC1", 0, width * 4
                    msg.data = payload
                    self.depth_publishers[env_id].publish(msg)
                return
            super()._on_message(ws, message)
            if self.record is not None and self.is_init and kind in ("state", "reset"):
                self.record.write(json.dumps({"received_ns": self.get_clock().now().nanoseconds,
                                              **data}) + "\n")
        except (KeyError, TypeError, ValueError, zlib.error) as exc:
            self.get_logger().error(f"Invalid Arena simulator message: {exc}")

    def publish_terminal(self):
        for i, values in list(self.terminal.items()):
            for key, value in values.items():
                self.terminal_publishers[i][key].publish(Bool(data=value))

    def shutdown(self):
        super().shutdown()
        if self.record is not None:
            self.record.close()


def main():
    rclpy.init()
    node = None
    try:
        node = ArenaBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
