#!/usr/bin/env python3
"""Fit actual sent commands to measured trajectories and publish MPC dynamics."""

from concurrent.futures import ThreadPoolExecutor

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from quadrotor_msgs.msg import Command, BfctrlStatue
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from avoid_mpc.msg import DynamicsParameters

from system_identification import TrajectoryBuffer, TrajectoryFitter


class SystemIdentificationNode(Node):
    def __init__(self):
        super().__init__("system_identification")
        param = lambda name, default: self.declare_parameter(name, default).value
        self.world_frame = param("world_frame", "world")
        self.velocity_frame = param("odom_velocity_frame", "world")
        if self.velocity_frame not in ("world", "body"):
            raise ValueError("odom_velocity_frame must be world or body")
        self.buffer = TrajectoryBuffer(
            sample_period=param("sample_period", .02),
            command_delay=param("command_delay", .03), command_timeout=param("command_timeout", .2),
            max_sample_gap=param("max_sample_gap", .1), min_duration=param("min_window_duration", .5))
        self.fitter = TrajectoryFitter(
            initial_tau=param("initial_tau", [6., 6., 12.]),
            initial_drag=param("initial_drag", [.033, .033, .033]),
            tau_min=param("tau_min", .1), tau_max=param("tau_max", 100.),
            drag_max=param("drag_max", 3.), position_scale=param("position_scale", .1),
            velocity_scale=param("velocity_scale", .2),
            min_command_std=param("min_command_std", .2),
            min_velocity_rms=param("min_velocity_rms", .2),
            min_sensitivity=param("min_sensitivity", .01),
            max_position_rmse=param("max_position_rmse", .5),
            max_velocity_rmse=param("max_velocity_rmse", .5),
            max_evaluations=param("max_evaluations", 25))
        self.data_timeout = param("data_timeout", .3)
        self.status_timeout = param("status_timeout", .5)
        fit_period = param("fit_period", .5)
        if not self.world_frame or not all(np.isfinite(v) and v > 0 for v in
                                           (self.data_timeout, self.status_timeout, fit_period)):
            raise ValueError("invalid frame, data_timeout or fit_period")
        self.publisher = self.create_publisher(DynamicsParameters, "~/parameters", 10)
        self.predicted = self.create_publisher(Path, "~/predicted_path", 1)
        self.actual = self.create_publisher(Path, "~/actual_path", 1)
        self.status = self.create_publisher(DiagnosticArray, "~/status", 10)
        self.create_subscription(Command, param("command_topic", "/bfctrl/cmd"),
                                 self.command_callback, qos_profile_sensor_data)
        self.create_subscription(Odometry, param("odom_topic", "/bfctrl/local_odom"),
                                 self.odom_callback, qos_profile_sensor_data)
        self.create_subscription(BfctrlStatue, param("status_topic", "/bfctrl/statue"),
                                 self.status_callback, qos_profile_sensor_data)
        self.cmd_mode = False
        self.mode_start = float("inf")
        self.status_stamp = float("-inf")
        self.generation = 0
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.last_fit_stamp = None
        self.last_clock = self.get_clock().now().nanoseconds * 1e-9
        self.fit_period = fit_period
        self.next_fit_time = 0.
        self.create_timer(min(.05, fit_period), self.fit_callback)
        self.get_logger().info("CasADi trajectory identification ready; tau/drag are world-axis rates (1/s)")

    @staticmethod
    def stamp_seconds(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def check_clock(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now < self.last_clock:
            self.reset_window()
            self.cmd_mode = False
            self.status_stamp = float("-inf")
        self.last_clock = now
        return now

    def reset_window(self):
        self.buffer.clear()
        self.last_fit_stamp = None
        self.next_fit_time = 0.
        self.generation += 1

    def in_cmd_mode(self, now=None):
        if now is None:
            now = self.get_clock().now().nanoseconds * 1e-9
        return self.cmd_mode and 0 <= now - self.status_stamp <= self.status_timeout

    def status_callback(self, msg):
        now = self.check_clock()
        stamp = self.stamp_seconds(msg.header.stamp)
        if stamp < self.status_stamp:
            return
        active = (msg.status == BfctrlStatue.BFCTRL_STATUS_CMD
                  and 0 <= now - stamp <= self.status_timeout)
        if active != self.in_cmd_mode(now):
            self.reset_window()
            self.mode_start = stamp if active else float("inf")
        self.cmd_mode, self.status_stamp = active, stamp

    def command_callback(self, msg):
        now = self.check_clock()
        if not self.in_cmd_mode(now):
            self.reset_window()
            return
        if self.stamp_seconds(msg.header.stamp) < self.mode_start:
            return
        if msg.mode != Command.ACCELERATION_MODE:
            self.reset_window()
            return
        # Header time is when MPC actually sent this command, not reception time.
        self.buffer.add_command(self.stamp_seconds(msg.header.stamp),
                                [msg.acceleration.x, msg.acceleration.y, msg.acceleration.z])

    def odom_callback(self, msg):
        now = self.check_clock()
        if not self.in_cmd_mode(now) or self.stamp_seconds(msg.header.stamp) < self.mode_start:
            return
        if msg.header.frame_id != self.world_frame:
            self.get_logger().warning(
                f"Ignoring odometry frame '{msg.header.frame_id}'; expected '{self.world_frame}'",
                throttle_duration_sec=5.)
            self.reset_window()
            return
        p, v = msg.pose.pose.position, msg.twist.twist.linear
        velocity = np.array([v.x, v.y, v.z])
        if self.velocity_frame == "body":
            q = msg.pose.pose.orientation
            quat = np.array([q.x, q.y, q.z, q.w])
            norm = np.linalg.norm(quat)
            if not np.isfinite(norm) or norm < 1e-6:
                return
            x, y, z, w = quat / norm
            rotation = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                                 [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                                 [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
            velocity = rotation @ velocity
        self.buffer.add_state(self.stamp_seconds(msg.header.stamp), np.r_[[p.x, p.y, p.z], velocity])

    def fit_callback(self):
        now = self.check_clock()
        if not self.in_cmd_mode(now):
            self.reset_window()
            self.publish_status("waiting for fresh BFCTRL_STATUS_CMD status")
            return
        if self.pending is not None:
            future, window, generation = self.pending
            if not future.done():
                return
            self.pending = None
            try:
                result = future.result()
            except (ValueError, RuntimeError, np.linalg.LinAlgError) as error:
                self.publish_status(f"fit rejected: {error}")
                return
            if generation == self.generation and 0 <= now - window.times[-1] <= self.data_timeout:
                self.publish_result(window, result)
        if now < self.next_fit_time:
            return
        if (not self.buffer.states or not self.buffer.commands
                or not 0 <= now - self.buffer.states[-1][0] <= self.data_timeout
                or not -self.buffer.delay <= now - self.buffer.commands[-1][0] <= self.data_timeout):
            self.publish_status("waiting for fresh commands and odometry")
            return
        window = self.buffer.window()
        if window is None or window.times[-1] == self.last_fit_stamp:
            self.publish_status("waiting for a complete continuous trajectory window")
            return
        self.last_fit_stamp = window.times[-1]
        self.next_fit_time = now + self.fit_period
        generation = self.generation
        future = self.worker.submit(self.fitter.fit, window,
                                     lambda: generation == self.generation and self.in_cmd_mode()
                                     and 0 <= self.get_clock().now().nanoseconds * 1e-9 - window.times[-1]
                                     <= self.data_timeout)
        self.pending = (future, window, generation)

    def publish_result(self, window, result):
        self.publish_path(self.predicted, window.times, result["predicted"])
        self.publish_path(self.actual, window.times, window.observations)
        if np.any(result["valid_axes"]):
            msg = DynamicsParameters()
            msg.header.frame_id = self.world_frame
            # Timestamp the latest measurement; consumer rejects delayed results.
            msg.header.stamp = self.ros_stamp(window.times[-1])
            msg.tau = result["parameters"][:3].tolist()
            msg.drag = result["parameters"][3:].tolist()
            msg.valid_axes = result["valid_axes"].tolist()
            msg.position_rmse = result["position_rmse"]
            msg.velocity_rmse = result["velocity_rmse"]
            self.publisher.publish(msg)
        self.publish_status("fit accepted" if np.any(result["valid_axes"]) else
                            "fit rejected or insufficient axis excitation", result)

    def destroy_node(self):
        self.cmd_mode = False
        self.generation += 1
        self.worker.shutdown(wait=True, cancel_futures=True)
        return super().destroy_node()

    @staticmethod
    def ros_stamp(seconds):
        return rclpy.time.Time(nanoseconds=int(round(seconds * 1e9))).to_msg()

    def publish_path(self, publisher, times, states):
        path = Path()
        path.header.frame_id = self.world_frame
        path.header.stamp = self.ros_stamp(times[-1])
        for time, state in zip(times, states):
            pose = PoseStamped()
            pose.header.frame_id = self.world_frame
            pose.header.stamp = self.ros_stamp(time)
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = state[:3].tolist()
            pose.pose.orientation.w = 1.
            path.poses.append(pose)
        publisher.publish(path)

    def publish_status(self, message, result=None):
        status = DiagnosticStatus()
        status.name = self.get_fully_qualified_name()
        status.level = DiagnosticStatus.OK if message == "fit accepted" else DiagnosticStatus.WARN
        status.message = message
        if result is not None:
            for key in ("parameters", "valid_axes", "position_rmse", "velocity_rmse"):
                status.values.append(KeyValue(key=key, value=str(result[key])))
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [status]
        self.status.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SystemIdentificationNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
