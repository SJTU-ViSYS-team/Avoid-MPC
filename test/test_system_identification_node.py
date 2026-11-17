"""The controller's CMD status gates every identification input and result."""

from concurrent.futures import Future
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import Mock

import rclpy
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import BfctrlStatue, Command
from avoid_mpc.msg import DynamicsParameters

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from system_identification_node import SystemIdentificationNode
from test_system_identification import simulate


class CmdGateTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = SystemIdentificationNode()
        self.now = 100.
        clock = Mock()
        clock.now.side_effect = lambda: rclpy.time.Time(nanoseconds=int(self.now*1e9))
        self.node.get_clock = lambda: clock
        self.node.last_clock = self.now

    def tearDown(self):
        self.node.destroy_node()

    def status(self, mode, age=0.):
        msg = BfctrlStatue()
        msg.header.stamp = self.node.ros_stamp(self.now-age)
        msg.status = mode
        self.node.status_callback(msg)

    def inputs(self):
        command = Command()
        command.header.stamp = self.node.ros_stamp(self.now)
        command.mode = Command.ACCELERATION_MODE
        command.acceleration.z = 9.81
        self.node.command_callback(command)
        odom = Odometry()
        odom.header.stamp = command.header.stamp
        odom.header.frame_id = "world"
        self.node.odom_callback(odom)

    def test_only_cmd_collects_data(self):
        for mode in (BfctrlStatue.BFCTRL_STATUS_INIT, BfctrlStatue.BFCTRL_STATUS_MANUAL,
                     BfctrlStatue.BFCTRL_STATUS_TAKEOFF, BfctrlStatue.BFCTRL_STATUS_HOVER,
                     BfctrlStatue.BFCTRL_STATUS_LAND, BfctrlStatue.BFCTRL_STATUS_WAITINGCMD):
            self.status(mode)
            self.inputs()
            self.assertEqual(len(self.node.buffer.commands), 0)
            self.assertEqual(len(self.node.buffer.states), 0)
        self.status(BfctrlStatue.BFCTRL_STATUS_CMD)
        self.inputs()
        self.assertEqual(len(self.node.buffer.commands), 1)
        self.assertEqual(len(self.node.buffer.states), 1)
        self.status(BfctrlStatue.BFCTRL_STATUS_HOVER)
        self.assertEqual(len(self.node.buffer.commands), 0)
        self.assertEqual(len(self.node.buffer.states), 0)

    def test_status_timeout_and_clock_reset_require_new_cmd_status(self):
        self.status(BfctrlStatue.BFCTRL_STATUS_CMD)
        self.inputs()
        self.now += 1.
        self.inputs()
        self.assertEqual(len(self.node.buffer.commands), 0)
        self.status(BfctrlStatue.BFCTRL_STATUS_CMD)
        self.inputs()
        self.assertEqual(len(self.node.buffer.commands), 1)
        self.now = 50.
        self.inputs()
        self.assertFalse(self.node.in_cmd_mode())
        self.assertEqual(len(self.node.buffer.commands), 0)

    def test_exit_invalidates_inflight_fit_and_blocks_result_publication(self):
        self.status(BfctrlStatue.BFCTRL_STATUS_CMD)
        generation = self.node.generation
        future = Future()
        self.node.pending = (future, None, generation)
        self.node.publish_result = Mock()
        self.status(BfctrlStatue.BFCTRL_STATUS_LAND)
        self.assertNotEqual(self.node.generation, generation)
        self.node.fit_callback()
        self.node.publish_result.assert_not_called()

    def test_completed_fit_publishes_typed_parameters_on_ros_topic(self):
        self.status(BfctrlStatue.BFCTRL_STATUS_CMD)
        window, truth = simulate()
        result = self.node.fitter.fit(window)
        window.times += self.now - window.times[-1]
        listener = rclpy.create_node("identification_test_listener")
        received = []
        listener.create_subscription(DynamicsParameters, "/system_identification/parameters",
                                     received.append, 10)
        try:
            deadline = time.monotonic() + 2.
            while self.node.publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
                rclpy.spin_once(listener, timeout_sec=.01)
            self.assertGreater(self.node.publisher.get_subscription_count(), 0)
            future = Future()
            future.set_result(result)
            self.node.pending = (future, window, self.node.generation)
            self.node.fit_callback()
            deadline = time.monotonic() + 2.
            while not received and time.monotonic() < deadline:
                rclpy.spin_once(listener, timeout_sec=.01)
            self.assertEqual(len(received), 1)
            self.assertEqual(received[0].header.frame_id, "world")
            self.assertEqual(list(received[0].valid_axes), [True, True, True])
            for actual, expected in zip(list(received[0].tau) + list(received[0].drag), truth):
                self.assertAlmostEqual(actual, expected, places=5)
        finally:
            listener.destroy_node()


if __name__ == "__main__":
    unittest.main()
