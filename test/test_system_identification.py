"""Recover known dynamics from an independent matrix-exponential simulator."""

from pathlib import Path
import sys
import unittest

import numpy as np
from scipy.linalg import expm

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from system_identification import TrajectoryBuffer, TrajectoryFitter, Window


def simulate(steps=120, dt=.025):
    times = np.arange(steps + 1) * dt
    tau, drag = np.array([4., 7., 10.]), np.array([.18, .3, .12])
    commands = np.column_stack([2*np.sin(times[:-1]*f) + np.cos(times[:-1]*f*.4)
                                for f in (4, 5, 6)])
    commands[:, 2] += 9.81
    states = [np.array([0., 0., 1., 1., -.5, .4, .2, -.3, .5])]
    for command in commands:
        state = states[-1].copy()
        for axis in range(3):
            generator = np.array([[0, 1, 0, 0], [0, -drag[axis], 1, 0],
                                  [0, 0, -tau[axis], tau[axis]*(command[axis] - (9.81 if axis == 2 else 0))],
                                  [0, 0, 0, 0]])
            indices = [axis, axis+3, axis+6]
            state[indices] = (expm(generator * dt) @ np.r_[state[indices], 1.])[:3]
        states.append(state)
    return Window(times, np.array(states)[:, :6], commands, np.ones(steps+1)), np.r_[tau, drag]


class IdentificationTest(unittest.TestCase):
    def test_defaults_accept_existing_fast_actuator_profiles_without_clipping(self):
        for tau in ([40., 40., 40.], [40.09837416, 40.21675029, 40.79816293]):
            fitter = TrajectoryFitter(initial_tau=tau)
            np.testing.assert_array_equal(fitter.parameters[:3], tau)
            self.assertTrue(np.all(fitter.parameters[:3] <= fitter.upper[:3]))

    def test_explicit_too_narrow_bounds_report_initial_tau_and_limits(self):
        with self.assertRaisesRegex(ValueError, r"initial_tau=\[40.0, 40.0, 40.0\].*tau=\[0.1, 30.0\]"):
            TrajectoryFitter(initial_tau=[40., 40., 40.], tau_max=30.)

    def test_recovers_tau_and_drag_with_unknown_initial_actuator_state(self):
        window, truth = simulate()
        fitter = TrajectoryFitter()
        result = fitter.fit(window)
        self.assertTrue(result["valid_axes"].all())
        np.testing.assert_allclose(result["parameters"], truth, atol=1e-5)
        self.assertLess(result["velocity_rmse"], 1e-6)

    def test_stationary_hover_does_not_update_unobservable_parameters(self):
        window, _ = simulate()
        window.observations[:] = 0.
        window.commands[:] = [0., 0., 9.81]
        fitter = TrajectoryFitter()
        initial = fitter.parameters.copy()
        result = fitter.fit(window)
        self.assertFalse(result["valid_axes"].any())
        np.testing.assert_array_equal(fitter.parameters, initial)

    def test_cancellation_preserves_parameters(self):
        window, _ = simulate()
        fitter = TrajectoryFitter()
        initial = fitter.parameters.copy()
        with self.assertRaisesRegex(RuntimeError, "left CMD mode"):
            fitter.fit(window, is_active=lambda: False)
        np.testing.assert_array_equal(fitter.parameters, initial)

    def test_command_delay_splits_intervals_without_using_future_commands(self):
        buffer = TrajectoryBuffer(sample_period=.04, command_delay=.03)
        for stamp in np.arange(0., 1.21, .04):
            buffer.add_state(float(stamp), [stamp, 0., 0., 1., 0., 0.])
            buffer.add_command(float(stamp), [stamp, 0., 9.81])
        window = buffer.window()
        self.assertIsNotNone(window)
        self.assertGreater(np.count_nonzero(window.measured == 0), 0)
        for time, command in zip(window.times[:-1], window.commands):
            self.assertLessEqual(command[0] + .03, time + 1e-10)
            self.assertLess(time - (command[0] + .03), .040001)

    def test_half_second_is_sufficient_without_a_fixed_step_count(self):
        for period in (.02, .025):
            with self.subTest(period=period):
                buffer = TrajectoryBuffer(sample_period=period, command_delay=0.)
                count = round(.5 / period)
                for index in range(count):
                    stamp = 100. + index * period
                    buffer.add_command(stamp, [1., 0., 9.81])
                    buffer.add_state(stamp, [stamp, 0., 0., 1., 0., 0.])
                self.assertIsNone(buffer.window())
                stamp = 100.5
                buffer.add_command(stamp, [1., 0., 9.81])
                buffer.add_state(stamp, [stamp, 0., 0., 1., 0., 0.])
                window = buffer.window()
                self.assertIsNotNone(window)
                self.assertAlmostEqual(window.times[-1] - window.times[0], .5)
                self.assertLess(len(window.commands), 120)
                # Once more history arrives, only the trailing half second is used.
                for index in range(1, count + 1):
                    stamp = 100.5 + index * period
                    buffer.add_command(stamp, [1., 0., 9.81])
                    buffer.add_state(stamp, [stamp, 0., 0., 1., 0., 0.])
                self.assertAlmostEqual(buffer.window().times[0], 100.5)

    def test_fitter_handles_variable_interval_counts(self):
        fitter = TrajectoryFitter()
        for steps in (25, 50):
            window, _ = simulate(steps=steps, dt=.5 / steps)
            result = fitter.fit(window)
            self.assertTrue(result["success"])
            self.assertEqual(result["predicted"].shape, (steps + 1, 9))
            self.assertLess(result["velocity_rmse"], 1e-5)

    def test_rejects_command_loss_and_odometry_gaps(self):
        for lost in ("command", "odometry"):
            buffer = TrajectoryBuffer(sample_period=.04, command_delay=0.)
            for index in range(51):
                stamp = index * .04
                if lost != "odometry" or index not in range(27, 42):
                    buffer.add_state(stamp, np.zeros(6))
                if lost != "command" or index < 30:
                    buffer.add_command(stamp, [0., 0., 9.81])
            self.assertIsNone(buffer.window(), lost)


if __name__ == "__main__":
    unittest.main()
