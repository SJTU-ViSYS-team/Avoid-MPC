"""ROS-independent command alignment and differentiable trajectory fitting."""

from collections import deque
from dataclasses import dataclass

import casadi as ca
import numpy as np
from scipy.optimize import least_squares

from mpc_dynamics import rk4_dynamics


@dataclass
class Window:
    times: np.ndarray
    observations: np.ndarray  # (steps+1, 6), world p/v
    commands: np.ndarray     # (steps, 3), includes gravity
    measured: np.ndarray     # real odometry observations, excludes interpolation


class TrajectoryBuffer:
    def __init__(self, sample_period=0.02, command_delay=0.03,
                 command_timeout=0.2, max_sample_gap=0.1, min_duration=0.5):
        if not all(np.isfinite(v) and v > 0 for v in
                                (sample_period, command_timeout, max_sample_gap, min_duration)):
            raise ValueError("invalid trajectory buffer configuration")
        if not np.isfinite(command_delay) or command_delay < 0:
            raise ValueError("command_delay must be finite and nonnegative")
        self.sample_period = sample_period
        self.delay, self.timeout = command_delay, command_timeout
        self.max_gap, self.min_duration = max_sample_gap, min_duration
        self.commands = deque(maxlen=10000)
        self.states = deque(maxlen=10000)

    def clear(self):
        self.commands.clear()
        self.states.clear()

    def add_command(self, stamp, command):
        command = np.asarray(command, dtype=float)
        if command.shape != (3,) or not np.isfinite(command).all() or not np.isfinite(stamp):
            return False
        stamp += self.delay
        if self.commands and stamp <= self.commands[-1][0]:
            return False
        self.commands.append((stamp, command.copy()))
        return True

    def add_state(self, stamp, pv):
        pv = np.asarray(pv, dtype=float)
        if pv.shape != (6,) or not np.isfinite(pv).all() or not np.isfinite(stamp):
            return False
        if self.states and stamp - self.states[-1][0] < self.sample_period * 0.9:
            return False
        self.states.append((stamp, pv.copy()))
        return True

    def window(self):
        if len(self.states) < 3 or len(self.commands) < 2:
            return None
        state_times = np.array([item[0] for item in self.states])
        command_times = np.array([item[0] for item in self.commands])
        end = state_times[-1]
        available_begin = max(state_times[0], command_times[0])
        if end - available_begin < self.min_duration - 1e-9:
            return None
        begin = max(available_begin, end - self.min_duration)
        # Split exactly at delayed command changes: no averaging of sent commands.
        times = np.unique(np.concatenate(([begin], state_times[state_times >= begin],
                                           command_times[(command_times >= begin) & (command_times < end)])))
        first = max(0, np.searchsorted(state_times, times[0], side="right") - 1)
        if np.max(np.diff(state_times[first:])) > self.max_gap:
            return None
        indices = np.searchsorted(command_times, times[:-1], side="right") - 1
        # The command must stay fresh through the entire interval.
        if np.any(times[1:] - command_times[indices] > self.timeout):
            return None
        values = np.array([item[1] for item in self.states])
        pv = np.column_stack([np.interp(times, state_times, values[:, axis]) for axis in range(6)])
        measured = np.isin(times, state_times).astype(float)
        if measured.sum() < 10:
            return None
        commands = np.array([self.commands[i][1] for i in indices])
        return Window(times, pv, commands, measured)


class TrajectoryFitter:
    def __init__(self, initial_tau=(6., 6., 12.), initial_drag=(.033, .033, .033),
                 tau_min=.1, tau_max=100., drag_max=3., position_scale=.1,
                 velocity_scale=.2, min_command_std=.2, min_velocity_rms=.2,
                 min_sensitivity=.01, max_position_rmse=.5, max_velocity_rmse=.5,
                 max_evaluations=25):
        self.parameters = np.r_[initial_tau, initial_drag].astype(float)
        self.lower = np.r_[np.full(3, tau_min), np.zeros(3), np.full(3, -40.)]
        self.upper = np.r_[np.full(3, tau_max), np.full(3, drag_max), np.full(3, 40.)]
        positive = (tau_min, tau_max, drag_max, position_scale, velocity_scale,
                    min_sensitivity, max_position_rmse, max_velocity_rmse)
        if (max_evaluations < 1 or not all(np.isfinite(v) and v > 0 for v in positive)
                or tau_min >= tau_max or self.parameters.shape != (6,)
                or not np.isfinite(self.parameters).all()
                or not np.isfinite([min_command_std, min_velocity_rms]).all()
                or min(min_command_std, min_velocity_rms) < 0):
            raise ValueError("invalid identification bounds, initial parameters or scales")
        if (np.any(self.parameters < self.lower[:6])
                or np.any(self.parameters > self.upper[:6])):
            raise ValueError(
                f"initial_tau={self.parameters[:3].tolist()} and initial_drag={self.parameters[3:].tolist()} "
                f"must be within tau=[{tau_min}, {tau_max}] and drag=[0, {drag_max}]")
        self.min_command_std, self.min_velocity_rms = min_command_std, min_velocity_rms
        self.min_sensitivity = min_sensitivity
        self.max_position_rmse, self.max_velocity_rmse = max_position_rmse, max_velocity_rmse
        self.max_evaluations = max_evaluations
        self.scales = np.array([position_scale] * 3 + [velocity_scale] * 3)
        self.graph = None
        self.graph_steps = 0

    def build_graph(self, steps):
        # a_0 is a nuisance variable. Fit it with the physical parameters rather
        # than differentiating noisy velocities or treating net IMU acceleration
        # as actuator acceleration (a - D v is the measured acceleration).
        theta = ca.MX.sym("theta", 9)
        initial_pv = ca.MX.sym("initial_pv", 6)
        commands = ca.MX.sym("commands", 3, steps)
        durations = ca.MX.sym("durations", steps)
        observations = ca.MX.sym("observations", 6, steps)
        measured = ca.MX.sym("measured", steps)
        x, u, tau, drag = (ca.SX.sym("x", 9), ca.SX.sym("u", 3),
                           ca.SX.sym("tau", 3), ca.SX.sym("drag", 3))
        dt = ca.SX.sym("dt")
        step = ca.Function("identification_step", [x, u, tau, drag, dt],
                           [rk4_dynamics(x, u, tau, drag, dt)])
        state = ca.vertcat(initial_pv, theta[6:9])
        predicted, residuals = [], []
        for k in range(steps):
            state = step(state, commands[:, k], theta[:3], theta[3:6], durations[k])
            predicted.append(state)
            residuals.append((state[:6] - observations[:, k]) / self.scales * measured[k])
        residual = ca.vertcat(*residuals)
        args = [theta, initial_pv, commands, durations, observations, measured]
        self.graph = ca.Function("trajectory_residual", args,
                                 [residual, ca.jacobian(residual, theta), ca.horzcat(*predicted)])
        self.graph_steps = steps

    def fit(self, window, is_active=lambda: True):
        observations = window.observations
        durations = np.diff(window.times)
        if self.graph_steps != len(durations):
            self.build_graph(len(durations))
        net_accel = (observations[1, 3:] - observations[0, 3:]) / durations[0]
        a0 = np.clip(net_accel + self.parameters[3:] * observations[0, 3:], -39., 39.)
        initial = np.r_[self.parameters, a0]
        args = (observations[0], window.commands.T, durations,
                observations[1:].T, window.measured[1:])
        cache = {}

        def evaluate(theta):
            if not is_active():
                raise RuntimeError("identification stopped: controller left CMD mode")
            if "theta" not in cache or not np.array_equal(theta, cache["theta"]):
                cache["theta"] = theta.copy()
                cache["values"] = tuple(np.array(v) for v in self.graph(theta, *args))
            return cache["values"]

        result = least_squares(lambda theta: evaluate(theta)[0].ravel(), initial,
                               jac=lambda theta: evaluate(theta)[1],
                               bounds=(self.lower, self.upper), x_scale="jac",
                               loss="soft_l1", max_nfev=self.max_evaluations)
        residual, jacobian, trajectory = evaluate(result.x)
        predicted = np.vstack((np.r_[observations[0], result.x[6:]], trajectory.T))
        actual_mask = window.measured.astype(bool)
        errors = predicted[actual_mask, :6] - observations[actual_mask]
        position_rmse = float(np.sqrt(np.mean(errors[:, :3] ** 2)))
        velocity_rmse = float(np.sqrt(np.mean(errors[:, 3:] ** 2)))
        valid = np.zeros(3, dtype=bool)
        good_fit = (result.success and np.isfinite(result.x).all()
                    and position_rmse <= self.max_position_rmse
                    and velocity_rmse <= self.max_velocity_rmse)
        if not is_active():
            raise RuntimeError("identification stopped: controller left CMD mode")
        for axis in range(3):
            # Eliminate a_0 sensitivity before assessing tau/drag observability.
            nuisance = jacobian[:, axis + 6:axis + 7]
            physical = jacobian[:, [axis, axis + 3]] * np.array([10., 1.])
            physical -= nuisance @ np.linalg.lstsq(nuisance, physical, rcond=None)[0]
            sensitivity = np.linalg.svd(physical, compute_uv=False)[-1] / np.sqrt(len(residual))
            valid[axis] = (good_fit and sensitivity >= self.min_sensitivity
                           and np.std(window.commands[:, axis]) >= self.min_command_std
                           and np.sqrt(np.mean(observations[:, axis + 3] ** 2)) >= self.min_velocity_rms)
        for axis in np.flatnonzero(valid):
            self.parameters[[axis, axis + 3]] = result.x[[axis, axis + 3]]
        return dict(parameters=self.parameters.copy(), valid_axes=valid,
                    position_rmse=position_rmse, velocity_rmse=velocity_rmse,
                    predicted=predicted, success=bool(good_fit))
