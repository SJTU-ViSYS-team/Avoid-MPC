import argparse
import os
import shutil
import subprocess
import time
from pathlib import Path

import casadi as ca
import numpy as np
import yaml


COST_STATE_NAMES = ("px", "py", "pz", "vx", "vy", "vz")
Q_UPPER_TRIANGLE = tuple(
    (row, col)
    for row in range(len(COST_STATE_NAMES))
    for col in range(row, len(COST_STATE_NAMES))
)
Q_COEFF_NAMES = tuple(
    f"Q_{COST_STATE_NAMES[row]}_{COST_STATE_NAMES[col]}"
    for row, col in Q_UPPER_TRIANGLE
)
LINEAR_COEFF_NAMES = tuple(f"g_{name}" for name in COST_STATE_NAMES)
COST_COEFF_NAMES = Q_COEFF_NAMES + LINEAR_COEFF_NAMES + ("B",)
COST_COEFF_DIM = len(COST_COEFF_NAMES)
Q_COEFF_DIM = len(Q_COEFF_NAMES)
LINEAR_COEFF_DIM = len(LINEAR_COEFF_NAMES)


class high_lvl_mpc:
    """High-level quadrotor MPC minimizing a learned collision cost."""

    def __init__(self, T, dt, so_path="./nmpc.so", use_drag_coefficient=False,
                 horizon_steps=None):
        self.so_path = so_path
        self._T = T
        self._dt = dt
        self._N = int(self._T / self._dt) if horizon_steps is None else horizon_steps
        self._gz = 9.81
        # Keep the obstacle penalty strongest at the first predicted step and
        # decay it smoothly over the prediction horizon.  With this normalized
        # rate the final step has approximately exp(-1) of the initial weight.
        self._collision_cost_decay = 0.0 / self._N

        # state: px, py, pz, vx, vy, vz, ax, ay, az
        self._s_dim = 9
        # control: ax_cmd, ay_cmd, az_cmd
        self._u_dim = 3
        self._coeff_dim = COST_COEFF_DIM
        self._weights_dim = self._s_dim * 2 + self._u_dim + 1
        self._initDynamics(use_drag_coefficient)

    def _initDynamics(self, use_drag_coefficient=False):
        px, py, pz = ca.SX.sym("px"), ca.SX.sym("py"), ca.SX.sym("pz")
        vx, vy, vz = ca.SX.sym("vx"), ca.SX.sym("vy"), ca.SX.sym("vz")
        ax, ay, az = ca.SX.sym("ax"), ca.SX.sym("ay"), ca.SX.sym("az")
        self._x = ca.vertcat(px, py, pz, vx, vy, vz, ax, ay, az)

        ax_cmd, ay_cmd, az_cmd = (
            ca.SX.sym("ax_cmd"),
            ca.SX.sym("ay_cmd"),
            ca.SX.sym("az_cmd"),
        )
        self._u = ca.vertcat(ax_cmd, ay_cmd, az_cmd)

        p_dim = (
            self._s_dim
            + self._s_dim * self._N
            + self._coeff_dim * self._N
            + self._s_dim
            + self._u_dim * 2
            + self._weights_dim
        )
        P = ca.SX.sym("P", p_dim)

        gain_start_index = -self._u_dim * 2 - self._weights_dim
        tau_start_index = gain_start_index + self._u_dim
        gain = P[gain_start_index: gain_start_index + self._u_dim]
        tau = P[tau_start_index: tau_start_index + self._u_dim]

        if use_drag_coefficient:
            air_drag = 0.033 * ca.vertcat(vx, vy, vz)
        else:
            air_drag = ca.vertcat(0, 0, 0)

        x_dot = ca.vertcat(
            vx,
            vy,
            vz,
            ax - air_drag[0],
            ay - air_drag[1],
            az - air_drag[2],
            (ax_cmd - ax) * tau[0],
            (ay_cmd - ay) * tau[1],
            (az_cmd - self._gz - az) * tau[2],
        )
        self.f = ca.Function(
            "f",
            [self._x, self._u, tau, gain],
            [x_dot],
            ["x", "u", "tau", "gain"],
            ["ode"],
        )

        F = self.sys_dynamics(self._dt)
        X = ca.SX.sym("X", self._s_dim, self._N + 1)
        U = ca.SX.sym("U", self._u_dim, self._N)

        self.init_pose = P[0: self._s_dim]
        self.ref_traj = P[self._s_dim: self._s_dim + self._s_dim * self._N]
        coeff_start_index = self._s_dim + self._s_dim * self._N
        coeff_size = self._coeff_dim * self._N
        self.cost_coeffs = P[coeff_start_index: coeff_start_index + coeff_size]
        target_start_index = coeff_start_index + coeff_size
        self.target = P[target_start_index: target_start_index + self._s_dim]

        weights = P[-self._weights_dim:]
        self._Q_goal = ca.diag(weights[0: self._s_dim])
        self._Q_pen = ca.diag(weights[self._s_dim: self._s_dim * 2])
        self._Q_u = ca.diag(weights[self._s_dim * 2: self._s_dim * 2 + self._u_dim])
        self.collision_cost_weight = weights[-1]

        self.nlp_w = [X[:, 0]]
        self.nlp_g = [X[:, 0] - P[0: self._s_dim]]
        self.mpc_obj = 0
        fMap = F.map(self._N, "openmp")
        X_next = fMap(X[:, : self._N], U, tau, gain)
        for k in range(self._N):
            self.nlp_w += [U[:, k]]
            ref_index = self._s_dim * k
            x_target = self.ref_traj[ref_index: ref_index + self._s_dim]
            if k >= self._N - 1:
                delta_s_k = X[:, k + 1] - self.target
                cost_goal_k = delta_s_k.T @ self._Q_goal @ delta_s_k
                cost_gap_k = 0
            else:
                delta_p_k = X[:, k + 1] - x_target
                cost_goal_k = 0
                cost_gap_k = delta_p_k.T @ self._Q_pen @ delta_p_k

            coeff_index = self._coeff_dim * k
            coeff = self.cost_coeffs[coeff_index: coeff_index + self._coeff_dim]
            predicted_collision_cost = self.eval_collision_cost(
                X[0:3, k + 1] - x_target[0:3], X[3:6, k + 1], coeff
            )
            collision_step_weight = self.collision_cost_weight * ca.exp(
                -self._collision_cost_decay * k
            )
            cost_collision_k = collision_step_weight * predicted_collision_cost

            delta_u_k = U[:, k] - [0, 0, self._gz]
            cost_u_k = delta_u_k.T @ self._Q_u @ delta_u_k
            self.mpc_obj += (
                cost_goal_k + cost_u_k + cost_gap_k + cost_collision_k
            )

            self.nlp_w += [X[:, k + 1]]
            self.nlp_g += [X_next[:, k] - X[:, k + 1]]

        self.nlp_dict = {
            "f": self.mpc_obj,
            "x": ca.vertcat(*self.nlp_w),
            "p": P,
            "g": ca.vertcat(*self.nlp_g),
        }
        self.ipopt_options = {
            "verbose": False,
            "ipopt.tol": 1e-4,
            "ipopt.acceptable_tol": 1e-8,
            "ipopt.max_iter": 100,
            "ipopt.warm_start_init_point": "yes",
            "ipopt.print_level": 0,
            "print_time": False,
        }
        self.solver = ca.nlpsol("solver", "ipopt", self.nlp_dict, self.ipopt_options)

    def eval_collision_cost(self, position, velocity, coeff):
        """Evaluate x.T @ Q @ x + g.T @ x + B."""
        state = ca.vertcat(position, velocity)
        cost = coeff[-1]
        for index, (row, col) in enumerate(Q_UPPER_TRIANGLE):
            multiplier = 1 if row == col else 2
            cost += multiplier * coeff[index] * state[row] * state[col]
        cost += ca.dot(
            coeff[Q_COEFF_DIM : Q_COEFF_DIM + LINEAR_COEFF_DIM], state
        )
        return cost

    def GenenateSoDescription(self):
        base_path = os.path.join(os.path.dirname(self.so_path), "description")
        os.makedirs(base_path, exist_ok=True)
        folder_name = self.so_path.split("/")[-1].split(".")[0]
        folder_path = os.path.join(base_path, folder_name)
        os.makedirs(folder_path, exist_ok=True)
        with open(os.path.join(folder_path, "description.yaml"), "w") as f:
            yaml.dump(
                {
                    "date": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime()),
                    "s_dim": self._s_dim,
                    "u_dim": self._u_dim,
                    "coeff_dim": self._coeff_dim,
                    "weights_dim": self._weights_dim,
                    "T": self._T,
                    "dt": self._dt,
                    "N": self._N,
                    "parameter_layout": (
                        f"init_state + ref_state[N] + "
                        f"cost_coeff[{self._coeff_dim}*N] + target_state + "
                        f"gains[{self._u_dim}] + tau[{self._u_dim}] + "
                        f"weights[{self._weights_dim}]"
                    ),
                    "cost_coeff_names": list(COST_COEFF_NAMES),
                    "hard_constraint": None,
                    "stage_cost": (
                        "collision_cost_weight * exp(-k/(N-1)) * "
                        "(x^T Q x + g^T x + B), where "
                        "x=[position-reference_waypoint, velocity]"
                    ),
                    "collision_cost_weight_schedule": (
                        "collision_cost_weight * exp(-k/(N-1)); "
                        "k=0..N-1"
                    ),
                },
                f,
            )
        shutil.copy2(__file__, folder_path)

    def GenerateC(self):
        so_path_folder = os.path.dirname(self.so_path)
        os.makedirs(so_path_folder, exist_ok=True)
        self.solver = ca.nlpsol("solver", "ipopt", self.nlp_dict, self.ipopt_options)
        print("Generating shared c file........")
        cname = self.solver.generate_dependencies("nmpc_v0.c")
        print("Generating shared library........")
        subprocess.run(
            ["gcc", "-fPIC", "-shared", "-O3", cname, "-o", self.so_path],
            check=True,
        )
        self.solver = ca.nlpsol("solver", "ipopt", self.so_path, self.ipopt_options)
        Path(cname).unlink()
        print("Generating description file........")
        self.GenenateSoDescription()
        print("Done")

    def solve(
        self, ref_states, gain, tau, weights, nlp_w0, lbw, ubw, lbg, ubg
    ):
        self.sol = self.solver(
            x0=nlp_w0,
            lbx=lbw,
            ubx=ubw,
            p=ref_states + gain + tau + weights,
            lbg=lbg,
            ubg=ubg,
        )
        sol_x0 = self.sol["x"].full()
        opt_u = sol_x0[self._s_dim: self._s_dim + self._u_dim]
        nlp_w0 = sol_x0
        x0_array = np.reshape(
            sol_x0[: -self._s_dim], newshape=(-1, self._s_dim + self._u_dim)
        )
        return opt_u, x0_array, nlp_w0

    def sys_dynamics(self, dt):
        M = 4
        DT = dt / M
        X0 = ca.SX.sym("X", self._s_dim)
        U = ca.SX.sym("U", self._u_dim)
        tau = ca.SX.sym("tau", self._u_dim)
        gain = ca.SX.sym("gain", self._u_dim)
        X = X0
        for _ in range(M):
            k1 = DT * self.f(X, U, tau, gain)
            k2 = DT * self.f(X + 0.5 * k1, U, tau, gain)
            k3 = DT * self.f(X + 0.5 * k2, U, tau, gain)
            k4 = DT * self.f(X + k3, U, tau, gain)
            X = X + (k1 + 2 * k2 + 2 * k3 + k4) / 6
        return ca.Function("F", [X0, U, tau, gain], [X])


def read_params_from_yaml(yaml_path):
    weights = []
    tau = []
    gain = []
    with open(yaml_path, "r") as f:
        files = yaml.load(f, Loader=yaml.FullLoader)
        if "avoid_mpc" in files:
            files = files["avoid_mpc"]["ros__parameters"]

    for name in (
        "goal_p_x",
        "goal_p_y",
        "goal_p_z",
        "goal_v_x",
        "goal_v_y",
        "goal_v_z",
        "goal_a_x",
        "goal_a_y",
        "goal_a_z",
        "path_p_x",
        "path_p_y",
        "path_p_z",
        "path_v_x",
        "path_v_y",
        "path_v_z",
        "path_a_x",
        "path_a_y",
        "path_a_z",
        "u_a_x",
        "u_a_y",
        "u_a_z",
        "collision_cost_weight",
    ):
        weights.append(files[name])
    for name in ("tau_a_x", "tau_a_y", "tau_a_z"):
        tau.append(files[name])
    for name in ("gain_a_x", "gain_a_y", "gain_a_z"):
        gain.append(files[name])

    use_drag_coefficient = int(files["use_drag_coefficient"]) == 1
    return (
        weights,
        tau,
        gain,
        files["mpc_N"] * files["mpc_dt"],
        files["mpc_dt"],
        use_drag_coefficient,
        files["mpc_max_iter"],
    )

def build_parser():
    parser = argparse.ArgumentParser(
        description="Generate CasADi obstacle MPC."
    )
    parser.add_argument(
        "--yaml",
        default=os.path.join(os.path.dirname(__file__), "../config", "mpc_parameters.yaml"),
    )
    parser.add_argument(
        "--so",
        default=os.path.join(
            os.path.dirname(__file__), "../so", "mpc_collision_cost_v1.so"
        ),
    )
    parser.add_argument("--no_generate_so", action="store_true")
    return parser


if __name__ == "__main__":
    args = build_parser().parse_args()
    (
        weights,
        tau,
        gain,
        mpc_T,
        mpc_dt,
        use_drag_coefficient,
        _max_iter_num,
    ) = read_params_from_yaml(args.yaml)

    if not args.no_generate_so:
        mpc = high_lvl_mpc(mpc_T, mpc_dt, args.so, use_drag_coefficient,
                           horizon_steps=round(mpc_T / mpc_dt))
        mpc.GenerateC()
