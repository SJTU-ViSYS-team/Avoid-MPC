import argparse
import os
import shutil
import subprocess
import time
from pathlib import Path

import casadi as ca
import numpy as np
import yaml


QUADRATIC_COEFF_NAMES = (
    "a2x",
    "a1x",
    "a2y",
    "a1y",
    "a2z",
    "a1z",
    "bp",
    "a2vx",
    "a1vx",
    "a2vy",
    "a1vy",
    "a2vz",
    "a1vz",
    "bv",
    "axy",
    "axz",
    "ayz",
    "axvx",
    "axvy",
    "axvz",
    "ayvx",
    "ayvy",
    "ayvz",
    "azvx",
    "azvy",
    "azvz",
    "avxvy",
    "avxvz",
    "avyvz",
)


class high_lvl_mpc:
    """High-level quadrotor MPC using NN-predicted collision-cost coefficients."""

    def __init__(self, T, dt, so_path="./nmpc.so", use_drag_coefficient=False):
        self.so_path = so_path
        self._T = T
        self._dt = dt
        self._N = int(self._T / self._dt)
        self._gz = 9.81

        # state: px, py, pz, yaw, vx, vy, vz, ax, ay, az
        self._s_dim = 10
        # control: ax_cmd, ay_cmd, az_cmd, yaw_dot
        self._u_dim = 4
        self._coeff_dim = len(QUADRATIC_COEFF_NAMES)
        self._weights_dim = self._s_dim * 2 + self._u_dim + 1
        self._initDynamics(use_drag_coefficient)

    def _initDynamics(self, use_drag_coefficient=False):
        px, py, pz = ca.SX.sym("px"), ca.SX.sym("py"), ca.SX.sym("pz")
        yaw = ca.SX.sym("yaw")
        vx, vy, vz = ca.SX.sym("vx"), ca.SX.sym("vy"), ca.SX.sym("vz")
        ax, ay, az = ca.SX.sym("ax"), ca.SX.sym("ay"), ca.SX.sym("az")
        self._x = ca.vertcat(px, py, pz, yaw, vx, vy, vz, ax, ay, az)

        ax_cmd, ay_cmd, az_cmd = (
            ca.SX.sym("ax_cmd"),
            ca.SX.sym("ay_cmd"),
            ca.SX.sym("az_cmd"),
        )
        yaw_dot = ca.SX.sym("yaw_dot")
        self._u = ca.vertcat(ax_cmd, ay_cmd, az_cmd, yaw_dot)

        p_dim = (
            self._s_dim
            + self._s_dim * self._N
            + self._coeff_dim * self._N
            + 4
            + self._s_dim
            + self._u_dim * 2
            + self._weights_dim
            + 1
        )
        P = ca.SX.sym("P", p_dim)

        gain_start_index = -self._u_dim * 2 - self._weights_dim - 1
        tau_start_index = gain_start_index + self._u_dim
        gain = P[gain_start_index: gain_start_index + self._u_dim]
        tau = P[tau_start_index: tau_start_index + self._u_dim]

        if use_drag_coefficient:
            rotmat = self.acc2rotmat(ca.vertcat(ax, ay, az + self._gz), yaw)
            air_drag = (
                rotmat
                * ca.diag([0.033, 0.033, 0.033])
                * rotmat.T
                * ca.vertcat(vx, vy, vz)
            )
        else:
            air_drag = ca.vertcat(0, 0, 0)

        x_dot = ca.vertcat(
            vx,
            vy,
            vz,
            yaw_dot,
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
        self.collision_coeffs = P[coeff_start_index: coeff_start_index + coeff_size]
        depth_position_start_index = coeff_start_index + coeff_size
        self.depth_position = P[
            depth_position_start_index: depth_position_start_index + 3
        ]
        self.depth_yaw = P[depth_position_start_index + 3]
        target_start_index = depth_position_start_index + 4
        self.target = P[target_start_index: target_start_index + self._s_dim]

        weights = P[-self._weights_dim - 1: -1]
        self._Q_goal = ca.diag(weights[0: self._s_dim])
        self._Q_pen = ca.diag(weights[self._s_dim: self._s_dim * 2])
        self._Q_u = ca.diag(weights[self._s_dim * 2: self._s_dim * 2 + self._u_dim])
        self.avoidance_lambda = weights[-1]
        self.drone_radius = P[-1]

        self.nlp_w = [X[:, 0]]
        self.nlp_g = [X[:, 0] - P[0: self._s_dim]]
        self.mpc_obj = 0
        fMap = F.map(self._N, "openmp")
        X_next = fMap(X[:, : self._N], U, tau, gain)
        x0_target = self.depth_position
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
            coeff = self.collision_coeffs[coeff_index: coeff_index + self._coeff_dim]
            collision_cost = self.eval_quadratic_collision_cost(
                X[0:3, k + 1],
                X[4:7, k + 1],
                x0_target[0:3],
                self.depth_yaw,
                coeff,
            )
            violation = ca.fmax(0, collision_cost)
            cost_collide_k = self.avoidance_lambda * violation

            delta_u_k = U[:, k] - [0, 0, self._gz, 0.0]
            cost_u_k = delta_u_k.T @ self._Q_u @ delta_u_k
            self.mpc_obj += cost_goal_k + cost_u_k + cost_gap_k + cost_collide_k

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
            "ipopt.max_iter": 10,
            "ipopt.warm_start_init_point": "yes",
            "ipopt.print_level": 0,
            "print_time": False,
        }
        self.solver = ca.nlpsol("solver", "ipopt", self.nlp_dict, self.ipopt_options)

    def yaw_weight_rotation(self, yaw):
        cos_yaw = ca.cos(yaw)
        sin_yaw = ca.sin(-yaw)
        rot = ca.SX.eye(self._s_dim)
        rot[0, 0] = cos_yaw
        rot[0, 1] = -sin_yaw
        rot[1, 0] = sin_yaw
        rot[1, 1] = cos_yaw
        rot[4, 4] = cos_yaw
        rot[4, 5] = -sin_yaw
        rot[5, 4] = sin_yaw
        rot[5, 5] = cos_yaw
        return rot

    def eval_quadratic_collision_cost(
        self,
        position,
        velocity,
        waypoint,
        horizon_yaw,
        coeff,
    ):
        cos_yaw = ca.cos(horizon_yaw)
        sin_yaw = ca.sin(horizon_yaw)
        dpx = position[0] - waypoint[0]
        dpy = position[1] - waypoint[1]
        dpz = position[2] - waypoint[2]
        dx = cos_yaw * dpx + sin_yaw * dpy
        dy = -sin_yaw * dpx + cos_yaw * dpy
        dz = dpz
        vx = cos_yaw * velocity[0] + sin_yaw * velocity[1]
        vy = -sin_yaw * velocity[0] + cos_yaw * velocity[1]
        vz = velocity[2]
        (
            a2x,
            a1x,
            a2y,
            a1y,
            a2z,
            a1z,
            bp,
            a2vx,
            a1vx,
            a2vy,
            a1vy,
            a2vz,
            a1vz,
            bv,
            axy,
            axz,
            ayz,
            axvx,
            axvy,
            axvz,
            ayvx,
            ayvy,
            ayvz,
            azvx,
            azvy,
            azvz,
            avxvy,
            avxvz,
            avyvz,
        ) = [coeff[i] for i in range(self._coeff_dim)]
        position_cost = (
            a2x * dx * dx
            + a1x * dx
            + a2y * dy * dy
            + a1y * dy
            + a2z * dz * dz
            + a1z * dz
            + bp
        )
        velocity_cost = (
            a2vx * vx * vx
            + a1vx * vx
            + a2vy * vy * vy
            + a1vy * vy
            + a2vz * vz * vz
            + a1vz * vz
            + bv
        )
        position_cross_cost = axy * dx * dy + axz * dx * dz + ayz * dy * dz
        position_velocity_cross_cost = (
            axvx * dx * vx
            + axvy * dx * vy
            + axvz * dx * vz
            + ayvx * dy * vx
            + ayvy * dy * vy
            + ayvz * dy * vz
            + azvx * dz * vx
            + azvy * dz * vy
            + azvz * dz * vz
        )
        velocity_cross_cost = avxvy * vx * vy + avxvz * vx * vz + avyvz * vy * vz
        return (
            position_cost
            + velocity_cost
            + position_cross_cost
            + position_velocity_cross_cost
            + velocity_cross_cost
        )

    def softplus(self, x):
        return ca.log(1 + ca.exp(x))

    def acc2rotmat(self, acc, yaw):
        proj_xb_des = ca.veccat(ca.cos(yaw), ca.sin(yaw), 0)
        zb_des = acc / ca.norm_2(acc)
        yb_des = ca.cross(zb_des, proj_xb_des) / ca.norm_2(
            ca.cross(zb_des, proj_xb_des)
        )
        xb_des = ca.cross(yb_des, zb_des)
        rotmat = ca.SX.zeros(3, 3)
        rotmat[:, 0] = xb_des
        rotmat[:, 1] = yb_des
        rotmat[:, 2] = zb_des
        return rotmat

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
                        f"collision_coeff[{self._coeff_dim}*N] + "
                        "target_state + gains[4] + tau[4] + weights[25] + drone_radius"
                    ),
                    "collision_coeff_names": list(QUADRATIC_COEFF_NAMES),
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
        self, ref_states, gain, tau, weights, drone_radius, nlp_w0, lbw, ubw, lbg, ubg
    ):
        self.sol = self.solver(
            x0=nlp_w0,
            lbx=lbw,
            ubx=ubw,
            p=ref_states + gain + tau + weights + [drone_radius],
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
        "goal_yaw",
        "goal_v_x",
        "goal_v_y",
        "goal_v_z",
        "goal_a_x",
        "goal_a_y",
        "goal_a_z",
        "path_p_x",
        "path_p_y",
        "path_p_z",
        "path_yaw",
        "path_v_x",
        "path_v_y",
        "path_v_z",
        "path_a_x",
        "path_a_y",
        "path_a_z",
        "u_a_x",
        "u_a_y",
        "u_a_z",
        "u_yaw_dot",
        "collide_lambda",
    ):
        weights.append(files[name])
    for name in ("tau_a_x", "tau_a_y", "tau_a_z", "tau_yaw_dot"):
        tau.append(files[name])
    for name in ("gain_a_x", "gain_a_y", "gain_a_z", "gain_yaw_dot"):
        gain.append(files[name])

    use_drag_coefficient = int(files["use_drag_coefficient"]) == 1
    return (
        weights,
        tau,
        gain,
        files["mpc_T"],
        files["mpc_dt"],
        use_drag_coefficient,
        files["mpc_max_iter"],
        files["drone_radius"],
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
        default=os.path.join(os.path.dirname(__file__), "../so", "mpc_obstacle_v2.so"),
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
        _drone_radius,
    ) = read_params_from_yaml(args.yaml)

    if not args.no_generate_so:
        mpc = high_lvl_mpc(mpc_T, mpc_dt, args.so, use_drag_coefficient)
        mpc.GenerateC()
