#!/usr/bin/env python3
"""Compare the generated acados C ABI against the legacy CasADi/IPOPT MPC."""

import argparse
import ctypes
import json
import math
import statistics
import sys
import time
from pathlib import Path

import casadi as ca
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from mpc_obstacle_casadi import high_lvl_mpc, read_params_from_yaml  # noqa: E402


NX = 9
NU = 3
NC = 28
GRAVITY = 9.81


class AcadosCAbi:
    def __init__(self, library: Path, n: int, dt: float):
        self.lib = ctypes.CDLL(str(library.resolve()))
        self.lib.avoid_mpc_acados_create_configured.argtypes = [ctypes.c_int, ctypes.c_double]
        self.lib.avoid_mpc_acados_create_configured.restype = ctypes.c_void_p
        self.lib.avoid_mpc_acados_destroy.argtypes = [ctypes.c_void_p]
        self.lib.avoid_mpc_acados_horizon.argtypes = [ctypes.c_void_p]
        self.lib.avoid_mpc_acados_horizon.restype = ctypes.c_int
        self.lib.avoid_mpc_acados_problem_data_size.argtypes = [ctypes.c_void_p]
        self.lib.avoid_mpc_acados_problem_data_size.restype = ctypes.c_int
        double_ptr = ctypes.POINTER(ctypes.c_double)
        self.lib.avoid_mpc_acados_set_warm_start.argtypes = [
            ctypes.c_void_p,
            double_ptr,
            ctypes.c_int,
            double_ptr,
            ctypes.c_int,
        ]
        self.lib.avoid_mpc_acados_set_warm_start.restype = ctypes.c_int
        self.lib.avoid_mpc_acados_solve.argtypes = [
            ctypes.c_void_p,
            double_ptr,
            ctypes.c_int,
            double_ptr,
            double_ptr,
            ctypes.c_int,
            double_ptr,
            ctypes.c_int,
            double_ptr,
            double_ptr,
        ]
        self.lib.avoid_mpc_acados_solve.restype = ctypes.c_int
        self.lib.avoid_mpc_acados_last_sqp_iterations.argtypes = [ctypes.c_void_p]
        self.lib.avoid_mpc_acados_last_sqp_iterations.restype = ctypes.c_int
        self.handle = self.lib.avoid_mpc_acados_create_configured(n, dt)
        if not self.handle:
            raise RuntimeError("avoid_mpc_acados_create failed")
        self.n = self.lib.avoid_mpc_acados_horizon(self.handle)
        self.problem_size = self.lib.avoid_mpc_acados_problem_data_size(self.handle)

    def close(self):
        if self.handle:
            self.lib.avoid_mpc_acados_destroy(self.handle)
            self.handle = None

    def set_warm_start(self, x: np.ndarray, u: np.ndarray):
        x = np.ascontiguousarray(x, dtype=np.float64)
        u = np.ascontiguousarray(u, dtype=np.float64)
        status = self.lib.avoid_mpc_acados_set_warm_start(
            self.handle,
            x.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            x.size,
            u.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            u.size,
        )
        if status != 0:
            raise RuntimeError(f"set_warm_start returned {status}")

    def solve(self, problem: np.ndarray):
        problem = np.ascontiguousarray(problem, dtype=np.float64)
        if problem.size != self.problem_size:
            raise ValueError(f"expected {self.problem_size} parameters")
        first_u = np.empty(NU, dtype=np.float64)
        x = np.empty((self.n + 1, NX), dtype=np.float64)
        u = np.empty((self.n, NU), dtype=np.float64)
        objective = ctypes.c_double()
        elapsed_ms = ctypes.c_double()
        status = self.lib.avoid_mpc_acados_solve(
            self.handle,
            problem.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            problem.size,
            first_u.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            x.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            x.size,
            u.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            u.size,
            ctypes.byref(objective),
            ctypes.byref(elapsed_ms),
        )
        return {
            "status": status,
            "first_u": first_u,
            "x": x,
            "u": u,
            "objective": objective.value,
            "elapsed_ms": elapsed_ms.value,
            "iterations": self.lib.avoid_mpc_acados_last_sqp_iterations(
                self.handle
            ),
        }


def collision_coefficients(rng: np.random.Generator, n: int) -> np.ndarray:
    result = np.zeros((n, NC), dtype=np.float64)
    for stage in range(n):
        matrix_seed = rng.normal(scale=0.025, size=(6, 6))
        q = matrix_seed.T @ matrix_seed + np.diag(
            [0.1, 0.1, 0.1, 0.001, 0.1, 0.1]
        )
        index = 0
        for row in range(6):
            for col in range(row, 6):
                result[stage, index] = q[row, col]
                index += 1
        linear = rng.normal(scale=0.02, size=6)
        result[stage, 21:27] = linear
        b = rng.normal(scale=0.1)
        result[stage, 27] = 0.25 * linear @ np.linalg.solve(q, linear) + b * b
    return result


def make_problem(
    rng: np.random.Generator,
    n: int,
    dt: float,
    weights,
    gain,
    tau,
):
    initial = np.zeros(NX)
    initial[0:3] = rng.normal(scale=[0.15, 0.08, 0.08])
    initial[3:6] = rng.normal(scale=[0.15, 0.08, 0.08])
    desired_velocity = np.array(
        [rng.uniform(1.0, 2.2), rng.uniform(-0.3, 0.3), rng.uniform(-0.2, 0.2)]
    )
    refs = np.zeros((n, NX))
    for stage in range(n):
        refs[stage, 0:3] = initial[0:3] + desired_velocity * dt * (stage + 1)
        refs[stage, 3:6] = desired_velocity
    target = refs[-1].copy()
    coeff = collision_coefficients(rng, n)
    prefix = np.concatenate((initial, refs.ravel(), coeff.ravel(), target))
    problem = np.concatenate((prefix, gain, tau, weights)).astype(np.float64)

    warm_x = np.vstack((initial, refs))
    warm_u = np.tile(np.array([0.0, 0.0, GRAVITY]), (n, 1))
    old_warm = [*initial]
    for stage in range(n):
        old_warm.extend(warm_u[stage])
        old_warm.extend(warm_x[stage + 1])
    return {
        "prefix": prefix.tolist(),
        "problem": problem,
        "warm_x": warm_x,
        "warm_u": warm_u,
        "old_warm": np.asarray(old_warm, dtype=np.float64),
    }


def old_bounds(n: int):
    lbw = [-math.inf] * NX
    ubw = [math.inf] * NX
    for _ in range(n):
        lbw.extend((-10.0, -10.0, 1.0))
        ubw.extend((10.0, 10.0, 20.0))
        lbw.extend([-math.inf] * NX)
        ubw.extend([math.inf] * NX)
    equality = [0.0] * ((n + 1) * NX)
    return lbw, ubw, equality


def unpack_old_solution(packed: np.ndarray, n: int):
    packed = np.asarray(packed).reshape(-1)
    x = np.empty((n + 1, NX))
    u = np.empty((n, NU))
    for stage in range(n):
        offset = stage * (NX + NU)
        x[stage] = packed[offset : offset + NX]
        u[stage] = packed[offset + NX : offset + NX + NU]
    x[n] = packed[-NX:]
    return x, u


def percentile(values, fraction):
    return float(np.percentile(np.asarray(values), 100.0 * fraction))


def run_benchmark(args):
    weights, tau, gain, horizon_time, dt, use_drag, _ = read_params_from_yaml(
        args.yaml
    )
    weights = np.asarray(weights, dtype=np.float64)
    tau = np.asarray(tau, dtype=np.float64)
    gain = np.asarray(gain, dtype=np.float64)
    n = round(horizon_time / dt)
    acados = AcadosCAbi(args.library, n, dt)
    if acados.n != n:
        raise RuntimeError(f"horizon mismatch: library={acados.n}, yaml={n}")

    old = high_lvl_mpc(horizon_time, dt, str(args.legacy_library), use_drag,
                       horizon_steps=n)
    # Match the deployed C++ path: evaluate the pre-generated CasADi problem
    # from its shared object instead of the in-memory Python expression graph.
    old.solver = ca.nlpsol(
        "benchmark_solver",
        "ipopt",
        str(args.legacy_library.resolve()),
        old.ipopt_options,
    )
    lbw, ubw, equality = old_bounds(n)
    rng = np.random.default_rng(args.seed)
    problems = [
        make_problem(rng, n, dt, weights, gain, tau) for _ in range(args.cases)
    ]

    control_errors = []
    control_trajectory_errors = []
    trajectory_errors = []
    objective_relative_gaps = []
    acados_iterations = []
    independent_old_times = []
    independent_new_times = []
    old_warm = None
    for problem in problems:
        acados.set_warm_start(problem["warm_x"], problem["warm_u"])
        start = time.perf_counter_ns()
        new_result = acados.solve(problem["problem"])
        independent_new_times.append((time.perf_counter_ns() - start) / 1.0e6)
        if new_result["status"] != 0:
            raise RuntimeError(f"acados returned status {new_result['status']}")
        old_warm = problem["old_warm"]
        start = time.perf_counter_ns()
        old_u0, _, old_warm = old.solve(
            problem["prefix"],
            gain.tolist(),
            tau.tolist(),
            weights.tolist(),
            old_warm,
            lbw,
            ubw,
            equality,
            equality,
        )
        independent_old_times.append((time.perf_counter_ns() - start) / 1.0e6)
        old_x, old_u = unpack_old_solution(old_warm, n)
        old_objective = float(old.sol["f"])
        control_errors.append(
            float(np.max(np.abs(np.asarray(old_u0).reshape(-1) - new_result["first_u"])))
        )
        control_trajectory_errors.append(
            float(np.sqrt(np.mean((old_u - new_result["u"]) ** 2)))
        )
        trajectory_errors.append(float(np.sqrt(np.mean((old_x - new_result["x"]) ** 2))))
        scale = max(1.0, abs(old_objective))
        objective_relative_gaps.append(
            abs(new_result["objective"] - old_objective) / scale
        )
        acados_iterations.append(new_result["iterations"])

    timing_problem = problems[0]
    old_warm = timing_problem["old_warm"].copy()
    acados.set_warm_start(timing_problem["warm_x"], timing_problem["warm_u"])
    for _ in range(args.warmup):
        _, _, old_warm = old.solve(
            timing_problem["prefix"], gain.tolist(), tau.tolist(), weights.tolist(),
            old_warm, lbw, ubw, equality, equality
        )
        result = acados.solve(timing_problem["problem"])
        if result["status"] != 0:
            raise RuntimeError(f"acados timing warmup returned {result['status']}")

    old_times = []
    new_times = []
    solver_times = []
    for _ in range(args.repeats):
        start = time.perf_counter_ns()
        _, _, old_warm = old.solve(
            timing_problem["prefix"], gain.tolist(), tau.tolist(), weights.tolist(),
            old_warm, lbw, ubw, equality, equality
        )
        old_times.append((time.perf_counter_ns() - start) / 1.0e6)
        start = time.perf_counter_ns()
        result = acados.solve(timing_problem["problem"])
        new_times.append((time.perf_counter_ns() - start) / 1.0e6)
        solver_times.append(result["elapsed_ms"])

    report = {
        "configuration": {
            "N": n,
            "dt": dt,
            "cases": args.cases,
            "timing_repeats": args.repeats,
            "seed": args.seed,
        },
        "latency_ms": {
            "casadi_ipopt_median": statistics.median(old_times),
            "casadi_ipopt_p95": percentile(old_times, 0.95),
            "acados_c_abi_median": statistics.median(new_times),
            "acados_c_abi_p95": percentile(new_times, 0.95),
            "acados_internal_plus_update_median": statistics.median(solver_times),
            "median_speedup": statistics.median(old_times) / statistics.median(new_times),
            "independent_case_casadi_ipopt_median": statistics.median(
                independent_old_times
            ),
            "independent_case_acados_c_abi_median": statistics.median(
                independent_new_times
            ),
            "independent_case_median_speedup": statistics.median(
                independent_old_times
            )
            / statistics.median(independent_new_times),
        },
        "accuracy": {
            "max_first_control_abs_error": max(control_errors),
            "max_control_trajectory_rmse": max(control_trajectory_errors),
            "max_state_trajectory_rmse": max(trajectory_errors),
            "max_objective_relative_gap": max(objective_relative_gaps),
            "acados_sqp_iterations": acados_iterations,
        },
    }
    report["accuracy"]["no_material_regression"] = bool(
        report["accuracy"]["max_first_control_abs_error"] < 5.0e-3
        and report["accuracy"]["max_control_trajectory_rmse"] < 5.0e-3
        and report["accuracy"]["max_state_trajectory_rmse"] < 5.0e-3
        and report["accuracy"]["max_objective_relative_gap"] < 1.0e-5
    )
    acados.close()
    return report


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--yaml", type=Path, default=ROOT / "config/mpc_parameters.yaml")
    parser.add_argument(
        "--library",
        type=Path,
        default=ROOT / "so" / "acados_mpc_collision_cost_v1" / "libavoid_mpc_acados.so",
    )
    parser.add_argument(
        "--legacy-library",
        type=Path,
        default=ROOT / "so" / "mpc_collision_cost_v1.so",
    )
    parser.add_argument("--cases", type=int, default=8)
    parser.add_argument("--warmup", type=int, default=3)
    parser.add_argument("--repeats", type=int, default=30)
    parser.add_argument("--seed", type=int, default=20260927)
    parser.add_argument("--output", type=Path)
    parser.add_argument(
        "--check",
        action="store_true",
        help="fail unless acados is faster and all accuracy thresholds pass",
    )
    return parser


def main():
    args = build_parser().parse_args()
    report = run_benchmark(args)
    rendered = json.dumps(report, indent=2)
    print(rendered)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered + "\n", encoding="utf-8")
    if args.check and (
        not report["accuracy"]["no_material_regression"]
        or report["latency_ms"]["median_speedup"] <= 1.0
        or report["latency_ms"]["independent_case_median_speedup"] <= 1.0
    ):
        raise SystemExit("acados benchmark acceptance check failed")


if __name__ == "__main__":
    main()
