#!/usr/bin/env python3
"""Generate an acados version of the learned-cost obstacle MPC.

The generated ``libavoid_mpc_acados.so`` exposes the C ABI declared in
``include/AvoidMpcAcados.h``.  Unlike the legacy CasADi/IPOPT shared object it
does not require CasADi at runtime.
"""

import argparse
import os
import shutil
import subprocess
from pathlib import Path

import casadi as ca
import numpy as np
import yaml
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver


ROOT = Path(__file__).resolve().parents[1]
MODEL_NAME = "avoid_mpc_acados"
STATE_DIM = 9
CONTROL_DIM = 3
COST_COEFF_DIM = 28
WEIGHTS_DIM = 22
STAGE_PARAMETER_DIM = 73
GRAVITY = 9.81

Q_UPPER_TRIANGLE = tuple(
    (row, col) for row in range(6) for col in range(row, 6)
)


def read_mpc_config(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    if "avoid_mpc" in config:
        config = config["avoid_mpc"]["ros__parameters"]
    return config


def rk4_discrete_dynamics(x, u, tau, dt, use_drag: bool):
    def ode(state):
        velocity = state[3:6]
        acceleration = state[6:9]
        drag = 0.033 * velocity if use_drag else ca.SX.zeros(3, 1)
        return ca.vertcat(
            velocity,
            acceleration - drag,
            (u - ca.vertcat(0.0, 0.0, GRAVITY) - acceleration) * tau,
        )

    result = x
    substep = dt / 4.0
    for _ in range(4):
        k1 = substep * ode(result)
        k2 = substep * ode(result + 0.5 * k1)
        k3 = substep * ode(result + 0.5 * k2)
        k4 = substep * ode(result + k3)
        result = result + (k1 + 2.0 * k2 + 2.0 * k3 + k4) / 6.0
    return result


def collision_cost(position, velocity, coeff):
    state = ca.vertcat(position, velocity)
    result = coeff[-1]
    for index, (row, col) in enumerate(Q_UPPER_TRIANGLE):
        result += (1 if row == col else 2) * coeff[index] * state[row] * state[col]
    result += ca.dot(coeff[21:27], state)
    return result


def make_ocp(config: dict, export_dir: Path, max_iter: int) -> AcadosOcp:
    horizon = config["mpc_N"]
    dt = float(config["mpc_dt"])
    if isinstance(horizon, bool) or not isinstance(horizon, int) or horizon <= 0:
        raise ValueError("mpc_N must be a positive integer")
    if not np.isfinite(dt) or dt <= 0.0 or not np.isfinite(horizon * dt):
        raise ValueError("mpc_dt must be finite and positive")
    horizon_time = horizon * dt
    use_drag = int(config["use_drag_coefficient"]) == 1

    x = ca.SX.sym("x", STATE_DIM)
    u = ca.SX.sym("u", CONTROL_DIM)
    p = ca.SX.sym("p", STAGE_PARAMETER_DIM)

    ref = p[0:9]
    coeff = p[9:37]
    target = p[37:46]
    tau = p[46:49]
    weights = p[49:71]
    terminal_stage = p[71]
    runtime_dt = p[72]

    x_next = rk4_discrete_dynamics(x, u, tau, runtime_dt, use_drag)
    delta_ref = x_next - ref
    delta_target = x_next - target
    goal_cost = ca.dot(weights[0:9], delta_target * delta_target)
    path_cost = ca.dot(weights[9:18], delta_ref * delta_ref)
    centered_u = u - ca.vertcat(0.0, 0.0, GRAVITY)
    control_cost = ca.dot(weights[18:21], centered_u * centered_u)
    learned_cost = collision_cost(
        x_next[0:3] - ref[0:3], x_next[3:6], coeff
    )
    # The legacy implementation sets _collision_cost_decay to exactly zero.
    # Keep that implemented behavior, rather than its stale description text.
    stage_cost = (
        terminal_stage * goal_cost
        + (1.0 - terminal_stage) * path_cost
        + control_cost
        + weights[21] * learned_cost
    )

    model = AcadosModel()
    model.name = MODEL_NAME
    model.x = x
    model.u = u
    model.p = p
    model.disc_dyn_expr = x_next
    model.cost_expr_ext_cost = stage_cost
    model.cost_expr_ext_cost_e = ca.SX.zeros(1, 1)

    ocp = AcadosOcp()
    # Pin the OCP identifier so the generated C API and SONAME stay stable.
    ocp.name = MODEL_NAME
    ocp.model = model
    ocp.cost.cost_type = "EXTERNAL"
    ocp.cost.cost_type_e = "EXTERNAL"
    ocp.constraints.x0 = np.zeros(STATE_DIM)
    # Leave predicted positions unbounded. Small backward velocities and
    # acceleration lag can make an x >= 0 constraint infeasible in one step.
    ocp.constraints.idxbu = np.arange(CONTROL_DIM)
    ocp.constraints.lbu = np.array([-10.0, -10.0, 1.0])
    ocp.constraints.ubu = np.array([10.0, 10.0, 20.0])
    parameter_values = np.zeros(STAGE_PARAMETER_DIM)
    parameter_values[46:49] = np.array([6.0, 6.0, 12.0])
    parameter_values[49:71] = 1.0
    parameter_values[72] = dt
    ocp.parameter_values = parameter_values

    ocp.solver_options.N_horizon = horizon
    ocp.solver_options.tf = horizon_time
    ocp.solver_options.cost_scaling = np.ones(horizon + 1)
    ocp.solver_options.integrator_type = "DISCRETE"
    ocp.solver_options.nlp_solver_type = "SQP"
    ocp.solver_options.qp_solver = "PARTIAL_CONDENSING_HPIPM"
    ocp.solver_options.qp_solver_cond_N = min(5, horizon)
    ocp.solver_options.hessian_approx = "EXACT"
    ocp.solver_options.regularize_method = "CONVEXIFY"
    # Dynamics are linear and the frozen learned cost is quadratic. Take the
    # full QP step for this quadratic problem with linear constraints.
    ocp.solver_options.globalization = "FIXED_STEP"
    ocp.solver_options.nlp_solver_max_iter = max_iter
    ocp.solver_options.nlp_solver_tol_stat = 1.0e-6
    ocp.solver_options.nlp_solver_tol_eq = 1.0e-6
    ocp.solver_options.nlp_solver_tol_ineq = 1.0e-6
    ocp.solver_options.nlp_solver_tol_comp = 1.0e-6
    ocp.solver_options.qp_solver_iter_max = 100
    ocp.solver_options.print_level = 0
    ocp.code_gen_options.code_export_directory = str(export_dir)
    ocp.code_gen_options.json_file = str(export_dir / f"{MODEL_NAME}.json")
    return ocp


def copy_runtime_libraries(acados_root: Path, output_dir: Path) -> None:
    libraries = (
        "libacados.so",
        "libhpipm.so",
        "libqpOASES_e.so",
    )
    for name in libraries:
        shutil.copy2(acados_root / "lib" / name, output_dir / name)
    blasfeo = (acados_root / "lib" / "libblasfeo.so.0").resolve()
    shutil.copy2(blasfeo, output_dir / "libblasfeo.so.0")


def build_c_abi(export_dir: Path, output_dir: Path, acados_root: Path, default_dt: float) -> Path:
    output_dir.mkdir(parents=True, exist_ok=True)
    solver_library_name = f"libacados_ocp_solver_{MODEL_NAME}.so"
    shutil.copy2(export_dir / solver_library_name, output_dir / solver_library_name)
    copy_runtime_libraries(acados_root, output_dir)

    output_library = output_dir / "libavoid_mpc_acados.so"
    command = [
        "g++",
        "-std=c++17",
        "-O3",
        "-fPIC",
        "-shared",
        f"-DAVOID_MPC_ACADOS_DEFAULT_DT={default_dt:.17g}",
        str(ROOT / "src" / "AvoidMpcAcadosC.cpp"),
        "-I",
        str(ROOT / "include"),
        "-I",
        str(export_dir),
        "-I",
        str(acados_root / "include"),
        "-I",
        str(acados_root / "include" / "blasfeo" / "include"),
        "-I",
        str(acados_root / "include" / "hpipm" / "include"),
        "-L",
        str(output_dir),
        f"-lacados_ocp_solver_{MODEL_NAME}",
        "-lacados",
        "-Wl,--disable-new-dtags,-rpath,$ORIGIN",
        "-o",
        str(output_library),
    ]
    subprocess.run(command, check=True)
    return output_library


def write_description(
    output_dir: Path, config: dict, acados_root: Path, max_iter: int
) -> None:
    horizon = int(config["mpc_N"])
    commit = subprocess.run(
        ["git", "-C", str(acados_root), "rev-parse", "--short", "HEAD"],
        check=True,
        text=True,
        stdout=subprocess.PIPE,
    ).stdout.strip()
    description = {
        "backend": "CasADi symbolic model + acados SQP/HPIPM",
        "acados_commit": commit,
        "state_dim": STATE_DIM,
        "control_dim": CONTROL_DIM,
        "cost_coeff_dim": COST_COEFF_DIM,
        "weights_dim": WEIGHTS_DIM,
        "T": horizon * float(config["mpc_dt"]),
        "dt": float(config["mpc_dt"]),
        "N": horizon,
        "runtime_configuration": ["mpc_N", "mpc_dt"],
        "nlp_max_iter": max_iter,
        "build_target": "x86-64 Haswell (AVX2/FMA)",
        "c_header": "include/AvoidMpcAcados.h",
        "library": "libavoid_mpc_acados.so",
        "parameter_layout": (
            "initial_state[9] + reference[N][9] + collision_coeff[N][28] + "
            "target[9] + gains[3] + tau[3] + weights[22]"
        ),
        "notes": [
            "gains are preserved for legacy ABI compatibility but are unused",
            "collision weight is constant over the horizon, matching legacy code",
            "each stage evaluates state costs at the RK4-predicted next state",
            "N and dt are runtime arguments; stage parameter 72 carries dt into dynamics and predicted-state cost",
            "predicted positions are unbounded; initial state and control bounds remain enforced",
        ],
    }
    with (output_dir / "description.yaml").open("w", encoding="utf-8") as stream:
        yaml.safe_dump(description, stream, sort_keys=False)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--yaml", type=Path, default=ROOT / "config" / "mpc_parameters_latest.yaml"
    )
    parser.add_argument(
        "--export-dir",
        type=Path,
        default=ROOT / "so" / "acados_mpc_collision_cost_v1_codegen",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=ROOT / "so" / "acados_mpc_collision_cost_v1",
    )
    parser.add_argument("--max-iter", type=int, default=10)
    parser.add_argument(
        "--acados-root",
        type=Path,
        default=Path(
            os.environ.get(
                "ACADOS_SOURCE_DIR",
                "/home/zlz/miniconda3/envs/depth2cost/opt/acados",
            )
        ),
    )
    return parser


def main() -> None:
    args = build_parser().parse_args()
    if args.max_iter < 1:
        raise ValueError("--max-iter must be positive")
    if not (args.acados_root / "lib" / "libacados.so").exists():
        raise FileNotFoundError(
            f"libacados.so not found below {args.acados_root}; activate depth2cost"
        )
    config = read_mpc_config(args.yaml.resolve())
    args.export_dir = args.export_dir.resolve()
    args.output_dir = args.output_dir.resolve()
    args.export_dir.mkdir(parents=True, exist_ok=True)
    ocp = make_ocp(config, args.export_dir, args.max_iter)
    AcadosOcpSolver.generate(ocp)
    AcadosOcpSolver.build(str(args.export_dir), verbose=True)
    library = build_c_abi(args.export_dir, args.output_dir, args.acados_root,
                          float(config["mpc_dt"]))
    write_description(args.output_dir, config, args.acados_root, args.max_iter)
    shutil.copy2(ROOT / "include" / "AvoidMpcAcados.h", args.output_dir)
    print(f"Generated C++ ABI library: {library}")


if __name__ == "__main__":
    main()
