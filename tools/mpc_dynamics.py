"""Shared nine-state MPC/identification model (ENU, acceleration includes gravity in u)."""

import casadi as ca

GRAVITY = 9.81


def rk4_dynamics(x, u, tau, drag, dt, horizon_to_world=None):
    """Four RK4 substeps, identical in generated MPC and trajectory fitting.

    x = [p, v, a], where a is the actuator response before linear drag.
    tau and drag are diagonal coefficients in the fixed world frame, in 1/s.
    R maps the solver's yaw-only horizon frame to the world frame.
    """
    rotation = ca.DM.eye(3) if horizon_to_world is None else horizon_to_world
    response = rotation.T @ ca.diag(tau) @ rotation
    resistance = rotation.T @ ca.diag(drag) @ rotation

    def ode(state):
        return ca.vertcat(
            state[3:6],
            state[6:9] - resistance @ state[3:6],
            response @ (u - ca.vertcat(0, 0, GRAVITY) - state[6:9]),
        )

    result = x
    step = dt / 4
    for _ in range(4):
        k1 = step * ode(result)
        k2 = step * ode(result + k1 / 2)
        k3 = step * ode(result + k2 / 2)
        k4 = step * ode(result + k3)
        result = result + (k1 + 2 * k2 + 2 * k3 + k4) / 6
    return result
