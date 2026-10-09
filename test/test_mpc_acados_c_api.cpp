#include "AvoidMpcAcados.h"

#include <cmath>
#include <iostream>
#include <vector>

namespace {
bool CheckRuntimeDiscretization(int n, double dt) {
    auto *solver = avoid_mpc_acados_create_configured(n, dt);
    if (solver == nullptr) return false;
    const int size = avoid_mpc_acados_problem_data_size(solver);
    std::vector<double> problem(size, 0.0);
    problem[3] = 1.0;
    const int coeff_offset = 9 + n * 9;
    const int tau_offset = coeff_offset + n * 28 + 9 + 3;
    const int weights_offset = tau_offset + 3;
    problem[tau_offset] = problem[tau_offset + 1] = 6.0;
    problem[tau_offset + 2] = 12.0;
    problem[weights_offset + 18] = problem[weights_offset + 19] = problem[weights_offset + 20] = 1.0;
    problem[weights_offset + 21] = 1.0;
    for (int stage = 0; stage < n; ++stage) problem[coeff_offset + stage * 28 + 27] = 2.0;
    const double hover[3] = {0.0, 0.0, 9.81};
    bool valid = avoid_mpc_acados_horizon(solver) == n && size == 46 + n * 37 &&
                 avoid_mpc_acados_set_control_bounds(solver, hover, hover) == 0;
    std::vector<double> x((n + 1) * 9), u(n * 3);
    double first[3], objective = NAN;
    valid = valid && avoid_mpc_acados_solve(solver, problem.data(), size, first,
                 x.data(), x.size(), u.data(), u.size(), &objective, nullptr) == 0;
    valid = valid && std::isfinite(objective) && std::abs(objective - 2 * n) < 1e-8;
    for (int stage = 0; valid && stage <= n; ++stage) {
        valid = std::isfinite(x[stage * 9]) && std::abs(x[stage * 9] - stage * dt) < 1e-8 &&
                std::abs(x[stage * 9 + 3] - 1.0) < 1e-8;
    }
    avoid_mpc_acados_destroy(solver);
    std::cout << "runtime discretization N=" << n << " dt=" << dt
              << (valid ? " passed\n" : " failed\n");
    return valid;
}
}

int main() {
    if (avoid_mpc_acados_create_configured(0, .033) != nullptr ||
        avoid_mpc_acados_create_configured(30, 0.0) != nullptr ||
        avoid_mpc_acados_create_configured(30, NAN) != nullptr ||
        avoid_mpc_acados_create_configured(30, INFINITY) != nullptr) return 8;
    for (const int n : {1, 30, 60}) {
        for (const double dt : {.033, .066}) {
            if (!CheckRuntimeDiscretization(n, dt)) return 9;
        }
    }
    AvoidMpcAcadosHandle *solver = avoid_mpc_acados_create();
    if (solver == nullptr) {
        std::cerr << "could not create acados solver\n";
        return 1;
    }
    const int n = avoid_mpc_acados_horizon(solver);
    const int problem_size = avoid_mpc_acados_problem_data_size(solver);
    std::vector<double> problem(problem_size, 0.0);

    const int target_offset = 9 + n * 9 + n * 28;
    const int gain_offset = target_offset + 9;
    const int tau_offset = gain_offset + 3;
    const int weights_offset = tau_offset + 3;
    problem[gain_offset + 0] = 1.0;
    problem[gain_offset + 1] = 1.0;
    problem[gain_offset + 2] = 1.0;
    problem[tau_offset + 0] = 6.0;
    problem[tau_offset + 1] = 6.0;
    problem[tau_offset + 2] = 12.0;
    for (int i = 0; i < 22; ++i) {
        problem[weights_offset + i] = 1.0;
    }

    double first_control[3] = {};
    std::vector<double> state_trajectory((n + 1) * 9);
    std::vector<double> control_trajectory(n * 3);
    double objective = 0.0;
    double elapsed_ms = 0.0;
    const int status = avoid_mpc_acados_solve(
        solver, problem.data(), problem_size, first_control,
        state_trajectory.data(), static_cast<int>(state_trajectory.size()),
        control_trajectory.data(), static_cast<int>(control_trajectory.size()),
        &objective, &elapsed_ms);
    if (status != 0) {
        std::cerr << "solve failed: " << avoid_mpc_acados_status_string(status)
                  << '\n';
        avoid_mpc_acados_destroy(solver);
        return 2;
    }
    if (!std::isfinite(objective) || !std::isfinite(first_control[2]) ||
        std::abs(control_trajectory[2] - first_control[2]) > 1.0e-12) {
        std::cerr << "solver returned non-finite output\n";
        avoid_mpc_acados_destroy(solver);
        return 3;
    }
    std::cout << "status=success N=" << n << " u0=[" << first_control[0]
              << ", " << first_control[1] << ", " << first_control[2]
              << "] objective=" << objective
              << " latency_ms=" << elapsed_ms << '\n';

    const double lower[3] = {-5.0, -5.0, 5.0};
    const double upper[3] = {5.0, 5.0, 15.0};
    if (avoid_mpc_acados_set_control_bounds(solver, lower, upper) != 0) {
        avoid_mpc_acados_destroy(solver);
        return 4;
    }
    // At hover, acceleration lag prevents a small backward velocity from
    // being cancelled in one step. These feasible recovery cases used to
    // fail with ACADOS_MINSTEP because predicted positions had an x bound.
    // Also exercise a negative origin and forward/backward tracking targets.
    const double regression_cases[][4] = {
        {0.0, -0.02, -0.1, 0.0},
        {-0.001, -0.02, -0.1, 0.0},
        {-1.5, 0.0, 0.0, -2.0},
        {2.5, 0.0, 0.0, -2.0},
        {1.0, 0.0, 0.0, 2.0},
    };
    for (const auto &regression_case : regression_cases) {
        const double initial_x = regression_case[0];
        const double target_delta = regression_case[3];
        problem[0] = initial_x;
        problem[3] = regression_case[1];
        problem[6] = regression_case[2];
        for (int stage = 0; stage < n; ++stage) {
            problem[9 + stage * 9] = initial_x + target_delta;
        }
        problem[target_offset] = initial_x + target_delta;
        problem[weights_offset] = 50.0;
        problem[weights_offset + 9] = 20.0;
        problem[weights_offset + 21] = 0.0;
        for (int stage = 0; stage <= n; ++stage) {
            for (int axis = 0; axis < 9; ++axis) {
                state_trajectory[stage * 9 + axis] = axis == 0 ? initial_x : 0.0;
            }
        }
        for (int stage = 0; stage < n; ++stage) {
            control_trajectory[stage * 3] = 0.0;
            control_trajectory[stage * 3 + 1] = 0.0;
            control_trajectory[stage * 3 + 2] = 9.81;
        }
        if (avoid_mpc_acados_set_warm_start(
                solver, state_trajectory.data(), state_trajectory.size(),
                control_trajectory.data(), control_trajectory.size()) != 0) {
            std::cerr << "could not initialize recovery regression case\n";
            avoid_mpc_acados_destroy(solver);
            return 4;
        }
        const int recovery_status = avoid_mpc_acados_solve(
            solver, problem.data(), problem_size, first_control,
            state_trajectory.data(), state_trajectory.size(),
            control_trajectory.data(), control_trajectory.size(),
            &objective, &elapsed_ms);
        if (recovery_status != 0 || !std::isfinite(objective)) {
            std::cerr << "recovery regression solve failed: "
                      << avoid_mpc_acados_status_string(recovery_status) << '\n';
            avoid_mpc_acados_destroy(solver);
            return 5;
        }
        for (int stage = 0; stage <= n; ++stage) {
            for (int axis = 0; axis < 9; ++axis) {
                const double value = state_trajectory[stage * 9 + axis];
                if (!std::isfinite(value) ||
                    (stage == 0 && std::abs(value - problem[axis]) > 1.0e-6)) {
                    std::cerr << "invalid state at stage " << stage << '\n';
                    avoid_mpc_acados_destroy(solver);
                    return 6;
                }
            }
        }
        for (int stage = 0; stage < n; ++stage) {
            for (int axis = 0; axis < 3; ++axis) {
                const double value = control_trajectory[stage * 3 + axis];
                if (!std::isfinite(value) || value < lower[axis] - 1.0e-6 ||
                    value > upper[axis] + 1.0e-6) {
                    std::cerr << "invalid control at stage " << stage << '\n';
                    avoid_mpc_acados_destroy(solver);
                    return 7;
                }
            }
        }
        if ((target_delta > 0.0 && state_trajectory[n * 9] <= initial_x + 0.1) ||
            (target_delta < 0.0 && state_trajectory[n * 9] >= initial_x - 0.1) ||
            (regression_case[1] < 0.0 && state_trajectory[9] >= initial_x)) {
            std::cerr << "position bounds unexpectedly prevented movement\n";
            avoid_mpc_acados_destroy(solver);
            return 7;
        }
        std::cout << "recovery regression passed: x0=" << initial_x
                  << " first_x=" << state_trajectory[9]
                  << " terminal_x=" << state_trajectory[n * 9] << '\n';
    }
    avoid_mpc_acados_destroy(solver);
    return 0;
}
