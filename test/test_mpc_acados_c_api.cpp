#include "AvoidMpcAcados.h"

#include <cmath>
#include <iostream>
#include <vector>

int main() {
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
    avoid_mpc_acados_destroy(solver);
    return 0;
}
