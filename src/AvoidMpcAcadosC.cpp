#include "AvoidMpcAcados.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <new>
#include <vector>

extern "C" {
#include "acados_c/ocp_nlp_interface.h"
#include "acados_solver_avoid_mpc_acados.h"
}

namespace {
constexpr int kNx = AVOID_MPC_ACADOS_STATE_DIM;
constexpr int kNu = AVOID_MPC_ACADOS_CONTROL_DIM;
constexpr int kNc = AVOID_MPC_ACADOS_COST_COEFF_DIM;
constexpr int kNw = AVOID_MPC_ACADOS_WEIGHTS_DIM;
constexpr int kNp = 85;
static_assert(kNp == AVOID_MPC_ACADOS_NP, "regenerate acados solver with runtime dynamics parameters");
constexpr double kGravity = 9.81;
#ifndef AVOID_MPC_ACADOS_DEFAULT_DT
#error "build C ABI with AVOID_MPC_ACADOS_DEFAULT_DT from the generator config"
#endif
#ifndef AVOID_MPC_ACADOS_DEFAULT_DRAG
#error "build C ABI with AVOID_MPC_ACADOS_DEFAULT_DRAG from the generator config"
#endif

int ProblemDataSize(int horizon) {
    return kNx + horizon * kNx + horizon * kNc + kNx + kNu + kNu + kNw;
}

double CollisionCost(const double *state, const double *coeff) {
    double result = coeff[kNc - 1];
    int coeff_index = 0;
    for (int row = 0; row < 6; ++row) {
        for (int col = row; col < 6; ++col, ++coeff_index) {
            const double multiplier = row == col ? 1.0 : 2.0;
            result += multiplier * coeff[coeff_index] * state[row] * state[col];
        }
    }
    for (int i = 0; i < 6; ++i) {
        result += coeff[21 + i] * state[i];
    }
    return result;
}
}  // namespace

struct AvoidMpcAcadosHandle {
    avoid_mpc_acados_solver_capsule *capsule = nullptr;
    ocp_nlp_config *config = nullptr;
    ocp_nlp_dims *dims = nullptr;
    ocp_nlp_in *input = nullptr;
    ocp_nlp_out *output = nullptr;
    ocp_nlp_solver *solver = nullptr;
    int horizon = AVOID_MPC_ACADOS_N;
    double dt = AVOID_MPC_ACADOS_DEFAULT_DT;
    double drag[3] = {AVOID_MPC_ACADOS_DEFAULT_DRAG,
                      AVOID_MPC_ACADOS_DEFAULT_DRAG,
                      AVOID_MPC_ACADOS_DEFAULT_DRAG};
    double rotation[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    int last_sqp_iterations = -1;
    double last_kkt_norm = INFINITY;
};

extern "C" AvoidMpcAcadosHandle *avoid_mpc_acados_create(void) {
    return avoid_mpc_acados_create_configured(AVOID_MPC_ACADOS_N,
                                              AVOID_MPC_ACADOS_DEFAULT_DT);
}

extern "C" AvoidMpcAcadosHandle *avoid_mpc_acados_create_configured(
    int horizon_steps, double dt) {
    if (horizon_steps <= 0 || !std::isfinite(dt) || dt <= 0.0 ||
        !std::isfinite(horizon_steps * dt)) {
        return nullptr;
    }
    auto *handle = new (std::nothrow) AvoidMpcAcadosHandle();
    if (handle == nullptr) {
        return nullptr;
    }
    handle->horizon = horizon_steps;
    handle->dt = dt;
    handle->capsule = avoid_mpc_acados_acados_create_capsule();
    std::vector<double> time_steps(horizon_steps, dt);
    if (handle->capsule == nullptr ||
        avoid_mpc_acados_acados_create_with_discretization(
            handle->capsule, horizon_steps, time_steps.data()) != 0) {
        if (handle->capsule != nullptr) {
            avoid_mpc_acados_acados_free_capsule(handle->capsule);
        }
        delete handle;
        return nullptr;
    }
    handle->config = avoid_mpc_acados_acados_get_nlp_config(handle->capsule);
    handle->dims = avoid_mpc_acados_acados_get_nlp_dims(handle->capsule);
    handle->input = avoid_mpc_acados_acados_get_nlp_in(handle->capsule);
    handle->output = avoid_mpc_acados_acados_get_nlp_out(handle->capsule);
    handle->solver = avoid_mpc_acados_acados_get_nlp_solver(handle->capsule);

    // Generated update_time_steps also sets cost scaling to dt. Preserve the
    // original objective: every shooting stage has unit cost scaling.
    double cost_scaling = 1.0;
    std::vector<double> parameters(kNp, 0.0);
    parameters[72] = dt;
    std::copy_n(handle->rotation, 9, parameters.data() + 73);
    std::copy_n(handle->drag, 3, parameters.data() + 82);
    for (int stage = 0; stage <= handle->horizon; ++stage) {
        ocp_nlp_cost_model_set(handle->config, handle->dims, handle->input,
                               stage, "scaling", &cost_scaling);
        avoid_mpc_acados_acados_update_params(handle->capsule, stage,
                                              parameters.data(), kNp);
    }

    double x[kNx] = {};
    double u[kNu] = {0.0, 0.0, kGravity};
    for (int stage = 0; stage < handle->horizon; ++stage) {
        ocp_nlp_out_set(handle->config, handle->dims, handle->output,
                        handle->input, stage, "x", x);
        ocp_nlp_out_set(handle->config, handle->dims, handle->output,
                        handle->input, stage, "u", u);
    }
    ocp_nlp_out_set(handle->config, handle->dims, handle->output,
                    handle->input, handle->horizon, "x", x);
    return handle;
}

extern "C" void avoid_mpc_acados_destroy(AvoidMpcAcadosHandle *handle) {
    if (handle == nullptr) {
        return;
    }
    if (handle->capsule != nullptr) {
        avoid_mpc_acados_acados_free(handle->capsule);
        avoid_mpc_acados_acados_free_capsule(handle->capsule);
    }
    delete handle;
}

extern "C" int avoid_mpc_acados_horizon(const AvoidMpcAcadosHandle *handle) {
    return handle == nullptr ? -1 : handle->horizon;
}

extern "C" int avoid_mpc_acados_problem_data_size(
    const AvoidMpcAcadosHandle *handle) {
    return handle == nullptr ? -1 : ProblemDataSize(handle->horizon);
}

extern "C" int avoid_mpc_acados_set_dynamics(
    AvoidMpcAcadosHandle *handle, const double drag[3], const double rotation[9]) {
    if (handle == nullptr || drag == nullptr || rotation == nullptr) return -1;
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(drag[i]) || drag[i] < 0.0) return -2;
    }
    for (int i = 0; i < 9; ++i) {
        if (!std::isfinite(rotation[i])) return -2;
    }
    // Only a proper yaw rotation preserves the gravity convention.
    const double c = rotation[0], s = rotation[3];
    const double expected[9] = {c, -s, 0, s, c, 0, 0, 0, 1};
    if (std::abs(c * c + s * s - 1.0) > 1e-6) return -2;
    for (int i = 0; i < 9; ++i) {
        if (std::abs(rotation[i] - expected[i]) > 1e-6) return -2;
    }
    std::copy_n(drag, 3, handle->drag);
    std::copy_n(rotation, 9, handle->rotation);
    return 0;
}

extern "C" int avoid_mpc_acados_set_control_bounds(
    AvoidMpcAcadosHandle *handle, const double lower[3],
    const double upper[3]) {
    if (handle == nullptr || lower == nullptr || upper == nullptr) {
        return -1;
    }
    for (int i = 0; i < kNu; ++i) {
        if (!std::isfinite(lower[i]) || !std::isfinite(upper[i]) ||
            lower[i] > upper[i]) {
            return -2;
        }
    }
    for (int stage = 0; stage < handle->horizon; ++stage) {
        ocp_nlp_constraints_model_set(handle->config, handle->dims,
                                      handle->input, handle->output, stage,
                                      "lbu", const_cast<double *>(lower));
        ocp_nlp_constraints_model_set(handle->config, handle->dims,
                                      handle->input, handle->output, stage,
                                      "ubu", const_cast<double *>(upper));
    }
    return 0;
}

extern "C" int avoid_mpc_acados_set_warm_start(
    AvoidMpcAcadosHandle *handle, const double *x, int x_size,
    const double *u, int u_size) {
    if (handle == nullptr) {
        return -1;
    }
    if (x != nullptr && x_size != (handle->horizon + 1) * kNx) {
        return -2;
    }
    if (u != nullptr && u_size != handle->horizon * kNu) {
        return -3;
    }
    for (int stage = 0; stage < handle->horizon; ++stage) {
        if (x != nullptr) {
            ocp_nlp_out_set(handle->config, handle->dims, handle->output,
                            handle->input, stage, "x",
                            const_cast<double *>(x + stage * kNx));
        }
        if (u != nullptr) {
            ocp_nlp_out_set(handle->config, handle->dims, handle->output,
                            handle->input, stage, "u",
                            const_cast<double *>(u + stage * kNu));
        }
    }
    if (x != nullptr) {
        ocp_nlp_out_set(handle->config, handle->dims, handle->output,
                        handle->input, handle->horizon, "x",
                        const_cast<double *>(x + handle->horizon * kNx));
    }
    return 0;
}

extern "C" int avoid_mpc_acados_solve(
    AvoidMpcAcadosHandle *handle, const double *problem_data,
    int problem_data_size, double first_control[3], double *x_trajectory,
    int x_trajectory_size, double *u_trajectory, int u_trajectory_size,
    double *objective, double *elapsed_ms) {
    if (handle == nullptr || problem_data == nullptr ||
        first_control == nullptr) {
        return -1;
    }
    const int n = handle->horizon;
    if (problem_data_size != ProblemDataSize(n)) {
        return -2;
    }
    if (x_trajectory != nullptr && x_trajectory_size != (n + 1) * kNx) {
        return -3;
    }
    if (u_trajectory != nullptr && u_trajectory_size != n * kNu) {
        return -4;
    }

    const int ref_offset = kNx;
    const int coeff_offset = ref_offset + n * kNx;
    const int target_offset = coeff_offset + n * kNc;
    const int gain_offset = target_offset + kNx;
    const int tau_offset = gain_offset + kNu;
    const int weights_offset = tau_offset + kNu;

    const auto start = std::chrono::steady_clock::now();
    ocp_nlp_constraints_model_set(handle->config, handle->dims, handle->input,
                                  handle->output, 0, "lbx",
                                  const_cast<double *>(problem_data));
    ocp_nlp_constraints_model_set(handle->config, handle->dims, handle->input,
                                  handle->output, 0, "ubx",
                                  const_cast<double *>(problem_data));

    std::vector<double> stage_parameter(kNp, 0.0);
    for (int stage = 0; stage < n; ++stage) {
        int dst = 0;
        std::copy_n(problem_data + ref_offset + stage * kNx, kNx,
                    stage_parameter.data() + dst);
        dst += kNx;
        std::copy_n(problem_data + coeff_offset + stage * kNc, kNc,
                    stage_parameter.data() + dst);
        dst += kNc;
        std::copy_n(problem_data + target_offset, kNx,
                    stage_parameter.data() + dst);
        dst += kNx;
        std::copy_n(problem_data + tau_offset, kNu,
                    stage_parameter.data() + dst);
        dst += kNu;
        std::copy_n(problem_data + weights_offset, kNw,
                    stage_parameter.data() + dst);
        dst += kNw;
        stage_parameter[dst] = stage == n - 1 ? 1.0 : 0.0;
        stage_parameter[72] = handle->dt;
        std::copy_n(handle->rotation, 9, stage_parameter.data() + 73);
        std::copy_n(handle->drag, 3, stage_parameter.data() + 82);
        avoid_mpc_acados_acados_update_params(
            handle->capsule, stage, stage_parameter.data(), kNp);
    }
    std::fill(stage_parameter.begin(), stage_parameter.end(), 0.0);
    stage_parameter[72] = handle->dt;
    std::copy_n(handle->rotation, 9, stage_parameter.data() + 73);
    std::copy_n(handle->drag, 3, stage_parameter.data() + 82);
    avoid_mpc_acados_acados_update_params(
        handle->capsule, n, stage_parameter.data(), kNp);

    const int status = avoid_mpc_acados_acados_solve(handle->capsule);
    const auto end = std::chrono::steady_clock::now();
    if (elapsed_ms != nullptr) {
        *elapsed_ms =
            std::chrono::duration<double, std::milli>(end - start).count();
    }

    ocp_nlp_out_get(handle->config, handle->dims, handle->output, 0, "u",
                    first_control);
    if (x_trajectory != nullptr) {
        for (int stage = 0; stage <= n; ++stage) {
            ocp_nlp_out_get(handle->config, handle->dims, handle->output,
                            stage, "x", x_trajectory + stage * kNx);
        }
    }

    std::vector<double> local_u;
    double *all_u = u_trajectory;
    if (all_u == nullptr) {
        local_u.resize(n * kNu);
        all_u = local_u.data();
    }
    for (int stage = 0; stage < n; ++stage) {
        ocp_nlp_out_get(handle->config, handle->dims, handle->output, stage,
                        "u", all_u + stage * kNu);
    }

    if (objective != nullptr) {
        std::vector<double> local_x;
        const double *all_x = x_trajectory;
        if (all_x == nullptr) {
            local_x.resize((n + 1) * kNx);
            for (int stage = 0; stage <= n; ++stage) {
                ocp_nlp_out_get(handle->config, handle->dims, handle->output,
                                stage, "x", local_x.data() + stage * kNx);
            }
            all_x = local_x.data();
        }
        const double *weights = problem_data + weights_offset;
        double value = 0.0;
        for (int stage = 0; stage < n; ++stage) {
            const double *next_x = all_x + (stage + 1) * kNx;
            const double *ref = problem_data + ref_offset + stage * kNx;
            const double *coeff = problem_data + coeff_offset + stage * kNc;
            const double *control = all_u + stage * kNu;
            if (stage == n - 1) {
                for (int i = 0; i < kNx; ++i) {
                    const double delta = next_x[i] - problem_data[target_offset + i];
                    value += weights[i] * delta * delta;
                }
            } else {
                for (int i = 0; i < kNx; ++i) {
                    const double delta = next_x[i] - ref[i];
                    value += weights[kNx + i] * delta * delta;
                }
            }
            double collision_state[6];
            for (int i = 0; i < 3; ++i) {
                collision_state[i] = next_x[i] - ref[i];
                collision_state[i + 3] = next_x[i + 3];
            }
            value += weights[21] * CollisionCost(collision_state, coeff);
            const double centered_u[kNu] = {
                control[0], control[1], control[2] - kGravity};
            for (int i = 0; i < kNu; ++i) {
                value += weights[18 + i] * centered_u[i] * centered_u[i];
            }
        }
        *objective = value;
    }

    ocp_nlp_get(handle->solver, "sqp_iter", &handle->last_sqp_iterations);
    ocp_nlp_out_get(handle->config, handle->dims, handle->output, 0,
                    "kkt_norm_inf", &handle->last_kkt_norm);
    return status;
}

extern "C" int avoid_mpc_acados_last_sqp_iterations(
    const AvoidMpcAcadosHandle *handle) {
    return handle == nullptr ? -1 : handle->last_sqp_iterations;
}

extern "C" double avoid_mpc_acados_last_kkt_norm(
    const AvoidMpcAcadosHandle *handle) {
    return handle == nullptr ? INFINITY : handle->last_kkt_norm;
}

extern "C" const char *avoid_mpc_acados_status_string(int status) {
    switch (status) {
        case 0:
            return "success";
        case 1:
            return "NaN detected";
        case 2:
            return "maximum iterations reached";
        case 3:
            return "minimum step size reached";
        case 4:
            return "QP solver failure";
        case 5:
            return "ready";
        case 6:
            return "unbounded";
        case 7:
            return "timeout";
        case 8:
            return "QP scaling bounds not satisfied";
        case 9:
            return "infeasible";
        case -1:
            return "null argument or handle";
        case -2:
            return "wrong problem-data size or invalid bounds";
        case -3:
            return "wrong state-trajectory size";
        case -4:
            return "wrong control-trajectory size";
        default:
            return "unknown status";
    }
}
