#ifndef AVOID_MPC_ACADOS_H
#define AVOID_MPC_ACADOS_H

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Stable C ABI for the generated acados MPC solver.  The implementation is
 * usable from C++ without linking CasADi.  One handle must not be shared by
 * concurrent threads; create one handle per control thread instead.
 */
typedef struct AvoidMpcAcadosHandle AvoidMpcAcadosHandle;

enum {
    AVOID_MPC_ACADOS_STATE_DIM = 9,
    AVOID_MPC_ACADOS_CONTROL_DIM = 3,
    AVOID_MPC_ACADOS_COST_COEFF_DIM = 28,
    AVOID_MPC_ACADOS_WEIGHTS_DIM = 22
};

AvoidMpcAcadosHandle *avoid_mpc_acados_create(void);
/* Runtime shooting intervals and RK4 timestep; both must be positive.
 * The no-argument constructor uses the bundle's generated defaults.
 */
AvoidMpcAcadosHandle *avoid_mpc_acados_create_configured(int horizon_steps,
                                                       double dt);
void avoid_mpc_acados_destroy(AvoidMpcAcadosHandle *handle);

int avoid_mpc_acados_horizon(const AvoidMpcAcadosHandle *handle);
int avoid_mpc_acados_problem_data_size(const AvoidMpcAcadosHandle *handle);

/* Optional extension; packed problem_data is unchanged. R is row-major,
 * horizon-to-world (yaw only). drag contains world-axis linear rates (1/s).
 * tau in problem_data is interpreted in world axes when using this API.
 */
int avoid_mpc_acados_set_dynamics(AvoidMpcAcadosHandle *handle,
                                 const double drag[3], const double rotation[9]);

/* Update [ax, ay, az] command limits for every shooting stage. */
int avoid_mpc_acados_set_control_bounds(AvoidMpcAcadosHandle *handle,
                                        const double lower[3],
                                        const double upper[3]);

/*
 * Optional warm start. x has (N + 1) * 9 elements and u has N * 3 elements.
 * Either pointer may be NULL to leave that part of the iterate unchanged.
 */
int avoid_mpc_acados_set_warm_start(AvoidMpcAcadosHandle *handle,
                                    const double *x, int x_size,
                                    const double *u, int u_size);

/*
 * problem_data preserves the old CasADi parameter layout:
 *   initial_state[9], reference[N][9], collision_coeff[N][28], target[9],
 *   gains[3] (kept for ABI compatibility; unused by the original dynamics),
 *   tau[3], weights[22].
 *
 * x_trajectory may be NULL or have (N + 1) * 9 elements.
 * u_trajectory may be NULL or have N * 3 elements.
 * objective and elapsed_ms may be NULL.  elapsed_ms includes parameter
 * updates and the solve, which is the latency observed by a C++ caller.
 * Returns an acados status (0 means success); negative values are ABI/input
 * errors from this wrapper.
 */
int avoid_mpc_acados_solve(AvoidMpcAcadosHandle *handle,
                           const double *problem_data, int problem_data_size,
                           double first_control[3],
                           double *x_trajectory, int x_trajectory_size,
                           double *u_trajectory, int u_trajectory_size,
                           double *objective, double *elapsed_ms);

/* Statistics from the most recent solve. */
int avoid_mpc_acados_last_sqp_iterations(const AvoidMpcAcadosHandle *handle);
double avoid_mpc_acados_last_kkt_norm(const AvoidMpcAcadosHandle *handle);
const char *avoid_mpc_acados_status_string(int status);

#ifdef __cplusplus
}
#endif

#endif
