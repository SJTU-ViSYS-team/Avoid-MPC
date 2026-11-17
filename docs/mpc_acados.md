# acados obstacle MPC

`tools/mpc_obstacle_acados.py` reproduces the implemented objective and RK4
dynamics of `tools/mpc_obstacle_casadi.py`, then generates an acados SQP/HPIPM
solver and a stable C ABI.  The C++ runtime does not depend on CasADi.

## Generate

```bash
conda activate depth2cost
python tools/mpc_obstacle_acados.py --yaml config/mpc_parameters_latest.yaml
```

The deployable bundle is written to
`so/acados_mpc_collision_cost_v1/`. Keep all `.so` files in that directory
together; the main library uses `$ORIGIN` RPATH and needs no global acados
installation on a compatible Haswell-or-newer x86-64 Linux host (AVX2/FMA).

`AvoidanceStateMachine` uses `AcadosMpc`, which loads the bundle through the
stable C ABI and preserves the previous controller's parameter ordering, warm
start, acceleration limits, first-control output, and packed trajectory
format. The stable, latest, and Isaac launch files select this bundle by
default.

The YAML now uses an explicit integer step count and a runtime timestep:

```yaml
mpc_N: 30
mpc_dt: 0.033
```

The horizon duration is `mpc_N * mpc_dt` (0.99 seconds in this example).
`mpc_T` is no longer read. These values also determine reference-path length,
reference spacing, and the speed-dependent collision radius.

`AcadosMpc(N, dt, libraryPath)` passes both values to
`avoid_mpc_acados_create_configured(N, dt)`. The generated solver creates the
requested number of shooting intervals; stage parameter 72 contains `dt` for
both the RK4 transition and costs evaluated at the predicted next state. The
acados time grid also uses that timestep. Stage costs retain unit scaling.
All solver buffers, bounds, warm starts, and the goal-stage flag use the runtime
step count. Invalid nonpositive N or nonfinite/nonpositive dt is rejected.

After each successful solve, the controller checks `delta_p = ||p_N - p_0||`
using the full 3D initial and terminal solver positions (the packed visualization
path ends at `x_(N-1)`). When `delta_p < mpc_blocked_delta_p_threshold` (default
`0.1` meters), it sets the effective `collision_cost_weight` to half its YAML
value. Continued blockage keeps that same half-weight; it never halves
repeatedly. When `delta_p` reaches or exceeds the threshold, the original weight
is restored. Changes apply to the next solve, including the next iteration of
the current control cycle. Failed solves preserve the last blockage state;
leaving TASK restores the original weight. State changes are logged. The
threshold must be finite and positive. This displacement-only criterion also
classifies intentional hover as blocked.

Regenerate the bundle once for the current 85-parameter model.
After that, changing N or dt in YAML only requires restarting the controller;
it does not require generating another library. The no-argument C constructor
is retained and uses the generation-time defaults. The drag default and solver
algorithm/options are generation-time settings. The optional
`avoid_mpc_acados_set_dynamics` extension updates drag and the horizon rotation
at runtime; see [trajectory identification](system_identification.md).

Stage 0 is fixed to the supplied initial state. Predicted positions, including
the terminal state, have no hard bounds; control limits and RK4 dynamics remain
enforced. A small backward velocity at hover must be allowed to recover through
the acceleration-response dynamics instead of making the first step infeasible.
The linear dynamics and quadratic objective use a full SQP step.

On failure, `AcadosMpc` reports the acados status code and description, the
returned objective, solve time, and initial x/velocity/acceleration. A nonzero
solver status produces the controller's slowdown fallback even when the returned
objective is finite; the fallback NaN is not evidence of a NaN network output.

## C++ API

The published MPC acceleration command includes predicted rotor-drag
compensation. After the final successful solve, `GetNextPredictedState()`
provides `x_1 = [p_1, v_1, a_1]`, including when `mpc_N=1`. The controller
transforms this state into the world frame and constructs a body-to-world
rotation `R_1` with its Z axis along `a_1 + [0, 0, 9.81]` and heading from the
outgoing yaw command. Let `v_b = R_1^T v_1`,
`D = diag(rotor_drag_coefficients)`, and
`Q = diag(rotor_drag_quadratic_coefficients)`. Physical drag acceleration is
`-R_1 [D v_b + Q (v_b * abs(v_b))]`, so the published command is
`u_0 + R_1 [D v_b + Q (v_b * abs(v_b))]`. The product `v_b * abs(v_b)` is
componentwise and is evaluated in body coordinates before rotating back to
the world frame, preserving the sign of each body-axis velocity.

The linear coefficients are in inverse seconds; their fallback defaults are
`[0.1, 0.1, 0.1]`. Quadratic coefficients are in inverse meters and default
to zero if omitted. The base, latest, and B-spline DiffLab profiles explicitly
set quadratic coefficients to `[0.01, 0.01, 0.04]`, matching the nominal DiffLab
coefficients including its 4x vertical multiplier (without randomization).
Each profile retains its configured linear coefficients. AirSim keeps both
coefficient arrays zero. Set both arrays to zero to disable all compensation,
or just the quadratic array to zero for linear-only compensation. All values
must be finite and nonnegative. With equal linear coefficients, the linear
term reduces to a scalar times `v_1`; the quadratic term still depends on
attitude.

This is output compensation, separate from the generation-time
`use_drag_coefficient` dynamics option, and requires no solver regeneration.
The solver's bounds still constrain `u_0`; the final compensated command is
not clipped again. Slowdown fallback uses its existing feedback law. The independent
identification node consumes actual published commands when enabled.
An undefined free-fall thrust attitude produces zero compensation.

Include `include/AvoidMpcAcados.h`, link `libavoid_mpc_acados.so`, and create one
solver handle per control thread. The input layout intentionally matches the
legacy CasADi solver parameter vector.

```bash
g++ -std=c++17 test/test_mpc_acados_c_api.cpp \
  -Iinclude -Lso/acados_mpc_collision_cost_v1 -lavoid_mpc_acados \
  -Wl,-rpath,"$PWD/so/acados_mpc_collision_cost_v1" \
  -o /tmp/test_mpc_acados_c_api
```

## Benchmark

```bash
conda activate depth2cost
python test/benchmark_mpc_acados.py \
  --check \
  --output docs/mpc_acados_benchmark.json
```

The comparison uses identical parameters, warm starts, control bounds, and the
same four-substep RK4 model and unbounded predicted positions. It reports end-to-end steady-state wall latency, first
control error, full control/state-trajectory RMSE, and objective gap. It also
reports solve latency across independently initialized test cases so the
steady-state speedup is not the only performance number.
