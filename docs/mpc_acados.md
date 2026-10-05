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
