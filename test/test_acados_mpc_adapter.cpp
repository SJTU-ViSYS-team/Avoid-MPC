#include "AcadosMpc.h"
#include "AvoidMpcAcados.h"
#include "MpcBlockageRecovery.h"

#include <gtest/gtest.h>

#include <cmath>
#include <dlfcn.h>
#include <stdexcept>
#include <vector>

#ifndef AVOID_MPC_ACADOS_TEST_LIBRARY
#error "AVOID_MPC_ACADOS_TEST_LIBRARY must name the generated solver"
#endif

namespace {
constexpr int kNx = 9;
constexpr int kCoeffDim = 28;

int SolverHorizon() {
    void *library = dlopen(AVOID_MPC_ACADOS_TEST_LIBRARY, RTLD_NOW | RTLD_LOCAL);
    if (library == nullptr) {
        throw std::runtime_error("could not load test solver");
    }
    auto create = reinterpret_cast<AvoidMpcAcadosHandle *(*)()>(
        dlsym(library, "avoid_mpc_acados_create"));
    auto horizon = reinterpret_cast<int (*)(const AvoidMpcAcadosHandle *)>(
        dlsym(library, "avoid_mpc_acados_horizon"));
    auto destroy = reinterpret_cast<void (*)(AvoidMpcAcadosHandle *)>(
        dlsym(library, "avoid_mpc_acados_destroy"));
    if (create == nullptr || horizon == nullptr || destroy == nullptr) {
        dlclose(library);
        throw std::runtime_error("missing test solver ABI");
    }
    auto *handle = create();
    const int result = horizon(handle);
    destroy(handle);
    dlclose(library);
    return result;
}
}

TEST(AcadosMpcAdapter, SolvesThroughGeneratedSharedLibrary) {
    const int kN = SolverHorizon();
    ASSERT_GT(kN, 0);
    AcadosMpc mpc(kN, 0.033, AVOID_MPC_ACADOS_TEST_LIBRARY);
    std::vector<double> weights(22, 1.0);
    weights.back() = 0.0;
    mpc.SetupWeights(weights);
    mpc.SetupTau({6.0, 6.0, 12.0});
    mpc.SetupGains({1.0, 1.0, 1.0});
    mpc.SetDroneAccelLimits(5.0, 15.0, 10.0);
    mpc.SetInitialWaypoints(
        std::vector<std::vector<double>>(kN, std::vector<double>(kNx, 0.0)));

    std::vector<double> parameters(
        kNx + kN * kNx + kN * kCoeffDim + kNx, 0.0);
    std::vector<double> control;
    std::vector<std::vector<double>> trajectory;
    const double objective = mpc.Solve(parameters, control, trajectory);

    ASSERT_TRUE(std::isfinite(objective));
    ASSERT_EQ(control.size(), 3U);
    EXPECT_NEAR(control[0], 0.0, 1.0e-9);
    EXPECT_NEAR(control[1], 0.0, 1.0e-9);
    EXPECT_NEAR(control[2], 9.81, 1.0e-9);
    ASSERT_EQ(trajectory.size(), static_cast<std::size_t>(kN));
    for (const auto &stage : trajectory) {
        EXPECT_EQ(stage.size(), 12U);
    }
}

TEST(AcadosMpcAdapter, RecoversFromSmallBackwardVelocityAtHover) {
    const int n = SolverHorizon();
    ASSERT_GT(n, 0);
    AcadosMpc mpc(n, 0.033, AVOID_MPC_ACADOS_TEST_LIBRARY);
    std::vector<double> weights(22, 1.0);
    weights.back() = 0.0;
    mpc.SetupWeights(weights);
    mpc.SetupTau({6.0, 6.0, 12.0});
    mpc.SetDroneAccelLimits(5.0, 15.0, 5.0);
    std::vector<double> parameters(kNx + n * (kNx + kCoeffDim) + kNx, 0.0);
    parameters[3] = -0.02;
    parameters[6] = -0.1;
    std::vector<double> control;
    std::vector<std::vector<double>> trajectory;
    const double objective = mpc.Solve(parameters, control, trajectory);
    ASSERT_TRUE(std::isfinite(objective));
    ASSERT_EQ(control.size(), 3U);
    EXPECT_GE(control[0], -5.0 - 1.0e-6);
    EXPECT_LE(control[0], 5.0 + 1.0e-6);
    EXPECT_GE(control[2], 5.0 - 1.0e-6);
    EXPECT_LE(control[2], 15.0 + 1.0e-6);
    ASSERT_EQ(trajectory.size(), static_cast<std::size_t>(n));
    EXPECT_NEAR(trajectory[0][3], -0.02, 1.0e-6);
    EXPECT_NEAR(trajectory[0][6], -0.1, 1.0e-6);
    ASSERT_GT(trajectory.size(), 1U);
    EXPECT_LT(trajectory[1][0], 0.0);
}

TEST(AcadosMpcAdapter, RuntimeHorizonAndDtDrivePredictedStates) {
    for (const int n : {1, 30, 60}) {
        for (const double dt : {0.033, 0.066}) {
            SCOPED_TRACE("N=" + std::to_string(n) + " dt=" + std::to_string(dt));
            AcadosMpc mpc(n, dt, AVOID_MPC_ACADOS_TEST_LIBRARY);
            EXPECT_TRUE(std::isnan(mpc.GetPredictedPositionDelta()));
            std::vector<double> weights(22, 0.0);
            weights[18] = weights[19] = weights[20] = 1.0;
            mpc.SetupWeights(weights);
            mpc.SetupTau({6.0, 6.0, 12.0});
            mpc.SetDroneAccelLimits(9.81, 9.81, 0.0);
            std::vector<double> parameters(kNx + n * (kNx + kCoeffDim) + kNx, 0.0);
            parameters[3] = 1.0;
            std::vector<double> control;
            std::vector<std::vector<double>> trajectory;
            ASSERT_TRUE(std::isfinite(mpc.Solve(parameters, control, trajectory)));
            ASSERT_EQ(trajectory.size(), static_cast<size_t>(n));
            // Include x_N, even for N=1 where the packed path has only x_0.
            EXPECT_NEAR(mpc.GetPredictedPositionDelta(), n * dt, 1e-8);
            // Packed trajectory includes x_0..x_(N-1). With no drag and
            // fixed hover control, each stage moves exactly velocity * dt.
            for (int stage = 0; stage < n; ++stage) {
                EXPECT_NEAR(trajectory[stage][0], stage * dt, 1e-8);
                EXPECT_NEAR(trajectory[stage][3], 1.0, 1e-8);
            }
        }
    }
}

TEST(AcadosMpcAdapter, BlockageWeightChangesReachSolverAndRestoreObjective) {
    const int n = 30;
    AcadosMpc mpc(n, .033, AVOID_MPC_ACADOS_TEST_LIBRARY);
    std::vector<double> weights(22, 0.0);
    weights[18] = weights[19] = weights[20] = 1.0;
    weights.back() = 20.0;
    MpcBlockageRecovery recovery;
    recovery.Configure(weights, .1);
    mpc.SetupWeights(recovery.Weights());
    mpc.SetupTau({6.0, 6.0, 12.0});
    mpc.SetDroneAccelLimits(9.81, 9.81, 0.0);
    std::vector<double> parameters(kNx + n * (kNx + kCoeffDim) + kNx, 0.0);
    for (int stage = 0; stage < n; ++stage) {
        parameters[kNx + n * kNx + stage * kCoeffDim + 27] = 2.0;
    }
    std::vector<double> control;
    std::vector<std::vector<double>> trajectory;
    const double baseline = mpc.Solve(parameters, control, trajectory);
    ASSERT_TRUE(std::isfinite(baseline));
    ASSERT_GT(baseline, 0.0);
    ASSERT_TRUE(recovery.Update(mpc.GetPredictedPositionDelta()));
    mpc.SetupWeights(recovery.Weights());
    EXPECT_NEAR(mpc.Solve(parameters, control, trajectory), baseline * .5, 1e-8);
    EXPECT_FALSE(recovery.Update(mpc.GetPredictedPositionDelta()));
    ASSERT_TRUE(recovery.Update(.2));
    mpc.SetupWeights(recovery.Weights());
    EXPECT_NEAR(mpc.Solve(parameters, control, trajectory), baseline, 1e-8);

    // A rejected solve must not leave a previous displacement usable.
    EXPECT_THROW(mpc.Solve({}, control, trajectory), std::invalid_argument);
    EXPECT_TRUE(std::isnan(mpc.GetPredictedPositionDelta()));
}

TEST(AcadosMpcAdapter, RejectsInvalidRuntimeConfiguration) {
    EXPECT_THROW(AcadosMpc(0, .033, AVOID_MPC_ACADOS_TEST_LIBRARY), std::invalid_argument);
    EXPECT_THROW(AcadosMpc(30, 0., AVOID_MPC_ACADOS_TEST_LIBRARY), std::invalid_argument);
    EXPECT_THROW(AcadosMpc(30, NAN, AVOID_MPC_ACADOS_TEST_LIBRARY), std::invalid_argument);
    EXPECT_THROW(AcadosMpc(30, INFINITY, AVOID_MPC_ACADOS_TEST_LIBRARY), std::invalid_argument);
}

TEST(AcadosMpcAdapter, RuntimeDtAlsoChangesPredictedStateObjective) {
    for (const double dt : {.033, .066}) {
        AcadosMpc mpc(1, dt, AVOID_MPC_ACADOS_TEST_LIBRARY);
        std::vector<double> weights(22, 0.0);
        weights[0] = 1.0;
        weights[18] = weights[19] = weights[20] = 1.0;
        mpc.SetupWeights(weights);
        mpc.SetupTau({6.0, 6.0, 12.0});
        mpc.SetDroneAccelLimits(5.0, 15.0, 10.0);
        std::vector<double> parameters(kNx + kNx + kCoeffDim + kNx, 0.0);
        parameters[3] = 1.0;
        std::vector<double> control;
        std::vector<std::vector<double>> trajectory;
        const double objective = mpc.Solve(parameters, control, trajectory);
        ASSERT_TRUE(std::isfinite(objective));
        // Exact linear-system response is independent of the generated code.
        // For one step, minimize (dt + response * ux)^2 + ux^2.
        const double response = .5 * dt * dt - dt / 6.0 +
                                 (1.0 - std::exp(-6.0 * dt)) / 36.0;
        const double expectedUx = -response * dt / (1.0 + response * response);
        EXPECT_NEAR(control[0], expectedUx, 1e-9);
        const double expectedX = dt + response * expectedUx;
        EXPECT_NEAR(objective, expectedX * expectedX + expectedUx * expectedUx, 1e-9);
    }
}

TEST(AcadosMpcAdapter, NextPredictionUsesX1IncludingSingleStepHorizon) {
    for (const int n : {1, 30}) {
        constexpr double dt = .033;
        AcadosMpc mpc(n, dt, AVOID_MPC_ACADOS_TEST_LIBRARY);
        EXPECT_TRUE(mpc.GetNextPredictedState().empty());
        std::vector<double> weights(22, 0.0);
        weights[18] = weights[19] = weights[20] = 1.0;
        mpc.SetupWeights(weights);
        mpc.SetupTau({6.0, 6.0, 12.0});
        mpc.SetDroneAccelLimits(9.81, 9.81, 0.0);
        std::vector<double> parameters(kNx + n * (kNx + kCoeffDim) + kNx, 0.0);
        parameters[3] = 2.0;
        parameters[6] = 1.0;
        std::vector<double> control;
        std::vector<std::vector<double>> trajectory;
        ASSERT_TRUE(std::isfinite(mpc.Solve(parameters, control, trajectory)));
        const auto next = mpc.GetNextPredictedState();
        ASSERT_EQ(next.size(), 9U);
        EXPECT_NEAR(next[6], std::exp(-6.0 * dt), 1e-8);
        EXPECT_NEAR(next[3], 2.0 + (1.0 - std::exp(-6.0 * dt)) / 6.0, 1e-8);
        EXPECT_NE(next[6], trajectory[0][6]);
        if (n > 1) {
            for (int axis = 0; axis < kNx; ++axis) {
                EXPECT_DOUBLE_EQ(next[axis], trajectory[1][axis]);
            }
        }
        EXPECT_THROW(mpc.Solve({}, control, trajectory), std::invalid_argument);
        EXPECT_TRUE(mpc.GetNextPredictedState().empty());
    }
}

TEST(AcadosMpcAdapter, IdentifiedWorldDynamicsRemainCorrectInRotatedHorizon) {
    constexpr double dt = .033;
    const double c = std::sqrt(.5);
    AcadosMpc mpc(1, dt, AVOID_MPC_ACADOS_TEST_LIBRARY);
    std::vector<double> weights(22, 0.0);
    weights[18] = weights[19] = weights[20] = 1.0;
    mpc.SetupWeights(weights);
    mpc.SetupTau({4., 8., 12.});
    mpc.SetupDynamics({.2, .4, .1}, {c, -c, 0, c, c, 0, 0, 0, 1});
    mpc.SetDroneAccelLimits(9.81, 9.81, 0.);
    std::vector<double> parameters(kNx + kNx + kCoeffDim + kNx, 0.0);
    // world v=[1,0,0], a=[1,0,0], rotated into solver coordinates.
    parameters[3] = parameters[6] = c;
    parameters[4] = parameters[7] = -c;
    std::vector<double> u;
    std::vector<std::vector<double>> trajectory;
    ASSERT_TRUE(std::isfinite(mpc.Solve(parameters, u, trajectory)));
    const auto &x = mpc.GetNextPredictedState();
    const double expectedA = std::exp(-4. * dt);
    const double expectedV = std::exp(-.2 * dt) +
        (std::exp(-.2 * dt) - expectedA) / (4. - .2);
    EXPECT_NEAR(c * x[6] - c * x[7], expectedA, 1e-8);
    EXPECT_NEAR(c * x[6] + c * x[7], 0., 1e-8);
    EXPECT_NEAR(c * x[3] - c * x[4], expectedV, 1e-8);
    EXPECT_NEAR(c * x[3] + c * x[4], 0., 1e-8);
    EXPECT_THROW(mpc.SetupDynamics({-.1, 0, 0}, {1,0,0,0,1,0,0,0,1}), std::invalid_argument);
    EXPECT_THROW(mpc.SetupDynamics({0,0,0}, {0,0,0,0,0,0,0,0,0}), std::invalid_argument);
}
