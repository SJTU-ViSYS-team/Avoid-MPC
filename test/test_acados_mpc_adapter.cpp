#include "AcadosMpc.h"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#ifndef AVOID_MPC_ACADOS_TEST_LIBRARY
#error "AVOID_MPC_ACADOS_TEST_LIBRARY must name the generated solver"
#endif

namespace {
constexpr int kN = 30;
constexpr int kNx = 9;
constexpr int kCoeffDim = 28;
}

TEST(AcadosMpcAdapter, SolvesThroughGeneratedSharedLibrary) {
    AcadosMpc mpc(1.0, 0.033, AVOID_MPC_ACADOS_TEST_LIBRARY);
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
