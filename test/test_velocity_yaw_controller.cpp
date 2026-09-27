#include "VelocityYawController.h"

#include <cmath>
#include <gtest/gtest.h>

namespace {
constexpr double kPi = 3.14159265358979323846;
}

TEST(VelocityYawControllerTest, AppliesFirstOrderResponse) {
    VelocityYawController controller;
    controller.Configure(1.0, 0.1);

    const double yaw = controller.Update(0.0, 0.0, 1.0, 1.0);

    EXPECT_NEAR(yaw, (1.0 - std::exp(-1.0)) * kPi / 2.0, 1e-12);
    EXPECT_GT(yaw, 0.0);
    EXPECT_LT(yaw, kPi / 2.0);
}

TEST(VelocityYawControllerTest, TakesShortestPathAcrossAngleBoundary) {
    VelocityYawController controller;
    controller.Configure(1.0, 0.1);
    const double initialYaw = 179.0 * kPi / 180.0;
    const double desiredYaw = -179.0 * kPi / 180.0;

    const double yaw = controller.Update(initialYaw, std::cos(desiredYaw),
                                         std::sin(desiredYaw), 0.1);

    const double movement =
        VelocityYawController::NormalizeAngle(yaw - initialYaw);
    EXPECT_GT(movement, 0.0);
    EXPECT_LT(movement, 2.0 * kPi / 180.0);
}

TEST(VelocityYawControllerTest, HoldsYawBelowSpeedThreshold) {
    VelocityYawController controller;
    controller.Configure(0.5, 0.2);

    const double yaw = controller.Update(0.7, 0.01, 0.01, 0.1);

    EXPECT_DOUBLE_EQ(yaw, 0.7);
}
