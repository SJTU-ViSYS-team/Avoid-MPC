#include "VelocityYawController.h"

#include <cmath>
#include <limits>
#include <gtest/gtest.h>

namespace {
constexpr double kPi = 3.14159265358979323846;
}

TEST(VelocityYawControllerTest, AppliesFirstOrderResponse) {
    VelocityYawController controller;
    controller.Configure(1.0, 0.1);

    const double yaw = controller.Update(Eigen::Vector3d::UnitX(),
                                         Eigen::Vector3d::UnitY(), 1.0);

    EXPECT_NEAR(yaw, (1.0 - std::exp(-1.0)) * kPi / 2.0, 1e-12);
    EXPECT_GT(yaw, 0.0);
    EXPECT_LT(yaw, kPi / 2.0);
}

TEST(VelocityYawControllerTest, TakesShortestPathAcrossAngleBoundary) {
    VelocityYawController controller;
    controller.Configure(1.0, 0.1);
    const double initialYaw = 179.0 * kPi / 180.0;
    const double desiredYaw = -179.0 * kPi / 180.0;

    const double yaw = controller.Update(
        Eigen::Vector3d(std::cos(initialYaw), std::sin(initialYaw), 0.0),
        Eigen::Vector3d(std::cos(desiredYaw), std::sin(desiredYaw), 0.0), 0.1);

    const double movement =
        VelocityYawController::NormalizeAngle(yaw - initialYaw);
    EXPECT_GT(movement, 0.0);
    EXPECT_LT(movement, 2.0 * kPi / 180.0);
}

TEST(VelocityYawControllerTest, HoldsYawBelowSpeedThreshold) {
    VelocityYawController controller;
    controller.Configure(0.5, 0.2);

    const double yaw = controller.Update(
        Eigen::Vector3d(std::cos(0.7), std::sin(0.7), 0.0),
        Eigen::Vector3d(0.01, 0.01, 0.0), 0.1);

    EXPECT_DOUBLE_EQ(yaw, 0.7);
}

TEST(VelocityYawControllerTest, NormalizesXYProjectionsAndIgnoresHeight) {
    VelocityYawController controller;
    controller.Configure(1.0, 0.1);

    const double yaw = controller.Update(Eigen::Vector3d(0.3, 0.0, 0.95),
                                         Eigen::Vector3d(0.0, -4.0, 8.0), 1.0);

    EXPECT_NEAR(yaw, -(1.0 - std::exp(-1.0)) * kPi / 2.0, 1e-12);
}

TEST(VelocityYawControllerTest, UsesMeasuredHeadingOnEveryUpdate) {
    VelocityYawController controller;
    controller.Configure(1.0, 0.1);
    controller.Update(Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(), 1.0);
    const double measuredYaw = -kPi / 4.0;

    const double yaw = controller.Update(
        Eigen::Vector3d(std::cos(measuredYaw), std::sin(measuredYaw), 0.0),
        Eigen::Vector3d::UnitY(), 1.0);

    EXPECT_NEAR(yaw, measuredYaw + (1.0 - std::exp(-1.0)) * 3.0 * kPi / 4.0,
                1e-12);
}

TEST(VelocityYawControllerTest, HandlesAlignedAndOppositeDirections) {
    VelocityYawController controller;
    controller.Configure(1.0, 0.1);
    EXPECT_DOUBLE_EQ(controller.Update(Eigen::Vector3d::UnitX(),
                                       Eigen::Vector3d::UnitX(), 1.0), 0.0);
    EXPECT_NEAR(controller.Update(Eigen::Vector3d::UnitX(),
                                   -Eigen::Vector3d::UnitX(), 1.0),
                (1.0 - std::exp(-1.0)) * kPi, 1e-12);
}

TEST(VelocityYawControllerTest, HoldsYawForDegenerateProjections) {
    VelocityYawController controller;
    controller.Configure(1.0, 0.0);
    const double yaw = controller.Update(Eigen::Vector3d::UnitY(),
                                         Eigen::Vector3d::UnitY(), 0.1);

    EXPECT_DOUBLE_EQ(controller.Update(Eigen::Vector3d::UnitZ(),
                                       Eigen::Vector3d::UnitX(), 0.1), yaw);
    EXPECT_DOUBLE_EQ(controller.Update(Eigen::Vector3d::UnitX(),
                                       Eigen::Vector3d::UnitZ(), 0.1), yaw);
}

TEST(VelocityYawControllerTest, HoldsYawForInvalidInput) {
    VelocityYawController controller;
    const double yaw = controller.Update(Eigen::Vector3d::UnitY(),
                                         Eigen::Vector3d::UnitY(), 0.1);
    const double nan = std::numeric_limits<double>::quiet_NaN();

    EXPECT_DOUBLE_EQ(controller.Update(Eigen::Vector3d(nan, 0.0, 0.0),
                                       Eigen::Vector3d::UnitX(), 0.1), yaw);
    EXPECT_DOUBLE_EQ(controller.Update(Eigen::Vector3d::UnitX(),
                                       Eigen::Vector3d(0.0, nan, 0.0), 0.1), yaw);
    EXPECT_DOUBLE_EQ(controller.Update(Eigen::Vector3d::UnitX(),
                                       Eigen::Vector3d::UnitY(), nan), yaw);
}
