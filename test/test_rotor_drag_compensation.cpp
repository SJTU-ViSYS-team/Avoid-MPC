#include "RotorDragCompensation.h"

#include <gtest/gtest.h>
#include <limits>

TEST(RotorDragCompensation, AddsCompensationAlongVelocityForIsotropicDrag) {
    const Eigen::Vector3d velocity(2.0, -3.0, 4.0);
    const auto compensation = PredictRotorDragCompensation(
        Eigen::Vector3d(5.0, -2.0, 1.0), velocity, 0.7,
        Eigen::Vector3d::Constant(0.1));
    EXPECT_TRUE(compensation.isApprox(0.1 * velocity, 1e-12));
    EXPECT_GT(compensation.dot(velocity), 0.0);
}

TEST(RotorDragCompensation, HoverAddsGravityBeforeConstructingAttitude) {
    const auto compensation = PredictRotorDragCompensation(
        Eigen::Vector3d::Zero(), Eigen::Vector3d(2.0, 3.0, 4.0), 0.0,
        Eigen::Vector3d(0.2, 0.4, 0.8));
    EXPECT_TRUE(compensation.isApprox(Eigen::Vector3d(0.4, 1.2, 3.2), 1e-12));
}

TEST(RotorDragCompensation, PredictedTiltRotatesAnisotropicBodyDragIntoWorld) {
    // 45-degree tilt around world Y. Its XZ drag block is [[.5,.3],[.3,.5]].
    const auto compensation = PredictRotorDragCompensation(
        Eigen::Vector3d(9.81, 0.0, 0.0), Eigen::Vector3d(2.0, 3.0, 4.0), 0.0,
        Eigen::Vector3d(0.2, 0.4, 0.8));
    EXPECT_TRUE(compensation.isApprox(Eigen::Vector3d(2.2, 1.2, 2.6), 1e-12));
}

TEST(RotorDragCompensation, CommandYawRotatesTheBodyAxes) {
    const auto compensation = PredictRotorDragCompensation(
        Eigen::Vector3d::Zero(), Eigen::Vector3d(2.0, 3.0, 4.0),
        std::acos(-1.0) / 2.0, Eigen::Vector3d(0.2, 0.4, 0.8));
    EXPECT_TRUE(compensation.isApprox(Eigen::Vector3d(0.8, 0.6, 3.2), 1e-12));
}

TEST(RotorDragCompensation, ZeroCoefficientsOrVelocityGiveZeroCompensation) {
    EXPECT_TRUE(PredictRotorDragCompensation(
        Eigen::Vector3d(1.0, 2.0, 3.0), Eigen::Vector3d(4.0, 5.0, 6.0), 0.4,
        Eigen::Vector3d::Zero()).isZero());
    EXPECT_TRUE(PredictRotorDragCompensation(
        Eigen::Vector3d(1.0, 2.0, 3.0), Eigen::Vector3d::Zero(), 0.4,
        Eigen::Vector3d::Constant(0.1)).isZero());
}

TEST(RotorDragCompensation, DegenerateThrustDoesNotProduceNan) {
    const Eigen::Vector3d velocity(2.0, 3.0, 4.0);
    const Eigen::Vector3d coefficients = Eigen::Vector3d::Constant(0.1);
    EXPECT_TRUE(PredictRotorDragCompensation(
        Eigen::Vector3d(0.0, 0.0, -9.81), velocity, 0.0, coefficients).isZero());
    const auto aligned = PredictRotorDragCompensation(
        Eigen::Vector3d(1.0, 0.0, -9.81), velocity, 0.0, coefficients);
    EXPECT_TRUE(aligned.allFinite());
    EXPECT_TRUE(aligned.isApprox(0.1 * velocity, 1e-12));
    EXPECT_TRUE(PredictRotorDragCompensation(
        Eigen::Vector3d::Zero(), velocity,
        std::numeric_limits<double>::quiet_NaN(), coefficients).isZero());
}

TEST(RotorDragCompensation, QuadraticTermPreservesVelocitySignsAndSquareScaling) {
    const Eigen::Vector3d velocity(2.0, -3.0, 4.0);
    const Eigen::Vector3d quadratic(0.01, 0.01, 0.04);
    const auto compensation = PredictRotorDragCompensation(
        Eigen::Vector3d::Zero(), velocity, 0.0,
        Eigen::Vector3d::Zero(), quadratic);
    EXPECT_TRUE(compensation.isApprox(Eigen::Vector3d(0.04, -0.09, 0.64), 1e-12));
    EXPECT_TRUE(PredictRotorDragCompensation(
        Eigen::Vector3d::Zero(), -velocity, 0.0,
        Eigen::Vector3d::Zero(), quadratic).isApprox(-compensation, 1e-12));
    EXPECT_TRUE(PredictRotorDragCompensation(
        Eigen::Vector3d::Zero(), 2.0 * velocity, 0.0,
        Eigen::Vector3d::Zero(), quadratic).isApprox(4.0 * compensation, 1e-12));
}

TEST(RotorDragCompensation, CombinesLinearAndQuadraticDragInPredictedBodyFrame) {
    // 45-degree Y tilt: world velocity corresponding to body velocity [2,-3,4].
    const double rootTwo = std::sqrt(2.0);
    const Eigen::Vector3d worldVelocity(6.0 / rootTwo, -3.0, 2.0 / rootTwo);
    const auto compensation = PredictRotorDragCompensation(
        Eigen::Vector3d(9.81, 0.0, 0.0), worldVelocity, 0.0,
        Eigen::Vector3d(0.2, 0.4, 0.8), Eigen::Vector3d(0.01, 0.02, 0.04));
    // Body compensation is [.44,-1.38,3.84], rotated back to the world frame.
    EXPECT_TRUE(compensation.isApprox(
        Eigen::Vector3d(4.28 / rootTwo, -1.38, 3.4 / rootTwo), 1e-12));
    EXPECT_GT(compensation.dot(worldVelocity), 0.0);
}

TEST(RotorDragCompensation, QuadraticDragUsesCommandYaw) {
    const auto compensation = PredictRotorDragCompensation(
        Eigen::Vector3d::Zero(), Eigen::Vector3d(2.0, 3.0, 4.0),
        std::acos(-1.0) / 2.0, Eigen::Vector3d(0.1, 0.2, 0.3),
        Eigen::Vector3d(0.01, 0.02, 0.04));
    EXPECT_TRUE(compensation.isApprox(Eigen::Vector3d(0.48, 0.39, 1.84), 1e-12));
}

TEST(RotorDragCompensation, QuadraticDragIsZeroAtRestAndSafeForUndefinedAttitude) {
    const Eigen::Vector3d linear = Eigen::Vector3d::Constant(0.1);
    const Eigen::Vector3d quadratic(0.01, 0.01, 0.04);
    EXPECT_TRUE(PredictRotorDragCompensation(
        Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 0.0,
        linear, quadratic).isZero());
    EXPECT_TRUE(PredictRotorDragCompensation(
        Eigen::Vector3d(0.0, 0.0, -9.81), Eigen::Vector3d::Ones(), 0.0,
        linear, quadratic).isZero());
    EXPECT_TRUE(PredictRotorDragCompensation(
        Eigen::Vector3d::Zero(), Eigen::Vector3d::Ones(), 0.0, linear,
        Eigen::Vector3d(0.01, std::numeric_limits<double>::quiet_NaN(), 0.04)).isZero());
}
