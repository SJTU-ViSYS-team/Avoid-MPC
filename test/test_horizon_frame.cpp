#include "HorizonFrame.h"

#include <Eigen/Geometry>
#include <gtest/gtest.h>
#include <limits>
#include <stdexcept>
#include <vector>

TEST(HorizonFrameTest, RoundTripsMpcState) {
    Eigen::Matrix4d referenceTwb = Eigen::Matrix4d::Identity();
    referenceTwb.block<3, 3>(0, 0) =
        Eigen::AngleAxisd(0.8, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
        Eigen::AngleAxisd(-0.3, Eigen::Vector3d::UnitY()).toRotationMatrix();
    referenceTwb.block<3, 1>(0, 3) = Eigen::Vector3d(3.0, -2.0, 1.0);
    const HorizonFrame frame(referenceTwb);
    const std::vector<double> worldState = {
        5.0, 1.0, 2.0, 2.0, -0.5, 0.3, 0.4, 0.2, -0.1};

    const std::vector<double> roundTrip = frame.HorizonToWorldState(
        frame.WorldToHorizonState(worldState));

    ASSERT_EQ(roundTrip.size(), worldState.size());
    for (std::size_t i = 0; i < worldState.size(); ++i) {
        EXPECT_NEAR(roundTrip[i], worldState[i], 1e-12);
    }
}

TEST(HorizonFrameTest, RotatesControlWithoutTranslatingIt) {
    Eigen::Matrix4d referenceTwb = Eigen::Matrix4d::Identity();
    referenceTwb.block<3, 3>(0, 0) =
        Eigen::AngleAxisd(1.5707963267948966,
                          Eigen::Vector3d::UnitZ()).toRotationMatrix();
    referenceTwb.block<3, 1>(0, 3) = Eigen::Vector3d(100.0, 200.0, 3.0);
    const HorizonFrame frame(referenceTwb);

    const Eigen::Vector3d world =
        frame.HorizonToWorldVector(Eigen::Vector3d(2.0, 0.0, 9.81));

    EXPECT_NEAR(world.x(), 0.0, 1e-12);
    EXPECT_NEAR(world.y(), 2.0, 1e-12);
    EXPECT_NEAR(world.z(), 9.81, 1e-12);
}

TEST(HorizonFrameTest, PreservesCollisionCostBetweenLiveAndReferenceHorizons) {
    Eigen::Matrix4d livePose = Eigen::Matrix4d::Identity();
    livePose.block<3, 3>(0, 0) = Eigen::AngleAxisd(.8, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    livePose.block<3, 1>(0, 3) = Eigen::Vector3d(4., -2., 1.);
    Eigen::Matrix4d referencePose = Eigen::Matrix4d::Identity();
    referencePose.block<3, 3>(0, 0) = Eigen::AngleAxisd(-.4, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    referencePose.block<3, 1>(0, 3) = Eigen::Vector3d(-3., 5., .6);
    const HorizonFrame live(livePose), reference(referencePose);
    Eigen::Matrix<double, 6, 6> factor;
    for (int row = 0; row < 6; ++row) {
        for (int col = 0; col < 6; ++col) factor(row, col) = .03 * (1 + row * 6 + col);
    }
    const Eigen::Matrix<double, 6, 6> liveQ =
        factor.transpose() * factor + Eigen::Matrix<double, 6, 6>::Identity();
    const Eigen::Matrix<double, 6, 1> liveG =
        (Eigen::Matrix<double, 6, 1>() << .3, -.4, .7, -.2, .6, -.8).finished();
    Eigen::Matrix<double, 6, 6> liveToWorld = Eigen::Matrix<double, 6, 6>::Zero();
    liveToWorld.block<3, 3>(0, 0) = HorizonFrame::MakeRotation(livePose);
    liveToWorld.block<3, 3>(3, 3) = HorizonFrame::MakeRotation(livePose);
    const Eigen::Matrix<double, 6, 6> worldQ = liveToWorld * liveQ * liveToWorld.transpose();
    const Eigen::Matrix<double, 6, 1> worldG = liveToWorld * liveG;
    std::vector<double> worldCoefficients;
    for (double scale : {1., 2.}) {
        for (int row = 0; row < 6; ++row) {
            for (int col = row; col < 6; ++col) worldCoefficients.push_back(scale * worldQ(row, col));
        }
        for (int axis = 0; axis < 6; ++axis) worldCoefficients.push_back(scale * worldG(axis));
        worldCoefficients.push_back(scale * 1.7);
    }
    const auto coefficients = reference.WorldToHorizonCostCoefficients(worldCoefficients);
    ASSERT_EQ(coefficients.size(), 56U);
    // The centre can be a waypoint after applying the learned displacement.
    const std::vector<double> centreWorld = {6., 1., 1.8, 0., 0., 0., 0., 0., 0.};
    const auto centreLive = live.WorldToHorizonState(centreWorld);
    const auto centreReference = reference.WorldToHorizonState(centreWorld);
    for (const auto &stateWorld : std::vector<std::vector<double>>{
            {5., 2., 1.4, 1.2, -.3, .2, .1, .2, -.4},
            {7., -.5, 2., -.4, .6, -.1, -.2, .4, .1}}) {
        const auto stateLive = live.WorldToHorizonState(stateWorld);
        const auto stateReference = reference.WorldToHorizonState(stateWorld);
        Eigen::Matrix<double, 6, 1> zLive, zReference;
        for (int axis = 0; axis < 3; ++axis) {
            zLive(axis) = stateLive[axis] - centreLive[axis];
            zReference(axis) = stateReference[axis] - centreReference[axis];
            zLive(axis + 3) = stateLive[axis + 3];
            zReference(axis + 3) = stateReference[axis + 3];
        }
        for (std::size_t batch = 0; batch < 2; ++batch) {
            Eigen::Matrix<double, 6, 6> referenceQ;
            Eigen::Matrix<double, 6, 1> referenceG;
            std::size_t index = batch * 28;
            for (int row = 0; row < 6; ++row) {
                for (int col = row; col < 6; ++col) referenceQ(row, col) = referenceQ(col, row) = coefficients[index++];
            }
            for (int axis = 0; axis < 6; ++axis) referenceG(axis) = coefficients[index++];
            const double expected = (batch + 1) * (zLive.dot(liveQ * zLive) + liveG.dot(zLive) + 1.7);
            const double actual = zReference.dot(referenceQ * zReference) + referenceG.dot(zReference) + coefficients[index];
            EXPECT_NEAR(actual, expected, 1e-10);
            EXPECT_DOUBLE_EQ(coefficients[index], worldCoefficients[index]);
        }
    }
}

TEST(HorizonFrameTest, RejectsMalformedCollisionPolynomials) {
    const HorizonFrame frame(Eigen::Matrix4d::Identity());
    EXPECT_THROW(frame.WorldToHorizonCostCoefficients({}), std::invalid_argument);
    EXPECT_THROW(frame.WorldToHorizonCostCoefficients(std::vector<double>(27, 0.)), std::invalid_argument);
    std::vector<double> coefficients(28, 0.);
    coefficients[21] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(frame.WorldToHorizonCostCoefficients(coefficients), std::invalid_argument);
}
