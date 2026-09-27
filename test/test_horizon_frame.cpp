#include "HorizonFrame.h"

#include <Eigen/Geometry>
#include <gtest/gtest.h>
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
