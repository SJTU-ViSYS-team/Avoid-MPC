#include "DepthFov.h"

#include <gtest/gtest.h>

namespace {
Eigen::Matrix4d PoseAt(double x, double y, double z) {
    Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
    pose.block<3, 1>(0, 3) = Eigen::Vector3d(x, y, z);
    return pose;
}
}

TEST(DepthFov, ContainsOnlyPointsInsideConfiguredFrustum) {
    DepthFov fov;
    fov.Configure(Eigen::Matrix4d::Identity(), 1.0, 0.5, 10.0);

    EXPECT_TRUE(fov.Contains(Eigen::Matrix4d::Identity(), {0.0, 0.0, 5.0}));
    EXPECT_TRUE(fov.Contains(Eigen::Matrix4d::Identity(), {5.0, 2.5, 5.0}));
    EXPECT_FALSE(fov.Contains(Eigen::Matrix4d::Identity(), {5.1, 0.0, 5.0}));
    EXPECT_FALSE(fov.Contains(Eigen::Matrix4d::Identity(), {0.0, 2.6, 5.0}));
    EXPECT_FALSE(fov.Contains(Eigen::Matrix4d::Identity(), {0.0, 0.0, -1.0}));
    EXPECT_FALSE(fov.Contains(Eigen::Matrix4d::Identity(), {0.0, 0.0, 10.1}));
}

TEST(DepthFov, AppliesBodyToCameraExtrinsics) {
    DepthFov fov;
    Eigen::Matrix4d Tbc = Eigen::Matrix4d::Identity();
    Tbc.block<3, 1>(0, 3) = Eigen::Vector3d(1.0, 0.0, 0.0);
    fov.Configure(Tbc, 1.0, 1.0, 10.0);

    EXPECT_TRUE(fov.Contains(PoseAt(2.0, 0.0, 0.0), {3.0, 0.0, 5.0}));
    EXPECT_TRUE(fov.CameraPosition(PoseAt(2.0, 0.0, 0.0))
                    .isApprox(Eigen::Vector3d(3.0, 0.0, 0.0)));
}

TEST(DepthFov, UsesOpticalZAsForwardWithConfiguredCameraRotation) {
    DepthFov fov;
    Eigen::Matrix4d Tbc = Eigen::Matrix4d::Identity();
    Tbc.block<3, 3>(0, 0) << 0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0,
        -1.0, 0.0;
    fov.Configure(Tbc, 1.0, 0.75, 10.0);

    EXPECT_TRUE(fov.Contains(Eigen::Matrix4d::Identity(), {5.0, 0.0, 0.0}));
    EXPECT_FALSE(fov.Contains(Eigen::Matrix4d::Identity(), {-5.0, 0.0, 0.0}));
}

TEST(DepthFov, EstimatesOverlapVolume) {
    DepthFov fov;
    fov.Configure(Eigen::Matrix4d::Identity(), 1.0, 0.75, 10.0);

    EXPECT_DOUBLE_EQ(fov.OverlapRatio(Eigen::Matrix4d::Identity(),
                                     Eigen::Matrix4d::Identity()),
                     1.0);
    EXPECT_DOUBLE_EQ(fov.OverlapRatio(Eigen::Matrix4d::Identity(),
                                     PoseAt(30.0, 0.0, 0.0)),
                     0.0);
}

TEST(DepthFov, SelectsNearestFrameThatContainsWaypoint) {
    DepthFov fov;
    fov.Configure(Eigen::Matrix4d::Identity(), 1.0, 1.0, 20.0);
    const std::vector<Eigen::Matrix4d> poses = {
        PoseAt(0.0, 0.0, 0.0), PoseAt(0.0, 0.0, 8.0),
        PoseAt(30.0, 0.0, 0.0)};

    EXPECT_EQ(fov.FindNearestContaining(poses, {0.0, 0.0, 10.0}), 1u);
    EXPECT_EQ(fov.FindNearestContaining(poses, {100.0, 0.0, 10.0}),
              poses.size());
}

TEST(DepthFov, SelectsNearestFrameWithoutFovContainmentForFallback) {
    DepthFov fov;
    fov.Configure(Eigen::Matrix4d::Identity(), 1.0, 1.0, 20.0);
    const std::vector<Eigen::Matrix4d> poses = {
        PoseAt(0.0, 0.0, 0.0), PoseAt(0.0, 0.0, 8.0),
        PoseAt(30.0, 0.0, 0.0)};

    const Eigen::Vector3d outsideEveryFov(100.0, 0.0, 10.0);
    EXPECT_EQ(fov.FindNearestContaining(poses, outsideEveryFov), poses.size());
    EXPECT_EQ(fov.FindNearest(poses, outsideEveryFov), 2u);
}

TEST(DepthFov, NearestFallbackPrefersNewerFrameWhenDistancesTie) {
    DepthFov fov;
    const std::vector<Eigen::Matrix4d> poses = {
        PoseAt(0.0, 0.0, 0.0), PoseAt(0.0, 0.0, 0.0)};

    EXPECT_EQ(fov.FindNearest(poses, {1.0, 0.0, 0.0}), 1u);
}
