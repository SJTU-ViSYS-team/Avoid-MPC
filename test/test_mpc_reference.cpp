#include "MpcReference.h"
#include <gtest/gtest.h>
#include <limits>

namespace {
trajectory_msgs::msg::MultiDOFJointTrajectory Reference() {
    trajectory_msgs::msg::MultiDOFJointTrajectory msg;
    msg.header.frame_id = "world";
    msg.joint_names = {"base_link"};
    for (int i = 0; i < 3; ++i) {
        trajectory_msgs::msg::MultiDOFJointTrajectoryPoint p;
        p.transforms.resize(1); p.velocities.resize(1); p.accelerations.resize(1);
        p.transforms[0].translation.x = 4.0 + i;
        p.velocities[0].linear.y = 0.2;
        p.accelerations[0].linear.z = -0.1;
        p.time_from_start = rclcpp::Duration::from_seconds((i+1)*0.02);
        msg.points.push_back(p);
    }
    return msg;
}
}

TEST(MpcReference, ConsumesExternalStagesWithoutResamplingOrGoalBias) {
    const auto states = ParseMpcReference(Reference(), 3, 0.02);
    ASSERT_TRUE(states);
    ASSERT_EQ(states->size(), 3u);
    EXPECT_EQ(states->at(0), (std::vector<double>{4,0,0,0,0.2,0,0,0,-0.1}));
    EXPECT_DOUBLE_EQ(states->at(2)[0], 6.0);
}

TEST(MpcReference, RejectsMalformedOrMismatchedHorizon) {
    auto msg = Reference();
    EXPECT_FALSE(ParseMpcReference(msg, 2, 0.02));
    EXPECT_FALSE(ParseMpcReference(msg, 3, 0.03));
    EXPECT_FALSE(ParseMpcReference(msg, 3, 0.0));
    EXPECT_FALSE(ParseMpcReference(msg, 3, std::numeric_limits<double>::quiet_NaN()));
    msg.header.frame_id = "odom";
    EXPECT_FALSE(ParseMpcReference(msg, 3, 0.02));
    msg = Reference(); msg.points[1].velocities.clear();
    EXPECT_FALSE(ParseMpcReference(msg, 3, 0.02));
    msg = Reference(); msg.points[1].transforms[0].translation.x = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(ParseMpcReference(msg, 3, 0.02));
}
