#include "TimedTrajectory.h"
#include <gtest/gtest.h>

TEST(TimedTrajectory, ConstantAccelerationAndTerminalHold) {
    trajectory_msgs::msg::MultiDOFJointTrajectory trajectory;
    for (double t : {0., 1., 2.}) {
        trajectory_msgs::msg::MultiDOFJointTrajectoryPoint point;
        geometry_msgs::msg::Transform transform;
        transform.translation.x = t*t;
        transform.translation.z = 1.5;
        geometry_msgs::msg::Twist velocity, acceleration;
        velocity.linear.x = 2*t;
        acceleration.linear.x = 2;
        point.transforms = {transform};
        point.velocities = {velocity};
        point.accelerations = {acceleration};
        point.time_from_start = rclcpp::Duration::from_seconds(t);
        trajectory.points.push_back(point);
    }
    const auto states = SampleTimedTrajectory(trajectory, 0, 5, 0.5);
    ASSERT_EQ(states.size(), 5u);
    for (int i=0; i<3; ++i) {
        const double t=(i+1)*0.5;
        EXPECT_NEAR(states[i][0], t*t, 1e-10);
        EXPECT_NEAR(states[i][3], 2*t, 1e-10);
        EXPECT_NEAR(states[i][6], 2, 1e-10);
        EXPECT_NEAR(states[i][2], 1.5, 1e-10);
    }
    for (int i : {3,4}) {
        EXPECT_DOUBLE_EQ(states[i][0], 4);
        EXPECT_DOUBLE_EQ(states[i][3], 0);
        EXPECT_DOUBLE_EQ(states[i][6], 0);
    }
    const auto delayed = SampleTimedTrajectory(trajectory, 1.0, 1, 0.25);
    EXPECT_NEAR(delayed[0][0], 1.5625, 1e-10);
    EXPECT_NEAR(delayed[0][3], 2.5, 1e-10);
}

TEST(TimedTrajectory, RejectMalformedInput) {
    trajectory_msgs::msg::MultiDOFJointTrajectory msg;
    EXPECT_FALSE(ValidTimedTrajectory(msg));
    msg.header.frame_id = "world";
    msg.joint_names = {"base_link"};
    trajectory_msgs::msg::MultiDOFJointTrajectoryPoint p;
    p.transforms.resize(1); p.velocities.resize(1); p.accelerations.resize(1);
    msg.points.push_back(p);
    p.time_from_start = rclcpp::Duration::from_seconds(1);
    msg.points.push_back(p);
    EXPECT_TRUE(ValidTimedTrajectory(msg));
    msg.points[1].time_from_start = msg.points[0].time_from_start;
    EXPECT_FALSE(ValidTimedTrajectory(msg));
    msg.points[1] = p;
    msg.points[1].velocities.clear();
    EXPECT_FALSE(ValidTimedTrajectory(msg));
    msg.points[1] = p;
    msg.points[1].transforms[0].translation.x = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(ValidTimedTrajectory(msg));
    msg.points[1] = p;
    msg.header.frame_id = "odom";
    EXPECT_FALSE(ValidTimedTrajectory(msg));
}

TEST(TimedTrajectory, ReconstructQuinticBetweenSamples) {
    trajectory_msgs::msg::MultiDOFJointTrajectory msg;
    for (double t : {0., 1.}) {
        trajectory_msgs::msg::MultiDOFJointTrajectoryPoint point;
        point.transforms.resize(1); point.velocities.resize(1); point.accelerations.resize(1);
        point.transforms[0].translation.x = std::pow(t, 5);
        point.velocities[0].linear.x = 5*std::pow(t, 4);
        point.accelerations[0].linear.x = 20*std::pow(t, 3);
        point.time_from_start = rclcpp::Duration::from_seconds(t);
        msg.points.push_back(point);
    }
    const auto result = SampleTimedTrajectory(msg, 0., 3, 0.25);
    for (int i=0; i<3; ++i) {
        const double t = (i+1)*0.25;
        EXPECT_NEAR(result[i][0], std::pow(t, 5), 1e-10);
        EXPECT_NEAR(result[i][3], 5*std::pow(t, 4), 1e-10);
        EXPECT_NEAR(result[i][6], 20*std::pow(t, 3), 1e-10);
    }
}
