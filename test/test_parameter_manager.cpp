#include "ParameterManager.h"

#include <gtest/gtest.h>
#include <cmath>
#include <stdexcept>

namespace {
class MpcParameters : public ::testing::Test {
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    static rclcpp::Node::SharedPtr MakeNode(
        const std::vector<rclcpp::Parameter> &overrides = {}) {
        rclcpp::NodeOptions options;
        options.arguments({"--ros-args", "--params-file", AVOID_MPC_TEST_CONFIG});
        options.parameter_overrides(overrides);
        options.enable_rosout(false);
        return std::make_shared<rclcpp::Node>("avoid_mpc", options);
    }
};
}

TEST_F(MpcParameters, ReadsExplicitStepsFromYaml) {
    const auto node = MakeNode();
    Param::GetInstance().init(node);
    const auto &con = Param::GetConParam();
    EXPECT_EQ(con.N, 30);
    EXPECT_DOUBLE_EQ(con.dt, .033);
    EXPECT_DOUBLE_EQ(con.N * con.dt, .99);
    EXPECT_DOUBLE_EQ(con.blockedDeltaPThreshold, .1);
    EXPECT_FALSE(node->has_parameter("mpc_T"));
}

TEST_F(MpcParameters, BlockageThresholdCanBeOverriddenAndMustBePositive) {
    Param::GetInstance().init(MakeNode({
        rclcpp::Parameter("mpc_blocked_delta_p_threshold", .25)}));
    EXPECT_DOUBLE_EQ(Param::GetConParam().blockedDeltaPThreshold, .25);
    for (double threshold : {0.0, -0.1, static_cast<double>(NAN),
                             static_cast<double>(INFINITY)}) {
        EXPECT_THROW(Param::GetInstance().init(MakeNode({
            rclcpp::Parameter("mpc_blocked_delta_p_threshold", threshold)})),
            std::invalid_argument);
    }
}

TEST_F(MpcParameters, RuntimeOverridesDriveHorizonAndCollisionRadius) {
    const auto node = MakeNode({rclcpp::Parameter("mpc_N", 60),
                                rclcpp::Parameter("mpc_dt", .066)});
    Param::GetInstance().init(node);
    const auto &con = Param::GetConParam();
    EXPECT_EQ(con.N, 60);
    EXPECT_DOUBLE_EQ(con.dt, .066);
    EXPECT_DOUBLE_EQ(con.N * con.dt, 3.96);
    EXPECT_DOUBLE_EQ(con.collisionRq,
                     con.droneRadius + con.inflationCoefficient + con.speed * .066);
}

TEST_F(MpcParameters, RejectsInvalidStepsAndDt) {
    EXPECT_THROW(Param::GetInstance().init(MakeNode({rclcpp::Parameter("mpc_N", 0)})),
                 std::invalid_argument);
    EXPECT_THROW(Param::GetInstance().init(MakeNode({rclcpp::Parameter("mpc_dt", 0.0)})),
                 std::invalid_argument);
    EXPECT_THROW(Param::GetInstance().init(MakeNode({rclcpp::Parameter("mpc_dt", NAN)})),
                 std::invalid_argument);
}
