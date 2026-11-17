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
    EXPECT_DOUBLE_EQ(con.conDt, .02);
    EXPECT_DOUBLE_EQ(con.N * con.dt, .99);
    EXPECT_DOUBLE_EQ(con.blockedDeltaPThreshold, .1);
    EXPECT_FALSE(node->has_parameter("mpc_T"));
}

TEST_F(MpcParameters, ControlPeriodCanBeOverridden) {
    Param::GetInstance().init(MakeNode({
        rclcpp::Parameter("con_dt", .05)}));
    const auto &con = Param::GetConParam();
    EXPECT_DOUBLE_EQ(con.conDt, .05);
    EXPECT_DOUBLE_EQ(con.dt, .033);
}

TEST_F(MpcParameters, ExternalIdentificationPreservesConfiguredTauAboveThirty) {
    Param::GetInstance().init(MakeNode({
        rclcpp::Parameter("system_identification_enable", true),
        rclcpp::Parameter("tau_a_x", 40.0),
        rclcpp::Parameter("tau_a_y", 40.21675029),
        rclcpp::Parameter("tau_a_z", 40.79816293)}));
    const auto &con = Param::GetConParam();
    EXPECT_TRUE(con.identification.enabled);
    EXPECT_EQ(con.taus, (std::vector<double>{40.0, 40.21675029, 40.79816293}));
}

TEST_F(MpcParameters, ReadsAndValidatesBodyRotorDragCoefficients) {
    Param::GetInstance().init(MakeNode());
    EXPECT_TRUE(Param::GetConParam().rotorDragCoefficients.isApprox(
        Eigen::Vector3d::Constant(0.1)));
    for (const auto &values : {std::vector<double>{0.0, 0.0, 0.0},
                               std::vector<double>{0.1, 0.2, 0.3}}) {
        Param::GetInstance().init(MakeNode({
            rclcpp::Parameter("rotor_drag_coefficients", values)}));
        EXPECT_TRUE(Param::GetConParam().rotorDragCoefficients.isApprox(
            Eigen::Vector3d(values[0], values[1], values[2])));
    }
    for (const auto &values : {std::vector<double>{0.1, 0.2},
                               std::vector<double>{0.1, -0.2, 0.3},
                               std::vector<double>{NAN, 0.1, 0.1},
                               std::vector<double>{0.1, INFINITY, 0.1}}) {
        EXPECT_THROW(Param::GetInstance().init(MakeNode({
            rclcpp::Parameter("rotor_drag_coefficients", values)})),
            std::invalid_argument);
    }
}

TEST_F(MpcParameters, ReadsAndValidatesQuadraticRotorDragCoefficients) {
    Param::GetInstance().init(MakeNode());
    EXPECT_TRUE(Param::GetConParam().rotorDragQuadraticCoefficients.isApprox(
        Eigen::Vector3d(0.01, 0.01, 0.04)));
    for (const auto &values : {std::vector<double>{0.0, 0.0, 0.0},
                               std::vector<double>{0.02, 0.03, 0.05}}) {
        Param::GetInstance().init(MakeNode({
            rclcpp::Parameter("rotor_drag_quadratic_coefficients", values)}));
        EXPECT_TRUE(Param::GetConParam().rotorDragQuadraticCoefficients.isApprox(
            Eigen::Vector3d(values[0], values[1], values[2])));
    }
    for (const auto &values : {std::vector<double>{0.01, 0.01},
                               std::vector<double>{0.01, -0.01, 0.04},
                               std::vector<double>{NAN, 0.01, 0.04},
                               std::vector<double>{0.01, INFINITY, 0.04}}) {
        EXPECT_THROW(Param::GetInstance().init(MakeNode({
            rclcpp::Parameter("rotor_drag_quadratic_coefficients", values)})),
            std::invalid_argument);
    }
}

TEST_F(MpcParameters, OmittedQuadraticDragDefaultsToZero) {
    rclcpp::NodeOptions options;
    options.enable_rosout(false);
    options.parameter_overrides({rclcpp::Parameter("mpc_N", 30),
                                 rclcpp::Parameter("mpc_dt", .033)});
    Param::GetInstance().init(std::make_shared<rclcpp::Node>("avoid_mpc", options));
    EXPECT_TRUE(Param::GetConParam().rotorDragQuadraticCoefficients.isZero());
}

TEST_F(MpcParameters, RejectsInvalidControlPeriod) {
    for (double value : {0.0, -0.1, static_cast<double>(NAN),
                         static_cast<double>(INFINITY)}) {
        EXPECT_THROW(Param::GetInstance().init(MakeNode({
            rclcpp::Parameter("con_dt", value)})), std::invalid_argument);
    }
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
