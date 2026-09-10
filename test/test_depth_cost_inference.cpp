#include "DepthCostInference.h"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <gtest/gtest.h>
#include <iterator>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace {
std::string ModelPath(const std::string &filename) {
    return std::string(AVOID_MPC_MODEL_DIR) + "/" + filename;
}

bool DeployedModelUsesFactorizedCost() {
    std::ifstream manifest(ModelPath("depth2cost_model.json"));
    const std::string text((std::istreambuf_iterator<char>(manifest)),
                           std::istreambuf_iterator<char>());
    return text.find("\"coefficient_dim\": 28") != std::string::npos;
}

bool DeployedModelUsesVelocityWaypoint() {
    std::ifstream manifest(ModelPath("depth2cost_model.json"));
    const std::string text((std::istreambuf_iterator<char>(manifest)),
                           std::istreambuf_iterator<char>());
    return text.find("horizon_waypoint_velocity_x") != std::string::npos &&
           text.find("horizon_waypoint_velocity_y") != std::string::npos &&
           text.find("horizon_waypoint_velocity_z") != std::string::npos;
}

double EvaluateCost(const std::vector<double> &coefficients,
                    const Eigen::Vector3d &position,
                    const Eigen::Vector3d &velocity) {
    Eigen::Matrix<double, 6, 1> state;
    state << position, velocity;
    Eigen::Matrix<double, 6, 6> Q = Eigen::Matrix<double, 6, 6>::Zero();
    std::size_t index = 0;
    for (std::size_t row = 0; row < 6; ++row) {
        for (std::size_t col = row; col < 6; ++col) {
            Q(row, col) = coefficients[index];
            Q(col, row) = coefficients[index++];
        }
    }
    Eigen::Matrix<double, 6, 1> g;
    for (std::size_t axis = 0; axis < 6; ++axis) {
        g(axis) = coefficients[21 + axis];
    }
    return (state.transpose() * Q * state)(0, 0) + g.dot(state) +
           coefficients.back();
}

double EvaluateFactorCost(const std::vector<double> &factors,
                          const Eigen::Vector3d &position,
                          const Eigen::Vector3d &velocity) {
    Eigen::Matrix<double, 6, 1> state;
    state << position, velocity;
    Eigen::Matrix<double, 6, 6> q = Eigen::Matrix<double, 6, 6>::Zero();
    std::size_t index = 0;
    for (std::size_t row = 0; row < 6; ++row) {
        for (std::size_t col = row; col < 6; ++col) {
            q(row, col) = factors[index++];
        }
    }
    const Eigen::Matrix<double, 6, 1> regularizer =
        (Eigen::Matrix<double, 6, 1>() << 0.1, 0.1, 0.1, 0.001, 0.1, 0.1)
            .finished();
    Eigen::Matrix<double, 6, 1> g;
    for (std::size_t axis = 0; axis < 6; ++axis) {
        g(axis) = factors[21 + axis];
    }
    Eigen::Matrix<double, 6, 6> Q = q.transpose() * q;
    Q.diagonal() += regularizer;
    const double b = factors.back();
    const double B = 0.25 * g.dot(Q.ldlt().solve(g)) + b * b;
    return (q * state).squaredNorm() +
           (regularizer.array() * state.array().square()).sum() +
           g.dot(state) + B;
}
} // namespace

TEST(DepthCostInferenceTest, RunsSharedEncoderAndIndependentQueryHeads) {
    if (!DeployedModelUsesFactorizedCost() ||
        !DeployedModelUsesVelocityWaypoint() ||
        !std::ifstream(ModelPath("depth2cost_encoder.onnx")).good()) {
        GTEST_SKIP() << "deployed ONNX model predates the shared 5-frame "
                        "ViT or 7D waypoint interface";
    }
    DepthCostInference inference;
    ASSERT_TRUE(inference.Initialize(
        ModelPath("depth2cost_encoder.onnx"),
        ModelPath("depth2cost_mlp.onnx"),
        ModelPath("depth2cost_adjustment_mlp.onnx"),
        Eigen::Matrix4d::Identity(), 1.0, 0.75, 24.0, 0.85, 2.0, 1.0,
        true, 1));

    cv::Mat depth(480, 640, CV_32FC1, cv::Scalar(10.0F));
    const Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
    std::vector<float> firstSceneKeys;
    std::vector<float> firstSceneValues;
    std::vector<float> sceneKeys;
    std::vector<float> sceneValues;
    Eigen::Matrix4d sceneTwb = Eigen::Matrix4d::Identity();
    for (int frame = 0; frame < 5; ++frame) {
        const bool ready = inference.ExtractTemporalFeatures(
            depth, pose, sceneKeys, sceneValues, sceneTwb);
        EXPECT_TRUE(ready);
        if (frame == 0) {
            firstSceneKeys = sceneKeys;
            firstSceneValues = sceneValues;
        }
    }
    EXPECT_TRUE(inference.HasFullTemporalWindow());
    constexpr std::size_t kExpectedSceneSize = 1U * 48U * 256U;
    EXPECT_EQ(firstSceneKeys.size(), kExpectedSceneSize);
    EXPECT_EQ(firstSceneValues.size(), kExpectedSceneSize);
    ASSERT_EQ(sceneKeys.size(), kExpectedSceneSize);
    ASSERT_EQ(sceneValues.size(), kExpectedSceneSize);
    for (float value : sceneKeys) {
        EXPECT_TRUE(std::isfinite(value));
    }

    inference.ResetTemporalState();
    std::vector<float> resetSceneKeys;
    std::vector<float> resetSceneValues;
    Eigen::Matrix4d resetSceneTwb = Eigen::Matrix4d::Identity();
    ASSERT_TRUE(inference.ExtractTemporalFeatures(
        depth, pose, resetSceneKeys, resetSceneValues, resetSceneTwb));
    ASSERT_EQ(resetSceneKeys.size(), firstSceneKeys.size());
    for (std::size_t i = 0; i < resetSceneKeys.size(); ++i) {
        EXPECT_NEAR(resetSceneKeys[i], firstSceneKeys[i], 1e-6F);
        EXPECT_NEAR(resetSceneValues[i], firstSceneValues[i], 1e-6F);
    }

    const std::vector<std::vector<double>> references = {
        {1.0, 0.0, 1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0},
        {2.0, 0.2, 1.0, 2.0, 0.1, 0.0, 0.0, 0.0, 0.0},
    };
    std::vector<std::vector<double>> adjustedReferences;
    std::vector<double> coefficients;
    ASSERT_TRUE(inference.QueryWithFeature(
        sceneKeys, sceneValues, Eigen::Matrix4d::Identity(),
        references, adjustedReferences, coefficients));

    ASSERT_EQ(adjustedReferences.size(), references.size());
    ASSERT_EQ(coefficients.size(), references.size() * 28U);
    for (double coefficient : coefficients) {
        EXPECT_TRUE(std::isfinite(coefficient));
    }
    for (const auto &reference : adjustedReferences) {
        ASSERT_GE(reference.size(), 3U);
        EXPECT_TRUE(std::isfinite(reference[0]));
        EXPECT_TRUE(std::isfinite(reference[1]));
        EXPECT_TRUE(std::isfinite(reference[2]));
    }
}

TEST(DepthCostInferenceTest, BuildsOrthonormalHorizontalFrame) {
    Eigen::Matrix4d Twb = Eigen::Matrix4d::Identity();
    Twb.block<3, 3>(0, 0) =
        Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
        Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitY()).toRotationMatrix();

    const Eigen::Matrix3d rotation =
        DepthCostInference::MakeHorizonRotation(Twb);

    EXPECT_NEAR(rotation.col(0).z(), 0.0, 1e-12);
    EXPECT_NEAR(rotation.col(1).z(), 0.0, 1e-12);
    EXPECT_NEAR(rotation.col(2).z(), 1.0, 1e-12);
    EXPECT_TRUE((rotation.transpose() * rotation)
                    .isApprox(Eigen::Matrix3d::Identity(), 1e-12));
}

TEST(DepthCostInferenceTest, TransformsLocalCostPolynomialToWorldCoordinates) {
    std::vector<double> localFactors(28);
    for (std::size_t i = 0; i < localFactors.size(); ++i) {
        localFactors[i] = 0.01 * static_cast<double>(i + 1);
    }

    Eigen::Matrix4d Twb = Eigen::Matrix4d::Identity();
    Twb.block<3, 3>(0, 0) =
        Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
        Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitY()).toRotationMatrix();
    Twb.block<3, 1>(0, 3) = Eigen::Vector3d(3.0, -2.0, 1.5);
    const Eigen::Vector3d worldPositionCenter(4.2, -0.5, 1.8);

    std::vector<double> worldCoefficients;
    ASSERT_TRUE(DepthCostInference::TransformCostFactorsToWorld(
        localFactors, Twb, worldCoefficients));

    const Eigen::Vector3d worldPosition(5.0, 1.0, 2.5);
    const Eigen::Vector3d worldVelocity(2.0, -0.4, 0.3);
    const Eigen::Matrix3d horizonRotation =
        DepthCostInference::MakeHorizonRotation(Twb);
    const Eigen::Vector3d localPosition =
        horizonRotation.transpose() *
        (worldPosition - worldPositionCenter);
    const Eigen::Vector3d localVelocity =
        horizonRotation.transpose() * worldVelocity;

    EXPECT_NEAR(EvaluateFactorCost(localFactors, localPosition, localVelocity),
                EvaluateCost(worldCoefficients,
                             worldPosition - worldPositionCenter,
                             worldVelocity),
                1e-10);
}
