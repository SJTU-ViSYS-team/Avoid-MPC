#include "DepthCostInference.h"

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
    return text.find("\"coefficient_dim\": 22") != std::string::npos;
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
    return (state.transpose() * Q * state)(0, 0) + coefficients.back();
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
    return (q * state).squaredNorm() + 0.1 * state.squaredNorm() +
           factors.back() * factors.back();
}
} // namespace

TEST(DepthCostInferenceTest, RunsIndependentEncodersAndCostMlp) {
    if (!DeployedModelUsesFactorizedCost()) {
        GTEST_SKIP() << "deployed ONNX model predates the 22-value q,b output";
    }
    DepthCostInference inference;
    ASSERT_TRUE(inference.Initialize(
        ModelPath("depth2cost_cnn.onnx"),
        ModelPath("depth2cost_mlp.onnx"),
        ModelPath("depth2cost_adjustment_cnn.onnx"),
        ModelPath("depth2cost_adjustment_mlp.onnx"),
        std::string(), 1.0, 2.0, 1.0, true, 1));

    cv::Mat depth(480, 640, CV_32FC1, cv::Scalar(10.0F));
    std::vector<float> costFeatures;
    std::vector<float> adjustmentFeatures;
    ASSERT_TRUE(inference.ExtractSceneFeatures(
        depth, costFeatures, adjustmentFeatures));
    EXPECT_EQ(costFeatures.size(), 256U);
    EXPECT_EQ(adjustmentFeatures.size(), 256U);
    std::vector<std::vector<float>> enhancedFeatures;
    std::vector<std::vector<float>> frameContexts(2, std::vector<float>(6, 0.0F));
    frameContexts[0][1] = 1.0F;
    frameContexts[1][1] = 1.0F;
    ASSERT_TRUE(inference.EnhanceCostSceneFeatures(
        {costFeatures, costFeatures}, frameContexts, enhancedFeatures));
    ASSERT_EQ(enhancedFeatures.size(), 2U);
    EXPECT_EQ(enhancedFeatures[0].size(), 256U);
    EXPECT_EQ(enhancedFeatures[1].size(), 256U);
    for (const auto &feature : enhancedFeatures) {
        for (float value : feature) {
            EXPECT_TRUE(std::isfinite(value));
        }
    }

    const std::vector<std::vector<double>> references = {
        {1.0, 0.0, 1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0},
        {2.0, 0.2, 1.0, 2.0, 0.1, 0.0, 0.0, 0.0, 0.0},
    };
    std::vector<std::vector<double>> adjustedReferences;
    std::vector<double> coefficients;
    ASSERT_TRUE(inference.QueryWithFeature(
        enhancedFeatures.back(), adjustmentFeatures, Eigen::Matrix4d::Identity(),
        references, adjustedReferences, coefficients));

    ASSERT_EQ(adjustedReferences.size(), references.size());
    ASSERT_EQ(coefficients.size(), references.size() * 22U);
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
    std::vector<double> localFactors(22);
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
