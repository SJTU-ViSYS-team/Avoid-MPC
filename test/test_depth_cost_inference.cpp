#include "DepthCostInference.h"
#include "HorizonFrame.h"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <future>
#include <gtest/gtest.h>
#include <iterator>
#include <onnxruntime_cxx_api.h>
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
           text.find("horizon_waypoint_velocity_z") != std::string::npos &&
           text.find("normalized_max_speed") != std::string::npos;
}

bool ModelManifestUsesTokenDim(const std::string &path,
                               std::int64_t featureDim) {
    std::ifstream manifest(path);
    const std::string text((std::istreambuf_iterator<char>(manifest)),
                           std::istreambuf_iterator<char>());
    return text.find("\"feature_dim\": " + std::to_string(featureDim)) !=
           std::string::npos;
}

std::int64_t OnnxOutputTokenDim(const std::string &path) {
    if (!std::ifstream(path).good()) {
        return -1;
    }
    try {
        Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "token_dim_check");
        Ort::SessionOptions options;
        Ort::Session session(env, path.c_str(), options);
        const auto shape = session.GetOutputTypeInfo(0)
                               .GetTensorTypeAndShapeInfo()
                               .GetShape();
        return shape.empty() ? -1 : shape.back();
    } catch (const Ort::Exception &) {
        return -1;
    }
}

std::int64_t OnnxCurrentTokenCount(const std::string &path) {
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "token_count_check");
    Ort::SessionOptions options;
    const auto queryPath = path.substr(0, path.find_last_of('/') + 1) + "depth2cost_mlp.onnx";
    Ort::Session session(env, queryPath.c_str(), options);
    const auto shape = session.GetInputTypeInfo(0)
                           .GetTensorTypeAndShapeInfo().GetShape();
    return shape.size() == 3 ? shape[1] : -1;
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
        (Eigen::Matrix<double, 6, 1>() << 0.1, 0.1, 0.1, 1e-4, 1e-4, 1e-4)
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

TEST(DepthCostInferenceTest, RunsEncoderAndCostQueryHead) {
    const auto featureDim =
        OnnxOutputTokenDim(ModelPath("depth2cost_encoder.onnx"));
    if (!DeployedModelUsesFactorizedCost() ||
        !DeployedModelUsesVelocityWaypoint() ||
        featureDim <= 0 ||
        !ModelManifestUsesTokenDim(
            ModelPath("depth2cost_model.json"), featureDim)) {
        GTEST_SKIP() << "deployed ONNX model predates the shared 5-frame "
                        "ViT or 8D waypoint interface";
    }
    DepthCostInference inference;
    ASSERT_TRUE(inference.Initialize(
        ModelPath("depth2cost_encoder.onnx"),
        ModelPath("depth2cost_mlp.onnx"),
        Eigen::Matrix4d::Identity(), 1.0, 0.75, 24.0, 0.85, 2.0, 2.0, 1.0,
        static_cast<int>(featureDim), 1));

    cv::Mat depth(48, 64, CV_32FC1, cv::Scalar(10.0F));
    const Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
    std::vector<float> firstSceneKeys;
    std::vector<float> firstSceneValues;
    std::vector<float> sceneKeys;
    std::vector<float> sceneValues;
    Eigen::Matrix4d sceneTwb = Eigen::Matrix4d::Identity();
    // Reject the former transport shape rather than silently resampling it.
    cv::Mat oldDepth(480, 640, CV_32FC1, cv::Scalar(10.0F));
    EXPECT_FALSE(inference.ExtractTemporalFeatures(
        oldDepth, pose, sceneKeys, sceneValues, sceneTwb));
    for (int frame = 0; frame < 10; ++frame) {
        const bool ready = inference.ExtractTemporalFeatures(
            depth, pose, sceneKeys, sceneValues, sceneTwb);
        EXPECT_EQ(ready, frame == 9);
        if (frame == 9) {
            firstSceneKeys = sceneKeys;
            firstSceneValues = sceneValues;
        }
    }
    EXPECT_TRUE(inference.HasFullTemporalWindow());
    const std::size_t kExpectedSceneSize =
        48U * static_cast<std::size_t>(featureDim);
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
    for (int frame = 0; frame < 10; ++frame) {
        EXPECT_EQ(inference.ExtractTemporalFeatures(
            depth, pose, resetSceneKeys, resetSceneValues, resetSceneTwb),
            frame == 9);
    }
    ASSERT_EQ(resetSceneKeys.size(), firstSceneKeys.size());
    for (std::size_t i = 0; i < resetSceneKeys.size(); ++i) {
        EXPECT_NEAR(resetSceneKeys[i], firstSceneKeys[i], 1e-6F);
        EXPECT_NEAR(resetSceneValues[i], firstSceneValues[i], 1e-6F);
    }

    const std::vector<std::vector<double>> references = {
        {1.0, 0.0, 1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0},
        {2.0, 0.2, 1.0, 2.0, 0.1, 0.0, 0.0, 0.0, 0.0},
    };
    std::vector<double> coefficients;
    ASSERT_TRUE(inference.QueryWithFeature(
        sceneKeys, sceneValues, Eigen::Matrix4d::Identity(),
        references, coefficients));

    ASSERT_EQ(coefficients.size(), references.size() * 28U);
    for (double coefficient : coefficients) {
        EXPECT_TRUE(std::isfinite(coefficient));
    }
    Eigen::Matrix4d queryTwb = Eigen::Matrix4d::Identity();
    queryTwb.block<3, 3>(0, 0) =
        Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    queryTwb.block<3, 1>(0, 3) = Eigen::Vector3d(0.3, -0.2, 0.1);
    std::vector<double> worldCoefficients;
    std::vector<double> horizonCoefficients;
    ASSERT_TRUE(inference.QueryWithFeature(
        sceneKeys, sceneValues, queryTwb, references,
        worldCoefficients, true));
    ASSERT_TRUE(inference.QueryWithFeature(
        sceneKeys, sceneValues, queryTwb, references,
        horizonCoefficients, false));
    const Eigen::Matrix3d horizonRotation =
        DepthCostInference::MakeHorizonRotation(queryTwb);
    const Eigen::Vector3d deltaWorld(0.4, -0.3, 0.2);
    const Eigen::Vector3d velocityWorld(1.2, 0.5, -0.1);
    const Eigen::Vector3d deltaHorizon =
        horizonRotation.transpose() * deltaWorld;
    const Eigen::Vector3d velocityHorizon =
        horizonRotation.transpose() * velocityWorld;
    for (std::size_t k = 0; k < references.size(); ++k) {
        const auto worldBegin = worldCoefficients.begin() + k * 28U;
        const auto horizonBegin = horizonCoefficients.begin() + k * 28U;
        const std::vector<double> worldCost(worldBegin, worldBegin + 28U);
        const std::vector<double> horizonCost(horizonBegin,
                                              horizonBegin + 28U);
        const double expected =
            EvaluateCost(horizonCost, deltaHorizon, velocityHorizon);
        const double actual =
            EvaluateCost(worldCost, deltaWorld, velocityWorld);
        EXPECT_NEAR(actual, expected,
                    1e-8 * std::max(1.0, std::abs(expected)));
    }

    // Encoder and query sessions use disjoint buffers. Exercise them from
    // separate threads to guard the control-path non-blocking design against
    // accidental shared-buffer regressions.
    auto encoderFuture = std::async(std::launch::async, [&] {
        std::vector<float> concurrentKeys;
        std::vector<float> concurrentValues;
        Eigen::Matrix4d concurrentSceneTwb = Eigen::Matrix4d::Identity();
        for (int capture = 1; capture <= 3; ++capture) {
            Eigen::Matrix4d captureTwb = Eigen::Matrix4d::Identity();
            captureTwb(0, 3) = 10.0 * capture;
            cv::Mat captureDepth(48, 64, CV_32FC1,
                                 cv::Scalar(capture + 1.0F));
            if (!inference.ExtractTemporalFeatures(
                    captureDepth, captureTwb, concurrentKeys,
                    concurrentValues, concurrentSceneTwb)) {
                return false;
            }
        }
        return true;
    });
    auto queryFuture = std::async(std::launch::async, [&] {
        for (int iteration = 0; iteration < 10; ++iteration) {
            std::vector<double> concurrentCoefficients;
            if (!inference.QueryWithFeature(
                    sceneKeys, sceneValues, queryTwb, references,
                    concurrentCoefficients, false) ||
                concurrentCoefficients.size() != references.size() * 28U) {
                return false;
            }
        }
        return true;
    });
    EXPECT_TRUE(encoderFuture.get());
    EXPECT_TRUE(queryFuture.get());
}

TEST(DepthCostInferenceTest, CacheableSplitEncoderReturnsCurrentFrameTokensOnly) {
    const char *testDir = std::getenv("DEPTH2COST_CACHEABLE_TEST_DIR");
    if (testDir == nullptr || *testDir == '\0') {
        GTEST_SKIP() << "set DEPTH2COST_CACHEABLE_TEST_DIR to a split ONNX bundle";
    }
    const auto path = [&](const char *name) {
        return std::string(testDir) + "/" + name;
    };
    const auto featureDim =
        OnnxOutputTokenDim(path("depth2cost_current_encoder.onnx"));
    if (featureDim <= 0 ||
        !ModelManifestUsesTokenDim(path("depth2cost_model.json"), featureDim)) {
        GTEST_SKIP() << "split ONNX bundle lacks a consistent feature dimension";
    }
    DepthCostInference mismatchedInference;
    EXPECT_FALSE(mismatchedInference.Initialize(
        path("depth2cost_history_encoder.onnx"),
        path("depth2cost_mlp.onnx"),
        Eigen::Matrix4d::Identity(), 1.0, 0.75, 24.0, 0.85, 2.0, 2.0, 1.0,
        static_cast<int>(featureDim + 1), 1,
        path("depth2cost_current_encoder.onnx")));

    DepthCostInference inference;
    ASSERT_TRUE(inference.Initialize(
        path("depth2cost_history_encoder.onnx"),
        path("depth2cost_mlp.onnx"),
        Eigen::Matrix4d::Identity(), 1.0, 0.75, 24.0, 0.85, 2.0, 2.0, 1.0,
        static_cast<int>(featureDim), 1,
        path("depth2cost_current_encoder.onnx")));

    cv::Mat firstDepth(48, 64, CV_32FC1, cv::Scalar(8.0F));
    cv::Mat secondDepth(48, 64, CV_32FC1, cv::Scalar(12.0F));
    std::vector<float> firstKeys, firstValues, secondKeys, secondValues;
    Eigen::Matrix4d firstReference = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d secondReference = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d firstPlanningReference = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d secondPlanningReference = Eigen::Matrix4d::Identity();
    const Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d currentPose = pose;
    currentPose(0, 3) = 0.05;
    for (int capture = 0; capture < 9; ++capture) {
        EXPECT_FALSE(inference.ExtractTemporalFeatures(
            firstDepth, pose, firstKeys, firstValues, firstReference));
        EXPECT_FALSE(inference.HasFullTemporalWindow());
        EXPECT_TRUE(firstKeys.empty());
        EXPECT_TRUE(firstValues.empty());
    }
    ASSERT_TRUE(inference.ExtractTemporalFeatures(
        firstDepth, pose, firstKeys, firstValues, firstReference, &firstPlanningReference));
    ASSERT_TRUE(inference.ExtractTemporalFeatures(
        secondDepth, currentPose, secondKeys, secondValues, secondReference, &secondPlanningReference));

    const auto kTokensPerFrame = OnnxCurrentTokenCount(path("depth2cost_current_encoder.onnx"));
    ASSERT_TRUE(kTokensPerFrame == 48 || kTokensPerFrame == 80);
    const std::size_t kCurrentElements =
        kTokensPerFrame * static_cast<std::size_t>(featureDim);
    ASSERT_EQ(firstKeys.size(), kCurrentElements);
    ASSERT_EQ(firstValues.size(), kCurrentElements);
    ASSERT_EQ(secondKeys.size(), kCurrentElements);
    ASSERT_EQ(secondValues.size(), kCurrentElements);
    EXPECT_TRUE(firstReference.isApprox(pose));
    EXPECT_TRUE(secondReference.isApprox(currentPose));
    EXPECT_TRUE(firstPlanningReference.isApprox(pose));
    EXPECT_TRUE(secondPlanningReference.isApprox(pose));
    EXPECT_FALSE(std::equal(firstKeys.begin(), firstKeys.end(),
                            secondKeys.begin()));

    const std::vector<std::vector<double>> references = {
        {2.0, 0.5, 0.0, 1.0, 0.0, 0.0}};
    std::vector<double> coefficients;
    EXPECT_TRUE(inference.QueryWithFeature(
        firstKeys, firstValues, firstReference, references, coefficients));
    const std::size_t incompatibleElements =
        (kTokensPerFrame == 80 ? 48U : 80U) * static_cast<std::size_t>(featureDim);
    EXPECT_FALSE(inference.QueryWithFeature(
        std::vector<float>(incompatibleElements, 0.1F),
        std::vector<float>(incompatibleElements, 0.2F),
        firstReference, references, coefficients));

    Eigen::Matrix4d nextPose = Eigen::Matrix4d::Identity();
    nextPose(0, 3) = 60.;
    nextPose.block<3, 3>(0, 0) = Eigen::AngleAxisd(.7, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    Eigen::Matrix4d nextScene, nextPlanningReference;
    ASSERT_TRUE(inference.ExtractTemporalFeatures(
        secondDepth, nextPose, secondKeys, secondValues, nextScene, &nextPlanningReference));
    EXPECT_TRUE(nextPlanningReference.isApprox(nextPose));
    // An already published KV snapshot retains its previous reference even
    // after the queue advances to another pose and heading.
    EXPECT_TRUE(secondPlanningReference.isApprox(pose));

    inference.ResetTemporalState();
    EXPECT_FALSE(inference.HasFullTemporalWindow());
    for (int capture = 0; capture < 10; ++capture) {
        const bool ready = inference.ExtractTemporalFeatures(
            firstDepth, pose, firstKeys, firstValues, firstReference);
        ASSERT_EQ(ready, capture == 9);
        EXPECT_EQ(inference.HasFullTemporalWindow(), capture == 9);
        if (!ready) {
            EXPECT_TRUE(firstKeys.empty());
            EXPECT_TRUE(firstValues.empty());
        }
    }
    EXPECT_EQ(firstKeys.size(), kCurrentElements);
    EXPECT_EQ(firstValues.size(), kCurrentElements);
}

TEST(DepthCostInferenceTest, RejectsKeyframesOverlappingAnyQueuedFrame) {
    const char *testDir = std::getenv("DEPTH2COST_CACHEABLE_TEST_DIR");
    const auto path = [&](const char *name) {
        return testDir != nullptr && *testDir != '\0'
            ? std::string(testDir) + "/" + name
            : ModelPath(name);
    };
    const auto featureDim =
        OnnxOutputTokenDim(path("depth2cost_current_encoder.onnx"));
    if (featureDim <= 0 ||
        !ModelManifestUsesTokenDim(path("depth2cost_model.json"), featureDim)) {
        GTEST_SKIP() << "split ONNX bundle lacks a consistent feature dimension";
    }

    // Identical poses have overlap 1.0, so threshold 1.0 also checks that
    // equality rejects a keyframe rather than advancing the history queue.
    for (const double threshold : {0.85, 1.0}) {
        SCOPED_TRACE(threshold);
        DepthCostInference inference;
        DepthCostInference reference;
        for (auto *instance : {&inference, &reference}) {
            ASSERT_TRUE(instance->Initialize(
                path("depth2cost_history_encoder.onnx"),
                path("depth2cost_mlp.onnx"), Eigen::Matrix4d::Identity(),
                1.0, 0.75, 24.0, threshold, 2.0, 2.0, 1.0,
                static_cast<int>(featureDim), 1,
                path("depth2cost_current_encoder.onnx")));
        }
        std::vector<float> keys, values, expectedKeys, expectedValues;
        Eigen::Matrix4d sceneTwb = Eigen::Matrix4d::Identity();
        Eigen::Matrix4d expectedTwb = Eigen::Matrix4d::Identity();
        auto observe = [&](DepthCostInference &instance, double x, float depth,
                           std::vector<float> &outputKeys,
                           std::vector<float> &outputValues,
                           Eigen::Matrix4d &outputTwb) {
            Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
            pose(0, 3) = x;
            return instance.ExtractTemporalFeatures(
                cv::Mat(48, 64, CV_32FC1, cv::Scalar(depth)), pose,
                outputKeys, outputValues, outputTwb);
        };
        auto expectSameHistory = [&](double x, float depth) {
            ASSERT_TRUE(observe(inference, x, depth, keys, values, sceneTwb));
            ASSERT_TRUE(observe(reference, x, depth, expectedKeys,
                                expectedValues, expectedTwb));
            ASSERT_EQ(keys.size(), expectedKeys.size());
            ASSERT_EQ(values.size(), expectedValues.size());
            for (std::size_t i = 0; i < keys.size(); ++i) {
                ASSERT_NEAR(keys[i], expectedKeys[i], 1e-6F) << "key=" << i;
                ASSERT_NEAR(values[i], expectedValues[i], 1e-6F)
                    << "value=" << i;
            }
            EXPECT_TRUE(sceneTwb.isApprox(expectedTwb));
        };

        // Collect nine real observations before either encoder is ready.
        for (int capture = 0; capture < 9; ++capture) {
            ASSERT_FALSE(observe(inference, 0.0, 8.0F, keys, values, sceneTwb));
            ASSERT_FALSE(observe(reference, 0.0, 8.0F, expectedKeys,
                                 expectedValues, expectedTwb));
            EXPECT_FALSE(inference.HasFullTemporalWindow());
        }
        // These FOVs are disjoint. The reference sees only accepted keyframes.
        expectSameHistory(0.0, 8.0F);
        EXPECT_TRUE(inference.HasFullTemporalWindow());
        expectSameHistory(60.0, 9.0F);
        expectSameHistory(120.0, 10.0F);

        // Age 1 is not one of the four encoder samples, but must still veto
        // insertion. A rejected observation must not alter later history KV.
        ASSERT_TRUE(observe(inference, 60.0, 20.0F, keys, values, sceneTwb));
        expectSameHistory(180.0, 11.0F);
        // The oldest queued frame must also veto a return to its position.
        ASSERT_TRUE(observe(inference, 0.0, 21.0F, keys, values, sceneTwb));
        expectSameHistory(240.0, 12.0F);
        // The latest frame remains part of the comparison as well.
        ASSERT_TRUE(observe(inference, 240.0, 22.0F, keys, values, sceneTwb));
        expectSameHistory(300.0, 13.0F);
    }
}

TEST(DepthCostInferenceTest, NormalizesSpeedInputAndScalesReconstructedCost) {
    const char *testDir = std::getenv("DEPTH2COST_CACHEABLE_TEST_DIR");
    if (testDir == nullptr || *testDir == '\0') {
        GTEST_SKIP() << "set DEPTH2COST_CACHEABLE_TEST_DIR to an 8D split ONNX bundle";
    }
    const auto path = [&](const std::string &name) {
        return std::string(testDir) + "/" + name;
    };
    const auto featureDim = OnnxOutputTokenDim(path("depth2cost_current_encoder.onnx"));
    ASSERT_GT(featureDim, 0);
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "max_speed_query_test");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    Ort::Session mlp(env, path("depth2cost_mlp.onnx").c_str(), options);
    const auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    const auto tokens = OnnxCurrentTokenCount(path("depth2cost_current_encoder.onnx"));
    ASSERT_TRUE(tokens == 48 || tokens == 80);
    std::vector<float> keys(tokens * featureDim, 0.1F), values(tokens * featureDim, 0.2F);
    const std::array<int64_t, 3> kvShape = {1, tokens, featureDim};
    const std::array<int64_t, 2> waypointShape = {1, 8};
    const std::vector<std::vector<double>> references = {{2.0, 0.5, -0.3, 1.0, 0.1, 0.2}};
    for (const double maxSpeed : {0.0, 2.0, 24.0}) {
        DepthCostInference inference;
        ASSERT_TRUE(inference.Initialize(
            path("depth2cost_history_encoder.onnx"), path("depth2cost_mlp.onnx"),
            Eigen::Matrix4d::Identity(), 1.0, 0.75, 24.0, 0.85,
            2.0, maxSpeed, 0.6, static_cast<int>(featureDim), 1,
            path("depth2cost_current_encoder.onnx")));
        std::vector<double> coefficients;
        ASSERT_TRUE(inference.QueryWithFeature(
            keys, values, Eigen::Matrix4d::Identity(), references, coefficients, false));
        ASSERT_EQ(coefficients.size(), 28U);

        std::vector<float> waypoint = {2.0F, 0.5F, -0.3F, 1.0F, 0.1F, 0.2F, 0.6F,
            static_cast<float>(std::clamp(maxSpeed / 12.0, 0.0, 1.0))};
        auto keyTensor = Ort::Value::CreateTensor<float>(
            memory, keys.data(), keys.size(), kvShape.data(), kvShape.size());
        auto valueTensor = Ort::Value::CreateTensor<float>(
            memory, values.data(), values.size(), kvShape.data(), kvShape.size());
        auto waypointTensor = Ort::Value::CreateTensor<float>(
            memory, waypoint.data(), waypoint.size(), waypointShape.data(), waypointShape.size());
        Ort::Value inputs[] = {std::move(keyTensor), std::move(valueTensor),
                              std::move(waypointTensor)};
        const char *inputNames[] = {"scene_keys", "scene_values", "waypoint"};
        const char *outputNames[] = {"cost_factors"};
        auto output = mlp.Run(Ort::RunOptions{nullptr}, inputNames, inputs,
                              mlp.GetInputCount(), outputNames, 1);
        const float *raw = output[0].GetTensorData<float>();
        const std::vector<double> factors(raw, raw + 28);
        const Eigen::Vector3d position(0.2, -0.1, 0.3), velocity(1.2, 0.2, -0.4);
        // Preserve the existing MPC runtime's additional speed weighting.
        const double expected = maxSpeed * maxSpeed * EvaluateFactorCost(factors, position, velocity);
        EXPECT_NEAR(EvaluateCost(coefficients, position, velocity), expected,
                    1e-8 * std::max(1.0, std::abs(expected)));
    }
}

TEST(DepthCostInferenceTest, CostOnlyQueryPreservesReferencesAcrossPlanningFrames) {
    const auto featureDim = OnnxOutputTokenDim(ModelPath("depth2cost_current_encoder.onnx"));
    const auto tokens = OnnxCurrentTokenCount(ModelPath("depth2cost_current_encoder.onnx"));
    ASSERT_GT(featureDim, 0);
    ASSERT_GT(tokens, 0);
    DepthCostInference inference;
    ASSERT_TRUE(inference.Initialize(
        ModelPath("depth2cost_history_encoder.onnx"), ModelPath("depth2cost_mlp.onnx"),
        Eigen::Matrix4d::Identity(), 1., .75, 24., .85, 2., 2., .6,
        static_cast<int>(featureDim), 1, ModelPath("depth2cost_current_encoder.onnx")));
    const std::vector<float> keys(tokens * featureDim, .1F), values(tokens * featureDim, .2F);
    const std::vector<std::vector<double>> references = {
        {3., -.5, 1.2, 1., .1, .2, .3, .4, .5},
        {4., 1., 1.5, .7, .2, -.1, .4, .1, .2}};
    const auto original = references;
    Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
    pose.block<3, 3>(0, 0) = Eigen::AngleAxisd(.7, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    pose.block<3, 1>(0, 3) = Eigen::Vector3d(1., -2., .4);
    Eigen::Matrix4d planningPose = Eigen::Matrix4d::Identity();
    planningPose.block<3, 3>(0, 0) = Eigen::AngleAxisd(-.4, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    std::vector<double> world, planning;
    std::vector<std::vector<double>> returnedReferences;
    ASSERT_TRUE(inference.QueryWithFeature(keys, values, pose, references, world, true,
                                           &returnedReferences));
    EXPECT_EQ(returnedReferences, original);
    ASSERT_TRUE(inference.QueryWithFeature(keys, values, pose, references, planning, false,
                                           nullptr, &planningPose));
    const auto expected = HorizonFrame(planningPose).WorldToHorizonCostCoefficients(world);
    ASSERT_EQ(planning.size(), expected.size());
    for (size_t i = 0; i < planning.size(); ++i)
        EXPECT_NEAR(planning[i], expected[i], 1e-9 * std::max(1., std::abs(expected[i])));
    EXPECT_EQ(references, original);
}

TEST(DepthCostInferenceTest, SamplesKeyframeAgesAcrossStartupAndQueueRollover) {
    const auto featureDim =
        OnnxOutputTokenDim(ModelPath("depth2cost_encoder.onnx"));
    if (!DeployedModelUsesFactorizedCost() ||
        !DeployedModelUsesVelocityWaypoint() ||
        featureDim <= 0 ||
        !ModelManifestUsesTokenDim(
            ModelPath("depth2cost_model.json"), featureDim)) {
        GTEST_SKIP() << "deployed ONNX model lacks the temporal KV interface";
    }
    DepthCostInference inference;
    ASSERT_TRUE(inference.Initialize(
        ModelPath("depth2cost_encoder.onnx"), ModelPath("depth2cost_mlp.onnx"),
        Eigen::Matrix4d::Identity(), 1.0, 0.75, 24.0, 0.85, 2.0, 2.0, 1.0,
        static_cast<int>(featureDim), 1));
    EXPECT_FALSE(inference.HasFullTemporalWindow());

    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "keyframe_sampling_test");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    options.SetInterOpNumThreads(1);
    Ort::Session encoder(env, ModelPath("depth2cost_encoder.onnx").c_str(),
                         options);
    const auto memory =
        Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    std::vector<float> sceneKeys, sceneValues;
    Eigen::Matrix4d sceneTwb = Eigen::Matrix4d::Identity();
    const std::size_t queryElements =
        48U * static_cast<std::size_t>(featureDim);

    // Compare against a direct encoder call using four explicitly selected
    // keyframes followed by the current frame, independent of the production
    // queue and sampling implementation.
    auto expectEncoderInputs = [&](const std::array<int, 4> &keyframeIds,
                                   double currentX, float currentDepth) {
        constexpr std::size_t pixels = 48U * 64U;
        std::vector<float> depths(5U * pixels);
        std::vector<float> contexts(5U * 7U, 0.0F);
        for (std::size_t i = 0; i < keyframeIds.size(); ++i) {
            std::fill_n(depths.begin() + i * pixels, pixels,
                        static_cast<float>(keyframeIds[i] + 1));
            contexts[i * 7U + 2U] = 1.0F;
            contexts[i * 7U + 3U] =
                static_cast<float>(10.0 * keyframeIds[i] - currentX);
        }
        std::fill_n(depths.begin() + 4U * pixels, pixels, currentDepth);
        contexts[4U * 7U + 2U] = 1.0F;
        const std::array<int64_t, 5> depthShape = {1, 5, 1, 48, 64};
        const std::array<int64_t, 3> contextShape = {1, 5, 7};
        Ort::Value inputs[] = {
            Ort::Value::CreateTensor<float>(
                memory, depths.data(), depths.size(), depthShape.data(),
                depthShape.size()),
            Ort::Value::CreateTensor<float>(
                memory, contexts.data(), contexts.size(), contextShape.data(),
                contextShape.size())};
        const char *inputNames[] = {"raw_depth", "frame_context"};
        const char *outputNames[] = {"scene_keys", "scene_values"};
        auto outputs = encoder.Run(Ort::RunOptions{nullptr}, inputNames,
                                   inputs, 2, outputNames, 2);
        ASSERT_EQ(sceneKeys.size(), queryElements);
        ASSERT_EQ(sceneValues.size(), queryElements);
        for (std::size_t outputIndex = 0; outputIndex < 2; ++outputIndex) {
            const auto &actual = outputIndex == 0 ? sceneKeys : sceneValues;
            const auto &output = outputs[outputIndex];
            ASSERT_EQ(output.GetTensorTypeAndShapeInfo().GetElementCount(),
                      5U * queryElements);
            const float *expected =
                output.GetTensorData<float>() + 4U * queryElements;
            for (std::size_t i = 0; i < queryElements; ++i) {
                ASSERT_NEAR(actual[i], expected[i], 1e-6F)
                    << "output=" << outputIndex << " element=" << i;
            }
        }
    };

    for (int capture = 0; capture < 12; ++capture) {
        SCOPED_TRACE(capture);
        Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
        pose(0, 3) = 10.0 * capture; // Enough motion to insert a keyframe.
        cv::Mat depth(48, 64, CV_32FC1, cv::Scalar(capture + 1.0F));
        const bool ready = inference.ExtractTemporalFeatures(
            depth, pose, sceneKeys, sceneValues, sceneTwb);
        ASSERT_EQ(ready, capture >= 9);
        EXPECT_EQ(inference.HasFullTemporalWindow(), capture >= 9);
        if (!ready) {
            EXPECT_TRUE(sceneKeys.empty());
            EXPECT_TRUE(sceneValues.empty());
            continue;
        }
        EXPECT_TRUE(inference.HasFullTemporalWindow());
        EXPECT_TRUE(sceneTwb.isApprox(pose));
        if (capture == 9) {
            expectEncoderInputs({0, 3, 5, 7}, 90.0, 10.0F);
        } else if (capture == 11) {
            expectEncoderInputs({2, 5, 7, 9}, 110.0, 12.0F);
        }

        // A non-keyframe observation must become the query frame without
        // consuming an age in the historical keyframe queue.
        Eigen::Matrix4d nearbyPose = pose;
        nearbyPose(0, 3) += 0.01;
        depth.setTo(23.0F);
        ASSERT_TRUE(inference.ExtractTemporalFeatures(
            depth, nearbyPose, sceneKeys, sceneValues, sceneTwb));
        EXPECT_TRUE(sceneTwb.isApprox(nearbyPose));
        expectEncoderInputs(
            {std::max(0, capture - 9), std::max(0, capture - 6),
             std::max(0, capture - 4), std::max(0, capture - 2)},
            nearbyPose(0, 3), 23.0F);
    }

    inference.ResetTemporalState();
    EXPECT_FALSE(inference.HasFullTemporalWindow());
    cv::Mat depth(48, 64, CV_32FC1, cv::Scalar(1.0F));
    for (int capture = 0; capture < 10; ++capture) {
        ASSERT_EQ(inference.ExtractTemporalFeatures(
            depth, Eigen::Matrix4d::Identity(), sceneKeys, sceneValues, sceneTwb),
            capture == 9);
    }
    EXPECT_TRUE(inference.HasFullTemporalWindow());
    EXPECT_TRUE(sceneTwb.isApprox(Eigen::Matrix4d::Identity()));
    expectEncoderInputs({0, 0, 0, 0}, 0.0, 1.0F);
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

    constexpr double maxSpeed = 3.5;
    std::vector<double> worldCoefficients;
    ASSERT_TRUE(DepthCostInference::TransformCostFactorsToWorld(
        localFactors, Twb, worldCoefficients, maxSpeed));

    const Eigen::Vector3d worldPosition(5.0, 1.0, 2.5);
    const Eigen::Vector3d worldVelocity(2.0, -0.4, 0.3);
    const Eigen::Matrix3d horizonRotation =
        DepthCostInference::MakeHorizonRotation(Twb);
    const Eigen::Vector3d localPosition =
        horizonRotation.transpose() *
        (worldPosition - worldPositionCenter);
    const Eigen::Vector3d localVelocity =
        horizonRotation.transpose() * worldVelocity;

    EXPECT_NEAR(maxSpeed * maxSpeed * EvaluateFactorCost(localFactors, localPosition, localVelocity),
                EvaluateCost(worldCoefficients,
                             worldPosition - worldPositionCenter,
                             worldVelocity),
                1e-10);
}

TEST(DepthCostInferenceTest, ZeroFactorsKeepSmallPositiveVelocityCurvature) {
    const std::vector<double> factors(28, 0.0);
    const Eigen::Matrix3d rotation =
        Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    std::vector<double> coeff;
    ASSERT_TRUE(DepthCostInference::TransformCostFactorsToFrame(
        factors, rotation, coeff, 1.0));

    Eigen::Matrix<double, 6, 6> Q;
    std::size_t index = 0;
    for (int row = 0; row < 6; ++row) {
        for (int col = row; col < 6; ++col) {
            Q(row, col) = Q(col, row) = coeff[index++];
        }
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eigen(Q);
    ASSERT_EQ(eigen.info(), Eigen::Success);
    EXPECT_GT(eigen.eigenvalues().minCoeff(), 0.0);
    EXPECT_NEAR(eigen.eigenvalues().minCoeff(), 1e-4, 1e-12);
    for (int axis = 0; axis < 3; ++axis) {
        const Eigen::Vector3d velocity = 8.0 * Eigen::Vector3d::Unit(axis);
        EXPECT_NEAR(EvaluateCost(coeff, Eigen::Vector3d::Zero(), velocity),
                    0.0064, 1e-12);
    }
}

TEST(DepthCostInferenceTest, DirectHorizonRotationMatchesWorldIntermediate) {
    std::vector<double> factors(28);
    for (size_t i = 0; i < factors.size(); ++i) factors[i] = .01 * (i + 1);
    Eigen::Matrix4d live = Eigen::Matrix4d::Identity();
    live.block<3, 3>(0, 0) = Eigen::AngleAxisd(.8, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    live.block<3, 1>(0, 3) = Eigen::Vector3d(3., -2., 1.);
    for (double yaw : {-.4, .8, 1.57}) {
        Eigen::Matrix4d reference = Eigen::Matrix4d::Identity();
        reference.block<3, 3>(0, 0) = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        reference.block<3, 1>(0, 3) = Eigen::Vector3d(-4., 5., .5);
        std::vector<double> world, direct;
        ASSERT_TRUE(DepthCostInference::TransformCostFactorsToWorld(factors, live, world, 3.5));
        const auto expected = HorizonFrame(reference).WorldToHorizonCostCoefficients(world);
        const Eigen::Matrix3d rotation = DepthCostInference::MakeHorizonRotation(reference).transpose() *
                                         DepthCostInference::MakeHorizonRotation(live);
        ASSERT_TRUE(DepthCostInference::TransformCostFactorsToFrame(factors, rotation, direct, 3.5));
        for (size_t i = 0; i < direct.size(); ++i) EXPECT_NEAR(direct[i], expected[i], 1e-12);
    }
}
