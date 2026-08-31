#include "DepthCostInference.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <numeric>

#include <onnxruntime_cxx_api.h>

namespace {
constexpr size_t kWaypointDim = 4;
constexpr size_t kStateCostDim = 6;
constexpr size_t kQFactorDim = 21;
constexpr size_t kCoeffDim = kQFactorDim + 1;
constexpr double kQIdentityWeight = 0.1;
constexpr size_t kAdjustmentDim = 3;
constexpr size_t kSceneFeatureDim = 256;
constexpr size_t kTemporalContextDim = 6;
constexpr double kVelocityInputScaleMultiplier = 5.5;
constexpr int kRawDepthWidth = 640;
constexpr int kRawDepthHeight = 480;
constexpr size_t kRawDepthCount = kRawDepthWidth * kRawDepthHeight;
} // namespace

struct DepthCostInference::Impl {
    double fovXHalfTan = 1.0;
    double speedScale = 11.0;
    double collisionRq = 1.0;
    bool ready = false;
    bool enableWaypointAdjustment = true;

    Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "depth_cost_inference"};
    Ort::SessionOptions sessionOptions;
    Ort::MemoryInfo memoryInfo =
        Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    std::unique_ptr<Ort::Session> cnnSession;
    std::unique_ptr<Ort::Session> mlpSession;
    std::unique_ptr<Ort::Session> adjustmentCnnSession;
    std::unique_ptr<Ort::Session> adjustmentMlpSession;
    std::unique_ptr<Ort::Session> temporalSession;

    // These buffers retain their capacity between frames. The depth callback and
    // MPC callback use disjoint buffers and sessions, so they can still run in
    // parallel in the ROS multi-threaded executor.
    std::vector<float> rawDepth;
    std::vector<float> repeatedFeatures;
    std::vector<float> repeatedAdjustmentFeatures;
    std::vector<float> temporalInput;
    std::vector<float> temporalContext;
    std::vector<float> temporalOutput;
    std::vector<float> waypointInput;
    std::vector<float> adjustmentOutput;
    std::vector<float> factorOutput;
};

DepthCostInference::DepthCostInference() : mImpl(new Impl()) {
}

DepthCostInference::~DepthCostInference() {
    delete mImpl;
}

bool DepthCostInference::Initialize(const std::string &cnnPath,
                                    const std::string &mlpPath,
                                    const std::string &adjustmentCnnPath,
                                    const std::string &adjustmentMlpPath,
                                    const std::string &temporalPath,
                                    double fovXHalfTan,
                                    double speedMtp,
                                    double collisionRq,
                                    bool enableWaypointAdjustment,
                                    int intraOpThreads) {
    mImpl->ready = false;
    mImpl->fovXHalfTan = fovXHalfTan;
    mImpl->speedScale = speedMtp * kVelocityInputScaleMultiplier;
    mImpl->collisionRq = collisionRq;
    mImpl->enableWaypointAdjustment = enableWaypointAdjustment;
    mImpl->adjustmentCnnSession.reset();
    mImpl->adjustmentMlpSession.reset();
    mImpl->temporalSession.reset();

    if (mImpl->speedScale <= 0.0 || mImpl->collisionRq < 0.0) {
        std::cerr << "[DepthCostInference] speedMtp must be positive and "
                     "collisionRq must be non-negative."
                  << std::endl;
        return false;
    }

    if (cnnPath.empty() || mlpPath.empty()) {
        std::cerr << "[DepthCostInference] ONNX model path is empty." << std::endl;
        return false;
    }
    if (!std::ifstream(cnnPath).good()) {
        std::cerr << "[DepthCostInference] CNN ONNX not found: " << cnnPath
                  << std::endl;
        return false;
    }
    if (!std::ifstream(mlpPath).good()) {
        std::cerr << "[DepthCostInference] MLP ONNX not found: " << mlpPath
                  << std::endl;
        return false;
    }
    if (enableWaypointAdjustment &&
        (!std::ifstream(adjustmentCnnPath).good() ||
         !std::ifstream(adjustmentMlpPath).good())) {
        std::cerr << "[DepthCostInference] waypoint adjustment requested but "
                     "an adjustment CNN/MLP ONNX is missing; continuing without "
                     "deployment-time reference adjustment: "
                  << adjustmentCnnPath << ", " << adjustmentMlpPath
                  << std::endl;
        mImpl->enableWaypointAdjustment = false;
    }
    if (!temporalPath.empty() && !std::ifstream(temporalPath).good()) {
        std::cerr << "[DepthCostInference] temporal ONNX not found: "
                  << temporalPath << std::endl;
        return false;
    }

    try {
        mImpl->sessionOptions.SetIntraOpNumThreads(
            std::max(1, intraOpThreads));
        mImpl->sessionOptions.SetInterOpNumThreads(1);
        mImpl->sessionOptions.SetExecutionMode(ExecutionMode::ORT_SEQUENTIAL);
        mImpl->sessionOptions.SetGraphOptimizationLevel(
            GraphOptimizationLevel::ORT_ENABLE_ALL);
        mImpl->cnnSession.reset(
            new Ort::Session(mImpl->env, cnnPath.c_str(), mImpl->sessionOptions));
        mImpl->mlpSession.reset(
            new Ort::Session(mImpl->env, mlpPath.c_str(), mImpl->sessionOptions));
        if (mImpl->enableWaypointAdjustment) {
            mImpl->adjustmentCnnSession.reset(new Ort::Session(
                mImpl->env, adjustmentCnnPath.c_str(),
                mImpl->sessionOptions));
            mImpl->adjustmentMlpSession.reset(new Ort::Session(
                mImpl->env, adjustmentMlpPath.c_str(),
                mImpl->sessionOptions));
        }
        if (!temporalPath.empty()) {
            mImpl->temporalSession.reset(new Ort::Session(
                mImpl->env, temporalPath.c_str(), mImpl->sessionOptions));
        }
        mImpl->rawDepth.resize(kRawDepthCount);
        mImpl->ready = true;
    } catch (const Ort::Exception &e) {
        std::cerr << "[DepthCostInference] ONNX Runtime init failed: " << e.what()
                  << std::endl;
        mImpl->ready = false;
    }
    return mImpl->ready;
}

bool DepthCostInference::IsReady() const {
    return mImpl->ready;
}

Eigen::Matrix3d
DepthCostInference::MakeHorizonRotation(const Eigen::Matrix4d &Twb) {
    const Eigen::Matrix3d Rwb = Twb.block<3, 3>(0, 0);
    Eigen::Vector3d fwd = Rwb.col(0);
    fwd.z() = 0.0;
    if (fwd.norm() < 1e-6) {
        fwd = Eigen::Vector3d::UnitX();
    } else {
        fwd.normalize();
    }
    const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
    Eigen::Matrix3d horizonRotation;
    horizonRotation.col(0) = fwd;
    horizonRotation.col(1) = up.cross(fwd);
    horizonRotation.col(2) = up;
    return horizonRotation;
}

bool DepthCostInference::TransformCostFactorsToWorld(
    const std::vector<double> &localFactors,
    const Eigen::Matrix4d &Twb,
    std::vector<double> &worldCoefficients) {
    if (localFactors.size() != kCoeffDim || !Twb.allFinite()) {
        return false;
    }

    Eigen::Matrix<double, kStateCostDim, kStateCostDim> q =
        Eigen::Matrix<double, kStateCostDim, kStateCostDim>::Zero();
    std::size_t factorIndex = 0;
    for (std::size_t row = 0; row < kStateCostDim; ++row) {
        for (std::size_t col = row; col < kStateCostDim; ++col) {
            q(row, col) = localFactors[factorIndex++];
        }
    }
    const Eigen::Matrix<double, kStateCostDim, kStateCostDim> localQ =
        q.transpose() * q +
        kQIdentityWeight *
        Eigen::Matrix<double, kStateCostDim, kStateCostDim>::Identity();

    const Eigen::Matrix3d horizonRotation = MakeHorizonRotation(Twb);
    Eigen::Matrix<double, kStateCostDim, kStateCostDim> worldToLocal =
        Eigen::Matrix<double, kStateCostDim, kStateCostDim>::Identity();
    worldToLocal.block<3, 3>(0, 0) = horizonRotation.transpose();
    worldToLocal.block<3, 3>(3, 3) = horizonRotation.transpose();

    const Eigen::Matrix<double, kStateCostDim, kStateCostDim> worldQ =
        worldToLocal.transpose() * localQ * worldToLocal;
    if (!worldQ.allFinite()) {
        return false;
    }

    worldCoefficients.assign(kCoeffDim, 0.0);
    std::size_t coefficientIndex = 0;
    for (std::size_t row = 0; row < kStateCostDim; ++row) {
        for (std::size_t col = row; col < kStateCostDim; ++col) {
            worldCoefficients[coefficientIndex++] = worldQ(row, col);
        }
    }
    const double b = localFactors[kQFactorDim];
    worldCoefficients[kQFactorDim] = b * b;
    return true;
}

bool DepthCostInference::EnhanceCostSceneFeatures(
    const std::vector<std::vector<float>> &rawCostSceneFeatures,
    const std::vector<std::vector<float>> &frameContexts,
    std::vector<std::vector<float>> &enhancedCostSceneFeatures) {
    enhancedCostSceneFeatures.clear();
    if (!mImpl->ready) {
        return false;
    }
    if (rawCostSceneFeatures.empty()) {
        return true;
    }
    if (frameContexts.size() != rawCostSceneFeatures.size()) {
        std::cerr << "[DepthCostInference] temporal context count "
                  << frameContexts.size() << " does not match scene feature "
                  << "count " << rawCostSceneFeatures.size() << std::endl;
        return false;
    }
    for (std::size_t i = 0; i < rawCostSceneFeatures.size(); ++i) {
        if (rawCostSceneFeatures[i].size() != kSceneFeatureDim) {
            std::cerr << "[DepthCostInference] raw scene feature " << i
                      << " has unexpected dimension "
                      << rawCostSceneFeatures[i].size() << std::endl;
            return false;
        }
        if (frameContexts[i].size() != kTemporalContextDim) {
            std::cerr << "[DepthCostInference] temporal context " << i
                      << " has unexpected dimension "
                      << frameContexts[i].size() << std::endl;
            return false;
        }
    }
    if (!mImpl->temporalSession) {
        enhancedCostSceneFeatures = rawCostSceneFeatures;
        return true;
    }

    const std::size_t frameCount = rawCostSceneFeatures.size();
    mImpl->temporalInput.resize(frameCount * kSceneFeatureDim);
    mImpl->temporalContext.resize(frameCount * kTemporalContextDim);
    for (std::size_t i = 0; i < frameCount; ++i) {
        std::copy(rawCostSceneFeatures[i].begin(),
                  rawCostSceneFeatures[i].end(),
                  mImpl->temporalInput.begin() + i * kSceneFeatureDim);
        std::copy(frameContexts[i].begin(), frameContexts[i].end(),
                  mImpl->temporalContext.begin() + i * kTemporalContextDim);
    }
    mImpl->temporalOutput.assign(frameCount * kSceneFeatureDim, 0.0F);

    std::array<int64_t, 3> featureShape = {
        1, static_cast<int64_t>(frameCount),
        static_cast<int64_t>(kSceneFeatureDim)};
    std::array<int64_t, 3> contextShape = {
        1, static_cast<int64_t>(frameCount),
        static_cast<int64_t>(kTemporalContextDim)};
    Ort::Value inputTensor = Ort::Value::CreateTensor<float>(
        mImpl->memoryInfo, mImpl->temporalInput.data(),
        mImpl->temporalInput.size(), featureShape.data(),
        featureShape.size());
    Ort::Value contextTensor = Ort::Value::CreateTensor<float>(
        mImpl->memoryInfo, mImpl->temporalContext.data(),
        mImpl->temporalContext.size(), contextShape.data(),
        contextShape.size());
    Ort::Value outputTensor = Ort::Value::CreateTensor<float>(
        mImpl->memoryInfo, mImpl->temporalOutput.data(),
        mImpl->temporalOutput.size(), featureShape.data(),
        featureShape.size());

    try {
        const char *inputNames[] = {"scene_features", "frame_context"};
        const char *outputNames[] = {"enhanced_scene_features"};
        Ort::Value inputs[] = {std::move(inputTensor), std::move(contextTensor)};
        mImpl->temporalSession->Run(Ort::RunOptions{nullptr}, inputNames,
                                    inputs, 2, outputNames,
                                    &outputTensor, 1);
    } catch (const Ort::Exception &e) {
        std::cerr << "[DepthCostInference] ONNX Runtime temporal encoder "
                     "failed: "
                  << e.what() << std::endl;
        return false;
    }

    enhancedCostSceneFeatures.resize(frameCount);
    for (std::size_t i = 0; i < frameCount; ++i) {
        auto &feature = enhancedCostSceneFeatures[i];
        feature.resize(kSceneFeatureDim);
        std::copy(mImpl->temporalOutput.begin() + i * kSceneFeatureDim,
                  mImpl->temporalOutput.begin() +
                      (i + 1) * kSceneFeatureDim,
                  feature.begin());
        if (!std::all_of(feature.begin(), feature.end(),
                         [](float value) { return std::isfinite(value); })) {
            std::cerr << "[DepthCostInference] temporal encoder returned "
                         "non-finite scene feature at frame "
                      << i << std::endl;
            return false;
        }
    }
    return true;
}

bool DepthCostInference::ExtractSceneFeatures(
    const cv::Mat &depthImage, std::vector<float> &costSceneFeatures,
    std::vector<float> &adjustmentSceneFeatures) {
    costSceneFeatures.clear();
    adjustmentSceneFeatures.clear();
    if (!mImpl->ready || depthImage.empty()) {
        return false;
    }

    if (depthImage.cols != kRawDepthWidth || depthImage.rows != kRawDepthHeight) {
        std::cerr << "[DepthCostInference] expected raw depth "
                  << kRawDepthWidth << "x" << kRawDepthHeight << ", got "
                  << depthImage.cols << "x" << depthImage.rows << std::endl;
        return false;
    }
    if (depthImage.type() != CV_16UC1 && depthImage.type() != CV_32FC1) {
        std::cerr << "[DepthCostInference] Unsupported depth image type: "
                  << depthImage.type() << std::endl;
        return false;
    }

    if (depthImage.type() == CV_16UC1) {
        cv::Mat depthMeters(kRawDepthHeight, kRawDepthWidth, CV_32FC1,
                            mImpl->rawDepth.data());
        depthImage.convertTo(depthMeters, CV_32FC1, 0.001);
    } else if (depthImage.isContinuous()) {
        std::memcpy(mImpl->rawDepth.data(), depthImage.ptr<float>(),
                    kRawDepthCount * sizeof(float));
    } else {
        for (int r = 0; r < kRawDepthHeight; ++r) {
            std::memcpy(mImpl->rawDepth.data() + r * kRawDepthWidth,
                        depthImage.ptr<float>(r),
                        kRawDepthWidth * sizeof(float));
        }
    }

    std::array<int64_t, 4> depthShape = {1, 1, kRawDepthHeight,
                                         kRawDepthWidth};
    Ort::Value depthTensor = Ort::Value::CreateTensor<float>(
        mImpl->memoryInfo, mImpl->rawDepth.data(), mImpl->rawDepth.size(),
        depthShape.data(), depthShape.size());

    try {
        const char *cnnInputNames[] = {"raw_depth"};
        const char *cnnOutputNames[] = {"scene_feature"};
        costSceneFeatures.resize(kSceneFeatureDim);
        std::array<int64_t, 2> featureShape = {1, kSceneFeatureDim};
        Ort::Value featureTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, costSceneFeatures.data(), costSceneFeatures.size(),
            featureShape.data(), featureShape.size());
        mImpl->cnnSession->Run(
            Ort::RunOptions{nullptr}, cnnInputNames, &depthTensor, 1,
            cnnOutputNames, &featureTensor, 1);
        if (mImpl->enableWaypointAdjustment) {
            const char *adjustmentCnnOutputNames[] = {
                "adjustment_scene_feature"};
            adjustmentSceneFeatures.resize(kSceneFeatureDim);
            Ort::Value adjustmentFeatureTensor = Ort::Value::CreateTensor<float>(
                mImpl->memoryInfo, adjustmentSceneFeatures.data(),
                adjustmentSceneFeatures.size(), featureShape.data(),
                featureShape.size());
            mImpl->adjustmentCnnSession->Run(
                Ort::RunOptions{nullptr}, cnnInputNames, &depthTensor, 1,
                adjustmentCnnOutputNames, &adjustmentFeatureTensor, 1);
        }
    } catch (const Ort::Exception &e) {
        std::cerr << "[DepthCostInference] ONNX Runtime CNN failed: " << e.what()
                  << std::endl;
        return false;
    }
    return true;
}

bool DepthCostInference::QueryWithFeature(
    const std::vector<float> &costSceneFeatures,
    const std::vector<float> &adjustmentSceneFeatures,
    const Eigen::Matrix4d &Twb,
    const std::vector<std::vector<double>> &refPath,
    std::vector<std::vector<double>> &adjustedRefPath,
    std::vector<double> &coefficients) {
    adjustedRefPath.clear();
    coefficients.clear();
    coefficients.resize(refPath.size() * kCoeffDim, 0.0);

    if (!mImpl->ready || costSceneFeatures.size() != kSceneFeatureDim ||
        refPath.empty()) {
        return false;
    }
    if (mImpl->enableWaypointAdjustment && adjustmentSceneFeatures.empty()) {
        std::cerr << "[DepthCostInference] adjustment scene feature is empty."
                  << std::endl;
        return false;
    }

    try {
        const size_t featureCount = costSceneFeatures.size();
        const Eigen::Vector3d bodyPosition = Twb.block<3, 1>(0, 3);
        const Eigen::Matrix3d horizonRotation = MakeHorizonRotation(Twb);

        auto buildWaypointInput = [&](
            const std::vector<std::vector<double>> &path,
            std::vector<float> &waypointInput) -> bool {
            waypointInput.resize(path.size() * kWaypointDim);
            for (size_t k = 0; k < path.size(); ++k) {
                if (path[k].size() < 3) {
                    std::cerr << "[DepthCostInference] waypoint " << k
                              << " has fewer than three position values."
                              << std::endl;
                    return false;
                }
                const Eigen::Vector3d world(path[k][0], path[k][1], path[k][2]);
                const Eigen::Vector3d waypointLocal =
                    horizonRotation.transpose() * (world - bodyPosition);
                waypointInput[k * kWaypointDim + 0] =
                    static_cast<float>(waypointLocal.x());
                waypointInput[k * kWaypointDim + 1] =
                    static_cast<float>(waypointLocal.y());
                waypointInput[k * kWaypointDim + 2] =
                    static_cast<float>(waypointLocal.z());
                waypointInput[k * kWaypointDim + 3] =
                    static_cast<float>(mImpl->collisionRq);
            }
            return true;
        };

        mImpl->repeatedFeatures.resize(refPath.size() * featureCount);
        for (size_t k = 0; k < refPath.size(); ++k) {
            std::copy(costSceneFeatures.begin(), costSceneFeatures.end(),
                      mImpl->repeatedFeatures.begin() + k * featureCount);
        }
        if (mImpl->enableWaypointAdjustment) {
            if (adjustmentSceneFeatures.size() != featureCount) {
                std::cerr << "[DepthCostInference] cost and adjustment feature "
                             "dimensions differ."
                          << std::endl;
                return false;
            }
            mImpl->repeatedAdjustmentFeatures.resize(
                refPath.size() * featureCount);
            for (size_t k = 0; k < refPath.size(); ++k) {
                std::copy(
                    adjustmentSceneFeatures.begin(),
                    adjustmentSceneFeatures.end(),
                    mImpl->repeatedAdjustmentFeatures.begin() +
                        k * featureCount);
            }
        }

        std::array<int64_t, 2> featureShape = {
            static_cast<int64_t>(refPath.size()),
            static_cast<int64_t>(featureCount)};
        std::array<int64_t, 2> waypointShape = {
            static_cast<int64_t>(refPath.size()),
            static_cast<int64_t>(kWaypointDim)};
        const char *mlpInputNames[] = {"scene_feature", "waypoint"};
        adjustedRefPath = refPath;

        if (mImpl->enableWaypointAdjustment) {
            try {
                if (!buildWaypointInput(refPath, mImpl->waypointInput)) {
                    return false;
                }

                Ort::Value adjustmentFeatureTensor =
                    Ort::Value::CreateTensor<float>(
                        mImpl->memoryInfo,
                        mImpl->repeatedAdjustmentFeatures.data(),
                        mImpl->repeatedAdjustmentFeatures.size(),
                        featureShape.data(), featureShape.size());
                Ort::Value adjustmentWaypointTensor =
                    Ort::Value::CreateTensor<float>(
                        mImpl->memoryInfo, mImpl->waypointInput.data(),
                        mImpl->waypointInput.size(), waypointShape.data(),
                        waypointShape.size());
                Ort::Value adjustmentInputs[] = {
                    std::move(adjustmentFeatureTensor),
                    std::move(adjustmentWaypointTensor)};
                const char *adjustmentOutputNames[] = {"waypoint_delta"};
                const size_t expectedAdjustmentCount =
                    refPath.size() * kAdjustmentDim;
                mImpl->adjustmentOutput.resize(expectedAdjustmentCount);
                std::array<int64_t, 2> adjustmentShape = {
                    static_cast<int64_t>(refPath.size()),
                    static_cast<int64_t>(kAdjustmentDim)};
                Ort::Value adjustmentOutputTensor =
                    Ort::Value::CreateTensor<float>(
                        mImpl->memoryInfo, mImpl->adjustmentOutput.data(),
                        mImpl->adjustmentOutput.size(), adjustmentShape.data(),
                        adjustmentShape.size());
                mImpl->adjustmentMlpSession->Run(
                    Ort::RunOptions{nullptr}, mlpInputNames, adjustmentInputs, 2,
                    adjustmentOutputNames, &adjustmentOutputTensor, 1);
            } catch (const Ort::Exception &e) {
                std::cerr << "[DepthCostInference] ONNX Runtime waypoint "
                             "adjustment MLP failed: "
                          << e.what() << std::endl;
                return false;
            }

            for (size_t k = 0; k < adjustedRefPath.size(); ++k) {
                const Eigen::Vector3d deltaHorizon(
                    mImpl->adjustmentOutput[k * kAdjustmentDim + 0],
                    mImpl->adjustmentOutput[k * kAdjustmentDim + 1],
                    mImpl->adjustmentOutput[k * kAdjustmentDim + 2]);
                if (!deltaHorizon.allFinite()) {
                    std::cerr << "[DepthCostInference] non-finite waypoint "
                                 "adjustment at index "
                              << k << std::endl;
                    return false;
                }
                const Eigen::Vector3d deltaWorld =
                    horizonRotation * deltaHorizon;
                adjustedRefPath[k][0] += deltaWorld.x();
                adjustedRefPath[k][1] += deltaWorld.y();
                adjustedRefPath[k][2] += deltaWorld.z();
            }
        }

        if (!buildWaypointInput(adjustedRefPath, mImpl->waypointInput)) {
            return false;
        }
        Ort::Value fieldFeatureTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, mImpl->repeatedFeatures.data(),
            mImpl->repeatedFeatures.size(), featureShape.data(),
            featureShape.size());
        Ort::Value fieldWaypointTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, mImpl->waypointInput.data(),
            mImpl->waypointInput.size(), waypointShape.data(),
            waypointShape.size());
        Ort::Value mlpInputs[] = {std::move(fieldFeatureTensor),
                                  std::move(fieldWaypointTensor)};
        const char *mlpOutputNames[] = {"cost_factors"};
        mImpl->factorOutput.resize(coefficients.size());
        std::array<int64_t, 2> factorShape = {
            static_cast<int64_t>(refPath.size()),
            static_cast<int64_t>(kCoeffDim)};
        Ort::Value factorOutputTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, mImpl->factorOutput.data(),
            mImpl->factorOutput.size(), factorShape.data(),
            factorShape.size());
        try {
            mImpl->mlpSession->Run(
                Ort::RunOptions{nullptr}, mlpInputNames, mlpInputs, 2,
                mlpOutputNames, &factorOutputTensor, 1);
        } catch (const Ort::Exception &e) {
            std::cerr << "[DepthCostInference] ONNX Runtime collision-cost MLP "
                         "failed; expected output cost_factors shape ["
                      << refPath.size() << ", " << kCoeffDim
                      << "]. Error: " << e.what() << std::endl;
            return false;
        }
        for (size_t k = 0; k < refPath.size(); ++k) {
            std::vector<double> localFactors(kCoeffDim);
            for (size_t i = 0; i < kCoeffDim; ++i) {
                localFactors[i] = static_cast<double>(
                    mImpl->factorOutput[k * kCoeffDim + i]);
            }
            std::vector<double> worldCoefficients;
            if (!TransformCostFactorsToWorld(
                    localFactors, Twb, worldCoefficients)) {
                std::cerr << "[DepthCostInference] failed to transform "
                             "collision-cost factors for waypoint "
                          << k << std::endl;
                return false;
            }
            std::copy(worldCoefficients.begin(), worldCoefficients.end(),
                      coefficients.begin() + k * kCoeffDim);
        }
    } catch (const Ort::Exception &e) {
        std::cerr << "[DepthCostInference] ONNX Runtime collision-cost inference "
                     "failed: "
                  << e.what() << std::endl;
        return false;
    }
    return true;
}

bool DepthCostInference::Query(const cv::Mat &depthImage,
                               const Eigen::Matrix4d &Twb,
                               const std::vector<std::vector<double>> &refPath,
                               std::vector<std::vector<double>> &adjustedRefPath,
                               std::vector<double> &coefficients) {
    std::vector<float> costSceneFeatures;
    std::vector<float> adjustmentSceneFeatures;
    if (!ExtractSceneFeatures(depthImage, costSceneFeatures,
                              adjustmentSceneFeatures)) {
        return false;
    }
    return QueryWithFeature(costSceneFeatures, adjustmentSceneFeatures, Twb,
                            refPath, adjustedRefPath, coefficients);
}
