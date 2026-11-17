#include "DepthCostInference.h"
#include "HorizonFrame.h"
#include "KeyframeManager.h"

#include <Eigen/Cholesky>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <numeric>

#include <onnxruntime_cxx_api.h>

namespace {
constexpr size_t kWaypointDim = 8;
constexpr size_t kStateCostDim = 6;
constexpr size_t kQFactorDim = 21;
constexpr size_t kLinearFactorDim = kStateCostDim;
constexpr size_t kCoeffDim = kQFactorDim + kLinearFactorDim + 1;
constexpr std::array<double, kStateCostDim> kQDiagonalRegularizer = {
    0.1, 0.1, 0.1, 1e-4, 1e-4, 1e-4};
constexpr size_t kTemporalContextDim = 7;
// Keyframe ages count backwards from the newest keyframe insertion (age 0).
// The encoder receives these four historical keyframes in chronological order,
// followed by the current camera frame as its fifth/query frame.  Age 0 from
// the old five-keyframe policy is deliberately excluded.
constexpr std::array<size_t, 4> kEncoderKeyframeAges = {2, 4, 6, 9};
constexpr size_t kTemporalKeyframeCount = kEncoderKeyframeAges.size();
constexpr size_t kTemporalWindowSize = kTemporalKeyframeCount + 1;
constexpr size_t kKeyframeQueueSize = kEncoderKeyframeAges.back() + 1;
constexpr size_t kQueryFrameCount = 1;
constexpr double kMaxSpeedInputScaleMultiplier = 6.0;
constexpr int kRawDepthWidth = 64;
constexpr int kRawDepthHeight = 48;
constexpr size_t kRawDepthCount = kRawDepthWidth * kRawDepthHeight;
} // namespace

struct DepthCostInference::Impl {
    double fovXHalfTan = 1.0;
    double speedScale = 12.0;
    double maxSpeed = 2.0;
    double collisionRq = 1.0;
    std::size_t sceneFeatureDim = 0;
    // Read the token contract from the split ONNX graphs. Older bundles use
    // 48 image tokens; new bundles use 80 tokens for every padded frame.
    std::size_t historyTokensPerFrame = 48;
    std::size_t currentTokensPerFrame = 48;
    bool ready = false;
    bool sharedSceneKV = false;

    Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "depth_cost_inference"};
    Ort::SessionOptions sessionOptions;
    Ort::MemoryInfo memoryInfo =
        Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    std::unique_ptr<Ort::Session> encoderSession;
    std::unique_ptr<Ort::Session> currentEncoderSession;
    std::unique_ptr<Ort::Session> mlpSession;
    // The encoder and waypoint-query sessions own disjoint buffers and may
    // run concurrently.  This keeps a new depth keyframe from blocking the
    // real-time control query.
    std::mutex encoderMutex;
    std::mutex queryMutex;
    KeyframeManager keyframes{kKeyframeQueueSize};

    // These buffers retain their capacity between frames. Encoder buffers and
    // temporal-window updates are serialized by encoderMutex; waypoint-query
    // buffers are serialized independently by queryMutex.
    std::vector<float> rawDepth;
    std::vector<float> rawDepthSequence;
    std::vector<float> temporalContext;
    std::vector<float> encoderSceneKeys;
    std::vector<float> encoderSceneValues;
    std::vector<float> currentSceneKeys;
    std::vector<float> currentSceneValues;
    std::size_t historyCacheLayers = 0;
    std::size_t historyCacheTokens = 0;
    std::vector<float> repeatedSceneKeys;
    std::vector<float> repeatedSceneValues;
    std::vector<float> waypointInput;
    std::vector<float> factorOutput;

};

DepthCostInference::DepthCostInference() : mImpl(new Impl()) {
}

DepthCostInference::~DepthCostInference() {
    delete mImpl;
}


bool DepthCostInference::Initialize(const std::string &encoderPath,
                                    const std::string &mlpPath,
                                    const Eigen::Matrix4d &Tbc,
                                    double fovXHalfTan,
                                    double fovYHalfTan,
                                    double fovMaxDepth,
                                    double keyframeOverlapThreshold,
                                    double speedMtp,
                                    double maxSpeed,
                                    double collisionRq,
                                    int featureDim,
                                    int intraOpThreads,
                                    const std::string &currentEncoderPath) {
    mImpl->ready = false;
    mImpl->sharedSceneKV = false;
    mImpl->fovXHalfTan = fovXHalfTan;
    mImpl->speedScale = speedMtp * kMaxSpeedInputScaleMultiplier;
    mImpl->maxSpeed = maxSpeed;
    mImpl->collisionRq = collisionRq;
    mImpl->sceneFeatureDim = 0;
    mImpl->historyTokensPerFrame = 48;
    mImpl->currentTokensPerFrame = 48;
    mImpl->encoderSession.reset();
    mImpl->currentEncoderSession.reset();
    mImpl->keyframes.Reset();
    mImpl->encoderSceneKeys.clear();
    mImpl->encoderSceneValues.clear();
    mImpl->currentSceneKeys.clear();
    mImpl->currentSceneValues.clear();
    mImpl->historyCacheLayers = 0;
    mImpl->historyCacheTokens = 0;

    if (!Tbc.allFinite() || fovYHalfTan <= 0.0 || fovMaxDepth <= 0.0 ||
        keyframeOverlapThreshold < 0.0 || featureDim <= 0) {
        std::cerr << "[DepthCostInference] invalid FOV/keyframe/feature "
                     "parameters."
                  << std::endl;
        return false;
    }
    mImpl->sceneFeatureDim = static_cast<std::size_t>(featureDim);
    mImpl->keyframes.Configure(Tbc, fovXHalfTan, fovYHalfTan, fovMaxDepth,
                              keyframeOverlapThreshold);

    if (!std::isfinite(mImpl->speedScale) || mImpl->speedScale <= 0.0 ||
        mImpl->collisionRq < 0.0) {
        std::cerr << "[DepthCostInference] speedMtp must be positive and "
                     "collisionRq must be non-negative."
                  << std::endl;
        return false;
    }

    if (encoderPath.empty() || mlpPath.empty()) {
        std::cerr << "[DepthCostInference] ONNX model path is empty." << std::endl;
        return false;
    }
    if (!std::ifstream(encoderPath).good()) {
        std::cerr << "[DepthCostInference] cost encoder ONNX not found: "
                  << encoderPath
                  << std::endl;
        return false;
    }
    if (!currentEncoderPath.empty() &&
        !std::ifstream(currentEncoderPath).good()) {
        std::cerr << "[DepthCostInference] current-frame encoder ONNX not found: "
                  << currentEncoderPath << std::endl;
        return false;
    }
    if (!std::ifstream(mlpPath).good()) {
        std::cerr << "[DepthCostInference] MLP ONNX not found: " << mlpPath
                  << std::endl;
        return false;
    }
    try {
        mImpl->sessionOptions.SetIntraOpNumThreads(
            std::max(1, intraOpThreads));
        mImpl->sessionOptions.SetInterOpNumThreads(1);
        mImpl->sessionOptions.SetExecutionMode(ExecutionMode::ORT_SEQUENTIAL);
        mImpl->sessionOptions.SetGraphOptimizationLevel(
            GraphOptimizationLevel::ORT_ENABLE_ALL);
        mImpl->encoderSession.reset(new Ort::Session(
            mImpl->env, encoderPath.c_str(), mImpl->sessionOptions));
        const auto depthShape = mImpl->encoderSession->GetInputTypeInfo(0)
                                    .GetTensorTypeAndShapeInfo().GetShape();
        if (depthShape.size() != 5 || depthShape[2] != 1 ||
            depthShape[3] != kRawDepthHeight || depthShape[4] != kRawDepthWidth) {
            std::cerr << "[DepthCostInference] encoder must accept raw depth "
                         "[batch, frames, 1, 48, 64]." << std::endl;
            mImpl->encoderSession.reset();
            return false;
        }
        mImpl->mlpSession.reset(
            new Ort::Session(mImpl->env, mlpPath.c_str(), mImpl->sessionOptions));
        if (!currentEncoderPath.empty()) {
            mImpl->currentEncoderSession.reset(new Ort::Session(
                mImpl->env, currentEncoderPath.c_str(), mImpl->sessionOptions));
            if (mImpl->encoderSession->GetOutputCount() != 2 ||
                mImpl->currentEncoderSession->GetInputCount() != 4 ||
                mImpl->currentEncoderSession->GetOutputCount() != 2) {
                std::cerr << "[DepthCostInference] split encoder must expose "
                             "history(raw_depth, frame_context)->(history_keys, "
                             "history_values) and current(raw_depth, "
                             "frame_context, history_keys, history_values)->"
                             "(scene_keys, scene_values)."
                          << std::endl;
                mImpl->encoderSession.reset();
                mImpl->currentEncoderSession.reset();
                return false;
            }
            const auto currentDepthShape =
                mImpl->currentEncoderSession->GetInputTypeInfo(0)
                    .GetTensorTypeAndShapeInfo().GetShape();
            if (currentDepthShape.size() != 5 || currentDepthShape[2] != 1 ||
                currentDepthShape[3] != kRawDepthHeight ||
                currentDepthShape[4] != kRawDepthWidth ||
                (currentDepthShape[1] >= 0 && currentDepthShape[1] != 1)) {
                std::cerr << "[DepthCostInference] current encoder must accept "
                             "raw depth [batch, 1, 1, 48, 64]."
                          << std::endl;
                mImpl->encoderSession.reset();
                mImpl->currentEncoderSession.reset();
                return false;
            }
            const auto historyShape =
                mImpl->encoderSession->GetOutputTypeInfo(0)
                    .GetTensorTypeAndShapeInfo().GetShape();
            const auto currentHistoryShape =
                mImpl->currentEncoderSession->GetInputTypeInfo(2)
                    .GetTensorTypeAndShapeInfo().GetShape();
            const auto currentOutputShape =
                mImpl->currentEncoderSession->GetOutputTypeInfo(0)
                    .GetTensorTypeAndShapeInfo().GetShape();
            const auto queryKeyShape = mImpl->mlpSession->GetInputTypeInfo(0)
                .GetTensorTypeAndShapeInfo().GetShape();
            // Encoder output token axes may be symbolic. The receiving input
            // contracts carry the fixed counts, then runtime output checks
            // enforce those counts after each inference.
            if (currentHistoryShape.size() != 4 || queryKeyShape.size() != 3 ||
                (currentHistoryShape[2] != 192 && currentHistoryShape[2] != 320) ||
                (queryKeyShape[1] != 48 && queryKeyShape[1] != 80)) {
                std::cerr << "[DepthCostInference] unsupported split encoder "
                             "token grid; expected 48 or 80 tokens per frame."
                          << std::endl;
                return false;
            }
            mImpl->historyTokensPerFrame =
                static_cast<std::size_t>(currentHistoryShape[2]) / kTemporalKeyframeCount;
            mImpl->currentTokensPerFrame =
                static_cast<std::size_t>(queryKeyShape[1]);
            if (historyShape.size() != 4 ||
                (historyShape[2] >= 0 && historyShape[2] !=
                    static_cast<int64_t>(kTemporalKeyframeCount * mImpl->historyTokensPerFrame)) ||
                historyShape[3] !=
                    static_cast<int64_t>(mImpl->sceneFeatureDim) ||
                currentHistoryShape.size() != 4 ||
                (currentHistoryShape[2] >= 0 && currentHistoryShape[2] !=
                    static_cast<int64_t>(kTemporalKeyframeCount * mImpl->historyTokensPerFrame)) ||
                currentHistoryShape[3] !=
                    static_cast<int64_t>(mImpl->sceneFeatureDim) ||
                currentOutputShape.size() != 3 ||
                (currentOutputShape[1] >= 0 && currentOutputShape[1] !=
                    static_cast<int64_t>(mImpl->currentTokensPerFrame)) ||
                currentOutputShape[2] !=
                    static_cast<int64_t>(mImpl->sceneFeatureDim)) {
                std::cerr << "[DepthCostInference] invalid split encoder KV "
                             "tensor contract for configured feature_dim="
                          << mImpl->sceneFeatureDim << "."
                          << std::endl;
                mImpl->encoderSession.reset();
                mImpl->currentEncoderSession.reset();
                return false;
            }
            if (depthShape[1] >= 0 &&
                depthShape[1] != static_cast<int64_t>(kTemporalKeyframeCount)) {
                std::cerr << "[DepthCostInference] history encoder must accept "
                          << kTemporalKeyframeCount << " frames." << std::endl;
                mImpl->encoderSession.reset();
                mImpl->currentEncoderSession.reset();
                return false;
            }
        }
        auto validateWaypointModel = [&](const Ort::Session &session,
                                         const char *modelName) -> bool {
            if (session.GetInputCount() != 3 || session.GetOutputCount() != 1) {
                std::cerr << "[DepthCostInference] " << modelName
                          << " requires a cost-only graph with three inputs and one output."
                          << std::endl;
                return false;
            }
            Ort::AllocatorWithDefaultOptions contractAllocator;
            const char *names[] = {"scene_keys", "scene_values", "waypoint"};
            for (size_t i = 0; i < 3; ++i) {
                if (std::string(session.GetInputNameAllocated(i, contractAllocator).get()) != names[i])
                    return false;
            }
            if (std::string(session.GetOutputNameAllocated(0, contractAllocator).get()) != "cost_factors")
                return false;
            const auto keyShape =
                session.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
            const auto valueShape =
                session.GetInputTypeInfo(1).GetTensorTypeAndShapeInfo().GetShape();
            Ort::AllocatorWithDefaultOptions metadataAllocator;
            const auto layout = session.GetModelMetadata().LookupCustomMetadataMapAllocated(
                "depth2cost.query_layout", metadataAllocator);
            mImpl->sharedSceneKV = layout && std::string(layout.get()) == "shared_scene_kv_v1";
            if (keyShape.size() != 3 || valueShape.size() != 3 ||
                (mImpl->sharedSceneKV && (keyShape[0] != 1 || valueShape[0] != 1)) ||
                (mImpl->currentEncoderSession &&
                 ((keyShape[1] >= 0 && keyShape[1] != static_cast<int64_t>(mImpl->currentTokensPerFrame)) ||
                  (valueShape[1] >= 0 && valueShape[1] != static_cast<int64_t>(mImpl->currentTokensPerFrame)))) ||
                keyShape[2] != static_cast<int64_t>(mImpl->sceneFeatureDim) ||
                valueShape[2] != static_cast<int64_t>(mImpl->sceneFeatureDim)) {
                std::cerr << "[DepthCostInference] " << modelName
                          << " expects " << mImpl->sceneFeatureDim
                          << "-dimensional scene K/V tokens." << std::endl;
                return false;
            }
            const auto waypointShape =
                session.GetInputTypeInfo(2).GetTensorTypeAndShapeInfo().GetShape();
            if (waypointShape.size() != 2 ||
                (waypointShape[1] >= 0 &&
                 waypointShape[1] != static_cast<int64_t>(kWaypointDim))) {
                std::cerr << "[DepthCostInference] " << modelName
                          << " expects a waypoint tensor with final dimension "
                          << kWaypointDim << "." << std::endl;
                return false;
            }
            const auto factorType = session.GetOutputTypeInfo(0);
            const auto factorInfo = factorType.GetTensorTypeAndShapeInfo();
            const auto factorShape = factorInfo.GetShape();
            if (factorShape.size() != 2 || factorShape[1] != static_cast<int64_t>(kCoeffDim) ||
                factorInfo.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
                std::cerr << "[DepthCostInference] expected FP32 cost_factors [batch,28]." << std::endl;
                return false;
            }
            return true;
        };
        if (!validateWaypointModel(*mImpl->mlpSession, "cost query ONNX")) {
            mImpl->encoderSession.reset();
            mImpl->currentEncoderSession.reset();
            mImpl->mlpSession.reset();
            return false;
        }
        mImpl->rawDepth.resize(kRawDepthCount);
        mImpl->rawDepthSequence.resize(
            kTemporalWindowSize * kRawDepthCount);
        mImpl->ready = true;
    } catch (const std::exception &e) {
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
    return HorizonFrame::MakeRotation(Twb);
}

bool DepthCostInference::TransformCostFactorsToWorld(
    const std::vector<double> &localFactors,
    const Eigen::Matrix4d &Twb,
    std::vector<double> &worldCoefficients, double maxSpeed) {
    if (!Twb.allFinite()) return false;
    return TransformCostFactorsToFrame(localFactors, MakeHorizonRotation(Twb), worldCoefficients, maxSpeed);
}

bool DepthCostInference::TransformCostFactorsToFrame(
    const std::vector<double> &localFactors, const Eigen::Matrix3d &localToOutput,
    std::vector<double> &worldCoefficients, double maxSpeed) {
    if (localFactors.size() != kCoeffDim || !localToOutput.allFinite()) {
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
    Eigen::Matrix<double, kStateCostDim, kStateCostDim> localQ =
        q.transpose() * q;
    for (std::size_t axis = 0; axis < kStateCostDim; ++axis) {
        localQ(axis, axis) += kQDiagonalRegularizer[axis];
    }
    Eigen::Matrix<double, kStateCostDim, 1> localG;
    for (std::size_t axis = 0; axis < kStateCostDim; ++axis) {
        localG(axis) = localFactors[kQFactorDim + axis];
    }
    const Eigen::LDLT<
        Eigen::Matrix<double, kStateCostDim, kStateCostDim>> decomposition(
        localQ);
    if (decomposition.info() != Eigen::Success) {
        return false;
    }
    const Eigen::Matrix<double, kStateCostDim, 1> qInverseG =
        decomposition.solve(localG);
    if (decomposition.info() != Eigen::Success || !qInverseG.allFinite()) {
        return false;
    }

    Eigen::Matrix<double, kStateCostDim, kStateCostDim> worldToLocal =
        Eigen::Matrix<double, kStateCostDim, kStateCostDim>::Identity();
    worldToLocal.block<3, 3>(0, 0) = localToOutput.transpose();
    worldToLocal.block<3, 3>(3, 3) = localToOutput.transpose();

    const Eigen::Matrix<double, kStateCostDim, kStateCostDim> worldQ =
        worldToLocal.transpose() * localQ * worldToLocal;
    const Eigen::Matrix<double, kStateCostDim, 1> worldG =
        worldToLocal.transpose() * localG;
    if (!worldQ.allFinite() || !worldG.allFinite()) {
        return false;
    }

    worldCoefficients.assign(kCoeffDim, 0.0);
    std::size_t coefficientIndex = 0;
    for (std::size_t row = 0; row < kStateCostDim; ++row) {
        for (std::size_t col = row; col < kStateCostDim; ++col) {
            worldCoefficients[coefficientIndex++] = worldQ(row, col);
        }
    }
    for (std::size_t axis = 0; axis < kStateCostDim; ++axis) {
        worldCoefficients[kQFactorDim + axis] = worldG(axis);
    }
    const double b = localFactors[kQFactorDim + kLinearFactorDim];
    worldCoefficients.back() = 0.25 * localG.dot(qInverseG) + b * b;
    // Scale the reconstructed polynomial, including its regularizer and B.
    // Scaling raw q,g,b factors would not yield maxSpeed * cost.
    for (double &coefficient : worldCoefficients) {
        coefficient *= maxSpeed * maxSpeed;
    }
    return true;
}

void DepthCostInference::ResetTemporalState() {
    std::lock_guard<std::mutex> lock(mImpl->encoderMutex);
    mImpl->keyframes.Reset();
    mImpl->encoderSceneKeys.clear();
    mImpl->encoderSceneValues.clear();
    mImpl->currentSceneKeys.clear();
    mImpl->currentSceneValues.clear();
    mImpl->historyCacheLayers = 0;
    mImpl->historyCacheTokens = 0;
}

bool DepthCostInference::HasFullTemporalWindow() const {
    std::lock_guard<std::mutex> lock(mImpl->encoderMutex);
    return mImpl->keyframes.IsFull();
}

bool DepthCostInference::ExtractTemporalFeatures(
    const cv::Mat &depthImage, const Eigen::Matrix4d &Twb,
    std::vector<float> &sceneKeys, std::vector<float> &sceneValues,
    Eigen::Matrix4d &sceneTwb, Eigen::Matrix4d *referenceTwb) {
    std::lock_guard<std::mutex> lock(mImpl->encoderMutex);
    sceneKeys.clear();
    sceneValues.clear();
    if (!mImpl->ready || depthImage.empty() || !Twb.allFinite()) {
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

    const bool addedKeyframe = mImpl->keyframes.AddFrame(mImpl->rawDepth, Twb);
    if (!mImpl->keyframes.IsFull()) {
        std::cerr << "[DepthCostInference] Warming up; encoding disabled: size="
                  << mImpl->keyframes.Size() << std::endl;
        return false;
    }

    const bool splitCacheableEncoder =
        static_cast<bool>(mImpl->currentEncoderSession);
    // New split models use the newest queued keyframe as the coordinate origin.
    // Its image is deliberately absent from both encoder inputs. Legacy models
    // keep their original current-frame origin for checkpoint compatibility.
    const Eigen::Matrix4d &encoderReferenceTwb = splitCacheableEncoder
        ? mImpl->keyframes.FrameAtAge(0).Twb
        : Twb;
    const Eigen::Vector3d encoderReferencePosition =
        encoderReferenceTwb.block<3, 1>(0, 3);
    const Eigen::Matrix3d encoderReferenceHorizon =
        MakeHorizonRotation(encoderReferenceTwb);

    auto writeContext = [&](std::size_t index,
                            const Eigen::Matrix4d &frameTwb) {
        const Eigen::Matrix3d rotation = frameTwb.block<3, 3>(0, 0);
        const Eigen::Vector3d relativePosition =
            encoderReferenceHorizon.transpose() *
            (frameTwb.block<3, 1>(0, 3) - encoderReferencePosition);
        const Eigen::Vector3d bodyZ = rotation.col(2);
        const size_t contextOffset = index * kTemporalContextDim;
        mImpl->temporalContext[contextOffset + 0] =
            static_cast<float>(bodyZ.x());
        mImpl->temporalContext[contextOffset + 1] =
            static_cast<float>(bodyZ.y());
        mImpl->temporalContext[contextOffset + 2] =
            static_cast<float>(bodyZ.z());
        mImpl->temporalContext[contextOffset + 3] =
            static_cast<float>(relativePosition.x());
        mImpl->temporalContext[contextOffset + 4] =
            static_cast<float>(relativePosition.y());
        mImpl->temporalContext[contextOffset + 5] =
            static_cast<float>(relativePosition.z());
        mImpl->temporalContext[contextOffset + 6] = static_cast<float>(
            std::atan2(rotation(1, 0), rotation(0, 0)));
    };

    auto runLegacyEncoder = [&](Ort::Session *session, std::size_t frameCount,
                                std::vector<float> &sceneKeys,
                                std::vector<float> &sceneValues) -> bool {
        const std::array<int64_t, 5> depthShape = {
            1, static_cast<int64_t>(frameCount), 1, kRawDepthHeight,
            kRawDepthWidth};
        const std::array<int64_t, 3> contextShape = {
            1, static_cast<int64_t>(frameCount),
            static_cast<int64_t>(kTemporalContextDim)};
        Ort::Value depthTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, mImpl->rawDepthSequence.data(),
            mImpl->rawDepthSequence.size(), depthShape.data(), depthShape.size());
        Ort::Value contextTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, mImpl->temporalContext.data(),
            mImpl->temporalContext.size(), contextShape.data(),
            contextShape.size());
        try {
            const char *inputNames[] = {"raw_depth", "frame_context"};
            const char *outputNames[] = {"scene_keys", "scene_values"};
            Ort::Value inputs[] = {std::move(depthTensor),
                                   std::move(contextTensor)};
            std::vector<Ort::Value> outputs = session->Run(
                Ort::RunOptions{nullptr}, inputNames, inputs, 2, outputNames, 2);
            if (outputs.size() != 2) {
                std::cerr << "[DepthCostInference] ViT KV encoder returned "
                             "an unexpected number of outputs."
                          << std::endl;
                return false;
            }
            auto copySceneTensor = [&](Ort::Value &output,
                                       std::vector<float> &destination) -> bool {
                const auto info = output.GetTensorTypeAndShapeInfo();
                const auto shape = info.GetShape();
                if (shape.size() != 3 || shape[0] != 1 ||
                    shape[1] <= 0 ||
                    shape[1] % static_cast<int64_t>(frameCount) != 0 ||
                    shape[2] !=
                        static_cast<int64_t>(mImpl->sceneFeatureDim)) {
                    return false;
                }
                const std::size_t elementCount = info.GetElementCount();
                const float *data = output.GetTensorData<float>();
                const std::size_t tokensPerFrame =
                    static_cast<std::size_t>(shape[1]) / frameCount;
                const std::size_t keptTokenCount =
                    kQueryFrameCount * tokensPerFrame;
                if (static_cast<std::size_t>(shape[1]) < keptTokenCount ||
                    elementCount != static_cast<std::size_t>(shape[1]) *
                                        mImpl->sceneFeatureDim) {
                    return false;
                }
                const std::size_t firstQueryElement =
                    (static_cast<std::size_t>(shape[1]) - keptTokenCount) *
                    mImpl->sceneFeatureDim;
                destination.assign(data + firstQueryElement,
                                  data + elementCount);
                return std::all_of(destination.begin(), destination.end(),
                                   [](float value) {
                                       return std::isfinite(value);
                                   });
            };
            if (!copySceneTensor(outputs[0], sceneKeys) ||
                !copySceneTensor(outputs[1], sceneValues) ||
                sceneKeys.size() != sceneValues.size()) {
                std::cerr << "[DepthCostInference] ViT KV encoder returned "
                             "invalid scene key/value tensors."
                          << std::endl;
                return false;
            }
        } catch (const Ort::Exception &e) {
            std::cerr << "[DepthCostInference] ViT KV encoder ONNX failed: "
                      << e.what() << std::endl;
            return false;
        }
        return true;
    };

    auto runHistoryEncoder = [&]() -> bool {
        const std::array<int64_t, 5> depthShape = {
            1, static_cast<int64_t>(kTemporalKeyframeCount), 1,
            kRawDepthHeight, kRawDepthWidth};
        const std::array<int64_t, 3> contextShape = {
            1, static_cast<int64_t>(kTemporalKeyframeCount),
            static_cast<int64_t>(kTemporalContextDim)};
        Ort::Value depthTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, mImpl->rawDepthSequence.data(),
            mImpl->rawDepthSequence.size(), depthShape.data(), depthShape.size());
        Ort::Value contextTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, mImpl->temporalContext.data(),
            mImpl->temporalContext.size(), contextShape.data(),
            contextShape.size());
        try {
            const char *inputNames[] = {"raw_depth", "frame_context"};
            const char *outputNames[] = {"history_keys", "history_values"};
            Ort::Value inputs[] = {std::move(depthTensor),
                                   std::move(contextTensor)};
            std::vector<Ort::Value> outputs = mImpl->encoderSession->Run(
                Ort::RunOptions{nullptr}, inputNames, inputs, 2, outputNames, 2);
            if (outputs.size() != 2) {
                return false;
            }
            auto copyHistoryTensor = [&](Ort::Value &output,
                                         std::vector<float> &destination) {
                const auto info = output.GetTensorTypeAndShapeInfo();
                const auto shape = info.GetShape();
                const std::size_t expectedTokens =
                    kTemporalKeyframeCount * mImpl->historyTokensPerFrame;
                if (shape.size() != 4 || shape[0] != 1 || shape[1] <= 0 ||
                    shape[2] != static_cast<int64_t>(expectedTokens) ||
                    shape[3] !=
                        static_cast<int64_t>(mImpl->sceneFeatureDim)) {
                    return false;
                }
                const std::size_t layerCount =
                    static_cast<std::size_t>(shape[1]);
                const std::size_t elementCount = info.GetElementCount();
                if (elementCount != layerCount * expectedTokens *
                                        mImpl->sceneFeatureDim) {
                    return false;
                }
                const float *data = output.GetTensorData<float>();
                destination.assign(data, data + elementCount);
                mImpl->historyCacheLayers = layerCount;
                mImpl->historyCacheTokens = expectedTokens;
                return std::all_of(destination.begin(), destination.end(),
                                   [](float value) {
                                       return std::isfinite(value);
                                   });
            };
            if (!copyHistoryTensor(outputs[0], mImpl->encoderSceneKeys) ||
                !copyHistoryTensor(outputs[1], mImpl->encoderSceneValues) ||
                mImpl->encoderSceneKeys.size() !=
                    mImpl->encoderSceneValues.size()) {
                std::cerr << "[DepthCostInference] history encoder returned "
                             "invalid per-layer KV caches."
                          << std::endl;
                return false;
            }
        } catch (const Ort::Exception &e) {
            std::cerr << "[DepthCostInference] history encoder ONNX failed: "
                      << e.what() << std::endl;
            return false;
        }
        return true;
    };

    auto runCurrentEncoder = [&]() -> bool {
        if (mImpl->historyCacheLayers == 0 ||
            mImpl->historyCacheTokens == 0 ||
            mImpl->encoderSceneKeys.size() !=
                mImpl->encoderSceneValues.size()) {
            return false;
        }
        const std::array<int64_t, 5> depthShape = {
            1, 1, 1, kRawDepthHeight, kRawDepthWidth};
        const std::array<int64_t, 3> contextShape = {
            1, 1, static_cast<int64_t>(kTemporalContextDim)};
        const std::array<int64_t, 4> historyShape = {
            1, static_cast<int64_t>(mImpl->historyCacheLayers),
            static_cast<int64_t>(mImpl->historyCacheTokens),
            static_cast<int64_t>(mImpl->sceneFeatureDim)};
        Ort::Value depthTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, mImpl->rawDepthSequence.data(),
            mImpl->rawDepthSequence.size(), depthShape.data(), depthShape.size());
        Ort::Value contextTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, mImpl->temporalContext.data(),
            mImpl->temporalContext.size(), contextShape.data(),
            contextShape.size());
        Ort::Value historyKeyTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, mImpl->encoderSceneKeys.data(),
            mImpl->encoderSceneKeys.size(), historyShape.data(),
            historyShape.size());
        Ort::Value historyValueTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, mImpl->encoderSceneValues.data(),
            mImpl->encoderSceneValues.size(), historyShape.data(),
            historyShape.size());
        try {
            const char *inputNames[] = {"raw_depth", "frame_context",
                                        "history_keys", "history_values"};
            const char *outputNames[] = {"scene_keys", "scene_values"};
            Ort::Value inputs[] = {
                std::move(depthTensor), std::move(contextTensor),
                std::move(historyKeyTensor), std::move(historyValueTensor)};
            std::vector<Ort::Value> outputs =
                mImpl->currentEncoderSession->Run(
                    Ort::RunOptions{nullptr}, inputNames, inputs, 4,
                    outputNames, 2);
            if (outputs.size() != 2) {
                return false;
            }
            auto copyCurrentTensor = [&](Ort::Value &output,
                                         std::vector<float> &destination) {
                const auto info = output.GetTensorTypeAndShapeInfo();
                const auto shape = info.GetShape();
                if (shape.size() != 3 || shape[0] != 1 ||
                    shape[1] != static_cast<int64_t>(mImpl->currentTokensPerFrame) ||
                    shape[2] !=
                        static_cast<int64_t>(mImpl->sceneFeatureDim)) {
                    return false;
                }
                const std::size_t elementCount = info.GetElementCount();
                const float *data = output.GetTensorData<float>();
                destination.assign(data, data + elementCount);
                return std::all_of(destination.begin(), destination.end(),
                                   [](float value) {
                                       return std::isfinite(value);
                                   });
            };
            if (!copyCurrentTensor(outputs[0], mImpl->currentSceneKeys) ||
                !copyCurrentTensor(outputs[1], mImpl->currentSceneValues) ||
                mImpl->currentSceneKeys.size() !=
                    mImpl->currentSceneValues.size()) {
                std::cerr << "[DepthCostInference] current encoder must return "
                             "the configured scene K/V token count."
                          << std::endl;
                return false;
            }
        } catch (const Ort::Exception &e) {
            std::cerr << "[DepthCostInference] current encoder ONNX failed: "
                      << e.what() << std::endl;
            return false;
        }
        return true;
    };

    auto packHistoricalFrames = [&]() {
        mImpl->rawDepthSequence.resize(
            kTemporalKeyframeCount * kRawDepthCount);
        mImpl->temporalContext.resize(
            kTemporalKeyframeCount * kTemporalContextDim);
        for (size_t i = 0; i < kTemporalKeyframeCount; ++i) {
            // Feed keyframe ages 9, 6, 4, 2 in chronological order. Age 0 is
            // the reference pose only and is never copied into rawDepthSequence.
            const size_t age =
                kEncoderKeyframeAges[kTemporalKeyframeCount - 1 - i];
            const auto &windowFrame = mImpl->keyframes.FrameAtAge(age);
            std::copy(windowFrame.rawDepth.begin(), windowFrame.rawDepth.end(),
                      mImpl->rawDepthSequence.begin() + i * kRawDepthCount);
            writeContext(i, windowFrame.Twb);
        }
    };

    if (splitCacheableEncoder) {
        if (addedKeyframe || mImpl->encoderSceneKeys.empty()) {
            packHistoricalFrames();
            if (!runHistoryEncoder()) {
                mImpl->encoderSceneKeys.clear();
                mImpl->encoderSceneValues.clear();
                mImpl->historyCacheLayers = 0;
                mImpl->historyCacheTokens = 0;
                return false;
            }
        }

        mImpl->rawDepthSequence = mImpl->rawDepth;
        mImpl->temporalContext.resize(kTemporalContextDim);
        writeContext(0, Twb);
        if (!runCurrentEncoder()) {
            return false;
        }
        // Historical KV are consumed inside the current encoder. Downstream
        // the waypoint cost head receives all tokens of the current frame.
        sceneKeys = mImpl->currentSceneKeys;
        sceneValues = mImpl->currentSceneValues;
    } else {
        mImpl->rawDepthSequence.resize(kTemporalWindowSize * kRawDepthCount);
        mImpl->temporalContext.resize(
            kTemporalWindowSize * kTemporalContextDim);
        packHistoricalFrames();
        // Legacy monolithic encoders were trained with current as frame 5 and
        // as their coordinate origin.
        mImpl->rawDepthSequence.resize(kTemporalWindowSize * kRawDepthCount);
        mImpl->temporalContext.resize(
            kTemporalWindowSize * kTemporalContextDim);
        std::copy(mImpl->rawDepth.begin(), mImpl->rawDepth.end(),
                  mImpl->rawDepthSequence.begin() +
                      kTemporalKeyframeCount * kRawDepthCount);
        writeContext(kTemporalKeyframeCount, Twb);
        if (!runLegacyEncoder(mImpl->encoderSession.get(), kTemporalWindowSize,
                              mImpl->encoderSceneKeys,
                              mImpl->encoderSceneValues)) {
            mImpl->encoderSceneKeys.clear();
            mImpl->encoderSceneValues.clear();
            return false;
        }
        sceneKeys = mImpl->encoderSceneKeys;
        sceneValues = mImpl->encoderSceneValues;
    }
    // The network query still uses its trained live-frame horizon. Publish the
    // matching encoder reference pose separately for MPC planning, while the
    // queue is locked, so newer keyframes cannot change an older KV snapshot.
    sceneTwb = Twb;
    if (referenceTwb != nullptr) *referenceTwb = encoderReferenceTwb;
    return true;
}

bool DepthCostInference::QueryWithFeature(
    const std::vector<float> &sceneKeys,
    const std::vector<float> &sceneValues,
    const Eigen::Matrix4d &Twb,
    const std::vector<std::vector<double>> &refPath,
    std::vector<double> &coefficients, bool outputCostInWorldFrame,
    std::vector<std::vector<double>> *referencePath,
    const Eigen::Matrix4d *outputHorizonTwb) {
    std::lock_guard<std::mutex> lock(mImpl->queryMutex);
    coefficients.clear();
    coefficients.resize(refPath.size() * kCoeffDim, 0.0);
    if (referencePath != nullptr) referencePath->clear();

    const size_t sceneFeatureCount = sceneKeys.size();
    if (!mImpl->ready || sceneFeatureCount == 0 ||
        sceneFeatureCount != mImpl->currentTokensPerFrame * mImpl->sceneFeatureDim ||
        sceneFeatureCount % mImpl->sceneFeatureDim != 0 ||
        sceneValues.size() != sceneFeatureCount || refPath.empty() || !Twb.allFinite() ||
        (outputHorizonTwb != nullptr && !outputHorizonTwb->allFinite())) {
        return false;
    }

    try {
        const Eigen::Vector3d bodyPosition = Twb.block<3, 1>(0, 3);
        const Eigen::Matrix3d horizonRotation = MakeHorizonRotation(Twb);
        Eigen::Matrix3d localToOutput = outputCostInWorldFrame
            ? horizonRotation : Eigen::Matrix3d::Identity();
        if (outputHorizonTwb != nullptr) {
            // Position errors use the reference waypoint as their centre, so
            // origins cancel. Rotate directly from live to reference horizon.
            localToOutput = MakeHorizonRotation(*outputHorizonTwb).transpose() * horizonRotation;
        }

        auto buildWaypointInput = [&](
            const std::vector<std::vector<double>> &path,
            std::vector<float> &waypointInput) -> bool {
            waypointInput.resize(path.size() * kWaypointDim);
            for (size_t k = 0; k < path.size(); ++k) {
                if (path[k].size() < 6) {
                    std::cerr << "[DepthCostInference] waypoint " << k
                              << " must contain position and velocity values."
                              << std::endl;
                    return false;
                }
                const Eigen::Vector3d world(path[k][0], path[k][1], path[k][2]);
                const Eigen::Vector3d waypointLocal =
                    horizonRotation.transpose() * (world - bodyPosition);
                const Eigen::Vector3d velocityWorld(path[k][3], path[k][4],
                                                     path[k][5]);
                const Eigen::Vector3d velocityLocal =
                    horizonRotation.transpose() * velocityWorld;
                waypointInput[k * kWaypointDim + 0] =
                    static_cast<float>(waypointLocal.x());
                waypointInput[k * kWaypointDim + 1] =
                    static_cast<float>(waypointLocal.y());
                waypointInput[k * kWaypointDim + 2] =
                    static_cast<float>(waypointLocal.z());
                waypointInput[k * kWaypointDim + 3] =
                    static_cast<float>(velocityLocal.x());
                waypointInput[k * kWaypointDim + 4] =
                    static_cast<float>(velocityLocal.y());
                waypointInput[k * kWaypointDim + 5] =
                    static_cast<float>(velocityLocal.z());
                waypointInput[k * kWaypointDim + 6] =
                    static_cast<float>(mImpl->collisionRq);
                waypointInput[k * kWaypointDim + 7] = static_cast<float>(
                    std::clamp(mImpl->maxSpeed / mImpl->speedScale, 0.0, 1.0));
            }
            return true;
        };

        if (!mImpl->sharedSceneKV) {
            mImpl->repeatedSceneKeys.resize(refPath.size() * sceneFeatureCount);
            mImpl->repeatedSceneValues.resize(refPath.size() * sceneFeatureCount);
            for (size_t k = 0; k < refPath.size(); ++k) {
                std::copy(sceneKeys.begin(), sceneKeys.end(),
                          mImpl->repeatedSceneKeys.begin() + k * sceneFeatureCount);
                std::copy(sceneValues.begin(), sceneValues.end(),
                          mImpl->repeatedSceneValues.begin() + k * sceneFeatureCount);
            }
        }

        std::array<int64_t, 3> sceneKvShape = {
            mImpl->sharedSceneKV ? 1 : static_cast<int64_t>(refPath.size()),
            static_cast<int64_t>(sceneFeatureCount / mImpl->sceneFeatureDim),
            static_cast<int64_t>(mImpl->sceneFeatureDim)};
        std::array<int64_t, 2> waypointShape = {
            static_cast<int64_t>(refPath.size()),
            static_cast<int64_t>(kWaypointDim)};
        const char *mlpInputNames[] = {"scene_keys", "scene_values", "waypoint"};
        if (!buildWaypointInput(refPath, mImpl->waypointInput)) {
            return false;
        }
        // ORT borrows these immutable snapshot buffers only until Run returns.
        float *keyData = mImpl->sharedSceneKV ? const_cast<float *>(sceneKeys.data()) : mImpl->repeatedSceneKeys.data();
        float *valueData = mImpl->sharedSceneKV ? const_cast<float *>(sceneValues.data()) : mImpl->repeatedSceneValues.data();
        const size_t kvElements = mImpl->sharedSceneKV ? sceneFeatureCount : mImpl->repeatedSceneKeys.size();
        Ort::Value fieldFeatureTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, keyData,
            kvElements, sceneKvShape.data(),
            sceneKvShape.size());
        Ort::Value fieldValueTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, valueData,
            kvElements, sceneKvShape.data(),
            sceneKvShape.size());
        Ort::Value fieldWaypointTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, mImpl->waypointInput.data(),
            mImpl->waypointInput.size(), waypointShape.data(),
            waypointShape.size());
        Ort::Value mlpInputs[] = {std::move(fieldFeatureTensor),
                                  std::move(fieldValueTensor),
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
        Ort::Value outputs[] = {std::move(factorOutputTensor)};
        try {
            mImpl->mlpSession->Run(
                Ort::RunOptions{nullptr}, mlpInputNames, mlpInputs, 3,
                mlpOutputNames, outputs, 1);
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
            std::vector<double> costCoefficients;
            if (!TransformCostFactorsToFrame(
                    localFactors, localToOutput, costCoefficients,
                    mImpl->maxSpeed)) {
                std::cerr << "[DepthCostInference] failed to transform "
                             "collision-cost factors for waypoint "
                          << k << std::endl;
                return false;
            }
            std::copy(costCoefficients.begin(), costCoefficients.end(),
                      coefficients.begin() + k * kCoeffDim);
        }
        if (referencePath != nullptr) *referencePath = refPath;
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
                               std::vector<double> &coefficients) {
    std::vector<float> sceneKeys;
    std::vector<float> sceneValues;
    Eigen::Matrix4d sceneTwb = Eigen::Matrix4d::Identity();
    if (!ExtractTemporalFeatures(depthImage, Twb, sceneKeys, sceneValues,
                                 sceneTwb)) {
        return false;
    }
    return QueryWithFeature(sceneKeys, sceneValues, sceneTwb, refPath,
                            coefficients);
}
