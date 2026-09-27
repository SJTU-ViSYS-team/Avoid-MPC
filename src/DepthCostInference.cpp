#include "DepthCostInference.h"
#include "HorizonFrame.h"
#include "DepthFov.h"

#include <Eigen/Cholesky>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <numeric>

#include <onnxruntime_cxx_api.h>

namespace {
constexpr size_t kWaypointDim = 7;
constexpr size_t kStateCostDim = 6;
constexpr size_t kQFactorDim = 21;
constexpr size_t kLinearFactorDim = kStateCostDim;
constexpr size_t kCoeffDim = kQFactorDim + kLinearFactorDim + 1;
constexpr std::array<double, kStateCostDim> kQDiagonalRegularizer = {
    0.1, 0.1, 0.1, 0.001, 0.1, 0.1};
constexpr size_t kAdjustmentDim = 3;
constexpr size_t kSceneFeatureDim = 256;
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
constexpr double kVelocityInputScaleMultiplier = 5.5;
constexpr int kRawDepthWidth = 64;
constexpr int kRawDepthHeight = 48;
constexpr size_t kRawDepthCount = kRawDepthWidth * kRawDepthHeight;
} // namespace

struct DepthCostInference::Impl {
    double fovXHalfTan = 1.0;
    double speedScale = 11.0;
    double collisionRq = 1.0;
    double keyframeOverlapThreshold = 0.85;
    bool ready = false;
    bool enableWaypointAdjustment = true;

    Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "depth_cost_inference"};
    Ort::SessionOptions sessionOptions;
    Ort::MemoryInfo memoryInfo =
        Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    std::unique_ptr<Ort::Session> encoderSession;
    std::unique_ptr<Ort::Session> mlpSession;
    std::unique_ptr<Ort::Session> adjustmentMlpSession;
    // The encoder and waypoint-query sessions own disjoint buffers and may
    // run concurrently.  This keeps a new depth keyframe from blocking the
    // real-time control query.
    std::mutex encoderMutex;
    std::mutex queryMutex;
    DepthFov depthFov;

    // These buffers retain their capacity between frames. Encoder buffers and
    // temporal-window updates are serialized by encoderMutex; waypoint-query
    // buffers are serialized independently by queryMutex.
    std::vector<float> rawDepth;
    std::vector<float> rawDepthSequence;
    std::vector<float> temporalContext;
    std::vector<float> encoderSceneKeys;
    std::vector<float> encoderSceneValues;
    std::vector<float> repeatedSceneKeys;
    std::vector<float> repeatedSceneValues;
    std::vector<float> waypointInput;
    std::vector<float> adjustmentOutput;
    std::vector<float> factorOutput;

    struct TemporalFrame {
        std::vector<float> rawDepth;
        Eigen::Matrix4d Twb = Eigen::Matrix4d::Identity();
    };
    std::deque<TemporalFrame> temporalFrames;
};

DepthCostInference::DepthCostInference() : mImpl(new Impl()) {
}

DepthCostInference::~DepthCostInference() {
    delete mImpl;
}


bool DepthCostInference::Initialize(const std::string &encoderPath,
                                    const std::string &mlpPath,
                                    const std::string &adjustmentMlpPath,
                                    const Eigen::Matrix4d &Tbc,
                                    double fovXHalfTan,
                                    double fovYHalfTan,
                                    double fovMaxDepth,
                                    double keyframeOverlapThreshold,
                                    double speedMtp,
                                    double collisionRq,
                                    bool enableWaypointAdjustment,
                                    int intraOpThreads) {
    mImpl->ready = false;
    mImpl->fovXHalfTan = fovXHalfTan;
    mImpl->speedScale = speedMtp * kVelocityInputScaleMultiplier;
    mImpl->collisionRq = collisionRq;
    mImpl->keyframeOverlapThreshold = keyframeOverlapThreshold;
    mImpl->enableWaypointAdjustment = enableWaypointAdjustment;
    mImpl->adjustmentMlpSession.reset();
    mImpl->encoderSession.reset();
    mImpl->temporalFrames.clear();
    mImpl->encoderSceneKeys.clear();
    mImpl->encoderSceneValues.clear();

    if (!Tbc.allFinite() || fovYHalfTan <= 0.0 || fovMaxDepth <= 0.0 ||
        keyframeOverlapThreshold < 0.0) {
        std::cerr << "[DepthCostInference] invalid FOV/keyframe parameters."
                  << std::endl;
        return false;
    }
    mImpl->depthFov.Configure(Tbc, fovXHalfTan, fovYHalfTan, fovMaxDepth);

    if (mImpl->speedScale <= 0.0 || mImpl->collisionRq < 0.0) {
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
    if (!std::ifstream(mlpPath).good()) {
        std::cerr << "[DepthCostInference] MLP ONNX not found: " << mlpPath
                  << std::endl;
        return false;
    }
    if (enableWaypointAdjustment && !std::ifstream(adjustmentMlpPath).good()) {
        std::cerr << "[DepthCostInference] waypoint adjustment requested but "
                     "the adjustment MLP ONNX is missing: "
                  << adjustmentMlpPath << std::endl;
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
        if (mImpl->enableWaypointAdjustment) {
            mImpl->adjustmentMlpSession.reset(new Ort::Session(
                mImpl->env, adjustmentMlpPath.c_str(),
                mImpl->sessionOptions));
        }
        auto validateWaypointModel = [&](const Ort::Session &session,
                                         const char *modelName) -> bool {
            if (session.GetInputCount() != 3) {
                std::cerr << "[DepthCostInference] " << modelName
                          << " must have inputs [scene_keys, scene_values, "
                             "waypoint]."
                          << std::endl;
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
            return true;
        };
        if (!validateWaypointModel(*mImpl->mlpSession, "cost query ONNX") ||
            (mImpl->enableWaypointAdjustment &&
             !validateWaypointModel(*mImpl->adjustmentMlpSession,
                                    "waypoint adjustment query ONNX"))) {
            mImpl->encoderSession.reset();
            mImpl->mlpSession.reset();
            mImpl->adjustmentMlpSession.reset();
            return false;
        }
        mImpl->rawDepth.resize(kRawDepthCount);
        mImpl->rawDepthSequence.resize(
            kTemporalWindowSize * kRawDepthCount);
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
    return HorizonFrame::MakeRotation(Twb);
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

    const Eigen::Matrix3d horizonRotation = MakeHorizonRotation(Twb);
    Eigen::Matrix<double, kStateCostDim, kStateCostDim> worldToLocal =
        Eigen::Matrix<double, kStateCostDim, kStateCostDim>::Identity();
    worldToLocal.block<3, 3>(0, 0) = horizonRotation.transpose();
    worldToLocal.block<3, 3>(3, 3) = horizonRotation.transpose();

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
    return true;
}

void DepthCostInference::ResetTemporalState() {
    std::lock_guard<std::mutex> lock(mImpl->encoderMutex);
    mImpl->temporalFrames.clear();
    mImpl->encoderSceneKeys.clear();
    mImpl->encoderSceneValues.clear();
}

bool DepthCostInference::HasFullTemporalWindow() const {
    std::lock_guard<std::mutex> lock(mImpl->encoderMutex);
    return mImpl->temporalFrames.size() >= kKeyframeQueueSize;
}

bool DepthCostInference::ExtractTemporalFeatures(
    const cv::Mat &depthImage, const Eigen::Matrix4d &Twb,
    std::vector<float> &sceneKeys, std::vector<float> &sceneValues,
    Eigen::Matrix4d &sceneTwb) {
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

    DepthCostInference::Impl::TemporalFrame currentFrame;
    currentFrame.rawDepth = mImpl->rawDepth;
    currentFrame.Twb = Twb;
    bool addedKeyframe = false;
    double keyframeOverlap = 1.0;
    if (mImpl->temporalFrames.empty()) {
        addedKeyframe = true;
    } else if (mImpl->temporalFrames.size() < kKeyframeQueueSize) {
        addedKeyframe = true;
    } else {
        keyframeOverlap = mImpl->depthFov.OverlapRatio(
            mImpl->temporalFrames.back().Twb, Twb);
        if (keyframeOverlap < mImpl->keyframeOverlapThreshold) {
            addedKeyframe = true;
        }
    }

    if (addedKeyframe) {
        if (mImpl->temporalFrames.empty()) {
            // Start immediately with a full queue. Repeating the current
            // frame keeps startup latency low while providing every sampled
            // keyframe age for the fixed five-frame ONNX input.
            for (std::size_t i = 0; i < kKeyframeQueueSize; ++i) {
                mImpl->temporalFrames.push_back(currentFrame);
            }
            std::cerr << "[DepthCostInference] Initialized keyframe queue by "
                         "repeating the current frame (size="
                      << mImpl->temporalFrames.size() << ")." << std::endl;
        } else if (mImpl->temporalFrames.size() < kKeyframeQueueSize) {
            while (mImpl->temporalFrames.size() < kKeyframeQueueSize) {
                mImpl->temporalFrames.push_back(currentFrame);
            }
            std::cerr << "[DepthCostInference] Filled keyframe queue with the "
                         "current frame (size="
                      << mImpl->temporalFrames.size() << ")." << std::endl;
        } else {
            mImpl->temporalFrames.push_back(std::move(currentFrame));
            mImpl->temporalFrames.pop_front();
            const Eigen::Vector3d position = Twb.block<3, 1>(0, 3);
            std::cerr << "[DepthCostInference] Inserted keyframe: overlap="
                      << keyframeOverlap << " threshold="
                      << mImpl->keyframeOverlapThreshold << " queue="
                      << mImpl->temporalFrames.size() << " pose=["
                      << position.x() << ", " << position.y() << ", "
                      << position.z() << "]." << std::endl;
        }
    }

    if (mImpl->temporalFrames.size() != kKeyframeQueueSize) {
        std::cerr << "[DepthCostInference] keyframe queue is not full: size="
                  << mImpl->temporalFrames.size() << std::endl;
        return false;
    }

    mImpl->rawDepthSequence.resize(kTemporalWindowSize * kRawDepthCount);
    mImpl->temporalContext.resize(kTemporalWindowSize * kTemporalContextDim);
    // The current frame, rather than the newest keyframe, is the query-frame
    // origin for both temporal context and the downstream MPC Horizon frame.
    const Eigen::Matrix4d &encoderReferenceTwb = Twb;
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

    for (size_t i = 0; i < kTemporalKeyframeCount; ++i) {
        // Feed keyframe ages 9, 6, 4, 2 in chronological order.
        const size_t age =
            kEncoderKeyframeAges[kTemporalKeyframeCount - 1 - i];
        const auto &windowFrame =
            mImpl->temporalFrames[mImpl->temporalFrames.size() - 1 - age];
        std::copy(
            windowFrame.rawDepth.begin(), windowFrame.rawDepth.end(),
            mImpl->rawDepthSequence.begin() + i * kRawDepthCount);
        writeContext(i, windowFrame.Twb);
    }
    // The encoder was exported with its query frame last.
    std::copy(mImpl->rawDepth.begin(), mImpl->rawDepth.end(),
              mImpl->rawDepthSequence.begin() +
                  kTemporalKeyframeCount * kRawDepthCount);
    writeContext(kTemporalKeyframeCount, Twb);

    const std::array<int64_t, 5> depthShape = {
        1, static_cast<int64_t>(kTemporalWindowSize), 1, kRawDepthHeight,
        kRawDepthWidth};
    const std::array<int64_t, 3> contextShape = {
        1, static_cast<int64_t>(kTemporalWindowSize),
        static_cast<int64_t>(kTemporalContextDim)};
    auto runEncoder = [&](Ort::Session *session, std::vector<float> &sceneKeys,
                          std::vector<float> &sceneValues) -> bool {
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
                    shape[1] <= 0 || shape[1] % static_cast<int64_t>(kTemporalWindowSize) != 0 ||
                    shape[2] != static_cast<int64_t>(kSceneFeatureDim)) {
                    return false;
                }
                const std::size_t elementCount = info.GetElementCount();
                const float *data = output.GetTensorData<float>();
                const std::size_t tokensPerFrame =
                    static_cast<std::size_t>(shape[1]) / kTemporalWindowSize;
                const std::size_t queryTokenCount =
                    kQueryFrameCount * tokensPerFrame;
                if (static_cast<std::size_t>(shape[1]) < queryTokenCount ||
                    elementCount != static_cast<std::size_t>(shape[1]) *
                                        kSceneFeatureDim) {
                    return false;
                }
                const std::size_t firstQueryElement =
                    (static_cast<std::size_t>(shape[1]) - queryTokenCount) *
                    kSceneFeatureDim;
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

    if (!runEncoder(mImpl->encoderSession.get(), mImpl->encoderSceneKeys,
                    mImpl->encoderSceneValues)) {
        mImpl->encoderSceneKeys.clear();
        mImpl->encoderSceneValues.clear();
        return false;
    }
    sceneKeys = mImpl->encoderSceneKeys;
    sceneValues = mImpl->encoderSceneValues;
    sceneTwb = encoderReferenceTwb;
    return true;
}

bool DepthCostInference::QueryWithFeature(
    const std::vector<float> &sceneKeys,
    const std::vector<float> &sceneValues,
    const Eigen::Matrix4d &Twb,
    const std::vector<std::vector<double>> &refPath,
    std::vector<std::vector<double>> &adjustedRefPath,
    std::vector<double> &coefficients, bool outputCostInWorldFrame) {
    std::lock_guard<std::mutex> lock(mImpl->queryMutex);
    adjustedRefPath.clear();
    coefficients.clear();
    coefficients.resize(refPath.size() * kCoeffDim, 0.0);

    const size_t sceneFeatureCount = sceneKeys.size();
    if (!mImpl->ready || sceneFeatureCount == 0 ||
        sceneFeatureCount % kSceneFeatureDim != 0 ||
        sceneValues.size() != sceneFeatureCount || refPath.empty()) {
        return false;
    }

    try {
        const Eigen::Vector3d bodyPosition = Twb.block<3, 1>(0, 3);
        const Eigen::Matrix3d horizonRotation = MakeHorizonRotation(Twb);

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
            }
            return true;
        };

        mImpl->repeatedSceneKeys.resize(refPath.size() * sceneFeatureCount);
        mImpl->repeatedSceneValues.resize(refPath.size() * sceneFeatureCount);
        for (size_t k = 0; k < refPath.size(); ++k) {
            std::copy(sceneKeys.begin(), sceneKeys.end(),
                      mImpl->repeatedSceneKeys.begin() + k * sceneFeatureCount);
            std::copy(sceneValues.begin(), sceneValues.end(),
                      mImpl->repeatedSceneValues.begin() + k * sceneFeatureCount);
        }

        std::array<int64_t, 3> sceneKvShape = {
            static_cast<int64_t>(refPath.size()),
            static_cast<int64_t>(sceneFeatureCount / kSceneFeatureDim),
            static_cast<int64_t>(kSceneFeatureDim)};
        std::array<int64_t, 2> waypointShape = {
            static_cast<int64_t>(refPath.size()),
            static_cast<int64_t>(kWaypointDim)};
        const char *mlpInputNames[] = {"scene_keys", "scene_values", "waypoint"};
        adjustedRefPath = refPath;

        if (mImpl->enableWaypointAdjustment) {
            try {
                if (!buildWaypointInput(refPath, mImpl->waypointInput)) {
                    return false;
                }

                Ort::Value adjustmentFeatureTensor =
                    Ort::Value::CreateTensor<float>(
                        mImpl->memoryInfo,
                        mImpl->repeatedSceneKeys.data(),
                        mImpl->repeatedSceneKeys.size(),
                        sceneKvShape.data(), sceneKvShape.size());
                Ort::Value adjustmentValueTensor =
                    Ort::Value::CreateTensor<float>(
                        mImpl->memoryInfo,
                        mImpl->repeatedSceneValues.data(),
                        mImpl->repeatedSceneValues.size(),
                        sceneKvShape.data(), sceneKvShape.size());
                Ort::Value adjustmentWaypointTensor =
                    Ort::Value::CreateTensor<float>(
                        mImpl->memoryInfo, mImpl->waypointInput.data(),
                        mImpl->waypointInput.size(), waypointShape.data(),
                        waypointShape.size());
                Ort::Value adjustmentInputs[] = {
                    std::move(adjustmentFeatureTensor),
                    std::move(adjustmentValueTensor),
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
                    Ort::RunOptions{nullptr}, mlpInputNames, adjustmentInputs, 3,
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
            mImpl->memoryInfo, mImpl->repeatedSceneKeys.data(),
            mImpl->repeatedSceneKeys.size(), sceneKvShape.data(),
            sceneKvShape.size());
        Ort::Value fieldValueTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, mImpl->repeatedSceneValues.data(),
            mImpl->repeatedSceneValues.size(), sceneKvShape.data(),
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
        try {
            mImpl->mlpSession->Run(
                Ort::RunOptions{nullptr}, mlpInputNames, mlpInputs, 3,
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
            std::vector<double> costCoefficients;
            const Eigen::Matrix4d coefficientFrame =
                outputCostInWorldFrame ? Twb : Eigen::Matrix4d::Identity();
            if (!TransformCostFactorsToWorld(
                    localFactors, coefficientFrame, costCoefficients)) {
                std::cerr << "[DepthCostInference] failed to transform "
                             "collision-cost factors for waypoint "
                          << k << std::endl;
                return false;
            }
            std::copy(costCoefficients.begin(), costCoefficients.end(),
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
    std::vector<float> sceneKeys;
    std::vector<float> sceneValues;
    Eigen::Matrix4d sceneTwb = Eigen::Matrix4d::Identity();
    if (!ExtractTemporalFeatures(depthImage, Twb, sceneKeys, sceneValues,
                                 sceneTwb)) {
        return false;
    }
    return QueryWithFeature(sceneKeys, sceneValues, sceneTwb, refPath,
                            adjustedRefPath, coefficients);
}
