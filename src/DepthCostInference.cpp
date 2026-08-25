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
constexpr size_t kWaypointDim = 7;
constexpr size_t kCoeffDim = 40;
constexpr size_t kAdjustmentDim = 3;
constexpr size_t kSceneFeatureDim = 256;
constexpr int kRawDepthWidth = 640;
constexpr int kRawDepthHeight = 480;
constexpr size_t kRawDepthCount = kRawDepthWidth * kRawDepthHeight;
} // namespace

struct DepthCostInference::Impl {
    double fovXHalfTan = 1.0;
    bool ready = false;
    bool enableWaypointAdjustment = true;

    Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "depth_cost_inference"};
    Ort::SessionOptions sessionOptions;
    Ort::MemoryInfo memoryInfo =
        Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    std::unique_ptr<Ort::Session> cnnSession;
    std::unique_ptr<Ort::Session> mlpSession;
    std::unique_ptr<Ort::Session> adjustmentMlpSession;

    // These buffers retain their capacity between frames. The depth callback and
    // MPC callback use disjoint buffers and sessions, so they can still run in
    // parallel in the ROS multi-threaded executor.
    std::vector<float> rawDepth;
    std::vector<float> repeatedFeatures;
    std::vector<float> waypointInput;
    std::vector<float> adjustmentOutput;
    std::vector<float> coefficientOutput;
};

DepthCostInference::DepthCostInference() : mImpl(new Impl()) {
}

DepthCostInference::~DepthCostInference() {
    delete mImpl;
}

bool DepthCostInference::Initialize(const std::string &cnnPath,
                                    const std::string &mlpPath,
                                    const std::string &adjustmentMlpPath,
                                    double fovXHalfTan,
                                    bool enableWaypointAdjustment,
                                    int intraOpThreads) {
    mImpl->ready = false;
    mImpl->fovXHalfTan = fovXHalfTan;
    mImpl->enableWaypointAdjustment = enableWaypointAdjustment;
    mImpl->adjustmentMlpSession.reset();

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
    if (enableWaypointAdjustment && !std::ifstream(adjustmentMlpPath).good()) {
        std::cerr << "[DepthCostInference] waypoint adjustment requested but "
                     "adjustment MLP ONNX is missing; continuing without "
                     "deployment-time reference adjustment: "
                  << adjustmentMlpPath << std::endl;
        mImpl->enableWaypointAdjustment = false;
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
            mImpl->adjustmentMlpSession.reset(new Ort::Session(
                mImpl->env, adjustmentMlpPath.c_str(),
                mImpl->sessionOptions));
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

bool DepthCostInference::ExtractSceneFeature(
    const cv::Mat &depthImage, std::vector<float> &sceneFeatures) {
    sceneFeatures.clear();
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
        sceneFeatures.resize(kSceneFeatureDim);
        std::array<int64_t, 2> featureShape = {1, kSceneFeatureDim};
        Ort::Value featureTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, sceneFeatures.data(), sceneFeatures.size(),
            featureShape.data(), featureShape.size());
        mImpl->cnnSession->Run(
            Ort::RunOptions{nullptr}, cnnInputNames, &depthTensor, 1,
            cnnOutputNames, &featureTensor, 1);
    } catch (const Ort::Exception &e) {
        std::cerr << "[DepthCostInference] ONNX Runtime CNN failed: " << e.what()
                  << std::endl;
        return false;
    }
    return true;
}

bool DepthCostInference::QueryWithFeature(
    const std::vector<float> &sceneFeatures, const Eigen::Matrix4d &Twb,
    const std::vector<std::vector<double>> &refPath, double droneRadius,
    std::vector<std::vector<double>> &adjustedRefPath,
    std::vector<double> &coefficients) {
    adjustedRefPath.clear();
    coefficients.clear();
    coefficients.resize(refPath.size() * kCoeffDim, 0.0);

    if (!mImpl->ready || sceneFeatures.empty() || refPath.empty()) {
        return false;
    }

    try {
        const size_t featureCount = sceneFeatures.size();
        const Eigen::Matrix3d Rwb = Twb.block<3, 3>(0, 0);
        const Eigen::Vector3d bodyPosition = Twb.block<3, 1>(0, 3);
        Eigen::Vector3d fwd = Rwb.col(0);
        fwd.z() = 0.0;
        fwd /= std::max(fwd.norm(), 1e-6);
        const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
        Eigen::Matrix3d horizonRotation;
        horizonRotation.col(0) = fwd;
        horizonRotation.col(1) = up.cross(fwd);
        horizonRotation.col(2) = up;
        const Eigen::Vector3d bodyZAxis = Rwb.col(2);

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
                    static_cast<float>(bodyZAxis.x());
                waypointInput[k * kWaypointDim + 4] =
                    static_cast<float>(bodyZAxis.y());
                waypointInput[k * kWaypointDim + 5] =
                    static_cast<float>(bodyZAxis.z());
                waypointInput[k * kWaypointDim + 6] =
                    static_cast<float>(droneRadius);
            }
            return true;
        };

        mImpl->repeatedFeatures.resize(refPath.size() * featureCount);
        for (size_t k = 0; k < refPath.size(); ++k) {
            std::copy(sceneFeatures.begin(), sceneFeatures.end(),
                      mImpl->repeatedFeatures.begin() + k * featureCount);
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
                        mImpl->memoryInfo, mImpl->repeatedFeatures.data(),
                        mImpl->repeatedFeatures.size(), featureShape.data(),
                        featureShape.size());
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
        const char *mlpOutputNames[] = {"field_coeff"};
        mImpl->coefficientOutput.resize(coefficients.size());
        std::array<int64_t, 2> coefficientShape = {
            static_cast<int64_t>(refPath.size()),
            static_cast<int64_t>(kCoeffDim)};
        Ort::Value coefficientOutputTensor = Ort::Value::CreateTensor<float>(
            mImpl->memoryInfo, mImpl->coefficientOutput.data(),
            mImpl->coefficientOutput.size(), coefficientShape.data(),
            coefficientShape.size());
        try {
            mImpl->mlpSession->Run(
                Ort::RunOptions{nullptr}, mlpInputNames, mlpInputs, 2,
                mlpOutputNames, &coefficientOutputTensor, 1);
        } catch (const Ort::Exception &e) {
            std::cerr << "[DepthCostInference] ONNX Runtime SDF field MLP "
                         "failed; expected output field_coeff shape ["
                      << refPath.size() << ", " << kCoeffDim
                      << "]. Error: " << e.what() << std::endl;
            return false;
        }
        for (size_t i = 0; i < coefficients.size(); ++i) {
            coefficients[i] =
                static_cast<double>(mImpl->coefficientOutput[i]);
        }
    } catch (const Ort::Exception &e) {
        std::cerr << "[DepthCostInference] ONNX Runtime depth SDF inference "
                     "failed: "
                  << e.what() << std::endl;
        return false;
    }
    return true;
}

bool DepthCostInference::Query(const cv::Mat &depthImage,
                               const Eigen::Matrix4d &Twb,
                               const std::vector<std::vector<double>> &refPath,
                               double droneRadius,
                               std::vector<std::vector<double>> &adjustedRefPath,
                               std::vector<double> &coefficients) {
    std::vector<float> sceneFeatures;
    if (!ExtractSceneFeature(depthImage, sceneFeatures)) {
        return false;
    }
    return QueryWithFeature(sceneFeatures, Twb, refPath, droneRadius,
                            adjustedRefPath, coefficients);
}
