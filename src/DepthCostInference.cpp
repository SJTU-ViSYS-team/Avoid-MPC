#include "DepthCostInference.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <numeric>

#include <onnxruntime_cxx_api.h>

namespace {
constexpr size_t kWaypointDim = 10;
constexpr size_t kCoeffDim = 28;
constexpr size_t kAdjustmentDim = 3;
constexpr int kRawDepthWidth = 640;
constexpr int kRawDepthHeight = 480;
} // namespace

struct DepthCostInference::Impl {
    double fovXHalfTan = 1.0;
    double inputSpeedScale = 5.0;
    bool ready = false;

    Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "depth_cost_inference"};
    Ort::SessionOptions sessionOptions;
    std::unique_ptr<Ort::Session> cnnSession;
    std::unique_ptr<Ort::Session> mlpSession;
    std::unique_ptr<Ort::Session> adjustmentMlpSession;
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
                                    double inputSpeedScale) {
    mImpl->ready = false;
    mImpl->fovXHalfTan = fovXHalfTan;
    mImpl->inputSpeedScale = std::max(1e-6, inputSpeedScale);

    if (cnnPath.empty() || mlpPath.empty() || adjustmentMlpPath.empty()) {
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
    if (!std::ifstream(adjustmentMlpPath).good()) {
        std::cerr << "[DepthCostInference] adjustment MLP ONNX not found: "
                  << adjustmentMlpPath << std::endl;
        return false;
    }

    try {
        mImpl->sessionOptions.SetIntraOpNumThreads(1);
        mImpl->sessionOptions.SetGraphOptimizationLevel(
            GraphOptimizationLevel::ORT_ENABLE_EXTENDED);
        mImpl->cnnSession.reset(
            new Ort::Session(mImpl->env, cnnPath.c_str(), mImpl->sessionOptions));
        mImpl->mlpSession.reset(
            new Ort::Session(mImpl->env, mlpPath.c_str(), mImpl->sessionOptions));
        mImpl->adjustmentMlpSession.reset(new Ort::Session(
            mImpl->env, adjustmentMlpPath.c_str(), mImpl->sessionOptions));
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

namespace {
float DepthAtMeters(const cv::Mat &depthImage, int row, int col) {
    if (depthImage.type() == CV_16UC1) {
        return static_cast<float>(depthImage.at<uint16_t>(row, col)) * 0.001f;
    }
    else if (depthImage.type() == CV_32FC1) {
        return depthImage.at<float>(row, col);
    }
    else {
        std::cerr << "[DepthCostInference] Unsupported depth image type: "
                  << depthImage.type() << std::endl;
        return 0.0f;
    }
}
} // namespace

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

    std::vector<float> rawDepth(kRawDepthHeight * kRawDepthWidth);
    for (int r = 0; r < kRawDepthHeight; ++r) {
        for (int c = 0; c < kRawDepthWidth; ++c) {
            rawDepth[r * kRawDepthWidth + c] =
                DepthAtMeters(depthImage, r, c);
        }
    }

    Ort::MemoryInfo memoryInfo =
        Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    std::array<int64_t, 4> depthShape = {1, 1, kRawDepthHeight,
                                         kRawDepthWidth};
    Ort::Value depthTensor = Ort::Value::CreateTensor<float>(
        memoryInfo, rawDepth.data(), rawDepth.size(), depthShape.data(),
        depthShape.size());

    try {
        const char *cnnInputNames[] = {"raw_depth"};
        const char *cnnOutputNames[] = {"scene_feature"};
        auto cnnOutputs = mImpl->cnnSession->Run(
            Ort::RunOptions{nullptr}, cnnInputNames, &depthTensor, 1,
            cnnOutputNames, 1);
        float *featurePtr = cnnOutputs[0].GetTensorMutableData<float>();
        const auto featureInfo = cnnOutputs[0].GetTensorTypeAndShapeInfo();
        const size_t featureCount = featureInfo.GetElementCount();
        sceneFeatures.assign(featurePtr, featurePtr + featureCount);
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

    Ort::MemoryInfo memoryInfo =
        Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);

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
            waypointInput.assign(path.size() * kWaypointDim, 0.0f);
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
                Eigen::Vector3d waypointVelocity = Eigen::Vector3d::Zero();
                if (path[k].size() >= 7) {
                    waypointVelocity =
                        Eigen::Vector3d(path[k][4], path[k][5], path[k][6]);
                }
                Eigen::Vector3d velocityHorizon =
                    horizonRotation.transpose() * waypointVelocity;
                const double speed = velocityHorizon.norm();
                if (speed > 1e-6) {
                    const double normalizedSpeed = std::min(
                        1.0, std::max(0.0, speed / mImpl->inputSpeedScale));
                    velocityHorizon =
                        velocityHorizon / speed * normalizedSpeed;
                } else {
                    velocityHorizon.setZero();
                }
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
                    static_cast<float>(velocityHorizon.x());
                waypointInput[k * kWaypointDim + 7] =
                    static_cast<float>(velocityHorizon.y());
                waypointInput[k * kWaypointDim + 8] =
                    static_cast<float>(velocityHorizon.z());
                waypointInput[k * kWaypointDim + 9] =
                    static_cast<float>(droneRadius);
            }
            return true;
        };

        std::vector<float> waypointInput;
        if (!buildWaypointInput(refPath, waypointInput)) {
            return false;
        }

        std::vector<float> repeatedFeatures(refPath.size() * featureCount);
        for (size_t k = 0; k < refPath.size(); ++k) {
            std::copy(sceneFeatures.begin(), sceneFeatures.end(),
                      repeatedFeatures.begin() + k * featureCount);
        }

        std::array<int64_t, 2> featureShape = {
            static_cast<int64_t>(refPath.size()),
            static_cast<int64_t>(featureCount)};
        std::array<int64_t, 2> waypointShape = {
            static_cast<int64_t>(refPath.size()),
            static_cast<int64_t>(kWaypointDim)};

        Ort::Value adjustmentFeatureTensor = Ort::Value::CreateTensor<float>(
            memoryInfo, repeatedFeatures.data(), repeatedFeatures.size(),
            featureShape.data(), featureShape.size());
        Ort::Value adjustmentWaypointTensor = Ort::Value::CreateTensor<float>(
            memoryInfo, waypointInput.data(), waypointInput.size(),
            waypointShape.data(), waypointShape.size());
        Ort::Value adjustmentInputs[] = {
            std::move(adjustmentFeatureTensor),
            std::move(adjustmentWaypointTensor)};
        const char *mlpInputNames[] = {"scene_feature", "waypoint"};
        const char *adjustmentOutputNames[] = {"waypoint_delta"};
        auto adjustmentOutputs = mImpl->adjustmentMlpSession->Run(
            Ort::RunOptions{nullptr}, mlpInputNames, adjustmentInputs, 2,
            adjustmentOutputNames, 1);
        float *adjustmentPtr =
            adjustmentOutputs[0].GetTensorMutableData<float>();
        const size_t adjustmentCount =
            adjustmentOutputs[0].GetTensorTypeAndShapeInfo().GetElementCount();
        const size_t expectedAdjustmentCount =
            refPath.size() * kAdjustmentDim;
        if (adjustmentCount != expectedAdjustmentCount) {
            std::cerr << "[DepthCostInference] unexpected waypoint adjustment "
                         "count: "
                      << adjustmentCount << ", expected "
                      << expectedAdjustmentCount << std::endl;
            return false;
        }

        adjustedRefPath = refPath;
        for (size_t k = 0; k < adjustedRefPath.size(); ++k) {
            const Eigen::Vector3d deltaHorizon(
                adjustmentPtr[k * kAdjustmentDim + 0],
                adjustmentPtr[k * kAdjustmentDim + 1],
                adjustmentPtr[k * kAdjustmentDim + 2]);
            if (!deltaHorizon.allFinite()) {
                std::cerr << "[DepthCostInference] non-finite waypoint "
                             "adjustment at index "
                          << k << std::endl;
                return false;
            }
            const Eigen::Vector3d deltaWorld = horizonRotation * deltaHorizon;
            adjustedRefPath[k][0] += deltaWorld.x();
            adjustedRefPath[k][1] += deltaWorld.y();
            adjustedRefPath[k][2] += deltaWorld.z();
        }

        if (!buildWaypointInput(adjustedRefPath, waypointInput)) {
            return false;
        }
        Ort::Value costFeatureTensor = Ort::Value::CreateTensor<float>(
            memoryInfo, repeatedFeatures.data(), repeatedFeatures.size(),
            featureShape.data(), featureShape.size());
        Ort::Value costWaypointTensor = Ort::Value::CreateTensor<float>(
            memoryInfo, waypointInput.data(), waypointInput.size(),
            waypointShape.data(), waypointShape.size());
        Ort::Value mlpInputs[] = {std::move(costFeatureTensor),
                                  std::move(costWaypointTensor)};
        const char *mlpOutputNames[] = {"cost_coeff"};
        auto mlpOutputs = mImpl->mlpSession->Run(
            Ort::RunOptions{nullptr}, mlpInputNames, mlpInputs, 2,
            mlpOutputNames, 1);
        float *coeffPtr = mlpOutputs[0].GetTensorMutableData<float>();
        const size_t coeffCount =
            mlpOutputs[0].GetTensorTypeAndShapeInfo().GetElementCount();
        if (coeffCount != coefficients.size()) {
            std::cerr << "[DepthCostInference] unexpected coefficient count: "
                      << coeffCount << ", expected " << coefficients.size()
                      << std::endl;
            return false;
        }
        for (size_t i = 0; i < coefficients.size(); ++i) {
            coefficients[i] = static_cast<double>(coeffPtr[i]);
        }
    } catch (const Ort::Exception &e) {
        std::cerr << "[DepthCostInference] ONNX Runtime waypoint adjustment or "
                     "cost MLP failed: "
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
