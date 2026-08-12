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
constexpr size_t kCoeffDim = 14;
} // namespace

struct DepthCostInference::Impl {
    int imageWidth = 16;
    int imageHeight = 12;
    int superResolution = 2;
    double minDepth = 1.0;
    double maxDepth = 10.0;
    double fovXHalfTan = 1.0;
    double inputSpeedScale = 5.0;
    bool ready = false;

    Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "depth_cost_inference"};
    Ort::SessionOptions sessionOptions;
    std::unique_ptr<Ort::Session> cnnSession;
    std::unique_ptr<Ort::Session> mlpSession;
};

DepthCostInference::DepthCostInference() : mImpl(new Impl()) {
}

DepthCostInference::~DepthCostInference() {
    delete mImpl;
}

bool DepthCostInference::Initialize(const std::string &cnnPath,
                                    const std::string &mlpPath, int imageWidth,
                                    int imageHeight, int superResolution,
                                    double minDepth, double maxDepth,
                                    double fovXHalfTan,
                                    double inputSpeedScale) {
    mImpl->imageWidth = imageWidth;
    mImpl->imageHeight = imageHeight;
    mImpl->superResolution = std::max(1, superResolution);
    mImpl->minDepth = minDepth;
    mImpl->maxDepth = maxDepth;
    mImpl->fovXHalfTan = fovXHalfTan;
    mImpl->inputSpeedScale = std::max(1e-6, inputSpeedScale);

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

    try {
        mImpl->sessionOptions.SetIntraOpNumThreads(1);
        mImpl->sessionOptions.SetGraphOptimizationLevel(
            GraphOptimizationLevel::ORT_ENABLE_EXTENDED);
        mImpl->cnnSession.reset(
            new Ort::Session(mImpl->env, cnnPath.c_str(), mImpl->sessionOptions));
        mImpl->mlpSession.reset(
            new Ort::Session(mImpl->env, mlpPath.c_str(), mImpl->sessionOptions));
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

    const int rawH = depthImage.rows;
    const int rawW = depthImage.cols;
    const int sr = mImpl->superResolution;
    const int pooledH = mImpl->imageHeight;
    const int pooledW = mImpl->imageWidth;
    const int inputH = pooledH * sr;
    const int inputW = pooledW * sr;

    std::vector<float> highRes(inputH * inputW, static_cast<float>(mImpl->maxDepth));
    for (int r = 0; r < inputH; ++r) {
        const int srcR = std::min(rawH - 1, r * rawH / inputH);
        for (int c = 0; c < inputW; ++c) {
            const int srcC = std::min(rawW - 1, c * rawW / inputW);
            float d = DepthAtMeters(depthImage, srcR, srcC);
            if (!std::isfinite(d) || d <= 0.0f) {
                d = static_cast<float>(mImpl->maxDepth);
            }
            d = std::max(0.3f, std::min(24.0f, d));
            highRes[r * inputW + c] = 3.0f / d - 0.6f;
        }
    }

    std::vector<float> depthInput(pooledH * pooledW,
                                  -std::numeric_limits<float>::infinity());
    for (int r = 0; r < pooledH; ++r) {
        for (int c = 0; c < pooledW; ++c) {
            float pooled = -std::numeric_limits<float>::infinity();
            for (int rr = 0; rr < sr; ++rr) {
                for (int cc = 0; cc < sr; ++cc) {
                    pooled = std::max(
                        pooled, highRes[(r * sr + rr) * inputW + c * sr + cc]);
                }
            }
            depthInput[r * pooledW + c] = pooled;
        }
    }

    Ort::MemoryInfo memoryInfo =
        Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    std::array<int64_t, 4> depthShape = {1, 1, pooledH, pooledW};
    Ort::Value depthTensor = Ort::Value::CreateTensor<float>(
        memoryInfo, depthInput.data(), depthInput.size(), depthShape.data(),
        depthShape.size());

    try {
        const char *cnnInputNames[] = {"depth"};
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
    std::vector<double> &coefficients) {
    coefficients.clear();
    coefficients.resize(refPath.size() * kCoeffDim, 0.0);

    if (!mImpl->ready || sceneFeatures.empty() || refPath.empty()) {
        return false;
    }

    Ort::MemoryInfo memoryInfo =
        Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);

    try {
        const size_t featureCount = sceneFeatures.size();

        std::vector<float> waypointInput(refPath.size() * kWaypointDim, 0.0f);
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
        for (size_t k = 0; k < refPath.size(); ++k) {
            Eigen::Vector3d world(refPath[k][0], refPath[k][1], refPath[k][2]);
            Eigen::Vector3d waypointLocal =
                horizonRotation.transpose() * (world - bodyPosition);
            Eigen::Vector3d waypointVelocity = Eigen::Vector3d::Zero();
            if (refPath[k].size() >= 7) {
                waypointVelocity =
                    Eigen::Vector3d(refPath[k][4], refPath[k][5], refPath[k][6]);
            }
            Eigen::Vector3d velocityHorizon =
                horizonRotation.transpose() * waypointVelocity;
            const double speed = velocityHorizon.norm();
            if (speed > 1e-6) {
                velocityHorizon =
                    velocityHorizon / speed *
                    std::clamp(speed / mImpl->inputSpeedScale, 0.0, 1.0);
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
        Ort::Value featureTensor = Ort::Value::CreateTensor<float>(
            memoryInfo, repeatedFeatures.data(), repeatedFeatures.size(),
            featureShape.data(), featureShape.size());
        Ort::Value waypointTensor = Ort::Value::CreateTensor<float>(
            memoryInfo, waypointInput.data(), waypointInput.size(),
            waypointShape.data(), waypointShape.size());
        Ort::Value mlpInputs[] = {std::move(featureTensor),
                                  std::move(waypointTensor)};
        const char *mlpInputNames[] = {"scene_feature", "waypoint"};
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
        std::cerr << "[DepthCostInference] ONNX Runtime MLP failed: " << e.what()
                  << std::endl;
        return false;
    }
    return true;
}

bool DepthCostInference::Query(const cv::Mat &depthImage,
                               const Eigen::Matrix4d &Twb,
                               const std::vector<std::vector<double>> &refPath,
                               double droneRadius,
                               std::vector<double> &coefficients) {
    std::vector<float> sceneFeatures;
    if (!ExtractSceneFeature(depthImage, sceneFeatures)) {
        return false;
    }
    return QueryWithFeature(sceneFeatures, Twb, refPath, droneRadius,
                            coefficients);
}
