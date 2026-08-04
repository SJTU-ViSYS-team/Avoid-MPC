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

struct DepthCostInference::Impl {
    int imageWidth = 16;
    int imageHeight = 12;
    int superResolution = 2;
    double minDepth = 1.0;
    double maxDepth = 10.0;
    double fovXHalfTan = 1.0;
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
                                    double fovXHalfTan) {
    mImpl->imageWidth = imageWidth;
    mImpl->imageHeight = imageHeight;
    mImpl->superResolution = std::max(1, superResolution);
    mImpl->minDepth = minDepth;
    mImpl->maxDepth = maxDepth;
    mImpl->fovXHalfTan = fovXHalfTan;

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

bool DepthCostInference::Query(const cv::Mat &depthImage,
                               const Eigen::Matrix4d &Tcw,
                               const std::vector<std::vector<double>> &refPath,
                               std::vector<double> &coefficients) {
    coefficients.clear();
    coefficients.resize(refPath.size() * 7, 0.0);

    if (!mImpl->ready || depthImage.empty() || refPath.empty()) {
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
        std::vector<float> sceneFeatures(featurePtr, featurePtr + featureCount);

        std::vector<float> waypointInput(refPath.size() * 6, 0.0f);
        const double fovYHalfTan =
            mImpl->fovXHalfTan * static_cast<double>(mImpl->imageHeight) /
            static_cast<double>(mImpl->imageWidth);
        Eigen::Matrix3d cvToFlu;
        cvToFlu << 0.0, 0.0, 1.0,
                   -1.0, 0.0, 0.0,
                    0.0, -1.0, 0.0;
        const Eigen::Matrix3d RcwCv = Tcw.block<3, 3>(0, 0);
        const Eigen::Matrix3d RcamWorldFlu = RcwCv.transpose() * cvToFlu.transpose();
        const Eigen::RowVector3d cameraRotationRow = RcamWorldFlu.row(1);
        for (size_t k = 0; k < refPath.size(); ++k) {
            Eigen::Vector4d world(refPath[k][0], refPath[k][1], refPath[k][2],
                                  1.0);
            Eigen::Vector4d cvCam = Tcw * world;
            const double xForward = cvCam.z();
            const double yLeft = -cvCam.x();
            const double zUp = -cvCam.y();
            const double depth =
                std::max(mImpl->minDepth, std::min(mImpl->maxDepth, xForward));
            waypointInput[k * 6 + 0] = static_cast<float>(
                (depth - mImpl->minDepth) /
                    (mImpl->maxDepth - mImpl->minDepth) *
                    2.0 -
                1.0);
            waypointInput[k * 6 + 1] = static_cast<float>(
                -yLeft / std::max(depth * mImpl->fovXHalfTan, 1e-6));
            waypointInput[k * 6 + 2] = static_cast<float>(
                -zUp / std::max(depth * fovYHalfTan, 1e-6));
            waypointInput[k * 6 + 3] = static_cast<float>(cameraRotationRow.x());
            waypointInput[k * 6 + 4] = static_cast<float>(cameraRotationRow.y());
            waypointInput[k * 6 + 5] = static_cast<float>(cameraRotationRow.z());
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
            static_cast<int64_t>(refPath.size()), 6};
        Ort::Value featureTensor = Ort::Value::CreateTensor<float>(
            memoryInfo, repeatedFeatures.data(), repeatedFeatures.size(),
            featureShape.data(), featureShape.size());
        Ort::Value waypointTensor = Ort::Value::CreateTensor<float>(
            memoryInfo, waypointInput.data(), waypointInput.size(),
            waypointShape.data(), waypointShape.size());
        Ort::Value mlpInputs[] = {std::move(featureTensor),
                                  std::move(waypointTensor)};
        const char *mlpInputNames[] = {"scene_feature", "waypoint"};
        const char *mlpOutputNames[] = {"sdf_coeff"};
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
        std::cerr << "[DepthCostInference] ONNX Runtime query failed: " << e.what()
                  << std::endl;
        return false;
    }
    return true;
}
