#ifndef DEPTH_COST_INFERENCE_H
#define DEPTH_COST_INFERENCE_H

#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

class DepthCostInference {
public:
    DepthCostInference();
    ~DepthCostInference();

    bool Initialize(const std::string &encoderPath, const std::string &mlpPath,
                    const std::string &adjustmentMlpPath,
                    const Eigen::Matrix4d &Tbc, double fovXHalfTan,
                    double fovYHalfTan, double fovMaxDepth,
                    double keyframeOverlapThreshold, double speedMtp,
                    double collisionRq, bool enableWaypointAdjustment,
                    int intraOpThreads = 4);
    bool IsReady() const;

    static Eigen::Matrix3d MakeHorizonRotation(const Eigen::Matrix4d &Twb);
    static bool TransformCostFactorsToWorld(
        const std::vector<double> &localFactors,
        const Eigen::Matrix4d &Twb,
        std::vector<double> &worldCoefficients);

    bool ExtractTemporalFeatures(
        const cv::Mat &depthImage, const Eigen::Matrix4d &Twb,
        std::vector<float> &sceneKeys, std::vector<float> &sceneValues,
        Eigen::Matrix4d &sceneTwb);
    bool HasFullTemporalWindow() const;
    void ResetTemporalState();
    bool QueryWithFeature(const std::vector<float> &sceneKeys,
                          const std::vector<float> &sceneValues,
                          const Eigen::Matrix4d &Twb,
                          const std::vector<std::vector<double>> &refPath,
                          std::vector<std::vector<double>> &adjustedRefPath,
                          std::vector<double> &coefficients,
                          bool outputCostInWorldFrame = true);
    bool Query(const cv::Mat &depthImage, const Eigen::Matrix4d &Twb,
               const std::vector<std::vector<double>> &refPath,
               std::vector<std::vector<double>> &adjustedRefPath,
               std::vector<double> &coefficients);

private:
    struct Impl;
    Impl *mImpl;
};

#endif
