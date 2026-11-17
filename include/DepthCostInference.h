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
                    const Eigen::Matrix4d &Tbc, double fovXHalfTan,
                    double fovYHalfTan, double fovMaxDepth,
                    double keyframeOverlapThreshold, double speedMtp,
                    double maxSpeed, double collisionRq, int featureDim,
                    int intraOpThreads = 4,
                    const std::string &currentEncoderPath = std::string());
    bool IsReady() const;

    static Eigen::Matrix3d MakeHorizonRotation(const Eigen::Matrix4d &Twb);
    static bool TransformCostFactorsToWorld(
        const std::vector<double> &localFactors,
        const Eigen::Matrix4d &Twb,
        std::vector<double> &worldCoefficients, double maxSpeed = 1.0);
    static bool TransformCostFactorsToFrame(
        const std::vector<double> &localFactors,
        const Eigen::Matrix3d &localToOutput,
        std::vector<double> &coefficients, double maxSpeed = 1.0);

    bool ExtractTemporalFeatures(
        const cv::Mat &depthImage, const Eigen::Matrix4d &Twb,
        std::vector<float> &sceneKeys, std::vector<float> &sceneValues,
        Eigen::Matrix4d &sceneTwb,
        Eigen::Matrix4d *referenceTwb = nullptr);
    bool HasFullTemporalWindow() const;
    void ResetTemporalState();
    // If outputHorizonTwb is provided, it selects the coefficient frame and
    // overrides outputCostInWorldFrame; waypoint inputs keep the live frame.
    bool QueryWithFeature(const std::vector<float> &sceneKeys,
                          const std::vector<float> &sceneValues,
                          const Eigen::Matrix4d &Twb,
                          const std::vector<std::vector<double>> &refPath,
                          std::vector<double> &coefficients,
                          bool outputCostInWorldFrame = true,
                          std::vector<std::vector<double>> *referencePath = nullptr,
                          const Eigen::Matrix4d *outputHorizonTwb = nullptr);
    bool Query(const cv::Mat &depthImage, const Eigen::Matrix4d &Twb,
               const std::vector<std::vector<double>> &refPath,
               std::vector<double> &coefficients);

private:
    struct Impl;
    Impl *mImpl;
};

#endif
