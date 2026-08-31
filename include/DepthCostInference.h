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

    bool Initialize(const std::string &cnnPath, const std::string &mlpPath,
                    const std::string &adjustmentCnnPath,
                    const std::string &adjustmentMlpPath,
                    const std::string &temporalPath,
                    double fovXHalfTan, double speedMtp,
                    double collisionRq, bool enableWaypointAdjustment,
                    int intraOpThreads = 2);
    bool IsReady() const;

    static Eigen::Matrix3d MakeHorizonRotation(const Eigen::Matrix4d &Twb);
    static bool TransformCostFactorsToWorld(
        const std::vector<double> &localFactors,
        const Eigen::Matrix4d &Twb,
        std::vector<double> &worldCoefficients);

    bool ExtractSceneFeatures(const cv::Mat &depthImage,
                              std::vector<float> &costSceneFeatures,
                              std::vector<float> &adjustmentSceneFeatures);
    bool EnhanceCostSceneFeatures(
        const std::vector<std::vector<float>> &rawCostSceneFeatures,
        const std::vector<std::vector<float>> &frameContexts,
        std::vector<std::vector<float>> &enhancedCostSceneFeatures);
    bool QueryWithFeature(const std::vector<float> &costSceneFeatures,
                          const std::vector<float> &adjustmentSceneFeatures,
                          const Eigen::Matrix4d &Twb,
                          const std::vector<std::vector<double>> &refPath,
                          std::vector<std::vector<double>> &adjustedRefPath,
                          std::vector<double> &coefficients);
    bool Query(const cv::Mat &depthImage, const Eigen::Matrix4d &Twb,
               const std::vector<std::vector<double>> &refPath,
               std::vector<std::vector<double>> &adjustedRefPath,
               std::vector<double> &coefficients);

private:
    struct Impl;
    Impl *mImpl;
};

#endif
