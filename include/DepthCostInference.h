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
                    const std::string &adjustmentMlpPath,
                    double fovXHalfTan, bool enableWaypointAdjustment,
                    int intraOpThreads = 2);
    bool IsReady() const;

    bool ExtractSceneFeature(const cv::Mat &depthImage,
                             std::vector<float> &sceneFeatures);
    bool QueryWithFeature(const std::vector<float> &sceneFeatures,
                          const Eigen::Matrix4d &Twb,
                          const std::vector<std::vector<double>> &refPath,
                          double droneRadius,
                          std::vector<std::vector<double>> &adjustedRefPath,
                          std::vector<double> &coefficients);
    bool Query(const cv::Mat &depthImage, const Eigen::Matrix4d &Twb,
               const std::vector<std::vector<double>> &refPath,
               double droneRadius,
               std::vector<std::vector<double>> &adjustedRefPath,
               std::vector<double> &coefficients);

private:
    struct Impl;
    Impl *mImpl;
};

#endif
