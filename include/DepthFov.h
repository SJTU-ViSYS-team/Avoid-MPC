#ifndef DEPTH_FOV_H
#define DEPTH_FOV_H

#include <Eigen/Geometry>
#include <cstddef>
#include <vector>

class DepthFov {
public:
    DepthFov();

    void Configure(const Eigen::Matrix4d &Tbc, double xHalfTan,
                   double yHalfTan, double maxDepth);

    bool Contains(const Eigen::Matrix4d &Twb,
                  const Eigen::Vector3d &worldPoint) const;

    // Returns the fraction of candidateTwb's FOV volume that is also covered
    // by referenceTwb's FOV. Both FOVs have the same configured dimensions.
    double OverlapRatio(const Eigen::Matrix4d &referenceTwb,
                        const Eigen::Matrix4d &candidateTwb) const;

    // Tests frames in ascending camera-to-waypoint distance and returns the
    // first frame whose FOV contains the waypoint. frameTwbs.size() indicates
    // that no frame contains it.
    std::size_t FindNearestContaining(
        const std::vector<Eigen::Matrix4d> &frameTwbs,
        const Eigen::Vector3d &worldPoint) const;

    // Returns the frame with the smallest camera-to-waypoint distance without
    // requiring FOV containment. Prefer a newer frame when distances tie.
    std::size_t FindNearest(
        const std::vector<Eigen::Matrix4d> &frameTwbs,
        const Eigen::Vector3d &worldPoint) const;

    Eigen::Vector3d CameraPosition(const Eigen::Matrix4d &Twb) const;

private:
    Eigen::Matrix4d mTbc;
    double mXHalfTan;
    double mYHalfTan;
    double mMaxDepth;
};

#endif
