#ifndef HORIZON_FRAME_H
#define HORIZON_FRAME_H

#include <Eigen/Geometry>
#include <vector>

class HorizonFrame {
public:
    explicit HorizonFrame(const Eigen::Matrix4d &referenceTwb);

    static Eigen::Matrix3d MakeRotation(
        const Eigen::Matrix4d &referenceTwb);

    std::vector<double> WorldToHorizonState(
        const std::vector<double> &worldState) const;
    std::vector<double> HorizonToWorldState(
        const std::vector<double> &horizonState) const;
    Eigen::Vector3d WorldToHorizonVector(
        const Eigen::Vector3d &worldVector) const;
    Eigen::Vector3d HorizonToWorldVector(
        const Eigen::Vector3d &horizonVector) const;
    // Re-express batches of [upper-triangular Q(6x6), g(6), B] in this horizon.
    // Position variables are errors from each waypoint, so frame origins
    // cancel; both position errors and absolute velocities are rotated.
    std::vector<double> WorldToHorizonCostCoefficients(
        const std::vector<double> &worldCoefficients) const;

private:
    Eigen::Vector3d mOrigin;
    Eigen::Matrix3d mRotation;
};

#endif
