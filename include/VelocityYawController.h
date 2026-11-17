#ifndef VELOCITY_YAW_CONTROLLER_H
#define VELOCITY_YAW_CONTROLLER_H

#include <Eigen/Core>

class VelocityYawController {
public:
    VelocityYawController();

    void Configure(double timeConstant, double minHorizontalSpeed);
    // Directions are in the world frame; only their XY projections are used.
    double Update(const Eigen::Vector3d &bodyXAxis,
                  const Eigen::Vector3d &desiredDirection, double dt);
    void Reset();

    static double NormalizeAngle(double angle);

private:
    double mTimeConstant;
    double mMinHorizontalSpeed;
    double mYaw;
    bool mInitialized;
};

#endif
