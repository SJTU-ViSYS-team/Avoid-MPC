#include "VelocityYawController.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kMinTimeConstant = 1e-3;
constexpr double kMinProjectionNorm = 1e-6;
} // namespace

VelocityYawController::VelocityYawController()
    : mTimeConstant(0.5), mMinHorizontalSpeed(0.1), mYaw(0.0),
      mInitialized(false) {
}

void VelocityYawController::Configure(double timeConstant,
                                      double minHorizontalSpeed) {
    mTimeConstant = std::max(timeConstant, kMinTimeConstant);
    mMinHorizontalSpeed = std::max(minHorizontalSpeed, 0.0);
}

double VelocityYawController::Update(const Eigen::Vector3d &bodyXAxis,
                                     const Eigen::Vector3d &desiredDirection,
                                     double dt) {
    const Eigen::Vector2d actualXY = bodyXAxis.head<2>().normalized();
    const Eigen::Vector2d desiredXY = desiredDirection.head<2>().normalized();
    const Eigen::Vector2d dirTarget = mTimeConstant * actualXY + desiredXY;        
    return std::atan2(dirTarget.y(), dirTarget.x());
}

void VelocityYawController::Reset() {
    mInitialized = false;
}

double VelocityYawController::NormalizeAngle(double angle) {
    return std::remainder(angle, 2.0 * kPi);
}
