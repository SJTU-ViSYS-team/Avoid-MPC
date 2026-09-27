#include "VelocityYawController.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kMinTimeConstant = 1e-3;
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

double VelocityYawController::Update(double currentYaw, double velocityX,
                                     double velocityY, double dt) {
    if (!mInitialized) {
        mYaw = std::isfinite(currentYaw) ? NormalizeAngle(currentYaw) : 0.0;
        mInitialized = true;
    }

    if (!std::isfinite(velocityX) || !std::isfinite(velocityY) ||
        std::hypot(velocityX, velocityY) < mMinHorizontalSpeed ||
        !std::isfinite(dt) || dt <= 0.0) {
        return mYaw;
    }

    const double desiredYaw = std::atan2(velocityY, velocityX);
    const double yawError = NormalizeAngle(desiredYaw - mYaw);
    const double alpha = 1.0 - std::exp(-dt / mTimeConstant);
    mYaw = NormalizeAngle(mYaw + alpha * yawError);
    return mYaw;
}

void VelocityYawController::Reset() {
    mInitialized = false;
}

double VelocityYawController::NormalizeAngle(double angle) {
    return std::remainder(angle, 2.0 * kPi);
}
