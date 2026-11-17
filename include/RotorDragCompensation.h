#ifndef ROTOR_DRAG_COMPENSATION_H
#define ROTOR_DRAG_COMPENSATION_H

#include <Eigen/Geometry>
#include <cmath>

// Inputs and output are in world coordinates. The predicted acceleration is
// the MPC state a_1 (without gravity), and yaw is the outgoing command's yaw.
// With v_b = R^T v_1, positive body-axis coefficients describe physical drag
// -R (D v_b + Q (v_b * |v_b|)). Products inside Q are componentwise. The
// returned compensation must be ADDED to the gravity-inclusive MPC control.
inline Eigen::Vector3d PredictRotorDragCompensation(
    const Eigen::Vector3d &predictedAcceleration,
    const Eigen::Vector3d &predictedVelocity, double yaw,
    const Eigen::Vector3d &coefficients,
    const Eigen::Vector3d &quadraticCoefficients = Eigen::Vector3d::Zero()) {
    if (!predictedAcceleration.allFinite() || !predictedVelocity.allFinite() ||
        !coefficients.allFinite() || !quadraticCoefficients.allFinite() ||
        !std::isfinite(yaw)) {
        return Eigen::Vector3d::Zero();
    }
    const Eigen::Vector3d thrust =
        predictedAcceleration + Eigen::Vector3d(0.0, 0.0, 9.81);
    if (thrust.norm() < 1e-6) {
        // Free fall does not define a thrust attitude.
        return Eigen::Vector3d::Zero();
    }
    const Eigen::Vector3d bodyZ = thrust.normalized();
    const Eigen::Vector3d heading(std::cos(yaw), std::sin(yaw), 0.0);
    Eigen::Vector3d bodyY = bodyZ.cross(heading);
    if (bodyY.norm() < 1e-6) {
        // Keep the frame defined when the thrust axis aligns with heading.
        bodyY = bodyZ.cross(Eigen::Vector3d(-std::sin(yaw), std::cos(yaw), 0.0));
    }
    bodyY.normalize();
    Eigen::Matrix3d rotation;
    rotation.col(0) = bodyY.cross(bodyZ).normalized();
    rotation.col(1) = bodyY;
    rotation.col(2) = bodyZ;
    const Eigen::Vector3d bodyVelocity = rotation.transpose() * predictedVelocity;
    const Eigen::Vector3d bodyCompensation =
        coefficients.cwiseProduct(bodyVelocity) +
        quadraticCoefficients.cwiseProduct(
            bodyVelocity.cwiseProduct(bodyVelocity.cwiseAbs()));
    return rotation * bodyCompensation;
}

#endif
