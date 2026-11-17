#include "HorizonFrame.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {
constexpr std::size_t kMpcStateDimension = 9;
}

HorizonFrame::HorizonFrame(const Eigen::Matrix4d &referenceTwb)
    : mOrigin(referenceTwb.block<3, 1>(0, 3)),
      mRotation(MakeRotation(referenceTwb)) {
    if (!referenceTwb.allFinite()) {
        throw std::invalid_argument("Horizon reference pose must be finite");
    }
}

Eigen::Matrix3d HorizonFrame::MakeRotation(
    const Eigen::Matrix4d &referenceTwb) {
    const Eigen::Matrix3d Rwb = referenceTwb.block<3, 3>(0, 0);
    Eigen::Vector3d forward = Rwb.col(0);
    forward.z() = 0.0;
    if (forward.norm() < 1e-6) {
        forward = Eigen::Vector3d::UnitX();
    } else {
        forward.normalize();
    }

    const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
    Eigen::Matrix3d rotation;
    rotation.col(0) = forward;
    rotation.col(1) = up.cross(forward);
    rotation.col(2) = up;
    return rotation;
}

std::vector<double> HorizonFrame::WorldToHorizonState(
    const std::vector<double> &worldState) const {
    if (worldState.size() < kMpcStateDimension) {
        throw std::invalid_argument("MPC state must contain 9 values");
    }
    std::vector<double> state = worldState;
    const Eigen::Vector3d position =
        mRotation.transpose() *
        (Eigen::Vector3d(worldState[0], worldState[1], worldState[2]) -
         mOrigin);
    const Eigen::Vector3d velocity = mRotation.transpose() * Eigen::Vector3d(
        worldState[3], worldState[4], worldState[5]);
    const Eigen::Vector3d acceleration =
        mRotation.transpose() * Eigen::Vector3d(
            worldState[6], worldState[7], worldState[8]);
    for (int axis = 0; axis < 3; ++axis) {
        state[axis] = position[axis];
        state[axis + 3] = velocity[axis];
        state[axis + 6] = acceleration[axis];
    }
    return state;
}

std::vector<double> HorizonFrame::HorizonToWorldState(
    const std::vector<double> &horizonState) const {
    if (horizonState.size() < kMpcStateDimension) {
        throw std::invalid_argument("MPC state must contain 9 values");
    }
    std::vector<double> state = horizonState;
    const Eigen::Vector3d position =
        mRotation * Eigen::Vector3d(horizonState[0], horizonState[1],
                                    horizonState[2]) +
        mOrigin;
    const Eigen::Vector3d velocity =
        mRotation * Eigen::Vector3d(horizonState[3], horizonState[4],
                                    horizonState[5]);
    const Eigen::Vector3d acceleration =
        mRotation * Eigen::Vector3d(horizonState[6], horizonState[7],
                                    horizonState[8]);
    for (int axis = 0; axis < 3; ++axis) {
        state[axis] = position[axis];
        state[axis + 3] = velocity[axis];
        state[axis + 6] = acceleration[axis];
    }
    return state;
}

Eigen::Vector3d HorizonFrame::WorldToHorizonVector(
    const Eigen::Vector3d &worldVector) const {
    return mRotation.transpose() * worldVector;
}

Eigen::Vector3d HorizonFrame::HorizonToWorldVector(
    const Eigen::Vector3d &horizonVector) const {
    return mRotation * horizonVector;
}

std::vector<double> HorizonFrame::WorldToHorizonCostCoefficients(
    const std::vector<double> &worldCoefficients) const {
    constexpr std::size_t kDimension = 6;
    constexpr std::size_t kQuadraticCount = 21;
    constexpr std::size_t kCoefficientCount = 28;
    if (worldCoefficients.empty() || worldCoefficients.size() % kCoefficientCount != 0 ||
        !std::all_of(worldCoefficients.begin(), worldCoefficients.end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("cost coefficients must contain finite 28-value polynomials");
    }
    Eigen::Matrix<double, 6, 6> horizonToWorld = Eigen::Matrix<double, 6, 6>::Zero();
    horizonToWorld.block<3, 3>(0, 0) = mRotation;
    horizonToWorld.block<3, 3>(3, 3) = mRotation;
    auto result = worldCoefficients;
    for (std::size_t offset = 0; offset < result.size(); offset += kCoefficientCount) {
        Eigen::Matrix<double, 6, 6> worldQ;
        Eigen::Matrix<double, 6, 1> worldG;
        std::size_t index = 0;
        for (std::size_t row = 0; row < kDimension; ++row) {
            for (std::size_t col = row; col < kDimension; ++col) {
                worldQ(row, col) = worldQ(col, row) = worldCoefficients[offset + index++];
            }
            worldG(row) = worldCoefficients[offset + kQuadraticCount + row];
        }
        const Eigen::Matrix<double, 6, 6> horizonQ =
            horizonToWorld.transpose() * worldQ * horizonToWorld;
        const Eigen::Matrix<double, 6, 1> horizonG = horizonToWorld.transpose() * worldG;
        index = 0;
        for (std::size_t row = 0; row < kDimension; ++row) {
            for (std::size_t col = row; col < kDimension; ++col) {
                result[offset + index++] = horizonQ(row, col);
            }
            result[offset + kQuadraticCount + row] = horizonG(row);
        }
        // The position error's centre is transformed along with the waypoint;
        // translating the planning origin does not introduce extra g/B terms.
    }
    return result;
}
