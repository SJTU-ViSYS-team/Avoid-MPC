#include "HorizonFrame.h"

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
