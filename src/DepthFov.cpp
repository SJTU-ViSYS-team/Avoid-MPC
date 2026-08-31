#include "DepthFov.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace {
constexpr int kDepthSamples = 12;
constexpr int kHorizontalSamples = 10;
constexpr int kVerticalSamples = 8;
constexpr double kMinimumForwardDepth = 1e-6;
}

DepthFov::DepthFov()
    : mTbc(Eigen::Matrix4d::Identity()), mXHalfTan(1.0), mYHalfTan(0.75),
      mMaxDepth(24.0) {
}

void DepthFov::Configure(const Eigen::Matrix4d &Tbc, double xHalfTan,
                         double yHalfTan, double maxDepth) {
    mTbc = Tbc;
    mXHalfTan = std::max(xHalfTan, kMinimumForwardDepth);
    mYHalfTan = std::max(yHalfTan, kMinimumForwardDepth);
    mMaxDepth = std::max(maxDepth, kMinimumForwardDepth);
}

bool DepthFov::Contains(const Eigen::Matrix4d &Twb,
                        const Eigen::Vector3d &worldPoint) const {
    const Eigen::Matrix4d Twc = Twb * mTbc;
    const Eigen::Vector3d cameraPoint =
        Twc.block<3, 3>(0, 0).transpose() *
        (worldPoint - Twc.block<3, 1>(0, 3));
    const double depth = cameraPoint.z();
    if (!cameraPoint.allFinite() || depth < kMinimumForwardDepth ||
        depth > mMaxDepth) {
        return false;
    }
    return std::abs(cameraPoint.x()) <= depth * mXHalfTan &&
           std::abs(cameraPoint.y()) <= depth * mYHalfTan;
}

double DepthFov::OverlapRatio(const Eigen::Matrix4d &referenceTwb,
                              const Eigen::Matrix4d &candidateTwb) const {
    const Eigen::Matrix4d candidateTwc = candidateTwb * mTbc;
    std::size_t overlapSamples = 0;
    constexpr std::size_t totalSamples =
        kDepthSamples * kHorizontalSamples * kVerticalSamples;

    // A frustum slice has area proportional to depth squared. Sampling depth
    // uniformly in depth^3 therefore gives every sample the same volume.
    for (int iz = 0; iz < kDepthSamples; ++iz) {
        const double volumeFraction =
            (static_cast<double>(iz) + 0.5) / kDepthSamples;
        const double depth = mMaxDepth * std::cbrt(volumeFraction);
        for (int ix = 0; ix < kHorizontalSamples; ++ix) {
            const double normalizedX =
                2.0 * (static_cast<double>(ix) + 0.5) /
                    kHorizontalSamples -
                1.0;
            for (int iy = 0; iy < kVerticalSamples; ++iy) {
                const double normalizedY =
                    2.0 * (static_cast<double>(iy) + 0.5) /
                        kVerticalSamples -
                    1.0;
                const Eigen::Vector3d candidatePoint(
                    normalizedX * depth * mXHalfTan,
                    normalizedY * depth * mYHalfTan, depth);
                const Eigen::Vector3d worldPoint =
                    candidateTwc.block<3, 3>(0, 0) * candidatePoint +
                    candidateTwc.block<3, 1>(0, 3);
                if (Contains(referenceTwb, worldPoint)) {
                    ++overlapSamples;
                }
            }
        }
    }
    return static_cast<double>(overlapSamples) / totalSamples;
}

std::size_t DepthFov::FindNearestContaining(
    const std::vector<Eigen::Matrix4d> &frameTwbs,
    const Eigen::Vector3d &worldPoint) const {
    std::vector<std::pair<double, std::size_t>> orderedFrames;
    orderedFrames.reserve(frameTwbs.size());
    for (std::size_t i = 0; i < frameTwbs.size(); ++i) {
        const double squaredDistance =
            (CameraPosition(frameTwbs[i]) - worldPoint).squaredNorm();
        orderedFrames.emplace_back(squaredDistance, i);
    }
    std::sort(orderedFrames.begin(), orderedFrames.end(),
              [](const std::pair<double, std::size_t> &lhs,
                 const std::pair<double, std::size_t> &rhs) {
                  if (lhs.first == rhs.first) {
                      // Prefer a newer frame when distances are identical.
                      return lhs.second > rhs.second;
                  }
                  return lhs.first < rhs.first;
              });
    for (const auto &distanceAndIndex : orderedFrames) {
        const std::size_t index = distanceAndIndex.second;
        if (Contains(frameTwbs[index], worldPoint)) {
            return index;
        }
    }
    return frameTwbs.size();
}

std::size_t DepthFov::FindNearest(
    const std::vector<Eigen::Matrix4d> &frameTwbs,
    const Eigen::Vector3d &worldPoint) const {
    if (!worldPoint.allFinite()) {
        return frameTwbs.size();
    }

    std::size_t nearestIndex = frameTwbs.size();
    double nearestSquaredDistance = 0.0;
    for (std::size_t i = 0; i < frameTwbs.size(); ++i) {
        const double squaredDistance =
            (CameraPosition(frameTwbs[i]) - worldPoint).squaredNorm();
        if (!std::isfinite(squaredDistance)) {
            continue;
        }
        if (nearestIndex == frameTwbs.size() ||
            squaredDistance < nearestSquaredDistance ||
            (squaredDistance == nearestSquaredDistance && i > nearestIndex)) {
            nearestIndex = i;
            nearestSquaredDistance = squaredDistance;
        }
    }
    return nearestIndex;
}

Eigen::Vector3d DepthFov::CameraPosition(const Eigen::Matrix4d &Twb) const {
    return (Twb * mTbc).block<3, 1>(0, 3);
}
