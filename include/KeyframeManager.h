#ifndef KEYFRAME_MANAGER_H
#define KEYFRAME_MANAGER_H

#include "DepthFov.h"

#include <Eigen/Geometry>
#include <cstddef>
#include <deque>
#include <vector>

// Callers serialize access. Frame references are invalidated by eviction,
// Configure or Reset.
class KeyframeManager {
public:
    struct Keyframe {
        std::vector<float> rawDepth;
        Eigen::Matrix4d Twb = Eigen::Matrix4d::Identity();
    };

    explicit KeyframeManager(std::size_t capacity = 10);

    void Configure(const Eigen::Matrix4d &Tbc, double xHalfTan,
                   double yHalfTan, double maxDepth, double overlapThreshold);
    void Reset();

    // Copies each incoming frame unconditionally until the queue is full;
    // then accepts frames only if every queued overlap is below threshold.
    // The caller supplies validated depth and pose data.
    bool AddFrame(const std::vector<float> &rawDepth,
                  const Eigen::Matrix4d &Twb);

    bool IsFull() const;
    std::size_t Size() const;
    // Age 0 is the newest keyframe. Throws if age is outside the queue.
    const Keyframe &FrameAtAge(std::size_t age) const;

private:
    const std::size_t mCapacity;
    double mOverlapThreshold = 0.85;
    DepthFov mDepthFov;
    // Oldest at the front, newest at the back.
    std::deque<Keyframe> mKeyframes;
};

#endif
