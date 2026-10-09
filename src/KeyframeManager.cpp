#include "KeyframeManager.h"

#include <algorithm>
#include <iostream>
#include <stdexcept>

KeyframeManager::KeyframeManager(std::size_t capacity) : mCapacity(capacity) {
    if (capacity == 0) {
        throw std::invalid_argument("keyframe capacity must be positive");
    }
}

void KeyframeManager::Configure(const Eigen::Matrix4d &Tbc, double xHalfTan,
                                double yHalfTan, double maxDepth,
                                double overlapThreshold) {
    mDepthFov.Configure(Tbc, xHalfTan, yHalfTan, maxDepth);
    mOverlapThreshold = overlapThreshold;
    Reset();
}

void KeyframeManager::Reset() {
    mKeyframes.clear();
}

bool KeyframeManager::AddFrame(const std::vector<float> &rawDepth,
                               const Eigen::Matrix4d &Twb) {
    if (!IsFull()) {
        mKeyframes.push_back(Keyframe{rawDepth, Twb});
        std::cerr << "[KeyframeManager] Warming up keyframe queue: size="
                  << mKeyframes.size() << "/" << mCapacity << "."
                  << std::endl;
        return true;
    }

    bool accepted = true;
    double maxOverlap = 0.0;
    for (const auto &frame : mKeyframes) {
        const double overlap = mDepthFov.OverlapRatio(frame.Twb, Twb);
        maxOverlap = std::max(maxOverlap, overlap);
        if (!(overlap < mOverlapThreshold)) {
            accepted = false;
        }
    }
    if (!accepted) {
        return false;
    }

    mKeyframes.push_back(Keyframe{rawDepth, Twb});
    mKeyframes.pop_front();
    const Eigen::Vector3d position = Twb.block<3, 1>(0, 3);
    std::cerr << "[KeyframeManager] Inserted keyframe: max_overlap="
              << maxOverlap << " threshold=" << mOverlapThreshold
              << " queue=" << mKeyframes.size() << " pose=["
              << position.x() << ", " << position.y() << ", "
              << position.z() << "]." << std::endl;
    return true;
}

bool KeyframeManager::IsFull() const {
    return mKeyframes.size() == mCapacity;
}

std::size_t KeyframeManager::Size() const {
    return mKeyframes.size();
}

const KeyframeManager::Keyframe &
KeyframeManager::FrameAtAge(std::size_t age) const {
    if (age >= mKeyframes.size()) {
        throw std::out_of_range("keyframe age is outside the queue");
    }
    return mKeyframes[mKeyframes.size() - 1 - age];
}
