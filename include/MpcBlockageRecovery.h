#pragma once

#include <cmath>
#include <stdexcept>
#include <vector>

// Always derive the effective collision weight from the configured baseline.
class MpcBlockageRecovery {
public:
    void Configure(const std::vector<double> &weights, double deltaPThreshold) {
        if (weights.size() != 22 || !std::isfinite(deltaPThreshold) ||
            deltaPThreshold <= 0.0) {
            throw std::invalid_argument(
                "MPC blockage recovery requires 22 weights and a finite positive threshold");
        }
        mBaseWeights = weights;
        mWeights = weights;
        mDeltaPThreshold = deltaPThreshold;
        mBlocked = false;
    }

    // Failed/invalid predictions do not change the last known blockage state.
    bool Update(double deltaP) {
        if (!std::isfinite(deltaP) || deltaP < 0.0) {
            return false;
        }
        return SetBlocked(deltaP < mDeltaPThreshold);
    }

    bool Reset() { return SetBlocked(false); }
    bool IsBlocked() const { return mBlocked; }
    const std::vector<double> &Weights() const { return mWeights; }

private:
    bool SetBlocked(bool blocked) {
        if (blocked == mBlocked) {
            return false;
        }
        mBlocked = blocked;
        mWeights = mBaseWeights;
        mWeights.back() *= mBlocked ? 0.5 : 1.0;
        return true;
    }

    std::vector<double> mBaseWeights;
    std::vector<double> mWeights;
    double mDeltaPThreshold = 0.1;
    bool mBlocked = false;
};
