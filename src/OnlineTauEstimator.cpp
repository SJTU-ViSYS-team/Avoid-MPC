#include "OnlineTauEstimator.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {
constexpr double kGravity = 9.81;
constexpr double kMinimumCovariance = 1.0e-9;
constexpr double kCommandHistorySeconds = 1.0;

double Clamp(double value, double lower, double upper) {
    return std::max(lower, std::min(upper, value));
}

bool IsFiniteVector(const Eigen::Vector3d &value) {
    return std::isfinite(value.x()) && std::isfinite(value.y()) &&
           std::isfinite(value.z());
}
} // namespace

OnlineTauEstimator::OnlineTauEstimator() {
    Configure(Config(), {{1.0, 1.0, 1.0}});
}

OnlineTauEstimator::OnlineTauEstimator(
    const Config &config,
    const std::array<double, OnlineTauEstimator::kAxisCount> &initialTau) {
    Configure(config, initialTau);
}

void OnlineTauEstimator::Configure(
    const Config &config,
    const std::array<double, OnlineTauEstimator::kAxisCount> &initialTau) {
    std::lock_guard<std::mutex> lock(mMutex);
    mConfig = config;
    mConfig.commandDelay = std::max(0.0, mConfig.commandDelay);
    mConfig.tauMin = std::max(std::numeric_limits<double>::epsilon(),
                              mConfig.tauMin);
    mConfig.tauMax = std::max(mConfig.tauMin, mConfig.tauMax);
    mConfig.forgettingFactor = Clamp(mConfig.forgettingFactor, 0.9, 1.0);
    mConfig.minExcitation = std::max(0.0, mConfig.minExcitation);
    mConfig.warmupSamples = std::max<std::size_t>(1, mConfig.warmupSamples);
    mConfig.applyTimeConstant =
        std::max(std::numeric_limits<double>::epsilon(),
                 mConfig.applyTimeConstant);
    mConfig.maxApplyRate = std::max(0.0, mConfig.maxApplyRate);
    mConfig.minSampleDt = std::max(0.0, mConfig.minSampleDt);
    mConfig.maxSampleDt =
        std::max(mConfig.minSampleDt, mConfig.maxSampleDt);
    mConfig.dataTimeout = std::max(mConfig.maxSampleDt, mConfig.dataTimeout);
    mConfig.measurementNoiseStddev =
        std::max(1.0e-6, mConfig.measurementNoiseStddev);
    mConfig.huberThreshold = std::max(1.0e-6, mConfig.huberThreshold);
    mConfig.outlierThreshold =
        std::max(mConfig.huberThreshold, mConfig.outlierThreshold);
    mConfig.maxRmse = std::max(0.0, mConfig.maxRmse);
    mConfig.maxRelativeStddev =
        std::max(0.0, mConfig.maxRelativeStddev);
    mConfig.initialCovariance =
        std::max(kMinimumCovariance, mConfig.initialCovariance);
    mConfig.statisticAlpha = Clamp(mConfig.statisticAlpha, 1.0e-6, 1.0);

    for (std::size_t axis = 0; axis < kAxisCount; ++axis) {
        const double tau =
            mConfig.enabled
                ? Clamp(initialTau[axis], mConfig.tauMin, mConfig.tauMax)
                : initialTau[axis];
        mAxes[axis] = AxisState();
        mAxes[axis].candidateTau = tau;
        mAxes[axis].appliedTau = tau;
        mAxes[axis].covariance = mConfig.initialCovariance;
    }
    mActive = false;
    mHasLastApplyStamp = false;
    mNextCommandSequence = 1;
    ClearTimingLocked();
}

void OnlineTauEstimator::SetActive(bool active, double stamp) {
    std::lock_guard<std::mutex> lock(mMutex);
    if (!mConfig.enabled) {
        active = false;
    }
    if (mActive == active) {
        return;
    }
    mActive = active;
    RestartFitLocked();
    mLastApplyStamp = stamp;
    mHasLastApplyStamp = std::isfinite(stamp);
}

void OnlineTauEstimator::RecordCommand(
    double stamp, const Eigen::Vector3d &accelerationCommand) {
    std::lock_guard<std::mutex> lock(mMutex);
    if (!mConfig.enabled || !mActive || !std::isfinite(stamp) ||
        !IsFiniteVector(accelerationCommand)) {
        return;
    }
    if (!mCommands.empty() && stamp <= mCommands.back().stamp) {
        RestartFitLocked();
    }

    CommandSample sample;
    sample.stamp = stamp;
    sample.effectiveCommand = accelerationCommand;
    sample.effectiveCommand.z() -= kGravity;
    sample.sequence = mNextCommandSequence++;
    mCommands.push_back(sample);

    const double oldestAllowed = stamp - kCommandHistorySeconds;
    while (mCommands.size() > 1 && mCommands[1].stamp < oldestAllowed) {
        mCommands.pop_front();
    }
}

void OnlineTauEstimator::AddAccelerationSample(
    double stamp, const Eigen::Vector3d &worldAcceleration) {
    std::lock_guard<std::mutex> lock(mMutex);
    if (!mConfig.enabled || !mActive || !std::isfinite(stamp) ||
        !IsFiniteVector(worldAcceleration)) {
        return;
    }

    const CommandSample *command = FindCommandLocked(stamp);
    if (command == nullptr) {
        return;
    }

    if (!mHasPreviousAcceleration) {
        mPreviousAcceleration = worldAcceleration;
        mPreviousAccelerationStamp = stamp;
        mPreviousCommandSequence = command->sequence;
        mHasPreviousAcceleration = true;
        return;
    }

    const double dt = stamp - mPreviousAccelerationStamp;
    if (!std::isfinite(dt) || dt <= 0.0 || dt > mConfig.dataTimeout) {
        RestartFitLocked();
        return;
    }

    if (dt >= mConfig.minSampleDt && dt <= mConfig.maxSampleDt &&
        command->sequence == mPreviousCommandSequence) {
        for (std::size_t axis = 0; axis < kAxisCount; ++axis) {
            UpdateAxisLocked(axis, dt, mPreviousAcceleration[axis],
                             worldAcceleration[axis],
                             command->effectiveCommand[axis]);
        }
    }

    mPreviousAcceleration = worldAcceleration;
    mPreviousAccelerationStamp = stamp;
    mPreviousCommandSequence = command->sequence;
}

std::array<double, OnlineTauEstimator::kAxisCount>
OnlineTauEstimator::UpdateAppliedTau(double stamp) {
    std::lock_guard<std::mutex> lock(mMutex);
    std::array<double, kAxisCount> result;
    if (!std::isfinite(stamp)) {
        for (std::size_t axis = 0; axis < kAxisCount; ++axis) {
            result[axis] = mAxes[axis].appliedTau;
        }
        return result;
    }
    if (!mHasLastApplyStamp || stamp <= mLastApplyStamp) {
        mLastApplyStamp = stamp;
        mHasLastApplyStamp = true;
        for (std::size_t axis = 0; axis < kAxisCount; ++axis) {
            result[axis] = mAxes[axis].appliedTau;
        }
        return result;
    }

    const double dt = stamp - mLastApplyStamp;
    mLastApplyStamp = stamp;
    const double smoothing = 1.0 - std::exp(-dt / mConfig.applyTimeConstant);
    const double maximumStep = mConfig.maxApplyRate * dt;
    for (std::size_t axis = 0; axis < kAxisCount; ++axis) {
        AxisState &state = mAxes[axis];
        if (mConfig.enabled && mActive && state.ready) {
            double step = smoothing * (state.candidateTau - state.appliedTau);
            step = Clamp(step, -maximumStep, maximumStep);
            state.appliedTau = Clamp(state.appliedTau + step, mConfig.tauMin,
                                     mConfig.tauMax);
        }
        result[axis] = state.appliedTau;
    }
    return result;
}

std::array<OnlineTauEstimator::AxisStatus, OnlineTauEstimator::kAxisCount>
OnlineTauEstimator::GetStatus() const {
    std::lock_guard<std::mutex> lock(mMutex);
    std::array<AxisStatus, kAxisCount> result;
    for (std::size_t axis = 0; axis < kAxisCount; ++axis) {
        const AxisState &state = mAxes[axis];
        result[axis].candidateTau = state.candidateTau;
        result[axis].appliedTau = state.appliedTau;
        result[axis].rmse =
            state.hasStatistics ? std::sqrt(state.rmseSquared) : 0.0;
        result[axis].standardDeviation = std::sqrt(state.covariance);
        result[axis].excitation =
            state.hasStatistics ? std::sqrt(state.excitationSquared) : 0.0;
        result[axis].validSamples = state.validSamples;
        result[axis].ready = state.ready;
    }
    return result;
}

bool OnlineTauEstimator::IsEnabled() const {
    std::lock_guard<std::mutex> lock(mMutex);
    return mConfig.enabled;
}

void OnlineTauEstimator::RestartFitLocked() {
    for (AxisState &state : mAxes) {
        state.candidateTau = state.appliedTau;
        state.covariance = mConfig.initialCovariance;
        state.rmseSquared = 0.0;
        state.excitationSquared = 0.0;
        state.validSamples = 0;
        state.hasStatistics = false;
        state.ready = false;
    }
    ClearTimingLocked();
}

void OnlineTauEstimator::ClearTimingLocked() {
    mCommands.clear();
    mHasPreviousAcceleration = false;
    mPreviousAccelerationStamp = 0.0;
    mPreviousCommandSequence = 0;
}

const OnlineTauEstimator::CommandSample *
OnlineTauEstimator::FindCommandLocked(double accelerationStamp) const {
    const double effectiveStamp = accelerationStamp - mConfig.commandDelay;
    for (auto it = mCommands.rbegin(); it != mCommands.rend(); ++it) {
        if (it->stamp <= effectiveStamp) {
            return &(*it);
        }
    }
    return nullptr;
}

void OnlineTauEstimator::UpdateAxisLocked(std::size_t axis, double dt,
                                          double previousAccel,
                                          double currentAccel,
                                          double effectiveCommand) {
    AxisState &state = mAxes[axis];
    const double excitation = std::abs(effectiveCommand - previousAccel);
    const double alpha = mConfig.statisticAlpha;
    if (!state.hasStatistics) {
        state.excitationSquared = excitation * excitation;
    } else {
        state.excitationSquared =
            (1.0 - alpha) * state.excitationSquared +
            alpha * excitation * excitation;
    }

    if (excitation < mConfig.minExcitation) {
        UpdateReadyLocked(state);
        return;
    }

    const double response = std::exp(-state.candidateTau * dt);
    const double predicted =
        effectiveCommand + response * (previousAccel - effectiveCommand);
    const double residual = currentAccel - predicted;
    if (!std::isfinite(residual) ||
        std::abs(residual) > mConfig.outlierThreshold) {
        state.rmseSquared = state.hasStatistics
                                ? (1.0 - alpha) * state.rmseSquared +
                                      alpha * mConfig.outlierThreshold *
                                          mConfig.outlierThreshold
                                : mConfig.outlierThreshold *
                                      mConfig.outlierThreshold;
        state.hasStatistics = true;
        UpdateReadyLocked(state);
        return;
    }

    const double jacobian =
        dt * response * (effectiveCommand - previousAccel);
    const double priorCovariance =
        state.covariance / mConfig.forgettingFactor;
    const double robustWeight =
        std::min(1.0, mConfig.huberThreshold /
                          std::max(std::abs(residual), 1.0e-12));
    const double measurementVariance =
        mConfig.measurementNoiseStddev * mConfig.measurementNoiseStddev /
        robustWeight;
    const double innovationVariance =
        measurementVariance + jacobian * priorCovariance * jacobian;
    const double gain = priorCovariance * jacobian / innovationVariance;

    state.candidateTau =
        Clamp(state.candidateTau + gain * residual, mConfig.tauMin,
              mConfig.tauMax);
    state.covariance = std::max(
        kMinimumCovariance, (1.0 - gain * jacobian) * priorCovariance);
    state.rmseSquared = state.hasStatistics
                            ? (1.0 - alpha) * state.rmseSquared +
                                  alpha * residual * residual
                            : residual * residual;
    state.hasStatistics = true;
    ++state.validSamples;
    UpdateReadyLocked(state);
}

void OnlineTauEstimator::UpdateReadyLocked(AxisState &state) {
    const double rmse =
        state.hasStatistics ? std::sqrt(state.rmseSquared) : 0.0;
    const double excitation =
        state.hasStatistics ? std::sqrt(state.excitationSquared) : 0.0;
    const double relativeStddev =
        std::sqrt(state.covariance) /
        std::max(state.candidateTau, mConfig.tauMin);
    state.ready = state.validSamples >= mConfig.warmupSamples &&
                  rmse <= mConfig.maxRmse &&
                  relativeStddev <= mConfig.maxRelativeStddev &&
                  excitation >= mConfig.minExcitation;
}
