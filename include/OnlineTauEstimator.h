#ifndef ONLINE_TAU_ESTIMATOR_H
#define ONLINE_TAU_ESTIMATOR_H

#include <Eigen/Core>

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>

class OnlineTauEstimator {
public:
    static constexpr std::size_t kAxisCount = 3;

    struct Config {
        bool enabled = false;
        double commandDelay = 0.03;
        double tauMin = 1.0;
        double tauMax = 30.0;
        double forgettingFactor = 0.995;
        double minExcitation = 0.5;
        std::size_t warmupSamples = 100;
        double applyTimeConstant = 2.0;
        double maxApplyRate = 2.0;

        double minSampleDt = 0.002;
        double maxSampleDt = 0.05;
        double dataTimeout = 0.2;
        double measurementNoiseStddev = 0.5;
        double huberThreshold = 2.0;
        double outlierThreshold = 5.0;
        double maxRmse = 1.0;
        double maxRelativeStddev = 5.0;
        double initialCovariance = 100.0;
        double statisticAlpha = 0.02;
    };

    struct AxisStatus {
        double candidateTau = 0.0;
        double appliedTau = 0.0;
        double rmse = 0.0;
        double standardDeviation = 0.0;
        double excitation = 0.0;
        std::size_t validSamples = 0;
        bool ready = false;
    };

    OnlineTauEstimator();
    OnlineTauEstimator(const Config &config,
                       const std::array<double, kAxisCount> &initialTau);

    void Configure(const Config &config,
                   const std::array<double, kAxisCount> &initialTau);
    void SetActive(bool active, double stamp);
    void RecordCommand(double stamp, const Eigen::Vector3d &accelerationCommand);
    void AddAccelerationSample(double stamp,
                               const Eigen::Vector3d &worldAcceleration);
    std::array<double, kAxisCount> UpdateAppliedTau(double stamp);
    std::array<AxisStatus, kAxisCount> GetStatus() const;
    bool IsEnabled() const;

private:
    struct CommandSample {
        double stamp = 0.0;
        Eigen::Vector3d effectiveCommand = Eigen::Vector3d::Zero();
        std::uint64_t sequence = 0;
    };

    struct AxisState {
        double candidateTau = 0.0;
        double appliedTau = 0.0;
        double covariance = 100.0;
        double rmseSquared = 0.0;
        double excitationSquared = 0.0;
        std::size_t validSamples = 0;
        bool hasStatistics = false;
        bool ready = false;
    };

    void RestartFitLocked();
    void ClearTimingLocked();
    const CommandSample *FindCommandLocked(double accelerationStamp) const;
    void UpdateAxisLocked(std::size_t axis, double dt, double previousAccel,
                          double currentAccel, double effectiveCommand);
    void UpdateReadyLocked(AxisState &state);

    mutable std::mutex mMutex;
    Config mConfig;
    std::array<AxisState, kAxisCount> mAxes;
    std::deque<CommandSample> mCommands;
    Eigen::Vector3d mPreviousAcceleration = Eigen::Vector3d::Zero();
    double mPreviousAccelerationStamp = 0.0;
    std::uint64_t mPreviousCommandSequence = 0;
    std::uint64_t mNextCommandSequence = 1;
    double mLastApplyStamp = 0.0;
    bool mHasPreviousAcceleration = false;
    bool mHasLastApplyStamp = false;
    bool mActive = false;
};

#endif
