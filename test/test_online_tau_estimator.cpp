#include "OnlineTauEstimator.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>

namespace {
OnlineTauEstimator::Config TestConfig() {
    OnlineTauEstimator::Config config;
    config.enabled = true;
    config.commandDelay = 0.0;
    config.minExcitation = 0.2;
    config.warmupSamples = 100;
    config.measurementNoiseStddev = 0.1;
    config.maxRmse = 0.5;
    return config;
}
} // namespace

TEST(OnlineTauEstimatorTest, ConvergesOnNoisyVariableDtData) {
    OnlineTauEstimator estimator(TestConfig(), {{3.0, 12.0, 25.0}});
    estimator.SetActive(true, 0.0);

    const std::array<double, 3> trueTau = {{6.0, 8.0, 16.0}};
    Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
    Eigen::Vector3d command(3.0, -2.5, 12.81);
    double stamp = 0.0;
    estimator.RecordCommand(stamp, command);
    estimator.AddAccelerationSample(stamp, acceleration);

    for (int sample = 1; sample <= 1000; ++sample) {
        const double dt = 0.009 + 0.002 * (sample % 3);
        stamp += dt;
        if (sample % 50 == 0) {
            const double sign = ((sample / 50) % 2 == 0) ? 1.0 : -1.0;
            command = Eigen::Vector3d(3.0 * sign, -2.5 * sign,
                                      9.81 + 3.5 * sign);
            estimator.RecordCommand(stamp, command);
        }
        Eigen::Vector3d effectiveCommand = command;
        effectiveCommand.z() -= 9.81;
        for (int axis = 0; axis < 3; ++axis) {
            const double response = std::exp(-trueTau[axis] * dt);
            acceleration[axis] =
                effectiveCommand[axis] +
                response * (acceleration[axis] - effectiveCommand[axis]);
            acceleration[axis] += 0.01 * std::sin(0.31 * sample + axis);
        }
        estimator.AddAccelerationSample(stamp, acceleration);
    }

    const auto status = estimator.GetStatus();
    for (int axis = 0; axis < 3; ++axis) {
        EXPECT_TRUE(status[axis].ready);
        EXPECT_NEAR(status[axis].candidateTau, trueTau[axis],
                    0.15 * trueTau[axis]);
    }
}

TEST(OnlineTauEstimatorTest, DoesNotFitWithoutExcitation) {
    OnlineTauEstimator estimator(TestConfig(), {{6.0, 7.0, 8.0}});
    estimator.SetActive(true, 0.0);
    estimator.RecordCommand(0.0, Eigen::Vector3d(0.0, 0.0, 9.81));
    for (int sample = 0; sample < 300; ++sample) {
        estimator.AddAccelerationSample(sample * 0.01,
                                        Eigen::Vector3d::Zero());
    }

    const auto status = estimator.GetStatus();
    for (int axis = 0; axis < 3; ++axis) {
        EXPECT_FALSE(status[axis].ready);
        EXPECT_EQ(status[axis].validSamples, 0u);
        EXPECT_DOUBLE_EQ(status[axis].candidateTau, 6.0 + axis);
    }
}

TEST(OnlineTauEstimatorTest, RejectsCommandTransitionsAndOutliers) {
    OnlineTauEstimator estimator(TestConfig(), {{6.0, 6.0, 6.0}});
    estimator.SetActive(true, 0.0);
    estimator.RecordCommand(0.0, Eigen::Vector3d(2.0, 2.0, 11.81));
    estimator.AddAccelerationSample(0.01, Eigen::Vector3d::Zero());
    estimator.AddAccelerationSample(0.02, Eigen::Vector3d(0.1, 0.1, 0.1));
    const auto beforeTransition = estimator.GetStatus();

    estimator.RecordCommand(0.025, Eigen::Vector3d(-2.0, -2.0, 7.81));
    estimator.AddAccelerationSample(0.03, Eigen::Vector3d(0.2, 0.2, 0.2));
    const auto afterTransition = estimator.GetStatus();
    EXPECT_EQ(afterTransition[0].validSamples,
              beforeTransition[0].validSamples);

    estimator.AddAccelerationSample(0.04,
                                    Eigen::Vector3d(100.0, 100.0, 100.0));
    const auto afterOutlier = estimator.GetStatus();
    EXPECT_EQ(afterOutlier[0].validSamples,
              afterTransition[0].validSamples);
}

TEST(OnlineTauEstimatorTest, ResetsConfidenceAfterDataTimeout) {
    auto config = TestConfig();
    config.warmupSamples = 1;
    config.maxRelativeStddev = 10.0;
    config.maxRmse = 10.0;
    OnlineTauEstimator estimator(config, {{6.0, 6.0, 6.0}});
    estimator.SetActive(true, 0.0);
    estimator.RecordCommand(0.0, Eigen::Vector3d(3.0, 3.0, 12.81));
    estimator.AddAccelerationSample(0.01, Eigen::Vector3d::Zero());
    estimator.AddAccelerationSample(0.02, Eigen::Vector3d(0.1, 0.1, 0.1));
    EXPECT_GT(estimator.GetStatus()[0].validSamples, 0u);

    estimator.AddAccelerationSample(0.5, Eigen::Vector3d(1.0, 1.0, 1.0));
    const auto status = estimator.GetStatus();
    EXPECT_EQ(status[0].validSamples, 0u);
    EXPECT_FALSE(status[0].ready);
    EXPECT_DOUBLE_EQ(status[0].candidateTau, status[0].appliedTau);
}

TEST(OnlineTauEstimatorTest, LimitsAppliedTauRateAndFreezesWhenInactive) {
    auto config = TestConfig();
    config.warmupSamples = 1;
    config.maxRelativeStddev = 10.0;
    config.maxRmse = 10.0;
    config.applyTimeConstant = 0.001;
    config.maxApplyRate = 2.0;
    OnlineTauEstimator estimator(config, {{2.0, 2.0, 2.0}});
    estimator.SetActive(true, 0.0);
    estimator.RecordCommand(0.0, Eigen::Vector3d(5.0, 5.0, 14.81));
    estimator.AddAccelerationSample(0.01, Eigen::Vector3d::Zero());
    estimator.AddAccelerationSample(0.02, Eigen::Vector3d(1.0, 1.0, 1.0));

    const auto fitStatus = estimator.GetStatus();
    ASSERT_TRUE(fitStatus[0].ready);
    ASSERT_NE(fitStatus[0].candidateTau, fitStatus[0].appliedTau);

    const auto before = estimator.UpdateAppliedTau(0.02);
    const auto after = estimator.UpdateAppliedTau(0.12);
    EXPECT_LE(std::abs(after[0] - before[0]), 0.2 + 1.0e-12);

    estimator.SetActive(false, 0.13);
    const auto frozen = estimator.UpdateAppliedTau(1.0);
    EXPECT_DOUBLE_EQ(frozen[0], after[0]);
}
