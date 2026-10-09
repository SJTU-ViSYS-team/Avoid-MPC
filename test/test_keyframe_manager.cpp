#include "KeyframeManager.h"

#include <algorithm>
#include <gtest/gtest.h>
#include <stdexcept>

namespace {
Eigen::Matrix4d PoseAt(double x) {
    Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
    pose(0, 3) = x;
    return pose;
}

void Configure(KeyframeManager &manager, double threshold = 0.85) {
    manager.Configure(Eigen::Matrix4d::Identity(), 1.0, 0.75, 24.0, threshold);
}
}

TEST(KeyframeManagerTest, StartupCollectsFramesIgnoringThresholdUntilFull) {
    EXPECT_THROW(KeyframeManager(0), std::invalid_argument);
    KeyframeManager manager;
    Configure(manager, 0.0);
    EXPECT_EQ(manager.Size(), 0U);
    EXPECT_FALSE(manager.IsFull());
    EXPECT_THROW(manager.FrameAtAge(0), std::out_of_range);

    for (int capture = 0; capture < 10; ++capture) {
        std::vector<float> depth{static_cast<float>(capture + 1)};
        ASSERT_TRUE(manager.AddFrame(depth, PoseAt(12.0)));
        depth[0] = 99.0F;
        ASSERT_EQ(manager.Size(), static_cast<std::size_t>(capture + 1));
        EXPECT_EQ(manager.IsFull(), capture == 9);
    }
    for (std::size_t age = 0; age < manager.Size(); ++age) {
        EXPECT_EQ(manager.FrameAtAge(age).rawDepth,
                  (std::vector<float>{static_cast<float>(10 - age)}));
        EXPECT_TRUE(manager.FrameAtAge(age).Twb.isApprox(PoseAt(12.0)));
    }
    EXPECT_THROW(manager.FrameAtAge(10), std::out_of_range);
    // Threshold checks start on the next frame, including equality at zero.
    EXPECT_FALSE(manager.AddFrame({11.0F}, PoseAt(120.0)));
    EXPECT_EQ(manager.FrameAtAge(0).rawDepth, (std::vector<float>{10.0F}));
}

TEST(KeyframeManagerTest, AnyQueuedOverlapVetoesInsertionIncludingEquality) {
    for (const double threshold : {0.85, 1.0}) {
        SCOPED_TRACE(threshold);
        KeyframeManager manager(3);
        Configure(manager, threshold);
        ASSERT_TRUE(manager.AddFrame({1.0F}, PoseAt(0.0)));
        ASSERT_TRUE(manager.AddFrame({2.0F}, PoseAt(60.0)));
        ASSERT_TRUE(manager.AddFrame({3.0F}, PoseAt(120.0)));

        for (const double x : {0.0, 60.0, 120.0}) {
            EXPECT_FALSE(manager.AddFrame({99.0F}, PoseAt(x)));
            ASSERT_EQ(manager.Size(), 3U);
            EXPECT_EQ(manager.FrameAtAge(0).rawDepth,
                      (std::vector<float>{3.0F}));
            EXPECT_TRUE(manager.FrameAtAge(0).Twb.isApprox(PoseAt(120.0)));
            EXPECT_TRUE(manager.FrameAtAge(1).Twb.isApprox(PoseAt(60.0)));
            EXPECT_TRUE(manager.FrameAtAge(2).Twb.isApprox(PoseAt(0.0)));
        }
        EXPECT_TRUE(manager.AddFrame({4.0F}, PoseAt(180.0)));
        EXPECT_TRUE(manager.FrameAtAge(0).Twb.isApprox(PoseAt(180.0)));
    }
}

TEST(KeyframeManagerTest, RolloverEvictsOldestAndPreservesAgeOrder) {
    KeyframeManager manager(3);
    Configure(manager);
    for (int capture = 0; capture < 4; ++capture) {
        ASSERT_TRUE(manager.AddFrame({static_cast<float>(capture + 1)},
                                     PoseAt(60.0 * capture)));
        EXPECT_EQ(manager.Size(), static_cast<std::size_t>(std::min(capture + 1, 3)));
    }
    for (std::size_t age = 0; age < 3; ++age) {
        EXPECT_TRUE(manager.FrameAtAge(age).Twb.isApprox(
            PoseAt(60.0 * (3 - age))));
        EXPECT_EQ(manager.FrameAtAge(age).rawDepth,
                  (std::vector<float>{static_cast<float>(4 - age)}));
    }
    // A frame evicted from the deque no longer participates in comparisons.
    ASSERT_TRUE(manager.AddFrame({5.0F}, PoseAt(0.0)));
    EXPECT_EQ(manager.Size(), 3U);
    EXPECT_TRUE(manager.FrameAtAge(0).Twb.isApprox(PoseAt(0.0)));
    EXPECT_TRUE(manager.FrameAtAge(1).Twb.isApprox(PoseAt(180.0)));
    EXPECT_TRUE(manager.FrameAtAge(2).Twb.isApprox(PoseAt(120.0)));
}

TEST(KeyframeManagerTest, ResetAndReconfigureRestartTheWindow) {
    KeyframeManager manager(3);
    Configure(manager);
    ASSERT_TRUE(manager.AddFrame({1.0F}, PoseAt(0.0)));
    manager.Reset();
    EXPECT_EQ(manager.Size(), 0U);
    EXPECT_FALSE(manager.IsFull());
    ASSERT_TRUE(manager.AddFrame({2.0F}, PoseAt(60.0)));
    EXPECT_FALSE(manager.IsFull());
    EXPECT_EQ(manager.Size(), 1U);
    EXPECT_TRUE(manager.FrameAtAge(0).Twb.isApprox(PoseAt(60.0)));

    Configure(manager, 0.0);
    EXPECT_EQ(manager.Size(), 0U);
    EXPECT_FALSE(manager.IsFull());
    ASSERT_TRUE(manager.AddFrame({3.0F}, PoseAt(0.0)));
    ASSERT_TRUE(manager.AddFrame({3.0F}, PoseAt(0.0)));
    ASSERT_TRUE(manager.AddFrame({3.0F}, PoseAt(0.0)));
    EXPECT_TRUE(manager.IsFull());
    // Even disjoint FOVs have overlap equal to a zero threshold.
    EXPECT_FALSE(manager.AddFrame({4.0F}, PoseAt(60.0)));
    EXPECT_TRUE(manager.FrameAtAge(0).Twb.isApprox(PoseAt(0.0)));
}
