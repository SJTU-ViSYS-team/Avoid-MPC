#include "MpcBlockageRecovery.h"

#include <gtest/gtest.h>
#include <limits>

TEST(MpcBlockageRecovery, HalvesOnlyCollisionWeightAndRestoresBaseline) {
    std::vector<double> weights(22);
    for (std::size_t i = 0; i < weights.size(); ++i) {
        weights[i] = static_cast<double>(i + 1);
    }
    MpcBlockageRecovery recovery;
    recovery.Configure(weights, 0.1);
    EXPECT_FALSE(recovery.IsBlocked());
    EXPECT_EQ(recovery.Weights(), weights);
    EXPECT_FALSE(recovery.Update(0.5));

    ASSERT_TRUE(recovery.Update(0.09));
    EXPECT_TRUE(recovery.IsBlocked());
    auto reduced = weights;
    reduced.back() *= 0.5;
    EXPECT_EQ(recovery.Weights(), reduced);
    for (int cycle = 0; cycle < 100; ++cycle) {
        EXPECT_FALSE(recovery.Update(0.0));
        EXPECT_EQ(recovery.Weights(), reduced);
    }

    EXPECT_TRUE(recovery.Update(0.1));
    EXPECT_FALSE(recovery.IsBlocked());
    EXPECT_EQ(recovery.Weights(), weights);
    EXPECT_FALSE(recovery.Update(1.0));
    EXPECT_TRUE(recovery.Update(0.05));
    EXPECT_EQ(recovery.Weights(), reduced);
    EXPECT_TRUE(recovery.Reset());
    EXPECT_EQ(recovery.Weights(), weights);
    EXPECT_FALSE(recovery.Reset());
}

TEST(MpcBlockageRecovery, InvalidPredictionsPreserveCurrentState) {
    MpcBlockageRecovery recovery;
    recovery.Configure(std::vector<double>(22, 3.0), 0.2);
    for (bool blocked : {false, true}) {
        if (blocked) {
            ASSERT_TRUE(recovery.Update(0.1));
        }
        for (double delta : {std::numeric_limits<double>::quiet_NaN(),
                             std::numeric_limits<double>::infinity(), -1.0}) {
            EXPECT_FALSE(recovery.Update(delta));
            EXPECT_EQ(recovery.IsBlocked(), blocked);
            EXPECT_DOUBLE_EQ(recovery.Weights().back(), blocked ? 1.5 : 3.0);
        }
    }
}

TEST(MpcBlockageRecovery, RejectsInvalidConfiguration) {
    MpcBlockageRecovery recovery;
    EXPECT_THROW(recovery.Configure({}, 0.1), std::invalid_argument);
    for (double threshold : {0.0, -0.1, std::numeric_limits<double>::quiet_NaN(),
                             std::numeric_limits<double>::infinity()}) {
        EXPECT_THROW(recovery.Configure(std::vector<double>(22, 1.0), threshold),
                     std::invalid_argument);
    }
}
