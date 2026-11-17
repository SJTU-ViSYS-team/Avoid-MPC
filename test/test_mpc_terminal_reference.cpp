#include "MpcTerminalReference.h"
#include <gtest/gtest.h>

TEST(MpcTerminalReference, ReferencePreservesTerminalPositionVelocityAcceleration) {
    const std::vector<double> ref{24, 1.5, 1.2, 0.4, -0.2, 0, 0.1, 0, 0};
    EXPECT_EQ(MpcTerminalReference(ref, "reference", 2, 1, 24), ref);
    const std::vector<double> stopped{24, 1.5, 1.2, 0, 0, 0, 0, 0, 0};
    EXPECT_EQ(MpcTerminalReference(stopped, "reference", 2, 1, 25), stopped);
}

TEST(MpcTerminalReference, ForwardRetainsProgressBias) {
    const std::vector<double> ref{5, 1.5, 1.2, 2, 0, 0, 0, 0, 0};
    const auto target = MpcTerminalReference(ref, "forward", 2, 1, 4);
    EXPECT_DOUBLE_EQ(target[0], 6);
    EXPECT_DOUBLE_EQ(target[1], 0);
    EXPECT_DOUBLE_EQ(target[2], 1.2);
}
