#include <gtest/gtest.h>
#include <limits>
#include <stdexcept>
#include "vertical_hold/vertical_hold.hpp"

namespace vortex::guidance {

TEST(VerticalHoldTests, StartsOff) {
    VerticalHold hold(0.05);
    EXPECT_FALSE(hold.active());
    EXPECT_FALSE(hold.z_ref().has_value());
}

TEST(VerticalHoldTests, RejectsInvalidMaxAdjustStep) {
    EXPECT_THROW(VerticalHold(0.0), std::invalid_argument);
    EXPECT_THROW(VerticalHold(-1.0), std::invalid_argument);
}

TEST(VerticalHoldTests, DepthCapturesCurrentZ) {
    VerticalHold hold(0.05);
    EXPECT_FALSE(hold.request(HoldType::depth, true, 99.0, 2.5).has_value());
    ASSERT_TRUE(hold.z_ref().has_value());
    EXPECT_DOUBLE_EQ(*hold.z_ref(), 2.5);
}

TEST(VerticalHoldTests, DepthUsesSetpointWhenNotCapturing) {
    VerticalHold hold(0.05);
    EXPECT_FALSE(
        hold.request(HoldType::depth, false, 1.2, std::nullopt).has_value());
    EXPECT_DOUBLE_EQ(*hold.z_ref(), 1.2);
}

TEST(VerticalHoldTests, CaptureWithoutPoseIsRejectedAndStateKept) {
    VerticalHold hold(0.05);
    ASSERT_FALSE(hold.request(HoldType::depth, false, 1.0, std::nullopt));
    EXPECT_TRUE(hold.request(HoldType::depth, true, 0.0, std::nullopt));
    EXPECT_DOUBLE_EQ(*hold.z_ref(), 1.0);
}

TEST(VerticalHoldTests, NonFiniteSetpointIsRejected) {
    VerticalHold hold(0.05);
    EXPECT_TRUE(hold.request(HoldType::depth, false,
                             std::numeric_limits<double>::quiet_NaN(), 1.0));
    EXPECT_FALSE(hold.active());
}

TEST(VerticalHoldTests, AltitudeIsNotImplementedYet) {
    VerticalHold hold(0.05);
    EXPECT_TRUE(hold.request(HoldType::altitude, true, 1.0, 2.0));
    EXPECT_FALSE(hold.active());
}

TEST(VerticalHoldTests, OffClearsHold) {
    VerticalHold hold(0.05);
    hold.request(HoldType::depth, true, 0.0, 2.0);
    EXPECT_FALSE(hold.request(HoldType::off, true, 0.0, std::nullopt));
    EXPECT_FALSE(hold.active());
    EXPECT_FALSE(hold.z_ref().has_value());
}

TEST(VerticalHoldTests, AdjustMovesSetpointAndIsClamped) {
    VerticalHold hold(0.05);
    hold.request(HoldType::depth, true, 0.0, 2.0);
    hold.adjust(0.01);
    EXPECT_DOUBLE_EQ(*hold.z_ref(), 2.01);
    hold.adjust(10.0);
    EXPECT_DOUBLE_EQ(*hold.z_ref(), 2.06);
    hold.adjust(std::numeric_limits<double>::infinity());
    EXPECT_DOUBLE_EQ(*hold.z_ref(), 2.06);
}

TEST(VerticalHoldTests, AdjustIgnoredWhenOff) {
    VerticalHold hold(0.05);
    hold.adjust(0.01);
    EXPECT_FALSE(hold.active());
    EXPECT_DOUBLE_EQ(hold.state().setpoint, 0.0);
}

}  // namespace vortex::guidance
