#include "los_guidance/lib/utils.hpp"
#include <gtest/gtest.h>

namespace vortex::guidance::los {

namespace {
types::GuidanceInputs make_inputs(const types::Point& position) {
    types::GuidanceInputs inputs;
    inputs.prev_point = types::Point{0.0, 0.0, 0.0};
    inputs.next_point = types::Point{10.0, 0.0, 2.0};
    inputs.current_position = position;
    return inputs;
}
}  // namespace

TEST(HasPassedWaypointTest, T01_before_waypoint_not_passed) {
    EXPECT_FALSE(utils::has_passed_waypoint(make_inputs({0.0, 0.0, 0.0})));
    EXPECT_FALSE(utils::has_passed_waypoint(make_inputs({9.5, 0.8, 1.9})));
}

TEST(HasPassedWaypointTest, T02_beyond_waypoint_passed) {
    EXPECT_TRUE(utils::has_passed_waypoint(make_inputs({10.5, 0.0, 2.1})));
    EXPECT_TRUE(utils::has_passed_waypoint(make_inputs({10.2, -0.8, 2.0})));
}

TEST(HasPassedWaypointTest, T03_at_waypoint_passed) {
    EXPECT_TRUE(utils::has_passed_waypoint(make_inputs({10.0, 0.0, 2.0})));
}

TEST(HasPassedWaypointTest, T04_zero_length_segment_not_passed) {
    types::GuidanceInputs inputs;
    inputs.prev_point = types::Point{1.0, 1.0, 1.0};
    inputs.next_point = types::Point{1.0, 1.0, 1.0};
    inputs.current_position = types::Point{2.0, 1.0, 1.0};
    EXPECT_FALSE(utils::has_passed_waypoint(inputs));
}

}  // namespace vortex::guidance::los
