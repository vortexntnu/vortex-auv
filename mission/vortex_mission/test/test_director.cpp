#include <gtest/gtest.h>

#include "vortex_mission/director.hpp"

using vortex::mission::Job;
using vortex::mission::plan;
using Order = std::vector<size_t>;

// 0.3 m/s, and an unused second is worth 1 point
TEST(Director, NearestFirstAndHomeLast) {
    const std::vector<Job> jobs{{{9, 0}, 1000, 0.8, 30},
                                {{3, 0}, 1000, 0.8, 30},
                                {{12, 0}, 300, 0.8, 10, {}, true}};
    EXPECT_EQ(plan(jobs, {0, 0}, 900, 0.3, 1), (Order{1, 0, 2}));
}

TEST(Director, WaitsForWhatMustComeFirst) {
    const std::vector<Job> jobs{{{1, 0}, 1000, 0.8, 30, {1}},
                                {{5, 0}, 100, 0.8, 30}};
    EXPECT_EQ(plan(jobs, {0, 0}, 900, 0.3, 1), (Order{1, 0}));
}

TEST(Director, LeavesOutWhatIsNotWorthTheTime) {
    const std::vector<Job> jobs{{{3, 0}, 1000, 0.8, 30},
                                {{60, 0}, 100, 0.8, 30}};
    EXPECT_EQ(plan(jobs, {0, 0}, 900, 0.3, 1), (Order{0}));
}

TEST(Director, TakesTheBestWhenTimeIsShort) {
    const std::vector<Job> jobs{{{3, 0}, 300, 0.8, 30},
                                {{-3, 0}, 900, 0.8, 30}};
    EXPECT_EQ(plan(jobs, {0, 0}, 45, 0.3, 1), (Order{1}));
}
