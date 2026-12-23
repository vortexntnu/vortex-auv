#include <gtest/gtest.h>
#include <string>
#include <utility>
#include <vector>

#include "vortex_autonomy/skills.hpp"

using namespace vortex::autonomy;  // NOLINT(build/namespaces)

namespace {

/** Is at once where it is told to go. */
class InstantRobot : public Robot {
   public:
    double now() const override { return t; }
    Pose pose() const override { return at; }
    std::optional<Pose> reference() const override { return at; }
    void go_to(const std::vector<Pose>& legs,
               double,
               double,
               double,
               double) override {
        at = legs.back();
    }
    NavState nav_state() const override { return NavState::succeeded; }
    size_t nav_index() const override { return 0; }
    void cancel() override {}
    bool actuate(const std::string&) override {
        ++used;
        return true;
    }
    std::vector<std::pair<double, std::vector<Detection>>> poll_detections()
        override {
        return {};
    }
    void log(const std::string&) override {}

    double t{0.0};
    Pose at{0, 0, 1, 0};
    int used{0};
};

class UseTool : public ::testing::Test {
   protected:
    void see_bin() {
        world.add({{"bin_search_rescue",
                    {2, 0, 2},
                    Mat3::Identity() * 0.01,
                    std::nullopt}},
                  robot.t);
    }
    Status drop(bool in_view) {
        for (int k = 0; k < 5; ++k, robot.t += 0.2) {
            see_bin();
        }
        const auto node = use_tool(
            "drop",
            [](Ctx& c) -> TrackPtr {
                const auto found = c.world.get("bin_search_rescue");
                return found.empty() ? nullptr : found[0];
            },
            "dropper",
            [](Ctx&, const Track& tr) {
                return ToolTarget{tr.pos - Vec3(0, 0, 0.6), 0.0};
            });
        Status st = Status::running;
        for (; st == Status::running && robot.t < 60; robot.t += 0.2) {
            if (in_view) {
                see_bin();
            }
            st = node->tick(ctx);
        }
        return st;
    }
    const Config cfg = parse_config(
        YAML::LoadFile(std::string(PACKAGE_DIR) + "/config/robosub.yaml"));
    World world{cfg};
    InstantRobot robot;
    Ctx ctx{robot, world, cfg};
};

}  // namespace

TEST_F(UseTool, DropsOnWhatItSees) {
    EXPECT_EQ(drop(true), Status::success);
    EXPECT_EQ(robot.used, 1);
}

TEST_F(UseTool, NeverDropsOnWhatIsNotThere) {
    EXPECT_EQ(drop(false), Status::failure);
    EXPECT_EQ(robot.used, 0);
    EXPECT_TRUE(world.tracks().empty());
}
