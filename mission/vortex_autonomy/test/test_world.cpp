#include <gtest/gtest.h>

#include "vortex_autonomy/world.hpp"

using namespace vortex::autonomy;  // NOLINT(build/namespaces)

namespace {

class WorldTest : public ::testing::Test {
   protected:
    void see(const std::string& cls, const Vec3& at) {
        for (int k = 0; k < 6; ++k) {
            world.add({{cls, at, Mat3::Identity() * 0.01, std::nullopt}},
                      k * 0.2);
        }
    }
    const Config cfg = parse_config(
        YAML::LoadFile(std::string(PACKAGE_DIR) + "/config/robosub.yaml"));
    World world{cfg};
};

}  // namespace

TEST_F(WorldTest, UnreadLabelsDoNotOutvoteAReadOne) {
    see("bin_search_rescue", {3, 0, 2});
    Track& tr = *world.tracks().at(0);
    std::vector<std::string> seen(26, "bin_unknown");
    world.recount(tr, seen);
    EXPECT_EQ(tr.cls, "bin_search_rescue");
    seen.back() = "bin_survey_repair";
    world.recount(tr, seen);
    EXPECT_EQ(tr.cls, "bin_survey_repair");
}

TEST_F(WorldTest, DirectionOfAnOpeningWhoseSignsSayNothing) {
    const Pose robot{0, 0, 1, 0};
    world.set_prior({{"gate", {5, 5, 1, rad(60)}}}, {});
    see("gate_search_rescue", {4.5, 5.5, 1});
    const Track& tr = *world.tracks().at(0);
    // one sign: as on the map
    EXPECT_NEAR(world.direction(tr, robot), rad(60), 0.1);
    // two: across the line between them
    see("gate_survey_repair", {5.5, 4.5, 1});
    EXPECT_NEAR(std::sin(world.direction(tr, robot) - rad(45)), 0, 0.05);
}
