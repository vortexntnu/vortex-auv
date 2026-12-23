#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <iterator>

#include "run.hpp"
#include "vortex_autonomy/skills.hpp"
#include "vortex_autonomy/tasks.hpp"

using namespace vortex::autonomy;  // NOLINT(build/namespaces)

namespace {

const char kPackage[] = PACKAGE_DIR;
const char kMission[] = PACKAGE_DIR "/config/robosub.yaml";

std::string read(const std::string& path) {
    std::ifstream f(path);
    return {std::istreambuf_iterator<char>(f), {}};
}

// The example in the README.
NodePtr hover(const TaskConfig& t) {
    const auto over = t.settings["over"].as<std::string>();
    const auto z = t.settings["depth"].as<double>();
    const auto seconds = t.settings["seconds"].as<double>();
    const Pick seen = [over](Ctx& ctx) -> TrackPtr {
        const auto found = ctx.world.get(over);
        return found.empty() ? nullptr : found[0];
    };
    const auto above = [seen, z](Ctx& ctx) -> Legs {
        const auto it = seen(ctx);
        if (!it) {
            return {};  // nowhere to go: the move fails
        }
        return {{it->pos.x(), it->pos.y(), z, ctx.robot.pose().yaw}};
    };
    return sequence(t.name, {find(t.name + ": find", t.area, {over}),
                             measure(t.name + ": measure", seen),
                             go_to(t.name + ": above", above),
                             wait(t.name + ": wait", seconds)});
}

}  // namespace

TEST(Check, FindsMistakes) {
    EXPECT_TRUE(check(YAML::LoadFile(kMission)).errors.empty());
    for (const auto& [key, value] : {std::pair{"template", "row"},
                                     {"area", "slalm"},
                                     {"centre", "pole_rd"},
                                     {"gapp", "1.5"}}) {
        auto bad = YAML::LoadFile(kMission);
        bad["mission"]["tasks"][1][key] = value;
        EXPECT_EQ(check(bad).errors.size(), 1u) << key;
        EXPECT_THROW(parse_config(bad), std::runtime_error);
    }
    auto bad = YAML::LoadFile(kMission);
    bad["mission"]["tasks"][1].remove("gap");
    ASSERT_EQ(check(bad).errors.size(), 1u);
    EXPECT_NE(check(bad).errors[0].find("gap is missing"), std::string::npos);
}

TEST(Check, SaysWhichNumberIsMissing) {
    auto bad = YAML::LoadFile(kMission);
    bad["vehicle"].remove("speed");
    try {
        parse_config(bad);
        FAIL();
    } catch (const std::runtime_error& e) {
        EXPECT_NE(std::string(e.what()).find("vehicle: speed is missing"),
                  std::string::npos)
            << e.what();
    }
}

TEST(Mission, ExampleCourse) {
    mock::RunOptions o;
    o.profile = std::string(kPackage) + "/config/example_course.yaml";
    const auto r = mock::run(1, o);
    EXPECT_TRUE(r.finished);
    for (const auto& [task, ok] : r.tasks) {
        EXPECT_TRUE(ok) << task;
    }
}

// Changes when the mission, the mock or the config does: then look at a batch
// of runs, and write the new score here.
TEST(Mission, SameSeedSameRun) {
    mock::RunOptions o;
    o.config = kMission;
    EXPECT_EQ(mock::run(0, o).score, 8175);
}

TEST(Mission, ReadmeBlock) {
    const auto readme = read(std::string(kPackage) + "/README.md");
    const size_t a = readme.find("```cpp\n") + 7;
    const auto code = readme.substr(a, readme.find("```", a) - a);
    ASSERT_GT(code.size(), 100u);
    EXPECT_NE(read(__FILE__).find(code), std::string::npos)
        << "the example in the README is not the one tested here";

    templates()["hover"] = {{"area", "over", "depth", "seconds"}, {}, hover};
    auto file = YAML::LoadFile(kMission);
    YAML::Node tasks;
    tasks.push_back(file["mission"]["tasks"][0]);
    tasks.push_back(
        YAML::Load("{name: hover, template: hover, area: octagon, "
                   "over: octagon, depth: 0.8, seconds: 3, "
                   "budget_s: 150}"));
    file["mission"]["tasks"] = tasks;
    mock::RunOptions o;
    o.config = (std::filesystem::temp_directory_path() /
                ("hover_" + std::to_string(::getpid()) + ".yaml"))
                   .string();
    std::ofstream(o.config) << file;
    const auto r = mock::run(4, o);
    std::filesystem::remove(o.config);
    EXPECT_EQ(r.tasks, (std::vector<std::pair<std::string, bool>>{
                           {"gate", true}, {"hover", true}}));
}

TEST(Mock, PostsSwayAroundTheirPlace) {
    mock::Rng rng(1);
    mock::Rows rows("slalom", {5, 0, 0, 0}, 3, 1.5, {2, 2}, 0, 2.1, "divider",
                    rng);
    const auto rest = rows.posts;
    double far = 0.0;
    for (double t = 0; t < 40; t += 0.1) {
        rows.swing(t, 0.2, 8.0, rng);
        for (size_t i = 0; i < rest.size(); ++i) {
            far = std::max(far, std::hypot(rows.posts[i].x - rest[i].x,
                                           rows.posts[i].y - rest[i].y));
            EXPECT_EQ(rows.objs[i]->pose.x, rows.posts[i].x);
        }
    }
    EXPECT_GT(far, 0.19);
    EXPECT_LT(far, 0.2001);
}

// The first numbers of Python's random.Random(42).
TEST(Mock, RandomNumbersAreTheSameEverywhere) {
    mock::Rng rng(42);
    EXPECT_DOUBLE_EQ(rng.random(), 0.6394267984578837);
    EXPECT_DOUBLE_EQ(rng.random(), 0.025010755222666936);
}
