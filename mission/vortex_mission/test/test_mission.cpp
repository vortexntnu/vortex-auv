#include <gtest/gtest.h>
#include <cstdlib>
#include <fstream>

#include "run.hpp"
#include "vortex_mission/tasks.hpp"

using namespace vortex::mission;  // NOLINT(build/namespaces)

namespace {

mock::RunOptions options() {
    mock::RunOptions o;
    o.config = PACKAGE_DIR "/config/robosub.yaml";
    return o;
}

// the one in the README
void inspect(Pilot& p, const TaskConfig& t, Memory&) {
    p.find(t.prop);
    p.look_at([&] { return p.get(t.prop); });
    for (int k = 0; k < 4; ++k) {
        p.go([&] {
            const Pose c = p.get(t.prop).pose;    // where we think it is by now
            const Vec2 n = heading(k * kPi / 2);  // look this way
            const Vec2 at = c.xy() - t.get<double>("radius") * n;
            return Legs{{at.x(), at.y(), c.z, k * kPi / 2}};
        });
        p.wait(1.0);
    }
}

}  // namespace

TEST(Mission, ScoresOnARobosubCourse) {
    const auto r = mock::run(1, options());
    EXPECT_TRUE(r.finished);
    EXPECT_GT(r.score, 5000);
}

TEST(Mission, SameSeedSameRun) {
    EXPECT_EQ(mock::run(2, options()).score, mock::run(2, options()).score);
}

TEST(Mission, RunsOnlySomeTasks) {
    auto o = options();
    o.tasks = {"gate", "bins"};
    const auto r = mock::run(1, o);
    EXPECT_TRUE(r.finished);
    EXPECT_EQ(r.tasks.size(), 2u);
    // a hole in the list
    o.tasks = {"gate", "slalom", "torpedo", "octagon", "home"};
    EXPECT_EQ(mock::run(1, o).tasks.size(), 5u);
    o.tasks = {"gat"};
    EXPECT_THROW(mock::run(1, o), std::runtime_error);
}

TEST(Mission, RunsATaskOfYourOwn) {
    task_kinds()["inspect"] = {inspect, {"radius"}, {}};
    auto file = YAML::LoadFile(options().config);
    YAML::Node only;
    only["look"] = YAML::Load(
        "{run: inspect, prop: gate, points: 500, seconds: 60, radius: 2.5}");
    file["tasks"] = only;
    file["mission"].remove("time_pays_after");
    const std::string path = testing::TempDir() + "/inspect.yaml";
    std::ofstream(path) << file;
    auto o = options();
    o.config = path;
    const auto r = mock::run(1, o);
    ASSERT_EQ(r.tasks.size(), 1u);
    EXPECT_TRUE(r.tasks[0].second);
}

// a step runs the same whether a function or the tree calls it
TEST(Mission, HitsWithTheNoseDown) {
    auto o = options();
    o.sets = {"mock.nose_deg=-5"};  // 9 cm lower at the board
    int through = 0;
    for (const uint32_t seed : {1, 2, 3}) {
        for (const auto& p : mock::run(seed, o).points) {
            through += p.what.find("torpedo through") != std::string::npos;
        }
    }
    EXPECT_GE(through, 4);  // of 6
}

TEST(Tree, SameRunAsTheFunctions) {
    auto o = options();
    const auto a = mock::run(3, o);
    o.tree = PACKAGE_DIR "/trees/director.xml";
    const auto b = mock::run(3, o);
    EXPECT_EQ(a.score, b.score);
    EXPECT_EQ(a.time, b.time);
}

TEST(Tree, FourRowsAsWell) {
    setenv("MISSION_CONFIG", PACKAGE_DIR "/config/robosub.yaml", 1);
    mock::RunOptions o;
    o.profile = PACKAGE_DIR "/config/example_course.yaml";
    const auto a = mock::run(1, o);
    o.tree = PACKAGE_DIR "/trees/director.xml";
    EXPECT_EQ(mock::run(1, o).score, a.score);
}

// the gate task is cut off while it moves
TEST(Tree, StepsCanBeHaltedHalfway) {
    const std::string path = testing::TempDir() + "/halt.xml";
    std::ofstream(path) << R"(<root BTCPP_format="4"><BehaviorTree ID="T">
        <Sequence>
          <StartTask task="gate"/>
          <Repeat num_cycles="3"><ForceSuccess>
            <ReactiveSequence>
              <TimeLeft seconds="890"/>
              <RunTask/>
            </ReactiveSequence>
          </ForceSuccess></Repeat>
          <TaskDone/>
        </Sequence></BehaviorTree></root>)";
    auto o = options();
    o.tree = path;
    const auto r = mock::run(1, o);
    EXPECT_TRUE(r.finished);
    EXPECT_NEAR(r.time, 10.0, 1.0);
}

TEST(Tree, WrongFileIsToldBeforeMoving) {
    auto o = options();
    o.tree = testing::TempDir() + "/wrong.xml";
    std::ofstream(o.tree) << R"(<root BTCPP_format="4"><BehaviorTree ID="T">
        <Fnd/></BehaviorTree></root>)";
    EXPECT_ANY_THROW(mock::run(1, o));
}
