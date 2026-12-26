#include <gtest/gtest.h>

#include <fstream>

#include "vortex_mission/route.hpp"
#include "vortex_mission/world.hpp"

using namespace vortex::mission;  // NOLINT(build/namespaces)

namespace {

const auto file = YAML::LoadFile(PACKAGE_DIR "/config/robosub.yaml");
const Config cfg = parse_config(file);

std::vector<Seen> board_at(const Pose& at, int mirror) {
    std::vector<Seen> out;
    int id = 0;
    for (const auto& q : cfg.find_prop("torpedo")->parts) {
        const Vec3 p =
            at.compose({q.at.x(), mirror * q.at.y(), q.at.z(), 0}).xyz();
        const auto& c = *cfg.find_class(q.what);
        out.push_back({id++, c.name, c.kind, p, 1e-4, std::nullopt});
    }
    return out;
}

}  // namespace

TEST(Fit, FindsPoseEitherWayRound) {
    const Pose at{4, -2, 1.5, 0.6};
    for (const int mirror : {1, -1}) {
        const auto p =
            fit(*cfg.find_prop("torpedo"), board_at(at, mirror), 0.5);
        ASSERT_TRUE(p);
        for (const auto& q : p->parts) {
            const auto seen = board_at(at, mirror);
            const auto it =
                std::find_if(seen.begin(), seen.end(),
                             [&](const auto& s) { return s.track == q.track; });
            ASSERT_NE(it, seen.end());
            EXPECT_LT((q.pos - it->pos).norm(), 2e-3);
        }
    }
}

// two alike right above each other, one of them out of sight
TEST(Fit, TellsUpperFromLower) {
    const Pose at{4, -2, 1.5, 0.6};
    const auto& shape = *cfg.find_prop("torpedo");
    for (size_t hidden = 0; hidden < shape.parts.size(); ++hidden) {
        auto seen = board_at(at, 1);
        seen.erase(seen.begin() + static_cast<int64_t>(hidden));
        const auto p = fit(shape, seen, 0.5);
        ASSERT_TRUE(p);
        EXPECT_NEAR(p->pose.z, 1.5, 1e-3) << shape.parts[hidden].what;
    }
}

TEST(Fit, SeenBeatsAWrongShape) {
    const auto& shape = *cfg.find_prop("torpedo");
    auto seen = board_at({4, -2, 1.5, 0}, 1);
    for (auto& s : seen) {
        s.var = 1e-4;
        if (s.cls == "torpedo_large" && s.pos.y() > -2) {
            s.pos.y() += 0.10;  // someone measured it 10 cm wrong
        }
    }
    const auto p = fit(shape, seen, 0);
    ASSERT_TRUE(p);
    for (const auto& q : p->parts) {
        for (const auto& s : seen) {
            if (q.track == s.track) {
                EXPECT_LT((q.pos - s.pos).norm(), 0.061) << q.cls;
            }
        }
    }
}

TEST(Fit, NothingFromNothing) {
    EXPECT_FALSE(fit(*cfg.find_prop("torpedo"), {}, 0.0));
}

// the board can be edge on: staring from one spot must not go on for ever
TEST(Search, MovesOnWhenAViewShowsNothing) {
    World world(cfg, CourseMap{{{"torpedo", Pose{4, 0, 1.5, 0}}}}, {});
    Pose at{0, 0, 1.5, 0};
    int same = 0;
    for (int k = 0; k < 12; ++k) {
        const Pose next = world.next_view("torpedo", at).from;
        same = next.dist_xy(at) < 0.1 && std::abs(wrap(next.yaw - at.yaw)) < 0.1
                   ? same + 1
                   : 0;
        EXPECT_LE(same, 2);
        at = next;
        world.looked(at);
    }
}

TEST(Check, ReadsOurFileAndCatchesTypos) {
    EXPECT_TRUE(check(file).errors.empty());
    YAML::Node bad = YAML::Clone(file);
    bad["tasks"]["bins"]["prop"] = "bin";
    EXPECT_FALSE(check(bad).errors.empty());
    bad = YAML::Clone(file);
    bad["props"]["gate"]["sees_n"] = 3;
    EXPECT_FALSE(check(bad).errors.empty());
}

TEST(Premap, CatchesTypos) {
    const std::string path = testing::TempDir() + "/typo.yaml";
    std::ofstream(path) << "objects: {gaet: {position: [4, 0, 1]}}";
    EXPECT_THROW(load_premap(path, cfg), std::runtime_error);
}

// looked at properly where the board should be and saw nothing
TEST(Search, LooksAtABoardFromTheOtherSide) {
    World world(cfg, CourseMap{{{"torpedo", Pose{5, 0, 1.2, 0}}}}, {});
    const Pose here{2, 0, 1.2, 0};
    for (int k = 0; k < 3; ++k) {
        world.looked(here);
    }
    Pose from = here;
    for (int k = 0; k < 6; ++k) {
        from = world.next_view("torpedo", from).from;
        if (from.x > 5.5) {
            return;
        }
        world.looked(from);
        world.looked(from);
    }
    FAIL() << "never from behind";
}

// all three rows were seen, later detections make only one of them
TEST(Premap, KeepsWhatWasSeenBest) {
    World world(cfg, std::nullopt, {});
    double t = 0.0;
    const auto see = [&](const std::vector<Vec3>& red) {
        std::vector<Detection> dets;
        for (const auto& p : red) {
            for (const double y : {-1.5, 0.0, 1.5}) {
                dets.push_back({y == 0.0 ? "pole_red" : "pole_white",
                                p + Vec3(0, y, 0),
                                0.01 * Mat3::Identity(),
                                {}});
            }
        }
        for (int k = 0; k < 5; ++k) {
            world.add(dets, t += 0.1, {});
        }
    };
    see({{4, 0, 1}, {6, 0, 1}, {8, 0, 1}});
    ASSERT_EQ(world.props("slalom").size(), 3u);
    world.forget(world.props("slalom").back());
    world.forget(world.props("slalom").back());
    EXPECT_NEAR(world.learned().props.at(0).second.x, 6.0, 0.1);
}

// dropped the markers, the next prop is deeper
TEST(Route, OutOverALowObstacleBeforeGoingDown) {
    const std::vector<Obstacle> obs{{Vec2(0, 0), 1.5, 0.8}};
    const auto path = route({0, 0, 1.0, 0}, {6, 0, 1.4, 0}, obs);
    ASSERT_EQ(path.size(), 3u);
    EXPECT_NEAR(path[0].z, 0.8, 1e-9);
    EXPECT_NEAR(path[0].x, 0.0, 1e-9);
    EXPECT_NEAR(path[1].z, 0.8, 1e-9);
    EXPECT_GT(path[1].x, 1.5);
    EXPECT_NEAR(path[2].x, 6.0, 1e-9);
    // and the other way
    const auto back = route({6, 0, 1.4, 0}, {0, 0, 0.4, 0}, obs);
    ASSERT_EQ(back.size(), 2u);
    EXPECT_NEAR(back[0].z, 0.4, 1e-9);
    EXPECT_GT(back[0].x, 1.5);
    // too deep to be over it: round it, high enough: straight
    EXPECT_GT(route({-6, 0, 1.4, 0}, {6, 0, 1.4, 0}, obs).size(), 1u);
    EXPECT_EQ(route({-6, 0, 0.7, 0}, {6, 0, 0.7, 0}, obs).size(), 1u);
}

TEST(Premap, SavedAndPlacedAgainFromAnotherStart) {
    const std::string path = testing::TempDir() + "/premap.yaml";
    const Pose start{2, -1, 0, 0.4}, again{-3, 5, 0, 2.0};
    const CourseMap seen{
        {{"gate", Pose{5, 1, 1.2, 0.3}}, {"bins", Pose{9, -4, 2.1, -2.8}}}};
    save_premap(path, seen.to_start(start));
    const auto map = load_premap(path, cfg).from_start(again);
    ASSERT_EQ(map.props.size(), 2u);
    EXPECT_EQ(map.props[1].first, "bins");
    for (size_t i = 0; i < 2; ++i) {
        const Pose want = again.compose(start.to_local(seen.props[i].second));
        const Pose got = map.props[i].second;
        EXPECT_LT(got.dist_xy(want), 0.02);
        EXPECT_NEAR(got.z, seen.props[i].second.z, 0.01);
        EXPECT_NEAR(wrap(got.yaw - want.yaw), 0, 1e-3);
    }
}

// the slalom was moved to where the map has the torpedo board
TEST(Premap, SeenElsewhereOnTheCourseCounts) {
    World world(cfg,
                CourseMap{{{"slalom", Pose{5, 0, 1.2, 0}},
                           {"torpedo", Pose{25, 0, 1.2, 0}}}},
                {});
    for (int k = 0; k < 5; ++k) {
        std::vector<Detection> dets;
        for (const auto& [name, y] :
             {std::pair{"pole_red", 0.0}, {"pole_white", 1.5}}) {
            dets.push_back(
                {name, Vec3(26, y, 1.2), 0.01 * Mat3::Identity(), {}});
        }
        world.add(dets, 0.1 * k, Pose{22, 0, 1.2, 0});
    }
    EXPECT_FALSE(world.props("slalom").empty());
}
