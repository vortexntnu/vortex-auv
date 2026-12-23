#include <gtest/gtest.h>
#include <algorithm>

#include "vortex_autonomy/path_reference.hpp"

using namespace vortex::autonomy;  // NOLINT(build/namespaces)

TEST(PathReference, KeepsMovingAndStopsAtTheEnd) {
    const double dt = 0.05;
    PathReference p;
    p.start({{4, 0, 1}, {6, 1, 1}, {8, 1, 1}}, {0, 0, 1});
    std::vector<double> v;
    for (int k = 0; k < 1200; ++k) {
        const Vec3 before = p.at();
        v.push_back((p.step(dt, before) - before).norm() / dt);
    }
    EXPECT_LT((p.at() - Vec3(8, 1, 1)).norm(), 0.01);
    EXPECT_EQ(v.back(), 0);
    EXPECT_LT(*std::max_element(v.begin(), v.end()), 0.301);
    const auto stop = std::find(v.begin() + 60, v.end(), 0.0);
    // no stop at the corners
    EXPECT_GT(*std::min_element(v.begin() + 60, stop - 60), 0.2);
    EXPECT_LT((stop - v.begin()) * dt, 38);
}

TEST(PathReference, WaitsForTheVehicle) {
    PathReference p;
    p.start({{10, 0, 0}}, Vec3::Zero());
    for (int k = 0; k < 2000; ++k) {
        p.step(0.05, Vec3::Zero());
    }
    EXPECT_LT(p.at().x(), 1.3);
}

TEST(PathReference, NewPathKeepsTheSpeed) {
    PathReference p;
    p.start({{5, 0, 0}}, Vec3::Zero());
    for (int k = 0; k < 100; ++k) {
        p.step(0.05, p.at());
    }
    const Vec3 at = p.at();
    const double v = p.speed();
    p.start({{9, 0, 0}}, Vec3::Zero());
    EXPECT_LT((p.at() - at).norm(), 1e-9);
    EXPECT_NEAR(p.speed(), v, 1e-9);
}

TEST(PathReference, SlowsBesideTheLineButNeverStops) {
    const auto far = [](double side) {
        PathReference p;
        p.start({{50, 0, 0}}, Vec3::Zero());
        for (int k = 0; k < 400; ++k) {
            p.step(0.05, p.at() + Vec3(0, side, 0));
        }
        return p.at().x();
    };
    EXPECT_GT(far(0.1), 4.5);
    EXPECT_GT(far(0.35), 0.5);
    EXPECT_LT(far(0.35), 1.5);
}

TEST(SmoothReference, VelocityMatchesItsMotion) {
    SmoothReference r;
    r.start({{3, 0, 1, 0}, {3, 3, 1, 1.5}}, {0, 0, 1, 0});
    for (int k = 0; k < 1500; ++k) {
        const Vec3 before = r.pose().xyz();
        r.step(0.02, before);
        const Vec3 v = (r.pose().xyz() - before) / 0.02;
        ASSERT_LT((v - r.velocity()).norm(), 0.03);
        ASSERT_LT(std::abs(r.yaw_velocity()), 0.36);
        if (k == 1000) {
            EXPECT_GT(std::abs(r.pose().yaw), 0.5);
        }
    }
    EXPECT_LT((r.pose().xyz() - Vec3(3, 3, 1)).norm(), 0.03);
    EXPECT_NEAR(r.pose().yaw, 1.5, 0.02);
}
