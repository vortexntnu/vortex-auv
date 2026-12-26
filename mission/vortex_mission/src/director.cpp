#include "vortex_mission/director.hpp"

#include <algorithm>

namespace vortex::mission {

namespace {

struct Search {
    const std::vector<Job>& jobs;
    double speed, pay;
    std::vector<size_t> now{}, best{};
    double most{0.0};

    void go(const Vec2& here, double left, double value) {
        if (value > most) {
            most = value;
            best = now;
        }
        // shortcut: looks 7 tasks ahead, all orders; prune when a course has
        // more than about 9
        if (now.size() >= 7) {
            return;
        }
        for (size_t i = 0; i < jobs.size(); ++i) {
            const Job& j = jobs[i];
            const auto done = [&](size_t k) {
                return std::count(now.begin(), now.end(), k) > 0;
            };
            if (done(i) || (!now.empty() && jobs[now.back()].last) ||
                !std::all_of(j.after.begin(), j.after.end(), done)) {
                continue;
            }
            const double t = (j.at - here).norm() / speed + j.seconds;
            // the time is a guess: a bit too long may still work out
            const double fits =
                std::clamp(2 - t / std::max(left, 1.0), 0.0, 1.0);
            if (fits <= 0) {
                continue;
            }
            now.push_back(i);
            go(j.at, left - t,
               value + j.points * j.chance * fits - pay * std::min(t, left));
            now.pop_back();
        }
    }
};

}  // namespace

std::vector<size_t> plan(const std::vector<Job>& jobs,
                         const Vec2& here,
                         double time_left,
                         double speed,
                         double pay) {
    Search s{jobs, speed, pay};
    s.go(here, time_left, 0.0);
    return s.best;
}

}  // namespace vortex::mission
