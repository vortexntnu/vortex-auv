#ifndef MISSION__VORTEX_AUTONOMY__MOCK__RUN_HPP_
#define MISSION__VORTEX_AUTONOMY__MOCK__RUN_HPP_

#include <map>
#include <string>
#include <utility>
#include <vector>

#include "sim.hpp"

namespace vortex::autonomy::mock {

struct RunOptions {
    std::string profile{"robosub"};  // robosub, random, or a course file
    /** Mission file. Empty: robosub.yaml, written anew for other courses. */
    std::string config{};
    bool map{true};
    double map_sigma{1.0};
    double difficulty{1.0};
    /** Changes to the mission file (moves.motion=path) or to the mock
     * (mock.miss=0.6). */
    std::vector<std::string> sets{};
    bool verbose{false};
    std::string plot{};  // write a picture (.svg) here
};

struct RunResult {
    uint32_t seed{0};
    int score{0};
    double share{0.0};  // of the possible points, without the time bonus
    double time{0.0};
    bool finished{false};
    double drift{0.0};
    std::vector<Point> points;
    std::vector<Collision> collisions;
    std::vector<std::pair<std::string, bool>> tasks;
    std::map<std::string, int> lost;  // points, by kind of element
    std::string crash;                // what went wrong with the program
};

/** The package's own robosub.yaml. */
std::string default_config();

/** Throws when the mission or course file is wrong. */
RunResult run(uint32_t seed, const RunOptions& options);

/** One run per seed, on `jobs` threads. */
std::vector<RunResult> run_all(const std::vector<uint32_t>& seeds,
                               const RunOptions& options,
                               int jobs);

}  // namespace vortex::autonomy::mock

#endif  // MISSION__VORTEX_AUTONOMY__MOCK__RUN_HPP_
