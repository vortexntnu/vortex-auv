#ifndef MISSION__VORTEX_MISSION__MOCK__RUN_HPP_
#define MISSION__VORTEX_MISSION__MOCK__RUN_HPP_

#include <map>
#include <string>
#include <utility>
#include <vector>

#include "sim.hpp"

namespace vortex::mission::mock {

struct RunOptions {
    std::string profile{"robosub"};  // robosub, random, or a course file
    /** Mission file. Empty: robosub.yaml, written anew for other courses. */
    std::string config{};
    std::string tree{};  // behaviour tree (.xml), else the plain functions
    std::vector<std::string> tasks{};  // only these, empty: all
    bool map{true};
    double map_sigma{1.0};
    double map_turn_deg{5.0};
    /** The map comes from a lap by hand before the run, not from a drawing. */
    bool lap{false};
    /** Moved since the map was drawn: one prop this far, all, or a swap. */
    double moved_m{0.0};
    std::string moved{"one"};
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
    std::map<std::string, int> lost;        // points, by kind of element
    std::map<std::string, double> map_off;  // how wrong the map was [m]
    std::string crash;                      // what went wrong with the program
};

/** The package's own robosub.yaml. */
std::string default_config();

/** Throws when the mission or course file is wrong. */
RunResult run(uint32_t seed, const RunOptions& options);

/** One run per seed, on `jobs` threads. */
std::vector<RunResult> run_all(const std::vector<uint32_t>& seeds,
                               const RunOptions& options,
                               int jobs);

}  // namespace vortex::mission::mock

#endif  // MISSION__VORTEX_MISSION__MOCK__RUN_HPP_
