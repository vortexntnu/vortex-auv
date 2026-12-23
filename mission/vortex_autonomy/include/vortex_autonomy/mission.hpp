#ifndef VORTEX_AUTONOMY__MISSION_HPP_
#define VORTEX_AUTONOMY__MISSION_HPP_

#include <optional>
#include <string>

#include "vortex_autonomy/bt.hpp"
#include "vortex_autonomy/skills.hpp"

namespace vortex::autonomy {

/** Builds the mission tree from the config and runs it. Each task gets the same
 * wrapper: it only starts if there is time for it before the reserve kept for
 * the final tasks, it gets a time budget, and a failed task never stops the
 * mission (the next task runs). */
class Mission {
   public:
    /** robot must outlive the mission. */
    Mission(Robot& robot, const Config& cfg, std::optional<CourseMap> map);
    Mission(const Mission&) = delete;
    Mission& operator=(const Mission&) = delete;

    Status step();

    Ctx& ctx() { return ctx_; }
    const Ctx& ctx() const { return ctx_; }
    const Node& tree() const { return *tree_; }
    /** One line: how many tasks were done, and which were not. */
    std::string summary() const;

   private:
    const Config cfg_;
    World world_;
    Ctx ctx_;
    NodePtr tree_;
    std::optional<CourseMap> map_;
    bool started_{false};
    double next_fit_{0.0};
    Status status_{Status::running};
};

}  // namespace vortex::autonomy

#endif  // VORTEX_AUTONOMY__MISSION_HPP_
