#ifndef VORTEX_AUTONOMY__TASKS_HPP_
#define VORTEX_AUTONOMY__TASKS_HPP_

#include <functional>
#include <map>
#include <string>
#include <vector>

#include "vortex_autonomy/bt.hpp"
#include "vortex_autonomy/config.hpp"

/** Task templates: short recipes made of skills. A template gets its settings
 * from the mission file (classes, area, tool, order...). New tasks should
 * mostly be new settings; a new template is only needed for a new kind of
 * interaction. Class names may contain {role}. */
namespace vortex::autonomy {

struct Template {
    std::vector<std::string> needs;  // settings it cannot do without
    std::vector<std::string> may;    // and those it may have
    std::function<NodePtr(const TaskConfig&)> build;
};

/** Name in the mission file -> template. Add your own here. */
std::map<std::string, Template>& templates();

}  // namespace vortex::autonomy

#endif  // VORTEX_AUTONOMY__TASKS_HPP_
