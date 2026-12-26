#ifndef VORTEX_MISSION__TASKS_HPP_
#define VORTEX_MISSION__TASKS_HPP_

#include <map>
#include <string>

#include "vortex_mission/pilot.hpp"

namespace vortex::mission {

/** A task: what to do, with its settings from the mission file. */
using TaskFunction = void (*)(Pilot&, const TaskConfig&, Memory&);

struct TaskKind {
    TaskFunction function;
    Names needs, may;  // settings
};

/** One step of a task, for a behaviour tree. False: no. Throws Failed as well.
 */
using Step = bool (*)(Pilot&, const TaskConfig&, Memory&);
std::map<std::string, Step>& steps();

/** Every task a mission file can name. Add yours at the end of tasks.cpp. */
std::map<std::string, TaskKind>& task_kinds();

}  // namespace vortex::mission

#endif  // VORTEX_MISSION__TASKS_HPP_
