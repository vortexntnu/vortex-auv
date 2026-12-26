#ifndef VORTEX_MISSION__MISSION_HPP_
#define VORTEX_MISSION__MISSION_HPP_

#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "vortex_mission/pilot.hpp"

namespace vortex::mission {

struct Report {
    bool finished{false};  // not cut off
    std::vector<std::pair<std::string, bool>> tasks;
    std::string text() const;
};

/** Keeps the books on the tasks and picks the next one. */
class Director {
   public:
    explicit Director(Pilot& pilot);

    /** Down to the depth where the mission starts. */
    void dive();
    /** Starts the most promising task, false when none is worth it. */
    bool pick();
    /** Starts this one. */
    void start(const std::string& name);
    /** How the one that was started went. */
    void ended(bool well, const std::string& why = "");

    /** Nobody knows where it is: search() first, not the task itself. */
    bool searching() const { return searching_; }
    /** Until it is found, or something else to do. */
    void search();
    const TaskConfig& task() const { return *current().task; }
    Memory& memory() { return current().memory; }
    Report report(bool finished) const;

   private:
    struct Item {
        const TaskConfig* task;
        double chance;
        Memory memory{};
        bool tried{false}, over{false};
        int failed{0};
        /** Not won and hardly worth another go. */
        bool lost() const { return !over && memory.done == 0 && chance < 0.2; }
    };
    Item& item(const std::string& name);
    const Item& current() const { return items_.at(current_); }
    Item& current() { return items_.at(current_); }
    bool known(const Item& i) const;
    bool silent(const Item& i) const;
    double search_s(const Item& i) const;
    void begin(Item& i);

    Pilot& pilot_;
    std::vector<Item> items_;
    size_t current_{0};
    bool searching_{false};
};

/** Runs the tasks the director picks until nothing is worth doing. */
Report run_mission(Pilot& pilot);

/** The same by a behaviour tree, see trees/. live: Groot2 can look on. */
Report run_tree(Pilot& pilot, const std::string& file, bool live = false);

}  // namespace vortex::mission

#endif  // VORTEX_MISSION__MISSION_HPP_
