#include "vortex_mission/mission.hpp"

#include <spdlog/fmt/fmt.h>
#include <algorithm>
#include <map>

#include "vortex_mission/director.hpp"
#include "vortex_mission/tasks.hpp"

namespace vortex::mission {

std::string Report::text() const {
    std::string out;
    for (const auto& [name, ok] : tasks) {
        out += fmt::format("{}{} {}", out.empty() ? "" : ", ", name,
                           ok ? "ok" : "FAILED");
    }
    return out;
}

Director::Director(Pilot& pilot) : pilot_(pilot) {
    for (const auto& t : pilot.cfg().tasks) {
        items_.push_back({&t, t.chance});
    }
}

Director::Item& Director::item(const std::string& name) {
    const auto it =
        std::find_if(items_.begin(), items_.end(),
                     [&](const auto& i) { return i.task->name == name; });
    if (it == items_.end()) {
        throw std::runtime_error("no task named " + name);
    }
    return *it;
}

/** With a random pinger only the one that is heard counts, until it is
 * done. Then the other is switched on. */
bool Director::silent(const Item& i) const {
    if (!pilot_.cfg().random_pinger || i.task->pinger.empty() ||
        pilot_.world().best({i.task->pinger})) {
        return false;
    }
    return std::any_of(items_.begin(), items_.end(), [&](const auto& o) {
        return !o.task->pinger.empty() && !o.over &&
               pilot_.world().best({o.task->pinger});
    });
}

bool Director::known(const Item& i) const {
    return pilot_.world().has_map(i.task->prop) ||
           !pilot_.world().props(i.task->prop).empty();
}

/** Seconds to find it. The down camera sees much less. */
double Director::search_s(const Item& i) const {
    return known(i)                                            ? 0
           : pilot_.cfg().find_prop(i.task->prop)->down_camera ? 90
                                                               : 45;
}

void Director::dive() {
    pilot_.start_task("start", 60.0);
    try {
        pilot_.depth(pilot_.cfg().start_depth);
    } catch (const Failed& e) {
        pilot_.log(fmt::format("start: {}", e.what()));
    }
}

bool Director::pick() {
    const Config& cfg = pilot_.cfg();
    std::vector<Job> jobs;
    std::vector<Item*> of;
    std::map<std::string, size_t> index;
    for (auto& i : items_) {
        if (i.over || silent(i)) {
            continue;
        }
        index[i.task->name] = jobs.size();
        of.push_back(&i);
        jobs.push_back({pilot_.world().guess(i.task->prop).xy(),
                        i.task->points * (1 - i.memory.done),
                        i.chance,
                        (i.task->seconds + search_s(i)) * pilot_.pace(),
                        {},
                        i.task->last});
    }
    for (size_t k = 0; k < jobs.size(); ++k) {
        for (const auto& a : of[k]->task->after) {
            // one that was tried is no longer waited for
            if (index.count(a) && !item(a).tried) {
                jobs[k].after.push_back(index[a]);
            }
        }
    }
    const double left =
        cfg.time_limit_s - (pilot_.now() - pilot_.started_at()) - 10.0;
    const double speed = cfg.vehicle.speed / pilot_.pace();
    // a bonus out of reach is no reason to leave something out
    const bool pays = std::all_of(
        cfg.time_pays_after.begin(), cfg.time_pays_after.end(),
        [&](const Names& group) {
            return std::any_of(
                group.begin(), group.end(),
                [&](const auto& name) { return !item(name).lost(); });
        });
    const double pay = pays ? cfg.points_per_minute / 60 : 0.01;
    auto order = plan(jobs, pilot_.here().xy(), left, speed, pay);
    if (order.empty()) {
        return false;
    }
    // first what we know the place of, more turns up on the way. Then
    // what the front camera can find, it sees the most
    std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        const auto rank = [&](size_t k) {
            return !jobs[k].after.empty() || jobs[k].last          ? 3
                   : known(*of[k])                                 ? 0
                   : cfg.find_prop(of[k]->task->prop)->down_camera ? 2
                                                                   : 1;
        };
        const auto key = [&](size_t k) {
            return std::tuple(rank(k) == 3, of[k]->failed, rank(k));
        };
        return key(a) < key(b);
    });
    Item& i = *of[order[0]];
    std::string line;
    for (const size_t k : order) {
        line += " " + of[k]->task->name;
    }
    pilot_.log("plan:" + line);
    begin(i);
    return true;
}

void Director::start(const std::string& name) {
    begin(item(name));
}

void Director::begin(Item& i) {
    current_ = static_cast<size_t>(&i - items_.data());
    searching_ = !known(i);
    if (searching_) {
        pilot_.start_task(i.task->name, 1.5 * search_s(i) * pilot_.pace());
        return;
    }
    const double trip =
        (pilot_.world().guess(i.task->prop).xy() - pilot_.here().xy()).norm() /
        pilot_.cfg().vehicle.speed * pilot_.pace();
    pilot_.start_task(i.task->name,
                      trip + 3 * i.task->seconds * pilot_.pace() + 30);
}

void Director::ended(bool well, const std::string& why) {
    Item& i = current();
    i.tried |= !searching_;
    if (!well) {
        i.chance *= 0.4;  // of another go
        ++i.failed;
        pilot_.log(fmt::format("{}: {}", i.task->name, why));
    } else if (!searching_) {
        i.over = true;
        pilot_.log(i.task->name + ": done");
    }
}

void Director::search() {
    std::vector<const Item*> missing;
    for (const auto& i : items_) {
        if (!i.over && !silent(i) && !known(i)) {
            missing.push_back(&i);
        }
    }
    // no idea where: anything that turns up on the way will do
    pilot_.find(task().prop, {.until = [&] {
                    return std::any_of(
                        missing.begin(), missing.end(),
                        [&](const Item* o) { return known(*o); });
                }});
}

Report Director::report(bool finished) const {
    Report out{finished, {}};
    for (const auto& i : items_) {
        out.tasks.emplace_back(i.task->name, i.over);
    }
    return out;
}

Report run_mission(Pilot& pilot) {
    Director director(pilot);
    try {
        director.dive();
        while (director.pick()) {
            try {
                if (director.searching()) {
                    director.search();
                } else {
                    task_kinds()
                        .at(director.task().run)
                        .function(pilot, director.task(), director.memory());
                }
                director.ended(true);
            } catch (const Failed& e) {
                director.ended(false, e.what());
            }
        }
        return director.report(true);
    } catch (const RunOver& e) {
        pilot.log(fmt::format("run over: {}", e.what()));
        return director.report(false);
    }
}

}  // namespace vortex::mission
