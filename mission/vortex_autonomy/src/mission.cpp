#include "vortex_autonomy/mission.hpp"

#include <spdlog/fmt/fmt.h>
#include <algorithm>
#include <memory>
#include <utility>

#include "vortex_autonomy/tasks.hpp"

namespace vortex::autonomy {

namespace {

/** How much slower than planned moves really are (the moves measure it). */
double pace(const Ctx& ctx) {
    return ctx.bb.pace.value_or(1.0);
}

/** Time left for a task: without what the final tasks need. */
double left(const Ctx& ctx, const TaskConfig& t) {
    const auto& m = ctx.cfg.mission;
    return m.time_limit_s - (ctx.robot.now() - ctx.bb.t0) -
           (t.final ? 0.0 : m.reserve_s * pace(ctx));
}

/** Time to get there: budget_s is for the task itself, not the trip. */
double travel(const Ctx& ctx, const TaskConfig& t) {
    const auto g = ctx.world.area_guess(t.area);
    return g ? 1.3 * ctx.robot.pose().dist_xy(*g) / ctx.cfg.vehicle.speed : 0.0;
}

NodePtr task_node(const TaskConfig& t) {
    const auto& name = t.name;
    NodePtr body = templates().at(t.template_name).build(t);
    if (t.attempts > 1) {
        body = retry(name + " (retry)", body, t.attempts);
    }
    struct Start {
        double t{0.0}, travel{0.0};
    };
    const auto start = std::make_shared<Start>();

    const auto worth_starting = [t](Ctx& ctx) {
        const double have = left(ctx, t);
        const bool ok = have >= (t.min_s + travel(ctx, t)) * pace(ctx);
        if (!ok) {
            ctx.log(fmt::format("{}: skipped, {:.0f} s left", t.name, have));
        }
        return ok;
    };
    const auto begin = [start, t](Ctx& ctx) {
        *start = {ctx.robot.now(), travel(ctx, t)};
        ctx.log("=== " + t.name + ": start");
        return true;
    };
    const auto budget = [start, t](Ctx& ctx) {
        const double used = ctx.robot.now() - start->t;
        return std::min((t.budget_s + start->travel) * pace(ctx),
                        used + left(ctx, t));
    };
    const auto report = [name](bool ok) {
        return [name, ok](Ctx& ctx) {
            ctx.bb.results.emplace_back(name, ok);
            ctx.log(fmt::format("=== {}: {} at {:.0f} s", name,
                                ok ? "done" : "FAILED",
                                ctx.robot.now() - ctx.bb.t0));
            return true;
        };
    };
    return selector(name, {sequence(name + " run",
                                    {action(name + ": time?", worth_starting),
                                     action(name + ": begin", begin),
                                     timeout(name + " budget", body, budget),
                                     action(name + ": ok", report(true))}),
                           action(name + ": failed", report(false))});
}

NodePtr build(const MissionConfig& m) {
    std::vector<NodePtr> steps{
        force_success("dive", depth("dive", m.start_depth))};
    for (const auto& t : m.tasks) {
        steps.push_back(task_node(t));
    }
    return sequence("mission", steps);
}

}  // namespace

Mission::Mission(Robot& robot, const Config& cfg, std::optional<CourseMap> map)
    : cfg_(cfg),
      world_(cfg_),
      ctx_{robot, world_, cfg_},
      tree_(build(cfg_.mission)),
      map_(std::move(map)) {
    ctx_.bb.role = cfg_.mission.role;
}

Status Mission::step() {
    auto& robot = ctx_.robot;
    if (!started_) {
        started_ = true;
        ctx_.bb.t0 = robot.now();
        ctx_.bb.start = robot.pose();
        if (map_) {
            auto areas = map_->areas;
            for (auto& [name, p] : areas) {
                const double z = p.z;
                p = ctx_.bb.start.compose(map_->start.to_local(p)).with_z(z);
            }
            world_.set_prior(areas, ctx_.bb.start);
        }
    }
    for (const auto& [t, dets] : robot.poll_detections()) {
        world_.add(dets, t);
    }
    if (robot.now() >= next_fit_) {
        world_.refit_prior();
        next_fit_ = robot.now() + 1.0;
    }
    if (status_ == Status::running) {
        status_ = tree_->tick(ctx_);
    }
    return status_;
}

std::string Mission::summary() const {
    size_t done = 0;
    std::string failed;
    for (const auto& [name, ok] : ctx_.bb.results) {
        done += ok;
        failed += ok ? "" : (failed.empty() ? ", failed: " : ", ") + name;
    }
    for (size_t i = ctx_.bb.results.size(); i < cfg_.mission.tasks.size();
         ++i) {
        failed += (failed.empty() ? ", failed: " : ", ") +
                  cfg_.mission.tasks[i].name + " (not reached)";
    }
    return fmt::format("{} of {} tasks done{}", done, cfg_.mission.tasks.size(),
                       failed);
}

}  // namespace vortex::autonomy
