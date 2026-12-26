#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/groot2_publisher.h>
#include <spdlog/fmt/fmt.h>
#include <boost/coroutine2/all.hpp>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "vortex_mission/mission.hpp"
#include "vortex_mission/tasks.hpp"

namespace vortex::mission {

namespace {

struct Shared {
    Pilot& pilot;
    Director director;
    std::string why;  // the last step that failed says
};

using Work = std::function<bool(Shared&)>;
using Coroutine = boost::coroutines2::coroutine<void>;

/** Runs a function that waits inside, a bit every tick. Halting it unwinds it
 * from where it is. */
class StepNode : public BT::StatefulActionNode {
   public:
    StepNode(const std::string& name,
             const BT::NodeConfig& config,
             Shared& shared,
             Work work)
        : StatefulActionNode(name, config),
          shared_(shared),
          work_(std::move(work)) {}

    BT::NodeStatus onStart() override {
        ok_ = false;
        run_.emplace(boost::coroutines2::protected_fixedsize_stack(1 << 20),
                     [this](Coroutine::push_type& yield) {
                         yield_ = &yield;
                         yield();
                         try {
                             ok_ = work_(shared_);
                         } catch (const Failed& e) {
                             shared_.why = e.what();
                         }
                     });
        return onRunning();
    }

    BT::NodeStatus onRunning() override {
        shared_.pilot.pause = [this] { (*yield_)(); };
        (*run_)();
        shared_.pilot.pause = nullptr;
        if (*run_) {
            return BT::NodeStatus::RUNNING;
        }
        run_.reset();
        return ok_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }

    void onHalted() override { run_.reset(); }

   private:
    Shared& shared_;
    Work work_;
    std::optional<Coroutine::pull_type> run_;
    Coroutine::push_type* yield_{nullptr};
    bool ok_{false};
};

void add_nodes(BT::BehaviorTreeFactory& factory, Shared& shared) {
    const auto add = [&](const std::string& name, const Work& work) {
        factory.registerBuilder<StepNode>(
            name, [&shared, work](const auto& n, const auto& config) {
                return std::make_unique<StepNode>(n, config, shared, work);
            });
    };
    for (const auto& [name, step] : steps()) {
        add(name, [step = step](Shared& s) {
            return step(s.pilot, s.director.task(), s.director.memory());
        });
    }
    // a task written as one function
    add("RunTask", [](Shared& s) {
        const auto& t = s.director.task();
        task_kinds().at(t.run).function(s.pilot, t, s.director.memory());
        return true;
    });
    add("Search", [](Shared& s) {
        s.director.search();
        return true;
    });
    add("Dive", [](Shared& s) {
        s.director.dive();
        return true;
    });

    const auto status = [](bool ok) {
        return ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    };
    factory.registerSimpleAction(
        "PickTask",
        [&shared, status](BT::TreeNode& node) {
            if (!shared.director.pick()) {
                return status(false);
            }
            node.setOutput("run", shared.director.searching()
                                      ? "search"
                                      : shared.director.task().run);
            return status(true);
        },
        {BT::OutputPort<std::string>("run")});
    factory.registerSimpleAction(
        "StartTask",
        [&shared, status](BT::TreeNode& node) {
            shared.director.start(node.getInput<std::string>("task").value());
            return status(true);
        },
        {BT::InputPort<std::string>("task")});
    factory.registerSimpleAction("TaskDone", [&shared, status](BT::TreeNode&) {
        shared.director.ended(true);
        return status(true);
    });
    factory.registerSimpleAction("TaskFailed",
                                 [&shared, status](BT::TreeNode&) {
                                     shared.director.ended(false, shared.why);
                                     return status(false);
                                 });
    factory.registerSimpleCondition(
        "TimeLeft",
        [&shared, status](BT::TreeNode& node) {
            const Pilot& p = shared.pilot;
            const double left =
                p.cfg().time_limit_s - (p.now() - p.started_at());
            return status(left > node.getInput<double>("seconds").value());
        },
        {BT::InputPort<double>("seconds")});
}

}  // namespace

Report run_tree(Pilot& pilot, const std::string& file, bool live) {
    Shared shared{pilot, Director(pilot), ""};
    BT::BehaviorTreeFactory factory;
    add_nodes(factory, shared);
    auto tree = factory.createTreeFromFile(
        std::filesystem::absolute(file));  // for a name without a folder
    std::unique_ptr<BT::Groot2Publisher> groot;
    if (live) {
        groot = std::make_unique<BT::Groot2Publisher>(tree);
    }
    try {
        while (tree.tickOnce() == BT::NodeStatus::RUNNING) {
            pilot.step();
        }
        return shared.director.report(true);
    } catch (const RunOver& e) {
        tree.haltTree();
        pilot.log(fmt::format("run over: {}", e.what()));
        return shared.director.report(false);
    }
}

}  // namespace vortex::mission
