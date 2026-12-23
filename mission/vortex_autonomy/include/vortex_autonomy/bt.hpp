#ifndef VORTEX_AUTONOMY__BT_HPP_
#define VORTEX_AUTONOMY__BT_HPP_

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

/** A small behavior tree: enough to read in one sitting. Trees are built by the
 * functions at the end of this file, e.g. sequence("name", {a, b}). */
namespace vortex::autonomy {

struct Ctx;

enum class Status { running, success, failure };

class Node {
   public:
    explicit Node(std::string name) : name_(std::move(name)) {}
    virtual ~Node() = default;

    Status tick(Ctx& ctx);
    /** Stop a running node (its parent no longer needs it). */
    void halt(Ctx& ctx);

    const std::string& name() const { return name_; }
    bool running() const { return status_ == Status::running; }
    /** Names from this node down to the deepest running one, for logs. */
    std::string running_path() const;

   protected:
    virtual void on_start(Ctx&) {}
    virtual Status update(Ctx& ctx) = 0;
    /** halted: stopped from outside, not done. */
    virtual void on_stop(Ctx&, bool /*halted*/) {}
    virtual std::vector<const Node*> children() const { return {}; }

   private:
    std::string name_;
    std::optional<Status> status_;  // nullopt: not started
};

using NodePtr = std::shared_ptr<Node>;

using Check = std::function<bool(Ctx&)>;

/** Calls fn once: true is success, false is failure. */
NodePtr action(const std::string& name, Check fn);

/** Children in order; fails on the first failure. */
NodePtr sequence(const std::string& name, std::vector<NodePtr> children);

/** Tries children in order; succeeds on the first success. */
NodePtr selector(const std::string& name, std::vector<NodePtr> children);

/** Success whatever the child ends with. */
NodePtr force_success(const std::string& name, NodePtr child);

/** Fails the child after seconds(ctx), which is asked again all the time. */
NodePtr timeout(const std::string& name,
                NodePtr child,
                std::function<double(Ctx&)> seconds);

/** Runs the child again after a failure, up to attempts times in total. */
NodePtr retry(const std::string& name, NodePtr child, int attempts);

NodePtr wait(const std::string& name, double seconds);

/** Success as soon as done(ctx), failure after seconds. */
NodePtr wait_until(const std::string& name, Check done, double seconds);

/** Builds and runs body(ctx) again and again until it returns nullptr
 * (success) or one of them fails (failure). For plans that depend on what has
 * been seen, e.g. how many rows are left. */
NodePtr repeat_while(const std::string& name,
                     std::function<NodePtr(Ctx&)> body);

}  // namespace vortex::autonomy

#endif  // VORTEX_AUTONOMY__BT_HPP_
