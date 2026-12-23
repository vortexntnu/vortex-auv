#include "vortex_autonomy/bt.hpp"

#include <spdlog/fmt/fmt.h>

#include "vortex_autonomy/skills.hpp"

namespace vortex::autonomy {

Status Node::tick(Ctx& ctx) {
    if (!running()) {
        on_start(ctx);
    }
    status_ = update(ctx);
    if (!running()) {
        on_stop(ctx, false);
    }
    return *status_;
}

void Node::halt(Ctx& ctx) {
    if (running()) {
        on_stop(ctx, true);
    }
    status_.reset();
}

std::string Node::running_path() const {
    for (const auto* c : children()) {
        if (c->running()) {
            return name_ + " > " + c->running_path();
        }
    }
    return name_;
}

namespace {

class Action : public Node {
   public:
    Action(const std::string& name, Check fn)
        : Node(name), fn_(std::move(fn)) {}

   protected:
    Status update(Ctx& ctx) override {
        return fn_(ctx) ? Status::success : Status::failure;
    }

   private:
    Check fn_;
};

/** Runs children in order as long as they end with go_on. */
class InOrder : public Node {
   public:
    InOrder(const std::string& name, std::vector<NodePtr> kids, Status go_on)
        : Node(name), kids_(std::move(kids)), go_on_(go_on) {}

   protected:
    void on_start(Ctx&) override { i_ = 0; }
    Status update(Ctx& ctx) override {
        for (; i_ < kids_.size(); ++i_) {
            const Status s = kids_[i_]->tick(ctx);
            if (s != go_on_) {
                return s;
            }
        }
        return go_on_;
    }
    void on_stop(Ctx& ctx, bool) override {
        for (const auto& k : kids_) {
            k->halt(ctx);
        }
    }
    std::vector<const Node*> children() const override {
        std::vector<const Node*> out;
        for (const auto& k : kids_) {
            out.push_back(k.get());
        }
        return out;
    }

   private:
    std::vector<NodePtr> kids_;
    Status go_on_;
    size_t i_{0};
};

class Decorator : public Node {
   public:
    Decorator(const std::string& name, NodePtr child)
        : Node(name), child_(std::move(child)) {}

   protected:
    void on_stop(Ctx& ctx, bool) override {
        if (child_) {
            child_->halt(ctx);
        }
    }
    std::vector<const Node*> children() const override {
        return child_ ? std::vector<const Node*>{child_.get()}
                      : std::vector<const Node*>{};
    }

    NodePtr child_;
};

class ForceSuccess : public Decorator {
    using Decorator::Decorator;

   protected:
    Status update(Ctx& ctx) override {
        return child_->tick(ctx) == Status::running ? Status::running
                                                    : Status::success;
    }
};

class Timeout : public Decorator {
   public:
    Timeout(const std::string& name,
            NodePtr child,
            std::function<double(Ctx&)> seconds)
        : Decorator(name, std::move(child)), seconds_(std::move(seconds)) {}

   protected:
    void on_start(Ctx& ctx) override { t0_ = ctx.robot.now(); }
    Status update(Ctx& ctx) override {
        if (ctx.robot.now() - t0_ > seconds_(ctx)) {
            ctx.log("timeout: " + name());
            return Status::failure;
        }
        return child_->tick(ctx);
    }

   private:
    std::function<double(Ctx&)> seconds_;
    double t0_{0.0};
};

class Retry : public Decorator {
   public:
    Retry(const std::string& name, NodePtr child, int attempts)
        : Decorator(name, std::move(child)), attempts_(attempts) {}

   protected:
    void on_start(Ctx&) override { n_ = 0; }
    Status update(Ctx& ctx) override {
        const Status s = child_->tick(ctx);
        if (s == Status::failure && ++n_ < attempts_) {
            ctx.log(fmt::format("retry {}/{}: {}", n_, attempts_ - 1, name()));
            child_->halt(ctx);
            return Status::running;
        }
        return s;
    }

   private:
    int attempts_, n_{0};
};

class WaitUntil : public Node {
   public:
    WaitUntil(const std::string& name, Check done, double seconds)
        : Node(name), done_(std::move(done)), seconds_(seconds) {}

   protected:
    void on_start(Ctx& ctx) override { end_ = ctx.robot.now() + seconds_; }
    Status update(Ctx& ctx) override {
        if (!done_) {  // only waits
            return ctx.robot.now() >= end_ ? Status::success : Status::running;
        }
        if (done_(ctx)) {
            return Status::success;
        }
        return ctx.robot.now() > end_ ? Status::failure : Status::running;
    }

   private:
    Check done_;
    double seconds_, end_{0.0};
};

class RepeatWhile : public Decorator {
   public:
    RepeatWhile(const std::string& name, std::function<NodePtr(Ctx&)> body)
        : Decorator(name, nullptr), body_(std::move(body)) {}

   protected:
    void on_start(Ctx& ctx) override { child_ = body_(ctx); }
    Status update(Ctx& ctx) override {
        while (child_) {
            const Status s = child_->tick(ctx);
            if (s != Status::success) {
                return s;
            }
            child_ = body_(ctx);
        }
        return Status::success;
    }

   private:
    std::function<NodePtr(Ctx&)> body_;
};

}  // namespace

NodePtr action(const std::string& name, Check fn) {
    return std::make_shared<Action>(name, std::move(fn));
}

NodePtr sequence(const std::string& name, std::vector<NodePtr> children) {
    return std::make_shared<InOrder>(name, std::move(children),
                                     Status::success);
}

NodePtr selector(const std::string& name, std::vector<NodePtr> children) {
    return std::make_shared<InOrder>(name, std::move(children),
                                     Status::failure);
}

NodePtr force_success(const std::string& name, NodePtr child) {
    return std::make_shared<ForceSuccess>(name, std::move(child));
}

NodePtr timeout(const std::string& name,
                NodePtr child,
                std::function<double(Ctx&)> seconds) {
    return std::make_shared<Timeout>(name, std::move(child),
                                     std::move(seconds));
}

NodePtr retry(const std::string& name, NodePtr child, int attempts) {
    return std::make_shared<Retry>(name, std::move(child), attempts);
}

NodePtr wait(const std::string& name, double seconds) {
    return std::make_shared<WaitUntil>(name, nullptr, seconds);
}

NodePtr wait_until(const std::string& name, Check done, double seconds) {
    return std::make_shared<WaitUntil>(name, std::move(done), seconds);
}

NodePtr repeat_while(const std::string& name,
                     std::function<NodePtr(Ctx&)> body) {
    return std::make_shared<RepeatWhile>(name, std::move(body));
}

}  // namespace vortex::autonomy
