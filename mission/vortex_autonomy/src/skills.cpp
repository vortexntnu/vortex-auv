#include "vortex_autonomy/skills.hpp"

#include <spdlog/fmt/fmt.h>
#include <algorithm>
#include <array>
#include <memory>

#include "vortex_autonomy/route.hpp"

namespace vortex::autonomy {

std::string Ctx::with_role(std::string name) const {
    const std::string mark = "{role}";
    for (size_t i; (i = name.find(mark)) != std::string::npos;) {
        name.replace(i, mark.size(), bb.role);
    }
    return name;
}

std::vector<std::string> Ctx::with_role(std::vector<std::string> names) const {
    for (auto& n : names) {
        n = with_role(n);
    }
    return names;
}

Vec2 normal_toward(const Track& tr, const Ctx& ctx) {
    const Pose robot = ctx.robot.pose();
    const Vec2 n = heading(ctx.world.direction(tr, robot));
    return n.dot(tr.pos.head<2>() - robot.xy()) < 0 ? Vec2(-n) : n;
}

namespace {

double clamp_depth(double z, const Config& cfg) {
    return z == kSurface ? 0.0
                         : std::min(std::max(z, cfg.vehicle.min_depth),
                                    cfg.vehicle.max_depth);
}

// --------------------------------------------------------------------- moves
class GoTo : public Node {
   public:
    GoTo(const std::string& name,
         std::function<Legs(Ctx&)> target,
         GoToOptions options)
        : Node(name), opt_(std::move(options)), target_(std::move(target)) {}

   protected:
    virtual Legs target(Ctx& ctx) { return target_(ctx); }
    /** The move is done; is what it was for? */
    virtual bool verify(Ctx&) { return true; }

    void on_start(Ctx& ctx) override {
        backing_until_.reset();
        const Legs legs = clamped(ctx);
        legs_.clear();
        if (legs.empty()) {
            return;
        }
        send(ctx, legs, 0);
        t0_ = ctx.robot.now();
        nominal_ = left(ctx, 0).path / ctx.cfg.vehicle.speed + 5.0;
        t_best_ = t0_;
        next_check_ = t0_ + 1.0;
    }

    Status update(Ctx& ctx) override {
        const double now = ctx.robot.now();
        if (legs_.empty()) {
            ctx.log(name() + ": no target");
            return Status::failure;
        }
        const NavState nav = ctx.robot.nav_state();
        if (backing_until_) {  // out the way we came, then this move has failed
            return nav != NavState::running || now > *backing_until_
                       ? Status::failure
                       : Status::running;
        }
        if (opt_.enough && opt_.enough(ctx)) {
            return Status::success;
        }
        const Pose at = ctx.robot.pose();
        auto& trail = ctx.bb.trail;
        if (trail.empty() || trail.back().dist(at) > 0.1) {
            trail.push_back(at);
            if (trail.size() > 50) {
                trail.pop_front();
            }
        }
        if (nav == NavState::succeeded) {
            // how much slower than its cruise speed the vehicle really moves;
            // task budgets use it
            const double k = (now - t0_ - opt_.hold) / nominal_;
            auto& pace = ctx.bb.pace;
            pace = std::max(1.0, pace ? 0.7 * *pace + 0.3 * k : k);
            return verify(ctx) ? Status::success : Status::failure;
        }
        if (nav != NavState::running) {
            ctx.log(name() + ": move failed");
            return Status::failure;
        }
        if (stuck(ctx)) {
            ctx.log(name() + ": move failed (no progress)");
            return back_out(ctx, at);
        }
        if (now >= next_check_) {
            next_check_ = now + 1.0;
            retarget(ctx);
        }
        return Status::running;
    }

    void on_stop(Ctx& ctx, bool halted) override {
        if (halted) {
            ctx.robot.cancel();
        }
    }

    /** Which of legs_ the vehicle is on. */
    size_t leg(const Ctx& ctx) const {
        return leg_of_[std::min(ctx.robot.nav_index(), leg_of_.size() - 1)];
    }

    GoToOptions opt_;
    Legs legs_;  // what target() asked for

   private:
    struct Left {
        size_t index;
        double path, turn;  // metres along the legs, and heading [rad]
    };

    Legs clamped(Ctx& ctx) {
        Legs legs = target(ctx);
        for (auto& p : legs) {
            p.z = clamp_depth(p.z, ctx.cfg);
        }
        return legs;
    }

    /** Send legs[first:], routed around obstacles from where we are. */
    void send(Ctx& ctx, const Legs& legs, size_t first) {
        const auto obs = obstacles(ctx.world, ctx.cfg, ctx.robot.pose());
        Pose at = ctx.robot.pose();
        sent_.clear();
        leg_of_.clear();
        for (size_t i = first; i < legs.size(); ++i) {
            const bool straight = opt_.free_last && i + 1 == legs.size();
            for (const auto& p :
                 straight ? Legs{legs[i]} : route(at, legs[i], obs)) {
                sent_.push_back(p);
                leg_of_.push_back(i);
            }
            at = legs[i];
        }
        legs_ = legs;
        best_.reset();
        const auto& v = ctx.cfg.vehicle;
        ctx.robot.go_to(sent_, opt_.tol.value_or(v.pos_tol),
                        opt_.yaw_tol.value_or(v.yaw_tol), opt_.hold,
                        ctx.cfg.moves.pass_tol_m);
    }

    /** What is left of the move. */
    Left left(const Ctx& ctx, size_t index) const {
        Pose at = ctx.robot.pose();
        const size_t first = std::min(index, sent_.size() - 1);
        Left out{index, 0.0, std::abs(wrap(sent_[first].yaw - at.yaw))};
        for (size_t i = first; i < sent_.size(); ++i) {
            out.path += at.dist(sent_[i]);
            at = sent_[i];
        }
        return out;
    }

    /** No progress for a while. Not a guessed duration: a slow vehicle that
     * still gets closer is fine, a fast one that stands still is not. */
    bool stuck(const Ctx& ctx) {
        const Left now = left(ctx, ctx.robot.nav_index());
        if (!best_ || now.index != best_->index) {
            best_ = now;
            t_best_ = ctx.robot.now();
        } else if (now.path < 0.95 * best_->path - 0.005 ||
                   now.turn < 0.95 * best_->turn - 0.005) {
            best_->path = std::min(best_->path, now.path);
            best_->turn = std::min(best_->turn, now.turn);
            t_best_ = ctx.robot.now();
        }
        return ctx.robot.now() - t_best_ > ctx.cfg.vehicle.stuck_s + opt_.hold;
    }

    void retarget(Ctx& ctx) {
        const Legs fresh = clamped(ctx);
        if (fresh.empty() || fresh.size() != legs_.size()) {
            return;
        }
        const size_t first = leg(ctx);
        for (size_t i = first; i < fresh.size(); ++i) {
            if (fresh[i].dist(legs_[i]) > opt_.retarget_m ||
                std::abs(wrap(fresh[i].yaw - legs_[i].yaw)) > 0.15) {
                send(ctx, fresh, first);
                return;
            }
        }
    }

    /** Something may hold us: the way we came was free, so go back along it. */
    Status back_out(Ctx& ctx, const Pose& at) {
        auto& trail = ctx.bb.trail;
        Legs way;
        while (!trail.empty() && at.dist(way.empty() ? at : way.back()) <
                                     ctx.cfg.moves.back_out_m) {
            way.push_back(trail.back().with_yaw(at.yaw));
            trail.pop_back();
        }
        if (way.empty()) {
            return Status::failure;
        }
        Legs some;
        for (size_t i = 0; i < way.size(); i += 3) {
            some.push_back(way[i]);
        }
        some.push_back(way.back());
        ctx.robot.go_to(some, 0.2, 0.3, 0.0, 0.2);
        backing_until_ = ctx.robot.now() + ctx.cfg.moves.back_out_s;
        return Status::running;
    }

    std::function<Legs(Ctx&)> target_;
    Legs sent_;                   // with the ways around obstacles
    std::vector<size_t> leg_of_;  // for each pose sent: which of legs_
    double t0_{0.0}, nominal_{1.0}, t_best_{0.0}, next_check_{0.0};
    std::optional<Left> best_;
    std::optional<double> backing_until_;
};

class CrossPlane : public GoTo {
   public:
    CrossPlane(const std::string& name,
               std::function<std::optional<Plane>(Ctx&)> pick,
               CrossOptions options)
        // tol: done means the hull is clear of the plane, not just near the
        // last point
        : GoTo(name,
               nullptr,
               {.tol = 0.1, .retarget_m = 0.2, .free_last = true}),
          pick_(std::move(pick)),
          cross_(std::move(options)) {
        opt_.enough = [this](Ctx& ctx) { return through(ctx); };
    }

   protected:
    void on_start(Ctx& ctx) override {
        dir_.reset();
        around_ = 0.0;
        GoTo::on_start(ctx);
    }

    Legs target(Ctx& ctx) override {
        const auto plane = pick_(ctx);
        if (!plane) {
            return {};
        }
        const Vec2 c = plane->centre.head<2>();
        Vec2 n = plane->normal;
        const Vec2 r = ctx.robot.pose().xy();
        if (!dir_) {
            if (cross_.toward_start) {
                if (n.dot(ctx.bb.start.xy() - c) < 0) {
                    n = -n;
                }
                if (n.dot(r - c) > 0) {  // already past the plane: go around
                    around_ = right_of(n).dot(r - c) > 0 ? 1.0 : -1.0;
                }
            } else if (n.dot(c - r) < 0) {
                n = -n;
            }
            dir_ = n;
        } else if (n.dot(*dir_) < 0) {
            n = -n;
        }
        const auto& m = ctx.cfg.moves;
        const double z = cross_.depth ? cross_.depth(ctx) : plane->centre.z();
        const double before = cross_.before.value_or(m.line_up_m);
        const double after = cross_.after.value_or(m.pass_after_m);
        const double yaw = std::atan2(n.y(), n.x());
        end_ = c + n * after;
        // Aim a bit further on, so the waypoint manager does not brake at the
        // plane. The smooth path needs none, and it would end too near the next
        // row.
        const double beyond = after + (m.smooth_path ? 0.0 : m.run_out_m);
        const auto at = [&](const Vec2& p, double way) {
            return Pose{p.x(), p.y(), z, way};
        };
        Legs legs{at(c - n * before, yaw), at(c + n * beyond, yaw)};
        if (around_ != 0.0) {
            const Vec2 side = right_of(n) * around_ * (cross_.span + 1.0);
            const double back = std::atan2(-n.y(), -n.x());
            legs.insert(legs.begin(), {at(c + side + n * beyond, back),
                                       at(c + side - n * before, back)});
        }
        return legs;
    }

    bool verify(Ctx& ctx) override {
        const auto plane = pick_(ctx);
        if (!plane) {
            return true;
        }
        const Vec2 n =
            plane->normal.dot(*dir_) > 0 ? plane->normal : -plane->normal;
        if (n.dot(ctx.robot.pose().xy() - plane->centre.head<2>()) > 0.0) {
            return true;
        }
        // the plane turned out to be somewhere else
        ctx.log(name() + ": not through");
        return false;
    }

   private:
    /** Far enough past the plane: the next move takes over. */
    bool through(const Ctx& ctx) const {
        return leg(ctx) + 1 == legs_.size() &&
               dir_->dot(ctx.robot.pose().xy() - end_) > -0.1;
    }

    std::function<std::optional<Plane>(Ctx&)> pick_;
    CrossOptions cross_;
    std::optional<Vec2> dir_;
    Vec2 end_{Vec2::Zero()};
    double around_{0.0};  // 0: no detour, else side: +1 right, -1 left
};

class Spin : public Node {
   public:
    Spin(const std::string& name, double turns)
        : Node(name), steps_(static_cast<int>(std::nearbyint(turns * 3))) {}

   protected:
    void on_start(Ctx&) override {
        done_ = 0;
        move_.reset();
    }
    Status update(Ctx& ctx) override {
        while (done_ < steps_) {
            if (!move_) {
                const double yaw = wrap(ctx.robot.pose().yaw + rad(120));
                move_ = turn(name() + " step", [yaw](Ctx&) { return yaw; });
            }
            const Status s = move_->tick(ctx);
            if (s == Status::running) {
                return s;
            }
            move_.reset();
            if (s == Status::failure) {
                return s;
            }
            ++done_;
        }
        return Status::success;
    }
    void on_stop(Ctx& ctx, bool) override {
        if (move_) {
            move_->halt(ctx);
        }
    }

   private:
    int steps_, done_{0};
    NodePtr move_;
};

// -------------------------------------------------------------------- search
/** Where to look at an object from: in front of it, or above it. */
Pose view_pose(const Track& tr, const Pose& robot, const Config& cfg) {
    const auto& c = *cfg.find_class(tr.cls);
    const Pose at = tr.pose();
    if (c.down_camera) {
        return {at.x, at.y, at.z - cfg.vehicle.view_altitude, robot.yaw};
    }
    Vec2 n = heading(tr.yaw ? at.yaw : robot.bearing_to(at));
    if (n.dot(at.xy() - robot.xy()) < 0) {
        n = -n;
    }
    const Vec2 p = at.xy() - n * c.view_distance;
    Pose view{p.x(), p.y(), at.z, 0.0};
    view.yaw = view.bearing_to(at);
    return view;
}

class Find : public Node {
   public:
    Find(const std::string& name,
         const std::string& area,
         std::vector<std::string> classes,
         Check found)
        : Node(name),
          area_(area),
          classes_(std::move(classes)),
          found_(std::move(found)) {
        if (!found_) {
            found_ = [this](Ctx& ctx) {
                return !ctx.world.get_any(ctx.with_role(classes_)).empty();
            };
        }
    }

   protected:
    void on_start(Ctx& ctx) override {
        points_.clear();
        if (!found_(ctx)) {
            const Legs plan = search_points(ctx);
            points_.assign(plan.begin(), plan.end());
        }
        // looks at the spot itself first, only then around it
        const size_t circle = ctx.cfg.search.circle_deg.size();
        around_ = points_.size() > circle ? circle : 0;
        move_.reset();
    }

    Status update(Ctx& ctx) override {
        if (found_(ctx)) {
            return Status::success;
        }
        while (true) {
            if (!move_) {
                if ((points_.empty() || points_.size() == around_) &&
                    !ctx.world.map_wrong(area_)) {
                    if (ctx.world.distrust_map(area_)) {
                        ctx.log(name() +
                                ": not where the map says, using what was "
                                "seen elsewhere");
                    }
                    if (found_(ctx)) {
                        return Status::success;
                    }
                }
                if (points_.empty()) {
                    ctx.log(name() + ": not found");
                    return Status::failure;
                }
                const Pose p = points_.front();
                points_.pop_front();
                move_ = go_to(name() + " look", [p](Ctx&) { return Legs{p}; },
                              {.tol = 0.5, .yaw_tol = 0.3, .hold = 1.0});
            }
            if (move_->tick(ctx) == Status::running) {
                return Status::running;
            }
            move_.reset();  // reached or failed: next look point
        }
    }

    void on_stop(Ctx& ctx, bool) override {
        if (move_) {
            move_->halt(ctx);
            move_.reset();
        }
    }

   private:
    Legs search_points(Ctx& ctx) const {
        const auto& s = ctx.cfg.search;
        const Pose r = ctx.robot.pose();
        const auto& c = *ctx.cfg.find_class(ctx.with_role(classes_[0]));
        const Pose guess = ctx.world.area_guess(area_).value_or(
            r.compose({s.no_map_ahead_m, 0, 0, 0}));
        const double far = r.dist_xy(guess);
        const double way = far > 0.5 ? r.bearing_to(guess) : r.yaw;
        Legs out;
        if (c.down_camera) {
            const Pose over{guess.x, guess.y,
                            guess.z - ctx.cfg.vehicle.view_altitude, way};
            out.push_back(over);
            const std::array<Vec2, 4> sides{Vec2(1, 0), Vec2(0, 1), Vec2(-1, 0),
                                            Vec2(0, -1)};
            Vec2 at = Vec2::Zero();
            int k = 0;
            for (int n = 1; static_cast<int>(out.size()) < s.down_points; ++n) {
                for (int twice = 0; twice < 2; ++twice, ++k) {
                    at += sides[k % 4] * n * s.down_spacing_m;
                    out.push_back(
                        over.compose({at.x(), at.y(), 0, 0}).with_yaw(way));
                }
            }
            return out;
        }
        const double d = c.view_distance + s.front_extra_m;
        Pose base{guess.x - d * std::cos(way), guess.y - d * std::sin(way),
                  guess.z, way};
        if (far < d) {  // already close: look from here
            base = {r.x, r.y, guess.z, way};
        }
        out.push_back(base);
        for (const double a : s.sweep_deg) {
            out.push_back(base.with_yaw(wrap(way + rad(a))));
        }
        for (const double k : s.circle_deg) {
            const double a = way + kPi + rad(k);
            Pose p{guess.x + d * std::cos(a), guess.y + d * std::sin(a),
                   guess.z, 0};
            p.yaw = p.bearing_to(guess);
            out.push_back(p);
        }
        return out;
    }

    std::string area_;
    std::vector<std::string> classes_;
    Check found_;
    std::deque<Pose> points_;
    size_t around_{0};  // this many points left: the spot itself is searched
    NodePtr move_;
};

// --------------------------------------------------------------------- tools
class Actuate : public Node {
   public:
    Actuate(const std::string& name, const std::string& tool)
        : Node(name), tool_(tool) {}

   protected:
    Status update(Ctx& ctx) override {
        const bool ok = ctx.robot.actuate(tool_);
        ctx.log(name() + ": " + tool_ + (ok ? " ok" : " FAILED"));
        return ok ? Status::success : Status::failure;
    }

   private:
    std::string tool_;
};

using Target = std::function<ToolTarget(Ctx&, const Track&)>;

/** Vehicle pose for using the tool on a target at `at`. */
Pose tool_goal(Ctx& ctx,
               Track tr,
               const Vec3& at,
               const std::string& tool,
               const Target& target) {
    const auto& t = ctx.cfg.vehicle.tools.at(tool);
    tr.pos = at;
    ToolTarget goal = target(ctx, tr);
    // it sinks on the way
    goal.at.z() -= t.sink * (goal.at - at).squaredNorm();
    return pose_at(goal.at, goal.yaw)
        .compose({-t.offset.x(), -t.offset.y(), -t.offset.z(), 0.0});
}

/** Would its camera have it in the picture, not just at the edge, from p? */
bool well_in_view(const Ctx& ctx, const Track& tr, const Pose& p) {
    const bool down = ctx.cfg.find_class(tr.cls)->down_camera;
    const auto& cam = down ? ctx.cfg.vehicle.down : ctx.cfg.vehicle.front;
    const Vec3 q = p.to_local(pose_at(tr.pos)).xyz() - cam.offset;
    const double ahead = down ? q.z() : q.x();
    const double side = std::atan2(std::abs(q.y()), ahead);
    const double up = std::atan2(std::abs(down ? q.x() : q.z()), ahead);
    return side < 0.8 * cam.hfov / 2 && up < 0.8 * cam.vfov / 2;
}

/**
 * Stand still, look, follow, act.
 *
 * 1. aim_look_s of new detections from right here. Their median is the target:
 *    older views from further away no longer count. They also say what it is:
 *    something else than asked for, and the aim fails. From then on the target
 *    is the median of the last aim_look_s, because the odometry drifts while
 *    the vehicle aims. Out of view, the last one stays. Nothing seen at all:
 *    it is not there, and the aim fails.
 * 2. Go where that puts the tool, plus the error the controller settles with
 *    (its reference minus the vehicle, averaged). The reference is compared,
 *    not the goal, so a slow reference filter is not mistaken for an error.
 * 3. Act when the tool points at the target and the vehicle is nearly still.
 *    What counts as "at" starts at aim_miss_m and opens up to what the target
 *    has room for. Not there after aim_max_s: fail, so the caller can back off
 *    and line up again.
 */
class Aim : public Node {
   public:
    Aim(const std::string& name,
        Pick pick,
        const std::string& tool,
        Target target)
        : Node(name),
          pick_(std::move(pick)),
          tool_(tool),
          target_(std::move(target)) {}

   protected:
    void on_start(Ctx& ctx) override {
        t0_ = ctx.robot.now();
        locked_ = false;
        errors_.clear();
    }

    Status update(Ctx& ctx) override {
        const auto tr = pick_(ctx);
        const auto& m = ctx.cfg.moves;
        const double now = ctx.robot.now();
        const Pose r = ctx.robot.pose();
        if (!locked_) {
            if (!tr || !lock(ctx, *tr)) {
                return Status::failure;
            }
            t_last_ = now;
            last_ = r;
            return Status::running;
        }
        follow(ctx, tr);
        if (const auto ref = ctx.robot.reference()) {
            while (!errors_.empty() &&
                   now - errors_.front().first >= kAverageS) {
                errors_.pop_front();
            }
            errors_.emplace_back(now, ref->xyz() - r.xyz());
        }
        if (now - t_sent_ > kAverageS && !errors_.empty()) {
            Vec3 e = Vec3::Zero();
            for (const auto& [t, d] : errors_) {
                e += d;
            }
            e /= static_cast<double>(errors_.size());
            t_sent_ = now;
            if ((e - correction_).norm() > 0.005 || moved_) {
                send(ctx, e.cwiseMax(-0.1).cwiseMin(0.1));
            }
        } else if (moved_ && now - t_moved_ > 1.0) {
            send(ctx, correction_);
        }
        const double dt = now - t_last_;
        const double speed = dt > 0 ? r.dist(last_) / dt : 1.0;
        if (dt > 0.4) {
            t_last_ = now;
            last_ = r;
        }
        const double radius = tr ? ctx.cfg.find_class(tr->cls)->radius : 0.0;
        const double room =
            radius > 0.0
                ? radius - ctx.cfg.vehicle.tools.at(tool_).radius - 0.01
                : 0.05;
        const double k = std::min(1.0, (now - t0_) / m.aim_max_s);
        const double off = miss(ctx, r);
        if (speed < 0.05 &&
            off < m.aim_miss_m + k * std::max(0.0, room - m.aim_miss_m)) {
            ctx.log(fmt::format(
                "{}: aimed {:.1f} cm off after {:.0f} s, vehicle at "
                "({:.3f},{:.3f},{:.3f},{:.1f})",
                name(), off * 100, now - t0_, r.x, r.y, r.z, deg(r.yaw)));
            return Status::success;
        }
        if (k >= 1.0) {
            ctx.log(fmt::format("{}: still {:.1f} cm off", name(), off * 100));
            return Status::failure;
        }
        return Status::running;
    }

   private:
    static constexpr double kAverageS = 3.0;  // it sways, only the mean counts
    static constexpr size_t kEnough = 8;      // detections for a median

    /** False when, seen from here, it is not there or not the target. */
    bool lock(Ctx& ctx, Track& tr) {
        const double look = ctx.cfg.moves.aim_look_s;
        const double waited = ctx.robot.now() - t0_;
        std::vector<Vec3> seen;
        std::vector<std::string> classes;
        for (const auto& q : tr.recent) {
            if (q.t >= t0_) {
                seen.push_back(q.pos);
                classes.push_back(q.cls);
            }
        }
        const bool enough = seen.size() >= kEnough;
        if (waited < look || (!enough && waited < 3 * look)) {
            return true;
        }
        if (seen.empty()) {
            ctx.log(name() + ": nothing to see here, forgetting this " +
                    tr.cls);
            ctx.world.forget(tr);
            return false;
        }
        if (enough) {
            const std::string was = tr.cls;
            ctx.world.recount(tr, classes);
            if (pick_(ctx).get() != &tr) {
                ctx.log(name() + ": from here it is a " + tr.cls + ", not a " +
                        was);
                return false;
            }
        }
        at_ = enough ? median(seen) : tr.pos;
        goal_ = tool_goal(ctx, tr, at_, tool_, target_);
        locked_ = true;
        ctx.bb.aim = at_;
        ctx.log(fmt::format(
            "{}: locked on ({:.3f},{:.3f},{:.3f}) from {} detections", name(),
            at_.x(), at_.y(), at_.z(), seen.size()));
        t0_ = t_sent_ = ctx.robot.now();
        send(ctx, Vec3::Zero());
        return true;
    }

    void follow(Ctx& ctx, const TrackPtr& tr) {
        std::vector<Vec3> seen;
        if (tr) {
            for (const auto& q : tr->recent) {
                if (ctx.robot.now() - q.t < ctx.cfg.moves.aim_look_s) {
                    seen.push_back(q.pos);
                }
            }
        }
        if (seen.size() < kEnough) {
            return;
        }
        const Vec3 at = median(seen);
        goal_ = pose_at(goal_.xyz() + at - at_, goal_.yaw);
        at_ = at;
        ctx.bb.aim = at_;
        moved_ = (goal_.xyz() - asked_).norm() > 0.01;
    }

    void send(Ctx& ctx, const Vec3& correction) {
        correction_ = correction;
        moved_ = false;
        t_moved_ = ctx.robot.now();
        asked_ = goal_.xyz();
        ctx.robot.go_to({pose_at(asked_ + correction, goal_.yaw)}, 0.03, 0.05,
                        ctx.cfg.moves.aim_max_s, ctx.cfg.moves.pass_tol_m);
    }

    /** How far beside the target the tool would hit, acting from pose r. */
    double miss(const Ctx& ctx, const Pose& r) const {
        const auto& t = ctx.cfg.vehicle.tools.at(tool_);
        const Vec3 axis = -t.line_up.normalized();  // the way it acts
        Vec3 d = r.to_local(pose_at(at_)).xyz() - t.offset;
        d.z() -= t.sink * d.dot(axis) * d.dot(axis);
        return (d - axis * d.dot(axis)).norm();
    }

    Pick pick_;
    std::string tool_;
    Target target_;

    bool locked_{false};
    Vec3 at_{Vec3::Zero()};          // the target
    Pose goal_;                      // for the vehicle, without the correction
    Vec3 asked_{Vec3::Zero()};       // the goal when it was last sent
    Vec3 correction_{Vec3::Zero()};  // and the correction added to it
    bool moved_{false};              // the goal has moved since
    std::deque<std::pair<double, Vec3>> errors_;  // reference - vehicle
    double t0_{0.0}, t_sent_{0.0}, t_moved_{0.0}, t_last_{0.0};
    Pose last_;
};

}  // namespace

NodePtr go_to(const std::string& name,
              std::function<Legs(Ctx&)> target,
              GoToOptions options) {
    return std::make_shared<GoTo>(name, std::move(target), std::move(options));
}

NodePtr depth(const std::string& name, double z, GoToOptions options) {
    return go_to(
        name, [z](Ctx& ctx) { return Legs{ctx.robot.pose().with_z(z)}; },
        std::move(options));
}

NodePtr turn(const std::string& name, std::function<double(Ctx&)> yaw) {
    return go_to(name, [yaw = std::move(yaw)](Ctx& ctx) {
        return Legs{ctx.robot.pose().with_yaw(yaw(ctx))};
    });
}

NodePtr spin(const std::string& name, double turns) {
    return std::make_shared<Spin>(name, turns);
}

NodePtr find(const std::string& name,
             const std::string& area,
             std::vector<std::string> classes,
             Check found) {
    return std::make_shared<Find>(name, area, std::move(classes),
                                  std::move(found));
}

NodePtr measure(const std::string& name, Pick pick, MeasureOptions options) {
    const auto view = [pick, options](Ctx& ctx) -> Legs {
        const auto tr = pick(ctx);
        if (!tr) {
            return {};
        }
        const Pose r = ctx.robot.pose(), at = tr->pose();
        if (r.dist_xy(at) < options.stay_m) {
            return {{r.x, r.y, at.z, r.bearing_to(at)}};
        }
        return {view_pose(*tr, r, ctx.cfg)};
    };
    const Check settled = [pick](Ctx& ctx) {
        const auto tr = pick(ctx);
        return tr && tr->std() < ctx.cfg.world.measure_std_m;
    };
    GoToOptions move{.tol = 0.4, .yaw_tol = 0.2};
    if (options.flow) {
        // settled already, seen just now, and from no further than the view
        // point
        move.enough = [pick, settled, options](Ctx& ctx) {
            const auto tr = pick(ctx);
            if (!tr || !settled(ctx) || tr->recent.empty()) {
                return false;
            }
            const double near =
                std::max(ctx.cfg.find_class(tr->cls)->view_distance,
                         options.stay_m) +
                0.4;
            return ctx.robot.pose().dist_xy(tr->pose()) < near &&
                   ctx.robot.now() - tr->recent.back().t < 1.0;
        };
    }
    return sequence(
        name,
        {go_to(name + ": view", view, move),
         force_success(name + ": settle",
                       wait_until(name + ": std", settled, options.seconds))});
}

NodePtr cross_plane(const std::string& name,
                    std::function<std::optional<Plane>(Ctx&)> pick,
                    CrossOptions options) {
    return std::make_shared<CrossPlane>(name, std::move(pick),
                                        std::move(options));
}

NodePtr use_tool(const std::string& name,
                 Pick pick,
                 const std::string& tool,
                 Target target) {
    const auto legs = [pick, tool, target](Ctx& ctx) -> Legs {
        const auto tr = pick(ctx);
        if (!tr) {
            return {};
        }
        const Pose final = tool_goal(ctx, *tr, tr->pos, tool, target);
        const Pose back =
            final.compose(pose_at(ctx.cfg.vehicle.tools.at(tool).line_up));
        // Aim looks from where this ends: as near as the camera can see it
        return well_in_view(ctx, *tr, final) ? Legs{back, final} : Legs{back};
    };
    return sequence(name,
                    {go_to(name + ": line up", legs,
                           {.tol = 0.1, .yaw_tol = 0.08, .retarget_m = 0.05}),
                     wait(name + ": settle", 2.0),
                     std::make_shared<Aim>(name + ": aim", pick, tool, target),
                     std::make_shared<Actuate>(name + ": fire", tool)});
}

NodePtr look_ahead(const std::string& name,
                   std::function<Pose(Ctx&)> ahead,
                   Check found) {
    // Worked out once: asked again on the way it would keep moving ahead of us.
    struct Plan {
        Pose here, there;
    };
    const auto at = std::make_shared<Plan>();
    const auto look = [&](const std::string& side, double by) {
        return sequence(name + ": " + side,
                        {turn(name + ": turn " + side,
                              [at, by](Ctx&) { return at->there.yaw + by; }),
                         action(name + ": seen?", found)});
    };
    return selector(
        name, {action(name + ": seen", found),
               sequence(name + ": look",
                        {action(name + ": plan",
                                [at, ahead](Ctx& ctx) {
                                    *at = {ctx.robot.pose(), ahead(ctx)};
                                    return true;
                                }),
                         go_to(name + ": ahead",
                               [at](Ctx&) {
                                   return Legs{at->here.with_yaw(at->there.yaw),
                                               at->there};
                               },
                               {.tol = 0.5, .yaw_tol = 0.3, .hold = 1.0}),
                         action(name + ": seen?", found)}),
               look("left", -0.6), look("right", 0.6)});
}

}  // namespace vortex::autonomy
