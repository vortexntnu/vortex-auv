#include "vortex_mission/pilot.hpp"

#include <spdlog/fmt/fmt.h>
#include <algorithm>

#include "vortex_mission/route.hpp"

namespace vortex::mission {

Pilot::Pilot(Robot& robot,
             const Config& cfg,
             const std::optional<CourseMap>& map)
    : robot_(robot),
      cfg_(cfg),
      world_(cfg, map, robot.pose()),
      start_(robot.pose()),
      t0_(robot.now()) {}

// --------------------------------------------------------------------- basics
void Pilot::tick() {
    if (pause) {
        pause();
    } else {
        step();
    }
    if (now() > deadline_) {
        deadline_ = std::numeric_limits<double>::infinity();
        throw TimeUp("took too long");
    }
}

void Pilot::step() {
    robot_.step();
    for (const auto& [t, dets] : robot_.poll_detections()) {
        world_.add(dets, t, here());
    }
    if (trail_.empty() || trail_.back().dist(here()) > 0.1) {
        trail_.push_back(here());
        if (trail_.size() > 50) {
            trail_.pop_front();
        }
    }
    if (now() - t0_ > cfg_.time_limit_s) {
        throw RunOver("time is up");
    }
}

void Pilot::start_task(const std::string& name, double seconds) {
    task_ = name;
    doing("start");
    deadline_ = now() + seconds;
    aiming_at_.reset();
}

void Pilot::doing(const std::string& what) {
    if (const auto now = task_ + ": " + what; now != doing_) {
        doing_ = now;
        log(doing_);
    }
}

std::optional<Prop> Pilot::seen(const std::string& prop) const {
    std::optional<Prop> out;
    for (const auto& p : world_.props(prop)) {
        if (!out || here().dist_xy(p.pose) < here().dist_xy(out->pose)) {
            out = p;
        }
    }
    return out;
}

Prop Pilot::get(const std::string& prop) const {
    if (const auto p = seen(prop)) {
        return *p;
    }
    throw Failed("lost the " + prop);
}

int Pilot::left(const std::string& tool) const {
    const auto it = used_.find(tool);
    return cfg_.vehicle.tools.at(tool).count -
           (it == used_.end() ? 0 : it->second);
}

void Pilot::wait(double seconds) {
    wait_for([] { return false; }, seconds);
}

bool Pilot::wait_for(const std::function<bool()>& what, double seconds) {
    const double until = now() + seconds;
    while (!what()) {
        if (now() >= until) {
            return false;
        }
        tick();
    }
    return true;
}

// ---------------------------------------------------------------------- moves
Pilot::Sent Pilot::send(const Legs& legs,
                        size_t first,
                        const MoveOptions& options) {
    auto obs = obstacles(world_, cfg_);
    for (const auto& [t, o] : bumps_) {
        if (now() - t < 120.0) {  // it may have been something else
            obs.push_back(o);
        }
    }
    Sent out;
    Pose at = here();
    for (size_t i = first; i < legs.size(); ++i) {
        const bool straight = options.last_straight && i + 1 == legs.size();
        const Legs way = straight ? Legs{legs[i]} : route(at, legs[i], obs);
        for (size_t k = 0; k < way.size(); ++k) {
            Pose p = way[k];
            if (!straight && at.dist_xy(p) > 2.0) {
                // on a longer way look where we go
                const double yaw = at.bearing_to(p);
                if (k + 1 < way.size()) {
                    p.yaw = yaw;  // a corner: only the end has a heading
                } else {
                    const Vec2 q = p.xy() - heading(yaw);
                    out.legs.push_back({q.x(), q.y(), p.z, yaw});
                    out.of.push_back(i);
                }
            }
            out.legs.push_back(p);
            out.of.push_back(i);
            at = p;
        }
        at = legs[i];
    }
    robot_.go_to(out.legs, options.tol.value_or(cfg_.vehicle.pos_tol),
                 options.yaw_tol.value_or(cfg_.vehicle.yaw_tol), options.hold,
                 cfg_.moves.pass_tol_m);
    return out;
}

void Pilot::go(const Pose& to, const MoveOptions& options) {
    go([to] { return Legs{to}; }, options);
}

void Pilot::go(const std::function<Legs()>& to, const MoveOptions& options) {
    const auto asked = [&] {
        Legs legs = to();
        for (auto& p : legs) {
            p.z = p.z == kSurface ? 0.0
                                  : std::clamp(p.z, cfg_.vehicle.min_depth,
                                               cfg_.vehicle.max_depth);
        }
        return legs;
    };
    Legs legs = asked();
    Sent sent = send(legs, 0, options);
    const auto left = [&] {  // metres and radians still to go
        size_t i = std::min(robot_.nav_index(), sent.legs.size() - 1);
        double path = here().dist(sent.legs[i]);
        const double turn = std::abs(wrap(sent.legs[i].yaw - here().yaw));
        while (++i < sent.legs.size()) {
            path += sent.legs[i - 1].dist(sent.legs[i]);
        }
        return std::pair(path, turn);
    };
    const double t0 = now(), nominal = left().first / cfg_.vehicle.speed + 5.0;
    double t_best = t0, next = t0 + 1.0;
    auto best = left();
    size_t best_index = 0;
    struct Stop {  // however we leave, nothing keeps driving
        Robot& robot;
        ~Stop() {
            if (robot.nav_state() == NavState::running) {
                robot.cancel();
            }
        }
    } stop{robot_};
    while (true) {
        tick();
        if (options.enough && options.enough()) {
            return;
        }
        const NavState state = robot_.nav_state();
        if (state == NavState::succeeded) {
            const double k = (now() - t0 - options.hold) / nominal;
            pace_ = std::max(1.0, pace_ ? 0.7 * *pace_ + 0.3 * k : k);
            return;
        }
        if (state != NavState::running) {
            throw Failed("the move failed");
        }
        // no progress for a while; a slow vehicle that gets closer is fine
        const auto [path, turn] = left();
        const size_t index = robot_.nav_index();
        if (index != best_index || path < 0.95 * best.first - 0.005 ||
            turn < 0.95 * best.second - 0.005) {
            best = {path, turn};
            best_index = index;
            t_best = now();
        } else if (now() - t_best > cfg_.vehicle.stuck_s + options.hold) {
            const Vec2 to =
                sent.legs[std::min(index, sent.legs.size() - 1)].xy() -
                here().xy();
            if (to.norm() > 0.6) {
                // something unseen right there; nearer the controller may
                // just have stopped short
                bumps_.push_back(
                    {now(), {here().xy() + 0.7 * to.normalized(), 0.65}});
            }
            back_out();
            throw Failed("stuck");
        }
        if (now() < next) {
            continue;
        }
        next = now() + 1.0;
        const Legs fresh = asked();
        const size_t leg = sent.of[std::min(index, sent.of.size() - 1)];
        for (size_t i = leg; i < fresh.size(); ++i) {
            if (i >= legs.size() ||
                fresh[i].dist(legs[i]) > options.retarget_m ||
                std::abs(wrap(fresh[i].yaw - legs[i].yaw)) > 0.15) {
                legs = fresh;
                sent = send(legs, leg, options);
                best = left();
                best_index = 0;
                break;
            }
        }
    }
}

/** Something may hold us: the way we came was free, so go back along it. */
void Pilot::back_out() {
    log("stuck, backing out");
    Legs way;
    while (!trail_.empty() && way.size() < 8) {
        way.push_back(trail_.back().with_yaw(here().yaw));
        trail_.pop_back();
    }
    if (way.empty()) {
        return;
    }
    robot_.go_to(way, 0.2, 0.3, 0.0, 0.2);
    wait_for([&] { return robot_.nav_state() != NavState::running; }, 10.0);
}

void Pilot::depth(double z) {
    // near enough would still be under water
    const bool up = z == kSurface;
    go(here().with_z(z),
       {.tol = up ? 0.12 : cfg_.vehicle.pos_tol, .hold = up ? 2.0 : 0.0});
}

void Pilot::turn(double yaw) {
    go(here().with_yaw(yaw));
}

void Pilot::spin(double turns) {
    doing("spin");
    const Pose at = here();
    const double way = turns < 0 ? -1.0 : 1.0;
    const double all = std::abs(turns) * 2 * kPi;
    double sent = 0.0, turned = 0.0, most = 0.0;
    double last = at.yaw, t_moved = now();
    while (turned < all - 0.1) {
        // the goal stays a third of a turn ahead, so it never slows down
        const double ahead = std::min(turned + rad(120), all);
        if (ahead - sent > rad(20) || (ahead == all && sent < all)) {
            sent = ahead;
            robot_.go_to({at.with_yaw(wrap(at.yaw + way * sent))}, 0.3, 0.05,
                         0.0, cfg_.moves.pass_tol_m);
        }
        tick();
        turned += way * wrap(here().yaw - last);
        last = here().yaw;
        if (turned > most + 0.02) {
            most = turned;
            t_moved = now();
        } else if (now() - t_moved > cfg_.vehicle.stuck_s) {
            throw Failed("cannot turn");
        }
    }
}

// ------------------------------------------------------------------- finding
void Pilot::find(const std::string& prop, const FindOptions& options) {
    const auto done = options.until ? options.until : [&] {
        return !world_.props(prop).empty();
    };
    while (!done()) {
        doing("find " + prop);
        Pose from = here();
        if (cfg_.find_prop(prop)->down_camera) {
            from.z = std::max(world_.guess(prop).z - cfg_.vehicle.view_altitude,
                              cfg_.vehicle.min_depth);
        }
        const auto view = world_.next_view(prop, from, options.around);
        if (view.left < options.give_up) {
            world_.missed(prop);
            throw Failed("no " + prop + " anywhere likely");
        }
        try {
            go(view.from, {.tol = 0.5, .yaw_tol = 0.3, .enough = done});
        } catch (const TimeUp&) {
            throw;
        } catch (const Failed&) {
            // cannot get there, then from here
            world_.looked(view.from);
        }
        if (!wait_for(done, 1.5)) {
            world_.looked(here());
        }
    }
}

void Pilot::look_at(const std::function<Prop()>& prop, double from_m) {
    doing("look");
    const auto good = [&] {
        const Prop p = prop();
        return p.sure && p.std < cfg_.world.measured_std;
    };
    const auto near = [&] {
        const auto& c = *cfg_.find_prop(prop().name);
        return here().dist_xy(prop().pose) < std::max(from_m, c.view_m + 0.4);
    };
    const auto view = [&]() -> Legs {
        const Prop p = prop();
        const auto& c = *cfg_.find_prop(p.name);
        const Pose r = here();
        if (c.down_camera) {
            const Vec2 cam = cfg_.vehicle.down.offset.head<2>();
            // over all of it, or over what is there while its direction is
            // only a guess
            Vec2 middle = Vec2::Zero();
            for (const auto& q : p.parts) {
                if (q.track) {
                    middle += q.pos.head<2>() / p.seen();
                }
            }
            const Vec2 at = (p.sure ? p.pose.xy() : middle) -
                            Eigen::Rotation2Dd(r.yaw) * cam;
            return {
                {at.x(), at.y(), p.pose.z - cfg_.vehicle.view_altitude, r.yaw}};
        }
        if (r.dist_xy(p.pose) < from_m) {
            return {{r.x, r.y, p.pose.z, r.bearing_to(p.pose)}};
        }
        const Vec2 n =
            p.sure ? p.through(r.xy()) : heading(r.bearing_to(p.pose));
        const Vec2 at = p.pose.xy() - n * c.view_m;
        return {{at.x(), at.y(), p.pose.z, std::atan2(n.y(), n.x())}};
    };
    go(view, {.tol = 0.4, .yaw_tol = 0.2, .enough = [&] {
                  return !cfg_.find_prop(prop().name)->down_camera && near() &&
                         good();
              }});
    if (!wait_for(good, 6.0) && cfg_.find_prop(prop().name)->down_camera &&
        !prop().sure) {
        turn(here().yaw + kPi / 2);  // the picture is wider than it is high
        go(view, {.tol = 0.3});
        wait_for(good, 3.0);
    }
}

// ------------------------------------------------------------------- passing
void Pilot::pass(const std::function<Plane()>& opening,
                 const PassOptions& options) {
    doing("pass");
    const auto& m = cfg_.moves;
    const double before = options.before.value_or(m.before_m);
    const double after = options.after.value_or(m.after_m);
    std::optional<Vec2> way;
    double around = 0.0;  // the side to go round it on, when we are behind it
    bool lined_up = false;
    const auto directed = [&](const Plane& p) {
        return p.normal.dot(*way) < 0 ? Vec2(-p.normal) : p.normal;
    };
    const auto legs = [&]() -> Legs {
        const Plane p = opening();
        const Vec2 c = p.centre.head<2>(), r = here().xy();
        if (!way) {
            const Vec2 to = options.along.value_or(c - r);
            way = p.normal.dot(to) < 0 ? Vec2(-p.normal) : p.normal;
            if (way->dot(r - c) > 0) {
                around = right_of(*way).dot(r - c) > 0 ? 1.0 : -1.0;
            }
        }
        const Vec2 n = directed(p);
        const double yaw = std::atan2(n.y(), n.x());
        const auto at = [&](double along, double aside, double heading) {
            const Vec2 q = c + n * along + right_of(n) * aside;
            return Pose{q.x(), q.y(), p.centre.z(), heading};
        };
        // Aim a bit further on, so the waypoint manager does not brake here.
        const double beyond = after + (m.smooth_path ? 0.0 : m.run_out_m);
        Legs out;
        if (around != 0.0) {
            out = {at(beyond, 4.0 * around, wrap(yaw + kPi)),
                   at(-before, 4.0 * around, wrap(yaw + kPi))};
        }
        out.push_back(at(-before, 0, yaw));
        out.push_back(at(beyond, 0, yaw));
        return out;
    };
    go(legs,
       {.tol = 0.1, .retarget_m = 0.2, .last_straight = true, .enough = [&] {
            const Plane p = opening();
            const Vec2 n = directed(p);
            const Vec2 off = here().xy() - p.centre.head<2>();
            // in front of it first: we may start on the far side
            lined_up |= n.dot(off) < 0 && right_of(n).dot(off) < 0.5 &&
                        right_of(n).dot(off) > -0.5;
            return lined_up && n.dot(off) > after - 0.1;
        }});
    const Plane p = opening();
    if (!lined_up || directed(p).dot(here().xy() - p.centre.head<2>()) < 0) {
        throw Failed("not through");
    }
}

// --------------------------------------------------------------------- tools
void Pilot::use(const std::string& tool,
                const std::function<Prop()>& prop,
                const std::function<Aim(const Prop&)>& aim) {
    for (int k = 0; k < 3; ++k) {
        std::string why = "did not get still enough";
        try {
            if (aim_once(tool, prop, aim)) {
                return;
            }
        } catch (const TimeUp&) {
            throw;
        } catch (const Failed& e) {
            why = e.what();
        }
        log(fmt::format("{}: try {}, {}", tool, k + 1, why));
        if (k == 1) {  // twice: it is not where we think
            const std::string name = prop().name;
            world_.forget(prop());
            find(name);
        }
        look_at(prop);
    }
    throw Failed("could not use the " + tool);
}

/**
 * 1. Go where the tool should be, then look from right there: only detections
 *    from now on count, older ones were from further away.
 * 2. Hold the tool there, plus the error the controller settles with (its
 *    reference less the vehicle, averaged). The target keeps following the
 *    last detections, since the odometry drifts meanwhile.
 * 3. Act when the tool points at the target and the vehicle is nearly still.
 *    How near counts as "at" opens up slowly to what the target has room for.
 */
bool Pilot::aim_once(const std::string& tool,
                     const std::function<Prop()>& prop,
                     const std::function<Aim(const Prop&)>& aim) {
    doing("aim");
    const auto& t = cfg_.vehicle.tools.at(tool);
    const auto& m = cfg_.moves;
    const bool down = cfg_.find_prop(prop().name)->down_camera;
    // Half a degree nose down is 1 cm lower at the target. What is dropped
    // falls straight down however the vehicle leans.
    const Vec3 axis = -t.line_up.normalized();
    Mat3 tilt = robot_.tilt();  // of the last second or so
    const auto way = [&](const Mat3& lean) {
        return down ? axis : Vec3(lean * axis);
    };
    const auto vehicle_for = [&](const Aim& a) {
        const double range = (a.tool - a.hit).norm();
        return pose_at(a.tool - Vec3(0, 0, t.sink * range * range), a.yaw)
            .compose(pose_at(range * (axis - way(tilt)) - tilt * t.offset));
    };
    const auto in_view = [&](const Aim& a, const Pose& from) {
        const auto& cam = down ? cfg_.vehicle.down : cfg_.vehicle.front;
        const Vec3 q = from.to_local(pose_at(a.hit)).xyz() - cam.offset;
        const double ahead = down ? q.z() : q.x();
        return std::atan2(std::abs(q.y()), ahead) < 0.4 * cam.hfov &&
               std::atan2(std::abs(down ? q.x() : q.z()), ahead) <
                   0.4 * cam.vfov;
    };
    go(
        [&] {
            const Aim a = aim(prop());
            const Pose at = vehicle_for(a);
            Legs out{at.compose(pose_at(t.line_up))};
            if (in_view(a, at)) {  // look from as near as it can be seen
                out.push_back(at);
            }
            return out;
        },
        {.tol = 0.1,
         .yaw_tol = 0.08,
         .retarget_m = 0.05,
         .last_straight = down});
    const double t0 = now();
    std::optional<Prop> close;
    // from the last few seconds, as few as will do: older ones have drifted
    const auto look = [&] {
        for (const double s : {2.5, 4.0, 6.0, 10.0}) {
            if (const auto f = world_.fresh(prop(), std::max(t0, now() - s))) {
                close = f;
                if (f->std < m.aim_std) {
                    return now() - t0 > 2.5;
                }
            }
        }
        return false;
    };
    wait_for(look, 10.0);
    if (!close) {
        throw Failed("nothing to see from close up");
    }
    const auto miss = [&](const Aim& a) {  // where it would hit, from here
        const Mat3 lean = robot_.tilt();
        const Vec3 to = way(lean);
        Vec3 d = here().to_local(pose_at(a.hit)).xyz() - lean * t.offset;
        d.z() -= t.sink * d.dot(to) * d.dot(to);
        return (d - to * d.dot(to)).norm();
    };
    std::deque<std::pair<double, Vec3>> errors;
    Vec3 correction = Vec3::Zero();
    std::optional<Vec3> asked;
    const double t1 = now();
    double t_sent = t1, t_last = t1;
    Pose last = here();
    while (now() - t1 < m.aim_max_s) {
        look();
        tilt += 0.1 * (robot_.tilt() - tilt);
        const Aim a = aim(*close);
        aiming_at_ = a.hit;
        const Pose goal = vehicle_for(a);
        if (const auto ref = robot_.reference()) {
            errors.emplace_back(now(), ref->xyz() - here().xyz());
            while (now() - errors.front().first > 3.0) {
                errors.pop_front();
            }
        }
        const bool moved = !asked || (goal.xyz() - *asked).norm() > 0.01;
        bool send = !asked;
        if (now() - t_sent > 3.0 && !errors.empty()) {
            Vec3 e = Vec3::Zero();
            for (const auto& [_, d] : errors) {
                e += d / static_cast<double>(errors.size());
            }
            e = e.cwiseMax(-0.1).cwiseMin(0.1);
            send |= moved || (e - correction).norm() > 0.005;
            correction = e;
            t_sent = now();
        } else {
            send |= moved && now() - t_sent > 1.0;
        }
        if (send) {
            asked = goal.xyz();
            robot_.go_to({pose_at(*asked + correction, goal.yaw)}, 0.03, 0.05,
                         m.aim_max_s, m.pass_tol_m);
        }
        tick();
        const double dt = now() - t_last;
        if (dt < 0.4) {
            continue;
        }
        const double speed = here().dist(last) / dt;
        t_last = now();
        last = here();
        const double k = (now() - t1) / m.aim_max_s;
        const double off = miss(a);
        if (speed < 0.05 &&
            off < m.aim_miss_m + k * std::max(0.0, a.room - m.aim_miss_m)) {
            const bool ok = robot_.actuate(tool);
            log(fmt::format("{} {:.1f} cm off after {:.0f} s: {}", tool,
                            off * 100, now() - t0, ok ? "ok" : "FAILED"));
            used_[tool] += ok;
            return ok;
        }
    }
    return false;
}

}  // namespace vortex::mission
