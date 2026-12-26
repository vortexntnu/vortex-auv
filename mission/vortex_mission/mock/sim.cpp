#include "sim.hpp"

#include <spdlog/fmt/fmt.h>
#include <algorithm>
#include <cstdio>
#include <limits>

namespace vortex::mission::mock {

namespace {

Layout layout_for(const std::string& profile, uint32_t seed) {
    if (profile.size() > 5 && profile.substr(profile.size() - 5) == ".yaml") {
        return course_file(profile, seed);
    }
    return profile == "robosub" ? robosub(seed) : random_course(seed);
}

/** Everything the cameras can see. */
std::vector<ObjPtr> props(const Layout& l) {
    std::vector<ObjPtr> out;
    for (const auto& e : l.elements) {
        for (const auto& o : e->objs) {
            if (o->cam != Camera::acoustic) {
                out.push_back(o);
            }
        }
    }
    return out;
}

std::string prefix(const std::string& cls) {
    return cls.substr(0, cls.find('_'));
}

}  // namespace

// -------------------------------------------------------------------- course
Course::Course(const std::string& profile, uint32_t seed, bool with_decoys)
    : Course(layout_for(profile, seed),
             seed,
             with_decoys && (profile == "robosub" || profile == "random")
                 ? profile
                 : "") {}

Course::Course(Layout made, uint32_t seed, const std::string& decoys_from)
    : layout(std::move(made)) {
    Rng rng(seed + 31337);
    const double gate_yaw = layout.gate().pose.yaw;
    const double to_gate = gate_yaw + rng.uniform(-0.1, 0.1);
    const double quarter = rng.choice(std::vector<int>{-1, 1}) * kPi / 2;
    start.yaw = wrap(to_gate + (layout.coin_flip == "heads"   ? quarter
                                : layout.coin_flip == "tails" ? kPi
                                                              : 0.0));
    if (!decoys_from.empty() && rng.random() < 0.5) {
        const auto own = props(layout);
        decoys = props(layout_for(decoys_from, seed + 100003));
        const int side = rng.choice(std::vector<int>{-1, 1});
        const double along = rng.uniform(-3, 3);
        Pose off;
        // the next lane over: 6 m clear of our props
        for (double lat = 8.0; lat < 60.0; lat += 0.5) {
            off = Pose{0, 0, 0, gate_yaw}.compose({along, side * lat, 0, 0});
            double least = std::numeric_limits<double>::infinity();
            for (const auto& o : decoys) {
                for (const auto& p : own) {
                    least = std::min(
                        least, p->pose.dist_xy(o->pose.moved(off.x, off.y)));
                }
            }
            if (least > 6.0) {
                break;
            }
        }
        for (auto& o : decoys) {
            o->pose = o->pose.moved(off.x, off.y);
        }
    }
    x_min = x_max = y_min = y_max = 0.0;
    double pad = 0.0;
    const auto enclose = [&](const Pose& p) {
        x_min = std::min(x_min, p.x);
        x_max = std::max(x_max, p.x);
        y_min = std::min(y_min, p.y);
        y_max = std::max(y_max, p.y);
    };
    for (const auto& e : layout.elements) {
        objs.insert(objs.end(), e->objs.begin(), e->objs.end());
        enclose(e->centre);
        pad = std::max(pad, e->radius);
        std::set<std::string> classes;
        for (const auto& o : e->objs) {
            if (o->cam != Camera::acoustic) {
                classes.insert(o->cls);
            }
        }
        for (const auto& c : classes) {
            for (const auto& other : classes) {
                if (c != other &&
                    (e->kind == "rows" || prefix(c) == prefix(other))) {
                    confused[c].push_back(other);
                }
            }
        }
    }
    for (const auto& o : decoys) {
        objs.push_back(o);
        enclose(o->pose);
    }
    pad += 3.0;
    x_min -= pad;
    x_max += pad;
    y_min -= pad;
    y_max += pad;
}

/** Props that were moved after the map was drawn. how: one, all or swap. */
void move_props(CourseMap& map,
                uint32_t seed,
                double metres,
                const std::string& how) {
    Rng rng(seed + 4242);
    auto& all = map.props;
    const auto any = [&] {
        return std::min(all.size() - 1,
                        static_cast<size_t>(rng.uniform(0, 1) * all.size()));
    };
    if (how == "swap") {
        const size_t a = any(),
                     b = (a + 1 + any() % (all.size() - 1)) % all.size();
        std::swap(all[a].second, all[b].second);
        return;
    }
    const size_t one = any();
    for (size_t i = 0; i < all.size(); ++i) {
        const double way = rng.uniform(-kPi, kPi), turn = rng.gauss(0, rad(30));
        if (metres > 0 && (how == "all" || i == one)) {
            Pose& p = all[i].second;
            p.x += metres * std::cos(way);
            p.y += metres * std::sin(way);
            p.yaw = wrap(p.yaw + turn);
        }
    }
}

CourseMap drawn_map(const Course& c,
                    uint32_t seed,
                    double sigma,
                    double turn_deg) {
    Rng rng(seed + 7777);
    const Pose turn{0, 0, 0, rad(rng.gauss(0, turn_deg))};
    CourseMap out;
    for (const auto& e : c.layout.elements) {
        const Pose p = turn.compose({e->centre.x, e->centre.y, 0, 0});
        const double dx = rng.gauss(0, sigma);
        const double dy = rng.gauss(0, sigma);
        out.props.emplace_back(
            e->name, Pose{p.x + dx, p.y + dy, e->centre.z, e->centre.yaw});
    }
    return out;
}

// --------------------------------------------------------------------- judge
Judge::Judge(Course& course,
             const std::string& role,
             const Vec3& vehicle_size,
             Rng& rng)
    : role(role), rng(rng), course_(course), half_(vehicle_size / 2) {}

/** Points at a task with a pinger: a bonus if it was the one switched on. */
void Judge::ping_points(const Element& e) {
    if (e.pinger.empty() || pinger_on.empty()) {
        return;
    }
    if (e.pinger != pinger_on) {
        if (pingers_right == 0) {  // the wrong one first
            pinger_on.clear();
        }
        return;
    }
    add(e.name + (pingers_right ? ": second" : ": first") + " random pinger",
        pingers_right ? 1500 : 500);
    ++pingers_right;
    pinger_on.clear();
    for (const auto& o : course_.layout.elements) {
        if (pingers_right == 1 && !o->pinger.empty() && o.get() != &e) {
            pinger_on = o->pinger;
        }
    }
}

void Judge::add(const std::string& what, int pts) {
    points.push_back({t_, what, pts});
}

bool Judge::touched(const Element& e) const {
    const auto hit = [&](const auto& bodies) {
        return std::any_of(bodies.begin(), bodies.end(), [&](const auto& b) {
            return std::any_of(collisions.begin(), collisions.end(),
                               [&](const auto& c) { return c.with == b.name; });
        });
    };
    return hit(e.posts) || hit(e.boxes);
}

std::optional<bool> Judge::divider_right() const {
    const auto& g = course_.layout.gate();
    if (!g.passed || g.widths.size() < 2) {
        return std::nullopt;
    }
    return g.side < 0;
}

void Judge::update(const Pose& p, double t) {
    t_ = t;
    const auto& elements = course_.layout.elements;
    for (const auto& e : elements) {
        e->tick(t);
    }
    if (last_) {
        for (const auto& e : elements) {
            e->update(*this, *last_, p);
        }
    }
    if (!pinger_on.empty()) {
        for (const auto& e : elements) {
            if (std::any_of(points.begin(), points.end(), [&](const auto& q) {
                    return q.points > 0 &&
                           q.what.rfind(e->name + ":", 0) == 0 &&
                           q.what.find("random pinger") == std::string::npos;
                })) {
                ping_points(*e);
            }
        }
    }
    collide(p);
    if (p.z < 0.12 && t > 5.0) {
        const auto zone =
            std::find_if(elements.begin(), elements.end(),
                         [&](const auto& e) { return e->inside(p); });
        if (zone != elements.end()) {
            (*zone)->on_surface(*this, p);
        } else if (course_.layout.gate().passed && !breached) {
            breached = t;
            add("BREACH outside a surface area (run over)", 0);
        }
    }
    last_ = p;
}

std::set<std::string> Judge::touching(const Pose& p) const {
    std::set<std::string> now;
    // from the hull to a point, seen from above
    const auto gap = [&](const Pose& q) {
        const Pose l = p.to_local(q);
        return std::hypot(std::max(std::abs(l.x) - half_.x(), 0.0),
                          std::max(std::abs(l.y) - half_.y(), 0.0));
    };
    for (const auto& e : course_.layout.elements) {
        for (const auto& q : e->posts) {
            if (gap({q.x, q.y}) < q.r && q.top - kHullHalfHeight < p.z &&
                p.z < q.bottom + kHullHalfHeight) {
                now.insert(q.name);
            }
        }
        for (const auto& b : e->boxes) {
            if (std::abs(p.z - b.pose.z) >= b.half.z() + kHullHalfHeight) {
                continue;
            }
            for (int k = -4; k <= 4; ++k) {
                if (gap(b.pose.compose({0, k / 4.0 * b.half.y(), 0, 0})) <
                    b.half.x()) {
                    now.insert(b.name);
                }
            }
        }
    }
    for (const auto& o : course_.decoys) {  // as small solid bodies
        if (gap(o->pose) < 0.1 &&
            std::abs(p.z - o->pose.z) < 0.5 + kHullHalfHeight) {
            now.insert("neighbour course prop");
        }
    }
    const double c = std::abs(std::cos(p.yaw)), s = std::abs(std::sin(p.yaw));
    const double ex = half_.x() * c + half_.y() * s;
    const double ey = half_.x() * s + half_.y() * c;
    if (!(course_.x_min + ex < p.x && p.x < course_.x_max - ex &&
          course_.y_min + ey < p.y && p.y < course_.y_max - ey)) {
        now.insert("pool wall");
    }
    if (p.z > course_.layout.pool_depth - kHullHalfHeight) {
        now.insert("pool floor");
    }
    for (const auto& e : course_.layout.elements) {
        // a table stands under it, its top 1.3 m down
        if (e->kind == "zone" && p.dist_xy(e->centre) < 0.8 &&
            p.z + kHullHalfHeight > 1.3) {
            now.insert(e->name + " table");
        }
    }
    return now;
}

void Judge::collide(const Pose& p) {
    const auto now = touching(p);
    for (const auto& name : now) {
        if (!touching_.count(name)) {
            collisions.push_back({t_, name, doing ? doing() : ""});
        }
    }
    touching_ = now;
}

bool Judge::actuate(const std::string& tool,
                    const Pose& tp,
                    const Pose& vehicle,
                    const Vec3& velocity) {
    // the element the tool is nearest to decides what happened
    auto near = course_.layout.elements;
    std::stable_sort(near.begin(), near.end(),
                     [&](const auto& a, const auto& b) {
                         return tp.dist_xy(a->centre) < tp.dist_xy(b->centre);
                     });
    for (const auto& e : near) {
        if (const auto done = e->actuate(*this, tool, tp, vehicle, velocity)) {
            return *done;
        }
    }
    if (tool == "dropper" && markers < 2) {
        ++markers;
        add("marker dropped on nothing", 0);
    } else if (tool == "torpedo" && torpedoes < 2) {
        ++torpedoes;
        add("torpedo fired at nothing", 0);
    }
    return true;
}

int Judge::max_points() const {
    int sum = 0;
    for (const auto& e : course_.layout.elements) {
        sum += e->max_points();
    }
    return sum;
}

int Judge::score(double end_t, double time_limit) const {
    int total = 0;
    for (const auto& p : points) {
        total += breached && p.t > *breached ? 0 : p.points;
    }
    bool rows = false, zone = false;
    for (const auto& e : course_.layout.elements) {
        if (const auto* r = dynamic_cast<const Rows*>(e.get())) {
            rows |= !r->done.empty();
        }
        if (const auto* z = dynamic_cast<const Zone*>(e.get())) {
            zone |= z->surfaced;
        }
    }
    if (rows && zone && scored_tool && !breached) {  // time bonus
        total += static_cast<int>(std::max(0.0, time_limit - end_t) / 60 * 100);
    }
    return total;
}

// ------------------------------------------------------------------- vehicle
MockRobot::MockRobot(Course& course,
                     uint32_t seed,
                     const Config& cfg,
                     const Faults& faults,
                     double difficulty)
    : judge(course, cfg.role, cfg.vehicle.size, rng_),
      course_(course),
      cfg_(cfg),
      f_(faults),
      k_(difficulty),
      rng_(seed),
      sway_rng_(seed + 7),
      true_(course.start) {
    if (cfg.moves.smooth_path) {
        path_.emplace();
    }
    omega_ = f_.omega > 0 ? f_.omega : (path_ ? 3.0 : 0.8);
    // the controller settles beside its reference: 2-3 cm aside and 2 cm deep,
    // as measured in Stonefish
    const double a = rng_.uniform(0, 2 * kPi);
    steady_ = f_.steady_m * Vec3(std::cos(a), std::sin(a), 0.8);
    // 0.2 to 1.5 degrees nose down in Stonefish; its own numbers, so the rest
    // of the run stays the same
    judge.pitch = Rng(seed + 8).gauss(rad(f_.nose_deg), rad(0.4));
    ref_goal_ = {true_.x, true_.y, true_.z, true_.yaw};
    ref_ = {ref_goal_, Vec4::Zero(), Vec4::Zero()};
    yaw_rate_bias_ = rng_.gauss(0, rad(0.4) / 60) * k_ * f_.drift;
    drift_per_m_ = 0.01 * k_ * f_.drift;
    range_scale_ = 1.0 + rng_.gauss(0, 0.04) * k_;
    for (size_t i = 0; i < course.objs.size(); ++i) {
        const double x = rng_.gauss(0, 0.02);
        const double y = rng_.gauss(0, 0.02);
        const double z = rng_.gauss(0, 0.02);
        sight_.push_back({Vec3(x, y, z) * k_});
    }
    if (f_.random_pinger) {
        std::vector<std::string> all;
        for (const auto& e : course.layout.elements) {
            if (!e->pinger.empty()) {
                all.push_back(e->pinger);
            }
        }
        if (all.size() == 2) {
            judge.pinger_on = Rng(seed + 55).choice(all);
        }
    }
    for (const auto& cls : f_.unseen) {
        for (size_t i = 0; i + course.decoys.size() < sight_.size(); ++i) {
            if (course.objs[i]->cls == cls) {
                sight_[i].unseen = true;
                break;
            }
        }
    }
}

void MockRobot::go_to(const std::vector<Pose>& legs,
                      double tol,
                      double yaw_tol,
                      double hold,
                      double pass_tol) {
    goal_ = legs;
    goal_i_ = 0;
    tol_ = tol;
    yaw_tol_ = yaw_tol;
    hold_ = hold;
    held_ = 0.0;
    pass_tol_ = pass_tol;
    state_ = NavState::running;
    if (path_) {
        std::vector<Vec3> points;
        for (const auto& p : legs) {
            points.push_back(p.xyz());
        }
        path_->start(points, ref_[0].head<3>());
    }
}

void MockRobot::cancel() {
    goal_.clear();
    state_ = NavState::idle;
}

bool MockRobot::actuate(const std::string& tool) {
    if (rng_.random() < f_.tool_fail) {
        return false;
    }
    const auto it = cfg_.vehicle.tools.find(tool);
    const Vec3 offset =
        it == cfg_.vehicle.tools.end() ? Vec3(Vec3::Zero()) : it->second.offset;
    return judge.actuate(tool, true_.compose(pose_at(tilt() * offset)), true_,
                         velocity_);
}

void MockRobot::log(const std::string& msg) {
    if (verbose) {
        std::printf("%7.1f %s\n", t_, msg.c_str());
    }
}

void MockRobot::step() {
    if (judge.breached) {
        throw RunOver("surfaced outside an area");
    }
    const Pose before = true_;
    move();
    if (f_.solid) {
        blocked(before);
    }
    t_ += kDt;
    if (f_.sway_m > 0) {
        for (const auto& e : course_.layout.elements) {
            if (auto* r = dynamic_cast<Rows*>(e.get())) {
                r->swing(t_, f_.sway_m, f_.sway_s, sway_rng_);
            }
        }
    }
    judge.update(true_, t_);
    if (on_step) {
        on_step();
    }
    if (t_ >= next_camera_) {
        next_camera_ = t_ + 0.2;
        frames_.emplace_back(t_, sense());
    }
    if (t_ >= next_ping_) {
        next_ping_ = t_ + 2.0;
        if (auto heard = ping(); !heard.empty()) {
            frames_.emplace_back(t_, std::move(heard));
        }
    }
}

/** Something in the way: it slides along it if it can, else it stands still. */
void MockRobot::blocked(const Pose& before) {
    const auto was = judge.touching(before);
    const auto free = [&](const Pose& p) {
        const auto now = judge.touching(p);  // out of one it touches, always
        return std::includes(was.begin(), was.end(), now.begin(), now.end());
    };
    if (free(true_)) {
        return;
    }
    const Pose wanted = true_;
    for (const Pose& p : {Pose{wanted.x, wanted.y, wanted.z, before.yaw},
                          Pose{wanted.x, before.y, wanted.z, before.yaw},
                          Pose{before.x, wanted.y, wanted.z, before.yaw},
                          Pose{before.x, before.y, wanted.z, before.yaw}}) {
        if (free(p)) {
            true_ = p;
            break;
        }
        true_ = before;
    }
    judge.bump_once(judge.touching(wanted));
}

double MockRobot::lookahead() const {
    return std::clamp(pass_tol_ / 0.3, 0.3, 1.5);
}

/** The vehicle's own third order reference filter (reference_filter_dp_quat):
 * same poles on every axis, speed and acceleration limited as vectors. */
void MockRobot::follow_reference(const Vec4& goal) {
    const double w = omega_;
    const int n = 4;
    const double h = kDt / n;
    auto& [p, v, a] = ref_;
    const auto limit = [](Vec4& q, double xyz, double yaw) {
        q.head<3>() *= std::min(1.0, xyz / std::max(q.head<3>().norm(), 1e-9));
        q[3] = std::clamp(q[3], -yaw, yaw);
    };
    for (int i = 0; i < n; ++i) {
        Vec4 e = goal - p;
        e[3] = wrap(e[3]);
        const Vec4 jerk = w * w * w * e - 3 * w * w * v - 3 * w * a;
        p += h * v;
        v += h * a;
        a += h * jerk;
        limit(v, 0.3, 0.35);
        limit(a, 0.15, 0.2);
    }
}

void MockRobot::move() {
    const double dt = kDt;
    // after the last goal the controller keeps holding it
    if (!goal_.empty() &&
        (state_ == NavState::running || state_ == NavState::succeeded)) {
        const Pose& g = goal_[goal_i_];
        Pose at = g;
        if (path_) {
            const Vec3 q = path_->step(dt, pose().xyz());
            goal_i_ = std::max(goal_i_, path_->index());
            at = pose_at(q, goal_[goal_i_].yaw);
        } else if (goal_i_ + 1 < goal_.size()) {
            // the waypoint manager's carrot: a point ahead on the path
            const Pose o = pose(), &nx = goal_[goal_i_ + 1];
            const double d = o.dist(g), ahead = lookahead();
            const bool far = d >= ahead;
            const Vec3 a = far ? o.xyz() : g.xyz();
            const Pose& b = far ? g : nx;
            const double k =
                far ? ahead / d
                    : std::min(1.0, (ahead - d) / std::max(g.dist(nx), 1e-6));
            at = pose_at(a + k * (b.xyz() - a), b.yaw);
        }
        ref_goal_ = {at.x, at.y, at.z, at.yaw};
    }
    follow_reference(ref_goal_);

    // The vehicle follows the reference on its odometry, with a lag and a
    // tracking error that lasts a few seconds.
    const Pose o = pose();
    const double phi = std::exp(-dt / 3.0);
    const double xy = f_.track_std_m;
    const Vec4 sd(xy, xy, 0.5 * xy, rad(f_.track_std_deg));
    for (int i = 0; i < 4; ++i) {
        track_err_[i] = phi * track_err_[i] +
                        std::sqrt(1 - phi * phi) * rng_.gauss(0, sd[i]);
    }
    const auto& [p, vel, acc] = ref_;
    Vec3 v =
        vel.head<3>() +
        (p.head<3>() + track_err_.head<3>() + steady_ - o.xyz()) / f_.lag_s;
    v *= std::min(1.0, 0.6 / std::max(v.norm(), 1e-9));
    const double w = std::clamp(
        vel[3] + wrap(p[3] + track_err_[3] - o.yaw) / f_.lag_s, -0.6, 0.6);
    const double c = std::cos(drift_.yaw), s = std::sin(drift_.yaw);
    velocity_ = {c * v.x() + s * v.y(), -s * v.x() + c * v.y(), v.z()};
    true_ = {true_.x + velocity_.x() * dt, true_.y + velocity_.y() * dt,
             std::max(0.0, true_.z + velocity_.z() * dt),
             wrap(true_.yaw + w * dt)};

    // Drift: heading bias plus a random walk that grows with distance. The DVL
    // loses lock close to the floor or a wall: dead reckoning on the IMU.
    const double wall =
        std::min({true_.x - course_.x_min, course_.x_max - true_.x,
                  true_.y - course_.y_min, course_.y_max - true_.y});
    const bool dvl = course_.layout.pool_depth - true_.z > 0.45 && wall > 0.7;
    if (f_.drift_m_per_sqrt_s > 0) {
        const double sd_xy = f_.drift_m_per_sqrt_s * std::sqrt(dt);
        drift_.x += sway_rng_.gauss(0, sd_xy);
        drift_.y += sway_rng_.gauss(0, sd_xy);
    }
    const double moved = velocity_.head<2>().norm() * dt;
    const double walk =
        (dvl ? 1.0 : 10.0) * drift_per_m_ * std::sqrt(std::max(moved, 1e-9));
    drift_.x += rng_.gauss(0, walk);
    drift_.y += rng_.gauss(0, walk);
    drift_.z = 0.0;
    drift_.yaw += yaw_rate_bias_ * dt;

    if (state_ != NavState::running || goal_.empty()) {
        return;
    }
    const Pose at = pose(), &g = goal_[goal_i_];
    if (goal_i_ + 1 == goal_.size()) {
        if (at.dist(g) < tol_ && std::abs(wrap(g.yaw - at.yaw)) < yaw_tol_) {
            held_ += dt;
            if (held_ >= hold_) {
                state_ = NavState::succeeded;
            }
        }
    } else if (!path_) {  // near it, or already beyond it
        const bool beyond =
            (at.xyz() - g.xyz()).dot(goal_[goal_i_ + 1].xyz() - g.xyz()) > 0;
        if (at.dist(g) < pass_tol_ || (at.dist(g) < lookahead() && beyond)) {
            ++goal_i_;
        }
    }
}

std::optional<Vec3> MockRobot::in_view(const Obj& o) const {
    const auto& v = cfg_.vehicle;
    const auto& cam = o.cam == Camera::front ? v.front : v.down;
    const Vec3 q = true_.to_local(o.pose).xyz() - cam.offset;
    const double r = q.norm();
    if (r > o.max_range || r < 0.3) {
        return std::nullopt;
    }
    if (o.flat &&
        std::abs(
            heading(o.pose.yaw).dot((o.pose.xy() - true_.xy()).normalized())) <
            std::cos(rad(f_.flat_deg))) {
        return std::nullopt;
    }
    if (f_.one_sided && o.flat && o.yaw) {
        // the front is either way, as the yaw has it: half of them each
        const double front =
            std::fmod(std::abs(o.pose.yaw) * 1000, 2.0) < 1.0 ? 1.0 : -1.0;
        if (front * heading(o.pose.yaw).dot(true_.xy() - o.pose.xy()) < 0) {
            return std::nullopt;
        }
    }
    bool seen;
    if (o.cam == Camera::front) {
        // on the surface the camera sees little
        seen = q.x() > 0.2 && true_.z >= 0.15 &&
               std::abs(std::atan2(q.y(), q.x())) <= cam.hfov / 2 &&
               std::abs(std::atan2(q.z(), std::hypot(q.x(), q.y()))) <=
                   cam.vfov / 2;
    } else {
        seen = q.z() > 0.3 &&
               std::abs(std::atan2(q.x(), q.z())) <= cam.vfov / 2 &&
               std::abs(std::atan2(q.y(), q.z())) <= cam.hfov / 2;
    }
    return seen ? std::optional(q) : std::nullopt;
}

std::vector<Detection> MockRobot::sense() {
    std::vector<Detection> out;
    if (std::fmod(t_, 60.0) < f_.blackout_s) {
        return out;
    }
    const Pose odom = pose();
    for (size_t i = 0; i < course_.objs.size(); ++i) {
        const Obj& o = *course_.objs[i];
        auto& sight = sight_[i];
        if (o.cam == Camera::acoustic || sight.unseen ||
            rng_.random() < f_.miss) {
            continue;
        }
        const auto q = in_view(o);
        if (!q || t_ < sight.blind_until) {
            continue;
        }
        const double r = q->norm();
        if (rng_.random() < 0.2 * 0.2 / 60 * k_) {  // once per 5 min in view
            sight.blind_until = t_ + rng_.uniform(3, 12);
        }
        const double p = 0.85 * (1 - (r / o.max_range) * (r / o.max_range));
        if (rng_.random() > p) {
            continue;
        }
        Detection d;
        d.cls = o.cls;
        if (o.read_m > 0 && r > o.read_m) {
            d.cls = o.cls_far;
        } else if (rng_.random() < 0.03 * k_) {
            const auto it = course_.confused.find(o.cls);
            if (it != course_.confused.end()) {
                d.cls = rng_.choice(it->second);
            }
        }
        // the error grows with range, most along the line of sight
        const double sr = 0.05 + 0.06 * r, sl = 0.02 + 0.015 * r;
        const Vec3 u = *q / r;
        const double range = r * range_scale_ + rng_.gauss(0, sr * k_);
        Vec3 aside;
        for (int a = 0; a < 3; ++a) {
            aside[a] = rng_.gauss(0, sl * k_);
        }
        aside -= u * aside.dot(u);
        const auto& cam =
            o.cam == Camera::front ? cfg_.vehicle.front : cfg_.vehicle.down;
        const Vec3 seen = u * range + aside + sight.bias * r + cam.offset;
        d.pos = odom.compose(pose_at(seen)).xyz();
        const Vec3 way = Eigen::AngleAxisd(odom.yaw, Vec3::UnitZ()) * u;
        d.cov = sl * sl * Mat3::Identity() +
                (sr * sr - sl * sl) * way * way.transpose();
        if (o.yaw) {
            d.yaw = wrap(odom.yaw + (o.pose.yaw - true_.yaw) +
                         rng_.gauss(0, rad(6)));
        }
        out.push_back(d);
    }
    if (rng_.random() < 0.04 * k_) {  // a false hit somewhere in view
        std::vector<std::string> front;
        for (const auto& o : course_.objs) {
            if (o->cam == Camera::front) {
                front.push_back(o->cls);
            }
        }
        Detection d;
        d.cls = rng_.choice(front);
        Pose at;
        at.x = rng_.uniform(1, 7);
        at.y = rng_.uniform(-2, 2);
        at.z = rng_.uniform(-1, 1);
        d.pos = odom.compose(at).xyz();
        d.cov = Mat3::Identity() * 0.1;
        out.push_back(d);
    }
    return out;
}

std::vector<Detection> MockRobot::ping() {
    std::vector<Detection> out;
    for (const auto& o : course_.objs) {
        if (o->cam != Camera::acoustic ||
            (f_.random_pinger && o->cls != judge.pinger_on)) {
            continue;
        }
        // a bearing-only sensor gives a poor position: noise grows with range
        const double sd = 0.8 + 0.15 * true_.dist_xy(o->pose);
        const double x = o->pose.x + rng_.gauss(0, sd);
        const double y = o->pose.y + rng_.gauss(0, sd);
        const Pose w = drift_.compose({x, y, 1.5, 0});
        out.push_back({o->cls,
                       {w.x, w.y, 1.5},
                       Vec3(sd * sd, sd * sd, 1.0).asDiagonal(),
                       std::nullopt});
    }
    return out;
}

}  // namespace vortex::mission::mock
