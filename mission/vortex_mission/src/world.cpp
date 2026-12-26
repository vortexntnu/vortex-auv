#include "vortex_mission/world.hpp"

#include <algorithm>
#include <limits>
#include <set>
#include <stdexcept>

namespace vortex::mission {

namespace {

constexpr double kGate = 11.34;  // chi2, 3 degrees of freedom, 99 %
constexpr double kEndless = std::numeric_limits<double>::infinity();
constexpr double kPartBias = 0.02;  // stays however long we look [m]
constexpr double kLane = 4.5;  // our course: this near one of its props [m]
constexpr double kStrayRadius = 12;  // a prop the map is wrong about [m]

bool same_view(const Pose& a, const Pose& b) {
    return a.dist_xy(b) < 0.5 && std::abs(wrap(a.yaw - b.yaw)) < rad(14);
}

/** Its front can be seen from there. */
bool faces(const std::optional<double>& facing, const Vec2& at, const Pose& f) {
    return !facing || heading(*facing).dot((f.xy() - at).normalized()) > 0.5;
}

bool is(const PropConfig::Part& part, const Seen& s) {
    return part.what == s.cls || part.what == s.kind;
}

/** A place for the shape, and which of the things seen is which part. */
struct Match {
    Pose pose;
    std::vector<int> of;  // index into seen, -1 for none
    double score{-kEndless};
};

Match match(const std::vector<PropConfig::Part>& parts,
            const std::vector<Seen>& seen,
            const Pose& pose,
            double hint) {
    constexpr double kTol = 0.4;
    Match m{pose, std::vector<int>(parts.size(), -1), 0.0};
    std::set<int> used;
    for (size_t i = 0; i < parts.size(); ++i) {
        const Vec3 at = pose.compose(pose_at(parts[i].at)).xyz();
        double least = kTol;
        for (size_t k = 0; k < seen.size(); ++k) {
            const double d = (seen[k].pos - at).norm();
            if (d < least && is(parts[i], seen[k]) &&
                !used.count(static_cast<int>(k))) {
                least = d;
                m.of[i] = static_cast<int>(k);
            }
        }
        if (m.of[i] >= 0) {
            used.insert(m.of[i]);
            m.score += 1.0 - 0.5 * least * least / (kTol * kTol);
        }
    }
    // only decides between places that fit about as well
    m.score -= 0.15 * (1 - std::cos(2 * (pose.yaw - hint)));
    return m;
}

/** Least squares over position and yaw, given which is which. */
void refine(Match& m,
            const std::vector<PropConfig::Part>& parts,
            const std::vector<Seen>& seen,
            double hint) {
    for (int round = 0; round < 3; ++round) {
        Mat3 h = Mat3::Zero();
        Vec3 g = Vec3::Zero();
        double z = 0.0, weights = 0.0;
        for (size_t i = 0; i < parts.size(); ++i) {
            if (m.of[i] < 0) {
                continue;
            }
            const Seen& s = seen[m.of[i]];
            const double w = 1.0 / (s.var + kPartBias * kPartBias);
            const Vec2 arm =
                Eigen::Rotation2Dd(m.pose.yaw) * Vec2(parts[i].at.head<2>());
            const Vec2 r = s.pos.head<2>() - m.pose.xy() - arm;
            const Vec3 jx(1, 0, -arm.y()), jy(0, 1, arm.x());
            h += w * (jx * jx.transpose() + jy * jy.transpose());
            g += w * (jx * r.x() + jy * r.y());
            z += w * (s.pos.z() - parts[i].at.z());
            weights += w;
            if (s.yaw) {  // known mod 180 deg
                const double wy = 1.0 / (rad(3) * rad(3));
                h(2, 2) += wy;
                g(2) += wy * 0.5 * wrap(2 * (*s.yaw - m.pose.yaw));
            }
        }
        const double wh = 1.0 / (rad(20) * rad(20));
        h(2, 2) += wh;
        g(2) += wh * 0.5 * wrap(2 * (hint - m.pose.yaw));
        const Vec3 d = h.ldlt().solve(g);
        m.pose = {m.pose.x + d.x(), m.pose.y + d.y(), z / weights,
                  wrap(m.pose.yaw + d.z())};
    }
}

}  // namespace

// --------------------------------------------------------------- the structs
const std::string& Track::cls() const {
    return std::max_element(
               votes.begin(), votes.end(),
               [](const auto& a, const auto& b) { return a.second < b.second; })
        ->first;
}

std::optional<double> Track::yaw() const {
    return yaw_cos != 0.0 || yaw_sin != 0.0
               ? std::optional(0.5 * std::atan2(yaw_sin, yaw_cos))
               : std::nullopt;
}

double Track::std() const {
    return std::sqrt(
        Eigen::SelfAdjointEigenSolver<Mat3>(cov, Eigen::EigenvaluesOnly)
            .eigenvalues()
            .maxCoeff());
}

int Prop::seen() const {
    return static_cast<int>(std::count_if(
        parts.begin(), parts.end(), [](const auto& p) { return p.track; }));
}

Vec3 Prop::at(double x, double y, double z) const {
    return pose.compose({x, y, z, 0}).xyz();
}

const Part* Prop::part(const Names& labels) const {
    for (const auto& l : labels) {
        for (const auto& p : parts) {
            if (p.cls == l) {
                return &p;
            }
        }
    }
    return nullptr;
}

Vec2 Prop::through(const Vec2& from) const {
    const Vec2 n = heading(pose.yaw);
    return n.dot(pose.xy() - from) < 0 ? Vec2(-n) : n;
}

// ----------------------------------------------------------------- the shape
std::optional<Prop> fit(const PropConfig& shape,
                        const std::vector<Seen>& seen,
                        double hint) {
    Match best;
    std::vector<PropConfig::Part> best_parts;
    for (const bool mirrored : {false, true}) {
        if (mirrored && !shape.mirror) {
            continue;
        }
        auto parts = shape.parts;
        for (auto& p : parts) {
            p.at.y() *= mirrored ? -1 : 1;
        }
        const auto attempt = [&](const Seen& s, const Vec3& at, double yaw) {
            const Vec2 o =
                s.pos.head<2>() - Eigen::Rotation2Dd(yaw) * Vec2(at.head<2>());
            auto m = match(parts, seen,
                           {o.x(), o.y(), s.pos.z() - at.z(), wrap(yaw)}, hint);
            if (m.score > best.score) {
                best = std::move(m);
                best_parts = parts;
            }
        };
        for (const auto& a : seen) {
            for (const auto& p : parts) {
                if (!is(p, a)) {
                    continue;
                }
                const double about = a.yaw.value_or(hint);
                attempt(a, p.at, about);
                attempt(a, p.at, about + kPi);
                for (const auto& b : seen) {
                    for (const auto& q : parts) {
                        const Vec2 want = (q.at - p.at).head<2>();
                        const Vec2 have = (b.pos - a.pos).head<2>();
                        if (&a != &b && is(q, b) && want.norm() > 0.5 &&
                            std::abs(want.norm() - have.norm()) < 0.4) {
                            attempt(a, p.at,
                                    std::atan2(have.y(), have.x()) -
                                        std::atan2(want.y(), want.x()));
                        }
                    }
                }
            }
        }
    }
    if (best.score == -kEndless) {
        return std::nullopt;
    }
    refine(best, best_parts, seen, hint);

    Prop out;
    out.name = shape.name;
    out.pose = best.pose;
    out.std = 0.0;
    Vec2 lo(kEndless, kEndless), hi(-kEndless, -kEndless);
    for (size_t i = 0; i < best_parts.size(); ++i) {
        const auto& p = best_parts[i];
        Part part{p.what, best.pose.compose(pose_at(p.at)).xyz()};
        if (best.of[i] >= 0) {
            const Seen& s = seen[best.of[i]];
            if ((s.pos - part.pos).norm() > 3 * std::sqrt(s.var) + 0.03) {
                part.pos = s.pos;  // the shape is not as measured, eyes first
            }
            part.cls = s.cls;
            part.track = s.track;
            out.std = std::max(out.std, std::sqrt(s.var));
            out.sure |= s.yaw.has_value();
            lo = lo.cwiseMin(p.at.head<2>());
            hi = hi.cwiseMax(p.at.head<2>());
        }
        out.parts.push_back(part);
    }
    out.sure |= (hi - lo).norm() > 0.5;
    for (const auto& need : shape.needs) {
        if (std::none_of(
                out.parts.begin(), out.parts.end(),
                [&](const auto& p) { return p.track && p.cls == need; })) {
            return std::nullopt;
        }
    }
    return out;
}

// -------------------------------------------------------------------- tracks
World::World(const Config& cfg, const std::optional<CourseMap>& map, Pose start)
    : cfg_(cfg), start_(start), here_(start) {
    if (map) {
        map_ = {map->props.begin(), map->props.end()};
    }
    for (const auto& c : cfg.classes) {
        separation_[c.kind] = 0.6;
    }
    // nearer than half of what the shapes allow, two of a kind are one
    for (const auto& p : cfg.props) {
        props_[p.name];
        for (const auto& a : p.parts) {
            for (const auto& b : p.parts) {
                const auto *ca = cfg.find_class(a.what),
                           *cb = cfg.find_class(b.what);
                const std::string ka = ca ? ca->kind : a.what;
                const double d = (a.at - b.at).norm();
                if (&a != &b && ka == (cb ? cb->kind : b.what)) {
                    separation_[ka] = std::min(separation_[ka], d / 2);
                }
            }
        }
    }
}

const ClassConfig& World::cls(const std::string& name) const {
    return *cfg_.find_class(name);
}

void World::add(const std::vector<Detection>& dets,
                double t,
                const Pose& from) {
    here_ = from;
    associate(dets, t);
    housekeeping(t);
    for (const auto& p : cfg_.props) {
        const bool hit =
            std::any_of(dets.begin(), dets.end(), [&](const auto& d) {
                const auto* c = cfg_.find_class(d.cls);
                return c && std::any_of(p.parts.begin(), p.parts.end(),
                                        [&](const auto& q) {
                                            return q.what == c->name ||
                                                   q.what == c->kind;
                                        });
            });
        if (hit || static_cast<int>(props_[p.name].size()) >= p.count) {
            continue;
        }
        note_look(p.name, from, 1);
    }
    refit();
    correct_map();
}

void World::looked(const Pose& from) {
    for (const auto& p : cfg_.props) {
        if (static_cast<int>(props_[p.name].size()) < p.count) {
            note_look(p.name, from, 20);
        }
    }
}

void World::note_look(const std::string& name, const Pose& from, int frames) {
    auto& looks = looks_[name];
    for (auto it = looks.rbegin(); it != looks.rend(); ++it) {
        if (same_view(it->from, from)) {
            it->frames += frames;
            return;
        }
    }
    looks.push_back({from, frames});
}

void World::associate(const std::vector<Detection>& dets, double t) {
    const double dt = std::max(0.0, t - std::exchange(t_, t));
    for (auto& tr : tracks_) {
        tr.cov += Mat3::Identity() * cfg_.world.wander * dt;
    }
    struct Pair {
        double d2;
        size_t det, track;
    };
    std::vector<Pair> pairs;
    for (size_t i = 0; i < dets.size(); ++i) {
        const auto* c = cfg_.find_class(dets[i].cls);
        for (size_t j = 0; c && j < tracks_.size(); ++j) {
            const auto& tr = tracks_[j];
            if (cls(tr.cls()).kind != c->kind) {
                continue;
            }
            const Vec3 r = dets[i].pos - tr.pos;
            const Mat3 s = tr.cov + dets[i].cov;
            const double d2 = r.dot(s.ldlt().solve(r));
            if (d2 < kGate) {
                pairs.push_back({d2, i, j});
            }
        }
    }
    std::sort(pairs.begin(), pairs.end(),
              [](const auto& a, const auto& b) { return a.d2 < b.d2; });
    std::vector<bool> det_used(dets.size()), track_used(tracks_.size());
    const auto note = [&](Track& tr, const Detection& d) {
        tr.votes[d.cls] += cls(d.cls).vote;
        tr.closest = std::min(tr.closest, (d.pos - here_.xyz()).norm());
        tr.recent.emplace_back(t, d.pos);
        if (d.yaw) {
            const double w = tr.yaw() ? 0.2 : 1.0;  // odometry drifts
            tr.yaw_cos = (1 - w) * tr.yaw_cos + w * std::cos(2 * *d.yaw);
            tr.yaw_sin = (1 - w) * tr.yaw_sin + w * std::sin(2 * *d.yaw);
        }
    };
    for (const auto& [d2, i, j] : pairs) {
        if (det_used[i] || track_used[j]) {
            continue;
        }
        det_used[i] = track_used[j] = true;
        Track& tr = tracks_[j];
        const Mat3 k = tr.cov * (tr.cov + dets[i].cov).inverse();
        tr.pos += k * (dets[i].pos - tr.pos);
        tr.cov = (Mat3::Identity() - k) * tr.cov;
        tr.t_last = t;
        tr.confirmed |= ++tr.hits >= cfg_.world.min_hits;
        while (!tr.recent.empty() && t - tr.recent.front().first > 20.0) {
            tr.recent.pop_front();
        }
        note(tr, dets[i]);
    }
    for (size_t i = 0; i < dets.size(); ++i) {
        if (!det_used[i] && cfg_.find_class(dets[i].cls)) {
            Track tr;
            tr.id = next_id_++;
            tr.pos = dets[i].pos;
            tr.cov = dets[i].cov;
            tr.t_last = t;
            note(tr, dets[i]);
            tracks_.push_back(std::move(tr));
        }
    }
}

void World::housekeeping(double t) {
    std::erase_if(tracks_, [&](const auto& tr) {
        return !tr.confirmed && t - tr.t_last > cfg_.world.tentative_s;
    });
    // Two that are nearer than their shape allows are one.
    std::stable_sort(
        tracks_.begin(), tracks_.end(),
        [](const auto& a, const auto& b) { return a.hits > b.hits; });
    for (size_t i = 0; i < tracks_.size(); ++i) {
        const std::string kind = cls(tracks_[i].cls()).kind;
        for (size_t j = tracks_.size() - 1; j > i; --j) {
            const auto& b = tracks_[j];
            if (tracks_[i].confirmed && b.confirmed &&
                cls(b.cls()).kind == kind &&
                (tracks_[i].pos - b.pos).norm() < separation_[kind]) {
                tracks_[i].hits += b.hits;
                tracks_[i].plausible |= b.plausible;
                for (const auto& [c, n] : b.votes) {
                    tracks_[i].votes[c] += n;
                }
                tracks_.erase(tracks_.begin() + static_cast<int64_t>(j));
            }
        }
    }
}

const Track* World::best(const Names& classes) const {
    for (const auto& c : classes) {
        for (const auto& tr : tracks_) {  // most hits first
            if (tr.confirmed && tr.cls() == c) {
                return &tr;
            }
        }
    }
    return nullptr;
}

// --------------------------------------------------------------------- props
Vec2 World::middle(const std::string& but) const {
    Vec2 sum = start_.xy();
    int n = 1;
    for (const auto& [name, found] : props_) {
        if (name != but && !found.empty()) {
            sum += found[0].pose.xy();
            ++n;
        }
    }
    return sum / n;
}

double World::hint(const PropConfig& p) const {
    const auto it = map_.find(p.name);
    if (it != map_.end()) {
        return fit_.compose(it->second).yaw;
    }
    const auto& found = props_.at(p.name);
    for (const auto& q : found) {
        if (q.sure) {
            return q.pose.yaw;
        }
    }
    return found.empty() ? here_.yaw : here_.bearing_to(found[0].pose);
}

std::vector<Seen> World::seen_for(const PropConfig& p,
                                  std::optional<Vec2> near_to) const {
    std::vector<Seen> out;
    for (const auto& tr : tracks_) {
        const auto& c = cls(tr.cls());
        if (tr.confirmed && tr.plausible &&
            std::any_of(p.parts.begin(), p.parts.end(), [&](const auto& q) {
                return q.what == c.name || q.what == c.kind;
            })) {
            const double sd = tr.std();
            out.push_back({tr.id, c.name, c.kind, tr.pos, sd * sd, tr.yaw()});
        }
    }
    if (!out.empty()) {
        // there may be another course next to ours: stay with the one we are
        // sure of, or take the nearest to where it should be
        const bool map = map_.count(p.name) > 0;
        const auto& now = props_.at(p.name);
        const Vec2 m = near_to ? *near_to
                       : p.count == 1 && !now.empty() && now[0].sure
                           ? now[0].pose.xy()
                       : map && !lost(p.name) ? prior(p).at
                                              : middle(p.name);
        const auto off = [&](const Seen& s, const Vec2& from) {
            return (s.pos.head<2>() - from).norm();
        };
        const Vec2 near =
            std::min_element(out.begin(), out.end(), [&](auto& a, auto& b) {
                return off(a, m) < off(b, m);
            })->pos.head<2>();
        double size = 0.5;
        for (const auto& q : p.parts) {
            size = std::max(size, q.at.head<2>().norm());
        }
        const double reach = 2 * size + (map ? 1.5 : 2.0) * p.spread_m + 0.5;
        std::erase_if(out, [&](const auto& s) { return off(s, near) > reach; });
    }
    return out;
}

std::vector<Prop> World::fit_all(const PropConfig& p,
                                 std::vector<Seen> seen) const {
    const double about = hint(p);
    std::vector<Prop> found;
    while (static_cast<int>(found.size()) < p.count) {
        const auto one = fit(p, seen, about);
        if (!one) {
            break;
        }
        std::erase_if(seen, [&](const auto& s) {
            return std::any_of(
                one->parts.begin(), one->parts.end(),
                [&](const auto& q) { return q.track == s.track; });
        });
        found.push_back(*one);
    }
    return found;
}

void World::refit() {
    for (const auto& p : cfg_.props) {
        for (auto& tr : tracks_) {
            if (!tr.confirmed || tr.plausible) {
                continue;
            }
            const auto& c = cls(tr.cls());
            for (const auto& q : p.parts) {
                if (q.what == c.name || q.what == c.kind) {
                    tr.plausible = plausible(p, tr.pos.head<2>());
                    break;
                }
            }
        }
        const auto& found = props_[p.name] = fit_all(p, seen_for(p));
        int seen = 0;
        for (const auto& f : found) {
            seen += f.seen();
        }
        if (seen > 0 && seen >= best_[p.name].seen) {
            best_[p.name] = {seen, found};
        }
    }
}

const std::vector<Prop>& World::props(const std::string& name) const {
    return props_.at(name);
}

std::optional<Prop> World::fresh(const Prop& prop, double since) const {
    std::vector<Seen> seen;
    for (const auto& part : prop.parts) {
        for (const auto& tr : tracks_) {
            if (tr.id != part.track) {
                continue;
            }
            std::vector<Vec3> at;
            for (const auto& [t, pos] : tr.recent) {
                if (t >= since) {
                    at.push_back(pos);
                }
            }
            if (at.size() >= 6) {
                const auto& c = cls(tr.cls());
                seen.push_back({tr.id, c.name, c.kind, median(at),
                                0.03 * 0.03 / static_cast<double>(at.size()),
                                tr.yaw()});
            }
        }
    }
    return seen.empty() ? std::nullopt
                        : fit(*cfg_.find_prop(prop.name), seen, prop.pose.yaw);
}

void World::forget(const Prop& prop) {
    std::erase_if(tracks_, [&](const auto& tr) {
        return std::any_of(prop.parts.begin(), prop.parts.end(),
                           [&](const auto& p) { return p.track == tr.id; });
    });
    refit();
}

// ------------------------------------------------------------ map and search
/** The most likely shift and turn of the whole map. One prop moves it part of
 * the way, for each is drawn a bit off on its own. */
void World::correct_map() {
    const auto& w = cfg_.world;
    struct Pair {
        Vec2 map, seen;
    };
    std::vector<Pair> pairs;
    for (const auto& p : cfg_.props) {
        const auto& found = props_[p.name];
        const auto it = map_.find(p.name);
        if (it == map_.end() || static_cast<int>(found.size()) < p.count) {
            continue;
        }
        Vec2 mean = Vec2::Zero();
        for (const auto& f : found) {
            mean += f.pose.xy() / static_cast<double>(found.size());
        }
        pairs.push_back({it->second.xy(), mean});
    }
    // a prop that was moved must not take the others along: the further off,
    // the less it counts
    Vec3 x = Vec3::Zero();
    for (int round = 0; round < 5; ++round) {
        Mat3 h = Vec3(1 / (w.start_sigma * w.start_sigma),
                      1 / (w.start_sigma * w.start_sigma),
                      1 / (w.turn_sigma * w.turn_sigma))
                     .asDiagonal();
        Vec3 g = Vec3::Zero();
        for (const auto& [q, seen] : pairs) {
            const Vec2 arm = q - start_.xy(), r = seen - q;
            const Vec3 jx(1, 0, -arm.y()), jy(0, 1, arm.x());
            const Vec2 off = r - Vec2(jx.dot(x), jy.dot(x));
            const double s2 = w.map_sigma * w.map_sigma;
            const double c = 1 / (1 + off.squaredNorm() / (4 * s2));
            const double k = c * c / s2;
            h += k * (jx * jx.transpose() + jy * jy.transpose());
            g += k * (jx * r.x() + jy * r.y());
        }
        x = h.ldlt().solve(g);
    }
    const Vec2 shift = x.head<2>() + start_.xy() -
                       Vec2(Eigen::Rotation2Dd(x.z()) * start_.xy());
    fit_ = {shift.x(), shift.y(), 0.0, x.z()};
}

World::Prior World::prior(const PropConfig& p) const {
    const auto it = map_.find(p.name);
    if (it == map_.end()) {
        // between the props found, or further the way the course goes
        Vec2 far = start_.xy();
        int n = 0;
        for (const auto& [name, found] : props_) {
            if (name != p.name && !found.empty()) {
                ++n;
                const Vec2 at = found.back().pose.xy();
                if ((at - start_.xy()).norm() > (far - start_.xy()).norm()) {
                    far = at;
                }
            }
        }
        const Vec2 way = far - start_.xy();
        return {n >= 3  ? middle(p.name)
                : n > 0 ? Vec2(far + 5 * way.normalized())
                        : Vec2(start_.xy() + 3 * heading(start_.yaw)),
                5.0};
    }
    const auto& w = cfg_.world;
    return {fit_.compose(it->second).xy(),
            std::hypot(std::hypot(w.map_sigma, w.start_sigma), p.spread_m / 2)};
}

bool World::visible(const PropConfig& p,
                    double z,
                    const Pose& from,
                    const Vec2& at) const {
    if ((at - from.xy()).norm() > std::max(p.sees_m, 5.0)) {
        return false;
    }
    const Pose q = from.to_local({at.x(), at.y(), 0, 0});
    const double r = std::hypot(q.x, q.y);
    if (p.down_camera) {
        const double up = std::max(0.0, z - from.z);
        const auto& cam = cfg_.vehicle.down;
        return std::abs(q.x - cam.offset.x()) < up * std::tan(cam.vfov / 2) &&
               std::abs(q.y - cam.offset.y()) < up * std::tan(cam.hfov / 2);
    }
    return r > 0.5 && r < p.sees_m &&
           std::abs(std::atan2(q.y, q.x)) < 0.45 * cfg_.vehicle.front.hfov;
}

/** How likely it is here: as on the map, or anywhere if the map is wrong, less
 * what was looked at. A look never rules a place out: glare lasts. */
/** The chance that the map is all wrong about it. */
double World::stray(const PropConfig& p) const {
    const auto it = missed_.find(p.name);
    const int n = it != missed_.end() ? it->second : 0;
    return 1 - (1 - cfg_.world.stray) * std::pow(0.2, n);
}

void World::missed(const std::string& name) {
    if (missed_[name]++ > 0 || !map_.count(name)) {
        looks_[name].clear();
    }
}

/** Near where one of our props should be, so not in the next lane. */
bool World::on_course(const Vec2& at) const {
    return std::any_of(map_.begin(), map_.end(), [&](const auto& m) {
        return (fit_.compose(m.second).xy() - at).norm() < kLane;
    });
}

double World::density(const PropConfig& p,
                      const Prior& q,
                      const Vec2& at,
                      const std::optional<double>& facing) const {
    if (p.one_sided && !facing) {
        double all = 0.0;
        for (int k = 0; k < 4; ++k) {
            all += density(p, q, at, k * kPi / 2);
        }
        return all;
    }
    const double s2 = q.sigma * q.sigma, r2 = (at - q.at).squaredNorm();
    double d = (1 - stray(p)) * std::exp(-0.5 * r2 / s2) / (2 * kPi * s2);
    // not where the map says: it may be further off, or anywhere on the course
    const double wide = lost(p.name) ? 0.5 : 0.0;
    if (wide > 0 && on_course(at)) {
        d += wide * stray(p) /
             (static_cast<double>(map_.size()) * kPi * kLane * kLane);
    }
    if (r2 < kStrayRadius * kStrayRadius) {
        d += (1 - wide) * stray(p) / (kPi * kStrayRadius * kStrayRadius);
    }
    const auto it = looks_.find(p.name);
    if (it != looks_.end()) {
        const double z = guess(p.name).z;
        for (const auto& l : it->second) {
            if (visible(p, z, l.from, at) && faces(facing, at, l.from)) {
                d *= std::max(0.2, std::pow(0.85, l.frames));
            }
        }
    }
    return facing ? d / 4 : d;
}

bool World::plausible(const PropConfig& p, const Vec2& at) const {
    if (!map_.count(p.name)) {
        return true;
    }
    if (on_course(at)) {
        return true;  // moved since the map was drawn, eyes before map
    }
    const auto q = prior(p);
    const double here = density(p, q, at);
    // once the likely places are looked at, the unlikely ones will do
    double most = 0.0;
    for (int i = -4; i <= 4; ++i) {
        for (int k = -4; k <= 4; ++k) {
            most = std::max(most,
                            density(p, q, q.at + 0.5 * q.sigma * Vec2(i, k)));
        }
    }
    return here > 0.01 * most;
}

CourseMap World::learned() const {
    CourseMap out;
    for (const auto& p : cfg_.props) {
        auto found = props_.at(p.name);
        if (found.empty()) {
            continue;
        }
        if (!has_map(p.name)) {
            // two of them, one in the next lane: ours is the one driven up to
            const Track* ours = nullptr;
            for (const auto& tr : tracks_) {
                const auto& c = cls(tr.cls());
                if (tr.confirmed && (!ours || tr.closest < ours->closest) &&
                    std::any_of(p.parts.begin(), p.parts.end(),
                                [&](const auto& q) {
                                    return q.what == c.name || q.what == c.kind;
                                })) {
                    ours = &tr;
                }
            }
            if (ours) {
                const auto again =
                    fit_all(p, seen_for(p, Vec2(ours->pos.head<2>())));
                found = again.empty() ? found : again;
            }
        }
        const auto middle = [](const std::vector<Prop>& all) {
            Vec3 mean = Vec3::Zero();
            for (const auto& f : all) {
                mean += f.pose.xyz() / static_cast<double>(all.size());
            }
            return mean;
        };
        // what was seen well once may be half forgotten by now
        const auto& best = best_.at(p.name).props;
        if ((middle(best) - middle(found)).head<2>().norm() <
            p.spread_m + 1.0) {
            found = best;
        }
        out.props.emplace_back(p.name,
                               pose_at(middle(found), found[0].pose.yaw));
    }
    return out;
}

Pose World::guess(const std::string& name) const {
    const auto& found = props_.at(name);
    if (!found.empty()) {
        return found[0].pose;
    }
    const auto it = map_.find(name);
    return it != map_.end()
               ? fit_.compose(it->second)
               : here_.compose({3.0, 0, 0, 0})
                     .with_z(start_.z + cfg_.start_depth +
                             (cfg_.find_prop(name)->down_camera ? 1.0 : 0.0));
}

World::View World::next_view(const std::string& name,
                             const Pose& here,
                             const std::optional<Pose>& around) const {
    const auto& p = *cfg_.find_prop(name);
    const Prior q = around ? Prior{around->xy(), 1.0} : prior(p);
    struct Cell {
        Vec2 at;
        double mass;
        std::optional<double> facing;
    };
    const int ways = p.one_sided ? 4 : 1;
    std::vector<Cell> cells;
    const double reach = !around && stray(p) > 0.5
                             ? kStrayRadius
                             : std::min(3 * q.sigma + 2, kStrayRadius),
                 side = 0.6;
    const int n = static_cast<int>(std::ceil(reach / side));
    double total = 0.0;
    const bool all = !around && lost(name);
    Vec2 lo = q.at - Vec2(n, n) * side, hi = q.at + Vec2(n, n) * side;
    if (all) {
        for (const auto& [_, pose] : map_) {
            const Vec2 m = fit_.compose(pose).xy();
            lo = lo.cwiseMin(m - Vec2(kLane, kLane));
            hi = hi.cwiseMax(m + Vec2(kLane, kLane));
        }
    }
    const int nx = static_cast<int>(std::lround((hi - lo).x() / side)),
              ny = static_cast<int>(std::lround((hi - lo).y() / side));
    for (int i = 0; i <= nx; ++i) {
        for (int k = 0; k <= ny; ++k) {
            const Vec2 at = lo + side * Vec2(i, k);
            for (int j = 0; j < ways; ++j) {
                const auto facing =
                    p.one_sided ? std::optional(j * kPi / 2) : std::nullopt;
                const double m = density(p, q, at, facing) * side * side;
                if (m > 0) {
                    cells.push_back({at, m, facing});
                    total += m;
                }
            }
        }
    }
    std::vector<Pose> from;
    const auto turned = [&](const Vec2& at) {
        for (int k = 0; k < 12; ++k) {
            from.push_back({at.x(), at.y(), here.z, here.yaw + k * kPi / 6});
        }
    };
    if (!p.down_camera) {
        turned(here.xy());
    }
    std::sort(cells.begin(), cells.end(),
              [](const auto& a, const auto& b) { return a.mass > b.mass; });
    // where a wide area is as likely, from all over it
    const size_t likely = static_cast<size_t>(std::count_if(
        cells.begin(), cells.end(),
        [&](const auto& c) { return c.mass > 0.5 * cells[0].mass; }));
    const size_t step =
        all ? std::max<size_t>(10 * ways, likely / 30) : 10 * ways;
    for (size_t i = 0; i < std::min<size_t>(cells.size(), 20 * step);
         i += step) {
        const Vec2 at = cells[i].at;
        if (p.down_camera) {
            // the camera over it, not the middle of the vehicle
            const double yaw = (at - here.xy()).norm() > 0.5
                                   ? here.bearing_to({at.x(), at.y(), 0, 0})
                                   : here.yaw;
            const Vec2 c = at - Eigen::Rotation2Dd(yaw) *
                                    Vec2(cfg_.vehicle.down.offset.head<2>());
            from.push_back({c.x(), c.y(), here.z, yaw});
            continue;
        }
        for (int k = 0; k < 8; ++k) {
            const Vec2 v = at - (p.view_m + 0.5) * heading(k * kPi / 4);
            from.push_back({v.x(), v.y(), here.z, k * kPi / 4});
        }
    }
    const double z = guess(name).z;
    /** Looked from there twice: a third time shows nothing new, it may be edge
     * on or hidden from there. Twice, the camera may have been blind. */
    const auto used = [&](const Pose& f) {
        const auto it = looks_.find(name);
        return it != looks_.end() &&
               std::any_of(it->second.begin(), it->second.end(),
                           [&](const auto& l) {
                               return l.frames >= 40 && same_view(l.from, f);
                           });
    };
    View best{here, 0.0};  // nothing left to look from
    double rate = -1.0;
    for (const auto& f : from) {
        if (used(f)) {
            continue;
        }
        double mass = 0.0;
        for (const auto& c : cells) {
            if (visible(p, z, f, c.at) && faces(c.facing, c.at, f)) {
                mass += c.mass;
            }
        }
        const double s =
            3.0 + here.dist_xy(f) / cfg_.vehicle.speed +
            std::abs(wrap(f.yaw - here.yaw)) / cfg_.vehicle.turn_rate;
        if (mass / s > rate) {
            rate = mass / s;
            best = {f, total};
        }
    }
    best.from.yaw = wrap(best.from.yaw);
    best.from.z = p.down_camera ? here.z : (around ? around->z : guess(name).z);
    return best;
}

}  // namespace vortex::mission
