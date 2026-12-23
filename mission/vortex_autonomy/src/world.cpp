#include "vortex_autonomy/world.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace vortex::autonomy {

namespace {

constexpr double kChi2_3d_99 = 11.34;
constexpr double kNoMatch = 1e6;

/** Row -> column of the cheapest assignment (Hungarian), -1 for none. */
std::vector<int> assign(const Eigen::MatrixXd& cost) {
    if (cost.rows() > cost.cols()) {
        const auto by_col = assign(cost.transpose());
        std::vector<int> out(cost.rows(), -1);
        for (size_t c = 0; c < by_col.size(); ++c) {
            out[by_col[c]] = static_cast<int>(c);
        }
        return out;
    }
    const int n = static_cast<int>(cost.rows());
    const int m = static_cast<int>(cost.cols());
    std::vector<double> u(n + 1), v(m + 1);
    std::vector<int> row_of(m + 1), way(m + 1);
    for (int i = 1; i <= n; ++i) {
        row_of[0] = i;
        int j0 = 0;
        std::vector<double> least(m + 1,
                                  std::numeric_limits<double>::infinity());
        std::vector<bool> used(m + 1, false);
        do {
            used[j0] = true;
            const int i0 = row_of[j0];
            double delta = std::numeric_limits<double>::infinity();
            int j1 = 0;
            for (int j = 1; j <= m; ++j) {
                if (used[j]) {
                    continue;
                }
                const double c = cost(i0 - 1, j - 1) - u[i0] - v[j];
                if (c < least[j]) {
                    least[j] = c;
                    way[j] = j0;
                }
                if (least[j] < delta) {
                    delta = least[j];
                    j1 = j;
                }
            }
            for (int j = 0; j <= m; ++j) {
                if (used[j]) {
                    u[row_of[j]] += delta;
                    v[j] -= delta;
                } else {
                    least[j] -= delta;
                }
            }
            j0 = j1;
        } while (row_of[j0] != 0);
        do {
            const int j1 = way[j0];
            row_of[j0] = row_of[j1];
            j0 = j1;
        } while (j0 != 0);
    }
    std::vector<int> out(n, -1);
    for (int j = 1; j <= m; ++j) {
        if (row_of[j] > 0) {
            out[row_of[j] - 1] = j - 1;
        }
    }
    return out;
}

const std::string& most_voted(const Track& tr) {
    return std::max_element(
               tr.votes.begin(), tr.votes.end(),
               [](const auto& a, const auto& b) { return a.second < b.second; })
        ->first;
}

}  // namespace

double Track::std() const {
    return std::sqrt(
        Eigen::SelfAdjointEigenSolver<Mat3>(cov, Eigen::EigenvaluesOnly)
            .eigenvalues()
            .maxCoeff());
}

World::World(const Config& cfg) : cfg_(cfg) {
    for (const auto& a : cfg.areas) {
        for (const auto& c : a.classes) {
            area_of_[c] = a.name;
        }
    }
}

const ClassConfig& World::cls(const std::string& name) const {
    if (const auto* c = cfg_.find_class(name)) {
        return *c;
    }
    throw std::runtime_error("no class named " + name);
}

void World::add(const std::vector<Detection>& dets, double t) {
    const double dt = std::max(0.0, t - t_);
    t_ = t;
    for (auto& tr : tracks_) {
        tr->cov += Mat3::Identity() * cfg_.world.process_noise * dt;
    }
    std::vector<std::pair<std::string, std::vector<const Detection*>>> groups;
    for (const auto& d : dets) {
        const auto* c = cfg_.find_class(d.cls);
        if (!c) {
            continue;
        }
        auto it =
            std::find_if(groups.begin(), groups.end(),
                         [&](const auto& g) { return g.first == c->group; });
        if (it == groups.end()) {
            it = groups.insert(groups.end(), {c->group, {}});
        }
        it->second.push_back(&d);
    }
    for (const auto& [group, ds] : groups) {
        associate(group, ds, t);
    }
    housekeeping(t);
}

void World::vote(Track& tr, const std::string& name, double weight) {
    auto it = std::find_if(tr.votes.begin(), tr.votes.end(),
                           [&](const auto& v) { return v.first == name; });
    if (it == tr.votes.end()) {
        tr.votes.emplace_back(name, weight);
    } else {
        it->second += weight;
    }
    tr.cls = most_voted(tr);
}

void World::recount(Track& tr, const std::vector<std::string>& classes) {
    std::vector<std::string> read;
    for (const auto& c : classes) {
        if (cls(c).vote >= 1.0) {
            read.push_back(c);
        }
    }
    if (read.empty()) {
        return;
    }
    tr.votes.clear();
    for (const auto& c : read) {
        vote(tr, c, cls(c).vote);
    }
}

void World::associate(const std::string& group,
                      const std::vector<const Detection*>& dets,
                      double t) {
    std::vector<TrackPtr> trs;
    for (const auto& tr : tracks_) {
        if (cls(tr->cls).group == group) {
            trs.push_back(tr);
        }
    }
    std::vector<bool> matched(dets.size(), false);
    if (!trs.empty()) {
        Eigen::MatrixXd cost =
            Eigen::MatrixXd::Constant(dets.size(), trs.size(), kNoMatch);
        for (size_t i = 0; i < dets.size(); ++i) {
            for (size_t j = 0; j < trs.size(); ++j) {
                const Vec3 r = dets[i]->pos - trs[j]->pos;
                const Mat3 s = trs[j]->cov + dets[i]->cov;
                const double d2 = r.dot(s.partialPivLu().solve(r));
                if (d2 < kChi2_3d_99) {
                    cost(i, j) = d2;
                }
            }
        }
        const auto to = assign(cost);
        for (size_t i = 0; i < to.size(); ++i) {
            if (to[i] >= 0 && cost(i, to[i]) < kNoMatch) {
                update(*trs[to[i]], *dets[i], t);
                matched[i] = true;
            }
        }
    }
    for (size_t i = 0; i < dets.size(); ++i) {
        if (!matched[i]) {
            spawn(*dets[i], t);
        }
    }
}

void World::update(Track& tr, const Detection& d, double t) {
    const Mat3 k = tr.cov * (tr.cov + d.cov).inverse();
    tr.pos += k * (d.pos - tr.pos);
    tr.cov = (Mat3::Identity() - k) * tr.cov;
    ++tr.hits;
    tr.t_last = t;
    while (!tr.recent.empty() && t - tr.recent.front().t >= 20.0) {
        tr.recent.pop_front();
    }
    tr.recent.push_back({t, d.pos, d.cls});
    vote(tr, d.cls, cls(d.cls).vote);
    if (d.yaw) {
        const double w = 0.2;  // recent views count more (drift)
        tr.yaw_cos = (1 - w) * tr.yaw_cos + w * std::cos(2 * *d.yaw);
        tr.yaw_sin = (1 - w) * tr.yaw_sin + w * std::sin(2 * *d.yaw);
        tr.yaw = 0.5 * std::atan2(tr.yaw_sin, tr.yaw_cos);
    }
    if (tr.hits >= cfg_.world.min_hits) {
        tr.confirmed = true;
    }
}

void World::spawn(const Detection& d, double t) {
    auto tr = std::make_shared<Track>();
    tr->id = next_id_++;
    tr->pos = d.pos;
    tr->cov = d.cov;
    tr->t_last = t;
    vote(*tr, d.cls, cls(d.cls).vote);
    if (d.yaw) {
        tr->yaw = wrap(*d.yaw);
        tr->yaw_cos = std::cos(2 * *d.yaw);
        tr->yaw_sin = std::sin(2 * *d.yaw);
    }
    tracks_.push_back(tr);
}

void World::forget(const Track& tr) {
    std::erase_if(tracks_, [&](const auto& o) { return o.get() == &tr; });
}

void World::housekeeping(double t) {
    std::erase_if(tracks_, [&](const auto& tr) {
        return !tr->confirmed &&
               t - tr->t_last >= cfg_.world.tentative_timeout_s;
    });
    // Two confirmed objects of one group closer than it allows are one object.
    const auto gone = [&](const TrackPtr& tr) {
        return std::find(tracks_.begin(), tracks_.end(), tr) == tracks_.end();
    };
    const auto all = tracks_;
    for (const auto& a : all) {
        for (const auto& b : all) {
            if (a == b || !a->confirmed || !b->confirmed || gone(a) ||
                gone(b)) {
                continue;
            }
            const auto &ca = cls(a->cls), &cb = cls(b->cls);
            if (ca.group != cb.group ||
                (a->pos - b->pos).head<2>().norm() >=
                    std::min(ca.min_separation, cb.min_separation)) {
                continue;
            }
            const auto& keep = a->hits >= b->hits ? a : b;
            const auto& drop = a->hits >= b->hits ? b : a;
            keep->hits += drop->hits;
            keep->passed |= drop->passed;
            for (const auto& [c, n] : drop->votes) {
                vote(*keep, c, n);
            }
            std::erase(tracks_, drop);
        }
    }
}

std::vector<TrackPtr> World::get(const std::string& name) const {
    std::vector<TrackPtr> out;
    for (const auto& tr : tracks_) {
        if (tr->cls == name && tr->confirmed && in_area(*tr)) {
            out.push_back(tr);
        }
    }
    std::stable_sort(out.begin(), out.end(), [](const auto& a, const auto& b) {
        return a->hits > b->hits;
    });
    const size_t most = cls(name).max_count;
    if (out.size() > most) {
        out.resize(most);
    }
    return out;
}

std::vector<TrackPtr> World::get_any(
    const std::vector<std::string>& classes) const {
    std::vector<TrackPtr> out;
    for (const auto& c : classes) {
        const auto some = get(c);
        out.insert(out.end(), some.begin(), some.end());
    }
    return out;
}

TrackPtr World::by_id(int id) const {
    for (const auto& tr : tracks_) {
        if (tr->id == id) {
            return tr;
        }
    }
    return nullptr;
}

const Pose* World::prior(const std::string& area) const {
    for (const auto& [name, p] : prior_) {
        if (name == area) {
            return &p;
        }
    }
    return nullptr;
}

// An object only counts if it is where the map allows (area radius + 3 map
// sigma), so props of a neighbouring course never do.
bool World::in_area(const Track& tr) const {
    const auto it = area_of_.find(tr.cls);
    if (!cfg_.world.map_gate || it == area_of_.end() ||
        map_wrong_.count(it->second)) {
        return true;
    }
    const Pose* p = prior(it->second);
    if (!p) {
        return true;
    }
    const Pose c = fit_.compose(*p);
    const double r =
        cfg_.find_area(it->second)->radius + 3.0 * cfg_.world.map_sigma;
    return std::hypot(tr.pos.x() - c.x, tr.pos.y() - c.y) < r;
}

bool World::distrust_map(const std::string& area) {
    map_wrong_.insert(area);
    const auto* a = cfg_.find_area(area);
    return a && !get_any(a->classes).empty();
}

void World::set_prior(std::vector<std::pair<std::string, Pose>> areas,
                      const Pose& start) {
    prior_ = std::move(areas);
    prior_about_ = start.xy();
}

// Centre of what we saw of an area, weighted by certainty. With complete only
// when all its objects are seen, so the centre means the same as on the map.
std::optional<Pose> World::area_seen(const std::string& area,
                                     bool complete) const {
    const auto* a = cfg_.find_area(area);
    if (!a) {
        return std::nullopt;
    }
    const auto trs = get_any(a->classes);
    if (trs.empty() || (complete && static_cast<int>(trs.size()) < a->count)) {
        return std::nullopt;
    }
    Vec3 sum = Vec3::Zero();
    double weight = 0.0;
    std::optional<double> yaw;
    for (const auto& tr : trs) {
        const double w = 1.0 / tr->cov.trace();
        sum += tr->pos * w;
        weight += w;
        if (!yaw) {
            yaw = tr->yaw;
        }
    }
    return pose_at(sum / weight, yaw.value_or(0.0));
}

double World::direction(const Track& tr, const Pose& robot) const {
    if (tr.yaw) {
        return *tr.yaw;
    }
    const AreaConfig* area = nullptr;
    for (const auto& a : cfg_.areas) {
        if (std::count(a.classes.begin(), a.classes.end(), tr.cls)) {
            area = &a;
            break;
        }
    }
    if (area && !cls(tr.cls).obstacle_points.empty()) {
        Vec2 far = Vec2::Zero();
        for (const auto& o : get_any(area->classes)) {
            const Vec2 d = (o->pos - tr.pos).head<2>();
            if (d.norm() > far.norm()) {
                far = d;
            }
        }
        if (far.norm() > 0.8) {
            return std::atan2(far.x(), -far.y());
        }
    }
    if (area && !map_wrong(area->name)) {
        if (const Pose* p = prior(area->name)) {
            return fit_.compose(*p).yaw;
        }
    }
    return std::atan2(tr.pos.y() - robot.y, tr.pos.x() - robot.x);
}

std::optional<Pose> World::area_guess(const std::string& area) const {
    if (const auto seen = area_seen(area, false)) {
        return seen;
    }
    if (const Pose* p = prior(area)) {
        return fit_.compose(*p);
    }
    return std::nullopt;
}

std::vector<std::pair<std::string, Pose>> World::fitted_map() const {
    auto out = prior_;
    for (auto& [name, p] : out) {
        p = fit_.compose(p);
    }
    return out;
}

// The most likely shift and turn of the whole map. One area seen moves the map
// only part of the way, since that area has its own error; each further area
// adds evidence. Rough fixes (a pinger) count for little.
void World::refit_prior() {
    const auto& w = cfg_.world;
    Mat3 h = Mat3::Zero();
    Vec3 g = Vec3::Zero();
    bool any = false;
    for (const auto& [name, p] : prior_) {
        const auto s = area_seen(name, true);
        if (!s) {
            continue;
        }
        any = true;
        double least = std::numeric_limits<double>::infinity();
        for (const auto& tr : get_any(cfg_.find_area(name)->classes)) {
            least = std::min(least, tr->cov.topLeftCorner<2, 2>().trace() / 2);
        }
        const double weight = 1.0 / (w.map_sigma * w.map_sigma + least);
        // seen = p + shift + turn * (-dy, dx), a small turn about the start
        const Vec3 along(1, 0, -(p.y - prior_about_.y()));
        const Vec3 aside(0, 1, p.x - prior_about_.x());
        h += weight * (along * along.transpose() + aside * aside.transpose());
        g += weight * (along * (s->x - p.x) + aside * (s->y - p.y));
    }
    if (!any) {
        return;
    }
    h(0, 0) += 1.0 / (w.map_start_sigma * w.map_start_sigma);
    h(1, 1) += 1.0 / (w.map_start_sigma * w.map_start_sigma);
    h(2, 2) += 1.0 / (w.map_rot_sigma * w.map_rot_sigma);
    const Vec3 x = h.partialPivLu().solve(g);
    const Vec2 turned = Eigen::Rotation2Dd(x.z()) * prior_about_;
    const Vec2 shift = x.head<2>() + prior_about_ - turned;
    fit_ = {shift.x(), shift.y(), 0.0, x.z()};
}

}  // namespace vortex::autonomy
