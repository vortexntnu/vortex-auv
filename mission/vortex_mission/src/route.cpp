#include "vortex_mission/route.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace vortex::mission {

std::vector<Obstacle> obstacles(const World& world, const Config& cfg) {
    // half the diagonal: the vehicle may turn on the way
    const double hull =
        std::hypot(cfg.vehicle.size.x(), cfg.vehicle.size.y()) / 2 +
        cfg.vehicle.clearance;
    std::vector<Obstacle> out;
    for (const auto& p : cfg.props) {
        for (const auto& prop : world.props(p.name)) {
            const double over = p.solid_top ? prop.pose.z + *p.solid_top -
                                                  cfg.vehicle.size.z() / 2 -
                                                  cfg.vehicle.clearance
                                            : -1e9;
            for (size_t i = 0; i < p.solid.size(); ++i) {
                const auto add = [&](const Vec2& s) {
                    out.push_back({prop.at(s.x(), s.y()).head<2>(),
                                   p.solid_radius + hull, over});
                };
                add(p.solid[i]);
                // a narrow opening is not a way to somewhere else
                if (i && (p.solid[i] - p.solid[i - 1]).norm() < 4 * hull) {
                    add((p.solid[i] + p.solid[i - 1]) / 2);
                }
            }
        }
    }
    for (const auto& tr : world.tracks()) {
        const double r = cfg.find_class(tr.cls())->solid;
        if (r > 0 && tr.confirmed) {
            out.push_back({tr.pos.head<2>(), r + hull});
        }
    }
    return out;
}

bool blocked(const Vec2& p, const Vec2& q, const std::vector<Obstacle>& obs) {
    const Vec2 pq = q - p;
    const double len2 = std::max(pq.squaredNorm(), 1e-9);
    return std::any_of(obs.begin(), obs.end(), [&](const Obstacle& o) {
        const double k = std::clamp((o.at - p).dot(pq) / len2, 0.0, 1.0);
        const double near = (p + k * pq - o.at).norm();
        const double ends = std::min((p - o.at).norm(), (q - o.at).norm());
        return near < std::min(o.radius, ends - 0.02);
    });
}

namespace {

/** Where the way from p, inside, to q leaves the obstacle. */
Vec2 edge(const Vec2& p, const Vec2& q, const Obstacle& o) {
    const Vec2 way = (q - p).normalized(), r = p - o.at;
    const double b = r.dot(way), out = 1.02 * o.radius;
    return p + way * (-b + std::sqrt(b * b - r.squaredNorm() + out * out));
}

std::vector<Pose> around(const Pose& start,
                         const Pose& goal,
                         const std::vector<Obstacle>& obs) {
    if (obs.empty()) {
        return {goal};
    }
    const Vec2 a = start.xy();
    Vec2 b = goal.xy();
    for (int k = 0; k < 4; ++k) {
        const auto& o = *std::min_element(
            obs.begin(), obs.end(), [&](const auto& l, const auto& r) {
                return (b - l.at).norm() - l.radius <
                       (b - r.at).norm() - r.radius;
            });
        const double d = (b - o.at).norm();
        if (d >= o.radius) {
            break;
        }
        const Vec2 out =
            d > 1e-6 ? Vec2((b - o.at) / d)
                     : Vec2((a - o.at) / std::max((a - o.at).norm(), 1e-6));
        b = o.at + out * (o.radius + 0.02);
    }
    const Pose end{b.x(), b.y(), goal.z, goal.yaw};
    if (!blocked(a, b, obs)) {
        return {end};
    }

    // Corners of an octagon around each circle, and the shortest way over them.
    const double ring = 1.0 / std::cos(kPi / 8) + 0.05;
    std::vector<Vec2> nodes{a, b};
    for (const auto& o : obs) {
        for (int k = 0; k < 8; ++k) {
            const Vec2 p = o.at + o.radius * ring * heading(k * kPi / 4);
            if (std::none_of(obs.begin(), obs.end(), [&](const auto& q) {
                    return (p - q.at).norm() < q.radius;
                })) {
                nodes.push_back(p);
            }
        }
    }
    const size_t n = nodes.size();
    std::vector<double> dist(n, std::numeric_limits<double>::infinity());
    std::vector<size_t> from(n, 0);
    std::vector<bool> done(n, false);
    dist[0] = 0.0;
    while (true) {
        size_t i = n;
        for (size_t k = 0; k < n; ++k) {
            if (!done[k] && std::isfinite(dist[k]) &&
                (i == n || dist[k] < dist[i])) {
                i = k;
            }
        }
        if (i == n) {
            return {end};  // boxed in: go straight
        }
        if (i == 1) {
            break;
        }
        done[i] = true;
        for (size_t k = 0; k < n; ++k) {
            const double d = dist[i] + (nodes[i] - nodes[k]).norm();
            if (!done[k] && d < dist[k] && !blocked(nodes[i], nodes[k], obs)) {
                dist[k] = d;
                from[k] = i;
            }
        }
    }
    std::vector<Pose> path{end};
    for (size_t k = from[1]; k != 0; k = from[k]) {
        path.push_back({nodes[k].x(), nodes[k].y(), goal.z, goal.yaw});
    }
    std::reverse(path.begin(), path.end());
    return path;
}

}  // namespace

std::vector<Pose> route(const Pose& start,
                        const Pose& goal,
                        const std::vector<Obstacle>& obs) {
    Pose from = start, to = goal;
    std::vector<Pose> up, down;
    std::vector<Obstacle> high;
    for (const auto& o : obs) {
        if (std::max(start.z, goal.z) <= o.over) {
            continue;
        }
        const double a = (start.xy() - o.at).norm(),
                     b = (goal.xy() - o.at).norm();
        const bool low = o.over > 0;  // there is water to go over it
        if (low && b < o.radius && goal.z <= o.over) {
            if (a < o.radius) {
                continue;  // straight up over it
            }
            const Vec2 in = edge(goal.xy(), start.xy(), o);
            to = {in.x(), in.y(), goal.z, goal.yaw};
            down = {goal};
        } else if (low && a < o.radius) {
            const double z = std::min(start.z, o.over);
            if (z < start.z) {
                up.push_back(start.with_z(z));
            }
            const Vec2 out =
                b > o.radius ? edge(start.xy(), goal.xy(), o)
                : a > 1e-6
                    ? Vec2(o.at + (start.xy() - o.at) / a * 1.02 * o.radius)
                    : Vec2(o.at + 1.02 * o.radius * heading(start.yaw));
            from = {out.x(), out.y(), z, goal.yaw};
            up.push_back(from);
        }
        high.push_back(o);
    }
    auto path = around(from, to, high);
    path.insert(path.begin(), up.begin(), up.end());
    path.insert(path.end(), down.begin(), down.end());
    return path;
}

}  // namespace vortex::mission
