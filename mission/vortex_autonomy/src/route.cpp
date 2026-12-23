#include "vortex_autonomy/route.hpp"

#include <algorithm>
#include <limits>

namespace vortex::autonomy {

std::vector<Obstacle> obstacles(const World& world,
                                const Config& cfg,
                                const Pose& robot) {
    // half the diagonal: the vehicle may turn on the way
    const double hull =
        std::hypot(cfg.vehicle.size.x(), cfg.vehicle.size.y()) / 2 +
        cfg.vehicle.clearance;
    std::vector<Obstacle> out;
    for (const auto& c : cfg.classes) {
        if (c.obstacle_radius <= 0.0) {
            continue;
        }
        for (const auto& tr : world.get(c.name)) {
            const Vec2 at = tr->pos.head<2>();
            if (c.obstacle_points.empty()) {
                out.push_back({at, c.obstacle_radius + hull});
                continue;
            }
            const Eigen::Rotation2Dd turn(world.direction(*tr, robot));
            for (const auto& p : c.obstacle_points) {
                out.push_back({at + turn * p, c.obstacle_radius + hull});
            }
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

std::vector<Pose> route(const Pose& start,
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

}  // namespace vortex::autonomy
