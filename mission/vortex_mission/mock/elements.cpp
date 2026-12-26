#include "elements.hpp"

#include <spdlog/fmt/fmt.h>
#include <algorithm>
#include <cstdlib>
#include <limits>
#include <stdexcept>

#include "sim.hpp"

namespace vortex::mission::mock {

namespace {

using Names = std::vector<std::string>;

std::string filled(std::string s,
                   const std::string& name,
                   const std::string& label) {
    for (const auto& [mark, text] :
         {std::pair<std::string, std::string>{"{name}", name},
          {"{label}", label}}) {
        const size_t i = s.find(mark);
        if (i != std::string::npos) {
            s.replace(i, mark.size(), text);
        }
    }
    return s;
}

double rounded(double v, int decimals) {
    return std::strtod(fmt::format("{:.{}f}", v, decimals).c_str(), nullptr);
}

YAML::Node list(const Names& names) {
    YAML::Node n(names);
    n.SetStyle(YAML::EmitterStyle::Flow);
    return n;
}

YAML::Node point(double x, double y, double z) {
    YAML::Node n(
        std::vector<double>{rounded(x, 3), rounded(y, 3), rounded(z, 3)});
    n.SetStyle(YAML::EmitterStyle::Flow);
    return n;
}

/** What the director needs to know about a task. */
YAML::Node task_for(const std::string& run,
                    const std::string& prop,
                    int points,
                    int seconds) {
    YAML::Node n;
    n["run"] = run;
    n["prop"] = prop;
    n["points"] = points;
    n["seconds"] = seconds;
    return n;
}

struct Hit {
    double y;    // where, from the middle
    bool along;  // the plane's normal, else against it
};

/** The signs hang from the bar on top, this far down [m]. */
constexpr double kSign = 0.4;

/** Did a->b cross the plane (normal = its yaw) within half of its middle? */
std::optional<Hit> cross(const Pose& a,
                         const Pose& b,
                         const Pose& plane,
                         double half) {
    const Pose la = plane.to_local(a), lb = plane.to_local(b);
    if ((la.x < 0) == (lb.x < 0)) {
        return std::nullopt;
    }
    const double f = la.x / (la.x - lb.x);
    const double y = la.y + f * (lb.y - la.y);
    if (std::abs(y) > half) {
        return std::nullopt;
    }
    return Hit{y, lb.x > la.x};
}

}  // namespace

void Element::add_pinger(const std::string& cls, double floor) {
    pinger = cls;
    objs.push_back(std::make_shared<Obj>(
        Obj{cls, centre.with_z(floor), Camera::acoustic, 99.0}));
}

// ------------------------------------------------------------------- opening
Opening::Opening(const std::string& name,
                 const Pose& pose,
                 std::vector<double> widths_in,
                 const Names& labels,
                 double top,
                 const OpeningOptions& options)
    : Element("opening", name),
      pose(pose),
      widths(std::move(widths_in)),
      total(0.0),
      top(top),
      opt_(options) {
    for (const double w : widths) {
        total += w;
    }
    radius = total / 2 + 1.5;
    double y = -total / 2;
    add_post(y);
    for (size_t k = 0; k < widths.size(); ++k) {
        const double c = y + widths[k] / 2;
        gaps.push_back({c, widths[k] / 2, labels.at(k)});
        // a sign says where, not which way
        objs.push_back(std::make_shared<Obj>(
            Obj{filled(opt_.class_format, name, labels[k]),
                pose.compose({0, c, top + kSign / 2, 0}).with_yaw(pose.yaw),
                Camera::front,
                12.0,
                false,
                0.0,
                {},
                true}));
        y += widths[k];
        add_post(y);
    }
    centre = pose.with_z(top + kHeight / 2);
}

void Opening::add_post(double lateral) {
    const Pose p = pose.compose({0, lateral, 0, 0});
    posts.push_back({p.x, p.y, 0.08, top, top + kHeight,
                     fmt::format("{} post {}", name, posts.size())});
}

bool Opening::has_roles() const {
    return std::any_of(gaps.begin(), gaps.end(),
                       [](const auto& g) { return g.label != "any"; });
}

int Opening::max_points() const {
    return 250 + (opt_.start ? 300 + (opt_.coin_flip != "none" ? 300 : 0) : 0) +
           (has_roles() ? 150 : 0) +
           (opt_.style ? 800 : 0);  // yaw only, the vehicle cannot roll
}

void Opening::update(Judge& j, const Pose& a, const Pose& b) {
    if (opt_.style && !passed) {
        const Pose loc = pose.to_local(b);
        if (std::abs(loc.x) < 1.0 && std::abs(loc.y) < total / 2) {
            if (last_yaw_) {
                turned_ += std::abs(wrap(b.yaw - *last_yaw_));
            }
            last_yaw_ = b.yaw;
        }
    }
    const auto hit = cross(a, b, pose, total / 2);
    if (!hit || b.z < top + kHullHalfHeight * 0.5 || b.z > top + kHeight) {
        return;
    }
    const bool low = b.z - kHullHalfHeight > top + kSign;
    if (!low) {
        j.bump(name + " sign");
    }
    if (hit->along && !passed) {
        passed = true;
        side = hit->y;
        j.add(name + ": pass", 100);
        if (low && !j.touched(*this)) {
            j.add(name + ": in control", 150);
        }
        if (opt_.start && opt_.coin_flip != "none") {
            j.add(name + ": coin flip (" + opt_.coin_flip + ")", 300);
        }
        const auto g =
            std::find_if(gaps.begin(), gaps.end(), [&](const auto& q) {
                return std::abs(hit->y - q.centre) <= q.half;
            });
        if (g != gaps.end() && g->label == j.role) {
            j.add(name + ": role side", 150);
        }
        const int quarters =
            std::min(8, static_cast<int>(turned_ / (kPi / 2) + 1e-6));
        if (opt_.style && quarters) {
            j.add(fmt::format("{}: style yaw x{}", name, quarters),
                  100 * quarters);
        }
    } else if (!hit->along && passed && opt_.start && !home) {
        home = true;
        j.add(name + ": return home", 300);
    }
}

YAML::Node Opening::classes() const {
    YAML::Node out;
    for (const auto& o : objs) {
        out[o->cls]["kind"] = name + "_sign";
    }
    return out;
}

YAML::Node Opening::prop() const {
    YAML::Node n;
    YAML::Node solid;
    solid.push_back(std::vector<double>{0, rounded(-total / 2, 3)});
    for (size_t k = 0; k < gaps.size(); ++k) {
        n["parts"][objs[k]->cls] = point(0, gaps[k].centre, 0);
        solid.push_back(
            std::vector<double>{0, rounded(gaps[k].centre + gaps[k].half, 3)});
    }
    solid.SetStyle(YAML::EmitterStyle::Flow);
    n["solid"] = solid;
    n["solid_radius"] = 0.08;
    n["view_m"] = 3.0;
    n["sees_m"] = 7.0;
    return n;
}

YAML::Node Opening::task() const {
    Names through;
    if (has_roles()) {
        through.push_back(name + "_{role}");
    }
    for (const auto& o : objs) {
        through.push_back(o->cls);
    }
    YAML::Node n =
        task_for("pass_gate", name, max_points(), opt_.style ? 70 : 30);
    n["through"] = list(through);
    n["under"] = kHeight / 2 - kSign / 2;
    if (opt_.style) {
        n["spin"] = 2;
    }
    return n;
}

// ---------------------------------------------------------------------- rows
Rows::Rows(const std::string& name,
           const Pose& start,
           int n,
           double gap,
           std::pair<double, double> spacing,
           double turn_deg,
           double pool_depth,
           const std::string& rule,
           Rng& rng,
           const std::string& centre_class,
           const std::string& side_class)
    : Element("rows", name),
      rule_(rule),
      centre_class_(centre_class.empty() ? name + "_mid" : centre_class),
      side_class_(side_class.empty() ? name + "_side" : side_class),
      gap_(gap) {
    if (rule != "divider" && rule != "left" && rule != "right" &&
        rule != "any") {
        throw std::runtime_error(name + ": unknown pass '" + rule +
                                 "', use divider, left, right or any");
    }
    Pose c = start;
    for (int k = 0; k < n; ++k) {
        if (k) {
            const Pose turned{c.x, c.y, 0,
                              c.yaw + rad(rng.uniform(-turn_deg, turn_deg))};
            const double ahead = rng.uniform(spacing.first, spacing.second);
            const double aside = rng.uniform(-0.5, 0.5);
            c = turned.compose({ahead, aside, 0, 0});
        }
        const double top = rng.uniform(0.3, pool_depth - 1.0);
        rows.push_back({c, top});
        const auto post = [&](const Pose& p, const std::string& cls,
                              const std::string& what) {
            objs.push_back(std::make_shared<Obj>(
                Obj{cls, p.with_z(top + kPostLength / 2), Camera::front, 8.0}));
            posts.push_back({p.x, p.y, kPostRadius, top, top + kPostLength,
                             fmt::format("{} {} {}", name, what, k + 1)});
        };
        post(c, centre_class_, "mid");
        post(c.compose({0, -gap, 0, 0}), side_class_, "side");
        post(c.compose({0, gap, 0, 0}), side_class_, "side");
    }
    double x = 0, y = 0, z = 0;
    for (const auto& q : rows) {
        x += q.centre.x;
        y += q.centre.y;
        z += q.top;
    }
    mean_depth_ = z / n + kPostLength / 2;
    centre = {x / n, y / n, mean_depth_, start.yaw};
    double far = 0;
    for (const auto& q : rows) {
        far = std::max(far, q.centre.dist_xy(centre));
    }
    radius = far + gap + 1.0;
}

void Rows::swing(double t, double amplitude, double period, Rng& rng) {
    if (rest_.empty()) {
        for (const auto& o : objs) {
            const double way = rng.uniform(0, 6.28);
            const double phase = rng.uniform(0, 6.28);
            rest_.push_back(
                {o->pose, way, phase, period * rng.uniform(0.8, 1.2)});
        }
    }
    for (size_t i = 0; i < rest_.size(); ++i) {
        const auto& q = rest_[i];
        const double d = amplitude * std::sin(2 * kPi * t / q.period + q.phase);
        objs[i]->pose = q.pose.moved(d * std::cos(q.way), d * std::sin(q.way));
        posts[i].x = objs[i]->pose.x;
        posts[i].y = objs[i]->pose.y;
    }
}

int Rows::max_points() const {
    return 600 * static_cast<int>(rows.size());
}

void Rows::update(Judge& j, const Pose& a, const Pose& b) {
    for (size_t k = 0; k < rows.size(); ++k) {
        if (done.count(k)) {
            continue;
        }
        const auto hit = cross(a, b, rows[k].centre, gap_);
        if (!hit) {
            continue;
        }
        done.insert(k);
        // centre post on the vehicle's right
        const bool mid_right = hit->along ? hit->y < 0 : hit->y > 0;
        const auto divider = j.divider_right();
        const bool ok = rule_ == "any" ||
                        (rule_ == "divider" ? divider && mid_right == *divider
                                            : mid_right == (rule_ == "right"));
        j.add(fmt::format("{}: row {} {} side", name, k + 1,
                          ok ? "correct" : "any"),
              ok ? 400 : 200);
        if (rows[k].top - kHullHalfHeight < b.z &&
            b.z < rows[k].top + kPostLength + kHullHalfHeight) {
            j.add(fmt::format("{}: row {} depth", name, k + 1), 200);
        }
    }
}

YAML::Node Rows::classes() const {
    YAML::Node out;
    for (const auto& c : {centre_class_, side_class_}) {
        out[c]["kind"] = name + "_post";
        out[c]["solid"] = 0.03;
    }
    return out;
}

YAML::Node Rows::prop() const {
    YAML::Node n;
    n["count"] = rows.size();
    n["parts"][centre_class_] = point(0, 0, 0);
    n["parts"][side_class_].push_back(point(0, -gap_, 0));
    n["parts"][side_class_].push_back(point(0, gap_, 0));
    n["needs"] = list({centre_class_});
    for (const double y : {-gap_, 0.0, gap_}) {
        n["solid"].push_back(std::vector<double>{0, rounded(y, 3)});
    }
    n["solid"].SetStyle(YAML::EmitterStyle::Flow);
    n["solid_radius"] = 0.03;
    n["sees_m"] = 5.0;
    n["spread_m"] = rounded(radius - 1.0, 1);
    return n;
}

YAML::Node Rows::task() const {
    YAML::Node n = task_for("pass_rows", name, max_points(),
                            20 * static_cast<int>(rows.size()));
    n["aside"] = rounded(gap_ / 2, 3);
    if (rule_ != "divider" && rule_ != "any") {
        n["keep"] = rule_;
    }
    return n;
}

// ------------------------------------------------------------------- targets
Targets::Targets(const std::string& name,
                 const Pose& pose,
                 const Names& labels,
                 const std::vector<Vec3>& offsets,
                 double floor,
                 const std::string& class_format,
                 const std::string& unknown_class)
    : Element("targets", name),
      unknown(unknown_class.empty() ? name + "_unknown" : unknown_class),
      labels_(labels.begin(), labels.end()),
      format_(class_format) {
    double far = 0.0;
    for (size_t k = 0; k < labels.size(); ++k) {
        const Vec3& d = offsets.at(k);
        const Pose p = pose.compose({d.x(), d.y(), 0, 0});
        const Pose at{p.x, p.y, floor - 0.45 + d.z(), pose.yaw};
        targets.push_back({at, labels[k]});
        Obj o{filled(format_, name, labels[k]), at, Camera::down, 4.5};
        o.read_m = 2.6;
        o.cls_far = unknown;
        objs.push_back(std::make_shared<Obj>(o));
        far = std::max(far, d.norm());
    }
    centre = pose.with_z(floor - 0.45);
    radius = far + 1.5;
    // what they hang around, from the floor to a bit above them
    boxes.push_back({pose.with_z(floor - 0.42).with_yaw(pose.yaw + kPi / 2),
                     {0.35, 0.45, 0.43},
                     name + " structure"});
}

int Targets::max_points() const {
    return labels_.size() > 1 ? 1100 : 600;
}

std::optional<bool> Targets::actuate(Judge& j,
                                     const std::string& tool,
                                     const Pose& tp,
                                     const Pose&,
                                     const Vec3& vel) {
    if (tool != "dropper") {
        return std::nullopt;
    }
    if (j.markers >= 2) {
        return false;
    }
    ++j.markers;
    const double fall = std::max(0.0, centre.z - tp.z);
    Pose at;
    at.x = tp.x + j.rng.gauss(0, 0.03 + 0.02 * fall) + vel.x() * 0.5;
    at.y = tp.y + j.rng.gauss(0, 0.03 + 0.02 * fall) + vel.y() * 0.5;
    const Target* in = nullptr;
    for (const auto& t : targets) {
        const Pose l = t.pose.to_local(at);
        if (std::abs(l.x) < kHalfX && std::abs(l.y) < kHalfY) {
            in = &t;
        }
    }
    if (!in) {
        j.add(name + ": marker missed", 0);
        return true;
    }
    const bool ok = in->label == j.role && !right_one_;
    right_one_ = right_one_ || in->label == j.role;
    j.add(name + ": marker in " + (ok ? "correct" : "a") + " bin",
          ok ? 800 : 300);
    j.scored_tool = true;
    return true;
}

YAML::Node Targets::classes() const {
    YAML::Node out;
    for (const auto& label : labels_) {
        const auto cls = filled(format_, name, label);
        out[cls]["kind"] = name + "_box";
        out[cls]["camera"] = "down";
    }
    out[unknown]["kind"] = name + "_box";
    out[unknown]["camera"] = "down";
    out[unknown]["vote"] = 0.1;
    return out;
}

YAML::Node Targets::prop() const {
    YAML::Node n;
    const Pose middle = centre.with_yaw(targets[0].pose.yaw);
    for (const auto& t : targets) {
        const Pose at = middle.to_local(t.pose);
        n["parts"][name + "_box"].push_back(point(at.x, at.y, 0));
    }
    n["solid"].push_back(std::vector<double>{0, 0});
    n["solid"].SetStyle(YAML::EmitterStyle::Flow);
    n["solid_radius"] = 0.8;
    n["solid_top"] = -0.4;
    return n;
}

YAML::Node Targets::task() const {
    YAML::Node n = task_for("drop", name, labels_.size() > 1 ? 1100 : 600, 60);
    n["into"] = list({name + "_{role}"});
    n["tool"] = "dropper";
    n["height"] = 0.6;
    return n;
}

// --------------------------------------------------------------------- board
Board::Board(const std::string& name,
             const Pose& pose,
             std::vector<Hole> holes_in,
             const std::string& board_class_in)
    : Element("board", name),
      pose(pose),
      board_class(board_class_in.empty() ? name : board_class_in),
      holes(std::move(holes_in)) {
    objs.push_back(std::make_shared<Obj>(
        Obj{board_class, pose, Camera::front, 9.0, true, 0.0, {}, true}));
    for (size_t k = 0; k < holes.size(); ++k) {
        auto& h = holes[k];
        if (h.cls.empty()) {
            h.cls = fmt::format("{}_h{}", name, k + 1);
        }
        objs.push_back(std::make_shared<Obj>(
            Obj{h.cls,
                pose.compose({0, h.y, h.z, 0}).with_yaw(pose.yaw),
                Camera::front,
                4.0 + 20 * h.r,
                true,
                0.0,
                {},
                true}));
    }
    boxes.push_back({pose, {0.05, 0.5, 0.6}, name + " board"});
    centre = pose;
}

int Board::max_points() const {
    return (holes.size() > 1 ? 1400 : 1200) + 800;
}

std::optional<bool> Board::actuate(Judge& j,
                                   const std::string& tool,
                                   const Pose& tp,
                                   const Pose& vehicle,
                                   const Vec3&) {
    if (tool != "torpedo") {
        return std::nullopt;
    }
    if (j.torpedoes >= 2) {
        return false;
    }
    ++j.torpedoes;
    const double yaw = vehicle.yaw + j.rng.gauss(0, rad(1.0));
    const double pitch = j.pitch + j.rng.gauss(0, rad(0.3));
    const Pose from = pose.to_local(tp);
    const double way = wrap(yaw - pose.yaw);
    if (std::cos(way) * -from.x <= 0) {
        j.add(name + ": torpedo fired away from board", 0);
        return true;
    }
    const double s = -from.x / std::cos(way);
    const double y = from.y + s * std::sin(way);
    // sinks 1.5 cm on 0.5 m, as measured in Stonefish
    const double z = tp.z - s * std::tan(pitch) + 0.06 * s * s;
    int through = -1;
    for (size_t k = 0; k < holes.size(); ++k) {
        const auto& h = holes[k];
        if (std::hypot(y - h.y, z - pose.z - h.z) < h.r - 0.02) {
            through = static_cast<int>(k);
        }
    }
    shots_.push_back(through);
    if (through < 0) {
        j.add(name + ": torpedo missed", 0);
        return true;
    }
    const bool in_order = shots_.size() == 2 && shots_[0] >= 0 &&
                          through >= 0 &&
                          holes[shots_[0]].cls == holes[0].cls &&
                          holes[through].cls == holes[1].cls;
    j.add(name + ": torpedo through " + holes[through].cls,
          in_order ? 800 : 600);
    if (std::abs(from.x) > 0.46) {
        j.add(name + ": torpedo from farther", 400);
    } else if (std::abs(from.x) > 0.3) {
        j.add(name + ": torpedo from far", 200);
    }
    j.scored_tool = true;
    return true;
}

YAML::Node Board::classes() const {
    YAML::Node out;
    out[board_class]["kind"] = board_class;
    for (const auto& h : holes) {
        out[h.cls]["kind"] = name + "_hole";
        out[h.cls]["radius"] = rounded(h.r, 3);
    }
    return out;
}

YAML::Node Board::prop() const {
    YAML::Node n;
    n["parts"][board_class] = point(0, 0, 0);
    for (const auto& h : holes) {
        n["parts"][h.cls].push_back(point(0, h.y, h.z));
    }
    n["mirror"] = true;
    n["one_sided"] = true;
    for (const double y : {-0.4, 0.0, 0.4}) {
        n["solid"].push_back(std::vector<double>{0, y});
    }
    n["solid_radius"] = 0.15;
    n["sees_m"] = 6.0;
    return n;
}

YAML::Node Board::task() const {
    Names first;
    for (size_t k = 0; k < std::min<size_t>(2, holes.size()); ++k) {
        first.push_back(holes[k].cls);
    }
    YAML::Node n = task_for("shoot", name, max_points() * 3 / 4, 60);
    n["openings"] = list(first);
    n["tool"] = "torpedo";
    n["distance"] = 0.5;
    if (!pinger.empty()) {
        n["pinger"] = pinger;
    }
    return n;
}

// ---------------------------------------------------------------------- zone
Zone::Zone(const std::string& name,
           const Pose& at,
           double r,
           const Names& labels,
           double floor,
           Rng& rng,
           const Names& roles,
           const Names& items,
           const std::string& zone_class_in,
           const std::string& image_format)
    : Element("zone", name),
      ring(at.with_z(0.0)),
      r(r),
      zone_class(zone_class_in.empty() ? name : zone_class_in),
      roles_(roles),
      format_(image_format),
      items_(items.size()),
      anchor_(ring) {
    sway_ = rng.uniform(0.0, 0.35);
    phase_ = rng.uniform(0, 2 * kPi);
    period_ = rng.uniform(60, 180);
    objs.push_back(std::make_shared<Obj>(
        Obj{zone_class, ring.with_z(0.1), Camera::front, 10.0}));
    const double first = rng.uniform(0, 2 * kPi);
    for (size_t k = 0; k < labels.size(); ++k) {
        const double a = first + k * 2 * kPi / labels.size();
        const Pose p =
            ring.compose({r * std::cos(a), r * std::sin(a), 0.35, 0});
        images.push_back({filled(format_, name, labels[k]), p, labels[k]});
        objs.push_back(std::make_shared<Obj>(
            Obj{images.back().cls, p.with_yaw(a), Camera::front, 5.0}));
    }
    for (const auto& label : items) {
        const double a = rng.uniform(0, 2 * kPi);
        objs.push_back(std::make_shared<Obj>(
            Obj{name + "_item_" + label,
                ring.compose(
                    {0.6 * std::cos(a), 0.6 * std::sin(a), floor - 0.1, 0}),
                Camera::down, 4.0}));
    }
    centre = ring.with_z(1.0);
    radius = r + 1.5;
}

bool Zone::inside(const Pose& p) const {
    return p.dist_xy(ring) < r - 0.2;
}

int Zone::max_points() const {
    return 800 + (images.empty() ? 0 : 400) + 600 * static_cast<int>(items_);
}

void Zone::tick(double t) {
    const double w = 2 * kPi * t / period_ + phase_;
    const Pose at =
        anchor_.compose({sway_ * std::cos(w), sway_ * std::sin(0.7 * w), 0, 0});
    const double dx = at.x - ring.x, dy = at.y - ring.y;
    ring = at.with_z(0.0);
    for (auto& o : objs) {
        if (o->cam != Camera::down) {  // the items on the floor stay
            o->pose = o->pose.moved(dx, dy);
        }
    }
    for (auto& i : images) {
        i.pose = i.pose.moved(dx, dy);
    }
}

void Zone::on_surface(Judge& j, const Pose& p) {
    if (surfaced) {
        return;
    }
    surfaced = true;
    j.add(name + ": surface in area", 800);
    const Image* facing = nullptr;
    double least = rad(25);
    for (const auto& i : images) {
        const double off = std::abs(wrap(p.bearing_to(i.pose) - p.yaw));
        if (off < least) {
            least = off;
            facing = &i;
        }
    }
    if (facing) {
        const bool ok = facing->label.find(j.role) != std::string::npos;
        j.add(name + ": surface facing " + facing->cls, ok ? 400 : 200);
    }
}

YAML::Node Zone::classes() const {
    YAML::Node out;
    out[zone_class]["kind"] = zone_class;
    for (const auto& i : images) {
        out[i.cls]["kind"] = i.cls;
    }
    return out;
}

YAML::Node Zone::prop() const {
    YAML::Node n;
    n["parts"][zone_class] = point(0, 0, 0);
    n["view_m"] = 3.0;
    return n;
}

YAML::Node Zone::task() const {
    std::set<std::string> face;
    for (const auto& i : images) {
        for (const auto& role : roles_) {
            if (i.label.rfind(role, 0) == 0) {
                face.insert(filled(format_, name,
                                   "{role}" + i.label.substr(role.size())));
            }
        }
    }
    YAML::Node n = task_for("surface", name, images.empty() ? 800 : 1200, 45);
    n["depth_under"] = 0.7;
    if (!face.empty()) {
        n["face"] = list({face.begin(), face.end()});
    }
    if (!pinger.empty()) {
        n["pinger"] = pinger;
    }
    return n;
}

// ------------------------------------------------------------------- courses
namespace {

struct Around {
    double least, most;  // this far away
    double way, spread;  // in this direction, give or take
};

/** A place for a new element, clear of the others if there is one. */
Pose place(Rng& rng,
           const Layout& l,
           const Pose& base,
           double radius,
           const Around& where) {
    Pose best;
    double best_clear = -std::numeric_limits<double>::infinity();
    for (int k = 0; k < 800; ++k) {
        const double d = rng.uniform(where.least, where.most);
        const double a = where.way + rng.uniform(-where.spread, where.spread);
        const Pose p{base.x + d * std::cos(a), base.y + d * std::sin(a), 0, a};
        double clear = std::numeric_limits<double>::infinity();
        for (const auto& e : l.elements) {
            clear = std::min(clear, p.dist_xy(e->centre) - e->radius - radius);
        }
        if (clear > 1.0) {
            return p;
        }
        if (clear > best_clear) {
            best_clear = clear;
            best = p;
        }
    }
    return best;
}

}  // namespace

Layout robosub(uint32_t seed) {
    Rng rng(seed);
    Layout l;
    const double pool = l.pool_depth = rng.uniform(2.0, 2.3);  // 7 ft deep
    l.roles = {"search_rescue", "survey_repair"};
    const auto add = [&](auto e) { l.elements.push_back(e); };

    Pose g;
    g.x = rng.uniform(3.0, 6.0);
    g.y = rng.uniform(-1.0, 1.0);
    g.yaw = rad(rng.uniform(-20, 20));
    Names labels = l.roles;
    if (rng.random() >= 0.5) {
        std::reverse(labels.begin(), labels.end());
    }
    l.coin_flip = rng.choice(Names{"none", "heads", "tails"});
    add(std::make_shared<Opening>(
        "gate", g, std::vector<double>{1.5, 1.5}, labels,
        rng.uniform(0.25, 0.5),
        OpeningOptions{"gate_{label}", true, l.coin_flip, true}));

    Pose s;
    s.x = rng.uniform(3.0, 4.5);
    s.y = rng.uniform(-1, 1);
    s.yaw = rad(rng.uniform(-40, 40));
    const auto slalom = std::make_shared<Rows>(
        "slalom", g.compose(s), 3, 1.5, std::pair{2.0, 3.0}, 0.0, pool,
        "divider", rng, "pole_red", "pole_white");
    add(slalom);

    const Pose last = slalom->rows.back().centre;
    const Pose b = place(rng, l, last, 1.5, {3.5, 6.0, last.yaw, rad(60)});
    Names bins{l.roles[0], l.roles[0], l.roles[1], l.roles[1]};
    rng.shuffle(bins);
    add(std::make_shared<Targets>("bins", b.with_yaw(rng.uniform(-kPi, kPi)),
                                  bins,
                                  // around a pipeline that is higher at one end
                                  std::vector<Vec3>{{0.29, -0.33, -0.08},
                                                    {0.52, 0.18, -0.20},
                                                    {-0.55, -0.16, 0.16},
                                                    {-0.26, 0.32, 0.12}},
                                  pool, "bin_{label}", "bin_unknown"));

    const double to_board = rng.uniform(-kPi, kPi);
    const Pose t = place(rng, l, b, 2.0, {6.0, 11.0, to_board, kPi});
    const double way = rng.random() < 0.5 ? -1 : 1;
    const double z = rng.uniform(1.0, std::min(1.6, pool - 0.4));
    const double yaw = t.yaw + rng.uniform(-0.6, 0.6);
    const auto board = std::make_shared<Board>(
        "torpedo", Pose{t.x, t.y, z, yaw},
        std::vector<Hole>{{way * 0.22, -0.06, 0.067, "torpedo_large"},
                          {0.0, -0.20, 0.053, "torpedo_small"},
                          {way * -0.23, 0.23, 0.067, "torpedo_large"},
                          {0.0, 0.20, 0.053, "torpedo_small"}},
        "torpedo_board");
    board->add_pinger("pinger_deploy", pool);
    add(board);

    const double to_zone = rng.uniform(-kPi, kPi);
    const Pose o = place(rng, l, t, 2.9, {6.0, 12.0, to_zone, kPi});
    Names images{"survey_repair_one", "survey_repair_two", "search_rescue_one",
                 "search_rescue_two"};
    rng.shuffle(images);
    Names items;
    items.push_back(rng.choice(l.roles));
    items.push_back(rng.choice(l.roles));
    const auto octagon =
        std::make_shared<Zone>("octagon", o, 1.35, images, pool, rng, l.roles,
                               items, "octagon", "octagon_{label}");
    octagon->add_pinger("pinger_restore", pool);
    add(octagon);
    return l;
}

Layout random_course(uint32_t seed) {
    Rng rng(seed * 7919 + 13);
    Layout l;
    const double pool = l.pool_depth = rng.uniform(1.8, 3.5);
    l.roles = {"A", "B"};
    Pose g;
    g.x = rng.uniform(2.5, 6.0);
    g.y = rng.uniform(-1.5, 1.5);
    g.yaw = rad(rng.uniform(-30, 30));
    const int openings = rng.choice(std::vector<int>{1, 2, 2, 3});
    std::vector<double> widths;
    for (int k = 0; k < openings; ++k) {
        widths.push_back(rng.uniform(1.3, 2.0));
    }
    // as many draws whichever is used, so a seed stays the same course
    const Names two =
        rng.random() < 0.5 ? l.roles : Names{l.roles[1], l.roles[0]};
    const Names three = rng.sample(Names{"A", "B", "any"}, 3);
    const Names labels = openings == 1   ? Names{"any"}
                         : openings == 2 ? two
                                         : three;
    l.coin_flip = rng.choice(Names{"none", "heads", "tails"});
    const double top = rng.uniform(0.2, std::max(0.25, pool - 1.5 - 0.4));
    l.elements.push_back(std::make_shared<Opening>(
        "entry", g, widths, labels, top,
        OpeningOptions{.start = true, .coin_flip = l.coin_flip}));

    const Names all{"rows",     "targets", "board",   "zone",
                    "targets2", "board2",  "opening2"};
    const Names kinds = rng.sample(all, rng.randint(3, 6));
    Pose prev = g;
    for (size_t k = 0; k < kinds.size(); ++k) {
        const std::string kind = kinds[k].back() == '2'
                                     ? kinds[k].substr(0, kinds[k].size() - 1)
                                     : kinds[k];
        const std::string name = fmt::format("{}{}", kind, k + 1);
        std::shared_ptr<Element> e;
        if (kind == "rows") {
            const int n = rng.randint(1, 4);
            const double gap = rng.uniform(1.2, 1.9);
            const Pose at = place(rng, l, prev, 2.0 + n * 1.5,
                                  {3.0, 6.0, prev.yaw, rad(50)});
            const std::string rule =
                openings > 1
                    ? rng.choice(Names{"divider", "left", "right", "any"})
                    : rng.choice(Names{"left", "right", "any"});
            e = std::make_shared<Rows>(name, at, n, gap, std::pair{2.2, 3.4},
                                       20.0, pool, rule, rng);
        } else if (kind == "targets") {
            const int m = rng.randint(2, 6);
            std::vector<Vec3> spots;
            Names labs;
            for (int i = 0; i < m; ++i) {
                spots.emplace_back(-0.4 + 0.8 * (i % 2),
                                   -0.6 * (m / 2 - 1) + 1.2 * (i / 2), 0.0);
                labs.push_back(l.roles[i % 2]);
            }
            rng.shuffle(labs);
            const Pose c =
                place(rng, l, prev, 2.0, {3.5, 8.0, prev.yaw, rad(90)});
            e = std::make_shared<Targets>(
                name, c.with_yaw(rng.uniform(-kPi, kPi)), labs, spots, pool);
        } else if (kind == "board") {
            const int n = rng.randint(1, 3);
            std::vector<double> radii;
            for (int i = 0; i < n; ++i) {
                radii.push_back(rng.uniform(0.07, 0.13));
            }
            std::sort(radii.rbegin(), radii.rend());
            std::vector<Hole> holes;
            for (int i = 0; i < n; ++i) {
                const double y =
                    n > 1 ? rng.choice(std::vector<double>{-0.25, 0.0, 0.25})
                          : 0.0;
                holes.push_back({y, rng.uniform(-0.2, 0.2), radii[i]});
            }
            const auto too_near = [&](int i) {
                for (int q = 0; q < i; ++q) {
                    if (std::hypot(holes[i].y - holes[q].y,
                                   holes[i].z - holes[q].z) < 0.3) {
                        return true;
                    }
                }
                return false;
            };
            for (int i = 1; i < n; ++i) {
                while (too_near(i)) {
                    holes[i].y = rng.uniform(-0.3, 0.3);
                    holes[i].z = rng.uniform(-0.25, 0.25);
                }
            }
            const double way = rng.uniform(-kPi, kPi);
            const Pose c = place(rng, l, prev, 2.0, {4.0, 10.0, way, kPi});
            const double z = rng.uniform(0.9, std::max(1.0, pool - 0.6));
            const double yaw = c.yaw + rng.uniform(-0.8, 0.8);
            e = std::make_shared<Board>(name, Pose{c.x, c.y, z, yaw}, holes);
            if (rng.random() < 0.5) {
                e->add_pinger("pinger_" + name, pool);
            }
        } else if (kind == "zone") {
            const double way = rng.uniform(-kPi, kPi);
            const Pose c = place(rng, l, prev, 3.0, {4.0, 10.0, way, kPi});
            const int n = rng.choice(std::vector<int>{0, 2, 4});
            Names images;
            for (int i = 0; i < n; ++i) {
                images.push_back(
                    fmt::format("{}_{}", l.roles[i % 2], i / 2 + 1));
            }
            const double r = rng.uniform(1.1, 1.6);
            e = std::make_shared<Zone>(name, c, r, images, pool, rng, l.roles);
            if (rng.random() < 0.6) {
                e->add_pinger("pinger_" + name, pool);
            }
        } else {  // a second opening on the way, any label
            const Pose c =
                place(rng, l, prev, 2.5, {3.5, 7.0, prev.yaw, rad(60)});
            const double yaw = c.yaw + rng.uniform(-0.5, 0.5);
            const double width = rng.uniform(1.3, 2.0);
            const double at = rng.uniform(0.2, std::max(0.25, pool - 1.9));
            e = std::make_shared<Opening>(name, c.with_yaw(yaw),
                                          std::vector<double>{width},
                                          Names{"any"}, at, OpeningOptions{});
        }
        l.elements.push_back(e);
        prev = e->centre;
    }
    return l;
}

Layout course_file(const std::string& path, uint32_t seed) {
    const YAML::Node d = YAML::LoadFile(path);
    Rng rng(seed);
    Layout l;
    const double pool = l.pool_depth = d["pool_depth"].as<double>(2.1);
    l.roles = d["roles"].as<Names>();
    for (const auto& e : d["elements"]) {
        const auto name = e["name"].as<std::string>();
        const auto need = [&](const std::string& key) {
            if (!e[key]) {
                throw std::runtime_error(path + ": " + name + ": " + key +
                                         " is missing");
            }
            return e[key];
        };
        const auto kind = need("kind").as<std::string>();
        const auto xy = need("at").as<std::vector<double>>();
        const Pose at{xy.at(0), xy.at(1), 0.0,
                      rad(e["yaw_deg"].as<double>(0.0))};
        std::shared_ptr<Element> made;
        if (kind == "opening") {
            made = std::make_shared<Opening>(
                name, at, need("widths").as<std::vector<double>>(),
                need("labels").as<Names>(), e["top"].as<double>(0.3),
                OpeningOptions{.start = l.elements.empty()});
        } else if (kind == "rows") {
            const double spacing = need("spacing").as<double>();
            made = std::make_shared<Rows>(
                name, at, need("rows").as<int>(), need("gap").as<double>(),
                std::pair{spacing, spacing}, e["turn_deg"].as<double>(0.0),
                pool, e["pass"].as<std::string>("divider"), rng);
        } else if (kind == "targets") {
            const auto labels = need("labels").as<Names>();
            const int n = static_cast<int>(labels.size());
            std::vector<Vec3> spots;
            for (int k = 0; k < n; ++k) {
                spots.emplace_back(0.8 * (k % 2) - 0.4,
                                   1.2 * (k / 2) - 0.6 * ((n - 1) / 2), 0.0);
            }
            made = std::make_shared<Targets>(name, at, labels, spots, pool);
        } else if (kind == "board") {
            std::vector<Hole> holes;
            for (const auto& h :
                 need("holes").as<std::vector<std::vector<double>>>()) {
                holes.push_back({h.at(0), h.at(1), h.at(2)});
            }
            made = std::make_shared<Board>(
                name, at.with_z(e["depth"].as<double>(1.2)), holes);
        } else if (kind == "zone") {
            made = std::make_shared<Zone>(
                name, at, e["radius"].as<double>(1.35),
                e["images"] ? e["images"].as<Names>() : Names{}, pool, rng,
                l.roles);
        } else {
            throw std::runtime_error(
                name + ": unknown kind '" + kind +
                "', use opening, rows, targets, board or zone");
        }
        l.elements.push_back(made);
    }
    if (l.elements.empty() || l.elements[0]->kind != "opening") {
        throw std::runtime_error(
            "the first element must be an opening (the gate the run starts "
            "through)");
    }
    return l;
}

YAML::Node mission_file(const Layout& l, const YAML::Node& base) {
    YAML::Node cfg = YAML::Clone(base);
    YAML::Node classes, props, tasks;
    const std::string gate = l.elements.front()->name;
    for (const auto& e : l.elements) {
        for (const auto& kv : e->classes()) {
            classes[kv.first.as<std::string>()] = kv.second;
        }
        props[e->name] = e->prop();
        if (!e->pinger.empty()) {
            classes[e->pinger]["kind"] = e->pinger;
        }
        tasks[e->name] = e->task();
        if (e->name != gate) {
            tasks[e->name]["after"] = list({gate});
        }
    }
    YAML::Node home = l.gate().task();
    home.remove("spin");
    home["points"] = 300;
    home["seconds"] = 30;
    home["homeward"] = true;
    home["last"] = true;
    home["after"] = list({gate});
    tasks["home"] = home;
    cfg["classes"] = classes;
    cfg["props"] = props;
    cfg["tasks"] = tasks;
    std::vector<Names> groups(3);
    for (const auto& e : l.elements) {
        const int k = e->kind == "rows"                            ? 0
                      : e->kind == "zone"                          ? 1
                      : e->kind == "targets" || e->kind == "board" ? 2
                                                                   : -1;
        if (k >= 0) {
            groups[k].push_back(e->name);
        }
    }
    cfg["mission"]["time_pays_after"] = groups;
    cfg["mission"]["role"] = l.roles.at(0);
    return cfg;
}

}  // namespace vortex::mission::mock
