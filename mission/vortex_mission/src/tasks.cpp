#include "vortex_mission/tasks.hpp"

#include <spdlog/fmt/fmt.h>
#include <algorithm>

namespace vortex::mission {

namespace {

bool among(const std::vector<Vec2>& places, const Vec2& at, double within) {
    return std::any_of(places.begin(), places.end(),
                       [&](const auto& p) { return (p - at).norm() < within; });
}

bool find(Pilot& p, const TaskConfig& t, Memory&) {
    p.find(t.prop);
    return true;
}

bool look_at(Pilot& p, const TaskConfig& t, Memory&) {
    p.look_at([&] { return p.get(t.prop); });
    return true;
}

// ---------------------------------------------------------------------- gate
/** The opening with the sign we want. */
Plane opening(Pilot& p, const TaskConfig& t) {
    const Prop gate = p.get(t.prop);
    const Part* sign = gate.part(t.names("through"));
    if (!sign || (!gate.sure && !sign->track)) {
        // no telling which side is which: through one that is there
        sign = &*std::find_if(gate.parts.begin(), gate.parts.end(),
                              [](const auto& q) { return q.track > 0; });
    }
    // the signs hang over the opening
    return Plane{sign->pos + Vec3(0, 0, t.get<double>("under")),
                 gate.through(p.here().xy())};
}

/** Which side of us the middle post is, the slalom needs it. */
bool note_divider(Pilot& p, const TaskConfig& t, Memory&) {
    if (t.get("homeward", false)) {
        return true;
    }
    const Plane o = opening(p, t);
    const Vec2 to_middle = p.get(t.prop).pose.xy() - o.centre.head<2>();
    p.divider_side = right_of(o.normal).dot(to_middle) > 0 ? "right" : "left";
    return true;
}

/** For style, if there is to be any. */
bool spin(Pilot& p, const TaskConfig& t, Memory&) {
    if (const double turns = t.get("spin", 0.0); turns != 0.0) {
        const double off = t.get("spin_before_m", 0.7);
        p.go(
            [&] {
                const Plane o = opening(p, t);
                const Vec2 at = o.centre.head<2>() - off * o.normal;
                return Legs{{at.x(), at.y(), o.centre.z(),
                             std::atan2(o.normal.y(), o.normal.x())}};
            },
            {.tol = 0.12, .last_straight = true});
        p.spin(turns);
    }
    return true;
}

bool go_through(Pilot& p, const TaskConfig& t, Memory&) {
    PassOptions pass;
    if (t.get("homeward", false)) {
        pass.along = p.start().xy() - p.get(t.prop).pose.xy();
    }
    p.pass([&] { return opening(p, t); }, pass);
    return true;
}

// ---------------------------------------------------------------------- rows
bool start_rows(Pilot& p, const TaskConfig& t, Memory& m) {
    m.from = p.here().xy();
    if (!m.way) {
        const Pose about = p.world().guess(t.prop);
        m.way =
            heading(p.here().dist_xy(about) > 1.0 ? p.here().bearing_to(about)
                                                  : p.here().yaw);
    }
    return true;
}

/** The nearest one ahead that is not passed yet, or any once all are found. */
std::optional<Prop> next_row(Pilot& p, const TaskConfig& t, const Memory& m) {
    const int rows = p.cfg().find_prop(t.prop)->count;
    const auto& found = p.world().props(t.prop);
    const bool all = static_cast<int>(found.size()) == rows;
    const Vec2 last = m.places.empty() ? m.from : m.places.back();
    std::optional<Prop> out;
    double least = 1e9;
    for (const auto& row : found) {
        const Vec2 to = row.pose.xy() - last;
        if (!among(m.places, row.pose.xy(), 0.9) &&
            (all || m.way->dot(to) > -0.3) && to.norm() < least) {
            least = to.norm();
            out = row;
        }
    }
    return out;
}

bool rows_left(Pilot& p, const TaskConfig& t, Memory& m) {
    return static_cast<int>(m.places.size()) < p.cfg().find_prop(t.prop)->count;
}

bool find_row(Pilot& p, const TaskConfig& t, Memory& m) {
    FindOptions look{.until = [&] { return next_row(p, t, m).has_value(); }};
    if (!m.places.empty()) {
        const Vec2 on = m.places.back() + 2.5 * *m.way;
        look.around = Pose{on.x(), on.y(), p.here().z, 0};
        look.give_up = 0.03;
    }
    p.find(t.prop, look);
    m.at = next_row(p, t, m)->pose.xy();
    return true;
}

/** The one we chose, as we see it now. */
Prop this_row(Pilot& p, const TaskConfig& t, Memory& m) {
    const auto& all = p.world().props(t.prop);
    const auto far = [&](const Prop& r) { return (r.pose.xy() - m.at).norm(); };
    const auto it = std::min_element(
        all.begin(), all.end(),
        [&](const Prop& a, const Prop& b) { return far(a) < far(b); });
    if (it == all.end() || far(*it) > 1.0) {
        throw Failed("lost the row");
    }
    m.at = it->pose.xy();
    return *it;
}

bool look_at_row(Pilot& p, const TaskConfig& t, Memory& m) {
    p.look_at([&] { return this_row(p, t, m); }, 3.5);
    return true;
}

/** Always on the same side of the middle post. */
bool pass_row(Pilot& p, const TaskConfig& t, Memory& m) {
    const std::string keep = t.get<std::string>("keep", "divider");
    // the middle post on our right: pass left of it
    const double side =
        (keep == "divider" ? p.divider_side : keep) == "left" ? 1.0 : -1.0;
    const double aside = t.get<double>("aside");
    const auto gap = [&] {
        const Prop r = this_row(p, t, m);
        const Vec2 n = heading(r.pose.yaw);
        const Vec2 on = n.dot(*m.way) < 0 ? Vec2(-n) : n;
        const Vec2 c = r.pose.xy() + right_of(on) * side * aside;
        return Plane{{c.x(), c.y(), r.pose.z}, on};
    };
    p.pass(gap, {.before = 1.0, .after = 0.6, .along = m.way});
    m.way = gap().normal;
    m.places.push_back(m.at);
    m.done =
        static_cast<double>(m.places.size()) / p.cfg().find_prop(t.prop)->count;
    p.log(fmt::format("row {} passed", m.places.size()));
    return true;
}

// ---------------------------------------------------------------------- bins
bool read_labels(Pilot& p, const TaskConfig& t, Memory&) {
    const auto read = [&](const Part& q) {  // the label is known
        return q.track && p.cfg().find_class(q.cls)->vote >= 1.0;
    };
    p.wait_for(
        [&] {
            const auto parts = p.get(t.prop).parts;
            return std::all_of(parts.begin(), parts.end(), read);
        },
        5.0);
    return true;
}

bool drops_left(Pilot& p, const TaskConfig& t, Memory& m) {
    return p.left(t.get<std::string>("tool")) > 0 &&
           static_cast<int>(m.places.size()) < t.get("count", 2);
}

/** The nearest with our label, else any. */
bool choose_bin(Pilot& p, const TaskConfig& t, Memory& m) {
    const auto wanted = t.names("into");
    const auto free = [&](const Part& q) {
        return !among(m.places, q.pos.head<2>(), 0.3);
    };
    /** Where the nearest one not used yet is. */
    const auto choose = [&](bool any) {
        std::optional<Vec2> out;
        const Vec2 here = p.here().xy();
        for (const auto& q : p.get(t.prop).parts) {
            const Vec2 at = q.pos.head<2>();
            const bool ours =
                std::count(wanted.begin(), wanted.end(), q.cls) > 0;
            if (q.track && free(q) && (ours || any) &&
                (!out || (at - here).norm() < (*out - here).norm())) {
                out = at;
            }
        }
        return out;
    };
    auto bin = choose(false);
    if (!bin && !m.places.empty()) {  // only some are in view from low down
        p.look_at([&] { return p.get(t.prop); });
        p.wait_for([&] { return choose(false).has_value(); }, 4.0);
        bin = choose(false);
    }
    if (!bin) {
        bin = choose(true);  // another is still worth something
    }
    if (!bin) {
        throw Failed("no container left");
    }
    m.at = *bin;
    return true;
}

bool drop_into(Pilot& p, const TaskConfig& t, Memory& m) {
    const auto tool = t.get<std::string>("tool");
    const double height = t.get<double>("height");
    const Vec2 first = m.at;
    Vec2 at = first;
    p.use(
        tool, [&] { return p.get(t.prop); },
        [&](const Prop& bins) {
            // the same one: the nearest seen to where it was
            const Part* it = nullptr;
            const auto off = [&](const Part& q) {
                return (q.pos.head<2>() - at).norm();
            };
            for (const auto& q : bins.parts) {
                if (q.track && (!it || off(q) < off(*it))) {
                    it = &q;
                }
            }
            if (!it) {
                throw Failed("no container in sight");
            }
            if ((it->pos.head<2>() - first).norm() < 0.4) {
                at = it->pos.head<2>();
            }
            return Aim{it->pos, it->pos - Vec3(0, 0, height), p.here().yaw,
                       0.06};
        });
    m.places.push_back(at);
    m.done = static_cast<double>(m.places.size()) / t.get("count", 2);
    return true;
}

// --------------------------------------------------------------------- board
/** The next opening to fire through, none when there is nothing left to do. */
std::optional<std::string> next_opening(Pilot& p,
                                        const TaskConfig& t,
                                        const Memory& m) {
    for (const auto& o : t.names("openings")) {
        if (!m.used.count(o) && p.left(t.get<std::string>("tool")) > 0) {
            return o;
        }
    }
    return std::nullopt;
}

bool shots_left(Pilot& p, const TaskConfig& t, Memory& m) {
    return next_opening(p, t, m).has_value();
}

bool fire(Pilot& p, const TaskConfig& t, Memory& m) {
    const auto tool = t.get<std::string>("tool");
    const double distance = t.get<double>("distance");
    const std::string opening = next_opening(p, t, m).value();
    const double room = p.cfg().find_class(opening)->radius -
                        p.cfg().vehicle.tools.at(tool).radius - 0.01;
    // the board is seen from further away than its openings
    const auto seen = [&] {
        const auto board = p.seen(t.prop);
        return board && std::any_of(board->parts.begin(), board->parts.end(),
                                    [&](const auto& q) {
                                        return q.track && q.cls == opening;
                                    });
    };
    if (!seen()) {
        p.go(
            [&] {
                const Prop board = p.get(t.prop);
                const Vec2 n = board.through(p.here().xy());
                const Vec2 c =
                    board.pose.xy() - n * p.cfg().find_prop(t.prop)->view_m;
                return Legs{
                    {c.x(), c.y(), board.pose.z, std::atan2(n.y(), n.x())}};
            },
            {.tol = 0.3, .enough = seen});
        p.wait_for(seen, 6.0);
    }
    std::optional<Vec3> at;  // there may be more like it, stay with one
    p.use(
        tool, [&] { return p.get(t.prop); },
        [&](const Prop& board) {
            const Part* hole = nullptr;
            for (const auto& q : board.parts) {
                if (q.track && q.cls == opening &&
                    (!hole ||
                     (at && (q.pos - *at).norm() < (hole->pos - *at).norm()))) {
                    hole = &q;
                }
            }
            if (!hole) {
                throw Failed("no " + opening);
            }
            at = hole->pos;
            const Vec2 n = board.through(p.here().xy());
            Vec3 from = hole->pos;
            from.head<2>() -= n * distance;
            return Aim{hole->pos, from, std::atan2(n.y(), n.x()),
                       std::max(room, 0.01)};
        });
    m.used.insert(opening);
    m.done = static_cast<double>(m.used.size()) /
             static_cast<double>(t.names("openings").size());
    return true;
}

// ------------------------------------------------------------------- octagon
bool go_inside(Pilot& p, const TaskConfig& t, Memory& m) {
    const double under = t.get<double>("depth_under");
    p.depth(under);  // before going in, not on the way
    m.from = p.here().xy();
    p.go(
        [&] {
            const Pose c = p.get(t.prop).pose;
            const Pose r = p.here();
            return Legs{{c.x, c.y, under,
                         r.dist_xy(c) > 0.5 ? r.bearing_to(c) : r.yaw}};
        },
        {.tol = 0.3});
    return true;
}

bool face_image(Pilot& p, const TaskConfig& t, Memory&) {
    const auto face = t.names("face");
    const auto image = [&] { return p.world().best(face); };
    for (int k = 0; k < 3 && !face.empty() && !image(); ++k) {
        p.turn(p.here().yaw + rad(90));
        p.wait_for([&] { return image() != nullptr; }, 1.5);
    }
    if (const auto* it = image()) {
        p.turn(p.here().bearing_to(pose_at(it->pos)));
    }
    return true;
}

bool come_up(Pilot& p, const TaskConfig& t, Memory&) {
    p.depth(kSurface);
    p.depth(t.get<double>("depth_under"));
    return true;
}

bool leave(Pilot& p, const TaskConfig& t, Memory& m) {
    const double under = t.get<double>("depth_under");
    // out the way we came, before anything goes deeper: there is a table below
    const Vec2 c = p.get(t.prop).pose.xy();
    const Vec2 back = (m.from - c).norm() > 0.5
                          ? Vec2((m.from - c).normalized())
                          : heading(p.here().yaw + kPi);
    const Vec2 out = c + t.get("leave_m", 2.0) * back;
    p.go(Pose{out.x(), out.y(), under, p.here().yaw}, {.tol = 0.4});
    return true;
}

// --------------------------------------------------- the tasks, step after
// step
void pass_gate(Pilot& p, const TaskConfig& t, Memory& m) {
    find(p, t, m);
    look_at(p, t, m);
    note_divider(p, t, m);
    spin(p, t, m);
    go_through(p, t, m);
}

void pass_rows(Pilot& p, const TaskConfig& t, Memory& m) {
    start_rows(p, t, m);
    while (rows_left(p, t, m)) {
        find_row(p, t, m);
        look_at_row(p, t, m);
        pass_row(p, t, m);
    }
}

void drop(Pilot& p, const TaskConfig& t, Memory& m) {
    find(p, t, m);
    look_at(p, t, m);
    read_labels(p, t, m);
    while (drops_left(p, t, m)) {
        choose_bin(p, t, m);
        drop_into(p, t, m);
    }
}

void shoot(Pilot& p, const TaskConfig& t, Memory& m) {
    find(p, t, m);
    look_at(p, t, m);
    while (shots_left(p, t, m)) {
        fire(p, t, m);
    }
}

void surface(Pilot& p, const TaskConfig& t, Memory& m) {
    find(p, t, m);
    go_inside(p, t, m);
    face_image(p, t, m);
    come_up(p, t, m);
    leave(p, t, m);
}

}  // namespace

std::map<std::string, Step>& steps() {
    static std::map<std::string, Step> all{
        {"Find", find},
        {"LookAt", look_at},
        {"NoteDivider", note_divider},
        {"Spin", spin},
        {"GoThrough", go_through},
        {"StartRows", start_rows},
        {"RowsLeft", rows_left},
        {"FindRow", find_row},
        {"LookAtRow", look_at_row},
        {"PassRow", pass_row},
        {"ReadLabels", read_labels},
        {"DropsLeft", drops_left},
        {"ChooseBin", choose_bin},
        {"DropInto", drop_into},
        {"ShotsLeft", shots_left},
        {"Fire", fire},
        {"GoInside", go_inside},
        {"FaceImage", face_image},
        {"ComeUp", come_up},
        {"Leave", leave},
    };
    return all;
}

std::map<std::string, TaskKind>& task_kinds() {
    static std::map<std::string, TaskKind> all{
        {"pass_gate",
         {pass_gate,
          {"through", "under"},
          {"homeward", "spin", "spin_before_m"}}},
        {"pass_rows", {pass_rows, {"aside"}, {"keep"}}},
        {"drop", {drop, {"tool", "into", "height"}, {"count"}}},
        {"shoot", {shoot, {"tool", "openings", "distance"}, {}}},
        {"surface", {surface, {"depth_under"}, {"face", "leave_m"}}},
    };
    return all;
}

}  // namespace vortex::mission
