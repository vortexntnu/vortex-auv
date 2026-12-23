#include "vortex_autonomy/tasks.hpp"

#include <spdlog/fmt/fmt.h>
#include <algorithm>
#include <limits>
#include <memory>
#include <set>

#include "vortex_autonomy/skills.hpp"

namespace vortex::autonomy {

namespace {

using Names = std::vector<std::string>;

template <typename T>
T get(const TaskConfig& t, const std::string& key) {
    return t.settings[key].as<T>();
}

template <typename T>
T get(const TaskConfig& t, const std::string& key, const T& fallback) {
    const auto n = t.settings[key];
    return n ? n.as<T>() : fallback;
}

template <typename T>
std::optional<T> maybe(const TaskConfig& t, const std::string& key) {
    const auto n = t.settings[key];
    return n ? std::optional<T>(n.as<T>()) : std::nullopt;
}

/** The setting depth, else the depth we are at. */
std::function<double(Ctx&)> depth_or_here(const TaskConfig& t) {
    return [z = maybe<double>(t, "depth")](Ctx& ctx) {
        return z ? *z : ctx.robot.pose().z;
    };
}

TrackPtr first(const std::vector<TrackPtr>& trs) {
    return trs.empty() ? nullptr : trs[0];
}

Names joined(Names a, const Names& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

// ------------------------------------------------------------------ crossing
/** Cross an opening (gate half). width: of one opening, when there are two. */
NodePtr pass_through(const TaskConfig& t) {
    const auto& name = t.name;
    const auto prefer = get<Names>(t, "prefer");
    const auto classes = get<Names>(t, "classes");
    const auto width = maybe<double>(t, "width");
    const double role_wait_s = get(t, "role_wait_s", 15.0);
    const auto other_seen = std::make_shared<std::optional<double>>();

    const Pick pick = [=](Ctx& ctx) -> TrackPtr {
        for (const auto& c : ctx.with_role(prefer)) {
            if (const auto tr = first(ctx.world.get(c))) {
                return tr;
            }
        }
        // the wanted one does not show up though another is in view: better
        // through that one
        if (const auto other =
                first(ctx.world.get_any(ctx.with_role(classes)))) {
            if (!*other_seen) {
                *other_seen = ctx.robot.now();
            }
            if (ctx.robot.now() - **other_seen > role_wait_s) {
                return other;
            }
        }
        return nullptr;
    };
    // The divider is halfway between the two signs.
    const auto divider = [=](Ctx& ctx,
                             const TrackPtr& tr) -> std::optional<Vec2> {
        for (const auto& o : ctx.world.get_any(ctx.with_role(classes))) {
            if (o != tr) {
                return 0.5 * (tr->pos + o->pos).head<2>();
            }
        }
        return std::nullopt;
    };
    const auto opening = [=](Ctx& ctx) -> std::optional<Plane> {
        const auto tr = pick(ctx);
        if (!tr) {
            return std::nullopt;
        }
        Plane out{tr->pos, normal_toward(*tr, ctx)};
        const auto mid = divider(ctx, tr);
        if (mid && width) {
            // the sign need not hang in the middle of its opening, but the
            // divider does stand half an opening from there
            const Vec2 right = right_of(out.normal);
            const double side =
                right.dot(tr->pos.head<2>() - *mid) > 0 ? 1.0 : -1.0;
            out.centre.head<2>() = *mid + right * side * *width / 2;
        }
        return out;
    };
    /** Which side the divider between the openings was on while passing. */
    const auto note_side = [=](Ctx& ctx) {
        std::string side = ctx.cfg.mission.default_divider_side;
        if (const auto tr = pick(ctx)) {
            if (const auto mid = divider(ctx, tr)) {
                const Vec2 right = right_of(normal_toward(*tr, ctx));
                side =
                    right.dot(*mid - tr->pos.head<2>()) > 0 ? "right" : "left";
            }
        }
        if (!ctx.bb.divider_side) {  // the first crossing (the gate) decides
            ctx.bb.divider_side = side;
        }
        ctx.log(name + ": divider on the " + side);
        return true;
    };

    return sequence(
        name, {find(name + ": find", t.area, classes,
                    [pick](Ctx& ctx) { return pick(ctx) != nullptr; }),
               measure(name + ": measure", pick),
               action(name + ": note side", note_side),
               cross_plane(name + ": pass", opening,
                           {.depth = depth_or_here(t),
                            .after = maybe<double>(t, "after"),
                            .toward_start =
                                get<std::string>(t, "toward", "") == "start",
                            .span = get(t, "span_m", 3.0)})});
}

// ---------------------------------------------------------------------- rows
/**
 * Pass rows of posts (slalom): each row is a centre post with side posts left
 * and right, a gap away. Pass on the side the divider was on at the first
 * opening, so the centre post stays on the same side; centre_on sets it
 * instead.
 */
class Rows {
   public:
    explicit Rows(const TaskConfig& t)
        : area_(t.area),
          centre_(get<std::string>(t, "centre")),
          side_(get<std::string>(t, "side")),
          gap_(get<double>(t, "gap")),
          centre_on_(maybe<std::string>(t, "centre_on")) {}

    int count{0};

    void start(Ctx& ctx) {
        const Pose r = ctx.robot.pose();
        const auto g = ctx.world.area_guess(area_);
        heading_ = g && r.dist_xy(*g) > 1.0 ? r.bearing_to(*g) : r.yaw;
        count = 0;
    }

    double heading(const Ctx& ctx) const {
        return heading_.value_or(ctx.robot.pose().yaw);
    }

    TrackPtr current(const Ctx& ctx) const { return ctx.world.by_id(current_); }

    bool sees_next(const Ctx& ctx) const { return next(ctx) != nullptr; }

    bool choose(const Ctx& ctx) {
        const auto tr = next(ctx);
        if (tr) {
            current_ = tr->id;
        }
        return tr != nullptr;
    }

    std::string mark_passed(Ctx& ctx) {
        const auto tr = current(ctx);
        std::string at;
        if (tr) {
            tr->passed = true;
            const Vec2 n = plane(ctx)->normal;
            heading_ = std::atan2(n.y(), n.x());
            ++count;
            at = fmt::format(" at {:.1f}, {:.1f}", tr->pos.x(), tr->pos.y());
        }
        return fmt::format("row {} passed, centre post{}", count, at);
    }

    /** The gap to go through, and which way. */
    std::optional<Plane> plane(const Ctx& ctx) const {
        const auto tr = current(ctx);
        if (!tr) {
            return std::nullopt;
        }
        const Vec2 at = tr->pos.head<2>();
        Vec2 h = autonomy::heading(heading(ctx));
        auto row = whole_row(ctx, *tr, h);
        if (!row) {
            // the other rows face about the same way; no whole row seen: the
            // way we came
            Vec2 sum = Vec2::Zero();
            for (const auto& other : ctx.world.get(centre_)) {
                if (const auto o = whole_row(ctx, *other, h)) {
                    sum += o->normal;
                }
            }
            if (sum.norm() > 0) {
                h = sum.normalized();
            }
            row = half_row(ctx, *tr, h);
        }
        const Vec2 n = row->normal;
        const Vec2 lat = right_of(n) * side_sign(ctx);
        Vec2 mid = at + lat * gap_ / 2;
        double nearest = std::numeric_limits<double>::infinity();
        for (const auto& s : row->sides) {
            const Vec2 d = s->pos.head<2>() - at;
            if (d.dot(lat) > 0 && d.norm() < nearest) {
                nearest = d.norm();
                mid = at + d / 2;
            }
        }
        return Plane{{mid.x(), mid.y(), tr->pos.z()}, n};
    }

   private:
    struct Row {
        Vec2 normal;
        std::vector<TrackPtr> sides;
    };

    /** Centre post on our right: pass left of it. */
    double side_sign(const Ctx& ctx) const {
        const std::string side =
            centre_on_ ? *centre_on_ : ctx.bb.divider_side.value_or("right");
        return side == "right" ? -1.0 : 1.0;
    }

    /** The nearest row ahead that is not passed yet. */
    TrackPtr next(const Ctx& ctx) const {
        const Vec2 h = autonomy::heading(heading(ctx));
        TrackPtr best;
        double nearest = std::numeric_limits<double>::infinity();
        for (const auto& tr : ctx.world.get(centre_)) {
            const double ahead =
                h.dot(tr->pos.head<2>() - ctx.robot.pose().xy());
            if (!tr->passed && ahead >= -0.3 && ahead < nearest) {
                nearest = ahead;
                best = tr;
            }
        }
        return best;
    }

    /** Side posts about one gap from a centre post. */
    std::vector<TrackPtr> side_posts(const Ctx& ctx, const Track& tr) const {
        std::vector<TrackPtr> out;
        for (const auto& s : ctx.world.get(side_)) {
            const double d = (s->pos - tr.pos).head<2>().norm();
            if (std::abs(d - gap_) < 0.35 * gap_) {
                out.push_back(s);
            }
        }
        return out;
    }

    /** Unit normal of the line a-b, pointing along h. */
    static Vec2 across(const Track& a, const Track& b, const Vec2& h) {
        const Vec2 d = (a.pos - b.pos).head<2>();
        const Vec2 n = Vec2(d.y(), -d.x()) / std::max(d.norm(), 1e-6);
        return n.dot(h) > 0 ? n : Vec2(-n);
    }

    /** When a side post is seen on each side of the centre post, on one line
     * with it: the posts alone say which way the row faces, however the vehicle
     * came to it. */
    std::optional<Row> whole_row(const Ctx& ctx,
                                 const Track& tr,
                                 const Vec2& h) const {
        const auto near = side_posts(ctx, tr);
        std::optional<Row> out;
        double least = 0.4 * gap_;
        for (size_t i = 0; i < near.size(); ++i) {
            for (size_t j = i + 1; j < near.size(); ++j) {
                const double off =
                    (near[i]->pos + near[j]->pos - 2 * tr.pos).head<2>().norm();
                if (off < least) {
                    least = off;
                    out =
                        Row{across(*near[i], *near[j], h), {near[i], near[j]}};
                }
            }
        }
        return out;
    }

    /** From the one side post that fits h best, or h itself. */
    Row half_row(const Ctx& ctx, const Track& tr, const Vec2& h) const {
        Row out{h, {}};
        // a side post nearly straight ahead belongs to the next row
        double best = std::cos(rad(45));
        for (const auto& s : side_posts(ctx, tr)) {
            const Vec2 n = across(*s, tr, h);
            if (n.dot(h) >= best && (out.sides.empty() || n.dot(h) > best)) {
                best = n.dot(h);
                out = {n, {s}};
            }
        }
        return out;
    }

    std::string area_, centre_, side_;
    double gap_;
    std::optional<std::string> centre_on_;
    std::optional<double> heading_;
    int current_{0};
};

NodePtr rows(const TaskConfig& t) {
    const auto& name = t.name;
    const auto state = std::make_shared<Rows>(t);
    const int max_rows = get<int>(t, "max_rows");
    const double look_ahead_m = get<double>(t, "look_ahead_m");
    const Check sees_next = [state](Ctx& ctx) { return state->sees_next(ctx); };
    const Pick current = [state](Ctx& ctx) { return state->current(ctx); };

    const auto one_row = [=](Ctx&) -> NodePtr {
        if (state->count >= max_rows) {
            return nullptr;
        }
        return sequence(
            name + ": row",
            {state->count == 0
                 ? find(name + ": find row", t.area,
                        {get<std::string>(t, "centre")}, sees_next)
                 // straight ahead along the channel
                 : look_ahead(
                       name + ": next row",
                       [=](Ctx& ctx) {
                           return ctx.robot.pose()
                               .compose({look_ahead_m, 0, 0, 0})
                               .with_yaw(state->heading(ctx));
                       },
                       sees_next),
             action(name + ": choose row",
                    [state](Ctx& ctx) { return state->choose(ctx); }),
             retry(name + ": through row",
                   sequence(name + ": through",
                            {measure(name + ": measure row", current,
                                     {.seconds = 3.0,
                                      .stay_m = get(t, "look_from_m", 3.5),
                                      .flow = true}),
                             cross_plane(name + ": pass row",
                                         [state](Ctx& ctx) {
                                             return state->plane(ctx);
                                         },
                                         {.depth = depth_or_here(t),
                                          .before = get(t, "before", 1.0),
                                          .after = get(t, "after", 0.6)})}),
                   2),
             action(name + ": mark", [=](Ctx& ctx) {
                 ctx.log(name + ": " + state->mark_passed(ctx));
                 return true;
             })});
    };

    return sequence(name, {action(name + ": start",
                                  [state](Ctx& ctx) {
                                      state->start(ctx);
                                      return true;
                                  }),
                           repeat_while(name + ": rows", one_row),
                           action(name + ": any row",
                                  [state](Ctx&) { return state->count > 0; })});
}

// ---------------------------------------------------------------- tool tasks
/** Drop markers into containers seen from above, one in each. targets: classes,
 * best first; fallback: used when no target is left; height: tool above the
 * container. */
NodePtr drop(const TaskConfig& t) {
    struct State {
        std::set<int> used;
        int target{0};
        std::optional<double> all_seen;
    };
    const auto& name = t.name;
    const auto state = std::make_shared<State>();
    const auto targets = get<Names>(t, "targets");
    const auto any = joined(targets, get(t, "fallback", Names{}));
    const double height = get<double>(t, "height");
    const double role_wait_s = get(t, "role_wait_s", 10.0);

    const Pick free = [=](Ctx& ctx) -> TrackPtr {
        for (const auto& tr : ctx.world.get_any(ctx.with_role(any))) {
            if (!state->used.count(tr->id)) {
                return tr;
            }
        }
        return nullptr;
    };
    /** The reserved container, none once a better one is known: its image may
     * turn out to be another when seen from close up. */
    const Pick target = [=](Ctx& ctx) -> TrackPtr {
        const auto tr = ctx.world.by_id(state->target);
        const auto best = free(ctx);
        const auto order = ctx.with_role(any);
        const auto rank = [&](const Track& q) {
            return std::find(order.begin(), order.end(), q.cls) - order.begin();
        };
        return tr && best && rank(*best) < rank(*tr) ? nullptr : tr;
    };
    const Check known = [free](Ctx& ctx) { return free(ctx) != nullptr; };
    const Check all_seen = [=](Ctx& ctx) {
        return static_cast<int>(ctx.world.get_any(ctx.with_role(any)).size()) >=
               ctx.cfg.find_area(t.area)->count;
    };
    // Any container will do only when the right one is not among them: all
    // seen, and time to read them.
    const Check role_seen = [=](Ctx& ctx) {
        if (!ctx.world.get_any(ctx.with_role(targets)).empty()) {
            return true;
        }
        if (!all_seen(ctx)) {
            return false;
        }
        if (!state->all_seen) {
            state->all_seen = ctx.robot.now();
        }
        return ctx.robot.now() - *state->all_seen > role_wait_s;
    };
    const auto above = [height](Ctx& ctx, const Track& tr) {
        return ToolTarget{tr.pos - Vec3(0, 0, height), ctx.robot.pose().yaw};
    };

    std::vector<NodePtr> steps{selector(
        name + ": look", {find(name + ": find", t.area, any, role_seen),
                          action(name + ": any container", known)})};
    for (int k = 1; k <= get(t, "count", 2); ++k) {
        const auto step = [&](const std::string& what) {
            return fmt::format("{}: {} {}", name, what, k);
        };
        steps.push_back(force_success(
            step("marker"),
            retry(step("marker"),
                  sequence(step("marker"),
                           {selector(step("another"),
                                     {action(step("known"),
                                             [=](Ctx& ctx) {
                                                 return known(ctx) ||
                                                        all_seen(ctx);
                                             }),
                                      find(step("find"), t.area, any, known)}),
                            action(step("choose"),
                                   [=](Ctx& ctx) {
                                       const auto tr = free(ctx);
                                       if (tr) {
                                           state->target = tr->id;
                                       }
                                       return tr != nullptr;
                                   }),
                            measure(step("measure"), target, {.seconds = 4.0}),
                            use_tool(step("drop"), target,
                                     get<std::string>(t, "tool"), above),
                            action(step("dropped"),
                                   [state](Ctx&) {
                                       state->used.insert(state->target);
                                       return true;
                                   })}),
                  3)));
    }
    steps.push_back(action(name + ": any dropped",
                           [state](Ctx&) { return !state->used.empty(); }));
    return sequence(name, steps);
}

/** Fire through the openings of a flat board, in the order given. distance:
 * from the tool to the board. */
NodePtr shoot(const TaskConfig& t) {
    const auto& name = t.name;
    const auto openings = get<Names>(t, "openings");
    const auto board_class = get<std::string>(t, "board");
    const double distance = get<double>(t, "distance");
    const auto fired = std::make_shared<bool>(false);

    const auto one_of = [](const std::string& cls) -> Pick {
        return [cls](Ctx& ctx) {
            return first(ctx.world.get(ctx.with_role(cls)));
        };
    };
    const Pick board = one_of(board_class);
    const Pick something = [=, opening = one_of(openings.at(0))](Ctx& ctx) {
        const auto b = board(ctx);
        return b ? b : opening(ctx);
    };
    const auto aim = [=](Ctx& ctx, const Track& tr) {
        const auto b = board(ctx);
        const Vec2 n = normal_toward(b && b->yaw ? *b : tr, ctx);
        Vec3 at = tr.pos;
        at.head<2>() -= n * distance;
        return ToolTarget{at, std::atan2(n.y(), n.x())};
    };

    std::vector<NodePtr> steps{
        find(name + ": find", t.area, joined({board_class}, openings),
             [=](Ctx& ctx) { return something(ctx) != nullptr; }),
        measure(name + ": measure", something, {.seconds = 5.0})};
    for (size_t k = 1; k <= openings.size(); ++k) {
        const auto step = [&](const std::string& what) {
            return fmt::format("{}: {} {}", name, what, k);
        };
        const Pick opening = one_of(openings[k - 1]);
        const Check seen = [opening](Ctx& ctx) {
            return opening(ctx) != nullptr;
        };
        steps.push_back(force_success(
            step("shot"),
            retry(step("shot"),
                  sequence(
                      step("shot"),
                      {selector(
                           step("know opening"),
                           {action(step("known"), seen),
                            // from where the whole board is in view
                            sequence(step("look again"),
                                     {measure(step("board again"), board),
                                      wait_until(step("seen"), seen, 8.0)})}),
                       measure(step("opening"), opening, {.seconds = 3.0}),
                       use_tool(step("fire"), opening,
                                get<std::string>(t, "tool"), aim),
                       action(step("fired"),
                              [fired](Ctx&) { return *fired = true; })}),
                  3)));
    }
    steps.push_back(
        action(name + ": any fired", [fired](Ctx&) { return *fired; }));
    return sequence(name, steps);
}

// ------------------------------------------------------------------- surface
/** Surface inside a floating area. depth_under: to go in under its frame; face:
 * image classes to turn to, best first. */
NodePtr surface(const TaskConfig& t) {
    const auto& name = t.name;
    const double under = get<double>(t, "depth_under");
    const auto face = get(t, "face", Names{});
    const auto face_image = [face](Ctx& ctx) {
        const Pose r = ctx.robot.pose();
        const auto tr = first(ctx.world.get_any(ctx.with_role(face)));
        return tr ? r.bearing_to(tr->pose()) : r.yaw;
    };
    const auto centre = [area = t.area, under](Ctx& ctx) -> Legs {
        const auto g = ctx.world.area_guess(area);
        if (!g) {
            return {};
        }
        return {{g->x, g->y, under, ctx.robot.pose().bearing_to(*g)}};
    };
    return sequence(
        name,
        {find(name + ": find", t.area, get<Names>(t, "classes")),
         // before going in, not on the way
         depth(name + ": below the frame", under),
         go_to(name + ": under centre", centre, {.tol = 0.3}),
         force_success(name + ": look for images",
                       turn(name + ": face image", face_image)),
         // the normal tolerance would call it done while still under water
         depth(name + ": surface", kSurface, {.tol = 0.12, .hold = 2.0}),
         force_success(name + ": spin",
                       spin(name + ": spin", get(t, "spin_turns", 0.0))),
         depth(name + ": submerge", under)});
}

}  // namespace

std::map<std::string, Template>& templates() {
    static std::map<std::string, Template> all{
        {"pass_through",
         {{"area", "prefer", "classes"},
          {"width", "depth", "after", "toward", "span_m", "role_wait_s"},
          pass_through}},
        {"rows",
         {{"area", "centre", "side", "gap", "max_rows", "look_ahead_m"},
          {"centre_on", "depth", "before", "after", "look_from_m"},
          rows}},
        {"drop",
         {{"area", "targets", "tool", "height"},
          {"fallback", "count", "role_wait_s"},
          drop}},
        {"shoot",
         {{"area", "board", "openings", "tool", "distance"}, {}, shoot}},
        {"surface",
         {{"area", "classes", "depth_under"}, {"face", "spin_turns"}, surface}},
    };
    return all;
}

}  // namespace vortex::autonomy
