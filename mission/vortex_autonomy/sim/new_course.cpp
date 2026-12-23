#include <spdlog/fmt/fmt.h>
#include <algorithm>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <set>
#include <stdexcept>

#include "run.hpp"
#include "sim.hpp"

/** A course file as a Stonefish course of plain boxes, see README.md. The
 * detector's names are only numbers here: each element borrows a landmark type
 * with enough subtypes. */
namespace {

using namespace vortex::autonomy;  // NOLINT(build/namespaces)
using mock::Element;
using mock::Layout;
using Names = std::vector<std::string>;

struct Borrowed {
    std::string type;
    int number;
    Names subtypes;
};

std::map<std::string, std::vector<Borrowed>> borrowed() {
    return {
        {"opening",
         {{"GATE", 6, {"GATE_SEARCH_RESCUE", "GATE_SURVEY_REPAIR"}},
          {"ARUCO_BOARD",
           2,
           {"ARUCO_BOARD_CAMERA", "ARUCO_BOARD_SONAR",
            "ARUCO_BOARD_DETECTION"}}}},
        {"rows",
         {{"SLALOM_PIPE", 7, {"SLALOM_PIPE_WHITE", "SLALOM_PIPE_RED"}},
          {"VALVE", 5, {"VALVE_VERTICAL", "VALVE_HORIZONTAL"}}}},
        {"targets",
         {{"BIN",
           9,
           {"BIN_SEARCH_RESCUE", "BIN_SURVEY_REPAIR", "BIN_UNCLASSIFIED"}}}},
        {"board",
         {{"TORPEDO_BOARD",
           8,
           {"TORPEDO_BOARD_WHOLE", "TORPEDO_OPENING_LARGE_LEFT",
            "TORPEDO_OPENING_LARGE_RIGHT", "TORPEDO_OPENING_SMALL_TOP",
            "TORPEDO_OPENING_SMALL_BOTTOM"}}}},
        {"zone",
         {{"OCTAGON",
           12,
           {"OCTAGON_WHOLE", "OCTAGON_IMAGE_REPAIR", "OCTAGON_IMAGE_RESCUE",
            "OCTAGON_IMAGE_SEARCH", "OCTAGON_IMAGE_SURVEY"}}}}};
}

Layout load_layout(const std::string& path) {
    Layout l = mock::course_file(path, 0);
    for (const auto& e : l.elements) {
        if (auto* z = dynamic_cast<mock::Zone*>(e.get())) {
            z->hold_still();
        }
    }
    return l;
}

struct Solid {
    std::string name;
    Pose pose;
    Vec3 half;
    std::string look;
};

struct Mark {
    std::string cls;
    size_t solid;
    Pose pose;
    std::string more;
};

struct Shape {
    std::string name;
    std::vector<Solid> solids;
    std::vector<Mark> marks;

    size_t add(const Pose& p, const Vec3& half, const std::string& look) {
        solids.push_back(
            {fmt::format("{}_{}", name, solids.size()), p, half, look});
        return solids.size() - 1;
    }
};

void posts(const Element& e, Shape& s) {
    for (size_t k = 0; k < e.posts.size(); ++k) {
        const auto& p = e.posts[k];
        const bool mid = p.name.find(" mid ") != std::string::npos;
        const size_t i =
            s.add({p.x, p.y, (p.top + p.bottom) / 2, 0},
                  {p.r, p.r, (p.bottom - p.top) / 2}, mid ? "Red" : "White");
        if (e.kind == "rows") {
            s.marks.push_back({e.objs[k]->cls, i, e.objs[k]->pose,
                               R"(size="0.15" extent="0.06 0.06 0.9")"});
        }
    }
}

void opening(const mock::Opening& e, Shape& s) {
    const double yaw = e.pose.yaw;
    s.add(e.pose.with_z(e.top), {0.03, e.total / 2, 0.03}, "White");
    for (size_t k = 0; k < e.gaps.size(); ++k) {
        // a sign hanging from the beam, no direction given
        const Pose p = e.pose.compose({0, e.gaps[k].centre, e.top + 0.18, 0})
                           .with_yaw(yaw);
        s.marks.push_back({e.objs[k]->cls,
                           s.add(p, {0.01, 0.15, 0.15}, "Yellow"), p,
                           R"(size="0.3" extent="0.02 0.3 0.3")"});
    }
}

void targets(const mock::Targets& e, double floor, Shape& s) {
    for (size_t k = 0; k < e.targets.size(); ++k) {
        const Pose& p = e.targets[k].pose;
        const size_t i = s.add(
            p.with_z(floor - 0.225),
            {mock::Targets::kHalfX, mock::Targets::kHalfY, 0.225}, "Green");
        const Pose up = p.with_z(p.z - 0.02);
        s.marks.push_back(
            {e.objs[k]->cls, i, up, R"(camera="down" size="0.4")"});
        s.marks.push_back({e.unknown, i, up, R"(size="0.4")"});
    }
}

/** The board in pieces around its holes. */
void board(const mock::Board& e, Shape& s) {
    const double yaw = e.pose.yaw;
    std::set<double> ys{-0.5, 0.5}, zs{-0.6, 0.6};
    for (const auto& h : e.holes) {
        ys.insert({h.y - h.r, h.y + h.r});
        zs.insert({h.z - h.r, h.z + h.r});
    }
    for (auto y0 = ys.begin(), y1 = std::next(y0); y1 != ys.end(); ++y0, ++y1) {
        for (auto z0 = zs.begin(), z1 = std::next(z0); z1 != zs.end();
             ++z0, ++z1) {
            const double y = (*y0 + *y1) / 2, z = (*z0 + *z1) / 2;
            if (std::none_of(e.holes.begin(), e.holes.end(),
                             [&](const auto& h) {
                                 return std::abs(y - h.y) < h.r &&
                                        std::abs(z - h.z) < h.r;
                             })) {
                s.add(e.pose.compose({0, y, z, 0}).with_yaw(yaw),
                      {0.02, (*y1 - *y0) / 2, (*z1 - *z0) / 2}, "Blue");
            }
        }
    }
    const auto front = [yaw](const Pose& p) {
        return p.with_yaw(yaw).compose({-0.03, 0, 0, 0}).with_yaw(yaw);
    };
    s.marks.push_back({e.board_class, 0, front(e.pose),
                       R"(normal="-1 0 0" max_range="10" max_view_angle="75" )"
                       R"(min_range="1.5" size="1.0")"});
    for (const auto& h : e.holes) {
        s.marks.push_back(
            {h.cls, 0, front(e.pose.compose({0, h.y, h.z, 0})),
             fmt::format(R"(normal="-1 0 0" max_range="4" max_view_angle="45" )"
                         R"(size="{}")",
                         2 * h.r)});
    }
}

void zone(const mock::Zone& e, Shape& s) {
    const Pose& c = e.ring;
    for (int k = 0; k < 8; ++k) {
        const double a = k * kPi / 4;
        s.add(c.compose({e.r * std::cos(a), e.r * std::sin(a), 0, 0})
                  .with_yaw(c.yaw + a),
              {0.05, e.r * std::tan(kPi / 8), 0.05}, "Orange");
    }
    s.marks.push_back(
        {e.zone_class, 0, c.with_z(0.0), fmt::format("size=\"{}\"", 2 * e.r)});
    for (const auto& image : e.images) {
        const Pose p = image.pose.with_yaw(c.bearing_to(image.pose));
        s.marks.push_back({image.cls, s.add(p, {0.01, 0.2, 0.2}, "Yellow"), p,
                           R"(size="0.4")"});
    }
}

Shape shape(const Element& e, double floor) {
    Shape s{e.name, {}, {}};
    posts(e, s);
    if (const auto* o = dynamic_cast<const mock::Opening*>(&e)) {
        opening(*o, s);
    } else if (const auto* t = dynamic_cast<const mock::Targets*>(&e)) {
        targets(*t, floor, s);
    } else if (const auto* b = dynamic_cast<const mock::Board*>(&e)) {
        board(*b, s);
    } else if (const auto* z = dynamic_cast<const mock::Zone*>(&e)) {
        zone(*z, s);
    }
    return s;
}

std::string box(const Solid& b) {
    return fmt::format(
        "  <static name=\"{}\" type=\"box\">\n"
        "    <dimensions xyz=\"{:.4f} {:.4f} {:.4f}\"/>\n"
        "    <origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n"
        "    <material name=\"Concrete\"/>\n    <look name=\"{}\"/>\n"
        "    <world_transform xyz=\"{:.4f} {:.4f} {:.4f}\" rpy=\"0 0 "
        "{:.5f}\"/>\n  </static>\n",
        b.name, 2 * b.half.x(), 2 * b.half.y(), 2 * b.half.z(), b.look,
        b.pose.x, b.pose.y, b.pose.z, b.pose.yaw);
}

std::string read(const std::string& path) {
    std::ifstream f(path);
    if (!f) {
        throw std::runtime_error("cannot read " + path);
    }
    return {std::istreambuf_iterator<char>(f), {}};
}

template <typename T>
void write(const std::string& path, const T& what) {
    std::ofstream f(path);
    f << what << "\n";
    if (!f) {
        throw std::runtime_error("cannot write " + path);
    }
}

/** The scenario with our course in place of the RoboSub props. */
std::string scenario(const std::string& course) {
    std::string s = read("courses/robosub.scn");
    for (size_t i;
         (i = s.find("objects/robosub_landmarks.scn")) != std::string::npos;) {
        const size_t a = s.rfind('\n', i) + 1;
        s.erase(a, s.find('\n', i) + 1 - a);
    }
    if (const size_t a = s.find("<!-- RoboSub 2026"); a != std::string::npos) {
        s.replace(a, s.find("-->", a) + 3 - a,
                  "<!-- Built from " + course + " by new_course -->");
    }
    return s;
}

void build(const std::string& path, uint32_t seed) {
    const std::filesystem::path file(path);
    const std::string name = "n_" + file.stem().string();
    const std::string out =
        (std::filesystem::current_path() / "courses" / name).string();
    const Layout l = load_layout(path);
    YAML::Node cfg =
        mock::mission_file(l, YAML::LoadFile(mock::default_config()));
    cfg["moves"]["motion"] = "path";

    std::string scn =
        "<?xml version=\"1.0\"?>\n<scenario>\n" +
        box({"floor", {8, 5, l.pool_depth + 0.1, 0}, {25, 25, 0.1}, "Gray"});
    std::string marks;
    auto free = borrowed();
    for (const auto& e : l.elements) {
        const Shape s = shape(*e, l.pool_depth);
        for (const auto& b : s.solids) {
            scn += box(b);
        }
        Names names;
        for (const auto& m : s.marks) {
            if (!std::count(names.begin(), names.end(), m.cls)) {
                names.push_back(m.cls);
            }
        }
        auto& types = free[e->kind];
        const auto t = std::find_if(
            types.begin(), types.end(),
            [&](const auto& q) { return q.subtypes.size() >= names.size(); });
        if (t == types.end()) {
            throw std::runtime_error(
                e->name + ": the simulator's detector has no type left for " +
                e->kind + " with " + std::to_string(names.size()) + " classes");
        }
        for (const auto& m : s.marks) {
            const size_t k =
                std::find(names.begin(), names.end(), m.cls) - names.begin();
            const Solid& on = s.solids[m.solid];
            const Pose q = on.pose.to_local(m.pose);
            cfg["classes"][m.cls]["type"] = t->number;
            cfg["classes"][m.cls]["subtype"] =
                std::vector<int>{static_cast<int>(k) + 1};
            marks += fmt::format(
                "  <landmark object=\"{}\" type=\"{}\" subtype=\"{}\" "
                "point=\"{:.4f} {:.4f} {:.4f}\" {}/>\n",
                on.name, t->type, t->subtypes[k], q.x, q.y,
                m.pose.z - on.pose.z, m.more);
        }
        types.erase(t);
    }

    const mock::Course course(l, seed);
    const CourseMap map = mock::drawn_map(course, seed, 0.7, 3.0);
    YAML::Node premap;
    premap["reference_frame"] = "start";
    for (size_t k = 0; k < map.areas.size(); ++k) {
        const auto& [area, p] = map.areas[k];
        const Pose q = map.start.to_local(p);
        premap["objects"][area]["position"] =
            std::vector<double>{q.x, q.y, p.z};
        premap["objects"][area]["orientation"] =
            std::vector<double>{0, 0, std::sin(q.yaw / 2), std::cos(q.yaw / 2)};
        fmt::print(stderr, "  map {}: {:.1f} m off\n", area,
                   q.dist_xy(course.start.to_local(l.elements[k]->centre)));
    }

    const std::string text = scenario(file.filename().string());
    std::filesystem::create_directories(out);
    write(out + "/robosub_course.scn", scn + marks + "</scenario>");
    write(out + "/robosub.scn", text);
    write(out + "/truth.json", "{}");
    write(out + "/mission.yaml", cfg);
    write(out + "/premap.yaml", premap);
    fmt::print(
        "COURSE={} START=\"0 0 {:.1f}\" CONFIG={}/mission.yaml "
        "DRAWN={}/premap.yaml\n",
        name, deg(course.start.yaw), out, out);
}

// -------------------------------------------------------------------- judge
struct Line {
    double t;
    std::string text;
};

/** "[info] [1766480000.123] [autonomy]: text" */
std::vector<Line> read_log(const std::string& path) {
    std::vector<Line> out;
    std::istringstream in(read(path));
    for (std::string s; std::getline(in, s);) {
        for (size_t i = 0; (i = s.find('[', i)) != std::string::npos; ++i) {
            char* end = nullptr;
            const double t = std::strtod(s.c_str() + i + 1, &end);
            const size_t colon = s.find(": ", i);
            if (*end == ']' && t > 1e8 && colon != std::string::npos) {
                out.push_back({t, s.substr(colon + 2)});
                break;
            }
        }
    }
    return out;
}

/** The numbers in "...what(x, y, z)", for every place it is found. */
std::vector<Vec3> points_after(const std::string& text,
                               const std::string& what) {
    std::vector<Vec3> out;
    for (size_t i = 0; (i = text.find(what, i)) != std::string::npos;) {
        i += what.size();
        const char* p = text.c_str() + i;
        Vec3 v;
        for (int k = 0; k < 3; ++k) {
            char* end = nullptr;
            v[k] = std::strtod(p, &end);
            p = end + (*end == ',');
        }
        out.push_back(v);
    }
    return out;
}

struct Sample {
    double t;
    Vec3 pos;
    Eigen::Quaterniond q;
};

/** "path": [[t, x, y, z, qx, qy, qz, qw, ...], ...] in ev.json */
std::vector<Sample> read_path(const std::string& file) {
    const std::string s = read(file);
    size_t i = s.find("\"path\"");
    if (i == std::string::npos) {
        throw std::runtime_error(file + ": no path");
    }
    std::vector<Sample> out;
    const char* p = s.c_str() + s.find('[', i) + 1;
    while (true) {
        p += std::strspn(p, " ,\n");
        if (*p != '[') {
            return out;
        }
        std::vector<double> v;
        do {
            char* end = nullptr;
            v.push_back(std::strtod(++p, &end));
            if (end == p) {
                throw std::runtime_error(file + ": cannot read the path");
            }
            p = end + std::strspn(end, " \n");
        } while (*p == ',');
        ++p;  // ]
        out.push_back({v.at(0),
                       {v.at(1), v.at(2), v.at(3)},
                       {v.at(7), v.at(4), v.at(5), v.at(6)}});
    }
}

/** Points all over the outside of a box, at most 4 cm apart. */
std::vector<Vec3> surface(const Solid& b) {
    std::array<int, 3> n;
    for (int a = 0; a < 3; ++a) {
        n[a] = std::max(1, static_cast<int>(std::ceil(2 * b.half[a] / 0.04)));
    }
    std::vector<Vec3> out;
    const Eigen::AngleAxisd turn(b.pose.yaw, Vec3::UnitZ());
    for (int i = 0; i <= n[0]; ++i) {
        for (int j = 0; j <= n[1]; ++j) {
            for (int k = 0; k <= n[2]; ++k) {
                if (i % n[0] && j % n[1] && k % n[2]) {
                    continue;  // inside
                }
                const Vec3 p(b.half.x() * (2.0 * i / n[0] - 1),
                             b.half.y() * (2.0 * j / n[1] - 1),
                             b.half.z() * (2.0 * k / n[2] - 1));
                out.push_back(turn * p + b.pose.xyz());
            }
        }
    }
    return out;
}

void judge_shots(const Layout& l, const std::string& log) {
    const auto from = points_after(log, "fire_torpedo: fired from (");
    const auto to = points_after(log, "fire_torpedo: 2 s after the shot at (");
    for (size_t i = 0; i < std::min(from.size(), to.size()); ++i) {
        double miss = 1e9;
        const mock::Hole* hole = nullptr;
        bool behind = false;
        for (const auto& e : l.elements) {
            const auto* b = dynamic_cast<const mock::Board*>(e.get());
            if (!b) {
                continue;
            }
            const Pose a = b->pose.to_local(pose_at(from[i]));
            const Pose c = b->pose.to_local(pose_at(to[i]));
            // went through, or stopped by the board
            const double f = c.x > 0.05 && a.x < 0.05 ? a.x / (a.x - c.x) : 1.0;
            // it sinks on the way, far more in the 2 s than up to the board
            const double z = from[i].z() + 0.06 * a.x * a.x - b->pose.z;
            for (const auto& h : b->holes) {
                const double m =
                    std::hypot(a.y + f * (c.y - a.y) - h.y, z - h.z);
                if (m < miss) {
                    miss = m;
                    hole = &h;
                    behind = c.x > 0.05;
                }
            }
        }
        if (hole) {
            fmt::print(
                "  torpedo {}: {:.1f} cm from the middle of {} (radius "
                "{:.0f})\n",
                behind && miss < hole->r * 1.42 ? "THROUGH" : "missed",
                miss * 100, hole->cls, hole->r * 100);
        }
    }
    for (const Vec3& p :
         points_after(log, "drop_marker: 2 s after the shot at (")) {
        const mock::Targets::Target* near = nullptr;
        for (const auto& e : l.elements) {
            if (const auto* t = dynamic_cast<const mock::Targets*>(e.get())) {
                for (const auto& q : t->targets) {
                    if (!near || q.pose.dist_xy(pose_at(p)) <
                                     near->pose.dist_xy(pose_at(p))) {
                        near = &q;
                    }
                }
            }
        }
        if (near) {
            const Pose q = near->pose.to_local(pose_at(p));
            const bool in = std::abs(q.x) < mock::Targets::kHalfX &&
                            std::abs(q.y) < mock::Targets::kHalfY;
            fmt::print("  marker {} {}: {:.0f} cm from the middle\n",
                       in ? "in" : "MISSED", near->label,
                       std::hypot(q.x, q.y) * 100);
        }
    }
}

void judge(const std::string& path, const std::string& label) {
    const std::string out = "out/" + label;
    const Config cfg = parse_config(YAML::LoadFile(mock::default_config()));
    mock::Course course(load_layout(path), 0);
    mock::Rng rng(0);
    mock::Judge j(course, course.layout.roles.at(0), cfg.vehicle.size, rng);

    const auto steps = read_log(out + "/bt.log");
    const auto first =
        std::find_if(steps.begin(), steps.end(),
                     [](const auto& s) { return s.text.rfind("===", 0) == 0; });
    if (first == steps.end()) {
        throw std::runtime_error(out + "/bt.log: no task was started");
    }
    const double t0 = first->t;

    std::vector<std::pair<std::string, std::vector<Vec3>>> solids;
    for (const auto& e : course.layout.elements) {
        for (const auto& b : shape(*e, course.layout.pool_depth).solids) {
            solids.emplace_back(b.name, surface(b));
        }
    }
    const Eigen::Array3d half = cfg.vehicle.size.array() / 2;
    std::string contacts;
    std::map<std::string, double> last;
    int k = 0;
    for (const auto& s : read_path(out + "/ev.json")) {
        if (s.t < t0 || k++ % 3) {
            continue;
        }
        const double t = s.t - t0;
        const Mat3 back = s.q.normalized().toRotationMatrix().transpose();
        j.update(pose_at(s.pos, std::atan2(back(0, 1), back(0, 0))), t);
        for (const auto& [name, points] : solids) {
            if (std::none_of(points.begin(), points.end(), [&](const Vec3& p) {
                    return ((back * (p - s.pos)).array().abs() <= half).all();
                })) {
                continue;
            }
            const auto it = last.find(name);
            if (it == last.end() || t - it->second > 3) {
                contacts += fmt::format("{}{} at {:.0f} s",
                                        contacts.empty() ? "" : ", ", name, t);
            }
            last[name] = t;
        }
    }
    fmt::print("{}: {:.0f} s, {}\n", label, steps.back().t - t0,
               steps.back().text);
    for (const auto& p : j.points) {
        fmt::print("  {:4.0f} s  {}\n", p.t, p.what);
    }
    fmt::print("  contacts: {}\n", contacts.empty() ? "none" : contacts);
    judge_shots(course.layout, read(out + "/sim.log"));
}

}  // namespace

int main(int argc, char** argv) {
    const std::vector<std::string> a(argv + 1, argv + argc);
    try {
        if ((a.size() == 2 || a.size() == 3) && a[0] == "build") {
            build(a[1], a.size() > 2 ? std::stoul(a[2]) : 1);
        } else if (a.size() == 3 && a[0] == "judge") {
            judge(a[1], a[2]);
        } else {
            fmt::print(stderr,
                       "Run in the sim folder:\n"
                       "  new_course build <course.yaml> [map seed]   -> "
                       "courses/n_<name>/, prints the settings for run.sh\n"
                       "  new_course judge <course.yaml> <label>      -> what "
                       "the run in out/<label>/ really did\n");
            return 2;
        }
    } catch (const std::exception& e) {
        fmt::print(stderr, "{}\n", e.what());
        return 1;
    }
    return 0;
}
