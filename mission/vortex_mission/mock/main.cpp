#include <spdlog/fmt/fmt.h>
#include <algorithm>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <regex>
#include <stdexcept>
#include <thread>

#include "run.hpp"

using namespace vortex::mission::mock;  // NOLINT(build/namespaces)

namespace {

constexpr const char* kHelp =
    R"(The mission on mock courses.

  mock [options]                      one seed: its points; more: a summary
  mock compare [options] base= b=moves.aim_std_m=0.003 c=...
                                      variants on the same courses, each
                                      name=change[;change...], first the baseline
  mock faults [options]               one thing broken at a time

  --seeds 0-19         courses, e.g. 3 or 0-9,20
  --profile robosub    or random (other counts, sizes, labels and order),
                       or a course file (.yaml)
  --config FILE        mission file; written from the course if left out
  --tree FILE          run by this behaviour tree, see trees/
  --set NAME=VALUE     change the mission file (moves.motion=path) or the mock
                       (mock.miss=0.6), again for more
  --tasks gate,bins    only these
  --no-map             no drawn course map
  --map-sigma 1.0      how wrong it is [m]
  --difficulty 1.0     scale of noise, drift and false hits
  -j N                 runs at once
  -v                   log of the run (one seed)
  --plot FILE.svg      picture of the run (one seed)
  --json FILE          every result
  --write-config FILE  write a first mission file for the course and stop
)";

struct Args {
    RunOptions run;
    std::vector<uint32_t> seeds;
    int jobs{static_cast<int>(
        std::max(1u, std::thread::hardware_concurrency() / 2))};
    std::string json, write_config, mode;
    std::vector<std::string> variants;
};

std::vector<uint32_t> parse_seeds(const std::string& s) {
    std::vector<uint32_t> out;
    std::stringstream in(s);
    for (std::string part; std::getline(in, part, ',');) {
        const size_t dash = part.find('-');
        const auto a = std::stoul(part.substr(0, dash));
        const auto b =
            dash == std::string::npos ? a : std::stoul(part.substr(dash + 1));
        for (auto k = a; k <= b; ++k) {
            out.push_back(static_cast<uint32_t>(k));
        }
    }
    if (out.empty()) {
        throw std::runtime_error("--seeds " + s + ": no seeds");
    }
    return out;
}

Args parse(int argc, char** argv) {
    Args a;
    std::string seeds = "0-19";
    for (int i = 1; i < argc; ++i) {
        const std::string k = argv[i];
        const auto value = [&]() -> std::string {
            if (++i >= argc) {
                throw std::runtime_error(k + " needs a value");
            }
            return argv[i];
        };
        if (i == 1 && (k == "compare" || k == "faults")) {
            a.mode = k;
        } else if (k == "--seeds") {
            seeds = value();
        } else if (k == "--profile") {
            a.run.profile = value();
        } else if (k == "--config") {
            a.run.config = value();
        } else if (k == "--tree") {
            a.run.tree = value();
        } else if (k == "--set") {
            a.run.sets.push_back(value());
        } else if (k == "--tasks") {
            std::stringstream in(value());
            for (std::string t; std::getline(in, t, ',');) {
                a.run.tasks.push_back(t);
            }
        } else if (k == "--no-map") {
            a.run.map = false;
        } else if (k == "--map-sigma") {
            a.run.map_sigma = std::stod(value());
        } else if (k == "--difficulty") {
            a.run.difficulty = std::stod(value());
        } else if (k == "-j") {
            a.jobs = std::stoi(value());
        } else if (k == "-v") {
            a.run.verbose = true;
        } else if (k == "--plot") {
            a.run.plot = value();
        } else if (k == "--json") {
            a.json = value();
        } else if (k == "--write-config") {
            a.write_config = value();
        } else if (k == "-h" || k == "--help") {
            a.mode = "help";
        } else if (a.mode == "compare" && k[0] != '-') {
            a.variants.push_back(k);
        } else {
            throw std::runtime_error("unknown option " + k + ", see --help");
        }
    }
    const auto& p = a.run.profile;
    if (p != "robosub" && p != "random" && !p.ends_with(".yaml")) {
        throw std::runtime_error("--profile " + p +
                                 ": use robosub, random or a .yaml file");
    }
    a.seeds = parse_seeds(seeds);
    if (a.seeds.size() > 1 && (a.run.verbose || !a.run.plot.empty())) {
        throw std::runtime_error("-v and --plot are for one seed");
    }
    return a;
}

std::string quoted(const std::string& s) {
    std::string out = "\"";
    for (const char c : s) {
        if (c == '"' || c == '\\') {
            out += '\\';
        }
        out += c == '\n' ? ' ' : c;
    }
    return out + "\"";
}

std::string to_json(const RunResult& r) {
    const auto list = [](const auto& items, const auto& one) {
        std::string s = "[";
        for (const auto& i : items) {
            s += (s.size() > 1 ? ", " : "") + one(i);
        }
        return s + "]";
    };
    std::string tasks, lost, off;
    for (const auto& [name, d] : r.map_off) {
        off += fmt::format("{}{}: {:.2f}", off.empty() ? "" : ", ",
                           quoted(name), d);
    }
    for (const auto& [name, ok] : r.tasks) {
        tasks += (tasks.empty() ? "" : ", ") + quoted(name) +
                 (ok ? ": true" : ": false");
    }
    for (const auto& [kind, n] : r.lost) {
        lost +=
            fmt::format("{}{}: {}", lost.empty() ? "" : ", ", quoted(kind), n);
    }
    return fmt::format(
        "{{\"seed\": {}, \"score\": {}, \"share\": {:.4f}, \"time\": {:.1f}, "
        "\"finished\": {}, \"drift\": {:.2f}, \"map_off\": {{{}}}, \"tasks\": "
        "{{{}}}, \"lost\": "
        "{{{}}}, \"points\": {}, \"collisions\": {}, \"crash\": {}}}",
        r.seed, r.score, r.share, r.time, r.finished, r.drift, off, tasks, lost,
        list(r.points,
             [](const Point& p) {
                 return fmt::format("[{:.1f}, {}, {}]", p.t, quoted(p.what),
                                    p.points);
             }),
        list(r.collisions,
             [](const Collision& c) {
                 return fmt::format("[{:.1f}, {}, {}]", c.t, quoted(c.with),
                                    quoted(c.during));
             }),
        quoted(r.crash));
}

/** Tells runs that went wrong as programs. Returns how many. */
size_t report_crashes(const std::vector<RunResult>& rs) {
    size_t n = 0;
    for (const auto& r : rs) {
        if (!r.crash.empty()) {
            fmt::print("CRASHED seed {}: {}\n", r.seed, r.crash);
            ++n;
        }
    }
    return n;
}

void print_one(const RunResult& r) {
    for (const auto& p : r.points) {
        fmt::print("  +{:5}  {:4.0f} s  {}\n", p.points, p.t, p.what);
    }
    for (const auto& c : r.collisions) {
        fmt::print("  contact {:.0f} s  {}, during {}\n", c.t, c.with,
                   c.during);
    }
    for (const auto& [name, ok] : r.tasks) {
        if (!ok) {
            fmt::print("  FAILED  {}\n", name);
        }
    }
    fmt::print("score {}  time {:.0f} s  finished {}  drift {:.2f} m\n",
               r.score, r.time, r.finished ? "yes" : "no", r.drift);
}

/** The last two parts of "mission > gate > pass". */
std::string tail(const std::string& path) {
    size_t i = path.rfind(" > ");
    if (i != std::string::npos && i > 0) {
        i = path.rfind(" > ", i - 1);
    }
    return i == std::string::npos ? path : path.substr(i + 3);
}

std::string counts(const std::map<std::string, int>& m) {
    std::vector<std::pair<std::string, int>> v(m.begin(), m.end());
    std::stable_sort(v.begin(), v.end(), [](const auto& a, const auto& b) {
        return a.second > b.second;
    });
    std::string out;
    for (const auto& [k, n] : v) {
        out += fmt::format("{}{} {}", out.empty() ? "" : ", ", k, n);
    }
    return out.empty() ? "none" : out;
}

void summarize(const std::vector<RunResult>& rs) {
    static const std::regex number("[0-9]+");
    const auto generic = [](const std::string& s) {
        return std::regex_replace(s, number, "#");
    };
    const double n = static_cast<double>(rs.size());
    std::vector<int> scores;
    double score = 0, share = 0, least = 1, time = 0, drift = 0;
    int finished = 0;
    std::map<std::string, int> got, failed, contacts, during, lost;
    for (const auto& r : rs) {
        scores.push_back(r.score);
        score += r.score;
        share += r.share;
        least = std::min(least, r.share);
        time += r.time;
        drift += r.drift;
        finished += r.finished;
        std::set<std::string> kinds;
        for (const auto& p : r.points) {
            if (p.points || p.what.rfind("BREACH", 0) == 0) {
                kinds.insert(generic(p.what.substr(0, p.what.find(" ("))));
            }
        }
        for (const auto& k : kinds) {
            ++got[k];
        }
        for (const auto& [name, ok] : r.tasks) {
            if (!ok) {
                ++failed[name];
            }
        }
        for (const auto& c : r.collisions) {
            ++contacts[generic(c.with)];
            ++during[tail(c.during)];
        }
        for (const auto& [kind, k] : r.lost) {
            lost[kind] += k;
        }
    }
    for (auto& [kind, k] : lost) {
        k = static_cast<int>(std::lround(k / n));
    }
    std::sort(scores.begin(), scores.end());
    fmt::print(
        "runs {}  mean score {:.0f}  median {}  min {}  max {}  | share of "
        "possible: mean {:.0f}%  worst {:.0f}%\n",
        rs.size(), score / n, scores[scores.size() / 2], scores.front(),
        scores.back(), 100 * share / n, 100 * least);
    fmt::print("finished {}/{}  mean time {:.0f} s  mean drift {:.2f} m\n",
               finished, rs.size(), time / n, drift / n);
    fmt::print("runs that scored:\n");
    for (const auto& [k, c] : got) {
        fmt::print("  {:4}  {}\n", c, k);
    }
    fmt::print("points lost per run, by kind: {}\n", counts(lost));
    fmt::print("task failures: {}\n", counts(failed));
    fmt::print("contacts: {}\n", counts(contacts));
    fmt::print("contacts during: {}\n", counts(during));
    auto worst = rs;
    std::stable_sort(
        worst.begin(), worst.end(),
        [](const auto& a, const auto& b) { return a.score < b.score; });
    fmt::print("worst seeds:");
    for (size_t k = 0; k < std::min<size_t>(5, worst.size()); ++k) {
        fmt::print(" {} ({})", worst[k].seed, worst[k].score);
    }
    fmt::print("\n");
}

int compare(const Args& a) {
    if (a.variants.empty()) {
        throw std::runtime_error("compare: no variants, see --help");
    }
    fmt::print("{:12} {:>6} {:>6} {:>6} {:>5} {:>8} {:>18}\n", "variant",
               "mean", "min", "share", "time", "contacts", "diff to first");
    std::vector<double> base;
    size_t crashes = 0;
    for (const auto& v : a.variants) {
        const size_t eq = v.find('=');
        if (eq == std::string::npos) {
            throw std::runtime_error("compare: " + v +
                                     ": use name=change[;change...]");
        }
        RunOptions o = a.run;
        std::stringstream in(v.substr(eq + 1));
        for (std::string s; std::getline(in, s, ';');) {
            o.sets.push_back(s);
        }
        const auto rs = run_all(a.seeds, o, a.jobs);
        crashes += report_crashes(rs);
        const double n = static_cast<double>(rs.size());
        std::vector<double> scores;
        double sum = 0, time = 0, share = 0;
        size_t contacts = 0;
        for (const auto& r : rs) {
            scores.push_back(r.score);
            sum += r.score;
            time += r.time;
            share += r.share;
            contacts += r.collisions.size();
        }
        std::string diff;
        if (base.empty()) {
            base = scores;
        } else if (rs.size() > 1) {
            // paired: the same courses, so under about 2 of the +- is noise
            double mean = 0, var = 0;
            for (size_t i = 0; i < scores.size(); ++i) {
                mean += (scores[i] - base[i]) / n;
            }
            for (size_t i = 0; i < scores.size(); ++i) {
                const double d = scores[i] - base[i] - mean;
                var += d * d / (n - 1);
            }
            diff = fmt::format("{:+.0f} +- {:.0f}", mean, std::sqrt(var / n));
        }
        fmt::print("{:12} {:6.0f} {:6.0f} {:5.0f}% {:5.0f} {:8} {:>18}\n",
                   v.substr(0, eq), sum / n,
                   *std::min_element(scores.begin(), scores.end()),
                   100 * share / n, time / n, contacts, diff);
    }
    return crashes ? 1 : 0;
}

/** One thing broken at a time: how much of the score is left, does the mission
 * still finish and get home? The same courses for every fault. */
int faults(const Args& a) {
    const std::vector<std::pair<std::string, std::string>> all{
        {"nothing", ""},
        {"map 3 m off", "mock.map_sigma=3"},
        {"no map", "mock.no_map=true"},
        {"60 % of hits lost", "mock.miss=0.6"},
        {"blind 20 s a minute", "mock.blackout_s=20"},
        {"red pole unseen", "mock.unseen=[pole_red]"},
        {"white pole unseen", "mock.unseen=[pole_white]"},
        {"gate half unseen", "mock.unseen=[gate_search_rescue]"},
        {"board unseen", "mock.unseen=[torpedo_board]"},
        {"tools fail half", "mock.tool_fail=0.5"},
        {"drift x5", "mock.drift=5"}};
    fmt::print("{:22} {:>6} {:>6} {:>8} {:>5} {:>8} {:>5}  {}\n", "fault",
               "points", "worst", "finished", "home", "contacts", "time",
               "failed tasks");
    size_t crashes = 0;
    for (const auto& [name, change] : all) {
        RunOptions o = a.run;
        if (!change.empty()) {
            o.sets.push_back(change);
        }
        const auto rs = run_all(a.seeds, o, a.jobs);
        crashes += report_crashes(rs);
        const double n = static_cast<double>(rs.size());
        double share = 0, least = 1, time = 0;
        size_t contacts = 0;
        int finished = 0, home = 0;
        std::map<std::string, int> failed;
        for (const auto& r : rs) {
            share += r.share;
            least = std::min(least, r.share);
            time += r.time;
            finished += r.finished;
            contacts += r.collisions.size();
            for (const auto& [task, ok] : r.tasks) {
                if (!ok) {
                    ++failed[task];
                } else if (task == "home") {
                    ++home;
                }
            }
        }
        fmt::print("{:22} {:5.0f}% {:5.0f}% {:8} {:5} {:8} {:5.0f}  {}\n", name,
                   100 * share / n, 100 * least, finished, home, contacts,
                   time / n, counts(failed));
    }
    return crashes ? 1 : 0;
}

void write_config(const Args& a) {
    if (std::filesystem::exists(a.write_config)) {
        throw std::runtime_error(a.write_config +
                                 " exists already, not written over");
    }
    const Course c(a.run.profile, a.seeds[0]);
    std::ofstream f(a.write_config);
    f << "# Written from the course by the mock: change it as you like. Every "
         "class still needs the\n# type and subtype the detector sends, see "
         "config/robosub.yaml.\n"
      << mission_file(c.layout, YAML::LoadFile(default_config())) << "\n";
    if (!f) {
        throw std::runtime_error("cannot write " + a.write_config);
    }
    fmt::print("wrote {}\n", a.write_config);
}

int run_main(int argc, char** argv) {
    const Args a = parse(argc, argv);
    if (a.mode == "help") {
        fmt::print("{}", kHelp);
        return 0;
    }
    if (!a.write_config.empty()) {
        write_config(a);
        return 0;
    }
    if (a.mode == "compare") {
        return compare(a);
    }
    if (a.mode == "faults") {
        return faults(a);
    }
    const auto rs = run_all(a.seeds, a.run, a.jobs);
    if (rs.size() == 1 && rs[0].crash.empty()) {
        print_one(rs[0]);
    } else if (rs.size() > 1) {
        summarize(rs);
    }
    if (!a.json.empty()) {
        std::ofstream f(a.json);
        f << "[";
        for (size_t i = 0; i < rs.size(); ++i) {
            f << (i ? ",\n" : "") << to_json(rs[i]);
        }
        f << "]\n";
    }
    return report_crashes(rs) ? 1 : 0;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        return run_main(argc, argv);
    } catch (const std::exception& e) {
        fmt::print(stderr, "{}\n", e.what());
        return 2;
    }
}
