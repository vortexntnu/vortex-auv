#ifndef MISSION__VORTEX_MISSION__MOCK__ELEMENTS_HPP_
#define MISSION__VORTEX_MISSION__MOCK__ELEMENTS_HPP_

#include <yaml-cpp/yaml.h>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "rng.hpp"
#include "vortex_mission/geometry.hpp"

/** Generic props a course is built from. Every element places its props, says
 * what the cameras can detect, which bodies the vehicle can hit, and scores
 * itself. The RoboSub 2026 course is one list of them; random courses mix the
 * same elements in other counts, sizes, labels and orders, so the mission is
 * tested on layouts it was never tuned on. Points follow the RoboSub 2026 table
 * for every course. */
namespace vortex::mission::mock {

inline constexpr double kHullHalfHeight = 0.25;

enum class Camera { front, down, acoustic };

/** Something a detector can see. */
struct Obj {
    std::string cls;  // what a perfect detector would say
    Pose pose;
    Camera cam;
    double max_range;
    bool yaw{false};     // orientation is measured
    double read_m{0.0};  // label only readable closer than this
    std::string cls_far{};
    bool flat{false};  // a board or a sign, nothing to see edge on
};

using ObjPtr = std::shared_ptr<Obj>;

struct Post {
    double x, y, r, top, bottom;
    std::string name;
};

struct Box {
    Pose pose;
    Vec3 half;
    std::string name;
};

class Judge;

class Element {
   public:
    Element(std::string kind, std::string name)
        : kind(std::move(kind)), name(std::move(name)) {}
    virtual ~Element() = default;

    // scoring
    virtual void tick(double /*t*/) {}
    virtual void update(Judge&, const Pose& /*from*/, const Pose& /*to*/) {}
    /** nullopt: not mine. */
    virtual std::optional<bool> actuate(Judge&,
                                        const std::string& /*tool*/,
                                        const Pose& /*tool_at*/,
                                        const Pose& /*vehicle*/,
                                        const Vec3& /*velocity*/) {
        return std::nullopt;
    }
    virtual bool inside(const Pose&) const { return false; }
    virtual void on_surface(Judge&, const Pose&) {}
    virtual int max_points() const = 0;

    // the mission file a team would write for it
    virtual YAML::Node classes() const = 0;
    virtual YAML::Node prop() const = 0;
    virtual YAML::Node task() const = 0;

    void add_pinger(const std::string& cls, double floor);

    std::string kind, name, pinger;
    double radius{2.0};  // other elements keep this far (plus theirs)
    Pose centre;
    std::vector<ObjPtr> objs;
    std::vector<Post> posts;
    std::vector<Box> boxes;
};

struct OpeningOptions {
    std::string class_format{"{name}_{label}"};
    bool start{false};
    std::string coin_flip{"none"};
    bool style{false};
};

/** A frame with openings side by side (a gate), posts between and beside them.
 * Each has a label: a role or "any". */
class Opening : public Element {
   public:
    struct Gap {
        double centre, half;
        std::string label;
    };
    Opening(const std::string& name,
            const Pose& pose,
            std::vector<double> widths,
            const std::vector<std::string>& labels,
            double top,
            const OpeningOptions& options);

    void update(Judge& j, const Pose& a, const Pose& b) override;
    int max_points() const override;
    YAML::Node classes() const override;
    YAML::Node prop() const override;
    YAML::Node task() const override;

    static constexpr double kHeight = 1.5;
    Pose pose;
    std::vector<double> widths;
    double total;
    double top;
    std::vector<Gap> gaps;
    bool passed{false}, home{false};
    double side{0.0};  // where it was passed, from the middle

   private:
    void add_post(double lateral);
    bool has_roles() const;

    OpeningOptions opt_;
    double turned_{0.0};
    std::optional<double> last_yaw_;
};

/** Rows of posts (slalom): each a centre post and a side post left and right.
 * rule: which side of the centre post to pass, "divider" is the side the
 * divider of the first opening was on. */
class Rows : public Element {
   public:
    struct Row {
        Pose centre;
        double top;
    };
    Rows(const std::string& name,
         const Pose& start,
         int n,
         double gap,
         std::pair<double, double> spacing,
         double turn_deg,
         double pool_depth,
         const std::string& rule,
         Rng& rng,
         const std::string& centre_class = "",
         const std::string& side_class = "");

    void update(Judge& j, const Pose& a, const Pose& b) override;
    int max_points() const override;
    YAML::Node classes() const override;
    YAML::Node prop() const override;
    YAML::Node task() const override;

    /** The posts hang in moving water: each swings around its place, in its own
     * direction and rhythm. */
    void swing(double t, double amplitude, double period, Rng& rng);

    static constexpr double kPostRadius = 0.0254, kPostLength = 0.9;
    std::vector<Row> rows;
    std::set<size_t> done;

   private:
    struct Rest {
        Pose pose;
        double way, phase, period;
    };
    std::string rule_, centre_class_, side_class_;
    double gap_, mean_depth_{0.0};
    std::vector<Rest> rest_;
};

/** Containers on the floor, seen from above (bins). Labels are only readable
 * from close up. */
class Targets : public Element {
   public:
    struct Target {
        Pose pose;
        std::string label;
    };
    Targets(const std::string& name,
            const Pose& pose,
            const std::vector<std::string>& labels,
            const std::vector<Vec3>& offsets,
            double floor,
            const std::string& class_format = "{name}_{label}",
            const std::string& unknown = "");

    std::optional<bool> actuate(Judge& j,
                                const std::string& tool,
                                const Pose& tool_at,
                                const Pose& vehicle,
                                const Vec3& velocity) override;
    int max_points() const override;
    YAML::Node classes() const override;
    YAML::Node prop() const override;
    YAML::Node task() const override;

    static constexpr double kHalfX = 0.17, kHalfY = 0.24;
    std::vector<Target> targets;
    std::string unknown;

   private:
    std::set<std::string> labels_;
    std::string format_;
    bool right_one_{false};
};

struct Hole {
    double y, z, r;  // to the right of the middle, below it, radius
    std::string cls{};
};

/** A flat board with openings to fire through, largest first. */
class Board : public Element {
   public:
    Board(const std::string& name,
          const Pose& pose,
          std::vector<Hole> holes,
          const std::string& board_class = "");

    std::optional<bool> actuate(Judge& j,
                                const std::string& tool,
                                const Pose& tool_at,
                                const Pose& vehicle,
                                const Vec3& velocity) override;
    int max_points() const override;
    YAML::Node classes() const override;
    YAML::Node prop() const override;
    YAML::Node task() const override;

    Pose pose;
    std::string board_class;
    std::vector<Hole> holes;

   private:
    std::vector<int> shots_;  // the hole each went through, -1 for none
};

/** A floating ring to surface inside (octagon), with images around it to face.
 * Surfacing outside any zone ends the run. */
class Zone : public Element {
   public:
    struct Image {
        std::string cls;
        Pose pose;
        std::string label;
    };
    Zone(const std::string& name,
         const Pose& centre,
         double r,
         const std::vector<std::string>& images,
         double floor,
         Rng& rng,
         const std::vector<std::string>& roles,
         const std::vector<std::string>& items = {},
         const std::string& zone_class = "",
         const std::string& image_format = "{name}_img_{label}");

    void tick(double t) override;
    bool inside(const Pose& p) const override;
    void on_surface(Judge& j, const Pose& p) override;
    int max_points() const override;
    YAML::Node classes() const override;
    YAML::Node prop() const override;
    YAML::Node task() const override;

    /** The ring stands still. */
    void hold_still() { sway_ = 0.0; }

    Pose ring;  // where it is now
    double r;
    std::string zone_class;
    std::vector<Image> images;
    bool surfaced{false};

   private:
    std::vector<std::string> roles_;
    std::string format_;
    size_t items_;
    Pose anchor_;  // it floats on a tether, and drifts slowly around this
    double sway_, phase_, period_;
};

/** What a course is made of. */
struct Layout {
    std::vector<std::shared_ptr<Element>> elements;  // an Opening first
    double pool_depth;
    std::string coin_flip{"none"};
    std::vector<std::string> roles;

    Opening& gate() const { return static_cast<Opening&>(*elements.front()); }
};

/** The RoboSub 2026 course: gate, slalom, bins, torpedo board, octagon. */
Layout robosub(uint32_t seed);

/** A course the mission was never tuned on: an entry opening, then 3-6 elements
 * of random kinds, sizes, labels and order. */
Layout random_course(uint32_t seed);

/** A course drawn by hand, see config/example_course.yaml. */
Layout course_file(const std::string& path, uint32_t seed);

/** The mission file a team would write for this course: classes, the shape of
 * each prop and one task for each, then home. The rest is taken from base. */
YAML::Node mission_file(const Layout& layout, const YAML::Node& base);

}  // namespace vortex::mission::mock

#endif  // MISSION__VORTEX_MISSION__MOCK__ELEMENTS_HPP_
