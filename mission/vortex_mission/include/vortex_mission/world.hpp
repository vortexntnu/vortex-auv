#ifndef VORTEX_MISSION__WORLD_HPP_
#define VORTEX_MISSION__WORLD_HPP_

#include <deque>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "vortex_mission/config.hpp"
#include "vortex_mission/robot.hpp"

/** From detections to props, in three steps:
 *
 * 1. Track: one Kalman filter for each thing detected, with votes on its label.
 * 2. Prop: the shape from the mission file laid onto the tracks. A few parts
 *    are enough to know where all of them are, and their errors average out.
 * 3. Where a prop that is not found may still be: the map, minus every place
 *    that was looked at without seeing it. */
namespace vortex::mission {

struct Track {
    int id;
    Vec3 pos;
    Mat3 cov;
    double closest{1e9};  // seen from this near [m]
    double t_last;
    int hits{1};
    bool confirmed{false}, plausible{false};
    std::map<std::string, double> votes;
    double yaw_cos{0.0}, yaw_sin{0.0};  // of twice the yaw: mod 180 deg
    std::deque<std::pair<double, Vec3>> recent;  // the last 20 s

    const std::string& cls() const;
    std::optional<double> yaw() const;
    double std() const;
};

struct Part {
    std::string cls;  // as read by the detector, else as in the mission file
    Vec3 pos;
    int track{0};  // 0: not seen, worked out from the others
};

struct Prop {
    std::string name;
    Pose pose;
    std::vector<Part> parts;  // in the order of the mission file
    double std{1.0};          // of the worst part seen [m]
    bool sure{false};         // the direction is measured, not guessed

    int seen() const;
    /** A point given in the prop's own frame. */
    Vec3 at(double x, double y, double z = 0.0) const;
    /** The first part with one of these labels, the first label first. */
    const Part* part(const Names& labels) const;
    /** Unit vector through it, away from this point. */
    Vec2 through(const Vec2& from) const;
};

/** Lays the shape of a prop onto things seen. hint: about which way it faces.
 * nullopt when nothing fits. */
struct Seen {
    int track;
    std::string cls, kind;
    Vec3 pos;
    double var;
    std::optional<double> yaw;
};
std::optional<Prop> fit(const PropConfig& shape,
                        const std::vector<Seen>& seen,
                        double hint);

class World {
   public:
    World(const Config& cfg, const std::optional<CourseMap>& map, Pose start);

    /** One camera frame, taken from here. Seeing nothing also says something.
     */
    void add(const std::vector<Detection>& dets, double t, const Pose& from);
    /** Looked properly from here, for detectors that say nothing when they see
     * nothing. */
    void looked(const Pose& from);
    /** Not where the map says: from now on trust it less about this prop. When
     * it is nowhere, start over: it may have been in the glare. */
    void missed(const std::string& name);

    /** Every one that is found. */
    const std::vector<Prop>& props(const std::string& name) const;
    /** The same prop from the detections since t alone. */
    std::optional<Prop> fresh(const Prop& prop, double since) const;
    /** It is not where we thought. */
    void forget(const Prop& prop);
    /** The thing seen most of these classes, the first class first. */
    const Track* best(const Names& classes) const;
    const std::vector<Track>& tracks() const { return tracks_; }
    bool has_map(const std::string& name) const { return map_.count(name) > 0; }

    /** Where things were seen, a premap for the next run. */
    CourseMap learned() const;

    /** Where it is, or most likely is. */
    Pose guess(const std::string& name) const;
    /** Where to look next, and the chance that it is somewhere not looked at
     * yet. around: only next to something found already. */
    struct View {
        Pose from;
        double left;
    };
    View next_view(const std::string& name,
                   const Pose& here,
                   const std::optional<Pose>& around = {}) const;

   private:
    struct Look {
        Pose from;
        int frames;
    };
    struct Prior {
        Vec2 at;
        double sigma;
    };

    const ClassConfig& cls(const std::string& name) const;
    void note_look(const std::string& name, const Pose& from, int frames);
    void associate(const std::vector<Detection>& dets, double t);
    void housekeeping(double t);
    void refit();
    void correct_map();
    bool visible(const PropConfig& p,
                 double z,
                 const Pose& from,
                 const Vec2& at) const;
    Prior prior(const PropConfig& p) const;
    double stray(const PropConfig& p) const;
    /** Was looked for where the map says, and is not there. */
    bool lost(const std::string& name) const {
        return missed_.count(name) > 0 && has_map(name);
    }
    bool on_course(const Vec2& at) const;
    /** facing: the chance that it is here and faces that way. */
    double density(const PropConfig& p,
                   const Prior& q,
                   const Vec2& at,
                   const std::optional<double>& facing = {}) const;
    bool plausible(const PropConfig& p, const Vec2& at) const;
    /** Those of the one we are sure of, or else nearest to near. */
    std::vector<Seen> seen_for(const PropConfig& p,
                               std::optional<Vec2> near = {}) const;
    std::vector<Prop> fit_all(const PropConfig& p,
                              std::vector<Seen> seen) const;
    /** The middle of the course as far as known, leaving one prop out. */
    Vec2 middle(const std::string& but) const;
    double hint(const PropConfig& p) const;

    const Config& cfg_;
    std::vector<Track> tracks_;
    std::map<std::string, std::vector<Prop>> props_;
    struct Best {
        int seen{0};
        std::vector<Prop> props;
    };
    std::map<std::string, Best> best_;  // seen most of, for the map
    std::map<std::string, std::vector<Look>> looks_;
    std::map<std::string, int> missed_;
    std::map<std::string, double> separation_;  // by kind
    std::map<std::string, Pose> map_;
    Pose start_, here_;
    Pose fit_;  // what puts the map where things were seen
    int next_id_{1};
    double t_{0.0};
};

}  // namespace vortex::mission

#endif  // VORTEX_MISSION__WORLD_HPP_
