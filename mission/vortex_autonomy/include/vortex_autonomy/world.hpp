#ifndef VORTEX_AUTONOMY__WORLD_HPP_
#define VORTEX_AUTONOMY__WORLD_HPP_

#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "vortex_autonomy/config.hpp"
#include "vortex_autonomy/geometry.hpp"

namespace vortex::autonomy {

struct Detection {
    std::string cls;
    Vec3 pos;  // odom
    Mat3 cov;
    std::optional<double> yaw;
};

/** One object in the world, estimated from its detections. */
struct Track {
    struct Seen {
        double t;
        Vec3 pos;
        std::string cls;
    };

    int id;
    std::string cls;
    Vec3 pos;
    Mat3 cov;
    double t_last;
    int hits{1};
    bool confirmed{false};
    std::optional<double> yaw;          // a direction, mod 180 deg
    double yaw_cos{0.0}, yaw_sin{0.0};  // running mean of twice the yaw
    bool passed{false};                 // a row already gone through
    std::vector<std::pair<std::string, double>> votes;  // class -> votes
    std::deque<Seen> recent;                            // the last 20 s

    Pose pose() const { return pose_at(pos, yaw.value_or(0.0)); }
    double std() const;
};

using TrackPtr = std::shared_ptr<Track>;

/**
 * Turns noisy detections into a few stable objects.
 *
 * Every prop is static, so each object is a Kalman filter with a constant
 * position and a little process noise (odometry drift). Detections are matched
 * to objects by Mahalanobis distance, the best total match of a frame at once.
 * An object is trusted ("confirmed") after min_hits matches; one that stops
 * getting matches before that is dropped, so single false detections never
 * reach the mission.
 *
 * The rough course map only says where to look. Once objects are found it is
 * shifted and turned onto them, so the next task is searched for in the right
 * place.
 */
class World {
   public:
    explicit World(const Config& cfg);

    /** One camera frame of detections. */
    void add(const std::vector<Detection>& dets, double t);

    /** Let these classes alone say what an object is: a look from close up
     * counts more than all the votes from far away. A detection that could not
     * read the label (vote below 1) says nothing about it. */
    void recount(Track& tr, const std::vector<std::string>& classes);

    /** It is not where we thought. If it exists it is found again. */
    void forget(const Track& tr);

    /** Confirmed objects of a class, most seen first, at most max_count. */
    std::vector<TrackPtr> get(const std::string& cls) const;
    std::vector<TrackPtr> get_any(const std::vector<std::string>& cls) const;
    TrackPtr by_id(int id) const;
    const std::vector<TrackPtr>& tracks() const { return tracks_; }

    /** The map turns about the start. */
    void set_prior(std::vector<std::pair<std::string, Pose>> areas,
                   const Pose& start);
    /** Moves the whole map onto the areas seen, given how wrong it may be. */
    void refit_prior();
    /** Nothing where the map puts this area: from now on count what was seen
     * elsewhere too. True if that gives something. */
    bool distrust_map(const std::string& area);
    bool map_wrong(const std::string& area) const {
        return map_wrong_.count(area) > 0;
    }
    /** Where an area most likely is: what we saw, else the fitted map. */
    std::optional<Pose> area_guess(const std::string& area) const;

    /** Which way a flat object faces (mod 180 deg). Measured if the detector
     * says so, else across the line through the signs beside it, else as on
     * the map, else the way we look at it. */
    double direction(const Track& tr, const Pose& robot) const;

    /** The map as it is fitted now, for pictures. */
    std::vector<std::pair<std::string, Pose>> fitted_map() const;

   private:
    const ClassConfig& cls(const std::string& name) const;
    void associate(const std::string& group,
                   const std::vector<const Detection*>& dets,
                   double t);
    void update(Track& tr, const Detection& d, double t);
    void spawn(const Detection& d, double t);
    void housekeeping(double t);
    void vote(Track& tr, const std::string& cls, double weight);
    bool in_area(const Track& tr) const;
    const Pose* prior(const std::string& area) const;
    std::optional<Pose> area_seen(const std::string& area, bool complete) const;

    const Config& cfg_;
    std::vector<TrackPtr> tracks_;
    std::map<std::string, std::string> area_of_;
    int next_id_{1};
    double t_{0.0};
    std::vector<std::pair<std::string, Pose>> prior_;
    std::set<std::string> map_wrong_;
    Vec2 prior_about_{Vec2::Zero()};
    Pose fit_;  // odom correction applied to the map
};

}  // namespace vortex::autonomy

#endif  // VORTEX_AUTONOMY__WORLD_HPP_
