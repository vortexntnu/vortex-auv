#include "ros_robot.hpp"

#include <spdlog/spdlog.h>
#include <algorithm>
#include <chrono>
#include <memory>
#include <thread>

namespace vortex::mission {

using std::chrono::seconds, std::chrono::milliseconds;

namespace {

/** Tool in the mission file -> the service that uses it. */
const std::map<std::string, std::string> kTools{{"torpedo", "fire_torpedo"},
                                                {"dropper", "drop_marker"}};

double yaw_of(double w, double x, double y, double z) {
    return std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
}

Pose to_pose(const geometry_msgs::msg::Pose& p) {
    const auto& q = p.orientation;
    return {p.position.x, p.position.y, p.position.z,
            yaw_of(q.w, q.x, q.y, q.z)};
}

}  // namespace

RosRobot::RosRobot(rclcpp::Node::SharedPtr node, const Config& cfg)
    : node_(std::move(node)), smooth_(cfg.moves.smooth_path) {
    for (const auto& c : cfg.classes) {
        for (const int s : c.subtype) {
            classes_[{c.type, s}] = c.name;
        }
    }
    marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
        "mission/markers", 10);
    nav_ = rclcpp_action::create_client<Action>(node_, "waypoint_manager");
    for (const auto& [tool, service] : kTools) {
        tools_[tool] = node_->create_client<Trigger>(service);
    }
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "odom", rclcpp::SensorDataQoS(),
        [this](const nav_msgs::msg::Odometry& m) { on_odom(m); });
    landmarks_sub_ =
        node_->create_subscription<vortex_msgs::msg::LandmarkArray>(
            "landmarks", 10, [this](const vortex_msgs::msg::LandmarkArray& m) {
                on_landmarks(m);
            });
    reference_sub_ = node_->create_subscription<Reference>(
        "guidance/dp_quat", rclcpp::SensorDataQoS(),
        [this](const Reference& m) {
            const std::scoped_lock lock(mutex_);
            reference_ = {now(),
                          Pose{m.x, m.y, m.z, yaw_of(m.qw, m.qx, m.qy, m.qz)}};
        });
    if (smooth_) {
        reference_pub_ = node_->create_publisher<Reference>(
            "guidance/dp_quat", rclcpp::SensorDataQoS());
        t_path_ = now();
        timer_ = node_->create_wall_timer(milliseconds(20),
                                          [this] { step_reference(); });
    }
}

bool RosRobot::ready() const {
    const std::scoped_lock lock(mutex_);
    return odom_ && nav_->action_server_is_ready();
}

bool RosRobot::has_odometry() const {
    const std::scoped_lock lock(mutex_);
    return odom_.has_value();
}

Pose RosRobot::pose() const {
    const std::scoped_lock lock(mutex_);
    return odom_.value();
}

Mat3 RosRobot::tilt() const {
    const std::scoped_lock lock(mutex_);
    return tilt_;
}

std::optional<Pose> RosRobot::reference() const {
    const std::scoped_lock lock(mutex_);
    return reference_ && now() - reference_->first < 1.0
               ? std::optional(reference_->second)
               : std::nullopt;
}

NavState RosRobot::nav_state() const {
    const std::scoped_lock lock(mutex_);
    return state_;
}

size_t RosRobot::nav_index() const {
    const std::scoped_lock lock(mutex_);
    return smooth_ ? path_.path().index() : index_;
}

std::vector<std::pair<double, std::vector<Detection>>>
RosRobot::poll_detections() {
    const std::scoped_lock lock(mutex_);
    return std::exchange(frames_, {});
}

void RosRobot::log(const std::string& msg) {
    spdlog::info(msg);
}

void RosRobot::go_to(const std::vector<Pose>& legs,
                     double tol,
                     double yaw_tol,
                     double hold,
                     double pass_tol) {
    if (!smooth_) {
        send_waypoints(legs, tol, yaw_tol, hold, pass_tol);
        return;
    }
    const std::scoped_lock lock(mutex_);
    legs_ = legs;
    path_.start(legs, *odom_);
    path_goal_ = PathGoal{legs.back(), tol, yaw_tol, hold};
    state_ = NavState::running;
}

void RosRobot::send_waypoints(const std::vector<Pose>& legs,
                              double tol,
                              double yaw_tol,
                              double hold,
                              double pass_tol) {
    Action::Goal goal;
    for (size_t i = 0; i < legs.size(); ++i) {
        const Pose& p = legs[i];
        const bool last = i + 1 == legs.size();
        vortex_msgs::msg::Waypoint w;
        w.pose.position.x = p.x;
        w.pose.position.y = p.y;
        w.pose.position.z = p.z;
        w.pose.orientation.z = std::sin(p.yaw / 2);
        w.pose.orientation.w = std::cos(p.yaw / 2);
        // legs before the last are not stopped at; the waypoint manager cuts
        // those corners from pass_tol / 0.3 m away
        w.position_tolerance = last ? tol : pass_tol;
        w.orientation_tolerance = last ? yaw_tol : 0.35;
        w.hold_time_sec = last ? hold : 0.0;
        goal.waypoints.push_back(w);
    }
    int k = 0;
    {
        const std::scoped_lock lock(mutex_);
        legs_ = legs;
        k = ++goal_id_;
        state_ = NavState::running;
        index_ = 0;
    }
    rclcpp_action::Client<Action>::SendGoalOptions options;
    options.goal_response_callback = [this, k](const GoalHandle::SharedPtr& h) {
        on_accepted(k, h);
    };
    options.feedback_callback =
        [this, k](GoalHandle::SharedPtr,
                  const std::shared_ptr<const Action::Feedback> f) {
            const std::scoped_lock lock(mutex_);
            if (k == goal_id_) {
                index_ = std::max(0, f->current_index);
            }
        };
    options.result_callback = [this, k](const GoalHandle::WrappedResult& r) {
        const std::scoped_lock lock(mutex_);
        if (k == goal_id_) {
            state_ = r.result && r.result->success ? NavState::succeeded
                                                   : NavState::failed;
        }
    };
    nav_->async_send_goal(goal, options);
}

void RosRobot::on_accepted(int goal, const GoalHandle::SharedPtr& handle) {
    bool unwanted = false;
    {
        const std::scoped_lock lock(mutex_);
        if (goal == goal_id_) {
            handle_ = handle;
            if (!handle) {
                state_ = NavState::failed;
            }
        } else {
            // cancelled before it was accepted; after a newer goal the waypoint
            // manager has dropped it already
            unwanted = handle && state_ == NavState::idle;
        }
    }
    if (unwanted) {
        nav_->async_cancel_goal(handle);
    }
}

void RosRobot::cancel() {
    GoalHandle::SharedPtr handle;
    {
        const std::scoped_lock lock(mutex_);
        state_ = NavState::idle;
        if (smooth_) {
            path_.stop();
            path_goal_.reset();
            return;
        }
        ++goal_id_;
        handle = std::exchange(handle_, nullptr);
    }
    if (handle) {
        try {
            nav_->async_cancel_goal(handle);
        } catch (const rclcpp_action::exceptions::UnknownGoalHandleError&) {
            // it was done already
        }
    }
}

void RosRobot::step() {
    if (on_step) {
        on_step();
    }
    next_ =
        std::max(next_ + milliseconds(100), std::chrono::steady_clock::now());
    std::this_thread::sleep_until(next_);
    if (stop) {
        throw RunOver("stopped");
    }
}

bool RosRobot::actuate(const std::string& tool) {
    const auto it = tools_.find(tool);
    if (it == tools_.end() || !it->second->wait_for_service(seconds(1))) {
        return false;
    }
    auto answer =
        it->second->async_send_request(std::make_shared<Trigger::Request>());
    return answer.wait_for(seconds(3)) == std::future_status::ready &&
           answer.future.get()->success;
}

void RosRobot::on_odom(const nav_msgs::msg::Odometry& m) {
    const std::scoped_lock lock(mutex_);
    odom_ = to_pose(m.pose.pose);
    const auto& q = m.pose.pose.orientation;
    tilt_ = Eigen::AngleAxisd(-odom_->yaw, Vec3::UnitZ()) *
            Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
    frame_ = m.header.frame_id;
}

void RosRobot::step_reference() {
    const std::scoped_lock lock(mutex_);
    const double t = now(), dt = t - std::exchange(t_path_, t);
    if (!odom_ || !path_.started()) {
        return;
    }
    path_.step(std::clamp(dt, 0.0, 0.1), odom_->xyz());
    const Pose p = path_.pose();
    Reference m;
    m.header.stamp = node_->now();
    m.header.frame_id = frame_;
    m.x = p.x;
    m.y = p.y;
    m.z = p.z;
    m.qw = std::cos(p.yaw / 2);
    m.qz = std::sin(p.yaw / 2);
    m.x_dot = path_.velocity().x();
    m.y_dot = path_.velocity().y();
    m.z_dot = path_.velocity().z();
    m.yaw_dot = path_.yaw_velocity();
    reference_pub_->publish(m);

    if (!path_goal_ || state_ != NavState::running) {
        return;
    }
    auto& g = *path_goal_;
    if (path_.path().on_last_leg() && odom_->dist(g.at) < g.tol &&
        std::abs(wrap(odom_->yaw - g.at.yaw)) < g.yaw_tol) {
        g.since = g.since.value_or(t);
        if (t - *g.since >= g.hold) {
            state_ = NavState::succeeded;
        }
    } else {
        g.since.reset();
    }
}

void RosRobot::on_landmarks(const vortex_msgs::msg::LandmarkArray& m) {
    const std::scoped_lock lock(mutex_);
    if (!odom_) {
        return;
    }
    if (m.header.frame_id != frame_) {
        static double next = 0.0;
        if (now() >= next) {
            next = now() + 5.0;
            spdlog::error("detections in {}, need {}", m.header.frame_id,
                          frame_);
        }
        return;
    }
    std::vector<Detection> out;
    for (const auto& l : m.landmarks) {
        const auto it = classes_.find({l.type.value, l.subtype.value});
        if (it == classes_.end()) {
            continue;
        }
        Detection d;
        d.cls = it->second;
        const Pose at = to_pose(l.pose.pose);
        d.pos = at.xyz();
        const Vec3 way = d.pos - odom_->xyz();
        const double r = std::max(way.norm(), 1e-3);
        // the error grows with range, most along the line of sight
        const double sr = 0.05 + 0.06 * r, sl = 0.02 + 0.015 * r;
        d.cov = sl * sl * Mat3::Identity() +
                (sr * sr - sl * sl) / (r * r) * way * way.transpose();
        if (l.pose.covariance[35] < 10.0) {
            d.yaw = at.yaw;
        }
        out.push_back(d);
    }
    frames_.emplace_back(rclcpp::Time(m.header.stamp).seconds(),
                         std::move(out));
}

// ------------------------------------------------------------------- markers
namespace {

using visualization_msgs::msg::Marker;

struct Look {
    std::string prefix;
    int shape;
    Vec3 size, colour;
};

const std::vector<Look> kLooks{
    {"pole_red", Marker::CYLINDER, {0.08, 0.08, 0.9}, {1.0, 0.1, 0.1}},
    {"pole_white", Marker::CYLINDER, {0.08, 0.08, 0.9}, {1.0, 1.0, 1.0}},
    {"gate", Marker::CUBE, {0.3, 0.3, 0.3}, {1.0, 0.4, 0.4}},
    {"bin", Marker::CUBE, {0.3, 0.3, 0.1}, {0.7, 0.4, 1.0}},
    {"torpedo_board", Marker::SPHERE, {0.3, 0.3, 0.3}, {0.2, 0.4, 1.0}},
    {"torpedo", Marker::SPHERE, {0.13, 0.13, 0.13}, {1.0, 1.0, 0.0}},
    {"octagon", Marker::CYLINDER, {0.6, 0.6, 0.05}, {1.0, 0.6, 0.0}},
    {"", Marker::SPHERE, {0.2, 0.2, 0.2}, {0.6, 0.6, 0.6}}};

}  // namespace

void RosRobot::publish_markers(const Pilot& pilot) {
    std::vector<Pose> legs;
    std::string frame;
    {
        const std::scoped_lock lock(mutex_);
        legs = legs_;
        frame = frame_;
    }
    visualization_msgs::msg::MarkerArray out;
    const auto add = [&](const std::string& ns, int id, int shape,
                         const Vec3& size, const Vec3& colour, const Vec3& at,
                         const std::string& text = "",
                         float alpha = 0.9f) -> Marker& {
        Marker m;
        m.header.frame_id = frame;
        m.header.stamp = node_->now();
        m.ns = ns;
        m.id = id;
        m.type = shape;
        m.text = text;
        m.pose.position.x = at.x();
        m.pose.position.y = at.y();
        m.pose.position.z = at.z();
        m.scale.x = size.x();
        m.scale.y = size.y();
        m.scale.z = size.z();
        m.color.r = static_cast<float>(colour.x());
        m.color.g = static_cast<float>(colour.y());
        m.color.b = static_cast<float>(colour.z());
        m.color.a = alpha;
        // what is no longer believed disappears by itself
        m.lifetime.sec = 2;
        out.markers.push_back(m);
        return out.markers.back();
    };
    for (const auto& tr : pilot.world().tracks()) {
        const std::string& cls = tr.cls();
        const auto look = std::find_if(
            kLooks.begin(), kLooks.end(),
            [&](const auto& l) { return cls.rfind(l.prefix, 0) == 0; });
        add("object", tr.id, look->shape, look->size, look->colour, tr.pos, "",
            tr.confirmed ? 0.9f : 0.25f);
        if (tr.confirmed) {
            add("label", tr.id, Marker::TEXT_VIEW_FACING, {0, 0, 0.15},
                {1, 1, 1}, tr.pos - Vec3(0, 0, 0.6),
                cls + " " + std::to_string(tr.hits));
        }
    }
    const Pose here = pose();
    if (!legs.empty()) {
        auto& line = add("path", 0, Marker::LINE_STRIP, {0.05, 0, 0},
                         {0.1, 1.0, 0.3}, Vec3::Zero());
        const auto point = [&](const Pose& p) {
            geometry_msgs::msg::Point q;
            q.x = p.x;
            q.y = p.y;
            q.z = p.z;
            line.points.push_back(q);
        };
        point(here);
        for (size_t i = nav_index(); i < legs.size(); ++i) {
            point(legs[i]);
        }
    }
    if (const auto aim = pilot.aiming_at()) {
        add("aim", 0, Marker::SPHERE, {0.08, 0.08, 0.08}, {1, 0, 1}, *aim);
    }
    add("doing", 0, Marker::TEXT_VIEW_FACING, {0, 0, 0.25}, {0.3, 1, 1},
        here.xyz() - Vec3(0, 0, 0.9), pilot.doing());
    marker_pub_->publish(out);
}

}  // namespace vortex::mission
