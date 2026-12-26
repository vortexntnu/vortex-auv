#ifndef ROS__ROS_ROBOT_HPP_
#define ROS__ROS_ROBOT_HPP_

#include <atomic>
#include <chrono>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <vortex_msgs/action/waypoint_manager.hpp>
#include <vortex_msgs/msg/landmark_array.hpp>
#include <vortex_msgs/msg/reference_filter_quat.hpp>

#include "vortex_mission/mission.hpp"
#include "vortex_mission/path_reference.hpp"
#include "vortex_mission/robot.hpp"

namespace vortex::mission {

/** The real vehicle: odometry and detections in, waypoint manager out.
 * Detections must come in the odometry's frame. The callbacks run in another
 * thread than the mission. */
class RosRobot : public Robot {
   public:
    RosRobot(rclcpp::Node::SharedPtr node, const Config& cfg);

    /** Odometry is coming in and the waypoint manager is there. */
    bool ready() const;
    bool has_odometry() const;

    /** Ends the mission at the next step. */
    std::atomic<bool> stop{false};
    std::function<void()> on_step{};

    void step() override;
    double now() const override { return node_->now().seconds(); }
    Pose pose() const override;
    Mat3 tilt() const override;
    std::optional<Pose> reference() const override;
    void go_to(const std::vector<Pose>& legs,
               double tol,
               double yaw_tol,
               double hold,
               double pass_tol) override;
    NavState nav_state() const override;
    size_t nav_index() const override;
    void cancel() override;
    bool actuate(const std::string& tool) override;
    std::vector<std::pair<double, std::vector<Detection>>> poll_detections()
        override;
    void log(const std::string& msg) override;

    /** What the mission believes and does, for Foxglove or RViz. */
    void publish_markers(const Pilot& pilot);

   private:
    using Action = vortex_msgs::action::WaypointManager;
    using GoalHandle = rclcpp_action::ClientGoalHandle<Action>;
    using Trigger = std_srvs::srv::Trigger;
    using Reference = vortex_msgs::msg::ReferenceFilterQuat;

    void on_odom(const nav_msgs::msg::Odometry& m);
    void on_landmarks(const vortex_msgs::msg::LandmarkArray& m);
    void on_accepted(int goal, const GoalHandle::SharedPtr& handle);
    void step_reference();
    void send_waypoints(const std::vector<Pose>& legs,
                        double tol,
                        double yaw_tol,
                        double hold,
                        double pass_tol);

    /** The goal of a move along our own path. */
    struct PathGoal {
        Pose at;
        double tol, yaw_tol, hold;
        std::optional<double> since{};
    };

    rclcpp::Node::SharedPtr node_;
    std::map<std::pair<int, int>, std::string> classes_;
    const bool smooth_;  // send the controller a path, not the waypoint manager

    std::chrono::steady_clock::time_point next_{
        std::chrono::steady_clock::now()};

    mutable std::mutex mutex_;  // for all down to the empty line
    std::optional<Pose> odom_;
    Mat3 tilt_{Mat3::Identity()};
    std::string frame_;
    std::optional<std::pair<double, Pose>> reference_;
    std::vector<std::pair<double, std::vector<Detection>>> frames_;
    std::vector<Pose> legs_;
    NavState state_{NavState::idle};
    size_t index_{0};
    int goal_id_{0};  // answers for older goals are ignored
    GoalHandle::SharedPtr handle_;
    SmoothReference path_;
    std::optional<PathGoal> path_goal_;
    double t_path_{0.0};

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<vortex_msgs::msg::LandmarkArray>::SharedPtr
        landmarks_sub_;
    rclcpp::Subscription<Reference>::SharedPtr reference_sub_;
    rclcpp::Publisher<Reference>::SharedPtr reference_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
        marker_pub_;
    rclcpp_action::Client<Action>::SharedPtr nav_;
    std::map<std::string, rclcpp::Client<Trigger>::SharedPtr> tools_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace vortex::mission

#endif  // ROS__ROS_ROBOT_HPP_
