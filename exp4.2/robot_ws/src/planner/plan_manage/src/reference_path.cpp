#include <ego_planner/planner_manager.h>
#include <ego_planner/reference_path.h>
#include <nav_msgs/msg/path.hpp>
#include <traj_utils/msg/bspline.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>

using Vec = Eigen::Vector3d;
using Steady = std::chrono::steady_clock;

namespace ego_planner {
// External route -> minimum-snap global reference -> rebound local B-spline.
// Terrain traversability belongs to the global planner. Here all XYZ paths
// share the same optimizer, live occupancy validation and output representation.
class ReferencePathAdapter::Impl {
public:
  Impl(rclcpp::Node::SharedPtr node, EGOPlannerManager &manager)
      : node_(node), manager_(manager) {
    frame_ = node_->declare_parameter<std::string>("local_frame", "camera_init");
    require_localization_ = node_->declare_parameter<bool>("fsm/require_localization", false);
    horizon_ = node_->declare_parameter<double>("ground/planning_horizon", 1.5);
    waypoint_spacing_ = node_->declare_parameter<double>("reference/waypoint_spacing", 0.6);
    if (horizon_ < .3 || waypoint_spacing_ < .05)
      throw std::invalid_argument("Reference horizon must be >= 0.3 m and waypoint spacing >= 0.05 m");
    const auto topic = node_->declare_parameter<std::string>(
        "fsm/reference_path_topic", "/planned_path");
    trajectory_pub_ = node_->create_publisher<nav_msgs::msg::Path>("/navigation/local_trajectory", 10);
    reference_pub_ = node_->create_publisher<nav_msgs::msg::Path>(
        "/navigation/smooth_reference", rclcpp::QoS(1).transient_local());
    spline_pub_ = node_->create_publisher<traj_utils::msg::Bspline>("planning/bspline", 10);
    valid_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/navigation/planner_ready", 10);
    trajectory_valid_pub_ = node_->create_publisher<std_msgs::msg::Bool>("planning/trajectory_valid", 10);
    rejection_pub_ = node_->create_publisher<std_msgs::msg::String>("/navigation/planner_rejection", 10);
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "odom_world", rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          Vec p(m->pose.pose.position.x, m->pose.pose.position.y, m->pose.pose.position.z);
          if (m->header.frame_id != frame_ || !p.allFinite()) return;
          const double stamp = rclcpp::Time(m->header.stamp).seconds();
          if (std::abs(node_->now().seconds() - stamp) > .7) return;
          const double dt = stamp - last_stamp_;
          if (have_odom_ && dt < -.01) { clearRoute(); stop("odometry time reset"); }
          if (have_odom_ && dt > .001 && dt < .5)
            velocity_ = .5 * velocity_ + .5 * (p - position_) / dt;
          else velocity_.setZero();
          if (velocity_.norm() > manager_.pp_.max_vel_)
            velocity_ *= manager_.pp_.max_vel_ / velocity_.norm();
          position_ = p; last_stamp_ = stamp; have_odom_ = true; odom_wall_ = Steady::now();
        });
    ready_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "/localization_ready", 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          ready_ = m->data; ready_wall_ = Steady::now();
        });
    cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
        "grid_map/cloud", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
          if (m->header.frame_id == frame_ && m->width * m->height > 0 &&
              std::abs((node_->now() - rclcpp::Time(m->header.stamp)).seconds()) < 1.)
            cloud_wall_ = Steady::now();
        });
    route_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
        topic, rclcpp::QoS(1).transient_local(),
        [this](nav_msgs::msg::Path::ConstSharedPtr m) {
          if (m->header.frame_id != frame_) {
            clearRoute(); stop("wrong global path frame"); return;
          }
          std::vector<Vec> route;
          for (const auto &v : m->poses) {
            Vec p(v.pose.position.x, v.pose.position.y, v.pose.position.z);
            if (!p.allFinite()) { clearRoute(); stop("non-finite global path"); return; }
            if (route.empty() || (p - route.back()).norm() > .001) route.push_back(p);
          }
          if (route.size() < 2) { clearRoute(); stop("empty / degenerate global path"); return; }
          // Periodic coordinator republishes must not restart the reference.
          bool same = route.size() == route_.size();
          for (size_t i = 0; same && i < route.size(); ++i)
            same = (route[i] - route_[i]).norm() < 1.e-5;
          if (same) return;
          route_ = std::move(route);
          reference_.clear();
          buildReference();
          // A map->odom correction is a reference refresh, not a cancellation.
          // Replace the local curve immediately, with the same freshness and
          // collision checks as the timer. Real failures still publish a stop.
          if (reference_.size() >= 2) plan();
        });
    timer_ = node_->create_wall_timer(std::chrono::milliseconds(200), [this] { plan(); });
  }

private:
  double age(Steady::time_point t) const {
    return std::chrono::duration<double>(Steady::now() - t).count();
  }
  nav_msgs::msg::Path pathMessage(const std::vector<Vec> &points) const {
    nav_msgs::msg::Path out; out.header.frame_id = frame_; out.header.stamp = node_->now();
    for (const auto &v : points) {
      geometry_msgs::msg::PoseStamped p; p.header = out.header; p.pose.orientation.w = 1.;
      p.pose.position.x = v.x(); p.pose.position.y = v.y(); p.pose.position.z = v.z();
      out.poses.push_back(p);
    }
    return out;
  }
  void clearRoute() {
    route_.clear(); reference_.clear();
    reference_pub_->publish(pathMessage({}));
  }
  void validity(bool valid, const std::string &reason) {
    std_msgs::msg::Bool b; b.data = valid;
    valid_pub_->publish(b); trajectory_valid_pub_->publish(b);
    std_msgs::msg::String s; s.data = reason; rejection_pub_->publish(s);
  }
  void stop(const std::string &reason) {
    trajectory_pub_->publish(pathMessage({})); validity(false, reason);
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 3000,
                        "Continuous EGO trajectory unavailable: %s", reason.c_str());
  }
  void buildReference() {
    // Upstream pathCallback principle: sparse XYZ waypoints -> minimum snap.
    // Always retain the endpoint and avoid a duplicate start / zero time segment.
    std::vector<Vec> waypoints;
    Vec last = route_.front();
    for (size_t i = 1; i + 1 < route_.size(); ++i) {
      if ((route_[i] - last).norm() >= waypoint_spacing_ &&
          (route_[i] - route_.back()).norm() >= waypoint_spacing_ * .5) {
        waypoints.push_back(route_[i]); last = route_[i];
      }
    }
    waypoints.push_back(route_.back());
    if (!manager_.planGlobalTrajWaypoints(route_.front(), Vec::Zero(), Vec::Zero(),
                                          waypoints, Vec::Zero(), Vec::Zero())) {
      stop("global reference generation failed"); return;
    }
    auto &global = manager_.global_data_;
    const double duration = global.global_duration_;
    if (!std::isfinite(duration) || duration <= 0. || duration > 10000.) {
      stop("invalid global reference duration"); return;
    }
    const int count = std::max(2, static_cast<int>(std::ceil(duration / .05)));
    for (int i = 0; i <= count; ++i) {
      const Vec p = global.global_traj_.evaluate(duration * i / count);
      if (!p.allFinite()) { reference_.clear(); stop("non-finite continuous reference"); return; }
      if (reference_.empty() || (p - reference_.back()).norm() > .001) reference_.push_back(p);
    }
    reference_pub_->publish(pathMessage(reference_));
  }
  bool obstacleFree(const Vec &p) const {
    return p.allFinite() && manager_.grid_map_->isInMap(p) &&
           !manager_.grid_map_->getInflateOccupancy(p);
  }
  void publishSpline(const UniformBspline &spline, const rclcpp::Time &start, int id) {
    auto curve = spline;
    const double duration = curve.getTimeSum();
    // Bound sample spacing with the derivative control polygon, not nominal speed.
    auto derivative = curve.getDerivative();
    const double speed = derivative.getControlPoint().colwise().norm().maxCoeff();
    if (!std::isfinite(duration) || !std::isfinite(speed) || duration <= 0.) {
      rejection_ = "invalid spline"; return;
    }
    const int count = std::max(2, static_cast<int>(std::ceil(duration * std::max(.4, speed) / .02)));
    std::vector<Vec> points;
    for (int i = 0; i <= count; ++i) {
      const Vec p = curve.evaluateDeBoorT(duration * i / count);
      if (!obstacleFree(p)) { rejection_ = "live obstacle / local map boundary"; return; }
      points.push_back(p);
    }
    traj_utils::msg::Bspline msg; msg.order = 3; msg.start_time = start; msg.traj_id = id;
    const auto control = curve.getControlPoint();
    for (int i = 0; i < control.cols(); ++i) {
      geometry_msgs::msg::Point p; p.x = control(0,i); p.y = control(1,i); p.z = control(2,i);
      msg.pos_pts.push_back(p);
    }
    const auto knots = curve.getKnot();
    for (int i = 0; i < knots.size(); ++i) msg.knots.push_back(knots[i]);
    spline_pub_->publish(msg); trajectory_pub_->publish(pathMessage(points)); validity(true, "");
    rejection_.clear();
  }
  void plan() {
    const double now = node_->now().seconds();
    if (have_clock_ && now < last_clock_ - .01) { clearRoute(); stop("simulation time reset"); }
    if (!have_clock_ || now > last_clock_ + 1.e-6) clock_wall_ = Steady::now();
    have_clock_ = true; last_clock_ = now;
    if (age(clock_wall_) > .7 || !have_odom_ || age(odom_wall_) > .7 ||
        age(cloud_wall_) > 1. || (require_localization_ && (!ready_ || age(ready_wall_) > 1.))) {
      stop("missing / stale localization, odometry, point cloud or clock"); return;
    }
    if (reference_.size() < 2) { stop("global reference unavailable"); return; }
    size_t nearest = 1; Vec projected = reference_.front(); double best = 1.e30;
    for (size_t i = 1; i < reference_.size(); ++i) {
      const Vec d = reference_[i] - reference_[i-1];
      const double u = std::clamp(d.dot(position_ - reference_[i-1]) / std::max(1.e-12, d.squaredNorm()), 0., 1.);
      const Vec q = reference_[i-1] + u * d;
      if ((q-position_).squaredNorm() < best) { best=(q-position_).squaredNorm(); projected=q; nearest=i; }
    }
    if (best > 1.) { stop("too far from continuous global reference"); return; }
    if ((position_ - route_.back()).norm() < .03) {
      Eigen::MatrixXd points(3, 6);
      for (int i=0; i<6; ++i) points.col(i)=route_.back();
      rejection_ = "goal hold blocked";
      publishSpline(UniformBspline(points, 3, .2), node_->now(), ++manager_.local_data_.traj_id_);
      if (!rejection_.empty()) stop(rejection_);
      return;
    }
    rejection_ = "EGO optimization failed";
    for (double horizon : {horizon_, horizon_ * .65, horizon_ * .4}) {
      std::vector<Vec> local{position_};
      double length = 0.; Vec last = projected;
      for (size_t i = nearest; i < reference_.size(); ++i) {
        const Vec d = reference_[i] - last; const double distance = d.norm();
        if (length + distance >= horizon) {
          local.push_back(last + (horizon-length)/std::max(1.e-9,distance)*d); break;
        }
        if ((reference_[i]-local.back()).norm() > .01) local.push_back(reference_[i]);
        length += distance; last = reference_[i];
      }
      if (local.size() < 2 || (local.back()-position_).norm() < .02) continue;
      Vec target_velocity = (local.back()-local[local.size()-2]).normalized() *
                            std::min(.25, manager_.pp_.max_vel_);
      if ((local.back()-route_.back()).norm() < .05) target_velocity.setZero();
      manager_.setGroundReference(local);
      if (!manager_.reboundReplan(position_, velocity_, Vec::Zero(), local.back(),
                                  target_velocity, true, false)) continue;
      auto &data = manager_.local_data_;
      publishSpline(data.position_traj_, data.start_time_, data.traj_id_);
      if (rejection_.empty()) return;
    }
    stop(rejection_);
  }

  rclcpp::Node::SharedPtr node_;
  EGOPlannerManager &manager_;
  std::string frame_, rejection_;
  double horizon_, waypoint_spacing_, last_stamp_{0.}, last_clock_{0.};
  bool require_localization_{false}, have_odom_{false}, ready_{false}, have_clock_{false};
  Vec position_{Vec::Zero()}, velocity_{Vec::Zero()};
  std::vector<Vec> route_, reference_;
  Steady::time_point odom_wall_{}, cloud_wall_{}, ready_wall_{}, clock_wall_{};
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_, reference_pub_;
  rclcpp::Publisher<traj_utils::msg::Bspline>::SharedPtr spline_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr valid_pub_, trajectory_valid_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr rejection_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr route_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
ReferencePathAdapter::ReferencePathAdapter(rclcpp::Node::SharedPtr node,EGOPlannerManager &manager)
  :impl_(std::make_unique<Impl>(node,manager)) {}
ReferencePathAdapter::~ReferencePathAdapter()=default;
} // namespace ego_planner
