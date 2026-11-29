#include "open3d_loc/pointcloud_conversions.hpp"
#include "open3d_loc/registration.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <open3d/Open3D.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace open3d_loc
{
namespace
{
Eigen::Matrix4d PoseToMatrix(const geometry_msgs::msg::Pose & pose)
{
  Eigen::Quaterniond quaternion(
    pose.orientation.w, pose.orientation.x,
    pose.orientation.y, pose.orientation.z);
  if (quaternion.norm() < 1.0e-9) {
    quaternion = Eigen::Quaterniond::Identity();
  } else {
    quaternion.normalize();
  }

  Eigen::Matrix4d matrix = Eigen::Matrix4d::Identity();
  matrix.block<3, 3>(0, 0) = quaternion.toRotationMatrix();
  matrix.block<3, 1>(0, 3) = Eigen::Vector3d(
    pose.position.x, pose.position.y, pose.position.z);
  return matrix;
}

Eigen::Matrix4d TransformToMatrix(const geometry_msgs::msg::Transform & transform)
{
  Eigen::Quaterniond quaternion(
    transform.rotation.w, transform.rotation.x,
    transform.rotation.y, transform.rotation.z);
  if (quaternion.norm() < 1.0e-9) {
    quaternion = Eigen::Quaterniond::Identity();
  } else {
    quaternion.normalize();
  }

  Eigen::Matrix4d matrix = Eigen::Matrix4d::Identity();
  matrix.block<3, 3>(0, 0) = quaternion.toRotationMatrix();
  matrix.block<3, 1>(0, 3) = Eigen::Vector3d(
    transform.translation.x, transform.translation.y,
    transform.translation.z);
  return matrix;
}

geometry_msgs::msg::Pose MatrixToPose(const Eigen::Matrix4d & matrix)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = matrix(0, 3);
  pose.position.y = matrix(1, 3);
  pose.position.z = matrix(2, 3);
  Eigen::Quaterniond quaternion(matrix.block<3, 3>(0, 0));
  quaternion.normalize();
  pose.orientation.x = quaternion.x();
  pose.orientation.y = quaternion.y();
  pose.orientation.z = quaternion.z();
  pose.orientation.w = quaternion.w();
  return pose;
}

geometry_msgs::msg::Transform MatrixToTransform(const Eigen::Matrix4d & matrix)
{
  geometry_msgs::msg::Transform transform;
  transform.translation.x = matrix(0, 3);
  transform.translation.y = matrix(1, 3);
  transform.translation.z = matrix(2, 3);
  Eigen::Quaterniond quaternion(matrix.block<3, 3>(0, 0));
  quaternion.normalize();
  transform.rotation.x = quaternion.x();
  transform.rotation.y = quaternion.y();
  transform.rotation.z = quaternion.z();
  transform.rotation.w = quaternion.w();
  return transform;
}

Eigen::Matrix4d PoseFromXyzRpyDegrees(const std::vector<double> & values)
{
  if (values.size() != 6U) {
    throw std::invalid_argument("initial_pose must contain x y z roll pitch yaw");
  }
  constexpr double degrees_to_radians = M_PI / 180.0;
  const Eigen::AngleAxisd roll(values[3] * degrees_to_radians, Eigen::Vector3d::UnitX());
  const Eigen::AngleAxisd pitch(values[4] * degrees_to_radians, Eigen::Vector3d::UnitY());
  const Eigen::AngleAxisd yaw(values[5] * degrees_to_radians, Eigen::Vector3d::UnitZ());

  Eigen::Matrix4d matrix = Eigen::Matrix4d::Identity();
  matrix.block<3, 3>(0, 0) = (yaw * pitch * roll).toRotationMatrix();
  matrix.block<3, 1>(0, 3) = Eigen::Vector3d(values[0], values[1], values[2]);
  return matrix;
}

bool IsValidTransform(const Eigen::Matrix4d & matrix)
{
  return matrix.allFinite() &&
         std::abs(matrix.block<3, 3>(0, 0).determinant()) > 1.0e-6;
}

std::shared_ptr<PointCloud> LimitPointCount(
  const std::shared_ptr<PointCloud> & cloud, std::size_t maximum)
{
  if (!cloud || maximum == 0U || cloud->points_.size() <= maximum) {
    return cloud;
  }
  const double ratio = static_cast<double>(maximum) /
    static_cast<double>(cloud->points_.size());
  return cloud->RandomDownSample(ratio);
}
}  // namespace

class GlobalLocalizationNode : public rclcpp::Node
{
public:
  GlobalLocalizationNode()
  : Node("open3d_global_localization"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_),
    tf_broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(*this))
  {
    DeclareAndLoadParameters();

    const auto latched_qos = rclcpp::QoS(1).reliable().transient_local();
    // ROS 2 topic tokens cannot begin with a digit, so the ROS 1 reference
    // topic /3dmap becomes /map_3d here.
    map_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>("/map_3d", latched_qos);
    submap_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>("/submap", latched_qos);
    aligned_scan_publisher_ =
      create_publisher<sensor_msgs::msg::PointCloud2>("/scan2map", latched_qos);
    base_pose_publisher_ = create_publisher<nav_msgs::msg::Odometry>("/baselink2map", 20);
    odom_pose_publisher_ = create_publisher<nav_msgs::msg::Odometry>("/odom2map", 20);
    localization_publisher_ =
      create_publisher<geometry_msgs::msg::PoseStamped>("/localization_3d", 20);
    confidence_publisher_ =
      create_publisher<std_msgs::msg::Float32>("/localization_3d_confidence", 20);
    delay_publisher_ =
      create_publisher<std_msgs::msg::Float32>("/localization_3d_delay_ms", 20);
    localization_status_publisher_ =
      create_publisher<std_msgs::msg::String>("localization/status", 20);

    LoadMap();

    odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::SensorDataQoS(),
      std::bind(&GlobalLocalizationNode::OdometryCallback, this, std::placeholders::_1));
    scan_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      scan_topic_, rclcpp::SensorDataQoS(),
      std::bind(&GlobalLocalizationNode::ScanCallback, this, std::placeholders::_1));
    initial_pose_subscription_ =
      create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      initial_pose_topic_, 10,
      std::bind(&GlobalLocalizationNode::InitialPoseCallback, this, std::placeholders::_1));
    if (use_imu_yaw_) {
      imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, rclcpp::SensorDataQoS(),
        std::bind(&GlobalLocalizationNode::ImuCallback, this, std::placeholders::_1));
    }

    status_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / status_publish_hz_),
      [this]() {PublishStatus();});

    worker_ = std::thread(&GlobalLocalizationNode::LocalizationLoop, this);
    RCLCPP_INFO(
      get_logger(),
      "Open3D localization ready: map=%zu points, odom=%s, scan=%s",
      map_full_->points_.size(), odom_topic_.c_str(), scan_topic_.c_str());
  }

  ~GlobalLocalizationNode() override
  {
    stop_requested_.store(true);
    wakeup_.notify_all();
    if (worker_.joinable()) {
      worker_.join();
    }
  }

private:
  void DeclareAndLoadParameters()
  {
    map_path_ = declare_parameter<std::string>("map_path", "");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "camera_init");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/Odometry");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/cloud_registered");
    initial_pose_topic_ = declare_parameter<std::string>("initial_pose_topic", "/initialpose");

    queue_size_ = static_cast<int>(std::max<std::int64_t>(
        1, declare_parameter<std::int64_t>("pcd_queue_size", 10)));
    minimum_scan_frames_ = static_cast<int>(std::max<std::int64_t>(
        1, declare_parameter<std::int64_t>(
          "minimum_scan_frames", static_cast<std::int64_t>(queue_size_))));
    minimum_scan_frames_ = std::min(minimum_scan_frames_, queue_size_);
    localization_interval_ = std::max(
      0.1, declare_parameter<double>("localization_interval", 2.5));
    voxel_size_coarse_ = declare_parameter<double>("voxel_size_coarse", 0.15);
    voxel_size_fine_ = declare_parameter<double>("voxel_size_fine", 0.10);
    initialization_fitness_threshold_ =
      declare_parameter<double>("initialization_fitness_threshold", 0.50);
    tracking_fitness_threshold_ =
      declare_parameter<double>("tracking_fitness_threshold", 0.50);
    required_initial_successes_ = static_cast<int>(std::max<std::int64_t>(
        1, declare_parameter<std::int64_t>("required_initial_successes", 2)));
    maximum_source_points_ = static_cast<std::size_t>(std::max(
        std::int64_t{100}, declare_parameter<std::int64_t>("maximum_source_points", 80000)));
    maximum_target_points_ = static_cast<std::size_t>(std::max(
        std::int64_t{100}, declare_parameter<std::int64_t>("maximum_target_points", 400000)));
    minimum_source_points_ = static_cast<std::size_t>(std::max(
        std::int64_t{20}, declare_parameter<std::int64_t>("minimum_source_points", 300)));
    minimum_target_points_ = static_cast<std::size_t>(std::max(
        std::int64_t{20}, declare_parameter<std::int64_t>("minimum_target_points", 1000)));
    icp_iterations_ = static_cast<int>(std::max<std::int64_t>(
        1, declare_parameter<std::int64_t>("icp_iterations", 30)));
    icp_method_ = static_cast<int>(std::clamp<std::int64_t>(
        declare_parameter<std::int64_t>("icp_method", 1), 0, 2));
    initialization_icp_method_ = static_cast<int>(std::clamp<std::int64_t>(
        declare_parameter<std::int64_t>("initialization_icp_method", icp_method_), 0, 2));
    tracking_icp_method_ = static_cast<int>(std::clamp<std::int64_t>(
        declare_parameter<std::int64_t>("tracking_icp_method", icp_method_), 0, 2));
    initialization_voxel_size_ = std::max(
      1.0e-3, declare_parameter<double>("initialization_voxel_size", voxel_size_fine_));
    max_initial_correction_m_ = std::max(
      0.0, declare_parameter<double>("max_initial_correction_m", 0.0));
    max_tracking_correction_m_ = std::max(
      0.0, declare_parameter<double>("max_tracking_correction_m", 0.0));
    max_hold_s_ = std::max(
      0.0, declare_parameter<double>("max_hold_s", 2.0));
    stationary_hold_enabled_ =
      declare_parameter<bool>("stationary_hold_enabled", true);
    stationary_hold_linear_m_ = std::max(
      0.0, declare_parameter<double>("stationary_hold_linear_m", 0.03));
    stationary_hold_yaw_rad_ = std::max(
      0.0, declare_parameter<double>("stationary_hold_yaw_rad", 0.03));
    status_publish_hz_ = std::max(
      0.5, declare_parameter<double>("status_publish_hz", 2.0));
    odom_timeout_s_ = std::max(
      0.0, declare_parameter<double>("odom_timeout_s", 1.0));
    recovery_enabled_ = declare_parameter<bool>("recovery_enabled", true);
    recovery_after_s_ = std::max(
      0.0, declare_parameter<double>("recovery_after_s", 2.0));
    max_recovery_correction_m_ = std::max(
      0.0, declare_parameter<double>("max_recovery_correction_m", 1.0));
    recovery_successes_required_ = static_cast<int>(std::max<std::int64_t>(
        1, declare_parameter<std::int64_t>("recovery_successes", 2)));
    submap_update_distance_ = std::max(
      0.0, declare_parameter<double>("submap_update_distance", 3.5));
    evaluation_distance_multiplier_ = std::max(
      1.0, declare_parameter<double>("evaluation_distance_multiplier", 4.0));
    tracking_correspondence_multiplier_ = std::max(
      0.5, declare_parameter<double>("tracking_correspondence_multiplier", 2.0));
    use_imu_yaw_ = declare_parameter<bool>("use_imu_yaw", false);
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/imu/data");
    imu_timeout_s_ = std::max(
      0.0, declare_parameter<double>("imu_timeout_s", 0.5));
    imu_yaw_offset_rad_ =
      declare_parameter<double>("imu_yaw_offset_rad", 0.0);
    assume_odom_child_is_base_ =
      declare_parameter<bool>("assume_odom_child_is_base", true);
    publish_debug_clouds_ = declare_parameter<bool>("publish_debug_clouds", true);
    planar_mode_ = declare_parameter<bool>("planar_mode", false);

    crop_extent_ = declare_parameter<std::vector<double>>(
      "crop_extent", {60.0, 60.0, 40.0});
    initial_icp_scales_ = declare_parameter<std::vector<double>>(
      "initial_icp_scales", {6.0, 4.0, 1.0});
    const auto initial_pose = declare_parameter<std::vector<double>>(
      "initial_pose", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});

    if (map_path_.empty()) {
      throw std::runtime_error("parameter 'map_path' must point to a PCD/PLY map");
    }
    if (voxel_size_coarse_ <= 0.0 || voxel_size_fine_ <= 0.0) {
      throw std::runtime_error("voxel sizes must be positive");
    }
    if (crop_extent_.size() != 3U ||
      std::any_of(crop_extent_.begin(), crop_extent_.end(), [](double value) {return value <= 0.0;}))
    {
      throw std::runtime_error("crop_extent must contain three positive values");
    }
    if (initial_icp_scales_.empty()) {
      throw std::runtime_error("initial_icp_scales cannot be empty");
    }

    desired_map_from_base_ = PoseFromXyzRpyDegrees(initial_pose);
    initial_pose_available_ = true;
    initial_guess_pending_ = true;
  }

  void LoadMap()
  {
    map_full_ = std::make_shared<PointCloud>();
    if (!open3d::io::ReadPointCloud(map_path_, *map_full_) || map_full_->IsEmpty()) {
      throw std::runtime_error("failed to read point-cloud map: " + map_path_);
    }
    map_full_->RemoveNonFinitePoints(true, true);
    map_fine_ = map_full_->VoxelDownSample(voxel_size_fine_);
    map_fine_->EstimateNormals(
      open3d::geometry::KDTreeSearchParamHybrid(voxel_size_fine_ * 2.0, 30));

    auto map_visualization = map_full_->VoxelDownSample(voxel_size_coarse_);
    map_visualization->PaintUniformColor({1.0, 0.15, 0.15});
    map_publisher_->publish(Open3DToPointCloud2(
        *map_visualization, map_frame_,
        static_cast<builtin_interfaces::msg::Time>(now())));
  }

  Eigen::Matrix4d LookupTransformMatrix(
    const std::string & target_frame, const std::string & source_frame)
  {
    const auto transform = tf_buffer_.lookupTransform(
      target_frame, source_frame, tf2::TimePointZero);
    return TransformToMatrix(transform.transform);
  }

  void OdometryCallback(const nav_msgs::msg::Odometry::SharedPtr message)
  {
    if (!message->header.frame_id.empty() && message->header.frame_id != odom_frame_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring odometry in frame '%s'; expected '%s'",
        message->header.frame_id.c_str(), odom_frame_.c_str());
      return;
    }

    Eigen::Matrix4d odom_from_base = PoseToMatrix(message->pose.pose);
    if (!message->child_frame_id.empty() && message->child_frame_id != base_frame_) {
      try {
        odom_from_base *= LookupTransformMatrix(message->child_frame_id, base_frame_);
      } catch (const tf2::TransformException & exception) {
        if (!assume_odom_child_is_base_) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Cannot transform odometry child '%s' to '%s': %s",
            message->child_frame_id.c_str(), base_frame_.c_str(), exception.what());
          return;
        }
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 10000,
          "Using odometry child '%s' as '%s' because their TF is unavailable",
          message->child_frame_id.c_str(), base_frame_.c_str());
      }
    }

    Eigen::Matrix4d map_from_odom;
    bool initialized;
    double fitness;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      odom_from_base_ = odom_from_base;
      have_odometry_ = true;
      last_odom_wall_ = std::chrono::steady_clock::now();
      if (initial_pose_available_ && initial_guess_pending_) {
        map_from_odom_ = desired_map_from_base_ * odom_from_base_.inverse();
        initial_guess_pending_ = false;
        initialized_ = false;
        recovering_ = false;
        consecutive_initial_successes_ = 0;
        recovery_successes_ = 0;
      }
      map_from_odom = map_from_odom_;
      initialized = initialized_;
      fitness = last_accepted_fitness_;
    }

    PublishPoses(message->header.stamp, map_from_odom, odom_from_base, initialized, fitness);
    wakeup_.notify_all();
  }

  void ScanCallback(const sensor_msgs::msg::PointCloud2::SharedPtr message)
  {
    auto cloud = std::make_shared<PointCloud>();
    std::string error;
    if (!PointCloud2ToOpen3D(*message, *cloud, &error)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Cannot convert scan to Open3D: %s", error.c_str());
      return;
    }

    const std::string source_frame = message->header.frame_id.empty() ?
      odom_frame_ : message->header.frame_id;
    if (source_frame != odom_frame_) {
      try {
        cloud->Transform(LookupTransformMatrix(odom_frame_, source_frame));
      } catch (const tf2::TransformException & exception) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Cannot transform scan '%s' to '%s': %s",
          source_frame.c_str(), odom_frame_.c_str(), exception.what());
        return;
      }
    }

    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      scan_queue_.push_back(std::move(cloud));
      while (scan_queue_.size() > static_cast<std::size_t>(queue_size_)) {
        scan_queue_.pop_front();
      }
    }
    wakeup_.notify_all();
  }

  void ImuCallback(const sensor_msgs::msg::Imu::SharedPtr message)
  {
    const auto & q = message->orientation;
    const double yaw = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    std::lock_guard<std::mutex> lock(imu_mutex_);
    imu_yaw_ = yaw;
    imu_stamp_ = message->header.stamp;
    have_imu_yaw_ = true;
  }

  void ApplyImuYaw(
    Eigen::Matrix4d & candidate,
    const Eigen::Matrix4d & odom_from_base)
  {
    if (!use_imu_yaw_) {
      return;
    }
    double imu_yaw = 0.0;
    rclcpp::Time imu_stamp;
    {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      if (!have_imu_yaw_) {
        return;
      }
      imu_yaw = imu_yaw_;
      imu_stamp = imu_stamp_;
    }
    const double age = (now() - imu_stamp).seconds();
    if (age > imu_timeout_s_ || age < -imu_timeout_s_) {
      return;
    }

    // Replace only the map->base yaw with the absolute base-IMU yaw; keep the
    // ICP roll/pitch and translation.  This removes the floor-dominated yaw
    // slip that otherwise drags XY by ~0.14 m in rectangular rooms.
    Eigen::Matrix4d map_from_base = candidate * odom_from_base;
    const Eigen::Matrix3d rotation = map_from_base.block<3, 3>(0, 0);
    const double pitch = std::asin(
      std::clamp(-rotation(2, 0), -1.0, 1.0));
    const double roll = std::atan2(rotation(2, 1), rotation(2, 2));
    const double yaw = imu_yaw + imu_yaw_offset_rad_;
    map_from_base.block<3, 3>(0, 0) =
      (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
    candidate = map_from_base * odom_from_base.inverse();
  }

  void InitialPoseCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr message)
  {
    if (!message->header.frame_id.empty() && message->header.frame_id != map_frame_) {
      RCLCPP_WARN(
        get_logger(), "Ignoring initial pose in frame '%s'; expected '%s'",
        message->header.frame_id.c_str(), map_frame_.c_str());
      return;
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      desired_map_from_base_ = PoseToMatrix(message->pose.pose);
      initial_pose_available_ = true;
      initial_guess_pending_ = true;
      initialized_ = false;
      recovering_ = false;
      localization_fitness_ = 0.0;
      last_accepted_fitness_ = 0.0;
      consecutive_initial_successes_ = 0;
      recovery_successes_ = 0;
      tracking_rejections_ = 0;
    }
    RCLCPP_INFO(get_logger(), "Received a new initial pose; restarting ICP initialization");
    wakeup_.notify_all();
  }

  void PublishPoses(
    const builtin_interfaces::msg::Time & stamp,
    const Eigen::Matrix4d & map_from_odom,
    const Eigen::Matrix4d & odom_from_base,
    bool initialized,
    double fitness)
  {
    const Eigen::Matrix4d map_from_base = map_from_odom * odom_from_base;

    nav_msgs::msg::Odometry base_pose;
    base_pose.header.frame_id = map_frame_;
    base_pose.header.stamp = stamp;
    base_pose.child_frame_id = base_frame_;
    base_pose.pose.pose = MatrixToPose(map_from_base);
    base_pose_publisher_->publish(base_pose);

    nav_msgs::msg::Odometry odom_pose;
    odom_pose.header.frame_id = map_frame_;
    odom_pose.header.stamp = stamp;
    odom_pose.child_frame_id = odom_frame_;
    odom_pose.pose.pose = MatrixToPose(map_from_odom);
    odom_pose_publisher_->publish(odom_pose);

    geometry_msgs::msg::TransformStamped transform;
    transform.header = odom_pose.header;
    transform.child_frame_id = odom_frame_;
    transform.transform = MatrixToTransform(map_from_odom);
    tf_broadcaster_->sendTransform(transform);

    std_msgs::msg::Float32 confidence;
    confidence.data = static_cast<float>(fitness);
    confidence_publisher_->publish(confidence);

    if (initialized) {
      geometry_msgs::msg::PoseStamped localization;
      localization.header = base_pose.header;
      localization.pose = base_pose.pose.pose;
      localization_publisher_->publish(localization);

      const double delay = (now() - rclcpp::Time(stamp)).seconds() * 1000.0;
      std_msgs::msg::Float32 delay_message;
      delay_message.data = static_cast<float>(delay);
      delay_publisher_->publish(delay_message);
    }
  }

  void MaybeEnterRecovery()
  {
    if (!recovery_enabled_) {
      return;
    }
    bool start_recovery = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!initialized_ || recovering_ || initial_guess_pending_) {
        return;
      }
      const rclcpp::Time last_accepted = last_accepted_icp_stamp_;
      if (last_accepted.nanoseconds() == 0) {
        return;
      }
      const double trigger_s = std::max(recovery_after_s_, max_hold_s_);
      if ((now() - last_accepted).seconds() <= trigger_s) {
        return;
      }
      recovering_ = true;
      initialized_ = false;
      consecutive_initial_successes_ = 0;
      recovery_successes_ = 0;
      start_recovery = true;
    }
    if (start_recovery) {
      RCLCPP_WARN(
        get_logger(),
        "localization held past %.1fs; starting multi-scale recovery",
        std::max(recovery_after_s_, max_hold_s_));
    }
  }

  void PublishStatus()
  {
    MaybeEnterRecovery();
    std::string status;
    double odom_age = 0.0;
    rclcpp::Time last_accepted{};
    int rejections = 0;
    bool initialized = false;
    bool recovering = false;
    bool have_odometry = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      initialized = initialized_;
      recovering = recovering_;
      have_odometry = have_odometry_;
      last_accepted = last_accepted_icp_stamp_;
      rejections = tracking_rejections_;
      if (have_odometry_) {
        odom_age = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - last_odom_wall_).count();
      }
    }
    if (!have_odometry) {
      status = "INITIALIZING";
    } else if (recovering) {
      status = "LOST";
    } else if (!initialized) {
      status = "INITIALIZING";
    } else if (last_accepted.nanoseconds() == 0) {
      status = "DEGRADED";
    } else {
      const double age = (now() - last_accepted).seconds();
      if (age > max_hold_s_ || odom_age > max_hold_s_) {
        status = "LOST";
      } else if (rejections > 0 || odom_age > odom_timeout_s_) {
        status = "DEGRADED";
      } else {
        status = "OK";
      }
    }
    if (status != last_status_) {
      if (status == "OK") {
        RCLCPP_INFO(get_logger(), "localization status: OK");
      } else {
        RCLCPP_WARN(
          get_logger(), "localization status: %s (odom_age=%.2fs)",
          status.c_str(), odom_age);
      }
      last_status_ = status;
    }
    std_msgs::msg::String message;
    message.data = status;
    localization_status_publisher_->publish(message);
  }

  bool SnapshotInputs(
    std::shared_ptr<PointCloud> & scan,
    Eigen::Matrix4d & odom_from_base,
    Eigen::Matrix4d & map_from_odom,
    bool & initialized,
    bool & recovering)
  {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!have_odometry_ || !initial_pose_available_ || initial_guess_pending_) {
        return false;
      }
      odom_from_base = odom_from_base_;
      map_from_odom = map_from_odom_;
      initialized = initialized_;
      recovering = recovering_;
    }

    std::deque<std::shared_ptr<PointCloud>> scans;
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      if (scan_queue_.size() < static_cast<std::size_t>(minimum_scan_frames_)) {
        return false;
      }
      scans = scan_queue_;
    }

    scan = std::make_shared<PointCloud>();
    for (const auto & cloud : scans) {
      *scan += *cloud;
    }
    scan->RemoveNonFinitePoints(true, true);
    return !scan->IsEmpty();
  }

  std::shared_ptr<PointCloud> CropMap(const Eigen::Matrix4d & map_from_base)
  {
    const Eigen::Vector3d center = map_from_base.block<3, 1>(0, 3);
    const Eigen::Matrix3d rotation = map_from_base.block<3, 3>(0, 0);
    const Eigen::Vector3d extent(crop_extent_[0], crop_extent_[1], crop_extent_[2]);
    open3d::geometry::OrientedBoundingBox box(center, rotation, extent);
    return map_fine_->Crop(box);
  }

  std::shared_ptr<PointCloud> CropScan(
    const std::shared_ptr<PointCloud> & scan,
    const Eigen::Matrix4d & odom_from_base)
  {
    const Eigen::Vector3d center = odom_from_base.block<3, 1>(0, 3);
    const Eigen::Matrix3d rotation = odom_from_base.block<3, 3>(0, 0);
    const Eigen::Vector3d extent(crop_extent_[0], crop_extent_[1], crop_extent_[2]);
    open3d::geometry::OrientedBoundingBox box(center, rotation, extent);
    return scan->Crop(box);
  }

  void LocalizationLoop()
  {
    auto next_registration = std::chrono::steady_clock::now();
    while (!stop_requested_.load()) {
      {
        std::unique_lock<std::mutex> lock(wakeup_mutex_);
        wakeup_.wait_for(lock, std::chrono::milliseconds(100));
      }
      if (stop_requested_.load()) {
        break;
      }
      const auto current_time = std::chrono::steady_clock::now();
      if (current_time < next_registration) {
        continue;
      }

      std::shared_ptr<PointCloud> scan;
      Eigen::Matrix4d odom_from_base;
      Eigen::Matrix4d map_from_odom;
      bool initialized = false;
      bool recovering = false;
      if (!SnapshotInputs(
          scan, odom_from_base, map_from_odom, initialized, recovering))
      {
        continue;
      }
      next_registration = current_time +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(localization_interval_));

      // Zero-velocity hold: when the platform has not moved since the last ICP
      // pass, a stationary scan can still slide by a few centimetres per
      // second against a symmetric wall/table.  Freeze the accepted map->base
      // pose and compensate the odom drift instead of re-fitting.
      if (initialized && !recovering && stationary_hold_enabled_ &&
        have_previous_odom_)
      {
        const Eigen::Matrix4d delta =
          previous_odom_from_base_.inverse() * odom_from_base;
        const double translation = delta.block<3, 1>(0, 3).norm();
        const double yaw = std::abs(std::atan2(delta(1, 0), delta(0, 0)));
        if (translation <= stationary_hold_linear_m_ &&
          yaw <= stationary_hold_yaw_rad_)
        {
          {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (initialized_ && !recovering_) {
              map_from_odom_ = held_map_from_base_ * odom_from_base.inverse();
              last_accepted_icp_stamp_ = now();
              tracking_rejections_ = 0;
            }
          }
          previous_odom_from_base_ = odom_from_base;
          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "ICP tracking: stationary hold (translation=%.3f yaw=%.3f)",
            translation, yaw);
          continue;
        }
      }
      previous_odom_from_base_ = odom_from_base;
      have_previous_odom_ = true;

      const auto start = std::chrono::steady_clock::now();
      auto source = CropScan(scan, odom_from_base)->VoxelDownSample(voxel_size_fine_);
      source = LimitPointCount(source, maximum_source_points_);

      const Eigen::Matrix4d map_from_base = map_from_odom * odom_from_base;
      std::shared_ptr<PointCloud> target;
      if (recovering) {
        // A local crop around a wrong prior can hide the geometry that would
        // correct it.  Recovery therefore searches against the full floor map.
        target = LimitPointCount(
          std::make_shared<PointCloud>(*map_fine_), maximum_target_points_);
      } else {
        const Eigen::Vector3d current_submap_center = map_from_base.block<3, 1>(0, 3);
        if (!cached_submap_ ||
          (current_submap_center - cached_submap_center_).norm() > submap_update_distance_)
        {
          auto candidate_submap = CropMap(map_from_base);
          const bool candidate_valid = candidate_submap &&
            candidate_submap->points_.size() >= minimum_target_points_;
          if (candidate_valid) {
            cached_submap_ = candidate_submap;
            cached_submap_center_ = current_submap_center;
          } else if (!cached_submap_) {
            cached_submap_ = LimitPointCount(
              std::make_shared<PointCloud>(*map_fine_), maximum_target_points_);
            cached_submap_center_ = current_submap_center;
            RCLCPP_WARN(
              get_logger(),
              "submap crop too sparse (%zu points); using the full map",
              candidate_submap ? candidate_submap->points_.size() : 0U);
          } else {
            RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 5000,
              "submap crop too sparse (%zu points); keeping the previous submap",
              candidate_submap ? candidate_submap->points_.size() : 0U);
          }
        }
        target = LimitPointCount(
          std::make_shared<PointCloud>(*cached_submap_), maximum_target_points_);
      }
      if (source->points_.size() < minimum_source_points_ ||
        target->points_.size() < minimum_target_points_)
      {
        RCLCPP_WARN(
          get_logger(), "Not enough points for registration: source=%zu target=%zu",
          source->points_.size(), target->points_.size());
        continue;
      }

      Eigen::Matrix4d candidate = map_from_odom;
      if (!initialized) {
        auto aligned_by_guess = std::make_shared<PointCloud>(*source);
        aligned_by_guess->Transform(map_from_odom);
        const Eigen::Matrix4d correction = RegistrationMultiScaleIcp(
          aligned_by_guess, target, initialization_voxel_size_,
          initialization_icp_method_, initial_icp_scales_, icp_iterations_);
        candidate = correction * map_from_odom;
      } else {
        const auto result = RegistrationIcpCorrection(
          source, target,
          voxel_size_fine_ * tracking_correspondence_multiplier_,
          map_from_odom, tracking_icp_method_, icp_iterations_);
        candidate = result.transformation_ * map_from_odom;
      }
      ApplyImuYaw(candidate, odom_from_base);

      // The bootstrap pose comes from the spawn prior plus the absolute base
      // IMU yaw.  In floor-dominated indoor maps the coarse ICP can slide that
      // otherwise-good guess by >0.2 m; keep the sensor-based guess and let
      // fine tracking refine it after initialization.
      if (!initialized && !recovering && max_initial_correction_m_ > 0.0) {
        Eigen::Matrix4d desired_map_from_base = Eigen::Matrix4d::Identity();
        bool have_initial_pose = false;
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          desired_map_from_base = desired_map_from_base_;
          have_initial_pose = initial_pose_available_;
        }
        if (have_initial_pose) {
          const Eigen::Matrix4d candidate_map_from_base =
            candidate * odom_from_base;
          const Eigen::Vector3d delta =
            candidate_map_from_base.block<3, 1>(0, 3) -
            desired_map_from_base.block<3, 1>(0, 3);
          if (std::hypot(delta.x(), delta.y()) > max_initial_correction_m_) {
            RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 5000,
              "initial ICP correction %.3f m exceeds %.3f m; keeping the "
              "sensor-based initial pose",
              std::hypot(delta.x(), delta.y()), max_initial_correction_m_);
            candidate = map_from_odom;
          }
        }
      }

      if (!IsValidTransform(candidate)) {
        RCLCPP_WARN(get_logger(), "ICP returned an invalid transformation");
        continue;
      }

      // Nav2 initial poses describe x/y/yaw only.  Full 6-DoF ICP can match a
      // wall to the floor in repetitive indoor maps and rotate the robot by
      // roughly 90 degrees.  In planar mode retain the current map-frame
      // height, remove roll/pitch from map->base, then recover map->odom.
      if (planar_mode_) {
        Eigen::Matrix4d candidate_map_from_base = candidate * odom_from_base;
        const Eigen::Matrix3d rotation = candidate_map_from_base.block<3, 3>(0, 0);
        const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
        candidate_map_from_base.block<3, 3>(0, 0) =
          Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        candidate_map_from_base(2, 3) = map_from_base(2, 3);
        candidate = candidate_map_from_base * odom_from_base.inverse();
      }
      const auto evaluation = open3d::pipelines::registration::EvaluateRegistration(
        *source, *target, voxel_size_fine_ * evaluation_distance_multiplier_, candidate);
      const double threshold = initialized ?
        tracking_fitness_threshold_ : initialization_fitness_threshold_;
      bool prior_rejected = false;
      if (initialized && max_tracking_correction_m_ > 0.0) {
        const Eigen::Matrix4d prior_map_from_base = map_from_odom * odom_from_base;
        const Eigen::Matrix4d candidate_map_from_base = candidate * odom_from_base;
        const Eigen::Vector3d delta =
          candidate_map_from_base.block<3, 1>(0, 3) -
          prior_map_from_base.block<3, 1>(0, 3);
        const double correction = std::hypot(delta.x(), delta.y());
        if (correction > max_tracking_correction_m_) {
          prior_rejected = true;
          RCLCPP_WARN(
            get_logger(),
            "tracking correction %.3f m exceeds %.3f m; rejecting ICP candidate",
            correction, max_tracking_correction_m_);
        }
      }
      if (!initialized && recovering && max_recovery_correction_m_ > 0.0) {
        const Eigen::Matrix4d prior_map_from_base = map_from_odom * odom_from_base;
        const Eigen::Matrix4d candidate_map_from_base = candidate * odom_from_base;
        const Eigen::Vector3d delta =
          candidate_map_from_base.block<3, 1>(0, 3) -
          prior_map_from_base.block<3, 1>(0, 3);
        const double correction = std::hypot(delta.x(), delta.y());
        if (correction > max_recovery_correction_m_) {
          prior_rejected = true;
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "recovery correction %.3f m exceeds %.3f m; rejecting ICP candidate",
            correction, max_recovery_correction_m_);
        }
      }
      const bool accepted = evaluation.fitness_ >= threshold && !prior_rejected;

      bool recovered = false;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        localization_fitness_ = evaluation.fitness_;
        if (recovering_) {
          if (accepted) {
            map_from_odom_ = candidate;
            held_map_from_base_ = candidate * odom_from_base;
            last_accepted_icp_stamp_ = now();
            last_accepted_fitness_ = evaluation.fitness_;
            ++recovery_successes_;
            tracking_rejections_ = 0;
            if (recovery_successes_ >= recovery_successes_required_) {
              recovering_ = false;
              initialized_ = true;
              consecutive_initial_successes_ = 0;
              recovered = true;
            }
          } else {
            ++tracking_rejections_;
          }
        } else if (!initialized_) {
          if (accepted) {
            map_from_odom_ = candidate;
            held_map_from_base_ = candidate * odom_from_base;
            ++consecutive_initial_successes_;
            last_accepted_icp_stamp_ = now();
            last_accepted_fitness_ = evaluation.fitness_;
            tracking_rejections_ = 0;
          } else {
            consecutive_initial_successes_ = 0;
            ++tracking_rejections_;
          }
          if (consecutive_initial_successes_ >= required_initial_successes_) {
            initialized_ = true;
          }
        } else if (accepted) {
          map_from_odom_ = candidate;
          held_map_from_base_ = candidate * odom_from_base;
          last_accepted_icp_stamp_ = now();
          last_accepted_fitness_ = evaluation.fitness_;
          tracking_rejections_ = 0;
        } else {
          ++tracking_rejections_;
        }
      }
      if (recovered) {
        RCLCPP_INFO(
          get_logger(),
          "localization recovery accepted after %d consecutive ICP passes",
          recovery_successes_required_);
      }

      if (publish_debug_clouds_) {
        auto aligned = std::make_shared<PointCloud>(*source);
        aligned->Transform(candidate);
        aligned->PaintUniformColor({0.1, 1.0, 0.1});
        target->PaintUniformColor({1.0, 0.55, 0.0});
        const auto stamp = static_cast<builtin_interfaces::msg::Time>(now());
        aligned_scan_publisher_->publish(Open3DToPointCloud2(*aligned, map_frame_, stamp));
        submap_publisher_->publish(Open3DToPointCloud2(*target, map_frame_, stamp));
      }

      const auto elapsed = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();
      const char * stage = initialized ? "tracking" :
        (recovering ? "recovery" : "initialization");
      RCLCPP_INFO(
        get_logger(),
        "ICP %s: fitness=%.3f rmse=%.3f source=%zu target=%zu cost=%.1f ms%s",
        stage, evaluation.fitness_,
        evaluation.inlier_rmse_, source->points_.size(), target->points_.size(),
        elapsed, accepted ? " accepted" : " rejected");
    }
  }

  std::string map_path_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string odom_topic_;
  std::string scan_topic_;
  std::string initial_pose_topic_;
  int queue_size_{10};
  int minimum_scan_frames_{10};
  int required_initial_successes_{2};
  int icp_iterations_{30};
  int icp_method_{1};
  int initialization_icp_method_{1};
  int tracking_icp_method_{1};
  double initialization_voxel_size_{0.10};
  double max_initial_correction_m_{0.0};
  double max_tracking_correction_m_{0.0};
  double max_hold_s_{2.0};
  bool stationary_hold_enabled_{true};
  double stationary_hold_linear_m_{0.03};
  double stationary_hold_yaw_rad_{0.03};
  bool have_previous_odom_{false};
  Eigen::Matrix4d previous_odom_from_base_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d held_map_from_base_{Eigen::Matrix4d::Identity()};
  double status_publish_hz_{2.0};
  double odom_timeout_s_{1.0};
  bool recovery_enabled_{true};
  double recovery_after_s_{2.0};
  double max_recovery_correction_m_{1.0};
  int recovery_successes_required_{2};
  double localization_interval_{2.5};
  double voxel_size_coarse_{0.15};
  double voxel_size_fine_{0.10};
  double initialization_fitness_threshold_{0.5};
  double tracking_fitness_threshold_{0.5};
  double submap_update_distance_{3.5};
  double evaluation_distance_multiplier_{4.0};
  double tracking_correspondence_multiplier_{2.0};
  bool use_imu_yaw_{false};
  std::string imu_topic_{"/imu/data"};
  double imu_timeout_s_{0.5};
  double imu_yaw_offset_rad_{0.0};
  std::mutex imu_mutex_;
  bool have_imu_yaw_{false};
  double imu_yaw_{0.0};
  rclcpp::Time imu_stamp_{};
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  std::size_t maximum_source_points_{80000};
  std::size_t maximum_target_points_{400000};
  std::size_t minimum_source_points_{300};
  std::size_t minimum_target_points_{1000};
  bool assume_odom_child_is_base_{true};
  bool publish_debug_clouds_{true};
  bool planar_mode_{false};
  std::vector<double> crop_extent_;
  std::vector<double> initial_icp_scales_;

  std::shared_ptr<PointCloud> map_full_;
  std::shared_ptr<PointCloud> map_fine_;

  std::mutex state_mutex_;
  Eigen::Matrix4d odom_from_base_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d map_from_odom_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d desired_map_from_base_{Eigen::Matrix4d::Identity()};
  bool have_odometry_{false};
  bool initial_pose_available_{false};
  bool initial_guess_pending_{false};
  bool initialized_{false};
  bool recovering_{false};
  int consecutive_initial_successes_{0};
  int recovery_successes_{0};
  double localization_fitness_{0.0};
  double last_accepted_fitness_{0.0};
  rclcpp::Time last_accepted_icp_stamp_{};
  int tracking_rejections_{0};
  std::chrono::steady_clock::time_point last_odom_wall_{
    std::chrono::steady_clock::now()};
  std::string last_status_;

  std::shared_ptr<PointCloud> cached_submap_;
  Eigen::Vector3d cached_submap_center_{Eigen::Vector3d::Zero()};

  std::mutex scan_mutex_;
  std::deque<std::shared_ptr<PointCloud>> scan_queue_;
  std::mutex wakeup_mutex_;
  std::condition_variable wakeup_;
  std::atomic<bool> stop_requested_{false};
  std::thread worker_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    initial_pose_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr submap_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aligned_scan_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr base_pose_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pose_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr localization_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr confidence_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr delay_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr localization_status_publisher_;
};
}  // namespace open3d_loc

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    auto node = std::make_shared<open3d_loc::GlobalLocalizationNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(rclcpp::get_logger("open3d_global_localization"), "%s", exception.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
