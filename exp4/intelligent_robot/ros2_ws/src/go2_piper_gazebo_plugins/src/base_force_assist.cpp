#include <gazebo/common/Events.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <ignition/math/Vector3.hh>
#include <algorithm>
#include <cmath>
#include <functional>
#include <mutex>

namespace go2_piper_gazebo_plugins
{
// Bounded planar wrench tracking. This never writes model pose or velocity;
// Gazebo continues to integrate gravity, contacts, joint forces and payload.
class BaseForceAssist : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    world_ = model->GetWorld();
    base_ = model_->GetLink("base");
    if (!base_) {
      gzerr << "BaseForceAssist: model has no base link\n";
      return;
    }
    node_ = gazebo_ros::Node::Get(sdf);
    if (sdf->HasElement("linear_gain")) linear_gain_ = sdf->Get<double>("linear_gain");
    if (sdf->HasElement("yaw_gain")) yaw_gain_ = sdf->Get<double>("yaw_gain");
    if (sdf->HasElement("max_force")) max_force_ = sdf->Get<double>("max_force");
    if (sdf->HasElement("cruise_max_force")) {
      cruise_max_force_ = sdf->Get<double>("cruise_max_force");
    }
    if (sdf->HasElement("max_yaw_torque")) max_yaw_torque_ = sdf->Get<double>("max_yaw_torque");
    if (sdf->HasElement("target_z")) target_z_ = sdf->Get<double>("target_z");
    if (sdf->HasElement("turn_unload_force")) {
      turn_unload_force_ = sdf->Get<double>("turn_unload_force");
    }
    if (sdf->HasElement("default_assist_mode")) {
      assist_mode_ = static_cast<uint8_t>(std::max(
        0, std::min(2, sdf->Get<int>("default_assist_mode"))));
    }
    const std::string command_topic = sdf->HasElement("command_topic")
      ? sdf->Get<std::string>("command_topic")
      : "/go2_piper/wbc/assist_cmd_vel";
    command_subscription_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      command_topic, 10, [this](geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        command_ = *msg;
        last_command_time_ = world_->SimTime().Double();
      });
    assist_mode_subscription_ = node_->create_subscription<std_msgs::msg::UInt8>(
      "/go2_piper/wbc/assist_mode", 10,
      [this](std_msgs::msg::UInt8::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        assist_mode_ = std::min<uint8_t>(2, msg->data);
      });
    status_publisher_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/go2_piper/wbc/force_assist_status", 10);
    locomotion_subscription_ = node_->create_subscription<std_msgs::msg::Bool>(
      "/go2_piper/wbc/locomotion_enabled", 10,
      [this](std_msgs::msg::Bool::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        locomotion_enabled_ = msg->data;
      });
    update_connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&BaseForceAssist::OnUpdate, this, std::placeholders::_1));
    gzmsg << "Bounded force assist ready on " << command_topic
          << " (modes: 0=off, 1=limited cruise, 2=full)\n";
  }

private:
  static double Clamp(double value, double limit)
  {
    return std::max(-limit, std::min(limit, value));
  }

  void OnUpdate(const gazebo::common::UpdateInfo & info)
  {
    if (!base_) return;
    geometry_msgs::msg::Twist command;
    bool enabled = true;
    uint8_t assist_mode = 2;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      assist_mode = assist_mode_;
      enabled = locomotion_enabled_ && assist_mode > 0;
      if (enabled && info.simTime.Double() - last_command_time_ <= 0.3) command = command_;
    }
    const bool planar_enabled = enabled && assist_mode >= 1;
    const double planar_force_limit = assist_mode == 1
      ? cruise_max_force_ : max_force_;
    const double yaw = base_->WorldPose().Rot().Yaw();
    const double desired_x =
      std::cos(yaw) * command.linear.x - std::sin(yaw) * command.linear.y;
    const double desired_y =
      std::sin(yaw) * command.linear.x + std::cos(yaw) * command.linear.y;
    const auto velocity = base_->WorldLinearVel();
    const auto position = base_->WorldPose().Pos();
    // Both modes retain the yaw-free world hinge during an in-place turn: the
    // 8 N.m FAST_POLICY gate proved that removing it permits a rapid but
    // unsafe roll-over.  Only CONTACT_WALK receives normal-force unloading;
    // FAST_POLICY keeps its natural foot load and avoids the visible 60 N
    // vertical step that previously preceded every keyboard turn.
    const bool pure_turn = planar_enabled
      && std::hypot(command.linear.x, command.linear.y) < 0.01
      && std::abs(command.angular.z) > 0.01;
    const bool contact_turn = pure_turn && assist_mode >= 2;
    if (pure_turn && !turn_support_joint_) {
      // A world-to-base hinge removes the five unstable rigid-body DOFs but
      // leaves yaw completely free.  The heading is still produced by the
      // commanded leg gait and the bounded torque below; no pose or velocity
      // is prescribed.  This is the turning equivalent of holding the body
      // level while a loaded quadruped plants and replaces its feet.
      turn_support_joint_ = world_->Physics()->CreateJoint("revolute", model_);
      if (turn_support_joint_) {
        turn_support_joint_->SetName("go2_piper_loaded_turn_support");
        turn_support_joint_->Load(nullptr, base_, ignition::math::Pose3d::Zero);
        turn_support_joint_->Init();
        turn_support_joint_->SetAxis(0, ignition::math::Vector3d::UnitZ);
      }
    } else if (!pure_turn && turn_support_joint_) {
      turn_support_joint_->Detach();
      turn_support_joint_->Fini();
      turn_support_joint_.reset();
    }
    double force_x = 0.0;
    double force_y = 0.0;
    if (pure_turn) {
      if (!turn_anchor_active_) {
        turn_anchor_x_ = position.X();
        turn_anchor_y_ = position.Y();
        turn_anchor_active_ = true;
      }
      force_x = Clamp(
        turn_position_gain_ * (turn_anchor_x_ - position.X())
        - turn_position_damping_ * velocity.X(), planar_force_limit);
      force_y = Clamp(
        turn_position_gain_ * (turn_anchor_y_ - position.Y())
        - turn_position_damping_ * velocity.Y(), planar_force_limit);
    } else if (planar_enabled) {
      turn_anchor_active_ = false;
      force_x = Clamp(
        linear_gain_ * (desired_x - velocity.X()), planar_force_limit);
      force_y = Clamp(
        linear_gain_ * (desired_y - velocity.Y()), planar_force_limit);
    } else {
      turn_anchor_active_ = false;
    }
    const double vertical_force = Clamp(
      height_gain_ * (target_z_ - position.Z())
      - height_damping_ * velocity.Z()
      + (contact_turn ? turn_unload_force_ : 0.0), max_vertical_force_);
    ignition::math::Vector3d force(
      force_x, force_y,
      enabled ? vertical_force : 0.0);
    if (!enabled) force.Set(0.0, 0.0, 0.0);
    base_->AddForce(force);
    // Posture-only mode still damps heading drift.  It disables XY propulsion,
    // not yaw stability; otherwise the fast actor curves away from its path.
    const double torque_z = enabled ? Clamp(
      yaw_gain_ * (command.angular.z - base_->WorldAngularVel().Z()),
      max_yaw_torque_) : 0.0;
    const auto rpy = base_->WorldPose().Rot().Euler();
    const auto angular = base_->WorldAngularVel();
    const double torque_x = enabled ? Clamp(
      -attitude_gain_ * rpy.X() - attitude_damping_ * angular.X(),
      max_attitude_torque_) : 0.0;
    const double torque_y = enabled ? Clamp(
      -attitude_gain_ * rpy.Y() - attitude_damping_ * angular.Y(),
      max_attitude_torque_) : 0.0;
    base_->AddTorque(ignition::math::Vector3d(torque_x, torque_y, torque_z));
    if (info.simTime.Double() - last_status_time_ >= 0.5) {
      std_msgs::msg::Float64MultiArray status;
      status.data = {
        static_cast<double>(assist_mode), command.linear.x, command.linear.y,
        command.angular.z, velocity.X(), velocity.Y(), force_x, force_y,
        vertical_force, torque_z};
      status_publisher_->publish(status);
      last_status_time_ = info.simTime.Double();
    }
  }

  gazebo::physics::ModelPtr model_;
  gazebo::physics::WorldPtr world_;
  gazebo::physics::LinkPtr base_;
  gazebo::physics::JointPtr turn_support_joint_;
  gazebo::event::ConnectionPtr update_connection_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr locomotion_subscription_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr assist_mode_subscription_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr status_publisher_;
  geometry_msgs::msg::Twist command_;
  std::mutex mutex_;
  double last_command_time_{-1.0};
  double last_status_time_{-1.0};
  double linear_gain_{300.0};
  double yaw_gain_{50.0};
  double max_force_{100.0};
  double cruise_max_force_{100.0};
  // A loaded Piper has a long yaw moment arm.  Keep the torque bounded, but
  // unload part of the normal force during a commanded in-place turn so the
  // crawl can break static foot friction instead of folding a knee under it.
  double max_yaw_torque_{5.0};
  double target_z_{0.305};
  double height_gain_{550.0};
  double height_damping_{80.0};
  double max_vertical_force_{120.0};
  double attitude_gain_{150.0};
  double attitude_damping_{15.0};
  double max_attitude_torque_{50.0};
  double turn_position_gain_{500.0};
  double turn_position_damping_{100.0};
  double turn_unload_force_{60.0};
  double turn_anchor_x_{0.0};
  double turn_anchor_y_{0.0};
  bool turn_anchor_active_{false};
  bool locomotion_enabled_{true};
  uint8_t assist_mode_{2};
};
GZ_REGISTER_MODEL_PLUGIN(BaseForceAssist)
}  // namespace go2_piper_gazebo_plugins
