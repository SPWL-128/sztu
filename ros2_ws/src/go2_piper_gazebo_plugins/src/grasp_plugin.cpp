#include <gazebo/gazebo.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/msgs/msgs.hh>
#include <gazebo/transport/transport.hh>
#include <gazebo_ros/node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <cmath>
#include <map>
#include <mutex>
#include <string>

namespace go2_piper_gazebo_plugins
{
class GraspPlugin : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    robot_ = model;
    world_ = model->GetWorld();
    node_ = gazebo_ros::Node::Get(sdf);
    target_model_name_ = SdfString(sdf, "target_model", "target_cube");
    target_link_name_ = SdfString(sdf, "target_link", "body");
    parent_link_name_ = SdfString(sdf, "parent_link", "Link6");
    left_finger_name_ = SdfString(sdf, "left_finger", "Link7");
    right_finger_name_ = SdfString(sdf, "right_finger", "Link8");
    sync_kinematic_base_ =
      sdf->HasElement("sync_kinematic_base") && sdf->Get<bool>("sync_kinematic_base");
    // ContactManager otherwise drops contacts that have no transport
    // subscribers, which would make the service miss valid finger contacts.
    auto manager = world_->Physics()->GetContactManager();
    manager->SetNeverDropContacts(true);

    const auto target = world_->ModelByName(target_model_name_);
    const auto target_link = target ? target->GetLink(target_link_name_) : nullptr;
    const auto left = robot_->GetLink(left_finger_name_);
    const auto right = robot_->GetLink(right_finger_name_);
    if (target_link && left && right && !target_link->GetCollisions().empty() &&
      !left->GetCollisions().empty() && !right->GetCollisions().empty())
    {
      std::map<std::string, gazebo::physics::CollisionPtr> collisions;
      for (const auto & collision : target_link->GetCollisions()) {
        collisions[collision->GetScopedName()] = collision;
      }
      for (const auto & collision : left->GetCollisions()) {
        collisions[collision->GetScopedName()] = collision;
      }
      for (const auto & collision : right->GetCollisions()) {
        collisions[collision->GetScopedName()] = collision;
      }
      transport_node_.reset(new gazebo::transport::Node());
      transport_node_->Init(world_->Name());
      const auto topic = manager->CreateFilter(
        "go2_piper_grasp_contacts", collisions);
      contact_subscriber_ = transport_node_->Subscribe(
        topic, &GraspPlugin::OnContacts, this);
    } else {
      RCLCPP_ERROR(
        node_->get_logger(),
        "unable to create gripper contact filter; grasp attachment disabled");
    }

    attach_service_ = node_->create_service<std_srvs::srv::Trigger>(
      "/go2_piper/grasp/attach",
      std::bind(&GraspPlugin::Attach, this, std::placeholders::_1, std::placeholders::_2));
    detach_service_ = node_->create_service<std_srvs::srv::Trigger>(
      "/go2_piper/grasp/detach",
      std::bind(&GraspPlugin::Detach, this, std::placeholders::_1, std::placeholders::_2));
    base_lock_service_ = node_->create_service<std_srvs::srv::Trigger>(
      "/go2_piper/base/lock",
      std::bind(&GraspPlugin::LockBase, this, std::placeholders::_1, std::placeholders::_2));
    base_unlock_service_ = node_->create_service<std_srvs::srv::Trigger>(
      "/go2_piper/base/unlock",
      std::bind(&GraspPlugin::UnlockBase, this, std::placeholders::_1, std::placeholders::_2));

    last_robot_pose_ = robot_->WorldPose();
    pose_update_connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&GraspPlugin::OnUpdate, this, std::placeholders::_1));

    RCLCPP_INFO(
      node_->get_logger(),
      "Double-contact fixed-joint grasp ready: %s + %s -> %s::%s",
      left_finger_name_.c_str(), right_finger_name_.c_str(),
      target_model_name_.c_str(), target_link_name_.c_str());
  }

private:
  void OnUpdate(const gazebo::common::UpdateInfo &)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto robot_pose = robot_->WorldPose();
    if (sync_kinematic_base_ && fixed_joint_ && target_) {
      // Demo mode advances the floating base kinematically from /cmd_vel.
      // A runtime fixed joint to an external model does not receive that
      // model-pose delta and accumulates a large ODE constraint error on long
      // routes.  Apply only the robot model delta to the payload; arm motion
      // and lift are still governed by the fixed joint and physics.
      const auto base_delta = robot_pose * last_robot_pose_.Inverse();
      const bool moved =
        base_delta.Pos().Length() > 1.0e-9 ||
        std::abs(base_delta.Rot().Yaw()) > 1.0e-9;
      if (moved) {
        target_->SetWorldPose(base_delta * target_->WorldPose());
      }
    }
    last_robot_pose_ = robot_pose;
  }

  static std::string SdfString(
    const sdf::ElementPtr & sdf, const std::string & key,
    const std::string & fallback)
  {
    return sdf->HasElement(key) ? sdf->Get<std::string>(key) : fallback;
  }

  bool HasFingerTargetContact(const std::string & finger) const
  {
    auto manager = world_->Physics()->GetContactManager();
    const auto count = manager->GetContactCount();
    const std::string target_scope =
      target_model_name_ + "::" + target_link_name_ + "::";
    for (unsigned int i = 0; i < count; ++i) {
      const auto * contact = manager->GetContact(i);
      if (!contact || !contact->collision1 || !contact->collision2) {
        continue;
      }
      const auto a = contact->collision1->GetScopedName();
      const auto b = contact->collision2->GetScopedName();
      const bool finger_hit =
        a.find(finger) != std::string::npos ||
        b.find(finger) != std::string::npos;
      const bool target_hit =
        a.find(target_scope) != std::string::npos ||
        b.find(target_scope) != std::string::npos;
      if (finger_hit && target_hit) {
        return true;
      }
    }
    return false;
  }

  void OnContacts(
    const boost::shared_ptr<const gazebo::msgs::Contacts> & message)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double now = world_->SimTime().Double();
    const std::string target_scope =
      target_model_name_ + "::" + target_link_name_ + "::";
    for (int i = 0; i < message->contact_size(); ++i) {
      const auto & contact = message->contact(i);
      const auto & a = contact.collision1();
      const auto & b = contact.collision2();
      if (a.find(target_scope) == std::string::npos &&
        b.find(target_scope) == std::string::npos)
      {
        continue;
      }
      if (a.find(left_finger_name_) != std::string::npos ||
        b.find(left_finger_name_) != std::string::npos)
      {
        last_left_contact_time_ = now;
      }
      if (a.find(right_finger_name_) != std::string::npos ||
        b.find(right_finger_name_) != std::string::npos)
      {
        last_right_contact_time_ = now;
      }
    }
  }

  void Attach(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fixed_joint_) {
      response->success = true;
      response->message = "fixed joint already attached";
      return;
    }

    const auto target = world_->ModelByName(target_model_name_);
    const auto parent = robot_->GetLink(parent_link_name_);
    const auto target_link = target ? target->GetLink(target_link_name_) : nullptr;
    if (!target || !parent || !target_link) {
      response->success = false;
      response->message =
        "missing parent link or target cube body link";
      return;
    }

    // ROS service callbacks do not run in the physics update thread.  Cache
    // the most recent physics-step contacts so a request cannot miss the
    // short ContactManager snapshot between simulation iterations.
    constexpr double contact_window = 0.25;
    const double now = world_->SimTime().Double();
    const bool left_contact = now - last_left_contact_time_ <= contact_window;
    const bool right_contact = now - last_right_contact_time_ <= contact_window;
    if (!left_contact || !right_contact) {
      response->success = false;
      response->message =
        "bilateral cube contact required (left=" +
        std::string(left_contact ? "true" : "false") + ", right=" +
        std::string(right_contact ? "true" : "false") + ")";
      return;
    }

    fixed_joint_ = world_->Physics()->CreateJoint("fixed", robot_);
    if (!fixed_joint_) {
      response->success = false;
      response->message = "physics engine failed to create fixed joint";
      return;
    }
    fixed_joint_->SetName("go2_piper_assisted_grasp_fixed_joint");
    fixed_joint_->Load(parent, target_link, ignition::math::Pose3d::Zero);
    fixed_joint_->Init();

    target_ = target;
    response->success = true;
    response->message =
      "fixed joint attached after Link7+Link8 cube contact";
    RCLCPP_INFO(node_->get_logger(), "%s", response->message.c_str());
  }

  void Detach(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fixed_joint_) {
      fixed_joint_->Detach();
      fixed_joint_->Fini();
      fixed_joint_.reset();
    }
    target_.reset();
    response->success = true;
    response->message = "fixed grasp joint detached";
    RCLCPP_INFO(node_->get_logger(), "%s", response->message.c_str());
  }

  void LockBase(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (base_lock_joint_) {
      response->success = true;
      response->message = "base already locked";
      return;
    }
    const auto base = robot_->GetLink("base");
    if (!base) {
      response->success = false;
      response->message = "base link unavailable";
      return;
    }
    base_lock_joint_ = world_->Physics()->CreateJoint("fixed", robot_);
    if (!base_lock_joint_) {
      response->success = false;
      response->message = "physics engine failed to create base lock";
      return;
    }
    base_lock_joint_->SetName("go2_piper_manipulation_base_lock");
    base_lock_joint_->Load(nullptr, base, ignition::math::Pose3d::Zero);
    base_lock_joint_->Init();
    response->success = true;
    response->message = "base fixed to world for manipulation";
    RCLCPP_INFO(node_->get_logger(), "%s", response->message.c_str());
  }

  void UnlockBase(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (base_lock_joint_) {
      base_lock_joint_->Detach();
      base_lock_joint_->Fini();
      base_lock_joint_.reset();
    }
    response->success = true;
    response->message = "manipulation base lock released";
    RCLCPP_INFO(node_->get_logger(), "%s", response->message.c_str());
  }

  gazebo::physics::ModelPtr robot_;
  gazebo::physics::WorldPtr world_;
  gazebo::physics::ModelPtr target_;
  gazebo::physics::JointPtr fixed_joint_;
  gazebo::physics::JointPtr base_lock_joint_;
  gazebo::transport::NodePtr transport_node_;
  gazebo::transport::SubscriberPtr contact_subscriber_;
  gazebo::event::ConnectionPtr pose_update_connection_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr attach_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr detach_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr base_lock_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr base_unlock_service_;
  std::string target_model_name_;
  std::string target_link_name_;
  std::string parent_link_name_;
  std::string left_finger_name_;
  std::string right_finger_name_;
  bool sync_kinematic_base_ = false;
  ignition::math::Pose3d last_robot_pose_;
  mutable std::mutex mutex_;
  double last_left_contact_time_ = -1.0e9;
  double last_right_contact_time_ = -1.0e9;
};

GZ_REGISTER_MODEL_PLUGIN(GraspPlugin)
}  // namespace go2_piper_gazebo_plugins
