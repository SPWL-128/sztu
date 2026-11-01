// Runtime attach plugin for M4: lock a cube link to the ViperX gripper.
//
// The joint creation sequence follows the proven Gazebo Classic
// gazebo_ros_link_attacher pattern: create a revolute joint on the robot model,
// Attach() the two links, Load() with an identity pose, SetModel() on the
// target model, clamp both joint stops to zero and Init().  A "fixed" joint
// between two free models is not used because older ODE builds crash on it.

#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Collision.hh>
#include <gazebo/physics/Contact.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/World.hh>
#include <gazebo_ros/node.hpp>
#include <rclcpp/rclcpp.hpp>

#include <mutex>
#include <string>
#include <vector>

#include <std_msgs/msg/bool.hpp>

#include "exp6_interfaces/srv/attach.hpp"
#include "exp6_interfaces/srv/detach.hpp"

namespace exp6_grasp_gazebo
{

class AttachPlugin : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    world_ = model->GetWorld();
    physics_ = world_->Physics();
    contacts_ = physics_->GetContactManager();
    if (contacts_) {
      contacts_->SetNeverDropContacts(true);
    }

    parent_link_name_ = "fingers_link";
    if (sdf->HasElement("parent_link")) {
      parent_link_name_ = sdf->Get<std::string>("parent_link");
    }
    target_link_name_ = "body";
    if (sdf->HasElement("target_link")) {
      target_link_name_ = sdf->Get<std::string>("target_link");
    }

    parent_link_ = model_->GetLink(parent_link_name_);
    if (!parent_link_) {
      gzerr << "[exp6_attach] parent link not found: " << parent_link_name_
            << std::endl;
      return;
    }

    node_ = gazebo_ros::Node::Get(sdf);
    attached_pub_ = node_->create_publisher<std_msgs::msg::Bool>(
      "grasp/attached", rclcpp::QoS(10).transient_local());

    attach_srv_ = node_->create_service<exp6_interfaces::srv::Attach>(
      "grasp/attach",
      [this](
        const std::shared_ptr<exp6_interfaces::srv::Attach::Request> request,
        std::shared_ptr<exp6_interfaces::srv::Attach::Response> response) {
        this->Attach(request, response);
      });
    detach_srv_ = node_->create_service<exp6_interfaces::srv::Detach>(
      "grasp/detach",
      [this](
        const std::shared_ptr<exp6_interfaces::srv::Detach::Request> request,
        std::shared_ptr<exp6_interfaces::srv::Detach::Response> response) {
        this->Detach(request, response);
      });

    RCLCPP_INFO(
      node_->get_logger(), "exp6 attach plugin ready: robot=%s parent=%s",
      model_->GetName().c_str(), parent_link_name_.c_str());
  }

private:
  bool HasFingerTargetContact(
    const std::string & finger, const std::string & target_model,
    const std::string & target_link) const
  {
    if (!contacts_) {
      return false;
    }
    const std::string target_scope =
      target_model + "::" + target_link + "::";
    const auto count = contacts_->GetContactCount();
    for (unsigned int i = 0; i < count; ++i) {
      const auto * contact = contacts_->GetContact(i);
      if (!contact || !contact->collision1 || !contact->collision2) {
        continue;
      }
      const std::string a = contact->collision1->GetScopedName();
      const std::string b = contact->collision2->GetScopedName();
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

  void Attach(
    const std::shared_ptr<exp6_interfaces::srv::Attach::Request> request,
    std::shared_ptr<exp6_interfaces::srv::Attach::Response> response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    response->success = false;

    const std::string target_name = request->target_model;
    if (target_name.empty()) {
      response->message = "target_model is empty";
      return;
    }
    const std::string link_name = request->target_link.empty()
      ? target_link_name_ : request->target_link;

    auto target_model = world_->ModelByName(target_name);
    if (!target_model) {
      response->message = "target model not found: " + target_name;
      return;
    }
    auto target_link = target_model->GetLink(link_name);
    if (!target_link) {
      response->message = "target link not found: " + target_name + "::" + link_name;
      return;
    }

    const double distance = parent_link_->WorldPose().Pos().Distance(
      target_link->WorldPose().Pos());
    if (request->max_distance > 0.0F && distance > request->max_distance) {
      response->message = "target too far from gripper: " +
        std::to_string(distance) + " m";
      return;
    }

    if (request->require_contact) {
      const bool left = HasFingerTargetContact(
        "left_finger_link", target_name, link_name);
      const bool right = HasFingerTargetContact(
        "right_finger_link", target_name, link_name);
      if (!left || !right) {
        response->message = "bilateral finger contact missing: left=" +
          std::string(left ? "1" : "0") + " right=" +
          std::string(right ? "1" : "0");
        return;
      }
    }

    if (active_joint_ && active_model_ == target_name) {
      active_joint_->Attach(parent_link_, target_link);
      active_joint_->SetLowerLimit(0, 0.0);
      active_joint_->SetUpperLimit(0, 0.0);
      active_joint_->Init();
      attached_ = true;
      PublishAttached(true);
      response->success = true;
      response->message = "re-attached";
      return;
    }

    try {
      gazebo::physics::JointPtr joint = physics_->CreateJoint("revolute", model_);
      joint->Attach(parent_link_, target_link);
      joint->Load(parent_link_, target_link, ignition::math::Pose3d());
      joint->SetModel(target_model);
      joint->SetLowerLimit(0, 0.0);
      joint->SetUpperLimit(0, 0.0);
      joint->Init();
      joints_.push_back(joint);
      active_joint_ = joint;
      active_model_ = target_name;
      active_link_ = link_name;
      attached_ = true;
      PublishAttached(true);
      response->success = true;
      response->message = "attached " + target_name + "::" + link_name;
      RCLCPP_INFO(
        node_->get_logger(), "attached %s::%s (distance %.3f m)",
        target_name.c_str(), link_name.c_str(), distance);
    } catch (const std::exception & error) {
      response->message = std::string("attach failed: ") + error.what();
      RCLCPP_ERROR(node_->get_logger(), "%s", response->message.c_str());
    }
  }

  void Detach(
    const std::shared_ptr<exp6_interfaces::srv::Detach::Request> request,
    std::shared_ptr<exp6_interfaces::srv::Detach::Response> response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    response->success = false;
    if (!active_joint_) {
      response->message = "nothing attached";
      return;
    }
    if (!request->target_model.empty() && request->target_model != active_model_) {
      response->message = "attached model is " + active_model_;
      return;
    }
    active_joint_->Detach();
    attached_ = false;
    PublishAttached(false);
    response->success = true;
    response->message = "detached " + active_model_;
    RCLCPP_INFO(node_->get_logger(), "detached %s", active_model_.c_str());
    active_model_.clear();
    active_link_.clear();
  }

  void PublishAttached(bool attached)
  {
    if (!attached_pub_) {
      return;
    }
    std_msgs::msg::Bool message;
    message.data = attached;
    attached_pub_->publish(message);
  }

  gazebo::physics::ModelPtr model_;
  gazebo::physics::WorldPtr world_;
  gazebo::physics::PhysicsEnginePtr physics_;
  gazebo::physics::ContactManager *contacts_{nullptr};
  gazebo::physics::LinkPtr parent_link_;
  gazebo::physics::JointPtr active_joint_;
  std::vector<gazebo::physics::JointPtr> joints_;
  std::string parent_link_name_;
  std::string target_link_name_;
  std::string active_model_;
  std::string active_link_;
  bool attached_ = false;

  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr attached_pub_;
  rclcpp::Service<exp6_interfaces::srv::Attach>::SharedPtr attach_srv_;
  rclcpp::Service<exp6_interfaces::srv::Detach>::SharedPtr detach_srv_;
  std::mutex mutex_;
};

GZ_REGISTER_MODEL_PLUGIN(AttachPlugin)

}  // namespace exp6_grasp_gazebo
