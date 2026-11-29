/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#ifndef STATE_RL_TEST_H
#define STATE_RL_TEST_H

#include "FSM/FSMState.h"
#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <torch/script.h>
#include <torch/torch.h>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <exp6_interfaces/srv/set_rl_policy.hpp>

// Inference shares the FSM thread and its feedback snapshot. No background
// writer touches motorCmd, and inference stops while simulation is paused.
class State_RL : public FSMState {
public:
    explicit State_RL(CtrlComponents *ctrlComp);
    void enter() override;
    void run() override;
    void exit() override;
    FSMStateName checkChange() override;
    // Keep the RL policy service responsive while another FSM state is active.
    void spinService();

private:
    static constexpr int historyLength = 5;
    static constexpr long long inferencePeriodUs = 20000;
    const int reindex[12] = {3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8};
    std::map<std::string, std::shared_ptr<torch::jit::script::Module>> models;
    std::shared_ptr<torch::jit::script::Module> model;
    torch::Tensor defaultPositions = torch::tensor({
        -0.15f, 0.55f, -1.5f, 0.15f, 0.55f, -1.5f,
        -0.15f, 0.7f, -1.5f, 0.15f, 0.7f, -1.5f});
    torch::Tensor actions = torch::zeros({12});
    torch::Tensor history = torch::zeros({historyLength, 45});
    std::string policyName;
    std::string commandSource;
    bool policyReady = false;
    bool active = false;
    bool failed = false;
    bool rlEnabled = true;
    bool transitioning = false;
    bool standing = false;
    long long transitionStartUs = 0;
    float transitionStartQ[12] = {0.0f};
    long long nextInferenceTime = 0;
    long long previousControlTime = 0;
    double maxVx = 0.5;
    double maxVy = 0.3;
    double maxYaw = 1.0;
    Vec3 command = Vec3::Zero();
    Vec3 reportedCommand = Vec3::Zero();
    bool keyboardOverride = false;
    bool reportedKeyboardOverride = false;
    float actionAbsMax = 0.0f;
    float jointVelocityAbsMax = 0.0f;
    std::chrono::steady_clock::time_point lastTopicCommand;
    std::chrono::steady_clock::time_point lastDiagnosticLog;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr commandPublisher;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr statusPublisher;
    rclcpp::Service<exp6_interfaces::srv::SetRlPolicy>::SharedPtr policyService;

    long long controlTime() const;
    void loadPolicy(const std::string &name);
    void activatePolicy(const std::string &name);
    void setPolicyCallback(
        const std::shared_ptr<exp6_interfaces::srv::SetRlPolicy::Request> request,
        std::shared_ptr<exp6_interfaces::srv::SetRlPolicy::Response> response);
    void updateCommand();
    void refreshObservation();
    void resetHistory();
    void infer();
    void publishCommand();
    void logControlDiagnostics();
    void publishStatus(const std::string &status);
};

#endif
