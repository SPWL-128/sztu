/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#include "FSM/State_RL_test.h"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

State_RL::State_RL(CtrlComponents *ctrlComp)
    : FSMState(ctrlComp, FSMStateName::RL, "RL") {
    rclcpp::NodeOptions options;
    const char *ns = std::getenv("EXP6_NS");
    if (ns != nullptr && ns[0] != '\0') {
        options.arguments(std::vector<std::string>{
            "--ros-args", "-r", std::string("__ns:=") + ns});
    }
    node_ = rclcpp::Node::make_shared("state_rl", options);
    policyName = node_->declare_parameter<std::string>("rl_policy", "stair");
    commandSource = node_->declare_parameter<std::string>("rl_command_source", "hybrid");
    rlEnabled = node_->declare_parameter<bool>("rl_enabled", true);
    maxVx = node_->declare_parameter<double>("rl_max_vx", 0.5);
    maxVy = node_->declare_parameter<double>("rl_max_vy", 0.3);
    maxYaw = node_->declare_parameter<double>("rl_max_yaw", 1.0);
    commandPublisher = node_->create_publisher<geometry_msgs::msg::TwistStamped>(
        "unitree_guide/rl_command", 10);
    statusPublisher = node_->create_publisher<std_msgs::msg::String>(
        "unitree_guide/rl_status", rclcpp::QoS(1).transient_local());
    policyService = node_->create_service<exp6_interfaces::srv::SetRlPolicy>(
        "unitree_guide/set_policy",
        [this](const std::shared_ptr<exp6_interfaces::srv::SetRlPolicy::Request> request,
               std::shared_ptr<exp6_interfaces::srv::SetRlPolicy::Response> response) {
            setPolicyCallback(request, response);
        });

    try {
        if (commandSource != "keyboard" && commandSource != "cmd_vel" && commandSource != "hybrid")
            throw std::runtime_error("rl_command_source must be keyboard, cmd_vel, or hybrid");
        for (double limit : {maxVx, maxVy, maxYaw}) {
            if (!std::isfinite(limit) || limit <= 0)
                throw std::runtime_error("RL command limits must be finite and positive");
        }
        if (commandSource == "cmd_vel" || commandSource == "hybrid") {
            Sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
                "cmd_vel", 1, [this](geometry_msgs::msg::Twist::SharedPtr msg) {
                    if (!active) return;
                    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) ||
                        !std::isfinite(msg->angular.z)) {
                        current_cmd_vel_.valid = false;
                        return;
                    }
                    cmdVelCallback(msg);
                    lastTopicCommand = std::chrono::steady_clock::now();
                });
        }
        if (policyName == "plane" || policyName == "stair") {
            loadPolicy("plane");
            loadPolicy("stair");
            activatePolicy(policyName);
        } else {
            loadPolicy(policyName);
            activatePolicy(policyName);
        }
        policyReady = true;
        publishStatus("ready (inactive): " + policyName + ", input=" + commandSource);
    } catch (const std::exception &e) {
        RCLCPP_ERROR(node_->get_logger(), "RL unavailable: %s", e.what());
        publishStatus("unavailable: " + std::string(e.what()));
    }
}

long long State_RL::controlTime() const {
    return _ctrlComp->ctrlPlatform == CtrlPlatform::GAZEBO
        ? _ctrlComp->ioInter->control_time : getSystemTime();
}

void State_RL::loadPolicy(const std::string &name) {
    if (models.find(name) != models.end()) return;
    std::filesystem::path path(name);
    if (name == "stair" || name == "plane") {
        path = std::filesystem::path(ament_index_cpp::get_package_share_directory("unitree_guide")) /
            "models" / ("policy_act_inference_" + name + ".pt");
    } else if (!path.is_absolute()) {
        throw std::runtime_error("rl_policy must be stair, plane, or an absolute .pt path");
    }
    // This small policy runs on CPU; avoid CUDA transfers in the control loop.
    torch::set_num_threads(1);
    torch::NoGradGuard noGrad;
    auto module = std::make_shared<torch::jit::script::Module>(
        torch::jit::load(path.string(), torch::kCPU));
    module->eval();
    // Warm up before control starts and verify the actual exported interface.
    for (int i = 0; i < 3; ++i) {
        auto output = module->get_method("act_inference")({torch::zeros({1, historyLength * 45})}).toTensor();
        if (output.sizes() != torch::IntArrayRef({1, 12}) || !torch::isfinite(output).all().item<bool>())
            throw std::runtime_error("Policy must return 12 finite actions for a 225-value observation");
    }
    models[name] = module;
    RCLCPP_INFO(node_->get_logger(), "RL policy loaded: %s (CPU, 50 Hz simulation time); input=%s",
                path.c_str(), commandSource.c_str());
}

void State_RL::activatePolicy(const std::string &name) {
    auto it = models.find(name);
    if (it == models.end()) {
        throw std::runtime_error("RL policy not loaded: " + name);
    }
    model = it->second;
    policyName = name;
    policyReady = true;
    history.zero_();
    actions.zero_();
}

void State_RL::setPolicyCallback(
    const std::shared_ptr<exp6_interfaces::srv::SetRlPolicy::Request> request,
    std::shared_ptr<exp6_interfaces::srv::SetRlPolicy::Response> response) {
    const std::string requested = request->policy;
    if (requested != "plane" && requested != "stair") {
        response->success = false;
        response->message = "policy must be plane or stair";
        return;
    }
    if (active && command.norm() > 0.05) {
        response->success = false;
        response->message = "stop the robot before switching RL policy";
        return;
    }
    try {
        loadPolicy(requested);
        activatePolicy(requested);
    } catch (const std::exception &e) {
        response->success = false;
        response->message = e.what();
        return;
    }
    current_cmd_vel_.valid = false;
    command.setZero();
    resetHistory();
    publishStatus((active ? "active: " : "ready (inactive): ") + policyName +
                  ", input=" + commandSource);
    response->success = true;
    response->message = "active policy: " + policyName;
    RCLCPP_INFO(node_->get_logger(), "RL policy switched to %s", policyName.c_str());
}

void State_RL::enter() {
    active = false;
    rclcpp::spin_some(node_);  // Discard queued commands from the previous mode.
    current_cmd_vel_.valid = false;
    _ctrlComp->ioInter->zeroCmdPanel();
    _lowState->userValue.setZero();
    command.setZero();
    reportedCommand.setZero();
    keyboardOverride = false;
    reportedKeyboardOverride = false;
    actionAbsMax = 0.0f;
    jointVelocityAbsMax = 0.0f;
    lastDiagnosticLog = std::chrono::steady_clock::now();
    failed = !policyReady || _ctrlComp->ctrlPlatform != CtrlPlatform::GAZEBO;
    if (failed) {
        _ctrlComp->ioInter->setFixedStand();
        RCLCPP_ERROR(node_->get_logger(), "Cannot enter RL: requires a loaded policy and Gazebo.");
        return;
    }
    for (int i = 0; i < 12; ++i) {
        auto &motor = _lowCmd->motorCmd[i];
        motor.mode = 10;
        motor.q = _lowState->motorState[i].q;
        motor.dq = 0;
        motor.tau = 0;
        motor.Kp = 80;
        motor.Kd = 1;
        transitionStartQ[i] = _lowState->motorState[i].q;
    }
    _ctrlComp->setAllStance();
    resetHistory();
    previousControlTime = nextInferenceTime = controlTime();
    transitionStartUs = controlTime();
    transitioning = true;
    standing = false;
    active = true;
    publishStatus("active: " + policyName + ", input=" + commandSource);
    RCLCPP_INFO(node_->get_logger(),
        "RL ACTIVE [%s, %s]: WASD move, J/L turn, SPACE resumes program input, 2 stand. Target vx=0 vy=0 yaw=0.",
        policyName.c_str(), commandSource.c_str());
}

void State_RL::updateCommand() {
    if (_ctrlComp->ioInter->isBaseHold()) {
        command.setZero();
        current_cmd_vel_.valid = false;
        return;
    }
    keyboardOverride = commandSource == "hybrid" && _ctrlComp->ioInter->keyboardOverrideActive();
    if (commandSource == "keyboard" || keyboardOverride) {
        const auto &value = _lowState->userValue;
        command << value.ly * maxVx, -value.lx * maxVy, -value.rx * maxYaw;
    } else if (current_cmd_vel_.valid &&
               std::chrono::duration<double>(std::chrono::steady_clock::now() - lastTopicCommand).count() <= 0.5) {
        command << current_cmd_vel_.linear_x, current_cmd_vel_.linear_y, current_cmd_vel_.angular_z;
    } else {
        command.setZero();
    }
    command(0) = std::clamp(command(0), -maxVx, maxVx);
    command(1) = std::clamp(command(1), -maxVy, maxVy);
    command(2) = std::clamp(command(2), -maxYaw, maxYaw);
    if (keyboardOverride != reportedKeyboardOverride) {
        reportedKeyboardOverride = keyboardOverride;
        const std::string status = keyboardOverride
            ? "keyboard override active; press SPACE to resume /cmd_vel"
            : "program /cmd_vel resumed";
        RCLCPP_INFO(node_->get_logger(), "RL input: %s", status.c_str());
        publishStatus("active: " + policyName + ", " + status);
    }
    if ((command - reportedCommand).norm() > 1e-5) {
        RCLCPP_INFO(node_->get_logger(), "RL target: vx=%+.2f m/s, vy=%+.2f m/s, yaw=%+.2f rad/s",
                    command(0), command(1), command(2));
        reportedCommand = command;
    }
}

void State_RL::refreshObservation() {
    // Use the same locked IMU/joint snapshot as the FSM. IMU gyro is already in
    // body coordinates; projected gravity is R_body_to_world^T * [0, 0, -1].
    const Vec3 gravity = _lowState->getRotMat().transpose() * Vec3(0, 0, -1);
    const Vec3 gyro = _lowState->getGyro();
    auto obs = torch::zeros({45});
    auto values = obs.accessor<float, 1>();
    for (int i = 0; i < 3; ++i) {
        values[i] = gyro(i) * 0.25;
        values[3 + i] = gravity(i);
        values[6 + i] = command(i) * (i == 2 ? 0.25 : 2.0);
    }
    const auto defaults = defaultPositions.accessor<float, 1>();
    const auto previousActions = actions.accessor<float, 1>();
    for (int i = 0; i < 12; ++i) {
        values[9 + i] = _lowState->motorState[reindex[i]].q - defaults[i];
        values[21 + i] = _lowState->motorState[reindex[i]].dq * 0.05;
        values[33 + i] = previousActions[i];
    }
    history = torch::cat({history.slice(0, 1, historyLength), obs.unsqueeze(0)}, 0);
}

void State_RL::resetHistory() {
    actions.zero_();
    history.zero_();
    for (int i = 0; i < historyLength; ++i) refreshObservation();
}

void State_RL::infer() {
    torch::NoGradGuard noGrad;
    refreshObservation();
    if (!torch::isfinite(history).all().item<bool>())
        throw std::runtime_error("Non-finite RL observation");
    auto output = model->get_method("act_inference")({history.reshape({1, historyLength * 45})}).toTensor();
    if (output.sizes() != torch::IntArrayRef({1, 12}) || !torch::isfinite(output).all().item<bool>())
        throw std::runtime_error("Invalid policy actions");
    actions = output.to(torch::kCPU).to(torch::kFloat32).reshape({12}).contiguous();
    actionAbsMax = actions.abs().max().item<float>();
    jointVelocityAbsMax = 0.0f;
    for (int i = 0; i < 12; ++i)
        jointVelocityAbsMax = std::max(jointVelocityAbsMax,
                                      std::abs(static_cast<float>(_lowState->motorState[i].dq)));
    const auto actionValues = actions.accessor<float, 1>();
    const auto defaults = defaultPositions.accessor<float, 1>();
    for (int i = 0; i < 12; ++i)
        _lowCmd->motorCmd[i].q = actionValues[reindex[i]] * 0.25f + defaults[reindex[i]];
}

void State_RL::spinService() {
    if (node_) rclcpp::spin_some(node_);
}

void State_RL::run() {
    if (!active || failed) return;
    if (_lowState->userCmd == UserCommand::L2_A || _lowState->userCmd == UserCommand::L2_B) return;
    rclcpp::spin_some(node_);
    updateCommand();
    const long long now = controlTime();
    if (now < previousControlTime) {
        command.setZero();
        _ctrlComp->ioInter->zeroCmdPanel();
        current_cmd_vel_.valid = false;
        resetHistory();
        nextInferenceTime = now;
    }
    previousControlTime = now;
    if (transitioning) {
        const double elapsed = (now - transitionStartUs) * 1.0e-6;
        const double alpha = std::min(1.0, std::max(0.0, elapsed));
        const auto defaults = defaultPositions.accessor<float, 1>();
        for (int i = 0; i < 12; ++i) {
            const float target = defaults[reindex[i]];
            auto &motor = _lowCmd->motorCmd[i];
            motor.q = transitionStartQ[i]
                + static_cast<float>(alpha) * (target - transitionStartQ[i]);
            motor.dq = 0;
            motor.tau = 0;
        }
        if (alpha >= 1.0) {
            transitioning = false;
            resetHistory();
            nextInferenceTime = now;
            RCLCPP_INFO(node_->get_logger(), "RL transition complete");
        } else {
            return;
        }
    }
    if (now < nextInferenceTime) return;
    nextInferenceTime = now + inferencePeriodUs;
    try {
        infer();
        publishCommand();
        logControlDiagnostics();
    } catch (const std::exception &e) {
        failed = true;
        _ctrlComp->ioInter->setFixedStand();
        command.setZero();
        publishCommand();
        RCLCPP_ERROR(node_->get_logger(), "RL inference stopped: %s; returning to stand", e.what());
        publishStatus("failed: " + std::string(e.what()));
    }
}

void State_RL::logControlDiagnostics() {
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - lastDiagnosticLog).count() < 1.0) return;
    lastDiagnosticLog = now;
    const char *input = keyboardOverride ? "keyboard" :
        (commandSource == "keyboard" ? "keyboard" : "cmd_vel");
    RCLCPP_INFO(node_->get_logger(),
        "RL control alive: input=%s, target vx=%+.2f vy=%+.2f yaw=%+.2f, "
        "policy action|max|=%.3f, measured joint dq|max|=%.3f",
        input, command(0), command(1), command(2), actionAbsMax, jointVelocityAbsMax);
    if (std::abs(command(0)) >= 0.05 && jointVelocityAbsMax < 0.05) {
        RCLCPP_WARN(node_->get_logger(),
            "RL STALL: nonzero target reached the policy but joints are nearly stationary; "
            "this is downstream of /cmd_vel (policy/contact/joint control), not a velocity dead zone.");
    }
}

void State_RL::exit() {
    active = false;
    command.setZero();
    current_cmd_vel_.valid = false;
    _ctrlComp->ioInter->zeroCmdPanel();
    publishCommand();
    publishStatus("inactive: " + policyName);
}

FSMStateName State_RL::checkChange() {
    if (_ctrlComp->ioInter->isBaseHold()) return FSMStateName::FIXEDSTAND;
    if (!rlEnabled) return FSMStateName::FIXEDSTAND;
    if (_lowState->userCmd == UserCommand::L2_B) return FSMStateName::PASSIVE;
    if (failed || _lowState->userCmd == UserCommand::L2_A) return FSMStateName::FIXEDSTAND;
    return FSMStateName::RL;
}

void State_RL::publishCommand() {
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = rclcpp::Time(controlTime() * 1000);
    msg.header.frame_id = "trunk";
    msg.twist.linear.x = command(0);
    msg.twist.linear.y = command(1);
    msg.twist.angular.z = command(2);
    commandPublisher->publish(msg);
}

void State_RL::publishStatus(const std::string &status) {
    std_msgs::msg::String msg;
    msg.data = status;
    statusPublisher->publish(msg);
}
