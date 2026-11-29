#pragma once

#include <atomic>
#include <chrono>
#include <functional>
#include <mutex>
#include <string>

#include <nlohmann/json.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "exp6_interfaces/action/skill_command.hpp"

#include "event_logger.hpp"

namespace exp6
{
struct SkillFailure
{
  std::string code;
  std::string detail;
  std::string skill;
  bool retryable{ false };
};

class MissionContext
{
public:
  EventLogger* logger{ nullptr };
  rclcpp_action::Client<exp6_interfaces::action::SkillCommand>::SharedPtr
      skill_client;
  std::string task_id;
  std::string robot_id;
  std::atomic<bool>* cancel_flag{ nullptr };
  std::chrono::steady_clock::time_point deadline;
  std::function<void(const std::string&, const std::string&)> publish_state;

  bool canceled() const
  {
    return cancel_flag != nullptr && cancel_flag->load();
  }

  bool timed_out() const
  {
    return std::chrono::steady_clock::now() >= deadline;
  }

  void node_enter(const std::string& node, const std::string& skill)
  {
    std::string previous;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      previous = current_node_;
      current_node_ = node;
    }
    if (logger)
    {
      logger->event("bt.node_enter", "INFO", false, task_id, "", "", previous,
                    node, nlohmann::json{ { "skill", skill } });
    }
    if (publish_state)
    {
      publish_state(node, skill);
    }
  }

  void node_exit(const std::string& node, const std::string& status,
                 const std::string& error_code)
  {
    if (logger)
    {
      logger->event("bt.node_exit",
                    status == "FAILURE" ? "ERROR" : "INFO", false, task_id,
                    "", error_code, "", node,
                    nlohmann::json{ { "status", status } });
    }
  }

  void on_retry(const std::string& node, int attempt, int max_retries,
                const std::string& error_code)
  {
    if (logger)
    {
      logger->event("bt.retry", "WARN", false, task_id, "", error_code, "",
                    node, nlohmann::json{ { "attempt", attempt },
                                          { "max_retries", max_retries } });
    }
  }

  void on_fallback(const std::string& node, const std::string& error_code)
  {
    if (logger)
    {
      logger->event("bt.fallback", "WARN", false, task_id, "", error_code, "",
                    node, nlohmann::json{ { "error_code", error_code } });
    }
  }

  void skill_feedback(const std::string& state, const std::string& detail)
  {
    if (!publish_state)
    {
      return;
    }
    std::string node;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      node = current_node_;
    }
    publish_state(node, detail.empty() ? state : state + ": " + detail);
  }

  void set_last_error(const SkillFailure& failure)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_error_ = failure;
  }

  void clear_last_error()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_error_ = SkillFailure{};
  }

  SkillFailure last_error() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_error_;
  }

  std::string current_node() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_node_;
  }

private:
  mutable std::mutex mutex_;
  std::string current_node_;
  SkillFailure last_error_;
};
}  // namespace exp6
