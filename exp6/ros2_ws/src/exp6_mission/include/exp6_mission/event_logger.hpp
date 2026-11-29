#pragma once

#include <cstdio>
#include <functional>
#include <mutex>
#include <string>

#include <nlohmann/json.hpp>

namespace exp6
{
class EventLogger
{
public:
  EventLogger(std::string run_id, std::string robot_id, std::string node,
              std::string logs_dir, std::function<double()> sim_time,
              std::string test_id = "", std::string case_name = "",
              int seed = -1, std::string git_commit = "",
              std::string config_hash = "");
  ~EventLogger();

  EventLogger(const EventLogger&) = delete;
  EventLogger& operator=(const EventLogger&) = delete;

  std::string event(const std::string& event_name,
                    const std::string& level = "INFO",
                    bool critical = false,
                    const std::string& task_id = "",
                    const std::string& entity_id = "",
                    const std::string& error_code = "",
                    const std::string& state_from = "",
                    const std::string& state_to = "",
                    const nlohmann::json& data = nlohmann::json());

  void close();

private:
  std::string wall_time() const;

  std::string run_id_;
  std::string robot_id_;
  std::string node_;
  std::string test_id_;
  std::string case_name_;
  std::string git_commit_;
  std::string config_hash_;
  int seed_{ -1 };
  std::function<double()> sim_time_;
  std::FILE* file_{ nullptr };
  std::mutex mutex_;
  long node_seq_{ 0 };
  bool closed_{ false };
};
}  // namespace exp6
