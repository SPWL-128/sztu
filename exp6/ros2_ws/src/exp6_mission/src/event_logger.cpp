#include "exp6_mission/event_logger.hpp"

#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace exp6
{
namespace
{
constexpr std::size_t kMaxEventBytes = 4096;
}

EventLogger::EventLogger(std::string run_id, std::string robot_id,
                         std::string node, std::string logs_dir,
                         std::function<double()> sim_time,
                         std::string test_id, std::string case_name, int seed,
                         std::string git_commit, std::string config_hash)
  : run_id_(std::move(run_id))
  , robot_id_(std::move(robot_id))
  , node_(std::move(node))
  , test_id_(std::move(test_id))
  , case_name_(std::move(case_name))
  , git_commit_(std::move(git_commit))
  , config_hash_(std::move(config_hash))
  , seed_(seed)
  , sim_time_(std::move(sim_time))
{
  if (logs_dir.empty())
  {
    logs_dir = "logs";
  }
  const std::string subdir = robot_id_ == "fleet" ? "fleet" : robot_id_;
  const std::filesystem::path directory =
      std::filesystem::path(logs_dir) / run_id_ / subdir;
  std::filesystem::create_directories(directory);
  const std::filesystem::path path = directory / (node_ + ".jsonl");
  file_ = std::fopen(path.c_str(), "a");
  if (file_ == nullptr)
  {
    throw std::runtime_error("cannot open event log: " + path.string());
  }
}

EventLogger::~EventLogger()
{
  close();
}

std::string EventLogger::wall_time() const
{
  const auto now = std::chrono::system_clock::now();
  const std::time_t seconds = std::chrono::system_clock::to_time_t(now);
  const auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(
                          now.time_since_epoch()) %
                      1000;
  std::tm local_tm{};
  localtime_r(&seconds, &local_tm);
  char base[32]{};
  std::strftime(base, sizeof(base), "%Y-%m-%dT%H:%M:%S", &local_tm);
  char zone[8]{};
  std::strftime(zone, sizeof(zone), "%z", &local_tm);
  std::string offset(zone);
  if (offset.size() == 5)
  {
    offset = offset.substr(0, 3) + ":" + offset.substr(3);
  }
  std::ostringstream stream;
  stream << base << "." << std::setw(3) << std::setfill('0')
         << millis.count() << offset;
  return stream.str();
}

std::string EventLogger::event(const std::string& event_name,
                               const std::string& level, bool critical,
                               const std::string& task_id,
                               const std::string& entity_id,
                               const std::string& error_code,
                               const std::string& state_from,
                               const std::string& state_to,
                               const nlohmann::json& data)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (closed_)
  {
    return {};
  }
  node_seq_ += 1;
  std::ostringstream event_id;
  event_id << run_id_ << "-" << node_ << "-" << std::setw(4)
           << std::setfill('0') << node_seq_;

  nlohmann::json record;
  record["schema_version"] = 2;
  record["event_id"] = event_id.str();
  record["node_seq"] = node_seq_;
  record["run_id"] = run_id_;
  record["sim_time"] = sim_time_ ? sim_time_() : 0.0;
  record["wall_time"] = wall_time();
  record["robot_id"] = robot_id_;
  record["node"] = node_;
  record["task_id"] = task_id;
  record["event"] = event_name;
  record["level"] = level;
  record["critical"] = critical;
  record["source"] = "system";
  if (!test_id_.empty())
  {
    record["test_id"] = test_id_;
  }
  if (!case_name_.empty())
  {
    record["case"] = case_name_;
  }
  if (seed_ >= 0)
  {
    record["seed"] = seed_;
  }
  if (!config_hash_.empty())
  {
    record["config_hash"] = config_hash_;
  }
  if (!git_commit_.empty())
  {
    record["git_commit"] = git_commit_;
  }
  if (!entity_id.empty())
  {
    record["entity_id"] = entity_id;
  }
  if (!error_code.empty())
  {
    record["error_code"] = error_code;
  }
  if (!state_from.empty())
  {
    record["state_from"] = state_from;
  }
  if (!state_to.empty())
  {
    record["state_to"] = state_to;
  }
  if (!data.is_null() && !data.empty())
  {
    record["data"] = data;
  }

  std::string payload =
      record.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
  if (payload.size() > kMaxEventBytes)
  {
    nlohmann::json keys = nlohmann::json::array();
    if (data.is_object())
    {
      std::vector<std::string> names;
      for (auto it = data.begin(); it != data.end(); ++it)
      {
        names.push_back(it.key());
      }
      std::sort(names.begin(), names.end());
      keys = names;
    }
    record["data"] = { { "truncated", true }, { "keys", keys } };
    payload =
        record.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
  }

  if (file_ != nullptr)
  {
    std::fwrite(payload.data(), 1, payload.size(), file_);
    std::fputc('\n', file_);
    if (critical)
    {
      std::fflush(file_);
      fsync(fileno(file_));
    }
  }
  return event_id.str();
}

void EventLogger::close()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_)
    {
      return;
    }
  }
  event("log.flush", "INFO", true, "", "", "", "", "",
        nlohmann::json{ { "dropped", 0 } });
  std::lock_guard<std::mutex> lock(mutex_);
  if (closed_)
  {
    return;
  }
  if (file_ != nullptr)
  {
    std::fflush(file_);
    fsync(fileno(file_));
    std::fclose(file_);
    file_ = nullptr;
  }
  closed_ = true;
}
}  // namespace exp6
