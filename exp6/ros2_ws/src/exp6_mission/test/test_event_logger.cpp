#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <string>

#include <nlohmann/json.hpp>

#include "exp6_mission/event_logger.hpp"

namespace
{
std::filesystem::path make_temp_dir()
{
  const auto path = std::filesystem::temp_directory_path() /
                    ("exp6_event_logger_test_" +
                     std::to_string(::getpid()));
  std::filesystem::remove_all(path);
  return path;
}
}  // namespace

TEST(EventLogger, WritesSchemaV2Record)
{
  const auto root = make_temp_dir();
  {
    exp6::EventLogger logger(
        "run1", "robot1", "exp6_mission", root.string(),
        []() { return 12.5; }, "test1", "demo", 7, "abc123", "cfg");
    logger.event("task.assigned", "INFO", true, "task1", "cube_red", "", "",
                 "", nlohmann::json{ { "color", "red" } });
    logger.close();
  }
  const auto path =
      root / "run1" / "robot1" / "exp6_mission.jsonl";
  ASSERT_TRUE(std::filesystem::exists(path));
  std::ifstream stream(path);
  std::string line;
  ASSERT_TRUE(std::getline(stream, line));
  const auto record = nlohmann::json::parse(line);
  EXPECT_EQ(record["schema_version"], 2);
  EXPECT_EQ(record["run_id"], "run1");
  EXPECT_EQ(record["robot_id"], "robot1");
  EXPECT_EQ(record["node"], "exp6_mission");
  EXPECT_EQ(record["task_id"], "task1");
  EXPECT_EQ(record["event"], "task.assigned");
  EXPECT_EQ(record["level"], "INFO");
  EXPECT_TRUE(record["critical"]);
  EXPECT_EQ(record["sim_time"], 12.5);
  EXPECT_EQ(record["seed"], 7);
  EXPECT_EQ(record["git_commit"], "abc123");
  EXPECT_EQ(record["config_hash"], "cfg");
  EXPECT_EQ(record["data"]["color"], "red");
  EXPECT_FALSE(record["wall_time"].get<std::string>().empty());

  std::string flush_line;
  while (std::getline(stream, line))
  {
    flush_line = line;
  }
  EXPECT_EQ(nlohmann::json::parse(flush_line)["event"], "log.flush");
  std::filesystem::remove_all(root);
}

TEST(EventLogger, TruncatesOversizedData)
{
  const auto root = make_temp_dir();
  {
    exp6::EventLogger logger(
        "run2", "robot1", "exp6_mission", root.string(),
        []() { return 1.0; });
    logger.event("perception.detections", "INFO", false, "t", "", "", "", "",
                 nlohmann::json{ { "blob", std::string(6000, 'x') } });
    logger.close();
  }
  const auto path =
      root / "run2" / "robot1" / "exp6_mission.jsonl";
  std::ifstream stream(path);
  std::string line;
  ASSERT_TRUE(std::getline(stream, line));
  const auto record = nlohmann::json::parse(line);
  EXPECT_TRUE(record["data"]["truncated"]);
  EXPECT_EQ(record["data"]["keys"][0], "blob");
  std::filesystem::remove_all(root);
}
