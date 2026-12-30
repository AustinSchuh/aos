#include "frc/logs/log_ledger.h"

#include <filesystem>
#include <fstream>
#include <string>

#include "gtest/gtest.h"
#include "nlohmann/json.hpp"

#include "aos/testing/tmpdir.h"

namespace frc::logs::testing {

namespace fs = std::filesystem;

class LogLedgerTest : public ::testing::Test {
 protected:
  LogLedgerTest() : dir_(fs::path(aos::testing::TestTmpDir()) / "ledger") {
    fs::remove_all(dir_);
    fs::create_directories(dir_);
  }

  nlohmann::json Read(const fs::path &path) {
    std::ifstream file(path);
    EXPECT_TRUE(file.good()) << path;
    return nlohmann::json::parse(file, nullptr, /*allow_exceptions=*/false);
  }

  void WriteFile(const fs::path &path, std::string_view contents) {
    fs::create_directories(path.parent_path());
    std::ofstream(path) << contents;
  }

  const fs::path dir_;
};

// A log that starts, is named for its match, and closes has an entry of the
// same name in each folder, and the finished one has its files.
TEST_F(LogLedgerTest, FollowsALogFromStartToFinish) {
  const std::string start = "image_log-060_2026-03-14_10-02-11";
  const std::string name = start + "-MOSE-e11";

  // image_logger's names have a doubled and a trailing slash.
  ASSERT_TRUE(WriteExpectedLog(dir_.string() + "//" + start + "/"));
  EXPECT_EQ(Read(dir_ / "expected" / (start + ".json"))["log"], start);
  EXPECT_FALSE(fs::exists(dir_ / "finished"));

  ASSERT_TRUE(RenameExpectedLog(dir_.string() + "/" + start,
                                dir_.string() + "/" + name + "/"));
  EXPECT_FALSE(fs::exists(dir_ / "expected" / (start + ".json")));
  EXPECT_TRUE(fs::exists(dir_ / "expected" / (name + ".json")));

  WriteFile(dir_ / name / "b.bfbs", "12345");
  WriteFile(dir_ / name / "orin" / "a.bfbs", "123");
  ASSERT_TRUE(WriteFinishedLog(
      dir_.string() + "/" + name + "/",
      {.seconds = 12.5,
       .alliance = "red",
       .channels = {{"/camera0", "frc.vision.CameraImage", 60}}}));
  const nlohmann::json finished = Read(dir_ / "finished" / (name + ".json"));
  EXPECT_EQ(finished["log"], name);
  EXPECT_EQ(finished["files"],
            nlohmann::json::parse(R"([{"path": "b.bfbs", "size": 5},
                                      {"path": "orin/a.bfbs", "size": 3}])"));

  EXPECT_EQ(finished["seconds"], 12.5);
  EXPECT_EQ(finished["alliance"], "red");
  EXPECT_EQ(finished["channels"], nlohmann::json::parse(R"([
      {"name": "/camera0", "type": "frc.vision.CameraImage", "count": 60}])"));

  // Nothing half-written is left.
  for (const fs::directory_entry &entry :
       fs::recursive_directory_iterator(dir_)) {
    EXPECT_NE(entry.path().extension(), ".tmp") << entry.path();
  }
}

// Nothing here may stop the logger.
TEST_F(LogLedgerTest, FailsWithoutDying) {
  EXPECT_FALSE(WriteFinishedLog((dir_ / "image_log-001_x").string()));
  EXPECT_FALSE(RenameExpectedLog((dir_ / "image_log-001_x").string(),
                                 (dir_ / "image_log-001_y").string()));
  WriteFile(dir_ / "expected", "a file where the folder goes");
  EXPECT_FALSE(WriteExpectedLog((dir_ / "image_log-001_x").string()));
}

}  // namespace frc::logs::testing
