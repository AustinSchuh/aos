#include "frc/logs/log_ledger.h"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "absl/log/absl_log.h"
#include "absl/strings/str_cat.h"
#include "absl/time/clock.h"
#include "absl/time/time.h"
#include "nlohmann/json.hpp"

namespace frc::logs {
namespace {

namespace fs = std::filesystem;

// The log's folder without a trailing slash, so filename() is its name.
fs::path LogFolder(std::string_view log_path) {
  while (log_path.size() > 1 && log_path.back() == '/') {
    log_path.remove_suffix(1);
  }
  return fs::path(std::string(log_path)).lexically_normal();
}

// The entry for the log at `log` in `ledger`: "expected" or "finished".
fs::path EntryPath(const fs::path &log, std::string_view ledger) {
  return log.parent_path() / std::string(ledger) /
         absl::StrCat(log.filename().string(), ".json");
}

std::string Now() {
  return absl::FormatTime(absl::RFC3339_full, absl::Now(), absl::UTCTimeZone());
}

bool Sync(const fs::path &path) {
  const int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC);
  if (fd == -1) return false;
  const bool synced = fsync(fd) == 0;
  close(fd);
  return synced;
}

// Writes `entry` so that after losing power it's either all there or not there.
bool WriteEntry(const fs::path &path, const nlohmann::json &entry) {
  std::error_code ec;
  if (fs::create_directories(path.parent_path(), ec)) {
    Sync(path.parent_path().parent_path());
  }
  if (ec) {
    ABSL_LOG(ERROR) << "Can't make " << path.parent_path() << ": "
                    << ec.message();
    return false;
  }

  const std::string contents =
      entry.dump(2, ' ', false, nlohmann::json::error_handler_t::replace) +
      "\n";
  const std::string tmp = path.string() + ".tmp";
  const int fd =
      open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
  if (fd == -1) {
    ABSL_PLOG(ERROR) << "Can't write " << tmp;
    return false;
  }
  bool ok = true;
  for (size_t written = 0; ok && written < contents.size();) {
    const ssize_t result =
        write(fd, contents.data() + written, contents.size() - written);
    if (result > 0) {
      written += result;
    } else if (result == 0 || errno != EINTR) {
      ok = false;
    }
  }
  ok = ok && fsync(fd) == 0;
  ok = (close(fd) == 0) && ok;
  if (!ok || rename(tmp.c_str(), path.c_str()) != 0) {
    ABSL_PLOG(ERROR) << "Can't write " << path;
    unlink(tmp.c_str());
    return false;
  }
  Sync(path.parent_path());
  return true;
}

}  // namespace

bool WriteExpectedLog(std::string_view log_path) {
  const fs::path log = LogFolder(log_path);
  return WriteEntry(EntryPath(log, "expected"),
                    {{"log", log.filename().string()}, {"started", Now()}});
}

bool RenameExpectedLog(std::string_view old_log_path,
                       std::string_view new_log_path) {
  const fs::path old_log = LogFolder(old_log_path);
  const fs::path new_log = LogFolder(new_log_path);
  if (old_log == new_log) return true;
  // The file's name is what says which log it is.
  const fs::path new_entry = EntryPath(new_log, "expected");
  std::error_code ec;
  fs::rename(EntryPath(old_log, "expected"), new_entry, ec);
  if (ec) {
    ABSL_LOG(ERROR) << "Can't rename " << EntryPath(old_log, "expected")
                    << " to " << new_entry << ": " << ec.message();
    return false;
  }
  Sync(new_entry.parent_path());
  return true;
}

bool WriteFinishedLog(std::string_view log_path, const LogContents &contents) {
  const fs::path log = LogFolder(log_path);
  std::vector<std::pair<std::string, uint64_t>> files;
  std::error_code ec;
  fs::recursive_directory_iterator it(log, ec);
  for (; !ec && it != fs::recursive_directory_iterator(); it.increment(ec)) {
    if (!it->is_regular_file(ec) || ec) continue;
    const uint64_t size = it->file_size(ec);
    if (ec) break;
    files.emplace_back(it->path().lexically_relative(log).generic_string(),
                       size);
  }
  if (ec) {
    ABSL_LOG(ERROR) << "Can't list " << log << ": " << ec.message();
    return false;
  }
  std::sort(files.begin(), files.end());

  nlohmann::json list = nlohmann::json::array();
  for (const auto &[path, size] : files) {
    list.push_back({{"path", path}, {"size", size}});
  }
  nlohmann::json channels = nlohmann::json::array();
  for (const LogContents::Channel &channel : contents.channels) {
    channels.push_back({{"name", channel.name},
                        {"type", channel.type},
                        {"count", channel.count}});
  }
  return WriteEntry(EntryPath(log, "finished"),
                    {{"log", log.filename().string()},
                     {"finished", Now()},
                     {"seconds", contents.seconds},
                     {"alliance", contents.alliance},
                     {"channels", std::move(channels)},
                     {"files", std::move(list)}});
}

}  // namespace frc::logs
