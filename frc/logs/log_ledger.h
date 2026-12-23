#ifndef FRC_LOGS_LOG_LEDGER_H_
#define FRC_LOGS_LOG_LEDGER_H_

// Which logs a logger was expected to write, and which it finished, as two
// folders beside the logs with matching file names:
//
//   logs/image_log-060_<date>/               the log
//   logs/expected/image_log-060_<date>.json  written when the log starts
//   logs/finished/image_log-060_<date>.json  written once it's closed, with
//                                            every file in it and its size
//
// A log in expected/ and not in finished/ was cut off: the logger crashed, or
// the robot lost power.  robot_server (aos/network/robot_server/logs.rs) reads
// both, and adds expected/missing-<date>.json when the robot was enabled with
// nothing logging.
//
// Nothing here is fatal: a logger that can't write these still logs.  Each
// returns false, having logged why, if it couldn't.

#include <string_view>

namespace frc::logs {

// `log_path` is the log's folder, with or without a trailing slash.

// Call just before the log starts.
bool WriteExpectedLog(std::string_view log_path);

// Call when the log's folder is renamed.
bool RenameExpectedLog(std::string_view old_log_path,
                       std::string_view new_log_path);

// Call once every file in the log is closed.
bool WriteFinishedLog(std::string_view log_path);

}  // namespace frc::logs

#endif  // FRC_LOGS_LOG_LEDGER_H_
