// AlpacaHTTP
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaHTTP.
//
// AlpacaHTTP is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

#pragma once

#include <alpacacore/util/logging.h>

#include <cctype>
#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "../config.h"

namespace alpacahttp::util {

// Initialize logging adapter - connects AlpacaHTTP to AlpacaCore logging
void init_logging(const Config& config);

// Log functions - these use AlpacaCore logging system
void log_debug(const std::string& message);
void log_info(const std::string& message);
void log_warning(const std::string& message);
void log_error(const std::string& message);

// Optional external sink (e.g., stdout logger) layered on top of disk capture.
void set_external_log_sink(alpacacore::logging::LogSink sink);

// Returns the basename of today's daily log file (alpacabridge-YYYY-MM-DD.log).
// Useful for the legacy /management/v1/logs endpoint, which now serves the
// current day's file rather than an in-memory buffer.
std::string current_log_filename();

// Convert AlpacaHTTP LogLevel to AlpacaCore LogLevel
alpacacore::logging::LogLevel convert_log_level(LogLevel level);

// On-disk log file management.
struct LogFileInfo {
    std::string name;        // file basename only (no path)
    std::uint64_t size = 0;  // in bytes
    std::int64_t modified_unix = 0; // last-modified epoch seconds
};

// Configure the directory that on-disk log files are written to. Falls back to a
// user-writable directory if the configured path cannot be opened for writing.
// Returns the directory that was actually selected.
std::string configure_log_directory(const std::string& preferred, bool file_logging_enabled);

// Returns the directory currently used for on-disk logging (empty if disabled).
std::string get_log_directory();

// List the log files currently stored in the log directory.
std::vector<LogFileInfo> list_log_files();

// Per-file ceiling enforced by read_log_file. Shared so callers budgeting
// multi-file reads (the combined log download) account with the same limit.
inline constexpr std::uintmax_t kMaxLogFileReadBytes = 10ull * 1024 * 1024;  // 10 MiB

// Read the contents of a named log file. Throws std::runtime_error on
// validation or I/O failure (including files over kMaxLogFileReadBytes).
// The `name` must be a basename only (no path).
std::string read_log_file(const std::string& name);

// Delete the named log file. If the targeted file is today's active daily
// file, its handle is closed first and the next log line will reopen (and
// recreate) it. Throws std::runtime_error on validation or I/O failure.
void delete_log_file(const std::string& name);

// True if the provided basename matches the alpacabridge log file pattern.
bool is_valid_log_filename(const std::string& name);

// Configure how long daily log files are kept on disk before being auto-deleted.
// `days > 0` enables cleanup; `0` disables it (keep forever). Cleanup runs once
// at configure time and then on every day-rollover inside the file sink.
void set_log_retention_days(int days);

// Rotated parts a day can hold (alpacabridge-YYYY-MM-DD.1.log is the newest).
// A backstop only: the total size cap (set_log_max_total_bytes) is the limit
// that applies in practice, so a night logged at TRACE is not cut at a part
// count (#2422). 999 parts of the default 5 MiB file are about 4.9 GiB a day.
inline constexpr int kMaxRotatedLogFiles = 999;

// Cap one day's log file at `bytes` (0 = unlimited). When the next line would
// not fit, the file is rotated to part .1 (older parts shift up, the part past
// kMaxRotatedLogFiles is deleted) and the line goes to a fresh file. A line is
// never dropped. init_logging applies logging.max_file_size_mb here.
void set_log_max_file_bytes(std::uintmax_t bytes);

// Cap the bytes all log files in the log directory may hold together, across
// days (0 = unlimited; #2422). Over the cap, the oldest files go first: the
// oldest date first and, within a date, its highest part first and its
// current file last; the day being written goes after every other date, even
// one named later (a clock that jumped ahead and came back). The file being
// written is counted but never deleted.
// Enforced after every rotation, at day rollover and by prune_old_log_files()
// (at start-up); with no per-file cap there is no rotation, so only the last
// two apply. init_logging applies logging.max_total_size_mb here.
void set_log_max_total_bytes(std::uintmax_t bytes);

// Delete daily log files whose embedded date is older than retention_days
// before today, unless two logged days are further apart than the retention
// (a clock jump, or a rig left off that long): then the days logged since the
// gap count as if they had followed the last day logged before it, so the
// earlier files stay until that many days of newer logs exist (#2292). Then
// delete the oldest files until the directory fits the total size cap
// (set_log_max_total_bytes). Safe to call repeatedly; each step is a no-op
// when its limit is disabled. Returns the number of files removed by both.
std::size_t prune_old_log_files();

// The one table of log-level spellings (config file, env var, API, runtime
// state): case-insensitive, surrounding whitespace ignored. nullopt for an
// unknown spelling.
std::optional<alpacacore::logging::LogLevel> parse_log_level_name(std::string_view text);

// Trim leading and trailing whitespace; the result views the input.
inline std::string_view trim_view(std::string_view s) {
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) s.remove_prefix(1);
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) s.remove_suffix(1);
    return s;
}

// Persist the currently-active log level so it survives a server restart.
// Stored in config/runtime_state.json relative to cwd; failures are logged at
// warning level but do not throw — callers should never let a save error block
// the user-visible operation that requested it.
void save_runtime_log_level(alpacacore::logging::LogLevel level);

// Sets the active log level and saves it as one step: with two changes at once, the file holds the level that is
// active. The level is set before the save, whose failure is logged as save_runtime_log_level() does.
void change_runtime_log_level(alpacacore::logging::LogLevel level);

// Read the persisted log level, if any. Returns nullopt when the state file
// is missing, unreadable, or contains an unrecognized level.
std::optional<alpacacore::logging::LogLevel> load_runtime_log_level();

#ifdef ALPACAHTTP_ENABLE_TEST_HOOKS
// Test-only (issue #2897): while installed, the file sink reads the time from
// `clock` instead of the system clock, for the date that names today's file,
// the retention cutoff and each line's timestamp. A case steps it across local
// midnight to see the sink start the next day's file. One at a time.
class ScopedLogClockForTest {
public:
    explicit ScopedLogClockForTest(std::function<std::chrono::system_clock::time_point()> clock);
    ~ScopedLogClockForTest();

    ScopedLogClockForTest(const ScopedLogClockForTest&) = delete;
    ScopedLogClockForTest& operator=(const ScopedLogClockForTest&) = delete;
};
#endif  // ALPACAHTTP_ENABLE_TEST_HOOKS

} // namespace alpacahttp::util
