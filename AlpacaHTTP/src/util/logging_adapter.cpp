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

#include <alpacacore/util/atomic_file.h>
#include <alpacacore/util/logging.h>
#include <alpacahttp/config.h>
#include <alpacahttp/util/logging_adapter.h>
#include <pwd.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

namespace alpacahttp::util {

namespace {
    std::mutex g_sink_mutex;
    alpacacore::logging::LogSink g_external_sink;

    // File-sink state
    std::mutex g_file_mutex;
    std::filesystem::path g_log_directory;
    std::ofstream g_log_file;
    std::string g_log_file_name;  // basename currently being written to
    std::string g_log_file_date;  // YYYY-MM-DD of currently-open file
    bool g_file_logging_enabled = false;
    int g_log_retention_days = 0;  // 0 = forever
    std::uintmax_t g_log_max_file_bytes = 0;  // 0 = unlimited
    std::uintmax_t g_log_file_bytes = 0;      // size of the open file: at open plus bytes written
    std::uintmax_t g_log_max_total_bytes = 0;  // all log files together; 0 = unlimited

    // A day's file, or one of its rotated parts (.1 newest .. .kMaxRotatedLogFiles).
    static_assert(kMaxRotatedLogFiles >= 1 && kMaxRotatedLogFiles <= 999, "part numbers are one to three digits");
    const std::regex kLogFilenameRegex(R"(^alpacabridge-(\d{4})-(\d{2})-(\d{2})(\.[1-9]\d{0,2})?\.log$)");

    // The part number of a valid log file name: 0 for a day's current file
    // (alpacabridge-YYYY-MM-DD.log), N for its part alpacabridge-YYYY-MM-DD.N.log.
    int log_part_number(const std::string& name) {
        return name.size() > 27 ? std::stoi(name.substr(24, name.size() - 28)) : 0;
    }

    // The YYYY-MM-DD a valid log file name carries.
    std::string log_file_date(const std::string& name) { return name.substr(13, 10); }

    const char* level_to_string(alpacacore::logging::LogLevel level) {
        switch (level) {
            case alpacacore::logging::LogLevel::Trace: return "TRACE";
            case alpacacore::logging::LogLevel::Debug: return "DEBUG";
            case alpacacore::logging::LogLevel::Info: return "INFO";
            case alpacacore::logging::LogLevel::Warn: return "WARN";
            case alpacacore::logging::LogLevel::Error: return "ERROR";
            case alpacacore::logging::LogLevel::Critical: return "CRITICAL";
            default: return "UNKNOWN";
        }
    }

#ifdef ALPACAHTTP_ENABLE_TEST_HOOKS
    std::mutex g_clock_mutex;
    std::function<std::chrono::system_clock::time_point()> g_clock_for_test;
#endif

    // The time the file sink goes by: the system clock, or a test's (ScopedLogClockForTest).
    std::chrono::system_clock::time_point log_now() {
#ifdef ALPACAHTTP_ENABLE_TEST_HOOKS
        std::lock_guard<std::mutex> lock(g_clock_mutex);
        if (g_clock_for_test) return g_clock_for_test();
#endif
        return std::chrono::system_clock::now();
    }

    std::string current_local_date() {
        auto now = log_now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        std::tm tm_buf{};
        localtime_r(&time_t, &tm_buf);
        std::ostringstream stream;
        stream << std::put_time(&tm_buf, "%Y-%m-%d");
        return stream.str();
    }

    std::string format_log_line(alpacacore::logging::LogLevel level,
                                std::string_view component,
                                std::string_view message) {
        auto now = log_now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            now.time_since_epoch()) % 1000;

        std::tm tm_buf{};
        localtime_r(&time_t, &tm_buf);

        std::ostringstream stream;
        stream << std::put_time(&tm_buf, "%Y-%m-%d %H:%M:%S")
               << "." << std::setfill('0') << std::setw(3) << ms.count()
               << " [" << level_to_string(level) << "] "
               << "[" << component << "] "
               << message;
        return stream.str();
    }

    // Try to use the directory at `path` for log writes. Returns true if the
    // directory now exists and a probe file could be opened for append.
    bool try_use_directory(const std::filesystem::path& path) {
        std::error_code ec;
        std::filesystem::create_directories(path, ec);
        if (ec && !std::filesystem::exists(path)) {
            return false;
        }
        const auto probe = path / ".alpacabridge-write-test";
        std::ofstream test(probe, std::ios::app);
        if (!test.is_open()) {
            return false;
        }
        test.close();
        std::error_code remove_ec;
        std::filesystem::remove(probe, remove_ec);
        return true;
    }

    std::filesystem::path user_state_fallback_directory() {
        const char* xdg = std::getenv("XDG_STATE_HOME");
        if (xdg && *xdg) {
            return std::filesystem::path(xdg) / "AlpacaBridge" / "logs";
        }
        const char* home = std::getenv("HOME");
        if (!home || !*home) {
            if (auto* pw = getpwuid(getuid())) {
                home = pw->pw_dir;
            }
        }
        if (home && *home) {
            return std::filesystem::path(home) / ".local" / "state" / "AlpacaBridge" / "logs";
        }
        return std::filesystem::path("/tmp") / "AlpacaBridge" / "logs";
    }

    // Caller must hold g_file_mutex, with g_log_directory set (write_to_file
    // returns before calling it without one; configure_log_directory sets it).
    void open_log_file_for_today_locked() {
        const std::string date = current_local_date();
        const std::string name = "alpacabridge-" + date + ".log";
        const auto path = g_log_directory / name;

        // Called with no file open, or with the previous day's file open: the
        // date moved on since it was opened.
        if (g_log_file.is_open()) {
            g_log_file.close();
        }
        g_log_file.open(path, std::ios::app);
        if (g_log_file.is_open()) {
            g_log_file_name = name;
            g_log_file_date = date;
            std::error_code size_ec;
            const auto size = std::filesystem::file_size(path, size_ec);
            g_log_file_bytes = size_ec ? 0 : size;
        } else {
            g_log_file_name.clear();
            g_log_file_date.clear();
        }
    }

    // A YYYY-MM-DD date as days since the epoch, or nullopt for a string that is not one.
    std::optional<std::chrono::sys_days> parse_log_date(const std::string& text) {
        int y = 0;
        unsigned m = 0;
        unsigned d = 0;
        if (text.size() != 10 || std::sscanf(text.c_str(), "%4d-%2u-%2u", &y, &m, &d) != 3) return std::nullopt;
        const std::chrono::year_month_day ymd{std::chrono::year{y}, std::chrono::month{m}, std::chrono::day{d}};
        if (!ymd.ok()) return std::nullopt;
        return std::chrono::sys_days{ymd};
    }

    std::string format_log_date(std::chrono::sys_days day) {
        const std::chrono::year_month_day ymd{day};
        char buf[16];
        std::snprintf(buf, sizeof(buf), "%04d-%02u-%02u", static_cast<int>(ymd.year()),
                      static_cast<unsigned>(ymd.month()), static_cast<unsigned>(ymd.day()));
        return buf;
    }

    // Cutoff date (YYYY-MM-DD) for retention: files with an embedded date strictly less than it are eligible for
    // deletion. retention=0 returns an empty string and disables pruning.
    //
    // The cutoff counts back from today, unless the logs show a clock jump (#2292): a gap between two logged days
    // longer than the retention itself. A clock set years ahead (a client's far-future synctime) would otherwise
    // make every log kept before the jump look older than the retention and delete it all at the first rollover.
    // Across such a gap the days logged since the jump count as if they had followed the last day logged before
    // it, so the history before the jump stays until that many days of newer logs exist. In normal running no gap
    // is that long and the anchor is today. @p earlier_days: the dates of the dated files before today.
    // The caller checked that retention is on (g_log_retention_days > 0).
    std::string retention_cutoff_locked(std::vector<std::chrono::sys_days> earlier_days) {
        const auto today = parse_log_date(current_local_date());
        if (!today) return "";
        auto anchor = *today;
        std::sort(earlier_days.begin(), earlier_days.end(), std::greater<>());
        const std::chrono::days retention{g_log_retention_days};
        auto newer = *today;  // walking back from today over the logged days
        for (const auto day : earlier_days) {
            if (newer - day > retention) {
                // The jump lies between `day` (the last day logged before it) and `newer` (the first after it).
                anchor = day + std::chrono::days{1} + (*today - newer);
                break;
            }
            newer = day;
        }
        return format_log_date(anchor - retention);
    }

    std::size_t prune_old_files_locked() {
        if (g_log_directory.empty() || g_log_retention_days <= 0) {
            return 0;
        }
        // The dates of the dated files before today, which place the cutoff's anchor.
        std::vector<std::chrono::sys_days> earlier_days;
        {
            std::error_code scan_ec;
            const std::string today = current_local_date();
            for (const auto& entry : std::filesystem::directory_iterator(g_log_directory, scan_ec)) {
                if (scan_ec) break;
                const std::string name = entry.path().filename().string();
                if (!std::regex_match(name, kLogFilenameRegex)) continue;
                const auto day = parse_log_date(name.substr(13, 10));
                if (!day || name.substr(13, 10) >= today) continue;
                earlier_days.push_back(*day);
            }
        }
        // Empty only if today's date does not parse; every name then compares
        // newer than the cutoff and nothing is removed.
        const std::string cutoff = retention_cutoff_locked(std::move(earlier_days));
        std::error_code ec;
        if (!std::filesystem::is_directory(g_log_directory, ec)) {
            return 0;
        }
        std::size_t removed = 0;
        for (const auto& entry : std::filesystem::directory_iterator(g_log_directory, ec)) {
            if (ec) break;
            if (!entry.is_regular_file()) continue;
            const std::string name = entry.path().filename().string();
            std::smatch match;
            if (!std::regex_match(name, match, kLogFilenameRegex)) continue;
            // File's date is the YYYY-MM-DD captured by group 1..3 — but the
            // entire YYYY-MM-DD substring is the chars after "alpacabridge-"
            // and before ".log". Extract and compare lexicographically.
            const std::string file_date = name.substr(13, 10);  // YYYY-MM-DD
            if (file_date >= cutoff) continue;
            if (g_log_file_name == name) continue;  // never prune today's file
            std::error_code rm_ec;
            if (std::filesystem::remove(entry.path(), rm_ec)) {
                ++removed;
            }
        }
        return removed;
    }

    // Delete the oldest log files until all of them together fit
    // g_log_max_total_bytes (#2422). Oldest first: the oldest date first and,
    // within a date, its highest part first and its current file (part 0) last,
    // the reverse of list_log_files() while the day being written is the newest
    // date (see below). Retention by total size rather than per
    // day keeps a night that crosses midnight whole: the evening's parts are
    // only deleted once everything older is gone. The open file is counted
    // through g_log_file_bytes and never deleted, even when it alone is over
    // the cap. Returns the number of files removed; no-op when the cap is 0.
    //
    // Ordering is by the date in the name, as for retention, except that the
    // day being written (g_log_file_date) always goes last: whatever dates the
    // other files carry, the lines being written now are the newest. A file
    // dated after today (the clock jumped ahead once, then came back) or a boot
    // with a clock behind the files on disk would otherwise make every rotation
    // delete the session's own part .1 while the other-dated files stayed for
    // good. mtime would come from the same wrong clock, so it would not help.
    //
    // Caller holds g_file_mutex; nothing here logs (the deadlock note in
    // configure_log_directory), and only error_code overloads are used: this
    // runs inside the log sink, where an exception would reach every caller.
    std::size_t prune_to_total_size_locked() {
        if (g_log_directory.empty() || g_log_max_total_bytes == 0) {
            return 0;
        }
        struct Candidate {
            std::string date;
            int part = 0;
            std::uintmax_t size = 0;
            std::filesystem::path path;
        };
        std::vector<Candidate> files;
        std::uintmax_t total = g_log_file_name.empty() ? 0 : g_log_file_bytes;
        std::error_code ec;
        for (std::filesystem::directory_iterator it(g_log_directory, ec), end; !ec && it != end; it.increment(ec)) {
            const auto& entry = *it;
            std::error_code type_ec;
            if (!entry.is_regular_file(type_ec)) continue;
            const std::string name = entry.path().filename().string();
            if (!std::regex_match(name, kLogFilenameRegex)) continue;
            if (name == g_log_file_name) continue;  // counted through g_log_file_bytes
            std::error_code size_ec;
            const auto size = entry.file_size(size_ec);
            if (size_ec) continue;
            files.push_back({log_file_date(name), log_part_number(name), size, entry.path()});
            total += size;
        }
        if (total <= g_log_max_total_bytes) {
            return 0;
        }
        const std::string& writing = g_log_file_date;  // empty when no file is open
        std::sort(files.begin(), files.end(), [&writing](const Candidate& a, const Candidate& b) {
            const bool a_writing = a.date == writing;
            const bool b_writing = b.date == writing;
            if (a_writing != b_writing) return b_writing;
            return a.date != b.date ? a.date < b.date : a.part > b.part;
        });
        std::size_t removed = 0;
        for (const auto& file : files) {
            if (total <= g_log_max_total_bytes) break;
            std::error_code rm_ec;
            if (std::filesystem::remove(file.path, rm_ec)) {
                total -= file.size;
                ++removed;
            }
        }
        return removed;
    }

    // The full file becomes part .1, older parts shift up one and the part past
    // kMaxRotatedLogFiles is deleted; a fresh file is opened, then the total
    // size cap is applied. Only the parts up to the first missing number move,
    // so a rotation renames as many files as the day has, never into an
    // existing part, and a gap (a part deleted from the web viewer) absorbs
    // the shift. A failed rename leaves the file in place and logging carries
    // on in it (never dropped). Caller holds g_file_mutex with the file open.
    void rotate_log_file_locked() {
        const auto part = [](int n) {
            return g_log_directory / ("alpacabridge-" + g_log_file_date + "." + std::to_string(n) + ".log");
        };
        const auto path = g_log_directory / g_log_file_name;
        g_log_file.close();
        std::error_code ec;
        int top = 0;  // parts .1 .. .top all exist
        while (top < kMaxRotatedLogFiles && std::filesystem::exists(part(top + 1), ec)) {
            ++top;
        }
        if (top == kMaxRotatedLogFiles) {
            std::filesystem::remove(part(kMaxRotatedLogFiles), ec);
            --top;
        }
        for (int n = top; n >= 1; --n) {
            std::filesystem::rename(part(n), part(n + 1), ec);
        }
        std::filesystem::rename(path, part(1), ec);
        g_log_file.open(path, std::ios::app);
        std::error_code size_ec;
        const auto size = std::filesystem::file_size(path, size_ec);
        g_log_file_bytes = size_ec ? 0 : size;
        prune_to_total_size_locked();
    }

    void write_to_file(const std::string& line) {
        std::lock_guard<std::mutex> lock(g_file_mutex);
        if (!g_file_logging_enabled || g_log_directory.empty()) {
            return;
        }
        const std::string today = current_local_date();
        const bool day_changed = (g_log_file_date != today);
        if (!g_log_file.is_open() || day_changed) {
            open_log_file_for_today_locked();
            if (day_changed) {
                // Take the opportunity to retire files past retention or over the total cap.
                prune_old_files_locked();
                prune_to_total_size_locked();
            }
        }
        if (!g_log_file.is_open()) {
            return;
        }
        const std::string text = line + '\n';
        // A line that would cross the cap starts a fresh file; a line longer
        // than the cap is still written, alone in its file.
        if (g_log_max_file_bytes > 0 && g_log_file_bytes > 0 && g_log_file_bytes + text.size() > g_log_max_file_bytes) {
            rotate_log_file_locked();
            if (!g_log_file.is_open()) {
                return;
            }
        }
        g_log_file << text;
        g_log_file.flush();
        g_log_file_bytes += text.size();
    }

    void log_sink(alpacacore::logging::LogLevel level,
                  std::string_view component,
                  std::string_view message) {
        const std::string line = format_log_line(level, component, message);
        {
            std::lock_guard<std::mutex> lock(g_sink_mutex);
            if (g_external_sink) {
                g_external_sink(level, component, message);
            } else {
                std::cerr << line << std::endl;
            }
        }
        write_to_file(line);
    }
}

alpacacore::logging::LogLevel convert_log_level(LogLevel level) {
    switch (level) {
        case LogLevel::DEBUG: return alpacacore::logging::LogLevel::Debug;
        case LogLevel::INFO: return alpacacore::logging::LogLevel::Info;
        case LogLevel::WARNING: return alpacacore::logging::LogLevel::Warn;
        case LogLevel::ERROR: return alpacacore::logging::LogLevel::Error;
        default: return alpacacore::logging::LogLevel::Info;
    }
}

std::string configure_log_directory(const std::string& preferred, bool file_logging_enabled) {
    // We must NOT call log_warning while holding g_file_mutex: log_warning
    // routes through log_sink -> write_to_file, which re-acquires the same
    // mutex on the same thread and self-deadlocks on a non-recursive
    // std::mutex (manifests as a futex_wait hang during startup whenever
    // the preferred log directory is unwritable). Capture any warning
    // message into a local string under the lock, release, then emit.
    std::string pending_warning;
    std::string result;
    {
        std::lock_guard<std::mutex> lock(g_file_mutex);

        if (g_log_file.is_open()) {
            g_log_file.close();
        }
        g_log_file_name.clear();
        g_log_file_date.clear();
        g_log_directory.clear();
        g_file_logging_enabled = false;

        if (!file_logging_enabled) {
            return "";
        }

        std::filesystem::path chosen;
        if (!preferred.empty() && try_use_directory(preferred)) {
            chosen = preferred;
        } else {
            const auto fallback = user_state_fallback_directory();
            if (try_use_directory(fallback)) {
                chosen = fallback;
                pending_warning = "Log directory '" + preferred +
                                  "' not writable; using fallback '" +
                                  fallback.string() + "'";
            } else {
                pending_warning = "No writable log directory available; "
                                  "file logging disabled";
            }
        }

        if (!chosen.empty()) {
            g_log_directory = chosen;
            g_file_logging_enabled = true;
            open_log_file_for_today_locked();
            result = g_log_directory.string();
        }
    }
    if (!pending_warning.empty()) {
        log_warning(pending_warning);
    }
    return result;
}

std::string get_log_directory() {
    std::lock_guard<std::mutex> lock(g_file_mutex);
    if (!g_file_logging_enabled) {
        return "";
    }
    return g_log_directory.string();
}

bool is_valid_log_filename(const std::string& name) {
    if (name.empty() || name.size() > 64) {
        return false;
    }
    return std::regex_match(name, kLogFilenameRegex);
}

std::vector<LogFileInfo> list_log_files() {
    std::vector<LogFileInfo> result;
    std::filesystem::path directory;
    {
        std::lock_guard<std::mutex> lock(g_file_mutex);
        directory = g_log_directory;
    }
    if (directory.empty()) {
        return result;
    }

    std::error_code ec;
    if (!std::filesystem::exists(directory, ec) || !std::filesystem::is_directory(directory, ec)) {
        return result;
    }

    for (const auto& entry : std::filesystem::directory_iterator(directory, ec)) {
        if (ec) break;
        if (!entry.is_regular_file()) continue;
        const std::string name = entry.path().filename().string();
        if (!is_valid_log_filename(name)) continue;

        LogFileInfo info;
        info.name = name;
        std::error_code size_ec;
        const auto size = entry.file_size(size_ec);
        info.size = size_ec ? 0 : static_cast<std::uint64_t>(size);

        std::error_code time_ec;
        const auto ftime = entry.last_write_time(time_ec);
        if (!time_ec) {
            const auto sctp = std::chrono::time_point_cast<std::chrono::system_clock::duration>(
                ftime - std::filesystem::file_time_type::clock::now() +
                std::chrono::system_clock::now());
            info.modified_unix = static_cast<std::int64_t>(
                std::chrono::duration_cast<std::chrono::seconds>(
                    sctp.time_since_epoch()).count());
        }
        result.push_back(std::move(info));
    }

    // Newest first: by date, then the day's current file before its parts .1, .2, ...
    // in number order (a plain name sort would put .9 before .1 and .10 before .2).
    // prune_to_total_size_locked() deletes in the reverse order (the day being written always last).
    std::sort(result.begin(), result.end(), [](const LogFileInfo& a, const LogFileInfo& b) {
        const auto a_date = log_file_date(a.name);
        const auto b_date = log_file_date(b.name);
        return a_date != b_date ? a_date > b_date : log_part_number(a.name) < log_part_number(b.name);
    });
    return result;
}

std::string read_log_file(const std::string& name) {
    if (!is_valid_log_filename(name)) {
        throw std::runtime_error("Invalid log file name");
    }
    std::filesystem::path directory;
    bool is_current = false;
    {
        std::lock_guard<std::mutex> lock(g_file_mutex);
        directory = g_log_directory;
        is_current = (g_log_file_name == name);
        if (is_current && g_log_file.is_open()) {
            g_log_file.flush();
        }
    }
    if (directory.empty()) {
        throw std::runtime_error("File logging is not configured");
    }

    const auto path = directory / name;
    std::error_code ec;
    if (!std::filesystem::exists(path, ec)) {
        throw std::runtime_error("Log file not found");
    }

    // Guard against pathological single-day log volumes (e.g., a runaway driver
    // error loop) blowing up a single HTTP response into a multi-GB allocation.
    // Callers can still read large files manually via the on-disk path.
    std::error_code size_ec;
    const auto file_size = std::filesystem::file_size(path, size_ec);
    if (!size_ec && file_size > kMaxLogFileReadBytes) {
        throw std::runtime_error(
            "Log file exceeds 10 MiB; download the file directly from disk");
    }

    std::ifstream file(path, std::ios::binary);
    if (!file.is_open()) {
        throw std::runtime_error("Failed to open log file");
    }

    std::ostringstream stream;
    stream << file.rdbuf();
    return stream.str();
}

void delete_log_file(const std::string& name) {
    if (!is_valid_log_filename(name)) {
        throw std::runtime_error("Invalid log file name");
    }
    std::lock_guard<std::mutex> lock(g_file_mutex);
    if (g_log_directory.empty()) {
        throw std::runtime_error("File logging is not configured");
    }
    if (g_log_file_name == name) {
        // Close the current handle so we can remove the file. A subsequent log
        // line will reopen (and recreate) it for today's date.
        if (g_log_file.is_open()) {
            g_log_file.close();
        }
        g_log_file_name.clear();
        g_log_file_date.clear();
    }
    const auto path = g_log_directory / name;
    std::error_code ec;
    if (!std::filesystem::remove(path, ec)) {
        if (ec) {
            throw std::runtime_error("Failed to delete log file: " + ec.message());
        }
        throw std::runtime_error("Log file not found");
    }
}

void init_logging(const Config& config) {
    // Apply the configured log level before any components start logging
    alpacacore::logging::set_log_level(convert_log_level(config.log_level()));
    alpacacore::logging::set_log_sink(log_sink);
    set_log_retention_days(config.log_retention_days());
    set_log_max_file_bytes(static_cast<std::uintmax_t>(config.log_max_file_size_mb()) * 1024 * 1024);
    set_log_max_total_bytes(static_cast<std::uintmax_t>(config.log_max_total_size_mb()) * 1024 * 1024);
    const std::string selected =
        configure_log_directory(config.log_directory(), config.file_logging_enabled());
    if (config.file_logging_enabled() && !selected.empty()) {
        log_info("File logging active in " + selected);
        if (config.log_max_total_size_mb() > 0 && config.log_max_total_size_mb() < config.log_max_file_size_mb()) {
            log_warning("logging.max_total_size_mb (" + std::to_string(config.log_max_total_size_mb()) +
                        " MiB) is smaller than logging.max_file_size_mb (" +
                        std::to_string(config.log_max_file_size_mb()) +
                        " MiB): each rotation deletes every older log file");
        }
        const std::size_t removed = prune_old_log_files();
        if (removed > 0) {
            log_info("Removed " + std::to_string(removed) +
                     " log file(s) older than retention or over the total size cap");
        }
    }
    // A user-chosen level (set via /management/v1/loglevel) overrides the
    // default-yaml level on restart.
    if (auto persisted = load_runtime_log_level()) {
        alpacacore::logging::set_log_level(*persisted);
        // "INFO" doubles as the LogLevel::Info case and the safety net for a
        // future enum value the switch doesn't know about.
        const char* name = "INFO";
        switch (*persisted) {
            case alpacacore::logging::LogLevel::Trace:    name = "TRACE"; break;
            case alpacacore::logging::LogLevel::Debug:    name = "DEBUG"; break;
            case alpacacore::logging::LogLevel::Info:
                break;
            case alpacacore::logging::LogLevel::Warn:     name = "WARNING"; break;
            case alpacacore::logging::LogLevel::Error:    name = "ERROR"; break;
            case alpacacore::logging::LogLevel::Critical: name = "CRITICAL"; break;
        }
        log_info(std::string("Restored persisted log level: ") + name);
    }
}

void log_debug(const std::string& message) {
    alpacacore::logging::log(alpacacore::logging::LogLevel::Debug, "AlpacaHTTP", message);
}

void log_info(const std::string& message) {
    alpacacore::logging::log(alpacacore::logging::LogLevel::Info, "AlpacaHTTP", message);
}

void log_warning(const std::string& message) {
    alpacacore::logging::log(alpacacore::logging::LogLevel::Warn, "AlpacaHTTP", message);
}

void log_error(const std::string& message) {
    alpacacore::logging::log(alpacacore::logging::LogLevel::Error, "AlpacaHTTP", message);
}

void set_external_log_sink(alpacacore::logging::LogSink sink) {
    std::lock_guard<std::mutex> lock(g_sink_mutex);
    g_external_sink = std::move(sink);
}

std::string current_log_filename() {
    return "alpacabridge-" + current_local_date() + ".log";
}

void set_log_retention_days(int days) {
    if (days < 0) days = 0;
    std::lock_guard<std::mutex> lock(g_file_mutex);
    g_log_retention_days = days;
}

void set_log_max_file_bytes(std::uintmax_t bytes) {
    std::lock_guard<std::mutex> lock(g_file_mutex);
    g_log_max_file_bytes = bytes;
}

void set_log_max_total_bytes(std::uintmax_t bytes) {
    std::lock_guard<std::mutex> lock(g_file_mutex);
    g_log_max_total_bytes = bytes;
}

std::size_t prune_old_log_files() {
    std::lock_guard<std::mutex> lock(g_file_mutex);
    const std::size_t by_age = prune_old_files_locked();
    return by_age + prune_to_total_size_locked();
}

namespace {

const std::filesystem::path kRuntimeStateFile =
    std::filesystem::path("config") / "runtime_state.json";

const char* core_level_to_persistent_string(alpacacore::logging::LogLevel level) {
    switch (level) {
        case alpacacore::logging::LogLevel::Trace:    return "TRACE";
        case alpacacore::logging::LogLevel::Debug:    return "DEBUG";
        case alpacacore::logging::LogLevel::Info:     return "INFO";
        case alpacacore::logging::LogLevel::Warn:     return "WARNING";
        case alpacacore::logging::LogLevel::Error:    return "ERROR";
        case alpacacore::logging::LogLevel::Critical: return "CRITICAL";
    }
    return "INFO";
}

}  // namespace

std::optional<alpacacore::logging::LogLevel> parse_log_level_name(std::string_view text) {
    using alpacacore::logging::LogLevel;
    static constexpr std::pair<std::string_view, LogLevel> kTable[] = {
        {"trace", LogLevel::Trace},       {"debug", LogLevel::Debug},    {"info", LogLevel::Info},
        {"warn", LogLevel::Warn},         {"warning", LogLevel::Warn},   {"error", LogLevel::Error},
        {"critical", LogLevel::Critical}, {"fatal", LogLevel::Critical},
    };
    std::string lower(trim_view(text));
    std::transform(lower.begin(), lower.end(), lower.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    for (const auto& [name, level] : kTable) {
        if (lower == name) return level;
    }
    return std::nullopt;
}

namespace {

// One change of the runtime state file at a time: a save reads the file, then writes it through one temp file name.
std::mutex g_runtime_state_mutex;

// Caller holds g_runtime_state_mutex.
void save_runtime_log_level_locked(alpacacore::logging::LogLevel level) {
    try {
        if (kRuntimeStateFile.has_parent_path()) {
            std::error_code ec;
            std::filesystem::create_directories(kRuntimeStateFile.parent_path(), ec);
        }

        // Round-trip through any existing state so we don't blow away other
        // fields a future revision might add.
        nlohmann::json payload = nlohmann::json::object();
        std::ifstream existing(kRuntimeStateFile);
        if (existing) {
            try {
                existing >> payload;
                if (!payload.is_object()) {
                    payload = nlohmann::json::object();
                }
            } catch (...) {
                payload = nlohmann::json::object();
            }
        }
        payload["LogLevel"] = core_level_to_persistent_string(level);

        alpacacore::util::write_file_atomic(kRuntimeStateFile, payload.dump(2));
    } catch (const std::exception& e) {
        log_warning(std::string("Failed to persist log level: ") + e.what());
    }
}

}  // namespace

void save_runtime_log_level(alpacacore::logging::LogLevel level) {
    std::lock_guard<std::mutex> lock(g_runtime_state_mutex);
    save_runtime_log_level_locked(level);
}

void change_runtime_log_level(alpacacore::logging::LogLevel level) {
    std::lock_guard<std::mutex> lock(g_runtime_state_mutex);
    alpacacore::logging::set_log_level(level);
    save_runtime_log_level_locked(level);
}

std::optional<alpacacore::logging::LogLevel> load_runtime_log_level() {
    std::error_code ec;
    if (!std::filesystem::exists(kRuntimeStateFile, ec)) {
        return std::nullopt;
    }
    try {
        std::ifstream in(kRuntimeStateFile);
        if (!in) {
            return std::nullopt;
        }
        nlohmann::json payload;
        in >> payload;
        if (!payload.is_object() || !payload.contains("LogLevel")) {
            return std::nullopt;
        }
        const auto& level_node = payload["LogLevel"];
        if (!level_node.is_string()) {
            return std::nullopt;
        }
        return parse_log_level_name(level_node.get<std::string>());
    } catch (const std::exception& e) {
        log_warning(std::string("Failed to read runtime log state: ") + e.what());
        return std::nullopt;
    }
}

#ifdef ALPACAHTTP_ENABLE_TEST_HOOKS
ScopedLogClockForTest::ScopedLogClockForTest(std::function<std::chrono::system_clock::time_point()> clock) {
    std::lock_guard<std::mutex> lock(g_clock_mutex);
    g_clock_for_test = std::move(clock);
}

ScopedLogClockForTest::~ScopedLogClockForTest() {
    std::lock_guard<std::mutex> lock(g_clock_mutex);
    g_clock_for_test = nullptr;
}
#endif  // ALPACAHTTP_ENABLE_TEST_HOOKS

} // namespace alpacahttp::util
