// AlpacaCore
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaCore.
//
// AlpacaCore is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

// Log sinks for one OnStep case: count lines by level, count lines that contain a text, or throw from a chosen line.
// Each restores the sink and the level when it goes.

#pragma once

#include <alpacacore/util/logging.h>

#include <algorithm>
#include <atomic>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"

namespace alpacacore::test::onstep_telescope {

// Counts the OnStep WARN, INFO and ERROR lines that contain `needle`, at an Info log level; restores the sink and the
// level when it goes (the level filters lines before the sink sees them).
class LevelCounter {
public:
    explicit LevelCounter(std::string needle) : needle_(std::move(needle)) {
        alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Info);
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
                if (component != "OnStep" || message.find(needle_) == std::string_view::npos) return;
                if (level == alpacacore::logging::LogLevel::Warn) ++warn_;
                if (level == alpacacore::logging::LogLevel::Info) ++info_;
                if (level == alpacacore::logging::LogLevel::Error) ++error_;
            });
    }
    ~LevelCounter() {
        alpacacore::logging::set_log_sink(previous_sink_);
        alpacacore::logging::set_log_level(previous_level_);
    }
    LevelCounter(const LevelCounter&) = delete;
    LevelCounter& operator=(const LevelCounter&) = delete;

    int warn() const { return warn_.load(); }
    int info() const { return info_.load(); }
    int error() const { return error_.load(); }

private:
    alpacacore::logging::LogSink previous_sink_ = alpacacore::logging::get_log_sink();
    alpacacore::logging::LogLevel previous_level_ = alpacacore::logging::get_log_level();
    std::string needle_;
    std::atomic<int> warn_{0};
    std::atomic<int> info_{0};
    std::atomic<int> error_{0};
};

// Throws once, from the first log line that contains `needle` (the wrapper's TRACE "CMD <command> ..." line, or one the
// driver logs), so the call that logs it throws what `thrower` throws: a std::exception for an arm that catches one,
// an int for a catch (...) arm (#2877 ruling on catch arms). Records the OnStep lines it does not throw at; restores
// the sink and the level when it goes.
class ThrowAtLog {
public:
    ThrowAtLog(std::string needle, std::function<void()> thrower)
        : needle_(std::move(needle)), thrower_(std::move(thrower)) {
        alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Trace);
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
                if (message.find(needle_) != std::string_view::npos && armed_.exchange(false)) {
                    thrower_();
                }
                if (component != "OnStep") return;
                const std::lock_guard<std::mutex> lock(mutex_);
                lines_.emplace_back(level, message);
            });
    }
    ~ThrowAtLog() {
        alpacacore::logging::set_log_sink(previous_sink_);
        alpacacore::logging::set_log_level(previous_level_);
    }
    ThrowAtLog(const ThrowAtLog&) = delete;
    ThrowAtLog& operator=(const ThrowAtLog&) = delete;

    bool fired() const { return !armed_.load(); }
    bool saw(const std::string& text, std::optional<alpacacore::logging::LogLevel> level = {}) const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return std::any_of(lines_.begin(), lines_.end(), [&](const auto& line) {
            return (!level || line.first == *level) && line.second.find(text) != std::string::npos;
        });
    }

private:
    alpacacore::logging::LogSink previous_sink_ = alpacacore::logging::get_log_sink();
    alpacacore::logging::LogLevel previous_level_ = alpacacore::logging::get_log_level();
    std::string needle_;
    std::function<void()> thrower_;
    std::atomic<bool> armed_{true};
    mutable std::mutex mutex_;
    std::vector<std::pair<alpacacore::logging::LogLevel, std::string>> lines_;  // under mutex_
};

// Counts the log lines at `level` and above that contain `needle`, for the case's lifetime.
class LineCount {
public:
    LineCount(alpacacore::logging::LogLevel level, std::string needle)
        : needle_(std::move(needle)), sink_(level, [this](alpacacore::logging::LogLevel, std::string_view message) {
              if (message.find(needle_) != std::string_view::npos) count_.fetch_add(1);
          }) {}
    int count() const { return count_.load(); }

private:
    std::string needle_;
    std::atomic<int> count_{0};
    alpacacore::test::CaseLogSink sink_;
};

}  // namespace alpacacore::test::onstep_telescope
