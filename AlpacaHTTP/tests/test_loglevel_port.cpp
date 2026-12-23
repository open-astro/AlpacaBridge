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

// open-astro#1756 items 2-4: one log-level spelling table for the config file,
// ALPACAHTTP_LOG_LEVEL and the API; ALPACAHTTP_PORT range; a non-string loglevel.
// Issue #2897: the level saved in config/runtime_state.json (this test's own
// working directory) and restored at start-up.

#include <alpacacore/util/atomic_file.h>
#include <alpacahttp/config.h>
#include <alpacahttp/request.h>
#include <alpacahttp/router.h>
#include <alpacahttp/util/logging_adapter.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "test_assert.h"

namespace {

using alpacahttp::LogLevel;

const std::filesystem::path kStateFile = std::filesystem::path("config") / "runtime_state.json";

nlohmann::json read_state() {
    std::ifstream in(kStateFile);
    return nlohmann::json::parse(in);
}

LogLevel level_from_file(const std::string& spelling) {
    std::ofstream("loglevel_cfg.yaml") << "logging:\n  level: " << spelling << "\n";
    alpacahttp::Config c;
    c.load("loglevel_cfg.yaml");
    return c.log_level();
}

LogLevel level_from_env(const std::string& spelling) {
    ::setenv("ALPACAHTTP_LOG_LEVEL", spelling.c_str(), 1);
    std::ofstream("loglevel_empty.yaml") << "server:\n  name: x\n";
    alpacahttp::Config c;
    c.load("loglevel_empty.yaml");
    ::unsetenv("ALPACAHTTP_LOG_LEVEL");
    return c.log_level();
}

int port_from_env(const char* value) {
    ::setenv("ALPACAHTTP_PORT", value, 1);
    std::ofstream("port_cfg.yaml") << "http:\n  port: 1234\n";
    alpacahttp::Config c;
    c.load("port_cfg.yaml");
    ::unsetenv("ALPACAHTTP_PORT");
    return c.http_port();
}

int post_level(alpacahttp::Router& router, const std::string& body) {
    alpacahttp::Request request;
    std::ostringstream raw;
    raw << "POST /management/v1/loglevel HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\n"
        << "Content-Length: " << body.size() << "\r\n\r\n"
        << body;
    EXPECT(request.parse(raw.str()));
    return nlohmann::json::parse(router.route(request, 1).body()).value("ErrorNumber", -1);
}

}  // namespace

int main() {
    ::unsetenv("ALPACAHTTP_LOG_LEVEL");
    ::unsetenv("ALPACAHTTP_PORT");

    {
        // case: log level spellings load from the config file and the env var
        for (const auto& [spelling, want] : {std::pair<const char*, LogLevel>{"warn", LogLevel::WARNING},
                                             {"WARN", LogLevel::WARNING},
                                             {"warning", LogLevel::WARNING},
                                             {"trace", LogLevel::DEBUG},
                                             {"critical", LogLevel::ERROR},
                                             {"fatal", LogLevel::ERROR},
                                             {"error", LogLevel::ERROR}}) {
            EXPECT(level_from_file(spelling) == want);
            EXPECT(level_from_env(spelling) == want);
        }
        EXPECT(level_from_file("bogus") == LogLevel::INFO);
    }

    {
        // case: ALPACAHTTP_PORT outside 1-65535 is rejected
        EXPECT(port_from_env("70000") == 1234);
        EXPECT(port_from_env("-1") == 1234);
        EXPECT(port_from_env("6800") == 6800);
    }

    {
        // case: loglevel API accepts the shared spellings and rejects a non-string level
        alpacahttp::Router router;
        for (const char* ok : {"{\"level\":\"warn\"}", "{\"level\":\"trace\"}", "{\"level\":\"critical\"}"}) {
            EXPECT(post_level(router, ok) == 0);
        }
        EXPECT(post_level(router, "{\"level\":\"bogus\"}") == 0x401);
        for (const char* bad : {"{\"level\":3}", "{\"level\":true}", "{\"level\":null}", "{\"Level\":3}"}) {
            EXPECT(post_level(router, bad) == 0x401);
        }
    }

    {
        // case: every configured log level maps to its AlpacaCore level
        using Core = alpacacore::logging::LogLevel;
        EXPECT(alpacahttp::util::convert_log_level(LogLevel::DEBUG) == Core::Debug);
        EXPECT(alpacahttp::util::convert_log_level(LogLevel::INFO) == Core::Info);
        EXPECT(alpacahttp::util::convert_log_level(LogLevel::WARNING) == Core::Warn);
        EXPECT(alpacahttp::util::convert_log_level(LogLevel::ERROR) == Core::Error);
        EXPECT(alpacahttp::util::convert_log_level(static_cast<LogLevel>(42)) == Core::Info);
    }

    {
        // case: a saved log level comes back at start-up and says which one
        using Core = alpacacore::logging::LogLevel;
        std::vector<std::string> lines;
        for (const auto& [level, name] : {std::pair<Core, const char*>{Core::Trace, "TRACE"},
                                          {Core::Debug, "DEBUG"},
                                          {Core::Info, "INFO"},
                                          {Core::Warn, "WARNING"},
                                          {Core::Error, "ERROR"},
                                          {Core::Critical, "CRITICAL"}}) {
            std::filesystem::remove(kStateFile);
            alpacahttp::util::save_runtime_log_level(level);
            EXPECT(read_state()["LogLevel"] == name);
            lines.clear();
            alpacahttp::util::set_external_log_sink(
                [&lines](Core, std::string_view, std::string_view message) { lines.emplace_back(message); });
            alpacahttp::Config config;
            config.set_file_logging_enabled(false);
            config.set_log_level(LogLevel::ERROR);
            alpacahttp::util::init_logging(config);
            EXPECT(alpacacore::logging::get_log_level() == level);
            // The message is logged at INFO, so it shows at the levels that let INFO through.
            if (level <= Core::Info) {
                EXPECT(!lines.empty());
                EXPECT(lines.back() == std::string("Restored persisted log level: ") + name);
            }
        }
        // A value past the last level saves as INFO.
        alpacahttp::util::save_runtime_log_level(static_cast<Core>(42));
        EXPECT(read_state()["LogLevel"] == "INFO");
        alpacahttp::util::set_external_log_sink(nullptr);
        alpacacore::logging::set_log_level(Core::Info);
        std::filesystem::remove(kStateFile);
    }

    {
        // case: saving the log level keeps other fields and replaces a state file that is not an object
        for (const auto& [before, after] :
             {std::pair<const char*, nlohmann::json>{R"({"Other":1})", {{"Other", 1}, {"LogLevel", "DEBUG"}}},
              {"[1,2]", {{"LogLevel", "DEBUG"}}},
              {"not json", {{"LogLevel", "DEBUG"}}}}) {
            std::ofstream(kStateFile) << before;
            alpacahttp::util::save_runtime_log_level(alpacacore::logging::LogLevel::Debug);
            EXPECT(read_state() == after);
        }
        std::filesystem::remove(kStateFile);
    }

    {
        // case: two loglevel requests at once save one after the other and leave the active level in the file
        // Issue #3922. The first save is held in its first fsync until a second save is in one too, or 200 ms.
        static std::atomic<int> in_save{0};
        static std::atomic<bool> entered{false};
        static std::atomic<bool> overlapped{false};
        alpacahttp::Router router;
        alpacacore::util::fsync_for_testing().store([](int) {
            if (in_save.fetch_add(1) != 0) overlapped = true;
            if (!entered.exchange(true)) {
                const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
                while (!overlapped.load() && std::chrono::steady_clock::now() < until) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
            }
            in_save.fetch_sub(1);
            return 0;
        });
        int first_error = -1;
        std::thread first([&] { first_error = post_level(router, "{\"level\":\"debug\"}"); });
        while (!entered.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        const int second_error = post_level(router, "{\"level\":\"error\"}");
        first.join();
        alpacacore::util::fsync_for_testing().store(nullptr);
        EXPECT(first_error == 0 && second_error == 0);
        EXPECT(!overlapped.load());
        EXPECT(alpacacore::logging::get_log_level() == alpacacore::logging::LogLevel::Error);
        EXPECT(read_state()["LogLevel"] == "ERROR");
        alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Info);
        std::filesystem::remove(kStateFile);
    }

    {
        // case: a state file without a usable level loads none, and a broken one says so
        std::vector<std::string> warnings;
        alpacahttp::util::set_external_log_sink(
            [&warnings](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Warn) warnings.emplace_back(message);
            });
        const auto load = [](const std::string& text) {
            std::ofstream(kStateFile) << text;
            return alpacahttp::util::load_runtime_log_level();
        };
        EXPECT(load(R"({"LogLevel":"debug"})") == alpacacore::logging::LogLevel::Debug);
        EXPECT(!load(R"({"LogLevel":"loud"})").has_value());
        EXPECT(!load(R"({"LogLevel":3})").has_value());
        EXPECT(!load(R"({"Other":"DEBUG"})").has_value());
        EXPECT(!load(R"(["DEBUG"])").has_value());
        EXPECT(warnings.empty());
        EXPECT(!load("{").has_value());
        EXPECT(warnings.size() == 1);
        EXPECT(warnings[0].rfind("Failed to read runtime log state: ", 0) == 0);
        if (::geteuid() != 0) {
            // Root reads it anyway.
            std::ofstream(kStateFile) << R"({"LogLevel":"debug"})";
            std::filesystem::permissions(kStateFile, std::filesystem::perms::none);
            EXPECT(!alpacahttp::util::load_runtime_log_level().has_value());
            EXPECT(warnings.size() == 1);
        }
        alpacahttp::util::set_external_log_sink(nullptr);
        std::filesystem::remove(kStateFile);
    }
    return 0;
}
