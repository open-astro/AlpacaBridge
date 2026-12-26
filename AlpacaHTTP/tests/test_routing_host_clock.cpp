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

#include "test_routing_support.h"

void run_host_clock() {
    // Host-clock wiring (issue #302). The decision logic inside HostClock is
    // covered by its own unit tests; what had no coverage was the router's
    // use of it, which is what carries the #289 feature. With the syscalls
    // faked through set_host_clock_hooks(), none of this touches the real
    // system clock, so CI can run it.
    {
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9801);
        EXPECT(registry.register_device(scope));
        const std::string base = "/api/v1/telescope/9801";
        // 2001-01-01T00:00:00Z: inside the 2000-2100 window and an instant
        // the host clock can never be within 1 s of, so the step is never
        // classified as too small (a literal near "today" would fail once a
        // year, for two seconds).
        const std::string client_utc_body = R"({"UTCDate":"2001-01-01T00:00:00.000Z"})";
        const auto expected = std::chrono::system_clock::from_time_t(978307200);  // the same instant, as time_t

        // desc["Value"] is nlohmann's const operator[], which is a JSON_ASSERT
        // only -- under NDEBUG an error envelope (no "Value") dereferences
        // end() instead of failing cleanly. Check the envelope, then read.
        auto clock_field = [](const nlohmann::json& desc, const char* key) -> nlohmann::json {
            if (desc.is_discarded() || !desc.contains("Value") || !desc["Value"].contains(key)) {
                return nlohmann::json();
            }
            return desc["Value"][key];
        };

        // The sub-blocks below (eight, the last carrying the five UTCDate
        // ladder cases) share this stub, so each starts from a known count
        // rather than inheriting the previous block's. Calling
        // this is what makes a block order-independent; a block that forgets
        // would assert against a carried-over number.
        auto fresh_counts = [&] {
            scope->utc_writes = 0;
            scope->utc_throw_code = 0;
            scope->on_utc_write = nullptr;
        };

        // An undisciplined host: the write must reach the setter exactly once,
        // carrying the client's value, and the driver must then be handed the
        // same instant.
        {
            // Locals first, router second: the hook lambdas capture these by
            // reference and the router owns the lambdas, so declaring the
            // router last means it is destroyed first and can never outlive
            // what it captured.
            int set_calls = 0;
            int set_calls_at_write = -1;  // set_calls as seen from inside the driver write
            std::chrono::system_clock::time_point set_to{};
            alpacahttp::Router clock_router;
            clock_router.set_host_clock_hooks([] { return false; },
                                              [&](std::chrono::system_clock::time_point tp, std::string&) {
                                                  ++set_calls;
                                                  set_to = tp;
                                                  return true;
                                              });
            fresh_counts();
            scope->on_utc_write = [&] { set_calls_at_write = set_calls; };
            const auto response = route_request(clock_router, "PUT", base + "/utcdate", client_utc_body);
            scope->on_utc_write = nullptr;
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
            EXPECT(set_calls == 1);
            EXPECT(set_to == expected);
            // Ordering: the clock is stepped first, then the driver is handed
            // the same value it was stepped to. The stub records how many
            // steps had happened when its write arrived; swapping the two
            // calls in the router makes this 0.
            EXPECT(set_calls_at_write == 1);
            EXPECT(scope->utc_writes == 1);
            EXPECT(scope->get_utc_date() == expected);

            // The step is now visible in the management readout.
            const auto desc = nlohmann::json::parse(
                route_request(clock_router, "GET", "/management/v1/description").body(), nullptr, false);
            EXPECT(clock_field(desc, "ClockSource") == "client");
        }

        // The host step does not depend on the driver accepting the write: a
        // rejection (Bisque refuses every write; most drivers throw
        // NotConnected before connect, the ZWO AM mount caches the write and
        // succeeds) says nothing about the client's time.
        // The step happens first, once, and the driver's error goes back to
        // the client unchanged.
        for (const int code :
             {alpacacore::AlpacaError::PropertyNotImplemented, alpacacore::AlpacaError::NotConnected}) {
            int set_calls = 0;
            alpacahttp::Router clock_router;
            clock_router.set_host_clock_hooks([] { return false; },
                                              [&](std::chrono::system_clock::time_point, std::string&) {
                                                  ++set_calls;
                                                  return true;
                                              });
            fresh_counts();
            scope->utc_throw_code = code;
            const auto response = route_request(clock_router, "PUT", base + "/utcdate", client_utc_body);
            scope->utc_throw_code = 0;
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == code);
            EXPECT(set_calls == 1);
            EXPECT(scope->utc_writes == 1);
        }

        // A malformed date is refused before the clock or the driver is touched.
        {
            int set_calls = 0;
            alpacahttp::Router clock_router;
            clock_router.set_host_clock_hooks([] { return false; },
                                              [&](std::chrono::system_clock::time_point, std::string&) {
                                                  ++set_calls;
                                                  return true;
                                              });
            fresh_counts();
            const auto response = route_request(clock_router, "PUT", base + "/utcdate", R"({"UTCDate":"not-a-date"})");
            EXPECT(response.status_code() != 200 ||
                   nlohmann::json::parse(response.body(), nullptr, false).value("ErrorNumber", 0) != 0);
            EXPECT(set_calls == 0);
            EXPECT(scope->utc_writes == 0);
        }

        // A disciplined host (NTP/chrony/GPS) is never stepped, however wrong
        // the client is -- but the driver still receives the value, because
        // UTCDate is the client's property to set.
        {
            int set_calls = 0;
            alpacahttp::Router clock_router;
            clock_router.set_host_clock_hooks([] { return true; },
                                              [&](std::chrono::system_clock::time_point, std::string&) {
                                                  ++set_calls;
                                                  return true;
                                              });
            fresh_counts();
            const auto response = route_request(clock_router, "PUT", base + "/utcdate", client_utc_body);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
            EXPECT(set_calls == 0);
            EXPECT(scope->utc_writes == 1);
            EXPECT(scope->get_utc_date() == expected);

            const auto desc = nlohmann::json::parse(
                route_request(clock_router, "GET", "/management/v1/description").body(), nullptr, false);
            EXPECT(clock_field(desc, "ClockSource") == "ntp");
            EXPECT(clock_field(desc, "ClockSynchronized") == true);
        }

        // The opt-out blocks the step without blocking the driver write. The
        // flag is set BEFORE the hooks are installed, which is what proves
        // syncSystemClockFromClients survives the seam. Since open-astro#399
        // it survives because the seam replaces only the clock's HOOKS and
        // the object holding the flag is never destroyed; before that it
        // survived because set_host_clock_hooks() saved and restored it by
        // hand around building a replacement clock. Either way, this order is
        // the thing that fails if the carry-over is lost (set_calls becomes 1).
        {
            int set_calls = 0;
            alpacahttp::Router clock_router;
            clock_router.set_sync_system_clock_from_clients(false);
            clock_router.set_host_clock_hooks([] { return false; },
                                              [&](std::chrono::system_clock::time_point, std::string&) {
                                                  ++set_calls;
                                                  return true;
                                              });
            fresh_counts();
            route_request(clock_router, "PUT", base + "/utcdate", client_utc_body);
            EXPECT(set_calls == 0);
            EXPECT(scope->utc_writes == 1);

            const auto desc = nlohmann::json::parse(
                route_request(clock_router, "GET", "/management/v1/description").body(), nullptr, false);
            EXPECT(clock_field(desc, "ClockSource") == "none");
            EXPECT(clock_field(desc, "SyncSystemClockFromClients") == false);
        }

        // open-astro#401: the UTCDate write has the same host-level effect as
        // the synctime endpoint (it can step the clock and latch ClockSource),
        // so it takes the same cross-origin guard. A foreign Origin is refused
        // with 403 before the clock or the driver is touched; a same-origin
        // write and one with no Origin (native clients) still go through.
        {
            int set_calls = 0;
            alpacahttp::Router clock_router;
            clock_router.set_host_clock_hooks([] { return false; },
                                              [&](std::chrono::system_clock::time_point, std::string&) {
                                                  ++set_calls;
                                                  return true;
                                              });
            fresh_counts();
            const auto send = [&](const std::string& method, const std::string& origin) {
                std::ostringstream raw;
                raw << method << " " << base << "/utcdate HTTP/1.1\r\n"
                    << "Host: localhost\r\n";
                if (!origin.empty()) {
                    raw << "Origin: " << origin << "\r\n";
                }
                raw << "Content-Type: text/plain\r\n"
                    << "Content-Length: " << client_utc_body.size() << "\r\n\r\n"
                    << client_utc_body;
                alpacahttp::Request request;
                EXPECT(request.parse(raw.str()));
                return clock_router.route(request, 1);
            };
            EXPECT(send("PUT", "http://evil.example").status_code() == 403);
            EXPECT(send("POST", "http://evil.example").status_code() == 403);
            EXPECT(set_calls == 0);
            EXPECT(scope->utc_writes == 0);

            EXPECT(send("PUT", "http://localhost").status_code() != 403);
            EXPECT(set_calls == 1);
            EXPECT(scope->utc_writes == 1);

            EXPECT(send("PUT", "").status_code() != 403);
            EXPECT(scope->utc_writes == 2);
        }

        // A host with no CAP_SYS_TIME: the refusal latches, so a later reader
        // can tell "nothing in this process will ever fix this clock" apart
        // from "a client has not written yet".
        {
            alpacahttp::Router clock_router;
            clock_router.set_host_clock_hooks([] { return false; },
                                              [](std::chrono::system_clock::time_point, std::string& error) {
                                                  error = "operation not permitted";
                                                  return false;
                                              });
            fresh_counts();
            const auto response = route_request(clock_router, "PUT", base + "/utcdate", client_utc_body);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            // A refused clock step is not a failed UTCDate write: the driver
            // still gets the value and the client still gets a success.
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
            EXPECT(scope->utc_writes == 1);

            const auto desc = nlohmann::json::parse(
                route_request(clock_router, "GET", "/management/v1/description").body(), nullptr, false);
            EXPECT(clock_field(desc, "ClockSource") == "none");
        }

        // The UTCDate outcome ladder (#397): the handler logs the step's
        // outcome at INFO for Stepped, WARN for Failed, WARN for
        // SkippedSynchronized past kClientDisagreementWarn, and DEBUG for
        // everything else. The blocks above assert the step and the driver
        // write; none asserted which branch was logged or at what level, and
        // a ladder that silently inverted (INFO where a WARN belongs) is what
        // #349 found on the connect warning before it asserted levels. The
        // sink is captured with the level, and the minimum log level is
        // lowered to Debug for the block so the DEBUG arm is observable at
        // all (the default Info floor drops it before the sink).
        {
            struct CapturedLine {
                alpacacore::logging::LogLevel level;
                std::string message;
            };
            std::vector<CapturedLine> captured;
            std::mutex captured_mutex;
            // Restored by a guard rather than straight-line statements, so the
            // restore does not depend on where the block exits (review note on
            // PR #475; EXPECT aborts today, but a non-aborting assert would
            // otherwise leak the lowered level into every later block).
            struct LoggingRestore {
                alpacacore::logging::LogLevel level = alpacacore::logging::get_log_level();
                alpacacore::logging::LogSink sink = alpacacore::logging::get_log_sink();
                ~LoggingRestore() {
                    alpacacore::logging::set_log_sink(sink);
                    alpacacore::logging::set_log_level(level);
                }
            } logging_restore;
            alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Debug);
            alpacacore::logging::set_log_sink(
                [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                    std::lock_guard<std::mutex> lock(captured_mutex);
                    captured.push_back({level, std::string(message)});
                });
            // The one line the handler writes for a UTCDate step, by its
            // fixed prefix; returns (level, message) so a case can pin both.
            // Exactly one outcome line per step: a second match returns
            // nullopt so the has_value() checks below fail loudly instead of
            // silently pinning whichever line came first.
            auto outcome_line = [&]() -> std::optional<CapturedLine> {
                std::lock_guard<std::mutex> lock(captured_mutex);
                std::optional<CapturedLine> found;
                for (const auto& line : captured) {
                    if (line.message.find("UTCDate from ") != std::string::npos &&
                        line.message.find(": host clock ") != std::string::npos) {
                        if (found) {
                            return std::nullopt;
                        }
                        found = line;
                    }
                }
                return found;
            };
            auto clear = [&] {
                std::lock_guard<std::mutex> lock(captured_mutex);
                captured.clear();
            };
            auto write_ok = [&](alpacahttp::Router& router_under_test) {
                const auto response = route_request(router_under_test, "PUT", base + "/utcdate", client_utc_body);
                const auto json = nlohmann::json::parse(response.body(), nullptr, false);
                EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
            };

            // Stepped: INFO, naming the outcome.
            {
                alpacahttp::Router clock_router;
                clock_router.set_host_clock_hooks(
                    [] { return false; }, [](std::chrono::system_clock::time_point, std::string&) { return true; });
                fresh_counts();
                clear();
                write_ok(clock_router);
                const auto line = outcome_line();
                EXPECT(line.has_value());
                EXPECT(line && line->level == alpacacore::logging::LogLevel::Info);
                EXPECT(line && line->message.find("host clock stepped") != std::string::npos);
            }

            // Failed (clock_settime refused): WARN, carrying the setter's
            // error text so the operator sees why.
            {
                alpacahttp::Router clock_router;
                clock_router.set_host_clock_hooks([] { return false; },
                                                  [](std::chrono::system_clock::time_point, std::string& error) {
                                                      error = "operation not permitted";
                                                      return false;
                                                  });
                fresh_counts();
                clear();
                write_ok(clock_router);
                const auto line = outcome_line();
                EXPECT(line.has_value());
                EXPECT(line && line->level == alpacacore::logging::LogLevel::Warn);
                EXPECT(line && line->message.find("operation not permitted") != std::string::npos);
            }

            // SkippedSynchronized with the client far out (the fixture's
            // 2001 instant against the real clock): WARN, naming the shared
            // threshold in ms.
            {
                alpacahttp::Router clock_router;
                clock_router.set_host_clock_hooks(
                    [] { return true; }, [](std::chrono::system_clock::time_point, std::string&) { return true; });
                fresh_counts();
                clear();
                write_ok(clock_router);
                const auto line = outcome_line();
                EXPECT(line.has_value());
                EXPECT(line && line->level == alpacacore::logging::LogLevel::Warn);
                EXPECT(line &&
                       line->message.find("NTP-disciplined host and client disagree by more than " +
                                          std::to_string(alpacacore::util::HostClock::kClientDisagreementWarn.count()) +
                                          " ms") != std::string::npos);
            }

            // SkippedSynchronized with the client in agreement: the quiet
            // arm, DEBUG. A stub that reports the host's own "now" as the
            // client value keeps the delta under the threshold.
            {
                alpacahttp::Router clock_router;
                clock_router.set_host_clock_hooks(
                    [] { return true; }, [](std::chrono::system_clock::time_point, std::string&) { return true; });
                fresh_counts();
                clear();
                const auto now = std::chrono::system_clock::now();
                const std::time_t now_t = std::chrono::system_clock::to_time_t(now);
                // Carry the milliseconds: to_time_t truncates to the second,
                // which alone ate up to ~1 s of the 2 s agreement margin
                // before any request time was added.
                const auto now_ms =
                    std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000;
                char stamp[32];
                std::strftime(stamp, sizeof(stamp), "%Y-%m-%dT%H:%M:%S", std::gmtime(&now_t));
                char stamp_ms[8];
                std::snprintf(stamp_ms, sizeof(stamp_ms), ".%03lldZ", static_cast<long long>(now_ms));
                const std::string agreeing_body = std::string(R"({"UTCDate":")") + stamp + stamp_ms + R"("})";
                const auto response = route_request(clock_router, "PUT", base + "/utcdate", agreeing_body);
                const auto json = nlohmann::json::parse(response.body(), nullptr, false);
                EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
                const auto line = outcome_line();
                EXPECT(line.has_value());
                EXPECT(line && line->level == alpacacore::logging::LogLevel::Debug);
                EXPECT(line && line->message.find("NTP-disciplined host and client disagree") == std::string::npos);
            }

            // SkippedDisabled (the opt-out): DEBUG, naming the outcome.
            {
                alpacahttp::Router clock_router;
                clock_router.set_sync_system_clock_from_clients(false);
                clock_router.set_host_clock_hooks(
                    [] { return false; }, [](std::chrono::system_clock::time_point, std::string&) { return true; });
                fresh_counts();
                clear();
                write_ok(clock_router);
                const auto line = outcome_line();
                EXPECT(line.has_value());
                EXPECT(line && line->level == alpacacore::logging::LogLevel::Debug);
                EXPECT(line && line->message.find("syncSystemClockFromClients is off") != std::string::npos);
            }
        }

        // A hardware RTC the kernel booted from is reported as the source
        // while the clock is undisciplined and unstepped (#292).
        {
            alpacahttp::Router clock_router;
            clock_router.set_host_clock_hooks([] { return false; },
                                              [](std::chrono::system_clock::time_point, std::string&) { return true; },
                                              [] { return true; });
            const auto desc = nlohmann::json::parse(
                route_request(clock_router, "GET", "/management/v1/description").body(), nullptr, false);
            EXPECT(clock_field(desc, "ClockSource") == "rtc");
            EXPECT(clock_field(desc, "ClockSynchronized") == false);
        }

        // Both connect paths warn when, and only when, the clock is
        // undisciplined and unstepped. The warning is log-only, so the test
        // captures the log sink; a driver about to compute LST from a wrong
        // clock is the whole reason #289 exists, and nothing else would catch
        // the line being dropped from one of the two paths.
        {
            // The level is captured alongside the message: warn_if_clock_undisciplined()
            // ends in an INFO/WARN ladder (router.cpp: an RTC-booted host that a client can
            // still correct is INFO, everything else WARN), and a test that only matched the
            // text would pass with the ladder inverted.
            struct CapturedLine {
                alpacacore::logging::LogLevel level;
                std::string message;
            };
            std::vector<CapturedLine> captured;
            std::mutex captured_mutex;
            auto previous_sink = alpacacore::logging::get_log_sink();
            alpacacore::logging::set_log_sink(
                [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                    std::lock_guard<std::mutex> lock(captured_mutex);
                    captured.push_back({level, std::string(message)});
                });

            auto clock_warning_level = [&]() -> std::optional<alpacacore::logging::LogLevel> {
                std::lock_guard<std::mutex> lock(captured_mutex);
                for (const auto& line : captured) {
                    if (line.message.find("undisciplined host clock") != std::string::npos) {
                        return line.level;
                    }
                }
                return std::nullopt;
            };
            auto warned_about_clock = [&] { return clock_warning_level().has_value(); };
            // The RTC arm carries a different sentence ("connecting on the
            // hardware RTC's time"), so it needs its own matcher.
            auto rtc_line_level = [&]() -> std::optional<alpacacore::logging::LogLevel> {
                std::lock_guard<std::mutex> lock(captured_mutex);
                for (const auto& line : captured) {
                    if (line.message.find("hardware RTC's time") != std::string::npos) {
                        return line.level;
                    }
                }
                return std::nullopt;
            };
            auto clear = [&] {
                std::lock_guard<std::mutex> lock(captured_mutex);
                captured.clear();
            };

            // Route and assert the request itself succeeded. Without this the
            // two negative cases below (a disciplined host, an already-stepped
            // one) would pass vacuously if the PUT failed before reaching
            // warn_if_clock_undisciplined() -- a future guard throwing earlier
            // in the handler would look exactly like "no warning was logged".
            auto connect_ok = [&](alpacahttp::Router& router_under_test, const std::string& path,
                                  const std::string& body) {
                const auto response = route_request(router_under_test, "PUT", path, body);
                const auto json = nlohmann::json::parse(response.body(), nullptr, false);
                EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
            };

            // Legacy PUT connected, undisciplined host: warns.
            {
                auto scope_a = std::make_shared<TelescopeClockStubDriver>(9802);
                EXPECT(registry.register_device(scope_a));
                alpacahttp::Router clock_router;
                clock_router.set_host_clock_hooks(
                    [] { return false; }, [](std::chrono::system_clock::time_point, std::string&) { return true; });
                clear();
                connect_ok(clock_router, "/api/v1/telescope/9802/connected", "Connected=true");
                EXPECT(warned_about_clock());
                // No RTC on this host, so the ladder's else arm: WARN, not INFO.
                EXPECT(clock_warning_level() == alpacacore::logging::LogLevel::Warn);
                registry.unregister_device(alpacacore::DeviceType::Telescope, 9802);
            }

            // ITelescopeV4 PUT connect initiator, same host: also warns. NINA
            // 3.x prefers this path, so a warning on only one is no warning.
            {
                auto scope_b = std::make_shared<TelescopeClockStubDriver>(9803);
                EXPECT(registry.register_device(scope_b));
                alpacahttp::Router clock_router;
                clock_router.set_host_clock_hooks(
                    [] { return false; }, [](std::chrono::system_clock::time_point, std::string&) { return true; });
                clear();
                connect_ok(clock_router, "/api/v1/telescope/9803/connect", "");
                EXPECT(warned_about_clock());
                EXPECT(clock_warning_level() == alpacacore::logging::LogLevel::Warn);
                registry.unregister_device(alpacacore::DeviceType::Telescope, 9803);
            }

            // An NTP-disciplined host is quiet on both paths.
            {
                auto scope_c = std::make_shared<TelescopeClockStubDriver>(9804);
                EXPECT(registry.register_device(scope_c));
                alpacahttp::Router clock_router;
                clock_router.set_host_clock_hooks(
                    [] { return true; }, [](std::chrono::system_clock::time_point, std::string&) { return true; });
                clear();
                connect_ok(clock_router, "/api/v1/telescope/9804/connected", "Connected=true");
                EXPECT(!warned_about_clock());
                registry.unregister_device(alpacacore::DeviceType::Telescope, 9804);
            }

            // A clock a client has already stepped is quiet too: the host is
            // still STA_UNSYNC, but it now carries the client's time.
            {
                auto scope_d = std::make_shared<TelescopeClockStubDriver>(9805);
                EXPECT(registry.register_device(scope_d));
                alpacahttp::Router clock_router;
                clock_router.set_host_clock_hooks(
                    [] { return false; }, [](std::chrono::system_clock::time_point, std::string&) { return true; });
                route_request(clock_router, "PUT", "/api/v1/telescope/9805/utcdate", client_utc_body);
                clear();
                connect_ok(clock_router, "/api/v1/telescope/9805/connected", "Connected=true");
                EXPECT(!warned_about_clock());
                registry.unregister_device(alpacacore::DeviceType::Telescope, 9805);
            }

            // An RTC-booted host a client can still correct is the ladder's
            // INFO arm: the clock is undisciplined, but it came from hardware
            // and something will fix it, so the line is informational rather
            // than a warning. Without this the Warn assertions above cannot
            // tell the ladder from a constant.
            {
                auto scope_e = std::make_shared<TelescopeClockStubDriver>(9806);
                EXPECT(registry.register_device(scope_e));
                alpacahttp::Router clock_router;
                clock_router.set_host_clock_hooks(
                    [] { return false; }, [](std::chrono::system_clock::time_point, std::string&) { return true; },
                    [] { return true; });
                clear();
                connect_ok(clock_router, "/api/v1/telescope/9806/connected", "Connected=true");
                // Same phrase the WARN cases match, so the two arms are
                // distinguished by level alone.
                EXPECT(rtc_line_level() == alpacacore::logging::LogLevel::Info);
                registry.unregister_device(alpacacore::DeviceType::Telescope, 9806);
            }

            // The other two message variants, both on an RTC-booted host so
            // that RTC alone cannot be what picks the level (#397).
            //
            // Refused: a step was attempted and clock_settime said no (no
            // CAP_SYS_TIME). The refusal latches, so an RTC host that would
            // otherwise be the INFO arm is now WARN, and the message tells
            // the operator to set the clock outside the service rather than
            // recommending the Sync Time button that the same refusal killed.
            {
                auto scope_f = std::make_shared<TelescopeClockStubDriver>(9807);
                EXPECT(registry.register_device(scope_f));
                alpacahttp::Router clock_router;
                clock_router.set_host_clock_hooks([] { return false; },
                                                  [](std::chrono::system_clock::time_point, std::string& error) {
                                                      error = "operation not permitted";
                                                      return false;
                                                  },
                                                  [] { return true; });
                route_request(clock_router, "PUT", "/api/v1/telescope/9807/utcdate", client_utc_body);
                clear();
                connect_ok(clock_router, "/api/v1/telescope/9807/connected", "Connected=true");
                EXPECT(rtc_line_level() == alpacacore::logging::LogLevel::Warn);
                {
                    std::lock_guard<std::mutex> lock(captured_mutex);
                    bool refused_text = false;
                    bool sync_time_recommended = false;
                    bool sync_script_recommended = false;
                    for (const auto& line : captured) {
                        if (line.message.find("hardware RTC's time") == std::string::npos) {
                            continue;
                        }
                        refused_text |= line.message.find("setting the clock was refused") != std::string::npos;
                        sync_time_recommended |= line.message.find("Use the web UI's Sync Time") != std::string::npos;
                        sync_script_recommended |= line.message.find("scripts/sync-clock.sh") != std::string::npos;
                    }
                    EXPECT(refused_text);
                    EXPECT(!sync_time_recommended);
                    EXPECT(sync_script_recommended);  // the replacement advice, not just the absence of the old
                }
                registry.unregister_device(alpacacore::DeviceType::Telescope, 9807);
            }

            // Opt-out: syncSystemClockFromClients is off, so no client will
            // correct the clock. WARN even on an RTC host, and the message
            // points at Sync Time, which still works here because nothing
            // has been refused.
            {
                auto scope_g = std::make_shared<TelescopeClockStubDriver>(9808);
                EXPECT(registry.register_device(scope_g));
                alpacahttp::Router clock_router;
                clock_router.set_sync_system_clock_from_clients(false);
                clock_router.set_host_clock_hooks(
                    [] { return false; }, [](std::chrono::system_clock::time_point, std::string&) { return true; },
                    [] { return true; });
                clear();
                connect_ok(clock_router, "/api/v1/telescope/9808/connected", "Connected=true");
                EXPECT(rtc_line_level() == alpacacore::logging::LogLevel::Warn);
                {
                    std::lock_guard<std::mutex> lock(captured_mutex);
                    bool opt_out_text = false;
                    for (const auto& line : captured) {
                        if (line.message.find("hardware RTC's time") != std::string::npos) {
                            opt_out_text |=
                                line.message.find("syncSystemClockFromClients is off") != std::string::npos &&
                                line.message.find("Use the web UI's Sync Time") != std::string::npos;
                        }
                    }
                    EXPECT(opt_out_text);
                }
                registry.unregister_device(alpacacore::DeviceType::Telescope, 9808);
            }

            alpacacore::logging::set_log_sink(previous_sink);
        }

        // The RTC probe runs at startup and on the server's timer, never on a
        // request path (issue #314). On a bus-attached RTC the probe is an
        // I2C transaction that can block for the adapter timeout, and the two
        // readers are the ITelescopeV4 connect initiator -- timed against the
        // 1 s STANDARD target, with the connection op mutex held -- and the
        // description endpoint the web UI polls.
        {
            auto probe_calls = std::make_shared<int>(0);
            alpacahttp::Router clock_router;
            clock_router.set_host_clock_hooks([] { return false; },
                                              [](std::chrono::system_clock::time_point, std::string&) { return true; },
                                              [probe_calls] {
                                                  ++*probe_calls;
                                                  return true;
                                              });
            // Priming happened once, at install. Since open-astro#399 that is
            // the refresh_rtc() at the end of HostClock::set_hooks(): the
            // Router's own clock was constructed before these hooks existed
            // and ran the REAL host_booted_from_rtc(), which this counter
            // never sees.
            EXPECT(*probe_calls == 1);

            auto scope_e = std::make_shared<TelescopeClockStubDriver>(9806);
            EXPECT(registry.register_device(scope_e));

            // Every path that reads the answer, hammered: the description
            // endpoint the web UI polls, both connect paths, and a UTCDate
            // write. None of them may probe.
            for (int i = 0; i < 5; ++i) {
                route_request(clock_router, "GET", "/management/v1/description");
            }
            route_request(clock_router, "PUT", "/api/v1/telescope/9806/connected", "Connected=true");
            route_request(clock_router, "PUT", "/api/v1/telescope/9806/connected", "Connected=false");
            route_request(clock_router, "PUT", "/api/v1/telescope/9806/connect", "");
            route_request(clock_router, "PUT", "/api/v1/telescope/9806/utcdate", client_utc_body);
            EXPECT(*probe_calls == 1);

            // The readout still works after the clock was stepped. This asserts
            // the "client" branch of source(), which returns before consulting
            // has_rtc() at all -- the cached RTC answer is covered by the rtc
            // case below, not by this line.
            const auto desc = nlohmann::json::parse(
                route_request(clock_router, "GET", "/management/v1/description").body(), nullptr, false);
            EXPECT(!desc.is_discarded() && desc["Value"]["ClockSource"] == "client");
            EXPECT(*probe_calls == 1);

            // The off-request-path refresh the server's RTC probe thread calls is
            // the only thing that re-probes.
            clock_router.refresh_rtc_probe();
            EXPECT(*probe_calls == 2);

            registry.unregister_device(alpacacore::DeviceType::Telescope, 9806);
        }

        registry.unregister_device(alpacacore::DeviceType::Telescope, 9801);
    }
}
