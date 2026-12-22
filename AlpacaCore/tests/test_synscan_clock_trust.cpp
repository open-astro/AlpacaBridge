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

// Host clock trust at connect and the host clock re-sync (open-astro#2419 follow-up).
//
// A SynScan hand controller keeps its own clock and aims every GOTO by it, so with syncTimeOnConnect on the driver
// writes the host clock into it (`H`) only while util::HostClockTrust::trusted(), and writes it again from
// on_host_clock_changed() once the host clock is trusted or steps. These cases force the trust answer through the
// ClientUtcWarning probe seam and wait on the driver's task clock (FakeTaskClock), never on a sleep.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/client_utc_warning.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <ctime>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_task_clock.h"

namespace {

namespace sc = alpacacore::vendor::synscan;
using alpacacore::util::HostClockEvent;
using std::chrono::milliseconds;

constexpr milliseconds kBound{5000};

// Forces HostClockTrust::trusted() through the kernel probe seam and clears the latch, on entry and on exit.
class TrustGuard {
public:
    explicit TrustGuard(bool synchronized) : synchronized_(std::make_shared<std::atomic<bool>>(synchronized)) {
        alpacacore::util::HostClockTrust::reset_for_testing();
        auto flag = synchronized_;
        alpacacore::util::ClientUtcWarning::set_host_synchronized_probe([flag] { return flag->load(); });
    }
    ~TrustGuard() {
        alpacacore::util::ClientUtcWarning::set_host_synchronized_probe(nullptr);
        alpacacore::util::HostClockTrust::reset_for_testing();
    }
    TrustGuard(const TrustGuard&) = delete;
    TrustGuard& operator=(const TrustGuard&) = delete;
    void set(bool synchronized) { synchronized_->store(synchronized); }

private:
    std::shared_ptr<std::atomic<bool>> synchronized_;
};

// Captures the SynScan log lines; remembers the thread of the re-sync's "waits for the motion" line.
class LogCapture {
public:
    LogCapture() {
        alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Info);
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
                if (component != "SynScan") return;
                std::lock_guard<std::mutex> lock(mutex_);
                lines_.push_back({level, std::string(message)});
                if (message.find("re-sync waits for the motion to end") != std::string_view::npos) {
                    waiter_ = std::this_thread::get_id();
                    cv_.notify_all();
                }
            });
    }
    ~LogCapture() {
        alpacacore::logging::set_log_sink(previous_sink_);
        alpacacore::logging::set_log_level(previous_level_);
    }
    LogCapture(const LogCapture&) = delete;
    LogCapture& operator=(const LogCapture&) = delete;
    int count(alpacacore::logging::LogLevel level, std::string_view text) {
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<int>(std::count_if(lines_.begin(), lines_.end(), [&](const auto& line) {
            return line.first == level && line.second.find(text) != std::string::npos;
        }));
    }
    std::optional<std::thread::id> wait_for_motion_waiter(milliseconds bound) {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait_for(lock, bound, [this] { return waiter_.has_value(); });
        return waiter_;
    }

private:
    alpacacore::logging::LogSink previous_sink_ = alpacacore::logging::get_log_sink();
    alpacacore::logging::LogLevel previous_level_ = alpacacore::logging::get_log_level();
    std::mutex mutex_;
    std::condition_variable cv_;
    std::vector<std::pair<alpacacore::logging::LogLevel, std::string>> lines_;
    std::optional<std::thread::id> waiter_;
};

// The handset: records every command, answers the connect's queries, and reports the mount clock 2020-01-02
// 03:04:05 UTC (zone 0, no DST) to `h`. A 'w' (site read) can be held until released, and so can the next 'p' (pier
// side read) once armed. `L` answers goto_in_progress (a GOTO started from the keypad, which the driver never sent).
struct FakeHandset {
    std::mutex mutex;
    std::condition_variable cv;
    std::vector<std::string> commands;
    std::atomic<bool> goto_in_progress{false};
    std::atomic<char> alignment_reply{'0'};  // the `J` byte: '0' not aligned, '\x01' aligned, anything else garbled
    bool hold_site_read = false;
    bool site_read_entered = false;
    bool hold_next_pier_read = false;
    bool pier_read_held = false;

    int count(char prefix) {
        std::lock_guard<std::mutex> lock(mutex);
        return static_cast<int>(std::count_if(commands.begin(), commands.end(),
                                              [prefix](const std::string& c) { return !c.empty() && c[0] == prefix; }));
    }
    void release_site_read() {
        {
            std::lock_guard<std::mutex> lock(mutex);
            hold_site_read = false;
        }
        cv.notify_all();
    }
    bool wait_site_read_entered(milliseconds bound) {
        std::unique_lock<std::mutex> lock(mutex);
        return cv.wait_for(lock, bound, [this] { return site_read_entered; });
    }
    void hold_next_pier_side_read() {
        std::lock_guard<std::mutex> lock(mutex);
        hold_next_pier_read = true;
    }
    bool wait_pier_read_held(milliseconds bound) {
        std::unique_lock<std::mutex> lock(mutex);
        return cv.wait_for(lock, bound, [this] { return pier_read_held; });
    }
    void release_pier_read() {
        {
            std::lock_guard<std::mutex> lock(mutex);
            pier_read_held = false;
        }
        cv.notify_all();
    }

    alpacacore::test::FakeMountServer::Responder responder() {
        return [this](const std::string& chunk) -> std::string {
            if (chunk.empty()) return "0#";
            {
                std::unique_lock<std::mutex> lock(mutex);
                commands.push_back(chunk);
                if (chunk[0] == 'w') {
                    site_read_entered = true;
                    cv.notify_all();
                    cv.wait(lock, [this] { return !hold_site_read; });
                }
                if (chunk[0] == 'p' && hold_next_pier_read) {
                    hold_next_pier_read = false;
                    pier_read_held = true;
                    cv.notify_all();
                    cv.wait(lock, [this] { return !pier_read_held; });
                }
            }
            switch (chunk[0]) {
                case 'K':
                    return std::string(1, chunk.size() > 1 ? chunk[1] : 'K') + "#";
                case 'e':
                case 'z':
                    return "12AB0500,20000500#";
                case 'E':  // the V3 (16-bit) position reads
                case 'Z':
                    return "1234,4000#";
                case 'L':
                    return goto_in_progress.load() ? "1#" : "0#";
                case 'J':
                    return std::string(1, alignment_reply.load()) + "#";
                case 'h':
                    return std::string{3, 4, 5, 1, 2, 20, 0, 0} + "#";
                case 'w':
                    return std::string(8, '\0') + "#";
                case 'm':
                    return std::string(1, static_cast<char>(50)) + "#";
                case 't':
                    return std::string(1, '\x02') + "#";
                case 'H':
                case 'R':  // the V3 GOTO
                case 'W':
                case 'P':
                case 'M':
                case 'T':
                    return "#";
                default:
                    return "0#";
            }
        };
    }
};

// Each re-sync body's end, with whether it wrote the mount clock.
class ResyncDone {
public:
    void record(bool wrote) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            results_.push_back(wrote);
        }
        cv_.notify_all();
    }
    std::optional<bool> wait(std::size_t n, milliseconds bound) {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!cv_.wait_for(lock, bound, [&] { return results_.size() >= n; })) return std::nullopt;
        return results_[n - 1];
    }
    std::size_t size() {
        std::lock_guard<std::mutex> lock(mutex_);
        return results_.size();
    }

private:
    std::mutex mutex_;
    std::condition_variable cv_;
    std::vector<bool> results_;
};

const auto kMountClock = std::chrono::sys_days{std::chrono::year{2020} / 1 / 2} + std::chrono::hours(3) +
                         std::chrono::minutes(4) + std::chrono::seconds(5);

bool near_host_now(std::chrono::system_clock::time_point utc) {
    const auto diff = utc - std::chrono::system_clock::now();
    return diff < std::chrono::seconds(30) && diff > -std::chrono::seconds(30);
}

// A fake clock, the handset and the driver, built in that order and destroyed in reverse (the driver first).
struct Rig {
    alpacacore::test::FakeTaskClock clock;
    FakeHandset handset;
    alpacacore::test::FakeMountServer server{handset.responder()};
    ResyncDone done;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    explicit Rig(bool sync_time_on_connect, sc::SynScanVersion version = sc::SynScanVersion::V4) {
        REQUIRE(server.ok());
        sc::ConnectionInfo conn;
        conn.type = sc::ConnectionType::Network;
        conn.host = "127.0.0.1";
        conn.tcp_port = server.port();
        conn.response_timeout_ms = 5000;
        driver = sc::create_synscan_telescope_with_site(0, conn, version, -33.5, 151.0, std::nullopt,
                                                        sync_time_on_connect, sc::SynScanAlignmentSetting::Auto, clock);
        sc::seams_for_testing(*driver).clock_resync_done.set([this](bool wrote) { done.record(wrote); });
    }
    ~Rig() {
        handset.release_site_read();
        handset.release_pier_read();
        driver->set_connected(false);
        driver.reset();
    }
    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;

    void connect() {
        REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
        REQUIRE(driver->get_connected());
        sc::set_status_poll_paused_for_testing(*driver, true);
    }
};

}  // namespace

TEST_CASE("SynScan host clock - an untrusted connect leaves the mount clock alone and keeps the site write",
          "[synscan][clock]") {
    TrustGuard trust(false);
    LogCapture log;
    Rig rig(true);
    rig.connect();

    CHECK(rig.handset.count('H') == 0);  // no time write
    CHECK(rig.handset.count('W') == 1);  // the configured site still goes out
    CHECK(rig.handset.count('h') == 1);  // and the mount clock is still read for UTCDate
    CHECK(rig.driver->get_utc_date() == kMountClock);
    CHECK(log.count(alpacacore::logging::LogLevel::Warn,
                    "leaving the mount clock alone until the host clock is set or a client writes UTCDate") == 1);
}

TEST_CASE("SynScan host clock - every untrusted connect warns once that the mount clock is left alone",
          "[synscan][clock]") {
    TrustGuard trust(false);
    LogCapture log;
    Rig rig(true);
    rig.connect();
    rig.driver->set_connected(false);
    rig.connect();

    CHECK(log.count(alpacacore::logging::LogLevel::Warn,
                    "leaving the mount clock alone until the host clock is set or a client writes UTCDate") == 2);
}

TEST_CASE("SynScan host clock - a trusted connect writes the host clock into the mount", "[synscan][clock]") {
    TrustGuard trust(true);
    Rig rig(true);
    rig.connect();

    CHECK(rig.handset.count('H') == 1);
    CHECK(rig.handset.count('W') == 1);
    CHECK(rig.handset.count('h') == 0);  // the write established UTC; no sample
    CHECK(near_host_now(rig.driver->get_utc_date()));
}

// The zone byte and the DST flag of the `H` write come from the host zone at the written instant.
TEST_CASE("SynScan host clock - a UTCDate write sends the host zone and DST flag", "[synscan][clock]") {
    struct RestoreTimezone {
        std::optional<std::string> previous;
        RestoreTimezone() {
            if (const auto* tz = std::getenv("TZ")) previous = tz;
        }
        ~RestoreTimezone() {
            if (previous) {
                ::setenv("TZ", previous->c_str(), 1);
            } else {
                ::unsetenv("TZ");
            }
            ::tzset();
        }
    } restore_timezone;
    REQUIRE(::setenv("TZ", "EST5EDT,M3.2.0,M11.1.0", 1) == 0);  // New York: UTC-5, UTC-4 in summer
    ::tzset();
    TrustGuard trust(false);
    Rig rig(false);
    rig.connect();

    const auto h_command = [&] {
        std::lock_guard<std::mutex> lock(rig.handset.mutex);
        const auto it = std::find_if(rig.handset.commands.rbegin(), rig.handset.commands.rend(),
                                     [](const std::string& c) { return !c.empty() && c[0] == 'H'; });
        REQUIRE(it != rig.handset.commands.rend());
        return *it;
    };
    rig.driver->set_utc_date(std::chrono::sys_days{std::chrono::year{2026} / 1 / 15} + std::chrono::hours(12));
    auto winter = h_command();
    REQUIRE(winter.size() == 9);
    CHECK(static_cast<unsigned char>(winter[7]) == 251);  // -5 h
    CHECK(winter[8] == 0);
    rig.driver->set_utc_date(std::chrono::sys_days{std::chrono::year{2026} / 7 / 15} + std::chrono::hours(12));
    auto summer = h_command();
    REQUIRE(summer.size() == 9);
    CHECK(static_cast<unsigned char>(summer[7]) == 251);  // the standard zone: DST is the flag
    CHECK(summer[8] == 1);
}

TEST_CASE("SynScan host clock - a UTCDate write sends the client's date and time as local fields", "[synscan][clock]") {
    struct RestoreTimezone {
        std::optional<std::string> previous;
        RestoreTimezone() {
            if (const auto* tz = std::getenv("TZ")) previous = tz;
        }
        ~RestoreTimezone() {
            if (previous) {
                ::setenv("TZ", previous->c_str(), 1);
            } else {
                ::unsetenv("TZ");
            }
            ::tzset();
        }
    } restore_timezone;
    REQUIRE(::setenv("TZ", "EST5EDT,M3.2.0,M11.1.0", 1) == 0);  // New York: UTC-4 in July
    ::tzset();
    TrustGuard trust(false);
    Rig rig(false);
    rig.connect();
    rig.driver->set_utc_date(std::chrono::sys_days{std::chrono::year{2026} / 7 / 15} + std::chrono::hours(12) +
                             std::chrono::minutes(34) + std::chrono::seconds(56));
    std::string h;
    {
        std::lock_guard<std::mutex> lock(rig.handset.mutex);
        const auto it = std::find_if(rig.handset.commands.rbegin(), rig.handset.commands.rend(),
                                     [](const std::string& c) { return !c.empty() && c[0] == 'H'; });
        REQUIRE(it != rig.handset.commands.rend());
        h = *it;
    }
    // hour, minute, second, month, day, year, zone, DST: 12:34:56 UTC is 08:34:56 local
    CHECK(h == std::string{'H', 8, 34, 56, 7, 15, 26, static_cast<char>(251), 1});
}

TEST_CASE("SynScan host clock - a UTCDate write in winter sends the DST flag off", "[synscan][clock]") {
    struct RestoreTimezone {
        std::optional<std::string> previous;
        RestoreTimezone() {
            if (const auto* tz = std::getenv("TZ")) previous = tz;
        }
        ~RestoreTimezone() {
            if (previous) {
                ::setenv("TZ", previous->c_str(), 1);
            } else {
                ::unsetenv("TZ");
            }
            ::tzset();
        }
    } restore_timezone;
    REQUIRE(::setenv("TZ", "EST5EDT,M3.2.0,M11.1.0", 1) == 0);  // New York: UTC-5 in January
    ::tzset();
    TrustGuard trust(false);
    Rig rig(false);
    rig.connect();
    rig.driver->set_utc_date(std::chrono::sys_days{std::chrono::year{2026} / 1 / 15} + std::chrono::hours(12) +
                             std::chrono::minutes(34) + std::chrono::seconds(56));
    std::string h;
    {
        std::lock_guard<std::mutex> lock(rig.handset.mutex);
        const auto it = std::find_if(rig.handset.commands.rbegin(), rig.handset.commands.rend(),
                                     [](const std::string& c) { return !c.empty() && c[0] == 'H'; });
        REQUIRE(it != rig.handset.commands.rend());
        h = *it;
    }
    CHECK(h == std::string{'H', 7, 34, 56, 1, 15, 26, static_cast<char>(251), 0});
}

TEST_CASE("SynScan host clock - a refused re-sync worker logs the failure and the next event retries",
          "[synscan][clock]") {
    TrustGuard trust(false);
    LogCapture log;
    Rig rig(true);
    rig.connect();
    trust.set(true);
    sc::seams_for_testing(*rig.driver).clock_resync_spawn.set([first = true](std::function<void()> body) mutable {
        if (std::exchange(first, false)) throw std::runtime_error("re-sync worker unavailable");
        return std::thread(std::move(body));
    });
    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::BecameTrusted, milliseconds(0)});
    CHECK(rig.handset.count('H') == 0);
    CHECK(log.count(alpacacore::logging::LogLevel::Warn, "Could not start the mount clock re-sync") == 1);

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(5000)});
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(true));
    CHECK(rig.handset.count('H') == 1);
}

TEST_CASE("SynScan host clock - the host clock becoming trusted while connected re-syncs the mount clock",
          "[synscan][clock]") {
    TrustGuard trust(false);
    Rig rig(true);
    rig.connect();
    REQUIRE(rig.handset.count('H') == 0);
    REQUIRE(rig.driver->get_utc_date() == kMountClock);

    trust.set(true);
    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::BecameTrusted, milliseconds(0)});
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(true));
    CHECK(rig.handset.count('H') == 1);
    CHECK(near_host_now(rig.driver->get_utc_date()));
}

TEST_CASE("SynScan host clock - a host clock step while connected re-syncs the mount clock", "[synscan][clock]") {
    TrustGuard trust(true);
    LogCapture log;
    Rig rig(true);
    rig.connect();
    REQUIRE(rig.handset.count('H') == 1);

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(5000)});
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(true));
    CHECK(rig.handset.count('J') == 1);  // asked, and the handset said it is not aligned
    CHECK(rig.handset.count('H') == 2);
    CHECK(log.count(alpacacore::logging::LogLevel::Info,
                    "Host clock stepped by 5000 ms; the mount clock was set from the host clock") == 1);
}

// A star-aligned hand controller aims by a pointing model built on its clock: the re-sync asks `J` in its own wire
// turn and leaves the clock alone. The connect still writes it (the session starts there).
TEST_CASE("SynScan host clock - a trusted connect to an aligned handset still writes the mount clock",
          "[synscan][clock]") {
    alpacacore::test::HostClockTrustGuard trust(true);
    Rig rig(true);
    rig.handset.alignment_reply.store('\x01');
    rig.connect();

    CHECK(rig.handset.count('H') == 1);
    CHECK(near_host_now(rig.driver->get_utc_date()));
}

TEST_CASE("SynScan host clock - a re-sync leaves an aligned handset's clock alone", "[synscan][clock]") {
    alpacacore::test::HostClockTrustGuard trust(true);
    LogCapture log;
    Rig rig(true);
    rig.connect();
    REQUIRE(rig.handset.count('H') == 1);
    rig.handset.alignment_reply.store('\x01');

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(5000)});
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(false));
    CHECK(rig.handset.count('J') == 1);
    CHECK(rig.handset.count('H') == 1);  // no re-sync write
    CHECK(log.count(alpacacore::logging::LogLevel::Info,
                    "Host clock stepped by 5000 ms; the hand controller is star aligned, so the re-sync leaves its "
                    "clock alone; a client UTCDate write or a reconnect still sets it") == 1);
    CHECK(log.count(alpacacore::logging::LogLevel::Info, "the mount clock was set from the host clock") == 0);

    // A client UTCDate write still sets an aligned handset's clock.
    const auto client = std::chrono::sys_days{std::chrono::year{2001} / 1 / 2};
    rig.driver->set_utc_date(client);
    CHECK(rig.handset.count('H') == 2);
}

TEST_CASE("SynScan host clock - a re-sync whose alignment query fails writes nothing", "[synscan][clock]") {
    alpacacore::test::HostClockTrustGuard trust(true);
    LogCapture log;
    Rig rig(true);
    rig.connect();
    REQUIRE(rig.handset.count('H') == 1);
    rig.handset.alignment_reply.store('X');  // neither aligned nor not aligned: no answer

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::BecameTrusted, milliseconds(0)});
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(false));
    CHECK(rig.handset.count('J') == 1);
    CHECK(rig.handset.count('H') == 1);
    CHECK(log.count(alpacacore::logging::LogLevel::Warn,
                    "Host clock became trusted; the hand controller's alignment query failed, so the re-sync leaves "
                    "the mount clock alone: Invalid reply to SynScan alignment query") == 1);
}

TEST_CASE("SynScan host clock - no re-sync with syncTimeOnConnect off", "[synscan][clock]") {
    TrustGuard trust(true);
    Rig rig(false);
    rig.connect();
    REQUIRE(rig.handset.count('H') == 0);

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::BecameTrusted, milliseconds(0)});
    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(-4000)});
    CHECK(sc::clock_resync_starts_for_testing(*rig.driver) == 0);  // started on the calling thread, or never
    CHECK(rig.handset.count('H') == 0);
}

TEST_CASE("SynScan host clock - no re-sync while disconnected", "[synscan][clock]") {
    TrustGuard trust(true);
    Rig rig(true);

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(5000)});
    CHECK(sc::clock_resync_starts_for_testing(*rig.driver) == 0);

    rig.connect();
    REQUIRE(rig.handset.count('H') == 1);  // the connect's own write; no re-sync inherited from before it
    rig.driver->set_connected(false);
    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::BecameTrusted, milliseconds(0)});
    CHECK(sc::clock_resync_starts_for_testing(*rig.driver) == 0);
    CHECK(rig.handset.count('H') == 1);
}

TEST_CASE("SynScan host clock - a host clock change while it is still untrusted writes nothing", "[synscan][clock]") {
    TrustGuard trust(false);
    Rig rig(true);
    rig.connect();

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(5000)});
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(false));
    CHECK(rig.handset.count('H') == 0);
    CHECK(rig.driver->get_utc_date() == kMountClock);
}

TEST_CASE("SynScan host clock - a re-sync waits for a MoveAxis to end before it writes the mount clock",
          "[synscan][clock]") {
    TrustGuard trust(false);
    LogCapture log;
    Rig rig(true);
    rig.connect();
    rig.driver->move_axis(0, 0.5);
    REQUIRE(rig.driver->get_slewing());

    trust.set(true);
    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::BecameTrusted, milliseconds(0)});
    const auto body = log.wait_for_motion_waiter(kBound);
    REQUIRE(body.has_value());
    REQUIRE(rig.clock.wait_for_waiter_thread(*body, kBound));  // parked in its motion wait
    CHECK(rig.handset.count('H') == 0);
    CHECK(rig.done.size() == 0);

    rig.driver->move_axis(0, 0.0);
    REQUIRE_FALSE(rig.driver->get_slewing());
    rig.clock.advance(std::chrono::seconds(1));
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(true));
    CHECK(rig.handset.count('H') == 1);
    CHECK(near_host_now(rig.driver->get_utc_date()));
}

// A V3 GOTO's landing gate reads the position on the slew slot with the Slewing window cleared, no jog and the
// handset's `L` at 0: only the driver's own motion state (the GOTO still owns the mount) says it may still move.
TEST_CASE("SynScan host clock - a re-sync waits for a V3 GOTO's landing gate to end", "[synscan][clock]") {
    TrustGuard trust(true);
    LogCapture log;
    // Shared, so a body thread never outlives what it writes.
    const auto body_thread = std::make_shared<std::atomic<std::thread::id>>();
    Rig rig(true, sc::SynScanVersion::V3);
    sc::seams_for_testing(*rig.driver).slew_spawn.set([body_thread](std::function<void()> body) {
        return std::thread([body_thread, body = std::move(body)] {
            body_thread->store(std::this_thread::get_id());
            body();
        });
    });
    rig.connect();
    REQUIRE(rig.handset.count('H') == 1);
    const int reads_before = rig.handset.count('E');

    // Aimed where the fake points ("1234,4000"): the handset never reports it, and after the 2 s start grace the
    // body reads the position (the at-target check, then the gate's first read) and waits for the next.
    rig.driver->slew_to_coordinates_async(0x1234 / 65536.0 * 24.0, 90.0);
    const auto step_body = [&] {
        const auto body = body_thread->load();
        if (body == std::thread::id{} || !rig.clock.wait_for_waiter_thread(body, milliseconds(50))) return;
        rig.clock.advance(milliseconds(250));
        REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    };
    const auto real_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (rig.handset.count('E') < reads_before + 2 && std::chrono::steady_clock::now() < real_deadline) step_body();
    REQUIRE(rig.handset.count('E') >= reads_before + 2);
    REQUIRE(rig.clock.wait_for_waiter_thread(body_thread->load(), kBound));  // parked in the gate's wait
    REQUIRE(rig.driver->get_slewing());

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(3000)});
    const auto waiter = log.wait_for_motion_waiter(kBound);
    REQUIRE(waiter.has_value());
    REQUIRE(rig.clock.wait_for_waiter_thread(*waiter, kBound));
    CHECK(rig.handset.count('H') == 1);
    CHECK(rig.done.size() == 0);

    // The fake mount reads still: the gate passes, the slew ends and the re-sync writes at its next look.
    CHECK(alpacacore::test::step_until(rig.clock, [&] { return rig.done.size() == 1; }));
    CHECK(rig.done.wait(1, kBound) == std::optional<bool>(true));
    CHECK(rig.handset.count('H') == 2);
}

TEST_CASE("SynScan PulseGuide - a keypad slew detected at the preceding wire turn refuses the guide",
          "[synscan][clock][pulseguiding]") {
    TrustGuard trust(true);
    alpacacore::test::Latch clock_turn;
    std::atomic<int> tickets{0};
    Rig rig(true);
    rig.connect();
    sc::set_status_poll_paused_for_testing(*rig.driver, true);
    const int commands = rig.handset.count('P');
    sc::seams_for_testing(*rig.driver).wire_turn_wait.set([&] {
        if (++tickets == 1) {
            clock_turn.block();
        } else {
            // The pulse already read L=0. The preceding clock check now sees L=1.
            rig.handset.goto_in_progress = true;
            clock_turn.release();
        }
    });
    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(5000)});
    REQUIRE(clock_turn.wait_entered());
    alpacacore::test::require_alpaca_error([&] { rig.driver->pulse_guide(0, 500); },
                                           alpacacore::AlpacaError::InvalidOperation);
    sc::seams_for_testing(*rig.driver).wire_turn_wait.set({});
    CHECK(tickets.load() == 2);
    CHECK(rig.handset.count('P') == commands);
}

// The re-sync's first motion check runs before its wire turn and can find nothing: a PulseGuide holds the turn from
// its pier side read to its rate command and sets its pulse flags only then. The check at the turn is what keeps
// the `H` out of the pulse.
TEST_CASE("SynScan host clock - a re-sync queued behind a PulseGuide's wire turn waits for the pulse",
          "[synscan][clock]") {
    TrustGuard trust(true);
    LogCapture log;
    Rig rig(true);
    rig.connect();
    REQUIRE(rig.handset.count('H') == 1);

    std::mutex queued_mutex;
    std::condition_variable queued_cv;
    int queued = 0;
    struct ClearTurnHook {  // before the hook's captures die, on every path
        alpacacore::TelescopeDriver& driver;
        ~ClearTurnHook() { sc::seams_for_testing(driver).wire_turn_wait.set(nullptr); }
    } clear_turn_hook{*rig.driver};
    sc::seams_for_testing(*rig.driver).wire_turn_wait.set([&] {
        {
            std::lock_guard<std::mutex> lock(queued_mutex);
            ++queued;
        }
        queued_cv.notify_all();
    });
    rig.handset.hold_next_pier_side_read();
    std::exception_ptr pulse_error;
    std::thread pulse([&] {
        try {
            rig.driver->pulse_guide(0, 500);  // North: the Dec axis, which reads the pier side
        } catch (...) {
            pulse_error = std::current_exception();
        }
    });
    struct JoinPulse {
        FakeHandset& handset;
        std::thread& thread;
        ~JoinPulse() {
            handset.release_pier_read();
            if (thread.joinable()) thread.join();
        }
    } join_pulse{rig.handset, pulse};
    REQUIRE(rig.handset.wait_pier_read_held(kBound));  // the pulse holds the wire turn here
    const int queued_by_pulse = [&] {
        std::lock_guard<std::mutex> lock(queued_mutex);
        return queued;
    }();

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(2000)});
    {
        // The re-sync found no motion yet and took a ticket behind the pulse.
        std::unique_lock<std::mutex> lock(queued_mutex);
        REQUIRE(queued_cv.wait_for(lock, kBound, [&] { return queued > queued_by_pulse; }));
    }
    sc::seams_for_testing(*rig.driver).wire_turn_wait.set(nullptr);
    rig.handset.release_pier_read();
    pulse.join();
    REQUIRE_FALSE(pulse_error);

    const auto body = log.wait_for_motion_waiter(kBound);
    REQUIRE(body.has_value());
    REQUIRE(rig.clock.wait_for_waiter_thread(*body, kBound));  // at its turn it saw the pulse and waits
    // The paused status poll, the re-sync and the pulse's stop body, which the pulse started after its turn: each
    // advance below must find the stop body's wait already stamped from the pulse start.
    REQUIRE(rig.clock.wait_for_waiters(3, kBound));
    CHECK(rig.handset.count('H') == 1);
    CHECK(rig.done.size() == 0);

    // The pulse's stop body wakes and ends; the pulse still counts until its completion delay is over (1.5 s).
    rig.clock.advance(milliseconds(500));
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    rig.clock.advance(milliseconds(500));  // the re-sync wakes inside the completion delay and waits again
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    CHECK(rig.handset.count('H') == 1);
    CHECK(rig.done.size() == 0);

    rig.clock.advance(std::chrono::seconds(1));
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(true));
    CHECK(rig.handset.count('H') == 2);
    CHECK(near_host_now(rig.driver->get_utc_date()));
}

// On a V3 handset an async GOTO body waits for the GOTO's end and its landing gate (#2412), on the task clock. The
// GOTO aims at where the fake already points ("1234,4000"), so it lands without the handset ever reporting it in
// progress. The re-sync asks the handset at its turn.
TEST_CASE("SynScan host clock - a re-sync after a landed V3 GOTO writes the mount clock", "[synscan][clock]") {
    TrustGuard trust(true);
    Rig rig(true, sc::SynScanVersion::V3);
    // The slew body's end; shared, so a body thread never outlives what it signals.
    struct SlewEnd {
        std::mutex mutex;
        std::condition_variable cv;
        bool ended = false;
        std::atomic<std::thread::id> thread{};
    };
    const auto slew_end = std::make_shared<SlewEnd>();
    sc::seams_for_testing(*rig.driver).slew_spawn.set([slew_end](std::function<void()> body) {
        return std::thread([slew_end, body = std::move(body)] {
            slew_end->thread.store(std::this_thread::get_id());
            body();
            {
                std::lock_guard<std::mutex> lock(slew_end->mutex);
                slew_end->ended = true;
            }
            slew_end->cv.notify_all();
        });
    });
    rig.connect();
    REQUIRE(rig.handset.count('H') == 1);

    rig.driver->slew_to_coordinates_async(0x1234 / 65536.0 * 24.0, 90.0);
    const auto ended = [&] {
        std::lock_guard<std::mutex> lock(slew_end->mutex);
        return slew_end->ended;
    };
    // Steps only while the body's own thread waits on the clock, so no step lands while it is on the socket.
    const auto real_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (!ended() && std::chrono::steady_clock::now() < real_deadline) {
        const auto body = slew_end->thread.load();
        if (body == std::thread::id{} || !rig.clock.wait_for_waiter_thread(body, milliseconds(50))) continue;
        rig.clock.advance(milliseconds(250));
        REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    }
    {
        std::unique_lock<std::mutex> lock(slew_end->mutex);
        REQUIRE(slew_end->cv.wait_for(lock, kBound, [&] { return slew_end->ended; }));
    }
    REQUIRE(rig.handset.count('R') == 1);
    rig.clock.advance(std::chrono::seconds(12));  // past the slew's forced-Slewing window
    sc::poll_status_now_for_testing(*rig.driver);
    REQUIRE_FALSE(rig.driver->get_slewing());  // landed: the handset's `L` says so

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(2000)});
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(true));
    CHECK(rig.handset.count('H') == 2);
    CHECK(near_host_now(rig.driver->get_utc_date()));
}

TEST_CASE("SynScan host clock - a client UTCDate write after the host clock change wins over the re-sync",
          "[synscan][clock]") {
    TrustGuard trust(true);
    LogCapture log;
    Rig rig(true);
    rig.connect();
    REQUIRE(rig.handset.count('H') == 1);
    // Holds the re-sync after it was decided. A pulse, not a MoveAxis: a client UTCDate write is refused while a
    // MoveAxis runs (#2412), and a pulse guide is motion to the re-sync only.
    rig.driver->pulse_guide(0, 30000);

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(3000)});
    const auto body = log.wait_for_motion_waiter(kBound);
    REQUIRE(body.has_value());
    REQUIRE(rig.clock.wait_for_waiter_thread(*body, kBound));

    const auto client = std::chrono::sys_days{std::chrono::year{2001} / 1 / 2};
    rig.driver->set_utc_date(client);  // never waits for the re-sync's motion wait
    REQUIRE(rig.handset.count('H') == 2);
    rig.driver->abort_slew();  // ends the pulse
    rig.clock.advance(std::chrono::seconds(1));
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(false));
    CHECK(rig.handset.count('H') == 2);
    CHECK(rig.driver->get_utc_date() == client + std::chrono::seconds(1));
}

TEST_CASE("SynScan host clock - a re-sync waiting for motion writes nothing once the link is lost",
          "[synscan][clock]") {
    TrustGuard trust(true);
    LogCapture log;
    Rig rig(true);
    rig.connect();
    rig.driver->move_axis(0, 0.5);

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::BecameTrusted, milliseconds(0)});
    const auto body = log.wait_for_motion_waiter(kBound);
    REQUIRE(body.has_value());
    REQUIRE(rig.clock.wait_for_waiter_thread(*body, kBound));
    rig.driver->move_axis(0, 0.0);  // the motion ends, so only the lost link can stop the write
    const int writes = rig.handset.count('H');

    REQUIRE(rig.server.drop_connections());
    sc::poll_status_now_for_testing(*rig.driver);  // the read meets the closed socket
    REQUIRE_FALSE(rig.driver->get_connected());
    rig.clock.advance(std::chrono::seconds(1));
    CHECK(rig.done.wait(1, kBound) == std::optional<bool>(false));
    CHECK(log.count(alpacacore::logging::LogLevel::Warn, "re-sync") == 0);  // no read or write was tried
    CHECK(rig.handset.count('H') == writes);
}

TEST_CASE("SynScan host clock - a disconnect ends a re-sync waiting for motion without a write", "[synscan][clock]") {
    TrustGuard trust(true);
    LogCapture log;
    Rig rig(true);
    rig.connect();
    rig.driver->move_axis(1, 0.5);

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::BecameTrusted, milliseconds(0)});
    const auto body = log.wait_for_motion_waiter(kBound);
    REQUIRE(body.has_value());
    REQUIRE(rig.clock.wait_for_waiter_thread(*body, kBound));
    const int writes = rig.handset.count('H');

    rig.driver->set_connected(false);
    CHECK(rig.done.size() == 1);  // drained: the body ended before the disconnect returned
    CHECK(rig.done.wait(1, milliseconds(0)) == std::optional<bool>(false));
    CHECK(rig.handset.count('H') == writes);
}

TEST_CASE("SynScan host clock - a host clock change during a connect is acted on once the connect returns",
          "[synscan][clock]") {
    TrustGuard trust(false);
    Rig rig(true);
    {
        std::lock_guard<std::mutex> lock(rig.handset.mutex);
        rig.handset.hold_site_read = true;  // the `w` comes after the connect's trust check
    }
    std::thread connecting([&] { rig.driver->set_connected(true); });
    REQUIRE(rig.handset.wait_site_read_entered(kBound));
    CHECK(rig.handset.count('H') == 0);

    trust.set(true);
    // The hook never waits for the connect: it must return while the handshake is still held.
    auto hook = std::async(std::launch::async, [&] {
        rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::BecameTrusted, milliseconds(0)});
    });
    REQUIRE(hook.wait_for(kBound) == std::future_status::ready);
    CHECK(sc::clock_resync_starts_for_testing(*rig.driver) == 0);

    rig.handset.release_site_read();
    connecting.join();
    REQUIRE(rig.driver->get_connected());
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(true));
    CHECK(rig.handset.count('H') == 1);
}

// The re-sync's first motion check runs before it takes its wire turn; a GOTO started from the handset's keypad
// between that check and the turn is one the driver never sent, so only the `L` the re-sync asks at its turn sees it.
// The turn wait hook starts it there, on the re-sync's own thread, after the hook fired and before the `H` could go
// out.
TEST_CASE("SynScan host clock - a handset GOTO that starts before the re-sync's wire turn defers the write",
          "[synscan][clock]") {
    alpacacore::test::HostClockTrustGuard trust(true);
    LogCapture log;
    Rig rig(true);
    rig.connect();
    REQUIRE(rig.handset.count('H') == 1);

    std::atomic<bool> armed{true};
    struct ClearTurnHook {  // before `armed` dies, on every path
        alpacacore::TelescopeDriver& driver;
        ~ClearTurnHook() { sc::seams_for_testing(driver).wire_turn_wait.set(nullptr); }
    } clear_turn_hook{*rig.driver};
    sc::seams_for_testing(*rig.driver).wire_turn_wait.set([&] {
        if (armed.exchange(false)) rig.handset.goto_in_progress.store(true);
    });
    const int slew_reads = rig.handset.count('L');

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(2000)});
    const auto body = log.wait_for_motion_waiter(kBound);
    REQUIRE(body.has_value());
    REQUIRE(rig.clock.wait_for_waiter_thread(*body, kBound));  // at its turn the `L` said slewing, and it waits
    CHECK_FALSE(armed.load());                                 // the GOTO started in the re-sync's own turn wait
    CHECK(rig.handset.count('L') == slew_reads + 1);
    CHECK(rig.handset.count('H') == 1);
    CHECK(rig.done.size() == 0);

    sc::seams_for_testing(*rig.driver).wire_turn_wait.set(nullptr);
    rig.handset.goto_in_progress.store(false);  // the keypad GOTO lands
    rig.clock.advance(std::chrono::seconds(1));
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(true));
    CHECK(rig.handset.count('H') == 2);
    CHECK(near_host_now(rig.driver->get_utc_date()));
}

// A change the timer thread records while another thread holds the transition lock stays pending until that holder
// lets go; when a connect takes the lock first, the connect's own trust check covers the change, and the connect drops
// it rather than re-syncing again once it returns. The connect-start hook leaves one pending at exactly that point.
TEST_CASE("SynScan host clock - a reconnect drops a host clock change left pending at its start", "[synscan][clock]") {
    alpacacore::test::HostClockTrustGuard trust(true);
    Rig rig(true);
    rig.connect();
    REQUIRE(rig.handset.count('H') == 1);
    rig.driver->set_connected(false);
    REQUIRE(rig.done.size() == 0);

    std::atomic<int> hook_runs{0};
    std::atomic<bool> change_returned{false};
    // The timer thread's call lives out here, not in the hook: a hook that waited for transition_mutex_ would
    // deadlock a future destroyed inside the hook (its destructor joins the call, under the connect's lock), and the
    // case would hang instead of failing. Out here it is joined only after the connect has let go.
    std::future<void> change;
    struct ClearConnectHook {  // before the hook's captures die, on every path
        alpacacore::TelescopeDriver& driver;
        ~ClearConnectHook() { sc::seams_for_testing(driver).connect_start.set(nullptr); }
    } clear_connect_hook{*rig.driver};
    sc::seams_for_testing(*rig.driver).connect_start.set([&] {
        ++hook_runs;
        // While this connect holds the transition lock: the call records the change and returns at once.
        change = std::async(std::launch::async, [&] {
            rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(4000)});
        });
        change_returned.store(change.wait_for(kBound) == std::future_status::ready);
    });

    rig.connect();
    CHECK(hook_runs.load() == 1);
    CHECK(change_returned.load());
    REQUIRE(change.valid());
    REQUIRE(change.wait_for(kBound) == std::future_status::ready);  // joined after the connect let go
    CHECK(sc::clock_resync_starts_for_testing(*rig.driver) == 0);   // started on the connecting thread, or never
    CHECK(rig.handset.count('H') == 2);                             // the reconnect's own write, and only it
    CHECK(rig.done.size() == 0);
}

// #2685: call_stepping() steps the task clock only while the call, or a thread it started, is parked on it; the paused
// poll was parked before the call and does not count. So a call held in real time (a slow wire reply on a slow runner)
// never moves the clock and cannot age the paused poll's held frame past util::kLinkStalenessBound. The call below
// waits in real time for 300 ms, or until the clock is 31 s on: a helper that steps the clock whatever the call is
// doing moves it while the call is off it, and the RightAscension read can then find the frame lost.
TEST_CASE("SynScan host clock - a stepped call held in real time does not age the paused poll's frame (#2685)",
          "[synscan][clock][driver_rig]") {
    TrustGuard trust(true);
    Rig rig(false);
    rig.connect();
    const auto start = rig.clock.now();
    REQUIRE_NOTHROW(alpacacore::test::call_stepping(rig.clock, [&] {
        const auto give_up = std::chrono::steady_clock::now() + milliseconds(300);
        while (rig.clock.now() < start + std::chrono::seconds(31) && std::chrono::steady_clock::now() < give_up) {
            std::this_thread::sleep_for(milliseconds(1));
        }
        CHECK_NOTHROW(rig.driver->get_right_ascension());
    }));
    // The call never parked, so the clock must not have moved at all (the paused poll is a parked waiter, but it is
    // not the call): a bounded rate would still latch the loss on a call held for 13 s.
    CHECK(rig.clock.now() - start < milliseconds(50));
}

TEST_CASE("SynScan host clock - a re-sync whose clock write fails logs it and writes nothing", "[synscan][clock]") {
    TrustGuard trust(true);
    LogCapture log;
    Rig rig(true);
    rig.connect();
    REQUIRE(rig.handset.count('H') == 1);
    struct ClearFault {
        ~ClearFault() { sc::SynScanProtocolWrapper::instance().set_send_fault_for_testing({}); }
    } clear_fault;
    sc::SynScanProtocolWrapper::instance().set_send_fault_for_testing(
        [](const std::string& command) { return !command.empty() && command[0] == 'H' ? EHOSTUNREACH : 0; });

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(5000)});
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(false));
    CHECK(rig.handset.count('H') == 1);  // the second write never left the host
    CHECK(log.count(alpacacore::logging::LogLevel::Warn,
                    "Host clock stepped by 5000 ms; the mount clock re-sync failed, the mount clock is left as it "
                    "was: Failed to send command to mount") == 1);
}

TEST_CASE("SynScan host clock - a re-sync gives up once the mount has moved for the whole motion bound",
          "[synscan][clock]") {
    TrustGuard trust(false);
    LogCapture log;
    Rig rig(true);
    rig.connect();
    rig.driver->move_axis(0, 0.5);
    trust.set(true);
    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::BecameTrusted, milliseconds(0)});
    const auto body = log.wait_for_motion_waiter(kBound);
    REQUIRE(body.has_value());
    REQUIRE(rig.clock.wait_for_waiter_thread(*body, kBound));
    // The MoveAxis is renewed inside its 60 s cap, so the mount moves for the whole bound; one-second steps let the
    // re-sync look at every poll.
    const auto bound_s =
        std::chrono::duration_cast<std::chrono::seconds>(alpacacore::util::kHostClockResyncMotionBound);
    for (long s = 1; s <= bound_s.count() + 5 && rig.done.size() == 0; ++s) {
        if (s % 30 == 0) rig.driver->move_axis(0, 0.5);
        rig.clock.advance(std::chrono::seconds(1));
        (void)rig.clock.wait_for_woken_settled(milliseconds(200));
    }
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(false));
    CHECK(rig.handset.count('H') == 0);
    CHECK(log.count(alpacacore::logging::LogLevel::Warn, "so the re-sync gives up") == 1);
    rig.driver->move_axis(0, 0.0);
}

TEST_CASE("SynScan host clock - a done hook that throws does not escape the re-sync body", "[synscan][clock]") {
    TrustGuard trust(true);
    Rig rig(true);
    rig.connect();
    std::atomic<int> calls{0};
    sc::seams_for_testing(*rig.driver).clock_resync_done.set([&calls](bool) {
        ++calls;
        throw std::runtime_error("done hook");
    });
    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(5000)});
    REQUIRE(alpacacore::test::wait_until([&] { return calls.load() == 1; }, kBound));
    // The body ended normally: the next host clock change starts another one, which writes the clock again.
    sc::seams_for_testing(*rig.driver).clock_resync_done.set([this_rig = &rig](bool wrote) {
        this_rig->done.record(wrote);
    });
    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(5000)});
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(true));
    CHECK(rig.handset.count('H') == 3);
}

TEST_CASE("SynScan host clock - a re-sync after a client UTCDate write still writes the host clock",
          "[synscan][clock]") {
    TrustGuard trust(true);
    Rig rig(true);
    rig.connect();
    REQUIRE(rig.handset.count('H') == 1);
    CHECK(sc::clock_resync_starts_for_testing(*rig.driver) == 0);

    rig.driver->set_utc_date(std::chrono::sys_days{std::chrono::year{2001} / 1 / 2});  // before the change
    REQUIRE(rig.handset.count('H') == 2);

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(2000)});
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(true));
    CHECK(rig.handset.count('H') == 3);
    CHECK(near_host_now(rig.driver->get_utc_date()));
    CHECK(sc::clock_resync_starts_for_testing(*rig.driver) == 1);

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(2000)});
    REQUIRE(rig.done.wait(2, kBound) == std::optional<bool>(true));
    CHECK(sc::clock_resync_starts_for_testing(*rig.driver) == 2);
}

TEST_CASE("SynScan host clock - a re-sync waits for an RA PulseGuide to end", "[synscan][clock]") {
    TrustGuard trust(true);
    LogCapture log;
    Rig rig(true);
    rig.connect();
    REQUIRE(rig.handset.count('H') == 1);
    rig.driver->pulse_guide(3, 30000);  // West: the RA axis

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(3000)});
    const auto body = log.wait_for_motion_waiter(kBound);
    REQUIRE(body.has_value());
    REQUIRE(rig.clock.wait_for_waiter_thread(*body, kBound));
    CHECK(rig.handset.count('H') == 1);
    CHECK(rig.done.size() == 0);

    rig.driver->abort_slew();  // ends the pulse
    rig.clock.advance(std::chrono::seconds(1));
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(true));
    CHECK(rig.handset.count('H') == 2);
}

// The pulse's stop body outlives the IsPulseGuiding window when its stop exchange is slow, and still owes the axis a
// command: the re-sync waits for the body, not only for the window.
TEST_CASE("SynScan host clock - a re-sync waits for a pulse stop body that outlives its window", "[synscan][clock]") {
    TrustGuard trust(true);
    LogCapture log;
    Rig rig(true);
    rig.connect();
    REQUIRE(rig.handset.count('H') == 1);
    auto gate = std::make_shared<std::promise<void>>();
    struct OpenGate {  // before the rig is destroyed, so its teardown can join the held body
        std::shared_ptr<std::promise<void>> gate;
        bool opened = false;
        void open() {
            if (!std::exchange(opened, true)) gate->set_value();
        }
        ~OpenGate() { open(); }
    } open_gate{gate};
    sc::seams_for_testing(*rig.driver)
        .pulse_spawn.set([future = gate->get_future().share()](std::function<void()> body) {
            return std::thread([future, body = std::move(body)] {
                future.wait();
                body();
            });
        });
    rig.driver->pulse_guide(0, 500);
    rig.clock.advance(std::chrono::seconds(3));  // past the 500 ms pulse and its 1.5 s completion delay
    REQUIRE_FALSE(rig.driver->get_is_pulse_guiding());

    rig.driver->on_host_clock_changed(HostClockEvent{HostClockEvent::Kind::Stepped, milliseconds(3000)});
    const auto waiter = log.wait_for_motion_waiter(kBound);
    REQUIRE(waiter.has_value());
    REQUIRE(rig.clock.wait_for_waiter_thread(*waiter, kBound));
    CHECK(rig.handset.count('H') == 1);
    CHECK(rig.done.size() == 0);

    open_gate.open();
    const auto real_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (rig.done.size() == 0 && std::chrono::steady_clock::now() < real_deadline) {
        rig.clock.advance(std::chrono::seconds(1));
        (void)rig.clock.wait_for_woken_settled(milliseconds(200));
    }
    REQUIRE(rig.done.wait(1, kBound) == std::optional<bool>(true));
    CHECK(rig.handset.count('H') == 2);
}
