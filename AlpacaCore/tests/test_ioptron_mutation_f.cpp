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

// Issue #3149 (group F): cases for iOptron Mull survivors that only flaky cases had killed: the synchronous GOTO's
// landing wait and AbortSlew's hand-over, the stop check's held resend, the GOTO deadline's maximum speed after a
// reconnect, the host clock hook while disconnected, a GOTO dispatch that throws a non-standard exception, and the
// mount wrapper's serial scan and network sweep.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/syscall.h>
#include <sys/types.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_ioptron_mount.h"
#include "fake_mount_server.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"

namespace {

namespace io = alpacacore::vendor::ioptron;
using alpacacore::TelescopeDriver;
using alpacacore::test::advance_polling;
using alpacacore::test::FakeIoptronMount;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::wait_for_ioptron_connect_parked;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;

io::ConnectionInfo tcp_endpoint(int port) {
    io::ConnectionInfo info;
    info.type = io::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    return info;
}

// No configured site and no time sync, so the site is the mount's own (the fake's :GLS# site field).
std::unique_ptr<TelescopeDriver> connected_driver(FakeIoptronMount& mount, FakeTaskClock& clock) {
    auto driver = io::create_ioptron_telescope_with_site(0, tcp_endpoint(mount.port()), std::nullopt, std::nullopt,
                                                         std::nullopt, /*sync_time_on_connect=*/false, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    return driver;
}

// Holds the async slew body before it takes the operation lock until release() (or destruction).
struct HeldSlewBody {
    std::promise<void> released;
    std::shared_future<void> gate = released.get_future().share();
    bool done = false;
    std::function<void()> hook() {
        return [gate = gate] { static_cast<void>(gate.wait_for(std::chrono::seconds(20))); };
    }
    void release() {
        if (!done) released.set_value();
        done = true;
    }
    ~HeldSlewBody() { release(); }
};

std::unique_ptr<TelescopeDriver> held_body_driver(FakeIoptronMount& mount, FakeTaskClock& clock, HeldSlewBody& body) {
    auto driver = io::create_ioptron_telescope_with_slew_worker_hook(0, tcp_endpoint(mount.port()), body.hook(),
                                                                     std::nullopt, std::nullopt, {}, {}, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    return driver;
}

bool contains(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

bool wait_for_goto_dispatch(const FakeIoptronMount& mount, int sent_before = 0) {
    return wait_until([&] { return mount.count(":MS1#") > sent_before; }, 5s);
}

std::string message_of(const std::exception_ptr& error) {
    try {
        if (error) std::rethrow_exception(error);
    } catch (const std::exception& ex) {
        return ex.what();
    }
    return "";
}

// The stored failure Slewing raises, or "" when it answers.
std::string slewing_failure(TelescopeDriver& driver) {
    try {
        static_cast<void>(driver.get_slewing());
    } catch (const alpacacore::AlpacaException& ex) {
        return ex.what();
    }
    return "";
}

// ── The synchronous GOTO's landing wait ────────────────────────────────────────────────────────────────────────

// A HEM27 (no GOTO trim), with the driver built and connected in place.
struct LandingRig {
    LandingRig() : mount("0025", 0.0) {
        REQUIRE(mount.ok());
        driver = connected_driver(mount, clock);
    }
    ~LandingRig() {
        if (driver && driver->get_connected()) driver->set_connected(false);
    }
    LandingRig(const LandingRig&) = delete;
    LandingRig& operator=(const LandingRig&) = delete;

    FakeIoptronMount mount;
    FakeTaskClock clock;
    std::unique_ptr<TelescopeDriver> driver;
};

struct LandingRun {
    std::exception_ptr error;
    int reads = -1;  // the position reads (:GEP#) of the landing wait, once Slewing read false
};

// Runs SlewToCoordinates(ra, dec) on its own thread with the state poll paused, one 250 ms step of the clock each time
// the wait parks. Past the GOTO's 5 s window one poll is run by hand, so Slewing reads false and the landing wait
// starts reading the position: from then on `before_read(n)` runs before the wait's n-th landing read (0 first), with
// the wait parked. The poll stays paused when the call has returned.
LandingRun run_landing(LandingRig& rig, double ra, double dec, const std::function<void(int)>& before_read = {}) {
    auto& driver = *rig.driver;
    auto& clock = rig.clock;
    io::set_state_poll_paused_for_testing(driver, true);
    LandingRun run;
    std::atomic<bool> done{false};
    std::exception_ptr error;
    std::thread caller([&] {
        try {
            driver.slew_to_coordinates(ra, dec);
        } catch (...) {
            error = std::current_exception();
        }
        done.store(true);
    });
    const auto began = clock.now();
    const auto real_deadline = std::chrono::steady_clock::now() + 60s;
    bool polled = false;
    int base = 0;
    int next_read = 0;
    while (!done.load() && std::chrono::steady_clock::now() < real_deadline) {
        if (!clock.wait_for_waiter_thread(caller.get_id(), 20ms)) continue;
        if (!polled && clock.now() - began >= 6s) {
            io::poll_state_now_for_testing(driver);
            polled = true;
            base = rig.mount.count(":GEP#");
        }
        if (polled && before_read) before_read(next_read);
        if (polled) ++next_read;
        clock.advance(250ms);
        static_cast<void>(clock.wait_for_woken_settled(5s));
    }
    const bool returned = done.load();
    while (!done.load()) {  // a wait that never ends: release it before failing the case
        clock.advance(1h);
        std::this_thread::sleep_for(5ms);
    }
    caller.join();
    REQUIRE(returned);
    run.error = error;
    if (polled) run.reads = rig.mount.count(":GEP#") - base;
    return run;
}

}  // namespace

// Falsified by: ioptron_telescope_driver.cpp:3296 `int failed_reads = 1`: the second failed read in a row already
// fails the GOTO (and stops the mount)
TEST_CASE("iOptron telescope - a synchronous GOTO lands after its first two landing reads fail",
          "[ioptron][telescope][unit][fake][goto][landing][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    LandingRig rig;
    const int stops = rig.mount.count(":Q#");
    const auto run = run_landing(rig, 5.5, 20.0, [&](int read) {
        if (read == 0 || read == 1) rig.mount.fail_next_position_reads(1);
    });
    io::set_state_poll_paused_for_testing(*rig.driver, false);
    CHECK(message_of(run.error).empty());
    CHECK(run.reads == 3);
    CHECK(rig.mount.count(":Q#") == stops);
}

// Falsified by: ioptron_telescope_driver.cpp:3376 `slew_in_progress_ = true` once the wait owns the landing: Slewing
// reads true after the call returned, until the next poll clears it
TEST_CASE("iOptron telescope - Slewing reads false as soon as a synchronous GOTO returns and before any poll",
          "[ioptron][telescope][unit][fake][goto][landing][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    LandingRig rig;
    const auto run = run_landing(rig, 5.5, 20.0);
    REQUIRE(message_of(run.error).empty());
    REQUIRE(run.reads == 1);
    // The poll is still paused and the clock has not moved since the call returned.
    CHECK_FALSE(rig.driver->get_slewing());
    io::set_state_poll_paused_for_testing(*rig.driver, false);
}

// Falsified by: ioptron_telescope_driver.cpp:2040 abort_slew() not cancelling the motion claims: the aborted
// synchronous GOTO's landing wait still owns the mount, so its far-miss failure sends a stop of its own
TEST_CASE("iOptron telescope - after AbortSlew a synchronous GOTO's landing wait sends no stop of its own",
          "[ioptron][telescope][unit][fake][goto][abort][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    LandingRig rig;
    auto& clock = rig.clock;
    io::set_state_poll_paused_for_testing(*rig.driver, true);
    const alpacacore::test::MotionWorker check;
    io::seams_for_testing(*rig.driver).stop_verify_spawn.set(check.spawn());
    std::atomic<bool> done{false};
    std::exception_ptr error;
    std::thread caller([&] {
        try {
            rig.driver->slew_to_coordinates(5.5, 20.0);
        } catch (...) {
            error = std::current_exception();
        }
        done.store(true);
    });
    REQUIRE(wait_for_goto_dispatch(rig.mount));
    // The call waits out the GOTO's 5 s Slewing window; the abort leaves the mount 30 degrees short of the target.
    const bool parked = clock.wait_for_waiter_thread(caller.get_id(), 5s);
    rig.mount.set_position(7.5, 20.0);
    rig.driver->abort_slew();
    // AbortSlew's stop check is on the clock before time runs: one that started late found its round over and sent the
    // stop again.
    const bool checking = check.parked(clock);
    const int stops = rig.mount.count(":Q#");
    const auto real_deadline = std::chrono::steady_clock::now() + 60s;
    while (!done.load() && std::chrono::steady_clock::now() < real_deadline) {
        if (!clock.wait_for_waiter_thread(caller.get_id(), 20ms)) continue;
        clock.advance(250ms);
        static_cast<void>(clock.wait_for_woken_settled(5s));
    }
    const bool returned = done.load();
    while (!done.load()) {
        clock.advance(1h);
        std::this_thread::sleep_for(5ms);
    }
    caller.join();
    REQUIRE(parked);
    REQUIRE(checking);
    REQUIRE(returned);
    const std::string message = message_of(error);
    CHECK(contains(message, "from the target"));
    CHECK(contains(message, "a newer motion owns the mount, so no stop was sent"));
    CHECK(rig.mount.count(":Q#") == stops);
    io::set_state_poll_paused_for_testing(*rig.driver, false);
}

// ── AbortSlew's stop check and a waiting initiator ────────────────────────────────────────────────────────────

namespace {

// The state letter of thread `tid` of this process ('S' sleeping, 'R' running), or '?' when unknown.
char thread_state(pid_t tid) {
    std::ifstream stat("/proc/self/task/" + std::to_string(tid) + "/stat");
    std::string text;
    std::getline(stat, text);
    const auto close = text.rfind(')');
    return (close == std::string::npos || close + 2 >= text.size()) ? '?' : text[close + 2];
}

}  // namespace

// The stop check holds a resend due while a motion initiator waits for the operation lock. Three earlier AbortSlews
// and three FindHomes queued behind the check's position read: the resend due at that read is held whichever FindHome
// takes the lock first, and every FindHome was asleep on the lock before the read was answered.
// Falsified by: ioptron_telescope_driver.cpp:3744 InitiatorWaiting not counting the wait (the count only falls);
// :3750 release() decrementing on every call (AbortSlew's release() and its destructor each take one off)
TEST_CASE("iOptron AbortSlew - the stop check holds its resend while FindHomes wait for the wire after earlier aborts",
          "[ioptron][telescope][abort][unit][goto-safety][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));  // a hang fails, not stalls
    std::mutex log_mutex;
    bool resend_held = false;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Debug,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.find("resend held") == std::string_view::npos) return;
                                           std::lock_guard<std::mutex> lock(log_mutex);
                                           resend_held = true;
                                       });
    FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    io::ConnectionInfo info = tcp_endpoint(mount.port());
    info.response_timeout_ms = 10000;  // the held position read below is answered after 3 s
    auto driver = io::create_ioptron_telescope(0, info, clock);
    std::mutex check_mutex;
    std::thread::id check_thread;
    io::seams_for_testing(*driver).stop_verify_spawn.set([&](std::function<void()> body) {
        std::thread thread(std::move(body));
        std::lock_guard<std::mutex> lock(check_mutex);
        check_thread = thread.get_id();
        return thread;
    });
    const auto checker = [&] {
        std::lock_guard<std::mutex> lock(check_mutex);
        return check_thread;
    };
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    io::set_state_poll_paused_for_testing(*driver, true);  // only the stop check reads the position below
    mount.ignore_stops(10);
    driver->slew_to_coordinates_async(6.0, 45.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    REQUIRE(wait_until([&] { return mount.moving(); }, 5s));
    for (int abort = 0; abort < 3; ++abort) driver->abort_slew();
    REQUIRE(mount.count(":Q#") == 3);
    REQUIRE(mount.moving());

    // Three check polls (750 ms) read the mount still moving; the fourth (1 s) ends the round and would resend.
    for (int poll = 0; poll < 3; ++poll) {
        REQUIRE(clock.wait_for_waiter_thread(checker(), 5s));
        const int before = mount.count(":GEP#");
        clock.advance(250ms);
        REQUIRE(wait_until([&] { return mount.count(":GEP#") > before; }, 5s));
    }
    mount.hold_next_reply_to(":GEP", 3000ms);
    REQUIRE(clock.wait_for_waiter_thread(checker(), 5s));
    clock.advance(250ms);
    REQUIRE(mount.wait_until_holding(5s));
    // The first FindHome that takes the lock stays in its status read until the check has decided on the resend. If it
    // went on, it could claim the motion, or the other two could leave the queue, before the check looked for a waiting
    // initiator.
    mount.set_on_command([&](const std::string& command) {
        if (command != ":GLS#") return;
        static_cast<void>(wait_until(
            [&] {
                std::lock_guard<std::mutex> lock(log_mutex);
                return resend_held;
            },
            5s));
    });
    std::array<std::atomic<pid_t>, 3> tids{};
    std::vector<std::thread> homes;
    for (auto& tid : tids) {
        homes.emplace_back([&driver, &tid] {
            tid.store(static_cast<pid_t>(::syscall(SYS_gettid)));
            try {
                driver->find_home();
            } catch (...) {  // NOLINT(bugprone-empty-catch): only the stop check's resend is under test
            }
        });
    }
    const bool queued = wait_until(
        [&] {
            for (auto& tid : tids) {
                if (tid.load() == 0 || thread_state(tid.load()) != 'S') return false;
            }
            return true;
        },
        2s);
    const int homes_before_reply = mount.count(":MH");
    for (auto& home : homes) home.join();
    REQUIRE(queued);
    CHECK(homes_before_reply == 0);
    CHECK(wait_until(
        [&] {
            std::lock_guard<std::mutex> lock(log_mutex);
            return resend_held;
        },
        5s));
    mount.set_on_command({});
    driver->abort_slew();
    driver->set_connected(false);
}

// ── The GOTO deadline's maximum speed ────────────────────────────────────────────────────────────────────────

// Issue #2769: the deadline comes from the :GSR# speed this connect read. A reconnect whose :GSR# reply is not 7, 8 or
// 9 has no speed, so only the 300 s cap applies, not the 6 degree/s of the session before.
// Falsified by: ioptron_telescope_driver.cpp:4134 read_mount_limits_locked() not dropping the last session's speed:
// the GOTO is stopped at its 73 s deadline
TEST_CASE("iOptron GOTO deadline - a reconnect with an unusable :GSR# reply drops the last session's maximum speed",
          "[ioptron][telescope][unit][fake][goto-safety][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);  // a GOTO reads status 2 until a :Q#
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);  // :GSR# answers 9: 6 degree/s
    driver->set_connected(false);
    mount.set_max_slew_speed_reply("5#");
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    // The deadline watchdog waits for its deadline less the time it read: a step before it parks pushes the deadline
    // back by that step (#3730).
    alpacacore::test::MotionWorker bound;
    io::seams_for_testing(*driver).motion_bound_watchdog_spawn.set(bound.spawn());
    const int stops = mount.count(":Q#");
    driver->slew_to_coordinates_async(5.5, 10.0);  // 73 s at 6 degree/s from RA 0 h, Dec 0
    REQUIRE(wait_for_goto_dispatch(mount));
    REQUIRE(bound.parked(clock));
    advance_polling(clock, 100s);
    static_cast<void>(clock.wait_for_woken_settled(5s));
    CHECK(mount.count(":Q#") == stops);
    advance_polling(clock, 210s);  // past the 300 s cap
    CHECK(wait_until([&] { return mount.count(":Q#") > stops; }, 10s));
    driver->abort_slew();
    driver->set_connected(false);
}

// ── The host clock hook ──────────────────────────────────────────────────────────────────────────────────────

// A host clock change seen while disconnected is dropped at once: it is not owed, so the hook never tries the
// transition lock that a Disconnect holds (the busy hook runs only when that try fails). Connected, the same change is
// owed and tried.
// Falsified by: ioptron_telescope_driver.cpp:4310 the published_connected_ check of on_host_clock_changed() taken as
// true: the change is owed while disconnected and the hook finds the lock busy
TEST_CASE("iOptron host clock re-sync - a change while disconnected is not owed and tries no lock",
          "[ioptron][telescope][unit][utcdate][taskclock][clock][mutation]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    const alpacacore::util::HostClockEvent stepped{alpacacore::util::HostClockEvent::Kind::Stepped, 60s};
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = io::create_ioptron_telescope_with_site(0, tcp_endpoint(mount.port()), std::nullopt, std::nullopt,
                                                         std::nullopt, /*sync_time_on_connect=*/true, clock);
    std::atomic<int> busy{0};
    io::seams_for_testing(*driver).host_clock_busy.set([&] { ++busy; });
    std::atomic<int> delivered{0};
    io::seams_for_testing(*driver).connected_entry.set([&] {
        ++delivered;
        std::thread timer([&] { driver->on_host_clock_changed(stepped); });  // transition_mutex_ is held here
        timer.join();
    });
    driver->set_connected(false);  // already disconnected: it holds the transition lock and returns
    REQUIRE(delivered.load() == 1);
    CHECK(busy.load() == 0);
    CHECK(mount.commands().empty());

    io::seams_for_testing(*driver).connected_entry.set({});
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    io::seams_for_testing(*driver).connected_entry.set([&] {
        ++delivered;
        std::thread timer([&] { driver->on_host_clock_changed(stepped); });
        timer.join();
    });
    driver->set_connected(true);  // a redundant Connected=true: connected, the change is owed and the lock tried
    CHECK(delivered.load() == 2);
    CHECK(busy.load() == 1);
    io::seams_for_testing(*driver).connected_entry.set({});
    io::seams_for_testing(*driver).host_clock_busy.set({});
    driver->set_connected(false);
}

// ── A GOTO dispatch that throws a non-standard exception ────────────────────────────────────────────────────────

// The refusal's INFO log throws an int out of the dispatch, which only the catch (...) rollback takes. It clears the
// GOTO: a pulse while the mount reads slewing (as some firmware does during a pulse) is not refused as one that would
// change a GOTO under way.
// Falsified by: ioptron_telescope_driver.cpp:4698 the catch (...) rollback setting slew_in_progress_ true: PulseGuide
// then refuses with InvalidOperation
TEST_CASE("iOptron telescope - an async GOTO whose dispatch throws a non-standard exception leaves no GOTO running",
          "[ioptron][telescope][unit][fake][goto][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_reject_goto(true);
    FakeTaskClock clock;
    HeldSlewBody body;
    auto driver = held_body_driver(mount, clock, body);
    io::set_state_poll_paused_for_testing(*driver, true);  // no poll logs meanwhile
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    const auto level = alpacacore::logging::get_log_level();
    alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Info);
    {
        alpacacore::test::ThrowingLogSink sink(alpacacore::test::ThrowingLogSink::Kind::NonStd);
        body.release();
        CHECK(wait_until([&] { return !slewing_failure(*driver).empty(); }, 5s));
        CHECK(sink.thrown() == 1);
    }
    alpacacore::logging::set_log_level(level);
    REQUIRE(slewing_failure(*driver) == "SlewToCoordinatesAsync failed with an unknown error");

    mount.set_system_status(2);
    CHECK_NOTHROW(driver->pulse_guide(2, 100));
    CHECK(mount.count(":ZS00100#") == 1);
    mount.set_system_status(1);
    io::set_state_poll_paused_for_testing(*driver, false);
    driver->abort_slew();
    driver->set_connected(false);
}

// ── The mount wrapper's serial scan and network sweep ──────────────────────────────────────────────────────────

namespace {

std::uint32_t ipv4(const char* text) {
    in_addr a{};
    inet_pton(AF_INET, text, &a);
    return ntohl(a.s_addr);
}

// Sets the scan hooks for one case and clears them when it ends.
struct ScanHooks {
    explicit ScanHooks(io::iOptronScanHooks hooks) { io::set_ioptron_scan_hooks_for_testing(std::move(hooks)); }
    ~ScanHooks() { io::set_ioptron_scan_hooks_for_testing({}); }
    ScanHooks(const ScanHooks&) = delete;
    ScanHooks& operator=(const ScanHooks&) = delete;
};

// Hooks for a sweep over loopback only: no known address, no gateway, no subnet unless the case adds them.
io::iOptronScanHooks loopback_hooks() {
    io::iOptronScanHooks hooks;
    hooks.known_addresses.emplace();
    hooks.probe_ports.emplace();
    hooks.local_subnets = [] { return std::vector<io::iOptronScanSubnet>{}; };
    hooks.route_table = "/nonexistent/3149-f-route";
    return hooks;
}

// A loopback mount that answers :MountInfo# with @p code.
alpacacore::test::FakeMountServer::Responder answers(std::string code) {
    return [code = std::move(code)](const std::string& chunk) {
        return chunk.find(":MountInfo#") != std::string::npos ? code : std::string();
    };
}

}  // namespace

// The gateway of the subnet's own interface is probed, never the default route of another interface.
// Falsified by: ioptron_protocol_wrapper.cpp:200 get_interface_gateway() taking any interface's default route
TEST_CASE("iOptron network sweep - a default route on another interface is not the subnet's gateway",
          "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeMountServer gateway(answers("0036"));
    REQUIRE(gateway.ok());
    const auto route = std::filesystem::temp_directory_path() / ("3149-f-route-" + std::to_string(::getpid()));
    const std::string header = "Iface\tDestination\tGateway\tFlags\tRefCnt\tUse\tMetric\tMask\tMTU\tWindow\tIRTT\n";
    for (const bool own_interface : {false, true}) {
        CAPTURE(own_interface);
        std::ofstream(route, std::ios::trunc) << header << (own_interface ? "fake0" : "other0")
                                              << "\t00000000\t0100007F\t0003\t0\t0\t0\t00000000\t0\t0\t0\n";
        auto hooks = loopback_hooks();
        hooks.probe_ports = std::vector<int>{gateway.port()};
        hooks.route_table = route.string();
        hooks.local_subnets = [] {
            return std::vector<io::iOptronScanSubnet>{
                {ipv4("127.0.0.9"), ipv4("255.255.255.255"), ipv4("127.0.0.9"), "fake0"}};  // a /32: nothing to scan
        };
        ScanHooks env(std::move(hooks));
        const auto hosts = io::enumerate_ioptron_network_hosts();
        CHECK(hosts.size() == (own_interface ? 1U : 0U));
    }
    std::filesystem::remove(route);
}

// Falsified by: ioptron_protocol_wrapper.cpp:690 a subnet host whose probe found no mount code kept, with an empty code
TEST_CASE("iOptron network sweep - a subnet host that answers no mount code is not kept",
          "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeMountServer garbage(answers("ab12"), ipv4("127.0.0.21"));
    alpacacore::test::FakeMountServer mount(answers("0045"), ipv4("127.0.0.22"));
    REQUIRE(garbage.ok());
    REQUIRE(mount.ok());
    auto hooks = loopback_hooks();
    hooks.probe_ports = std::vector<int>{garbage.port(), mount.port()};
    hooks.local_subnets = [] {
        return std::vector<io::iOptronScanSubnet>{
            {ipv4("127.0.0.20"), ipv4("255.255.255.252"), ipv4("127.0.0.29"), "fake0"}};
    };
    ScanHooks env(std::move(hooks));

    const auto hosts = io::enumerate_ioptron_network_hosts();

    REQUIRE(hosts.size() == 1);
    CHECK(hosts[0].host == "127.0.0.22");
    CHECK(hosts[0].tcp_port == mount.port());
    CHECK(hosts[0].model_code == "0045");
}

// A by-id link whose device went away before the scan resolved it is skipped: nothing is probed for it.
// Falsified by: ioptron_protocol_wrapper.cpp:393 a failed canonical() not skipping the link: the scan probes "" for it
TEST_CASE("iOptron mount serial scan - a dangling by-id link is skipped without a probe",
          "[ioptron][serial][unit][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    std::mutex mutex;
    std::vector<std::string> probes;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.rfind("Probing ", 0) != 0) return;
                                           std::lock_guard<std::mutex> lock(mutex);
                                           probes.emplace_back(message);
                                       });
    alpacacore::test::FakeUsbSerialTree tree;
    tree.add_by_id_link("usb-Prolific_Technology_Inc._USB-Serial_Controller-if00-port0",
                        (tree.dev() / "ttyUSB3").string());  // unplugged: the node is gone
    tree.add_port("ttyUSB7", "067b", "Prolific Technology Inc.", "USB-Serial Controller",
                  "usb-Prolific_Technology_Inc._USB-Serial_Controller_B-if00-port0");  // a plain file: no mount

    const auto ports = io::enumerate_ioptron_ports(tree.roots());

    CHECK(ports.empty());
    std::lock_guard<std::mutex> lock(mutex);
    REQUIRE(probes.size() == 1);  // the live link's node, once: the raw pass skips what by-id probed
    CHECK(contains(probes[0], "ttyUSB7"));
}
