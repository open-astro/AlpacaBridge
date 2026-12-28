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

// Issue #3149, iOptron: cases that kill Mull survivors of ioptron_telescope_driver.cpp left by the final full run (the
// GOTO's :GSR# re-read and its lost-link check, the GOTO's site cache, and the AbortSlew reap of the stop check). Each
// case names the mutants it falsifies.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_ioptron_mount.h"
#include "fake_task_clock.h"

namespace {

namespace io = alpacacore::vendor::ioptron;
using alpacacore::test::advance_polling;
using alpacacore::test::age_past_connect_grace;
using alpacacore::test::FakeIoptronMount;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;

io::ConnectionInfo endpoint(int port) {
    io::ConnectionInfo info;
    info.type = io::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    return info;
}

// No configured site and no clock sync: the driver reads the site the fake stores, and the connect writes nothing.
std::unique_ptr<alpacacore::TelescopeDriver> hold_driver(FakeIoptronMount& mount, FakeTaskClock& clock) {
    auto driver = io::create_ioptron_telescope_with_site(0, endpoint(mount.port()), std::nullopt, std::nullopt,
                                                         std::nullopt, /*sync_time_on_connect=*/false, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    alpacacore::test::wait_for_ioptron_connect_parked(clock);
    return driver;
}

// The async GOTO's deadline watchdog would wait on the same task clock; these cases are not about it.
void refuse_motion_bound_watchdog(alpacacore::TelescopeDriver& driver) {
    io::seams_for_testing(driver).motion_bound_watchdog_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
}

// A one-shot gate a test thread opens and another waits on, with a real-time bound.
class Gate {
public:
    void open() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            open_ = true;
        }
        cv_.notify_all();
    }
    bool wait(std::chrono::milliseconds bound) {
        std::unique_lock<std::mutex> lock(mutex_);
        return cv_.wait_for(lock, bound, [this] { return open_; });
    }

private:
    std::mutex mutex_;
    std::condition_variable cv_;
    bool open_ = false;
};

// Issue #2769: every GOTO reads :GSR# again before its :MS1#, and a read that fails or is not understood keeps the last
// speed, so the next GOTO reads again. Taking the empty reading as the new speed would stop every later GOTO from
// asking (the connect-time "not read" rule), and the lowered speed a hand controller set after it would never reach
// the deadline.
// Kills: :3209 `if (speed)` replaced by true (max_slew_deg_per_sec_ = nullopt after a GOTO's unusable :GSR# reply).
TEST_CASE("iOptron GOTO deadline - a GOTO whose :GSR# reply is not understood leaves the next GOTO reading it again",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    mount.set_position(0.0, -80.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    refuse_motion_bound_watchdog(*driver);
    REQUIRE(mount.count(":GSR#") == 1);  // read at connect: 9, 6 degree/s

    mount.set_max_slew_speed_reply("5#");  // not one of 7, 8 or 9
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(6.0, -80.0));
    REQUIRE(wait_until([&] { return mount.count(":MS1#") == 1; }, 5s));
    CHECK(mount.count(":GSR#") == 2);

    mount.set_max_slew_speed_reply("7#");
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.0, -80.0));
    REQUIRE(wait_until([&] { return mount.count(":MS1#") == 2; }, 5s));
    CHECK(mount.count(":GSR#") == 3);
    driver->set_connected(false);
}

// Issue #2770: a MoveAxis checks its altitude against the :GAL# limit with the site, and reads the mount's site only
// when the cached one is older than its TTL. Inside the connect's fast-cache grace the site the connect read is fresh,
// so the jog sends no :GLS#/:GUT# site read of its own.
// Kills: :4062 `site_info_fresh_locked()` replaced by false (every MoveAxis re-reads the site).
TEST_CASE("iOptron telescope - a MoveAxis inside the site cache's lifetime does not read the site again",
          "[ioptron][telescope][unit][fake][moveaxis]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    mount.set_position(10.0, 20.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    const int site_reads = mount.count(":GUT#");
    REQUIRE(site_reads >= 1);  // the connect read the site

    REQUIRE_NOTHROW(driver->move_axis(0, 15.0 / 3600.0));
    CHECK(mount.count(":GUT#") == site_reads);
    REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
    driver->set_connected(false);
}

// Decision 0009 rule 2b: the poll's loss latch is set before its release of the port, which waits for the operation
// lock. An async GOTO body that takes that lock in the gap reads :GSR# on a port that still answers; the loss check
// after the read ends the dispatch with NotConnected, so no target and no :MS1# goes out on a lost link. The case
// holds the poll thread at its "Link lost" log line (after the latch, before the release) and runs the body there.
// Kills: :3208 `throw_if_link_lost();` removed (the body then reads the status and sends the GOTO).
TEST_CASE("iOptron GOTO deadline - a GOTO body that reads :GSR# after the poll latched a lost link sends no GOTO",
          "[ioptron][telescope][unit][fake][goto-safety][link-lost]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    mount.set_position(0.0, -80.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    refuse_motion_bound_watchdog(*driver);
    age_past_connect_grace(clock);

    Gate body_gate;
    std::atomic<bool> body_done{false};
    std::atomic<bool> body_spawned{false};
    io::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> run) {
        body_spawned = true;
        return std::thread([&, run = std::move(run)] {
            (void)body_gate.wait(20s);
            run();
            body_done = true;
        });
    });
    struct OpenOnExit {
        Gate& gate;
        ~OpenOnExit() { gate.open(); }
    } open_on_exit{body_gate};

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(6.0, -80.0));
    REQUIRE(body_spawned.load());
    const int speed_reads = mount.count(":GSR#");

    std::atomic<bool> held{false};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Error, [&](auto, std::string_view message) {
        if (!message.starts_with("Link lost") || held.exchange(true)) return;
        mount.set_fail_reads(false);  // the port answers again; the latch is already set
        body_gate.open();
        (void)wait_until([&] { return body_done.load(); }, 5s);
    });
    mount.set_fail_reads(true);
    for (int i = 0; i < 3; ++i) advance_polling(clock, 250ms);
    for (int i = 0; i < 8 && !held.load(); ++i) advance_polling(clock, 5s);
    REQUIRE(held.load());
    REQUIRE(wait_until([&] { return body_done.load(); }, 5s));
    CHECK(mount.count(":GSR#") == speed_reads + 1);  // the body reached its :GSR# read
    CHECK(mount.count(":MS1#") == 0);
    CHECK(mount.count(":SRA") == 0);
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, 5s));
    driver->set_connected(false);
}

// Issue #2760, decision 0006: AbortSlew reaps the stop check of the stop before it (cancel and join), so the older
// check's thread has ended before its own check starts. On the frozen task clock the older check waits between its
// status polls until it is told to stop: reaped, it has ended when the next check is spawned; only superseded (the slot
// spawns the new thread first), it is still running then.
// Kills: :4662 `stop_verify_.cancel_all_and_join();` removed from reap_slew_dispatch() (the older check is only
// superseded, never joined).
TEST_CASE("iOptron AbortSlew - the stop check of an earlier AbortSlew has ended when the next AbortSlew returns",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    mount.set_position(0.0, -80.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    refuse_motion_bound_watchdog(*driver);

    std::atomic<int> spawned{0};
    std::atomic<int> exited{0};
    std::atomic<int> exited_at_second_spawn{-1};
    std::atomic<std::thread::id> first{};
    io::seams_for_testing(*driver).stop_verify_spawn.set([&](std::function<void()> run) {
        if (++spawned == 2) exited_at_second_spawn = exited.load();
        std::thread t([&, run = std::move(run)] {
            run();
            ++exited;
        });
        if (spawned == 1) first = t.get_id();
        return t;
    });

    REQUIRE_NOTHROW(driver->abort_slew());
    REQUIRE(spawned.load() == 1);
    REQUIRE(clock.wait_for_waiter_thread(first.load(), 5s));  // the check waits between its polls
    CHECK(exited.load() == 0);  // the first check is still polling (the fake keeps slewing), so the second must end it
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(spawned.load() == 2);
    CHECK(exited_at_second_spawn.load() == 1);
    driver->set_connected(false);
    CHECK(exited.load() == 2);
}

}  // namespace
