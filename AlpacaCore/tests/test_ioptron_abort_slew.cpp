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

// open-astro#768, iOptron: AbortSlew must fence the async slew slot.
// Once it returns, no :MS1# may reach the mount and the stop has been
// sent, even when the cached status says the mount is not slewing.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/lock_gate.h>
#include <alpacacore/util/motion_policy.h>
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <functional>
#include <future>
#include <memory>
#include <stop_token>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"  // settle_connected
#include "driver_rig.h"          // FakeTaskClock
#include "fake_ioptron_mount.h"
#include "send_fault_guard.h"

namespace {

using alpacacore::test::age_past_connect_grace;

thread_local std::function<void()>* after_ioptron_lock_release = nullptr;
thread_local const std::function<void()>* before_ioptron_lock = nullptr;

// Calls the StateLock wraps below have seen. A --wrap sees only calls into another object file, so each fires only
// while lock_gate.cpp defines its member out of line: inlined, a hook would never run and its case would fail on a
// timed-out wait that does not name the wrap (#3618).
std::atomic<int> state_lock_constructions{0};
std::atomic<int> state_lock_destructions{0};

// Runs `fn`, which builds and ends StateLocks in the driver, and fails, naming the wrap, when either wrap saw none of
// them.
void require_state_lock_wraps(const std::function<void()>& fn) {
    const int built = state_lock_constructions.load();
    const int ended = state_lock_destructions.load();
    fn();
    {
        INFO("the --wrap of StateLock(const LockGate&, Mode) never ran: keep it out of line in lock_gate.cpp");
        REQUIRE(state_lock_constructions.load() > built);
    }
    INFO("the --wrap of ~StateLock() never ran: keep it out of line in lock_gate.cpp");
    REQUIRE(state_lock_destructions.load() > ended);
}

alpacacore::vendor::ioptron::ConnectionInfo endpoint(int port) {
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = port;
    // iOptron's read_response() sleeps 10 ms per character; see
    // test_ioptron_async_slew_failure.cpp.
    conn.response_timeout_ms = 2000;
    return conn;
}

bool wait_for_command(const alpacacore::test::FakeIoptronMount& mount, const std::string& cmd, int n) {
    return alpacacore::test::wait_until([&] { return mount.count(cmd) >= n; }, std::chrono::seconds(5));
}

// Index of the last `cmd` in the mount's log, or -1.
long last_index(const alpacacore::test::FakeIoptronMount& mount, const std::string& cmd) {
    const auto log = mount.commands();
    for (long k = static_cast<long>(log.size()) - 1; k >= 0; --k) {
        if (log[static_cast<std::size_t>(k)] == cmd) return k;
    }
    return -1;
}

}  // namespace

extern "C" void __real__ZN10alpacacore4util9StateLockD1Ev(alpacacore::util::StateLock*) noexcept;

extern "C" void __wrap__ZN10alpacacore4util9StateLockD1Ev(alpacacore::util::StateLock* lock) noexcept {
    __real__ZN10alpacacore4util9StateLockD1Ev(lock);
    ++state_lock_destructions;
    if (after_ioptron_lock_release != nullptr) {
        (*after_ioptron_lock_release)();
    }
}

extern "C" void __real__ZN10alpacacore4util9StateLockC1ERKNS0_8LockGateENS1_4ModeE(alpacacore::util::StateLock*,
                                                                                   const alpacacore::util::LockGate&,
                                                                                   alpacacore::util::StateLock::Mode);

// Runs a one-shot hook on this thread before the StateLock takes its locks: a motion initiator has counted itself as
// waiting for the operation lock by then (initiator_lock()) and holds no driver lock.
extern "C" void __wrap__ZN10alpacacore4util9StateLockC1ERKNS0_8LockGateENS1_4ModeE(
    alpacacore::util::StateLock* lock, const alpacacore::util::LockGate& gate, alpacacore::util::StateLock::Mode mode) {
    ++state_lock_constructions;
    if (const auto* hook = std::exchange(before_ioptron_lock, nullptr); hook != nullptr) {
        (*hook)();
    }
    __real__ZN10alpacacore4util9StateLockC1ERKNS0_8LockGateENS1_4ModeE(lock, gate, mode);
}

TEST_CASE("iOptron AbortSlew - no GOTO reaches the mount after it returns", "[ioptron][telescope][abort][unit]") {
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, endpoint(mount.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    const int iterations = 20;
    auto target_ra = [](int i) { return 5.0 + 0.1 * i; };
    std::vector<std::size_t> log_at_return;
    int missing_stop = 0;
    for (int i = 0; i < iterations; ++i) {
        const int q_before = mount.count(":Q#");
        driver->slew_to_coordinates_async(target_ra(i), 20.0);
        driver->abort_slew();
        log_at_return.push_back(mount.commands().size());
        if (mount.count(":Q#") <= q_before) {
            ++missing_stop;
        }
        // An escaped dispatch is already waiting on the driver mutex when
        // AbortSlew returns, so its :SRA lands within milliseconds; let it in
        // before the next initiator's reap would cancel it and hide the bug.
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
        while (mount.commands().size() == log_at_return.back() && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
    // AbortSlew cancels and joins every dispatch on the slot, so once this
    // pair returns every dispatch above has finished. An escaped GOTO
    // lands ~0.6 s after AbortSlew returns on this fake, too late for a sleep.
    driver->slew_to_coordinates_async(4.0, 20.0);
    driver->abort_slew();
    const auto log = mount.commands();

    // Tie each :MS1#/:MS2# to its iteration through the :SRA before it (RA in
    // 0.01 arcsec units), and count those sent after that iteration's AbortSlew.
    int goto_after_abort = 0;
    int owner = -1;
    for (std::size_t k = 0; k < log.size(); ++k) {
        const std::string& cmd = log[k];
        if (cmd.rfind(":SRA", 0) == 0) {
            const double hours = static_cast<double>(std::atoll(cmd.substr(4, 9).c_str())) / 5400000.0;
            owner = -1;
            for (int i = 0; i < iterations; ++i) {
                if (std::abs(hours - target_ra(i)) < 0.01) {
                    owner = i;
                }
            }
        } else if ((cmd == ":MS1#" || cmd == ":MS2#") && owner >= 0 && k >= log_at_return[owner]) {
            ++goto_after_abort;
        }
    }
    CHECK(goto_after_abort == 0);
    CHECK(missing_stop == 0);
    driver->set_connected(false);
}

TEST_CASE("iOptron AbortSlew - sends :Q# when cached status says not slewing", "[ioptron][telescope][abort][unit]") {
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, endpoint(mount.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    const int q_before = mount.count(":Q#");
    REQUIRE_FALSE(driver->get_slewing());
    driver->abort_slew();
    CHECK(mount.count(":Q#") > q_before);
    driver->set_connected(false);
}

// Issue #2000, ITelescopeV4 AbortSlew: "equatorial slews by definition always start and finish with Tracking on". The
// HAE29C reports tracking off for a whole GOTO and :Q# leaves tracking as it is, so the driver turns it back on.
// Falsified by: ioptron_telescope_driver.cpp abort_slew() not setting restore_tracking for an equatorial slew.
TEST_CASE("iOptron AbortSlew - an aborted equatorial GOTO finishes with Tracking on",
          "[ioptron][telescope][abort][unit]") {
    alpacacore::test::FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    driver->set_tracking(true);

    driver->slew_to_coordinates_async(6.0, 45.0);
    REQUIRE(wait_for_command(mount, ":MS1#", 1));
    age_past_connect_grace(clock);          // past the read-back window and the status TTL
    REQUIRE_FALSE(driver->get_tracking());  // the firmware reports the GOTO as not tracking

    driver->abort_slew();
    CHECK(last_index(mount, ":ST1#") > last_index(mount, ":Q#"));
    CHECK(driver->get_tracking());
    clock.advance(std::chrono::seconds(3));  // past the read-back window: the mount itself says tracking
    CHECK(driver->get_tracking());
    // The next equatorial slew is accepted (it requires Tracking).
    CHECK_NOTHROW(driver->slew_to_coordinates_async(7.0, 45.0));
    REQUIRE(wait_for_command(mount, ":MS1#", 2));
    driver->abort_slew();
    driver->set_connected(false);
}

// Issue #2000: an aborted MoveAxis returns Tracking to its state before the motion, as stopping it with rate 0 does.
// Falsified by: ioptron_telescope_driver.cpp abort_slew() not sending the Tracking owed to a jog (tracking_restore_).
TEST_CASE("iOptron AbortSlew - an aborted MoveAxis returns Tracking to its state before",
          "[ioptron][telescope][abort][unit]") {
    alpacacore::test::FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    for (const bool before : {true, false}) {
        INFO("Tracking before MoveAxis: " << before);
        driver->set_tracking(before);
        const std::string restore = before ? ":ST1#" : ":ST0#";
        const int restores_before = mount.count(restore);
        driver->move_axis(0, driver->get_axis_rate_ranges(0).front().first);  // the slowest rate
        mount.set_system_status(0);  // the firmware stops tracking during the move
        driver->abort_slew();
        CHECK(mount.count(restore) == restores_before + 1);
        CHECK(last_index(mount, restore) > last_index(mount, ":Q#"));
        CHECK(driver->get_tracking() == before);
        clock.advance(std::chrono::seconds(3));
        CHECK(driver->get_tracking() == before);
    }
    driver->set_connected(false);
}

// Issue #2000: with nothing moving, or after an Alt/Az slew that has landed, AbortSlew leaves Tracking as the stop
// leaves it. (During an Alt/Az slew it sends :ST0#: the case after this one.)
// Falsified by: ioptron_telescope_driver.cpp abort_slew() turning tracking on for every abort.
TEST_CASE("iOptron AbortSlew - with no equatorial motion Tracking is not changed",
          "[ioptron][telescope][abort][unit]") {
    alpacacore::test::FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    driver->set_tracking(false);
    const int on_before = mount.count(":ST1#");
    const int off_before = mount.count(":ST0#");
    driver->abort_slew();
    CHECK(mount.count(":ST1#") == on_before);
    CHECK(mount.count(":ST0#") == off_before);
    clock.advance(std::chrono::seconds(3));
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

// Issue #2000, review of #2016: an equatorial GOTO that landed and was superseded by an Alt/Az slew must not leave
// AbortSlew turning tracking on: Alt/Az slews need Tracking off (#1377), and the abort leaves it so. Falsified by:
// ioptron_telescope_driver.cpp supersede_slew_dispatch_locked() not clearing equatorial_slew_.
TEST_CASE("iOptron AbortSlew - an aborted Alt/Az slew after an equatorial GOTO leaves Tracking off",
          "[ioptron][telescope][abort][unit]") {
    alpacacore::test::FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_gps(0, 40.0, -105.0);  // the stored site the Alt/Az conversion reads
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    driver->set_tracking(true);

    // An equatorial GOTO that lands (the default fake lands at once) and is seen landing.
    driver->slew_to_coordinates_async(6.0, 45.0);
    REQUIRE(wait_for_command(mount, ":MS1#", 1));
    age_past_connect_grace(clock);  // past the slew hold and the status TTL
    REQUIRE_FALSE(driver->get_slewing());

    driver->set_tracking(false);
    mount.set_system_status(0);
    driver->slew_to_alt_az_async(45.0, 200.0);
    REQUIRE(wait_for_command(mount, ":MS1#", 2));
    const int on_before = mount.count(":ST1#");
    const int off_before = mount.count(":ST0#");
    driver->abort_slew();
    CHECK(mount.count(":ST1#") == on_before);
    CHECK(mount.count(":ST0#") == off_before + 1);  // the GOTO may have landed and track with no status read
    clock.advance(std::chrono::seconds(3));
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

// Issue #2395 (AB-3): the GOTO dispatch invalidates the status cache, so the AbortSlew right after it reads the mount
// for its parked check. That read failing on a flaky link must not keep the stop off the wire: :Q# goes out first.
TEST_CASE("iOptron AbortSlew - the stop goes out when the status read for the parked check fails",
          "[ioptron][telescope][abort][unit][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    driver->slew_to_coordinates_async(6.0, 45.0);
    REQUIRE(wait_for_command(mount, ":MS1#", 1));
    mount.fail_next_reads(1);
    const int stops_before = mount.count(":Q#");
    CHECK_NOTHROW(driver->abort_slew());
    CHECK(mount.count(":Q#") == stops_before + 1);
    CHECK(alpacacore::test::slewing_ends_verified(*driver, clock));
    driver->set_connected(false);
}

// Issue #2395 (AB-3): InvalidWhileParked still comes from a status read that succeeded and says parked (ConformU
// expects it), after the stop went out.
TEST_CASE("iOptron AbortSlew - a parked mount still raises InvalidWhileParked from a good read",
          "[ioptron][telescope][abort][unit][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(6);  // parked
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_at_park());

    const int stops_before = mount.count(":Q#");
    alpacacore::test::require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(mount.count(":Q#") == stops_before + 1);
    CHECK(mount.count(":ST1#") == 0);
    driver->set_connected(false);
}

// Issue #2760: AbortSlew checks the mount stopped (the shared util::run_verified_stop): a still position pair 500 ms
// apart and a status that shows no motion, polled every 250 ms on the task clock, with :Q# sent again as asked, three
// in all within 3 s. FakeIoptronMount::ignore_stops() models a mount that misses stops: while it runs, :GLS# reports
// slewing and every :GEP# read moves the RA by 300 arcsec.
namespace {

constexpr const char* kStopNotVerified = "AbortSlew: the mount still reports motion after 3 stops";

std::string slewing_error(alpacacore::TelescopeDriver& driver) {
    try {
        (void)driver.get_slewing();
        return "";
    } catch (const alpacacore::AlpacaException& e) {
        return e.what();
    }
}

struct RunningMount {
    alpacacore::test::FakeIoptronMount mount{"0012", 0.0};
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::MotionWorker check;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    int q_before = 0;

    // Connects and starts a GOTO the fake runs until a stop is honoured.
    void start_slew() {
        REQUIRE(mount.ok());
        driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, endpoint(mount.port()), clock);
        namespace io = alpacacore::vendor::ioptron;
        alpacacore::test::MotionWorker watchdog;
        io::seams_for_testing(*driver).motion_bound_watchdog_spawn.set(watchdog.spawn());
        io::seams_for_testing(*driver).stop_verify_spawn.set(check.spawn());
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        driver->slew_to_coordinates_async(6.0, 45.0);
        REQUIRE(wait_for_command(mount, ":MS1#", 1));
        REQUIRE(alpacacore::test::wait_until([&] { return mount.moving(); }, std::chrono::seconds(5)));
        // A late watchdog could exit on seeing the aborted GOTO and start the pending check before the poll.
        REQUIRE(watchdog.parked(clock));
        q_before = mount.count(":Q#");
    }

    void start_and_abort() {
        start_slew();
        driver->abort_slew();
        REQUIRE(mount.count(":Q#") == q_before + 1);
        REQUIRE(check.parked(clock));
    }
    int stops() const { return mount.count(":Q#") - q_before; }
};

}  // namespace

// Falsified by: ioptron_telescope_driver.cpp abort_slew() sending one :Q# and no stop check (the mount runs on).
TEST_CASE("iOptron AbortSlew - a stop the mount ignored once is sent again and verified",
          "[ioptron][telescope][abort][unit][goto-safety]") {
    RunningMount rig;
    rig.mount.ignore_stops(1);
    rig.start_and_abort();
    CHECK(advance_verify_until(rig.clock, [&] { return !rig.mount.moving(); }));
    advance_verify_for(rig.clock, std::chrono::seconds(4));
    CHECK(rig.stops() == 2);
    CHECK(rig.mount.count(":qR#") == 1);  // the resend carries the axis stops too
    CHECK(rig.mount.count(":qD#") == 1);
    CHECK_FALSE(rig.mount.moving());
    const double stopped_ra = rig.mount.ra_hours();
    advance_verify_for(rig.clock, std::chrono::seconds(2));
    CHECK(rig.mount.ra_hours() == stopped_ra);  // the position the fake holds no longer moves
    CHECK(slewing_error(*rig.driver).empty());
    rig.driver->set_connected(false);
}

// Falsified by: ioptron_telescope_driver.cpp abort_slew() not resending the stop (only one :Q# in all).
TEST_CASE("iOptron AbortSlew - a mount that ignores two stops is stopped by the third",
          "[ioptron][telescope][abort][unit][goto-safety]") {
    RunningMount rig;
    rig.mount.ignore_stops(2);
    rig.start_and_abort();
    CHECK(advance_verify_until(rig.clock, [&] { return !rig.mount.moving(); }));
    advance_verify_for(rig.clock, std::chrono::seconds(4));
    CHECK(rig.stops() == 3);
    CHECK_FALSE(rig.mount.moving());
    CHECK(slewing_error(*rig.driver).empty());  // verified: no failure kept
    rig.driver->set_connected(false);
}

// #3907: until its stop is verified the mount may still move, whatever its status says.
TEST_CASE("iOptron AbortSlew - Slewing reads true until the stop is verified",
          "[ioptron][telescope][abort][unit][goto-safety]") {
    RunningMount rig;
    rig.mount.status_lies_until_stable();
    rig.mount.ignore_stops(1);
    rig.start_slew();
    rig.driver->abort_slew();
    CHECK(rig.driver->get_slewing());
    REQUIRE(rig.check.parked(rig.clock));
    CHECK(advance_verify_until(rig.clock, [&] {
        const bool moves = rig.mount.moving();
        const bool reported = rig.driver->get_slewing();
        CHECK((reported || !moves));
        return !reported;
    }));
    CHECK(rig.stops() == 2);
    CHECK_FALSE(rig.mount.moving());
    rig.driver->set_connected(false);
}

// Falsified by: ioptron_telescope_driver.cpp abort_slew() asking for the stop check only when it found a motion the
// driver owned (a second AbortSlew finds none, and ends the first check).
TEST_CASE("iOptron AbortSlew - a second AbortSlew keeps the stop check",
          "[ioptron][telescope][abort][unit][goto-safety]") {
    RunningMount rig;
    rig.mount.status_lies_until_stable();
    rig.mount.ignore_stops(10);
    rig.start_and_abort();
    rig.check.state->id = std::thread::id{};
    rig.driver->abort_slew();
    REQUIRE(rig.check.parked(rig.clock));
    advance_verify_for(rig.clock, std::chrono::seconds(6));
    CHECK(rig.stops() >= 3);  // the second AbortSlew's stop is sent again
    CHECK(rig.mount.moving());
    CHECK(slewing_error(*rig.driver) == kStopNotVerified);
    rig.driver->set_connected(false);
}

// Falsified by: ioptron_telescope_driver.cpp run_stop_verify() dropping the `generation == slew_operation_generation_`
// terms (owns_locked and the catch): the old check would send :Q# into the client's MoveAxis.
TEST_CASE("iOptron AbortSlew - a MoveAxis ends the stop check, which sends no more stops",
          "[ioptron][telescope][abort][unit][goto-safety]") {
    RunningMount rig;
    rig.mount.ignore_stops(10);
    rig.start_and_abort();
    rig.driver->move_axis(0, rig.driver->get_axis_rate_ranges(0).front().first);
    const int stops = rig.stops();
    advance_verify_for(rig.clock, std::chrono::seconds(5));
    CHECK(rig.stops() == stops);  // no :Q# stops the client's move
    CHECK(slewing_error(*rig.driver).empty());
    rig.driver->set_connected(false);
}

// Falsified by: the same generation terms as the MoveAxis case; Park moves the generation too.
TEST_CASE("iOptron AbortSlew - a Park ends the stop check, which sends no more stops",
          "[ioptron][telescope][abort][unit][goto-safety]") {
    RunningMount rig;
    rig.mount.ignore_stops(10);
    rig.start_and_abort();
    rig.driver->park();
    const int stops = rig.stops();
    advance_verify_for(rig.clock, std::chrono::seconds(5));
    CHECK(rig.stops() == stops);
    CHECK(slewing_error(*rig.driver).empty());
    rig.driver->set_connected(false);
}

// Falsified by: removing waiting.release() from abort_slew() holds the resend until the caller returns.
TEST_CASE("iOptron AbortSlew - a poll can resend before the abort caller returns",
          "[ioptron][telescope][abort][unit][goto-safety]") {
    RunningMount rig;
    rig.mount.ignore_stops(1);
    require_state_lock_wraps([&] { rig.start_slew(); });
    alpacacore::test::Latch unlocked;
    std::atomic<bool> resumed{false};
    std::function<void()> pause_after_stop = [&] {
        if (rig.stops() == 1) {
            after_ioptron_lock_release = nullptr;
            unlocked.block();
            resumed = true;
        }
    };
    int error = -1;
    std::jthread abort([&](std::stop_token stop) {
        // The jthread also requests stop before joining if the poll throws.
        std::stop_callback release(stop, [&] { unlocked.release(); });
        after_ioptron_lock_release = &pause_after_stop;
        error = alpacacore::test::worker_code_of([&] { rig.driver->abort_slew(); });
    });
    const bool paused = unlocked.wait_entered();
    // The poll can start the pending verifier even though AbortSlew has not reached its own start.
    if (paused) alpacacore::vendor::ioptron::poll_state_now_for_testing(*rig.driver);
    const bool resent =
        paused && rig.check.parked(rig.clock) &&
        advance_verify_until(rig.clock, [&] { return rig.stops() >= 2; }, std::chrono::seconds(3)) && !resumed;
    abort.request_stop();
    abort.join();

    REQUIRE(paused);
    CHECK(resent);
    CHECK(error == 0);
    rig.driver->set_connected(false);
}

// #4057: the motion bound watchdog asks for the check of its own stop and starts it with no driver lock held. A
// client's AbortSlew that sends its stop in between owns the newer check, and the watchdog's older one must not take
// its place: that one ends at once, and then nothing verifies the stop.
TEST_CASE("iOptron AbortSlew - a deadline's older stop check never replaces the client's newer one",
          "[ioptron][telescope][abort][unit][goto-safety][issue4057]") {
    using namespace std::chrono_literals;
    namespace io = alpacacore::vendor::ioptron;
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    mount.ignore_stops(0);  // the fake runs the GOTO until the first :Q#
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::MotionWorker watchdog;
    alpacacore::test::MotionWorker check;
    alpacacore::test::Latch gap;
    std::atomic<bool> in_gap{false};
    int stops_before = 0;
    int releases = 0;
    // On the watchdog thread. After its :Q# the first release ends the scope that asked for the check, the second the
    // read of that request: the older check is due and has not started.
    std::function<void()> hold_in_gap = [&] {
        if (mount.count(":Q#") == stops_before || ++releases < 2) return;
        after_ioptron_lock_release = nullptr;
        in_gap = true;
        gap.block();
    };
    std::atomic<bool> abort_unlocked{false};
    std::function<void()> note_abort_unlocked = [&] {
        if (mount.count(":Q#") >= stops_before + 2) abort_unlocked = true;
    };
    std::atomic<int> abort_code{-2};  // -2: AbortSlew has not returned
    auto driver = io::create_ioptron_telescope(0, endpoint(mount.port()), clock);
    std::jthread client;
    const alpacacore::test::ReleaseLatchOnExit release_gap{gap};
    auto& seams = io::seams_for_testing(*driver);
    seams.stop_verify_spawn.set(check.spawn());
    seams.motion_bound_watchdog_spawn.set([&, spawn = watchdog.spawn()](std::function<void()> body) {
        return spawn([&, body = std::move(body)] {
            after_ioptron_lock_release = &hold_in_gap;
            body();
        });
    });
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    stops_before = mount.count(":Q#");
    require_state_lock_wraps([&] { driver->slew_to_coordinates_async(6.0, 45.0); });
    REQUIRE(wait_for_command(mount, ":MS1#", 1));
    REQUIRE(alpacacore::test::wait_until([&] { return !io::slew_dispatch_live_for_testing(*driver); }));
    REQUIRE(watchdog.parked(clock));
    // The poll starts a pending check too, so its thread is paused: this thread polls while the watchdog is parked,
    // which keeps the link's frame fresh up to the deadline.
    io::set_state_poll_paused_for_testing(*driver, true);
    const auto poll_and_advance = [&](std::chrono::nanoseconds step) {
        io::poll_state_now_for_testing(*driver);
        clock.advance(step);
    };
    REQUIRE(alpacacore::test::step_until(
        clock, [&] { return in_gap.load(); },
        {.step = 1s, .limit = alpacacore::util::kMaxSlewDuration + 5s, .advance = poll_and_advance}));
    REQUIRE(mount.count(":Q#") == stops_before + 1);
    REQUIRE(check.state->id.load() == std::thread::id{});  // no check has started yet

    client = std::jthread([&] {
        after_ioptron_lock_release = &note_abort_unlocked;
        abort_code = alpacacore::test::worker_code_of([&] { driver->abort_slew(); });
    });
    REQUIRE(alpacacore::test::wait_until([&] { return abort_unlocked.load(); }, 5s));
    // AbortSlew has only its check left to start. It returns now, or it waits for the older start: both are right, so
    // the bound is short and its end is no failure.
    static_cast<void>(alpacacore::test::wait_until([&] { return abort_code != -2; }, 500ms));
    gap.release();
    client.join();
    REQUIRE(abort_code == 0);
    REQUIRE(alpacacore::test::wait_until([&] { return watchdog.state->exited.load(); }, 5s));
    io::set_state_poll_paused_for_testing(*driver, false);

    CHECK(alpacacore::test::slewing_ends_verified(*driver, clock));
    CHECK_FALSE(mount.moving());
    mount.set_alt_az(30.0, 120.0);  // for SetPark, which reads it
    CHECK_NOTHROW(driver->set_park());
    CHECK_NOTHROW(driver->pulse_guide(2, 100));
    driver->set_connected(false);
}

// #4057: the watchdog's older check already runs and waits for the operation lock when a client's AbortSlew takes over.
// Once it has the lock it owns nothing, and it must end itself only: a cancel() of the slot would reach the check that
// AbortSlew started, and nothing would verify the stop.
TEST_CASE("iOptron AbortSlew - an older stop check that waited for the wire never cancels the client's newer one",
          "[ioptron][telescope][abort][unit][goto-safety][issue4057]") {
    using namespace std::chrono_literals;
    namespace io = alpacacore::vendor::ioptron;
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    mount.ignore_stops(0);  // the fake runs the GOTO until the first :Q#
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::MotionWorker watchdog;
    alpacacore::test::Latch gap;
    alpacacore::test::Latch client_gate;
    alpacacore::test::Latch older_gate;
    std::atomic<bool> in_gap{false};
    std::atomic<bool> older_waits{false};
    std::atomic<bool> older_exited{false};
    std::atomic<int> checks{0};
    int stops_before = 0;
    std::function<void()> hold_in_gap = [&] {  // the watchdog, after its :Q# and before it starts its check
        if (mount.count(":Q#") == stops_before) return;
        after_ioptron_lock_release = nullptr;
        in_gap = true;
        gap.block();
    };
    std::function<void()> hold_client = [&] { client_gate.block(); };
    std::function<void()> hold_older = [&] {
        older_waits = true;
        older_gate.block();
    };
    std::atomic<int> abort_code{-2};  // -2: AbortSlew has not returned
    auto driver = io::create_ioptron_telescope(0, endpoint(mount.port()), clock);
    std::jthread client;
    const alpacacore::test::ReleaseLatchOnExit release_gap{gap};
    const alpacacore::test::ReleaseLatchOnExit release_client{client_gate};
    const alpacacore::test::ReleaseLatchOnExit release_older{older_gate};
    auto& seams = io::seams_for_testing(*driver);
    seams.stop_verify_spawn.set([&](std::function<void()> body) {
        return std::thread([&, older = ++checks == 1, body = std::move(body)] {
            if (older) before_ioptron_lock = &hold_older;  // held where it takes the lock for its first read
            body();
            if (older) older_exited = true;
        });
    });
    seams.motion_bound_watchdog_spawn.set([&, spawn = watchdog.spawn()](std::function<void()> body) {
        return spawn([&, body = std::move(body)] {
            after_ioptron_lock_release = &hold_in_gap;
            body();
        });
    });
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    stops_before = mount.count(":Q#");
    require_state_lock_wraps([&] { driver->slew_to_coordinates_async(6.0, 45.0); });
    REQUIRE(wait_for_command(mount, ":MS1#", 1));
    REQUIRE(alpacacore::test::wait_until([&] { return !io::slew_dispatch_live_for_testing(*driver); }));
    REQUIRE(watchdog.parked(clock));
    io::set_state_poll_paused_for_testing(*driver, true);  // the poll starts a pending check too
    const auto poll_and_advance = [&](std::chrono::nanoseconds step) {
        io::poll_state_now_for_testing(*driver);
        clock.advance(step);
    };
    REQUIRE(alpacacore::test::step_until(
        clock, [&] { return in_gap.load(); },
        {.step = 1s, .limit = alpacacore::util::kMaxSlewDuration + 5s, .advance = poll_and_advance}));
    REQUIRE(checks.load() == 0);

    client = std::jthread([&] {
        before_ioptron_lock = &hold_client;  // AbortSlew has reaped the slots and is about to take the lock
        abort_code = alpacacore::test::worker_code_of([&] { driver->abort_slew(); });
    });
    REQUIRE(client_gate.wait_entered());
    gap.release();  // the watchdog starts the older check
    REQUIRE(alpacacore::test::wait_until([&] { return watchdog.state->exited.load(); }, 5s));
    REQUIRE(checks.load() == 1);
    REQUIRE(alpacacore::test::step_until(clock, [&] { return older_waits.load(); }, {.step = 250ms, .limit = 2s}));
    client_gate.release();
    client.join();
    REQUIRE(abort_code == 0);
    REQUIRE(checks.load() == 2);
    older_gate.release();
    REQUIRE(alpacacore::test::wait_until([&] { return older_exited.load(); }, 5s));
    io::set_state_poll_paused_for_testing(*driver, false);

    CHECK(alpacacore::test::slewing_ends_verified(*driver, clock));
    CHECK_FALSE(mount.moving());
    CHECK_NOTHROW(driver->pulse_guide(2, 100));
    driver->set_connected(false);
}

// 6.0 rig check (HAE29C over USB, 2026-12-05): ConformU's FindHome 0.8 s after AbortSlew waited for the stop check's
// resend (:Q#, :qR#, :qD#), 1.84 s against the 1 s target. A FindHome waiting for the wire when the resend is due goes
// first, and supersedes the check: no stop follows it.
// Falsified by: ioptron_telescope_driver.cpp run_stop_verify() without hooks.resend_deferred (or find_home() taking
// StateLock in place of initiator_lock()): the resend's :Q# reaches the mount before :MH#.
TEST_CASE("iOptron AbortSlew - a FindHome waiting for the wire goes out before the stop check's resend",
          "[ioptron][telescope][abort][unit][goto-safety]") {
    RunningMount rig;
    rig.mount.ignore_stops(10);
    require_state_lock_wraps([&] { rig.start_slew(); });
    // #3149: the case held the fourth :GEP# reply 800 ms on the wire and started FindHome meanwhile. The held read
    // could be the state poll's, and FindHome then raced the check for the lock, so a FindHome the driver did not count
    // as waiting (:3744 fetch_add removed) was caught in 94 of 108 loaded runs. Now the state poll is paused, so every
    // :GEP# is the check's, and FindHome waits at its StateLock (counted, no lock held) until the check has ended its
    // round: the check resends then or holds the resend, whatever the scheduler does.
    namespace io = alpacacore::vendor::ioptron;
    io::set_state_poll_paused_for_testing(*rig.driver, true);
    rig.driver->abort_slew();
    REQUIRE(rig.mount.count(":Q#") == rig.q_before + 1);
    // Three polls (750 ms) read the mount still moving; the fourth (1 s) ends the round and would resend. Each step
    // waits for the check's own thread to wait on the clock (other driver bodies wait on the same clock, so the wait
    // count is no sign that the check is waiting again), then for its :GEP# on the wire.
    const auto position_reads = [&] { return rig.mount.count(":GEP#"); };
    for (int poll = 0; poll < 3; ++poll) {
        REQUIRE(rig.check.parked(rig.clock));
        const int before = position_reads();
        rig.clock.advance(std::chrono::milliseconds(250));
        REQUIRE(alpacacore::test::wait_until([&] { return position_reads() > before; }, std::chrono::seconds(5)));
    }
    // FindHome arrives and waits for the operation lock while the fourth poll's reads, the last before the resend, are
    // due (the rig trace: the check kept the lock for its reads, then resent).
    REQUIRE(rig.check.parked(rig.clock));
    alpacacore::test::Latch home_waiting;
    const std::function<void()> block_home = [&] { home_waiting.block(); };
    std::thread home([&] {
        before_ioptron_lock = &block_home;
        rig.driver->find_home();
    });
    const bool home_counted = home_waiting.wait_entered();
    const int before = position_reads();
    rig.clock.advance(std::chrono::milliseconds(250));
    const bool round_read =
        alpacacore::test::wait_until([&] { return position_reads() > before; }, std::chrono::seconds(5));
    const bool round_ended = rig.clock.wait_for_woken_settled(std::chrono::seconds(5));  // resent or held, waits again
    home_waiting.release();
    home.join();
    REQUIRE(home_counted);
    REQUIRE(round_read);
    REQUIRE(round_ended);
    const auto commands = rig.mount.commands();
    std::size_t home_at = commands.size();
    int stops_before_home = 0;
    for (std::size_t i = 0; i < commands.size(); ++i) {
        if (commands[i].rfind(":MH", 0) == 0) {
            home_at = i;
            break;
        }
        if (commands[i] == ":Q#") ++stops_before_home;
    }
    REQUIRE(home_at < commands.size());
    CHECK(stops_before_home == rig.q_before + 1);  // AbortSlew's :Q# only
    advance_verify_for(rig.clock, std::chrono::seconds(4));
    CHECK(rig.stops() == 1);  // FindHome owns the mount: the check ended with no stop after it
    rig.driver->set_connected(false);
}

// Falsified by: ioptron_telescope_driver.cpp abort_slew() never raising the stop-not-verified failure for Slewing.
TEST_CASE("iOptron AbortSlew - a mount that ignores every stop gets 3 :Q# and Slewing raises",
          "[ioptron][telescope][abort][unit][goto-safety]") {
    RunningMount rig;
    rig.mount.ignore_stops(10);
    rig.start_and_abort();
    CHECK(advance_verify_until(rig.clock, [&] { return !slewing_error(*rig.driver).empty(); }));
    advance_verify_for(rig.clock, std::chrono::seconds(4));
    CHECK(rig.stops() == 3);  // never a fourth
    CHECK(rig.mount.moving());
    CHECK(slewing_error(*rig.driver) == kStopNotVerified);
    CHECK(slewing_error(*rig.driver) == kStopNotVerified);  // kept until the next command
    rig.driver->set_connected(false);
}

// Falsified by: ioptron_telescope_driver.cpp abort_slew() trusting a :GLS# status that shows no motion.
TEST_CASE("iOptron AbortSlew - a status that lies stopped does not verify the stop, the position does",
          "[ioptron][telescope][abort][unit][goto-safety]") {
    RunningMount rig;
    rig.mount.status_lies_until_stable();
    rig.mount.ignore_stops(1);
    rig.start_and_abort();
    CHECK(advance_verify_until(rig.clock, [&] { return !rig.mount.moving(); }));
    advance_verify_for(rig.clock, std::chrono::seconds(4));
    CHECK(rig.stops() == 2);
    CHECK_FALSE(rig.mount.moving());
    CHECK(slewing_error(*rig.driver).empty());
    rig.driver->set_connected(false);
}

// Falsified by: ioptron_telescope_driver.cpp not reaping the stop check when a new GOTO starts (a late :Q# would end
// it).
TEST_CASE("iOptron AbortSlew - a new GOTO ends the stop check, which sends no more stops",
          "[ioptron][telescope][abort][unit][goto-safety]") {
    RunningMount rig;
    rig.mount.ignore_stops(10);
    rig.start_and_abort();
    REQUIRE(advance_verify_until(rig.clock, [&] { return rig.stops() >= 2; }));
    rig.driver->slew_to_coordinates_async(7.0, 45.0);
    REQUIRE(wait_for_command(rig.mount, ":MS1#", 2));
    const int stops = rig.stops();
    advance_verify_for(rig.clock, std::chrono::seconds(5));
    CHECK(rig.stops() == stops);
    CHECK(slewing_error(*rig.driver).empty());  // the old check's failure never reaches the new GOTO
    rig.driver->set_connected(false);
}

// Issue #2396 (AB-9): the :Q# a reconnect sends for a GOTO the lost link left running is a stop like AbortSlew's, so a
// mount that ignores it must not read as stopped.
TEST_CASE("iOptron Link - a relink stop the mount ignores is sent again, then Slewing raises",
          "[ioptron][telescope][abort][unit][link-lost][goto-safety]") {
    const bool status_lies = GENERATE(false, true);
    CAPTURE(status_lies);
    RunningMount rig;
    rig.mount.ignore_stops(10);
    rig.start_slew();
    auto& mount = rig.mount;
    auto& clock = rig.clock;
    auto& driver = rig.driver;
    // The fault latches and stands past the staleness bound: the link is lost with the GOTO running.
    const auto lose_link = [&] {
        mount.set_fail_reads(true);
        for (int i = 0; i < 4; ++i) CHECK_THROWS(driver->sync_to_coordinates(12.0, 20.0));
        clock.advance(alpacacore::util::kLinkStalenessBound);
        CHECK_THROWS((void)driver->get_tracking());
        REQUIRE_FALSE(driver->get_connected());
        mount.set_fail_reads(false);
    };
    lose_link();
    mount.status_lies_until_stable(status_lies);

    const int q_before = mount.count(":Q#");
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string then = GENERATE(std::string("never obeys"), std::string("obeys"), std::string("lost again"));
    CAPTURE(then);
    if (then == "lost again") {
        lose_link();
        mount.ignore_stops(0);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        CHECK_FALSE(mount.moving());  // the stop was still owed
        driver->set_connected(false);
        return;
    }
    REQUIRE(rig.check.parked(rig.clock));
    REQUIRE(clock.wait_for_quiescent(std::chrono::seconds(5)));  // the new session's poll too: Slewing reads its frame
    if (then == "obeys") {
        mount.ignore_stops(0);
        CHECK(advance_verify_until(clock, [&] { return !mount.moving(); }));
        advance_verify_for(clock, std::chrono::seconds(4));
        CHECK(mount.count(":Q#") == q_before + 2);
        CHECK(slewing_error(*driver).empty());
        CHECK_FALSE(driver->get_slewing());
        driver->set_connected(false);
        return;
    }
    CHECK(advance_verify_until(clock, [&] { return !slewing_error(*driver).empty(); }));
    const std::string error = slewing_error(*driver);
    const std::string outcome = !error.empty() ? error : (driver->get_slewing() ? "true" : "false");
    CAPTURE(outcome);
    CHECK(mount.moving());
    CHECK(outcome == kStopNotVerified);
    CHECK(mount.count(":Q#") == q_before + 3);
    driver->set_connected(false);
}

namespace {

namespace io = alpacacore::vendor::ioptron;

// A :Q# that cannot be written while the link stays up.
alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> unwritable_stop() {
    return {EHOSTUNREACH, [](const std::string& cmd) { return cmd == ":Q#"; }};
}

// The dispatch has read its :MS1# reply: a loss it met itself would owe the stop from there.
bool dispatch_ended(alpacacore::TelescopeDriver& driver) {
    return alpacacore::test::wait_until([&] { return !io::slew_dispatch_live_for_testing(driver); });
}

}  // namespace

// #3921: the link was up when set_connected() looked, and was lost before it had the driver locks. It must act as on
// any lost link: join the old session's bodies and owe the GOTO left running a stop, which the Connect sends first.
TEST_CASE("iOptron Link - a loss while set_connected waits for the driver locks still stops the old session",
          "[ioptron][telescope][abort][unit][link-lost][goto-safety]") {
    RunningMount rig;
    rig.mount.ignore_stops(0);  // the fake runs the GOTO until the first :Q#
    require_state_lock_wraps([&] { rig.start_slew(); });
    REQUIRE(dispatch_ended(*rig.driver));
    bool lost = false;
    std::size_t sent = 0;
    const std::function<void()> lose_before_lock = [&] {
        rig.mount.reset_link();
        CHECK_THROWS_AS(rig.driver->set_tracking(true), alpacacore::AlpacaException);  // finds the reset
        lost = !rig.driver->get_connected();
        sent = rig.mount.commands().size();
    };
    REQUIRE(rig.driver->get_connected());
    SECTION("a Connect") {
        before_ioptron_lock = &lose_before_lock;
        rig.driver->set_connected(true);
    }
    SECTION("a Disconnect, then a Connect") {
        before_ioptron_lock = &lose_before_lock;
        rig.driver->set_connected(false);
        CHECK_FALSE(rig.driver->get_connected());
        rig.driver->set_connected(true);
    }
    before_ioptron_lock = nullptr;
    REQUIRE(lost);
    REQUIRE(rig.driver->get_connected());
    const auto log = rig.mount.commands();
    REQUIRE(log.size() > sent);
    CHECK(log[sent] == ":Q#");
    CHECK_FALSE(rig.mount.moving());
    CHECK_FALSE(io::motion_bound_watchdog_running_for_testing(*rig.driver));
    rig.driver->set_connected(false);
}

// #3921: the motion goes on when AbortSlew's :Q# cannot be written, so its deadline must still stop it.
TEST_CASE("iOptron AbortSlew - a stop that cannot be written leaves the motion its deadline",
          "[ioptron][telescope][abort][unit][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = io::create_ioptron_telescope(0, endpoint(mount.port()), clock);
    alpacacore::test::MotionWorker watchdog;
    io::seams_for_testing(*driver).motion_bound_watchdog_spawn.set(watchdog.spawn());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    std::string bound;
    SECTION("a GOTO") {
        driver->slew_to_coordinates_async(6.0, 45.0);
        REQUIRE(wait_for_command(mount, ":MS1#", 1));
        REQUIRE(dispatch_ended(*driver));
        bound = "The slew did not end within";
    }
    SECTION("a Park") {
        driver->park();
        bound = "The park did not end within";
    }
    SECTION("a FindHome") {
        driver->find_home();
        bound = "The FindHome did not end within";
    }
    mount.set_system_status(2);
    REQUIRE(watchdog.parked(clock));

    auto fault = unwritable_stop();
    fault.arm();
    alpacacore::test::require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(fault.failed() == 1);
    fault.disarm();
    CHECK(driver->get_slewing());
    CHECK(advance_verify_until(
        clock, [&] { return mount.count(":Q#") >= 1; }, alpacacore::util::kMaxSlewDuration + std::chrono::seconds(5)));
    CHECK(slewing_error(*driver).find(bound) != std::string::npos);
    driver->set_connected(false);
}

// #3921: only a stop that went out acts on a stored failure.
TEST_CASE("iOptron AbortSlew - a stop that cannot be written keeps the stored slew error",
          "[ioptron][telescope][abort][unit][goto-safety]") {
    RunningMount rig;
    rig.mount.ignore_stops(10);
    rig.start_and_abort();
    advance_verify_for(rig.clock, std::chrono::seconds(6));
    REQUIRE(slewing_error(*rig.driver) == kStopNotVerified);

    auto fault = unwritable_stop();
    fault.arm();
    alpacacore::test::require_alpaca_error([&] { rig.driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(fault.failed() == 1);
    CHECK(slewing_error(*rig.driver) == kStopNotVerified);
    rig.driver->set_connected(false);
}

// #3921: the second AbortSlew ends the first one's stop check before it finds that it cannot send its own stop.
TEST_CASE("iOptron AbortSlew - a stop that cannot be written keeps the check of the stop before it",
          "[ioptron][telescope][abort][unit][goto-safety]") {
    RunningMount rig;
    rig.mount.ignore_stops(1);
    rig.start_and_abort();
    rig.check.state->id = std::thread::id{};
    {
        auto fault = unwritable_stop();
        fault.arm();
        alpacacore::test::require_alpaca_error([&] { rig.driver->abort_slew(); },
                                               alpacacore::AlpacaError::DriverException);
        REQUIRE(fault.failed() == 1);
    }
    CHECK(rig.driver->get_slewing());
    CHECK(rig.check.parked(rig.clock));
    CHECK(advance_verify_until(rig.clock, [&] { return !rig.mount.moving(); }));
    CHECK(alpacacore::test::slewing_ends_verified(*rig.driver, rig.clock));
    rig.driver->set_connected(false);
}

// #3921: a failed retarget took over the running GOTO's deadline and ended it, so no deadline is left to stop the mount
// when AbortSlew's :Q# cannot be written either. The stop check then sends that stop.
TEST_CASE("iOptron AbortSlew - a stop that cannot be written is sent again when no deadline bounds the motion",
          "[ioptron][telescope][abort][unit][goto-safety]") {
    RunningMount rig;
    rig.mount.ignore_stops(0);  // the fake runs the GOTO until a :Q#
    rig.start_slew();
    REQUIRE(dispatch_ended(*rig.driver));
    io::poll_state_now_for_testing(*rig.driver);  // the driver's frame shows the motion
    {
        alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> fault(
            EHOSTUNREACH, [](const std::string& cmd) { return cmd == ":Q#" || cmd.rfind(":SRA", 0) == 0; });
        fault.arm();
        rig.driver->slew_to_coordinates_async(5.0, 45.0);
        REQUIRE(alpacacore::test::wait_until([&] { return !slewing_error(*rig.driver).empty(); }));
        REQUIRE(fault.failed() == 1);
        alpacacore::test::require_alpaca_error([&] { rig.driver->abort_slew(); },
                                               alpacacore::AlpacaError::DriverException);
        REQUIRE(fault.failed() == 2);
    }
    REQUIRE(rig.mount.moving());
    REQUIRE(rig.stops() == 0);
    CHECK(rig.check.parked(rig.clock));
    CHECK(advance_verify_until(rig.clock, [&] { return !rig.mount.moving(); }));
    advance_verify_for(rig.clock, std::chrono::seconds(4));
    CHECK(rig.stops() == 1);  // verified: no second stop
    // The retarget's error stays: no AbortSlew went out to clear it.
    CHECK(slewing_error(*rig.driver).find("SlewToCoordinatesAsync failed") == 0);
    rig.driver->set_connected(false);
}

// #4310: a start of the stop check meets an AbortSlew that joins the check before it. The slot refused that start, and
// Slewing raised "the operations are being stopped; try again" although no stop was lost.
TEST_CASE("iOptron AbortSlew - a stop check that starts while it ends the older one leaves no Slewing error",
          "[ioptron][telescope][abort][unit][goto-safety][issue4310]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    mount.ignore_stops(0);  // the fake runs each GOTO until a :Q#
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::MotionWorker watchdog;
    alpacacore::test::MotionWorker check;
    alpacacore::test::Latch gap;
    std::atomic<bool> in_gap{false};
    std::atomic<bool> gap_body_ended{false};
    std::atomic<bool> older_ended{false};
    std::atomic<int> stops_before{1 << 20};    // no stop counts before the second GOTO
    std::function<void()> hold_in_gap = [&] {  // the watchdog, after its :Q# and before it starts its check
        if (mount.count(":Q#") <= stops_before) return;
        after_ioptron_lock_release = nullptr;
        in_gap = true;
        gap.block();
    };
    std::atomic<int> checks{0};
    std::atomic<int> abort_code{-2};  // -2: AbortSlew has not returned
    auto driver = io::create_ioptron_telescope(0, endpoint(mount.port()), clock);
    std::jthread client;
    // A promise that dies unset lets its waiter go, so a failing REQUIRE leaves no worker behind. A Latch gives up
    // after 20 s of real time, too short for a hold that spans a GOTO's whole deadline.
    std::promise<void> start_older;
    std::promise<void> end_older;
    const alpacacore::test::ReleaseLatchOnExit release_gap{gap};
    auto& seams = io::seams_for_testing(*driver);
    seams.stop_verify_spawn.set([&, spawn = check.spawn(), start = start_older.get_future().share(),
                                 end = end_older.get_future().share()](std::function<void()> body) {
        if (++checks > 1) return spawn(std::move(body));
        return spawn([&older_ended, start, end, body = std::move(body)] {
            start.wait();
            body();
            older_ended = true;
            end.wait();
        });
    });
    seams.motion_bound_watchdog_spawn.set([&, spawn = watchdog.spawn()](std::function<void()> body) {
        return spawn([&, body = std::move(body)] {
            after_ioptron_lock_release = &hold_in_gap;
            body();
            if (after_ioptron_lock_release == nullptr) gap_body_ended = true;
        });
    });
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->slew_to_coordinates_async(5.0, 45.0);
    REQUIRE(wait_for_command(mount, ":MS1#", 1));
    REQUIRE(dispatch_ended(*driver));
    driver->abort_slew();
    REQUIRE(checks.load() == 1);  // the older check, whose thread is held

    watchdog.state->id = std::thread::id{};
    require_state_lock_wraps([&] { driver->slew_to_coordinates_async(6.0, 45.0); });
    REQUIRE(wait_for_command(mount, ":MS1#", 2));
    REQUIRE(dispatch_ended(*driver));
    REQUIRE(watchdog.parked(clock));
    stops_before = mount.count(":Q#");
    io::set_state_poll_paused_for_testing(*driver, true);  // the poll starts a pending check too
    const auto end = clock.now() + alpacacore::util::kMaxSlewDuration + 5s;
    while (!in_gap && clock.now() < end) {
        io::poll_state_now_for_testing(*driver);
        clock.advance(1s);
        // The watchdog that is held in the gap does not settle on the clock.
        REQUIRE(alpacacore::test::wait_until([&] { return in_gap || clock.wait_for_woken_settled(20ms); }, 20s));
    }
    REQUIRE(in_gap);
    REQUIRE(checks.load() == 1);
    // The older check waits on the clock, which stands still: only the reap of an AbortSlew ends that wait. Its thread
    // is then held, so that AbortSlew stands in the join.
    start_older.set_value();
    REQUIRE(check.parked(clock));
    client = std::jthread([&] { abort_code = alpacacore::test::worker_code_of([&] { driver->abort_slew(); }); });
    REQUIRE(alpacacore::test::wait_until([&] { return older_ended.load(); }));
    gap.release();
    // Before #4310 the watchdog's start was refused here at once. It now waits for the join, which no event marks: the
    // bound is short, and its end is no failure.
    static_cast<void>(alpacacore::test::wait_until([&] { return gap_body_ended.load(); }, 1s));
    const std::string during = slewing_error(*driver);
    CHECK(during.find("did not end within") != std::string::npos);  // the deadline's own error stays
    CHECK(during.find("could not be verified") == std::string::npos);

    end_older.set_value();
    client.join();
    REQUIRE(abort_code == 0);
    REQUIRE(alpacacore::test::wait_until([&] { return gap_body_ended.load(); }, 5s));
    io::set_state_poll_paused_for_testing(*driver, false);
    CHECK(alpacacore::test::slewing_ends_verified(*driver, clock));
    CHECK_FALSE(mount.moving());
    driver->set_connected(false);
}

// #3921: the clock sync is not the connect. A slot that refuses its thread costs the sync only: the Connect succeeds,
// and the check of the relink's stop still starts.
TEST_CASE("iOptron Link - a refused clock-sync thread fails neither the Connect nor the relink's stop check",
          "[ioptron][telescope][abort][unit][link-lost][goto-safety]") {
    RunningMount rig;
    rig.mount.ignore_stops(1);
    rig.start_slew();
    REQUIRE(dispatch_ended(*rig.driver));
    SECTION("the operating system refuses a worker") {
        io::seams_for_testing(*rig.driver).clock_sync_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    }
    SECTION("a non-standard exception comes from the thread factory") {
        io::seams_for_testing(*rig.driver).clock_sync_spawn.set([](std::function<void()>) -> std::thread { throw 1; });
    }
    rig.mount.reset_link();
    io::poll_state_now_for_testing(*rig.driver);  // finds the reset
    REQUIRE_FALSE(rig.driver->get_connected());

    CHECK_NOTHROW(rig.driver->set_connected(true));
    REQUIRE(rig.driver->get_connected());
    CHECK(rig.stops() == 1);  // the relink's, which the mount ignores
    CHECK(rig.check.parked(rig.clock));
    CHECK(advance_verify_until(rig.clock, [&] { return !rig.mount.moving(); }));
    CHECK(rig.stops() == 2);
    rig.driver->set_connected(false);
}
