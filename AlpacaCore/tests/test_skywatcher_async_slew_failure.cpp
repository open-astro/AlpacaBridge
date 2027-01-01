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

// open-astro#575: an async slew that fails AFTER the initiator returned used
// to be logged and forgotten -- the next Slewing read answered false, which a
// client cannot tell apart from a successful arrival. The ASCOM completion
// property contract (.claude/skills/ascom-alpaca-protocol/references/
// async-and-errors.md, "Completion property") requires the next Slewing read
// to return an Alpaca error instead, kept until a later valid command
// (AbortSlew, a new slew initiator, disconnect) clears it.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/motion_limits.h>
#include <alpacacore/vendor/skywatcher/skywatcher_telescope_driver.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_skywatcher_mount.h"
#include "fake_task_clock.h"

namespace sw = alpacacore::vendor::skywatcher;
using alpacacore::test::FakeSkyWatcherMount;

namespace {

sw::ConnectionInfo endpoint(const FakeSkyWatcherMount& mount) {
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.udp_port = mount.port();
    info.response_timeout_ms = 250;
    return info;
}

std::unique_ptr<alpacacore::TelescopeDriver> connected_driver(const FakeSkyWatcherMount& mount,
                                                              alpacacore::test::FakeTaskClock& clock) {
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 39.7392, -104.9903, 1609.0, {}, {}, clock);
    driver->set_connected(true);
    return driver;
}

constexpr auto kClockStep = std::chrono::milliseconds(50);
constexpr auto kRendezvous = std::chrono::milliseconds(2000);
// The first look for a parked task, which a task between two polls reaches at once.
constexpr auto kQuickRendezvous = std::chrono::milliseconds(50);
// A connected driver keeps its status poll (decision 0010) parked on the clock
// between polls: one waiter that is always there, counted before any task a
// case is waiting for.
constexpr std::size_t kPollerWaiter = 1;

// step_until() in kClockStep steps; false when `budget` of virtual time passes first. A slew task's polls and the
// mount's motion both run on that clock, so nothing here sleeps for real time.
bool run_clock_until(alpacacore::test::FakeTaskClock& clock, const std::function<bool()>& pred,
                     std::chrono::milliseconds budget) {
    return alpacacore::test::step_until(clock, pred, {.step = kClockStep, .limit = budget, .rendezvous = kRendezvous});
}

// Threw only for the driver-specific DriverException (0x500) the #575 contract
// requires; any other code is ThrewOther, so a changed code fails the tests.
enum class SlewingRead : std::uint8_t { True, False, Threw, ThrewOther };

SlewingRead read_slewing(alpacacore::TelescopeDriver& driver, std::string* message = nullptr) {
    try {
        return driver.get_slewing() ? SlewingRead::True : SlewingRead::False;
    } catch (const alpacacore::AlpacaException& ex) {
        if (message) *message = ex.what();
        return ex.error_code() == alpacacore::AlpacaError::DriverException ? SlewingRead::Threw
                                                                           : SlewingRead::ThrewOther;
    }
}

}  // namespace

TEST_CASE("SkyWatcher async - a slew that fails after dispatch surfaces through Slewing (#575)",
          "[skywatcher][async][slewfailure]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);

    // The goto starts RA first; refusing that ":J" with "!2" (Motor not
    // stopped) makes dispatch_predicted_goto_locked() throw INSIDE the slew
    // task, after slew_to_coordinates_async() has already returned.
    driver->set_tracking(true);  // equatorial slews need Tracking (open-astro#1274)
    mount.reject_start_motion(1, 1);
    const double lst = driver->get_sidereal_time();
    const double target_ra = std::fmod(lst - 2.0 + 24.0, 24.0);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(target_ra, 40.0));

    // Today the task logs "Async slew failed" and Slewing settles to FALSE --
    // indistinguishable from a landed goto. It must instead become an error.
    std::string message;
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; },
        std::chrono::milliseconds(10000)));
    CHECK_FALSE(message.empty());
    CHECK(message.find("Slew") != std::string::npos);  // names the ASCOM operation

    // Preserved until a client-visible clearing command: a second poller
    // (web UI, ConformU's 500 ms loop) must see the same failure, not false.
    CHECK(read_slewing(*driver) == SlewingRead::Threw);

    // AbortSlew is a valid later command: it clears the stored failure and
    // Slewing reads normally again.
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(read_slewing(*driver) == SlewingRead::False);

    // And a fresh async slew (the fake accepts this one) is a clean start:
    // Slewing=true with no stale error in the way, landing as usual.
    // The failed goto left Tracking off, so the client switches it on again first.
    driver->set_tracking(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(target_ra, 40.0));
    CHECK(read_slewing(*driver) == SlewingRead::True);
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver) == SlewingRead::False; }, std::chrono::milliseconds(30000)));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a goto that fails after RA started stops the axes (#2407)",
          "[skywatcher][async][slewfailure]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);  // equatorial slews need Tracking (open-astro#1274)
    // RA's goto starts, then Dec's ":J" is refused: the body throws with RA
    // still on its way, five hours of RA from the target.
    mount.reject_start_motion(2, 1);
    const double lst = driver->get_sidereal_time();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(std::fmod(lst - 5.0 + 24.0, 24.0), 20.0));
    std::string message;
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; },
        std::chrono::milliseconds(10000)));
    CHECK(message.find("SlewToCoordinatesAsync failed") != std::string::npos);
    // Slewing no longer claims motion, so nothing may still be moving.
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_tracking());  // the stop ended the drive too
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a goto that times out with an axis still running stops it (#2407)",
          "[skywatcher][async][slewfailure]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);  // equatorial slews need Tracking (open-astro#1274)
    const double lst = driver->get_sidereal_time();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(std::fmod(lst - 5.0 + 24.0, 24.0), 20.0));
    // Both axes are on their way: Dec then stalls, running in goto mode
    // without moving until a stop clears it, so the 180 s wait gives up.
    REQUIRE(run_clock_until(clock, [&] { return mount.frames_seen('J') >= 2; }, std::chrono::milliseconds(10000)));
    mount.set_axis_running(2, true, /*speed_mode=*/false);
    std::string message;
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; },
        std::chrono::milliseconds(200000)));
    CHECK(message.find("Slew timed out") != std::string::npos);
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(mount.axis_running(1));
    REQUIRE_NOTHROW(driver->abort_slew());
    driver->set_connected(false);
}

// #2699: the 180 s GOTO deadline's stop is verified (the shared stop check, util::run_verified_stop()). A ":L" the
// board answers while Dec runs on is sent again, util::kStopResendRounds stops in all, and Slewing then raises the
// timeout and util::kStopNotVerifiedText, the first cause first (#4146).
namespace {

// Steps the clock while the poll and the stop check wait on it, until Slewing raises the not-verified text; with no
// stop check on the clock it ends at once.
void step_stop_check(alpacacore::test::FakeTaskClock& clock, alpacacore::TelescopeDriver& driver,
                     std::string* message) {
    for (int poll = 0; poll < 40 && !message->ends_with(alpacacore::util::kStopNotVerifiedText); ++poll) {
        if (!clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous)) break;
        clock.advance(std::chrono::milliseconds(250));
        clock.wait_for_woken_settled(kRendezvous);
        (void)read_slewing(driver, message);
    }
}

}  // namespace

TEST_CASE("SkyWatcher async - a goto deadline stop the board ignores raises the not-verified text",
          "[skywatcher][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);  // equatorial slews need Tracking (open-astro#1274)
    const double lst = driver->get_sidereal_time();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(std::fmod(lst - 5.0 + 24.0, 24.0), 20.0));
    REQUIRE(run_clock_until(clock, [&] { return mount.frames_seen('J') >= 2; }, std::chrono::milliseconds(10000)));
    // Dec stalls, running in goto mode without moving, and the board ignores every ":L" on it.
    mount.set_axis_running(2, true, /*speed_mode=*/false);
    mount.ignore_instant_stops(2, 100);
    const int stops_before = mount.stop_count(2);
    std::string message;
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; },
        std::chrono::milliseconds(200000)));
    CHECK(message.find("Slew timed out") != std::string::npos);
    const std::string both = message + "; " + alpacacore::util::kStopNotVerifiedText;
    step_stop_check(clock, *driver, &message);
    CHECK(message == both);
    CHECK(mount.stop_count(2) - stops_before == alpacacore::util::kStopResendRounds);
    mount.ignore_instant_stops(2, 0);
    driver->set_connected(false);
}

// #4057: the body of a goto past its deadline starts its stop check with no driver lock held, so a client's whole
// AbortSlew, with the start of its own check, can run first. The older check must not take the place of the newer one:
// it ends at once, and then nobody stops Dec, which ignored both stops, or ends the watch that holds Slewing true.
TEST_CASE("SkyWatcher async - an AbortSlew before the stop check of a timed-out goto keeps its own check (#4057)",
          "[skywatcher][async][abort][slewfailure][goto-safety][issue4057]") {
    alpacacore::test::CountedBodies slew_bodies;  // declared first, with the latch: both outlive the driver
    alpacacore::test::Latch older_held;
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    const alpacacore::test::ReleaseLatchOnExit release_older{older_held};
    auto& seams = sw::seams_for_testing(*driver);
    seams.slew_spawn.set(slew_bodies.factory());
    std::atomic<int> starts{0};
    std::atomic<bool> in_gap{false};
    seams.stop_check_before_start.set([&] {
        if (starts.fetch_add(1) != 0) return;  // only the goto body's start, the older one, waits here
        in_gap.store(true);
        older_held.block();
    });
    driver->set_tracking(true);  // equatorial slews need Tracking (open-astro#1274)
    const double lst = driver->get_sidereal_time();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(std::fmod(lst - 5.0 + 24.0, 24.0), 20.0));
    REQUIRE(run_clock_until(clock, [&] { return mount.frames_seen('J') >= 2; }, std::chrono::milliseconds(10000)));
    // Dec stalls in goto mode, and the board ignores the deadline's ":L" and the one of the AbortSlew below.
    mount.set_axis_running(2, true, /*speed_mode=*/false);
    mount.ignore_instant_stops(2, 2);
    const int stops_before = mount.stop_count(2);
    REQUIRE(run_clock_until(clock, [&] { return in_gap.load(); }, std::chrono::milliseconds(200000)));

    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(starts.load() == 2);  // the AbortSlew started its own check inside the gap
    CHECK(mount.stop_count(2) - stops_before == 2);
    CHECK(read_slewing(*driver) == SlewingRead::True);  // Dec runs on
    older_held.release();
    REQUIRE(slew_bodies.ended());  // so the older start has run

    CHECK(run_clock_until(
        clock, [&] { return read_slewing(*driver) == SlewingRead::False; }, std::chrono::milliseconds(10000)));
    CHECK_FALSE(mount.axis_running(2));
    CHECK(mount.stop_count(2) - stops_before == 3);  // the AbortSlew's check sent the stop again
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher sync slew - a goto deadline stop the board ignores raises the not-verified text",
          "[skywatcher][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);  // equatorial slews need Tracking (open-astro#1274)
    const double lst = driver->get_sidereal_time();
    std::atomic<bool> done{false};
    std::string thrown;
    std::thread slewer([&] {
        try {
            driver->slew_to_coordinates(std::fmod(lst - 5.0 + 24.0, 24.0), 20.0);
        } catch (const std::exception& ex) {
            thrown = ex.what();
        }
        done.store(true);
    });
    CHECK(alpacacore::test::wait_for_caller(clock, slewer.get_id(), [&] { return done.load(); }));
    const bool dispatched =
        run_clock_until(clock, [&] { return mount.frames_seen('J') >= 2; }, std::chrono::milliseconds(10000));
    // Dec stalls, running in goto mode without moving, and the board ignores every ":L" on it.
    mount.set_axis_running(2, true, /*speed_mode=*/false);
    mount.ignore_instant_stops(2, 100);
    const int stops_before = mount.stop_count(2);
    const bool returned = run_clock_until(clock, [&] { return done.load(); }, std::chrono::milliseconds(200000));
    while (!done.load()) {
        clock.advance(std::chrono::hours(1));  // release a hung caller so the thread can join
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    slewer.join();
    REQUIRE(dispatched);
    REQUIRE(returned);
    CHECK(thrown.find("Slew timed out") != std::string::npos);
    std::string message;
    (void)read_slewing(*driver, &message);
    step_stop_check(clock, *driver, &message);
    CHECK(message == alpacacore::util::kStopNotVerifiedText);
    CHECK(mount.stop_count(2) - stops_before == alpacacore::util::kStopResendRounds);
    mount.ignore_instant_stops(2, 0);
    driver->set_connected(false);
}

// The count-frame FindHome (no home sensors) is a GOTO with the same 180 s deadline; its stop is verified in the body
// (fail_phase_at_deadline_locked(), as the Park deadline's).
TEST_CASE("SkyWatcher async - a count-frame FindHome deadline stop the board ignores raises the not-verified text",
          "[skywatcher][async][homefailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 20.0);
    REQUIRE_NOTHROW(driver->find_home());
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(10000)));
    // Dec stalls, running in goto mode without moving, and the board ignores every ":L" on it.
    mount.set_axis_running(2, true, /*speed_mode=*/false);
    mount.ignore_instant_stops(2, 100);
    const int stops_before = mount.stop_count(2);
    std::string message;
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; },
        std::chrono::milliseconds(200000)));
    CHECK(message.find(std::string("FindHome failed: Slew timed out; the stop failed (") +
                       alpacacore::util::kStopNotVerifiedText + "), the mount may still be moving") !=
          std::string::npos);
    // The guard's three stops, then the phase failure's own stop (fail_async_phase_locked(), as for the Park deadline).
    CHECK(mount.stop_count(2) - stops_before == alpacacore::util::kStopResendRounds + 1);
    CHECK_FALSE(driver->get_at_home());
    mount.ignore_instant_stops(2, 0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a new slew initiator replaces the stored failure (#575)",
          "[skywatcher][async][slewfailure]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);

    driver->set_tracking(true);  // equatorial slews need Tracking (open-astro#1274)
    mount.reject_start_motion(1, 1);
    const double lst = driver->get_sidereal_time();
    const double target_ra = std::fmod(lst - 2.0 + 24.0, 24.0);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(target_ra, 40.0));
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver) == SlewingRead::Threw; }, std::chrono::milliseconds(10000)));

    // No AbortSlew in between: the next initiator itself clears the failure
    // (a client that retries the goto must not be told the OLD goto failed).
    // The failure stopped both axes and with them the drive (open-astro#2407),
    // so the client switches Tracking on again first; that does not clear it.
    driver->set_tracking(true);
    REQUIRE(read_slewing(*driver) == SlewingRead::Threw);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(target_ra, 40.0));
    CHECK(read_slewing(*driver) == SlewingRead::True);
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver) == SlewingRead::False; }, std::chrono::milliseconds(30000)));
    driver->set_connected(false);
}

// GUARD, not a proof: this case is GREEN before the fix and stays green
// after it. It pins the regression risk named in the #575 design: AbortSlew
// cancels the slew task by making wait_for_slew_complete() throw "Slew wait
// cancelled" into the SAME catch block that must now record real failures.
// A fix that records the cancellation as a failure turns this red.
TEST_CASE("SkyWatcher async - AbortSlew's own cancellation is not reported as a slew failure (#575)",
          "[skywatcher][async][slewfailure]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);

    const double lst = driver->get_sidereal_time();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(std::fmod(lst - 5.0 + 24.0, 24.0), 20.0));
    REQUIRE(read_slewing(*driver) == SlewingRead::True);
    // The slew task is parked on the clock (its goto dispatch / polls).
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));
    clock.advance(std::chrono::milliseconds(400));
    clock.wait_for_woken_settled(kRendezvous);
    driver->abort_slew();  // joins the slew task: its catch block has run by now
    CHECK(read_slewing(*driver) == SlewingRead::False);
    // Aborted: nothing is parked on the clock now, so only the mount moves.
    clock.advance(std::chrono::milliseconds(500));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

// #2824: the park deadline is the shared slew budget (util::park_time_budget(), 300 s), and its stop is verified.
// #3371: with both axes' first stops refused, the next round stops both and the log names the first refusal.
// Falsified by: skywatcher_telescope_driver.cpp stop_both() dropping `if (!failure)`, (the log blames Dec's stop for a
// stop that RA refused first).
TEST_CASE("SkyWatcher async - a park still running at the 300 s slew budget gets a verified stop",
          "[skywatcher][async][parkfailure][goto-safety]") {
    const bool both_refused = GENERATE(false, true);
    CAPTURE(both_refused);
    std::mutex log_mutex;
    std::vector<std::string> refused_stops;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                       [&](alpacacore::logging::LogLevel, std::string_view line) {
                                           if (line.find("the stop failed") == std::string_view::npos) return;
                                           std::lock_guard<std::mutex> lock(log_mutex);
                                           refused_stops.emplace_back(line);
                                       });
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(1, 20.0);
    mount.jump_axis_degrees(2, 20.0);
    const auto parked_at = clock.now();
    REQUIRE_NOTHROW(driver->park());
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(10000)));
    // Dec stalls, running in goto mode without moving until a stop clears it.
    mount.set_axis_running(2, true, /*speed_mode=*/false);
    mount.reject_instant_stop(1, 1);
    if (both_refused) mount.reject_instant_stop(2, 1);
    const int stops = mount.frames_seen('L');
    REQUIRE(run_clock_until(clock, [&] { return mount.frames_seen('L') > stops; }, std::chrono::milliseconds(320000)));
    // No clock advance here: observe the first stop attempt before the verifier can retry.
    REQUIRE(mount.wait_for_frames('L', stops + 2, kRendezvous));
    CHECK(mount.axis_running(2) == both_refused);
    std::string message;
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; },
        std::chrono::milliseconds(320000)));
    CHECK(clock.now() - parked_at >= std::chrono::seconds(300));
    CHECK(message.find("the park did not end within 300 s; the driver stopped the mount") != std::string::npos);
    {
        std::lock_guard<std::mutex> lock(log_mutex);
        REQUIRE(refused_stops.size() == 1);
        CHECK(refused_stops[0].find("'L1'") != std::string::npos);
    }
    CHECK_FALSE(driver->get_at_park());
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    REQUIRE_NOTHROW(driver->abort_slew());
    driver->set_connected(false);
}

// #2823: an AutoHome phase past the shared home-search bound (util::kMaxHomeSearchDuration, 300 s) gets a verified
// stop.
TEST_CASE("SkyWatcher async - an AutoHome still running at the 300 s home-search bound gets a verified stop",
          "[skywatcher][async][homefailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_home_index_degrees(1, 2.0);
    mount.set_home_index_degrees(2, 2.0);
    auto driver = connected_driver(mount, clock);
    const auto homed_at = clock.now();
    REQUIRE_NOTHROW(driver->find_home());
    REQUIRE(run_clock_until(clock, [&] { return mount.start_count(1) >= 1; }, std::chrono::milliseconds(10000)));
    // RA stalls, running in goto mode without moving until a stop clears it.
    mount.set_axis_running(1, true, /*speed_mode=*/false);
    std::string message;
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; },
        std::chrono::milliseconds(320000)));
    CHECK(clock.now() - homed_at >= std::chrono::seconds(300));
    CHECK(message.find("FindHome failed: AutoHome: axes did not stop after 300 s; the driver stopped the mount") !=
          std::string::npos);
    CHECK_FALSE(driver->get_at_home());
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    REQUIRE_NOTHROW(driver->abort_slew());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - Park dispatch failure surfaces through Slewing and leaves AtPark false",
          "[skywatcher][async][parkfailure]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    // RA starts, then DEC dispatch fails: cleanup must stop both axes.
    mount.reject_start_motion(2, 1);

    REQUIRE_NOTHROW(driver->park());
    std::string message;
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; },
        std::chrono::milliseconds(10000)));
    CHECK(message.find("Park failed") != std::string::npos);
    CHECK(read_slewing(*driver) == SlewingRead::Threw);
    CHECK_FALSE(driver->get_at_park());
    CHECK(mount.stop_count(1) > 0);
    CHECK(mount.stop_count(2) > 0);
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - AutoHome failure surfaces through Slewing and leaves AtHome false",
          "[skywatcher][async][homefailure]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(driver->get_tracking());
    mount.reject_start_motion(1, 1);
    mount.reject_instant_stop(1, 1);

    REQUIRE_NOTHROW(driver->find_home());
    std::string message;
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; },
        std::chrono::milliseconds(10000)));
    CHECK(message.find("FindHome failed") != std::string::npos);
    CHECK(message.find("stopping after failure failed") != std::string::npos);
    CHECK(message.find("axis 1") != std::string::npos);
    CHECK(read_slewing(*driver) == SlewingRead::Threw);
    CHECK_FALSE(driver->get_at_home());
    CHECK_FALSE(driver->get_tracking());  // The initial AutoHome stops turned tracking off before the failure.
    CHECK(mount.stop_count(2) > 0);  // DEC stop is still attempted after the RA stop fails.
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - count-frame FindHome failure persists through Slewing",
          "[skywatcher][async][homefailure]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.reject_start_motion(1, 1);

    REQUIRE_NOTHROW(driver->find_home());
    std::string message;
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; },
        std::chrono::milliseconds(10000)));
    CHECK(message.find("FindHome failed") != std::string::npos);
    CHECK_FALSE(driver->get_at_home());
    REQUIRE_NOTHROW(driver->abort_slew());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - count-frame FindHome rejects a short landing", "[skywatcher][async][homefailure]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(1, 5.0);
    mount.land_short_by(1, 1, 0.2, 60000);

    REQUIRE_NOTHROW(driver->find_home());
    std::string message;
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; },
        std::chrono::milliseconds(10000)));
    CHECK(message.find("FindHome count-frame slew did not reach home") != std::string::npos);
    CHECK_FALSE(driver->get_at_home());
    CHECK(std::abs(mount.axis_degrees(1)) > 0.1);

    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

// #3987: a Park whose axis ends its GOTO short (a stall, a stop from another controller) is a failed Park. One axis at
// a time, on a board with home sensors and one without, and with a park position away from home.
TEST_CASE("SkyWatcher async - a Park whose axis stops short raises, and a second Park parks (#3987)",
          "[skywatcher][async][parkfailure]") {
    const int channel = GENERATE(1, 2);
    const bool home_sensors = GENERATE(true, false);
    CAPTURE(channel, home_sensors);
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(home_sensors ? alpacacore::test::FakeMountProfile::wave_100i()
                                           : alpacacore::test::FakeMountProfile::eqm35_pro(),
                              clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(1, 10.0);
    mount.jump_axis_degrees(2, 15.0);
    driver->set_park();
    mount.jump_axis_degrees(1, 40.0);
    mount.jump_axis_degrees(2, 45.0);

    driver->park();
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_in_goto(channel); }, std::chrono::milliseconds(10000)));
    mount.set_axis_running(channel, false, /*speed_mode=*/false);
    std::string message;
    REQUIRE(run_clock_until(
        clock,
        [&] {
            CHECK_FALSE(driver->get_at_park());
            const auto read = read_slewing(*driver, &message);
            REQUIRE(read != SlewingRead::False);
            return read == SlewingRead::Threw;
        },
        std::chrono::milliseconds(60000)));
    CHECK(message.find("Park failed: the axes stopped short of the park position") != std::string::npos);
    CHECK_FALSE(driver->get_at_park());
    CHECK_FALSE(driver->get_at_home());

    driver->park();
    REQUIRE(run_clock_until(clock, [&] { return driver->get_at_park(); }, std::chrono::milliseconds(60000)));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(std::abs(mount.axis_degrees(1) - 10.0) < 0.001);
    CHECK(std::abs(mount.axis_degrees(2) - 15.0) < 0.001);
    driver->set_connected(false);
}

// #3987: a landing that still creeps in when the settle wait gives up is a good Park: 0.08 degrees of axis is far more
// than any measured landing residual (11 counts, 1.5 arc seconds).
TEST_CASE("SkyWatcher async - a Park that lands within 0.1 degrees of the park position is parked (#3987)",
          "[skywatcher][async][parkfailure]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(1, 5.0);
    mount.jump_axis_degrees(2, 5.0);
    mount.land_short_by(1, 1, 0.08, 3600000);
    mount.land_short_by(2, 1, 0.08, 3600000);

    driver->park();
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver) != SlewingRead::True; }, std::chrono::milliseconds(60000)));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(driver->get_at_park());
    CHECK(std::abs(mount.axis_degrees(1)) > 0.05);
    CHECK(std::abs(mount.axis_degrees(2)) > 0.05);
    driver->set_connected(false);
}

// #3987: AutoHome writes home into the count frame where its last approach ends, so an approach that ends short must
// write nothing: every later position would be off by the missing part.
TEST_CASE("SkyWatcher async - an AutoHome whose last approach stops short raises and keeps the count frame (#3987)",
          "[skywatcher][async][homefailure]") {
    const int channel = GENERATE(1, 2);
    CAPTURE(channel);
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_home_index_degrees(1, 2.0);
    mount.set_home_index_degrees(2, 2.0);
    auto driver = connected_driver(mount, clock);

    driver->find_home();
    // The starts of one axis: the step off the sensor, the detect sweep, the back-off, the last approach.
    REQUIRE(run_clock_until(
        clock, [&] { return mount.start_count(channel) == 4 && mount.axis_in_goto(channel); },
        std::chrono::milliseconds(120000)));
    mount.set_axis_running(channel, false, /*speed_mode=*/false);
    std::string message;
    REQUIRE(run_clock_until(
        clock,
        [&] {
            REQUIRE_FALSE(driver->get_at_home());
            return read_slewing(*driver, &message) == SlewingRead::Threw;
        },
        std::chrono::milliseconds(60000)));
    CHECK(message.find("FindHome failed: AutoHome: the axes stopped short of the home index") != std::string::npos);
    CHECK_FALSE(driver->get_at_home());
    CHECK(mount.frames_seen('E') == 0);

    driver->find_home();
    REQUIRE(run_clock_until(clock, [&] { return driver->get_at_home(); }, std::chrono::milliseconds(300000)));
    CHECK(std::abs(mount.physical_degrees(channel) - 2.0) < 0.001);
    driver->set_connected(false);
}

// open-astro#2552: a MoveAxis takes no slew-slot claim, so it does not supersede a FindHome body, and a rate-0
// MoveAxis on an axis with no jog commands nothing at all. Neither may hide the body's later failure. Both used to
// start a new failure epoch, and the body's failure path then returned before it dropped homing_: Slewing read
// true with nothing moving, the failure was lost, and the failure stop never ran. (A Park cannot meet this: a
// MoveAxis while parking is refused with InvalidWhileParked before it touches the epoch.)
// Only Dec has a way to go here, and it stalls in goto mode, so the body's 180 s wait gives up with Dec still
// running; the MoveAxis drives the idle RA axis (a jog, started and stopped) or commands nothing (the no-op). The
// jog's stop also stops Dec (#3306), so after a jog the body fails on its lost claim instead.
namespace {

// The body's 180 s wait started before this budget does, so it times out inside it. Kept tight: once the body has
// ended, each step waits out the clock rendezvous in real time, so a red run would otherwise take an hour.
constexpr auto kPastSlewTimeout = std::chrono::milliseconds(181000);

enum class MidBodyMoveAxis : std::uint8_t { NoOp, Jog };

void move_axis_on_clock(alpacacore::test::FakeTaskClock& clock, alpacacore::TelescopeDriver& driver, int axis,
                        double rate) {
    auto call = alpacacore::test::async_on_clock(clock, [&] { driver.move_axis(axis, rate); });
    REQUIRE(run_clock_until(
        clock, [&] { return call.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready; },
        std::chrono::milliseconds(10000)));
    call.get();
}

void mid_body_move_axis(alpacacore::test::FakeTaskClock& clock, alpacacore::TelescopeDriver& driver,
                        FakeSkyWatcherMount& mount, MidBodyMoveAxis move) {
    if (move == MidBodyMoveAxis::NoOp) {
        move_axis_on_clock(clock, driver, 0, 0.0);
        return;
    }
    move_axis_on_clock(clock, driver, 0, 1.0);
    REQUIRE(mount.axis_running(1));
    move_axis_on_clock(clock, driver, 0, 0.0);
    REQUIRE(run_clock_until(clock, [&] { return !mount.axis_running(1); }, std::chrono::milliseconds(10000)));
}

void check_home_failure_after_move_axis(MidBodyMoveAxis move) {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 5.0);
    REQUIRE_NOTHROW(driver->find_home());
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(10000)));
    mount.set_axis_running(2, true, /*speed_mode=*/false);
    mid_body_move_axis(clock, *driver, mount, move);
    REQUIRE(read_slewing(*driver) == SlewingRead::True);  // the body runs on

    std::string message;
    SlewingRead last = SlewingRead::True;
    REQUIRE(run_clock_until(
        clock,
        [&] {
            last = read_slewing(*driver, &message);
            return last != SlewingRead::True;
        },
        kPastSlewTimeout));
    REQUIRE(last == SlewingRead::Threw);  // the failure is kept, not a silent false
    CHECK(message.find("FindHome failed") != std::string::npos);
    // #3306: the end of a jog that took RA from the FindHome stops Dec too, so the count-frame slew ends, and says why,
    // instead of timing out with Dec still stalled.
    CHECK(message.find(move == MidBodyMoveAxis::Jog ? "another motion command took the mount" : "Slew timed out") !=
          std::string::npos);
    CHECK_FALSE(mount.axis_running(2));  // the failure stop ran
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(driver->get_at_home());
    // The phase flag is down: once AbortSlew clears the failure, Slewing reads false.
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

}  // namespace

TEST_CASE("SkyWatcher async - a FindHome that fails after a rate-0 MoveAxis keeps its failure (#2552)",
          "[skywatcher][async][homefailure]") {
    check_home_failure_after_move_axis(MidBodyMoveAxis::NoOp);
}

TEST_CASE("SkyWatcher async - a FindHome that fails after a jog keeps its failure (#2552)",
          "[skywatcher][async][homefailure]") {
    check_home_failure_after_move_axis(MidBodyMoveAxis::Jog);
}

// open-astro#2552, the goto sibling: the rate-0 no-op does not supersede a goto either (it takes no claim), so a
// goto that times out after one still stops the stalled axis and keeps its failure.
TEST_CASE("SkyWatcher async - a goto that times out after a rate-0 MoveAxis stops and keeps its failure (#2552)",
          "[skywatcher][async][slewfailure]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);  // equatorial slews need Tracking (open-astro#1274)
    const double lst = driver->get_sidereal_time();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(std::fmod(lst - 5.0 + 24.0, 24.0), 20.0));
    REQUIRE(run_clock_until(clock, [&] { return mount.frames_seen('J') >= 2; }, std::chrono::milliseconds(10000)));
    mount.set_axis_running(2, true, /*speed_mode=*/false);
    move_axis_on_clock(clock, *driver, 1, 0.0);
    std::string message;
    SlewingRead last = SlewingRead::True;
    REQUIRE(run_clock_until(
        clock,
        [&] {
            last = read_slewing(*driver, &message);
            return last != SlewingRead::True;
        },
        kPastSlewTimeout));
    REQUIRE(last == SlewingRead::Threw);
    CHECK(message.find("Slew timed out") != std::string::npos);
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(mount.axis_running(1));
    REQUIRE_NOTHROW(driver->abort_slew());
    driver->set_connected(false);
}

// #4147: the miss is the whole distance on the sky, not the larger of the two axes: 500 arcsec in RA and in Dec is a
// far miss, and 500 arcsec in one axis is a landing.
// Falsified by: skywatcher_telescope_driver.cpp refine_goto_landing() comparing the larger axis with the limit.
TEST_CASE("SkyWatcher async - a slew that ends 500 arcsec off in both axes is a far miss (#4147)",
          "[skywatcher][async][slewfailure][goto-safety]") {
    const bool both = GENERATE(true, false);
    CAPTURE(both);
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.land_short_by(2, 10, 500.0 / 3600.0, 3600000);
    if (both) mount.land_short_by(1, 10, 500.0 / 3600.0, 3600000);
    const double target_ra = std::fmod(driver->get_sidereal_time() - 2.0 + 24.0, 24.0);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(target_ra, 5.0));
    std::string message;
    SlewingRead last = SlewingRead::True;
    REQUIRE(run_clock_until(
        clock,
        [&] {
            last = read_slewing(*driver, &message);
            return last != SlewingRead::True;
        },
        std::chrono::milliseconds(60000)));
    CAPTURE(message);
    CHECK(last == (both ? SlewingRead::Threw : SlewingRead::False));
    CHECK((message.find("did not converge") != std::string::npos) == both);
    driver->set_connected(false);
}

// open-astro#2407 (#2396 AB-7): a goto whose landing stays far off after three re-gotos is a failed slew. It used
// to break out of the refinement and report success. Every landing here stops 1 degree short in Dec and creeps in
// far slower than the refinement looks again.
TEST_CASE("SkyWatcher async - a slew that does not converge after three re-gotos fails and stops",
          "[skywatcher][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.land_short_by(2, 10, 1.0, 3600000);
    const double lst = driver->get_sidereal_time();
    const double target_ra = std::fmod(lst - 2.0 + 24.0, 24.0);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(target_ra, 40.0));
    // Until the slew ends either way: the old code ended it as a landing (Slewing false, no error).
    std::string message;
    SlewingRead last = SlewingRead::True;
    REQUIRE(run_clock_until(
        clock,
        [&] {
            last = read_slewing(*driver, &message);
            return last != SlewingRead::True;
        },
        std::chrono::milliseconds(60000)));
    REQUIRE(last == SlewingRead::Threw);
    CHECK(message.find("did not converge") != std::string::npos);
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_tracking());  // the failure stop leaves the drive off
    REQUIRE_NOTHROW(driver->abort_slew());
    driver->set_connected(false);
}

// open-astro#2407: a stop the board never saw is owed to the next connect. These cases disconnect while the board
// refuses both ramped stops, then connect again with no link-loss stamp:
// only the owed stop (relink_stop_ or driver_stop_unverified_) can stop the axis, since a connect with no stamp
// preserves motion.
namespace {

void reconnect_through_refused_disconnect_stop(alpacacore::TelescopeDriver& driver, FakeSkyWatcherMount& mount) {
    mount.reject_ramped_stops(1, 10);
    mount.reject_ramped_stops(2, 10);
    driver.set_connected(false);
    const bool still_running = mount.axis_running(1) || mount.axis_running(2);
    REQUIRE(still_running);           // the disconnect left an axis running
    mount.reject_ramped_stops(1, 0);  // the board takes stops again
    mount.reject_ramped_stops(2, 0);
    mount.reject_instant_stop(1, 0);
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
}

}  // namespace

// #2824: a Park deadline stop the board ignores does not verify: Slewing raises it, and the next connect owes the stop
// (the disconnect's own stop is refused here, so only the owed stop can end the motion).
TEST_CASE(
    "SkyWatcher async - a park deadline stop the board ignores raises the not-verified text and is owed to the "
    "next connect",
    "[skywatcher][async][parkfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(1, 20.0);
    mount.jump_axis_degrees(2, 20.0);
    REQUIRE_NOTHROW(driver->park());
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(10000)));
    // Dec stalls, running in goto mode without moving, and the board ignores every ":L" on it.
    mount.set_axis_running(2, true, /*speed_mode=*/false);
    mount.ignore_instant_stops(2, 100);
    std::string message;
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; },
        std::chrono::milliseconds(320000)));
    CHECK(message.find(std::string("the park did not end within 300 s; the stop failed (") +
                       alpacacore::util::kStopNotVerifiedText + "), the mount may still be moving") !=
          std::string::npos);
    REQUIRE(mount.axis_running(2));
    mount.ignore_instant_stops(2, 0);  // the board takes ":L" again
    reconnect_through_refused_disconnect_stop(*driver, mount);
    CHECK_FALSE(mount.axis_running(2));  // the stop owed since the deadline went out on the connect
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a GoTo whose disconnect stop failed is stopped by the next connect",
          "[skywatcher][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    // No status poll: its frame would publish RA's GOTO-mode motion as Slewing after the cancel, which the
    // disconnect would also read. Paused, only the sample taken before the cancel says a GoTo was under way.
    sw::set_status_poll_paused_for_testing(*driver, true);
    const double lst = driver->get_sidereal_time();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(std::fmod(lst - 5.0 + 24.0, 24.0), 20.0));
    // The GOTO itself, not RA running: tracking already runs RA, so the stop refusals below could land before the
    // body's pre-dispatch ":K2", fail the slew with no ":J" sent and leave both axes at rest (CI run 48677415910).
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_in_goto(1); }, std::chrono::milliseconds(5000)));
    mount.reject_instant_stop(1, 10);  // the cancelled body's ":L" fails too, as on a faulted link
    reconnect_through_refused_disconnect_stop(*driver, mount);
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a goto failure stop the board refused is owed to the next connect",
          "[skywatcher][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    // No status poll: its frame would publish RA's GOTO-mode motion as Slewing, which the disconnect also reads
    // as a driver motion. Paused, only the refused failure stop says the axis may still run.
    sw::set_status_poll_paused_for_testing(*driver, true);
    mount.reject_start_motion(2, 1);  // the body throws with RA on its way, as in the #2511 case above
    mount.reject_instant_stop(1, 1);  // and the failure stop on RA is refused
    const double lst = driver->get_sidereal_time();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(std::fmod(lst - 5.0 + 24.0, 24.0), 20.0));
    std::string message;
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; },
        std::chrono::milliseconds(10000)));
    REQUIRE(mount.axis_running(1));
    reconnect_through_refused_disconnect_stop(*driver, mount);
    CHECK_FALSE(mount.axis_running(1));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - an AbortSlew the board ignored is owed to the next connect",
          "[skywatcher][async][abort][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    mount.ignore_instant_stops(2, 10);
    driver->abort_slew();
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver) == SlewingRead::Threw; }, std::chrono::milliseconds(4000)));
    REQUIRE(mount.axis_running(2));
    reconnect_through_refused_disconnect_stop(*driver, mount);
    CHECK_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}

// #3072 review: a driver stop the board ignored is no link loss. The next connect still stops the axis, and says why:
// an unconfirmed stop, not a GoTo or MoveAxis that lost its link.
TEST_CASE(
    "SkyWatcher async - an ignored AbortSlew is owed to the next connect as an unconfirmed stop and not a link loss",
    "[skywatcher][async][abort][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    mount.ignore_instant_stops(2, 10);
    driver->abort_slew();
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver) == SlewingRead::Threw; }, std::chrono::milliseconds(4000)));
    REQUIRE(mount.axis_running(2));
    std::mutex mutex;
    std::vector<std::string> restored;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (!message.starts_with("Link restored after ")) return;
                                           const std::lock_guard<std::mutex> lock(mutex);
                                           restored.emplace_back(message);
                                       });
    reconnect_through_refused_disconnect_stop(*driver, mount);
    CHECK_FALSE(mount.axis_running(2));
    {
        const std::lock_guard<std::mutex> lock(mutex);
        REQUIRE(restored.size() == 1);
        INFO(restored.front());
        CHECK(restored.front().find("lost its link") == std::string::npos);
        CHECK(restored.front().find("a driver stop that was not confirmed") != std::string::npos);
    }
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a MoveAxis cap stop the board refused is owed to the next connect",
          "[skywatcher][async][moveaxis][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    mount.reject_instant_stop(2, 10);  // the cap's ":L" is refused
    // The status poll and the cap's body (#2651) are the two threads parked on the clock while the jog runs.
    for (int i = 0; i < 59; ++i) {
        REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));
        clock.advance(std::chrono::seconds(1));
        REQUIRE(clock.wait_for_woken_settled(kRendezvous));
    }
    // The cap's body wakes at 60 s and sends its 3 stops, one 250 ms verify round each (#2651).
    for (int i = 0; i < 24; ++i) {
        REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));  // the body's end leaves the poll alone
        clock.advance(std::chrono::milliseconds(250));
        REQUIRE(clock.wait_for_woken_settled(kRendezvous));
    }
    std::string message;
    REQUIRE(read_slewing(*driver, &message) != SlewingRead::True);
    CHECK(message.find("the stop failed") != std::string::npos);
    REQUIRE(mount.axis_running(2));
    reconnect_through_refused_disconnect_stop(*driver, mount);
    CHECK_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}

// #2651: the cap's stop is verified. A board that acknowledges the stop and runs on is stopped 3 times, one 250 ms
// verify round after another, then Slewing raises the kept error and the cap sends nothing more for this move.
TEST_CASE("SkyWatcher async - a MoveAxis cap stop the board ignores is sent 3 times and Slewing raises it",
          "[skywatcher][async][moveaxis][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    const auto step = [&](int count, std::chrono::milliseconds each, std::size_t waiters) {
        for (int i = 0; i < count; ++i) {
            REQUIRE(clock.wait_for_waiters(waiters, kRendezvous));
            clock.advance(each);
            REQUIRE(clock.wait_for_woken_settled(kRendezvous));
        }
    };
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    mount.ignore_instant_stops(2, 10);  // the board acknowledges every ":L" and runs on
    const int stops_before = mount.frames_seen('L');
    step(59, std::chrono::seconds(1), kPollerWaiter + 1);
    step(32, std::chrono::milliseconds(250), kPollerWaiter);  // the cap at 60 s, then its three verify rounds
    CHECK(mount.frames_seen('L') == stops_before + 3);
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("ran 60 s, the longest allowed; the stop failed: ") != std::string::npos);
    CHECK(message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    step(40, std::chrono::milliseconds(250), kPollerWaiter);
    CHECK(mount.frames_seen('L') == stops_before + 3);  // no retry from the cap
    reconnect_through_refused_disconnect_stop(*driver, mount);
    driver->set_connected(false);
}

// #2651: a cap the slot cannot start fails closed: the axis just started is stopped and the MoveAxis throws.
TEST_CASE("SkyWatcher async - a MoveAxis whose cap cannot start stops the axis and throws",
          "[skywatcher][async][moveaxis][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    sw::seams_for_testing(*driver).move_axis_cap_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    try {
        driver->move_axis(1, 1.0);
        FAIL("Expected the MoveAxis to fail");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("MoveAxis on axis 1: the cap could not start (") == 0);
        CHECK(std::string(ex.what()).find("; the axis was stopped") != std::string::npos);
    }
    CHECK_FALSE(mount.axis_running(2));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

// #3304: the cap starts with no driver lock held, so a stop can take the axis between the move and a refused start.
// The refused start's own stop then sends nothing: the newer command owns the axis (stop_refused_cap()'s owner check).
// The newer stop runs on its own thread: the spawn hook runs under the cap slot's mutex, which that stop's cancel
// needs, so it holds the state lock and waits there until the refusal throws; the refused start's stop then finds
// the axis taken.
// Falsified by: skywatcher_telescope_driver.cpp stop_refused_cap() dropping "jog_serial_[axis] != owner" (MoveAxis) or
// "!manual_axis_slewing_[axis] ||" together with it (AbortSlew): the refused start sends its own stop.
TEST_CASE("SkyWatcher async - a refused cap start sends no stop once a newer stop owns the axis",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const bool abort = GENERATE(false, true);  // the newer stop: MoveAxis(axis, 0), or an AbortSlew, which ends the jog
    CAPTURE(abort);
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    int stops_at_refusal = -1;
    bool newer_holds_lock = false;
    std::future<void> newer;
    std::vector<std::future<void>> probes;  // a blocked probe's future must not join inside the hook
    sw::seams_for_testing(*driver).move_axis_cap_spawn.set([&](const std::function<void()>&) -> std::thread {
        stops_at_refusal = mount.frames_seen('L');
        mount.hold_running(2, !abort);  // the stopped jog reads as running, so it has not ended at the refusal
        newer = std::async(std::launch::async, [&] { abort ? driver->abort_slew() : driver->move_axis(1, 0.0); });
        // The newer stop holds the state lock once a state read can no longer get it.
        for (int i = 0; i < 100 && !newer_holds_lock; ++i) {
            // The 200 ms run from the probe's own start: a thread that starts late is no evidence of a held lock.
            auto started = std::make_shared<std::promise<void>>();
            probes.push_back(std::async(std::launch::async, [&driver, started] {
                started->set_value();
                static_cast<void>(driver->get_at_park());
            }));
            started->get_future().wait();
            newer_holds_lock = probes.back().wait_for(std::chrono::milliseconds(200)) == std::future_status::timeout;
        }
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    // On the clock: the stop's wire exchanges and its check body wait on the task clock.
    std::string message;
    auto call = alpacacore::test::async_on_clock(
        clock, [&] { return alpacacore::test::error_code_of([&] { driver->move_axis(1, 1.0); }, &message); });
    REQUIRE(run_clock_until(
        clock, [&] { return call.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready; },
        std::chrono::milliseconds(10000)));
    CHECK(call.get() == alpacacore::AlpacaError::DriverException);
    REQUIRE(newer_holds_lock);
    REQUIRE(newer.valid());
    newer.get();
    mount.hold_running(2, false);
    CHECK(message.rfind("MoveAxis on axis 1: the cap could not start (", 0) == 0);
    CHECK(message.find("stopped") == std::string::npos);  // the refused start sent no stop of its own
    CHECK(mount.frames_seen('L') == stops_at_refusal + (abort ? 2 : 0));  // AbortSlew stops both axes
    REQUIRE(run_clock_until(clock, [&] { return !mount.axis_running(2); }, std::chrono::milliseconds(10000)));
    driver->set_connected(false);
}

// #2651 (review): two MoveAxis calls on one axis start their cap bodies after the locks are released, so the older
// call's start can land after the newer one's. The older body owns a superseded move and sends no stop: the newer
// jog must still be stopped at its own 60 s.
TEST_CASE("SkyWatcher async - an older MoveAxis whose cap starts last leaves the newer jog capped",
          "[skywatcher][async][moveaxis][goto-safety]") {
    alpacacore::test::Latch older_held;  // declared first: it outlives the driver the hook below is set on
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    std::atomic<int> calls{0};
    sw::seams_for_testing(*driver).move_axis_cap_before_start.set([&] {
        if (calls.fetch_add(1) == 0) older_held.block();  // only the first (older) call waits here
    });
    std::thread older([&] { driver->move_axis(1, 1.0); });
    REQUIRE(older_held.wait_entered());
    REQUIRE_NOTHROW(driver->move_axis(1, 1.0));  // the newer call starts its cap body first
    older_held.release();
    older.join();
    sw::seams_for_testing(*driver).move_axis_cap_before_start.set({});
    REQUIRE(mount.axis_running(2));
    const int stops_before = mount.frames_seen('L');
    for (int i = 0; i < 59; ++i) {
        REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));
        clock.advance(std::chrono::seconds(1));
        REQUIRE(clock.wait_for_woken_settled(kRendezvous));
    }
    for (int i = 0; i < 24; ++i) {  // the cap at 60 s and its verify rounds
        REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));
        clock.advance(std::chrono::milliseconds(250));
        REQUIRE(clock.wait_for_woken_settled(kRendezvous));
    }
    CHECK(mount.frames_seen('L') > stops_before);
    CHECK_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a relink stop that fails stays owed to the next connect",
          "[skywatcher][async][moveaxis][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    // Refuse the moving Dec axis on disconnect and its first stop attempt on reconnect.
    mount.reject_ramped_stops(2, 10);
    driver->set_connected(false);
    mount.reject_ramped_stops(2, 10);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(mount.axis_running(2));
    // Still owed: a disconnect that fails again, then a connect the board obeys, stops it.
    mount.reject_ramped_stops(2, 0);
    reconnect_through_refused_disconnect_stop(*driver, mount);
    CHECK_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}

// A connect stop the board acks but does not obey: Slewing reads true while AbortSlew's stop check sends ":L", and
// raises when that does not stop the axis either.
TEST_CASE("SkyWatcher async - a relink stop the board acks and ignores is not reported as stopped",
          "[skywatcher][async][moveaxis][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    mount.ignore_ramped_stops(2, 10);
    mount.ignore_instant_stops(2, 10);
    mount.reject_ramped_stops(1, 10);  // the disconnect's stop fails, so the jog is owed one
    driver->set_connected(false);
    mount.reject_ramped_stops(1, 0);
    // The connect waits up to 2 s on the clock for the axis to come to rest.
    auto connect = std::async(std::launch::async, [&] { driver->set_connected(true); });
    while (connect.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready) {
        if (clock.wait_for_waiters(1, std::chrono::milliseconds(20))) clock.advance(kClockStep);
    }
    REQUIRE_NOTHROW(connect.get());
    REQUIRE(driver->get_connected());
    REQUIRE(mount.axis_running(2));
    REQUIRE(read_slewing(*driver) == SlewingRead::True);
    SECTION("no stop is obeyed: Slewing raises") {
        CHECK(run_clock_until(
            clock, [&] { return read_slewing(*driver) == SlewingRead::Threw; }, std::chrono::milliseconds(4000)));
        CHECK(mount.axis_running(2));
    }
    SECTION("the check's stop is obeyed: Slewing ends false") {
        mount.ignore_instant_stops(2, 0);
        CHECK(run_clock_until(
            clock, [&] { return read_slewing(*driver) == SlewingRead::False; }, std::chrono::milliseconds(4000)));
        CHECK_FALSE(mount.axis_running(2));
    }
    SECTION("a session that ends during the check leaves the stop to the next connect") {
        mount.ignore_ramped_stops(2, 0);
        reconnect_through_refused_disconnect_stop(*driver, mount);
        CHECK_FALSE(mount.axis_running(2));
    }
    mount.ignore_ramped_stops(2, 0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a disconnect whose stops are acked clears an owed stop",
          "[skywatcher][async][abort][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    mount.ignore_instant_stops(2, 10);
    driver->abort_slew();
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver) == SlewingRead::Threw; }, std::chrono::milliseconds(4000)));
    driver->set_connected(false);  // both ":K" acked: the jog is stopped, nothing stays owed
    REQUIRE_FALSE(mount.axis_running(2));
    mount.set_axis_running(2, true, /*speed_mode=*/true);  // a handset jog started while disconnected
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(mount.axis_running(2));  // not this driver's motion: left alone
    driver->set_connected(false);
}

// open-astro#2407: the far-miss bound measures RA on the sky. Near the pole an RA-axis error is a small distance
// on the sky: 0.5 degree of RA axis at Dec +88 is about 63 arcsec, a landing, not a 1800 arcsec miss.
TEST_CASE("SkyWatcher async - an RA-axis residual near the pole is measured on the sky",
          "[skywatcher][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.land_short_by(1, 10, 0.5, 3600000);  // every RA landing 0.5 degree of axis short, creeping in for an hour
    const double lst = driver->get_sidereal_time();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(std::fmod(lst - 2.0 + 24.0, 24.0), 88.0));
    std::string message;
    SlewingRead last = SlewingRead::True;
    REQUIRE(run_clock_until(
        clock,
        [&] {
            last = read_slewing(*driver, &message);
            return last != SlewingRead::True;
        },
        std::chrono::milliseconds(60000)));
    CHECK(last == SlewingRead::False);  // landed: no "did not converge"
    INFO(message);
    driver->abort_slew();
    driver->set_connected(false);
}

// open-astro#2407: a slew body cancelled by a newer command stops the axes itself; when the board refuses that
// ":L", the stop is owed to the next connect. AbortSlew is the newer command here, and its own ":L" on RA is
// refused too, so it throws. The body's failed stop and the disconnect's sample of the motion flags both mark the
// stop owed; the case pins that the next connect pays it.
TEST_CASE("SkyWatcher async - a cancelled slew body whose stop the board refused is owed to the next connect",
          "[skywatcher][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto done = std::make_shared<std::promise<void>>();
    auto ended = done->get_future();
    auto driver = connected_driver(mount, clock);
    sw::seams_for_testing(*driver).slew_spawn.set([done](std::function<void()> run) {
        return std::thread([run = std::move(run), done]() mutable {
            run();
            done->set_value();
        });
    });
    driver->set_tracking(true);
    sw::set_status_poll_paused_for_testing(*driver, true);  // no polled Slewing frame to mark the motion instead
    const double lst = driver->get_sidereal_time();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(std::fmod(lst - 5.0 + 24.0, 24.0), 20.0));
    // Tracking already runs RA before the first slew command. Wait for the board's actual GOTO.
    REQUIRE(run_clock_until(
        clock, [&] { return mount.axis_in_goto(1) && mount.axis_running(1); }, std::chrono::milliseconds(5000)));
    mount.reject_instant_stop(1, 2);  // AbortSlew's ":L" and the cancelled body's ":L" on RA
    CHECK_THROWS_AS(driver->abort_slew(), alpacacore::AlpacaException);
    // Cancellation wakes its slot. Once the body returns, only the paused poll is left on the fake clock.
    REQUIRE(ended.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    REQUIRE(mount.axis_running(1));
    reconnect_through_refused_disconnect_stop(*driver, mount);
    CHECK_FALSE(mount.axis_running(1));
    driver->set_connected(false);
}

// #2889 (#2942): a disconnect cancels a Park body while the link is still up, and the body stops both axes itself
// (stop_axes_if_cancelled_locked()). Here the board refuses that ":L" on RA, so Dec receives its own stop while the RA
// stop is still owed; the disconnect's own ":K" on RA is refused too, and the next connect stops RA.
TEST_CASE(
    "SkyWatcher async - a Park body a disconnect cancels whose stop the board refused is owed to the next connect",
    "[skywatcher][async][parkfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    sw::set_status_poll_paused_for_testing(*driver, true);  // no polled Slewing frame to mark the motion instead
    mount.jump_axis_degrees(1, 30.0);
    mount.jump_axis_degrees(2, 20.0);
    REQUIRE_NOTHROW(driver->park());
    REQUIRE(run_clock_until(
        clock, [&] { return mount.axis_running(1) && mount.axis_running(2); }, std::chrono::milliseconds(10000)));
    mount.reject_instant_stop(1, 1);
    const int instant_stops = mount.frames_seen('L');
    reconnect_through_refused_disconnect_stop(*driver, mount);
    CHECK(mount.frames_seen('L') == instant_stops + 2);  // RA refused; Dec still received its stop
    CHECK_FALSE(mount.axis_running(1));
    driver->set_connected(false);
}

// open-astro#2407, #2966: a failed status read is not a stopped axis. Here AbortSlew's ":L" stops Dec, but every
// status read of the stop check fails, so nothing confirms the stop: after util::kStopResendRounds stops Slewing
// raises util::kStopNotVerifiedText, and the next connect owes the stop.
TEST_CASE("SkyWatcher async - an AbortSlew whose status reads fail is not confirmed and stays owed",
          "[skywatcher][async][abort][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    // Paused, the poll reads nothing, so the check's own reads are the only ones. Only RA's status replies fail, and
    // the position reads between succeed, so the link latch (three failed exchanges in a row) is not reached. They fail
    // until the check has ended: on a busy host a reply can come after the wrapper's timeout, and the read that is then
    // sent again must fail too.
    sw::set_status_poll_paused_for_testing(*driver, true);
    alpacacore::test::CaseLog log("SkyWatcher");
    const alpacacore::test::MotionWorker check;
    sw::seams_for_testing(*driver).abort_verify_spawn.set(check.spawn());
    driver->abort_slew();
    mount.fail_status_replies(1, 1000000);  // the clock stands still, so the check has not read a status yet
    REQUIRE_FALSE(mount.axis_running(2));
    // The check by its thread: the cancelled cap of the MoveAxis can still be on the clock too.
    REQUIRE(check.parked(clock));
    std::string message;
    REQUIRE(alpacacore::test::advance_verify_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; }, std::chrono::seconds(5)));
    CHECK(message == alpacacore::util::kStopNotVerifiedText);
    // The driver's own stops, AbortSlew's first one and the resends: the mount also counts a stop that the wrapper
    // sent twice after a late reply.
    CHECK(1 + log.count("sending the stop again") == alpacacore::util::kStopResendRounds);
    mount.fail_status_replies(1, 0);
    sw::set_status_poll_paused_for_testing(*driver, false);
    // Owed: Dec found running at the next connect is stopped, which a connect with no link-loss stamp otherwise
    // leaves alone.
    mount.set_axis_running(2, true);
    reconnect_through_refused_disconnect_stop(*driver, mount);
    CHECK_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}

// open-astro#2407: Unpark during a Park cancels the park body and stops the axes itself. When its ":L" fails, the
// stop is owed to the next connect. The clock stands still after the Unpark, so its stop check sends nothing before the
// disconnect, and the paused poll publishes no Slewing frame that the disconnect would also read.
TEST_CASE("SkyWatcher async - an Unpark stop the board refused is owed to the next connect",
          "[skywatcher][async][park][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(1, 45.0);
    mount.jump_axis_degrees(2, 20.0);
    sw::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE_NOTHROW(driver->park());
    REQUIRE(run_clock_until(
        clock, [&] { return mount.axis_running(1) && mount.axis_running(2); }, std::chrono::milliseconds(5000)));
    mount.reject_instant_stop(1, 10);
    driver->unpark();
    REQUIRE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    reconnect_through_refused_disconnect_stop(*driver, mount);
    CHECK_FALSE(mount.axis_running(1));
    driver->set_connected(false);
}

// open-astro#2407: every re-goto checks the altitude floor, as the first leg does. The first leg lands 1 degree
// short in Dec; a latitude write while it lands puts the target below the floor, so the re-goto is refused.
TEST_CASE("SkyWatcher async - a re-goto whose target is below the altitude floor is refused",
          "[skywatcher][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    alpacacore::util::MotionLimits limits;
    limits.min_altitude_deg = 0.0;
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 51.477833, -0.0015, 42.0, {}, limits, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_tracking(true);
    mount.land_short_by(2, 10, 1.0, 3600000);
    const double lst = driver->get_sidereal_time();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(std::fmod(lst - 2.0 + 24.0, 24.0), 40.0));
    driver->set_site_latitude(-60.0);  // Dec +40 two hours west is now below the horizon
    std::string message;
    SlewingRead last = SlewingRead::True;
    REQUIRE(run_clock_until(
        clock,
        [&] {
            last = read_slewing(*driver, &message);
            return last != SlewingRead::True;
        },
        std::chrono::milliseconds(60000)));
    REQUIRE(last == SlewingRead::Threw);
    CHECK(message.find("Slew re-goto") != std::string::npos);
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    REQUIRE_NOTHROW(driver->abort_slew());
    driver->set_connected(false);
}

namespace {

// open-astro#2604: which Park or FindHome a case starts. The count-frame FindHome is a goto to the power-on index;
// a board with home indexers (the Wave) runs AutoHome instead.
enum class HomingLeg : std::uint8_t { Park, CountFrameHome, AutoHome };

const char* leg_name(HomingLeg leg) {
    switch (leg) {
        case HomingLeg::Park:
            return "Park";
        case HomingLeg::CountFrameHome:
            return "FindHome (count frame)";
        case HomingLeg::AutoHome:
            return "FindHome (AutoHome)";
    }
    return "?";
}

}  // namespace

// open-astro#2604 (the #2586 decision): AbortSlew cancels a Park or FindHome body and does not join it. Once AbortSlew
// has returned, it owns the end of that operation: Slewing reads false, SiteLongitude is accepted, and the cancelled
// body sends nothing more to the board while it winds down. The wake seam holds the cancelled body as its sleep
// returns, before it takes a driver lock, so the reads and the write land inside that window every run.
TEST_CASE("SkyWatcher async - AbortSlew ends a Park or FindHome before its cancelled body winds down (#2604)",
          "[skywatcher][async][abort][goto-safety]") {
    const HomingLeg leg = GENERATE(HomingLeg::Park, HomingLeg::CountFrameHome, HomingLeg::AutoHome);
    INFO(leg_name(leg));
    alpacacore::test::Latch held;  // declared first: it outlives the driver the hook below is set on
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(leg == HomingLeg::CountFrameHome ? alpacacore::test::FakeMountProfile::eqm35_pro()
                                                               : alpacacore::test::FakeMountProfile::wave_100i(),
                              clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(1, 45.0);                       // away from home and park, so the operation moves RA
    sw::set_status_poll_paused_for_testing(*driver, true);  // no polled Slewing frame answers for the flags
    const auto body_ended = std::make_shared<std::atomic<bool>>(false);  // the body thread never outlives it
    sw::seams_for_testing(*driver).slew_spawn.set([body_ended](std::function<void()> body) {
        return std::thread([body_ended, body = std::move(body)] {
            body();
            body_ended->store(true);
        });
    });
    if (leg == HomingLeg::Park) {
        REQUIRE_NOTHROW(driver->park());
    } else {
        REQUIRE_NOTHROW(driver->find_home());
    }
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_running(1); }, std::chrono::milliseconds(10000)));
    sw::seams_for_testing(*driver).stopped_body_wake.set([&held] { held.block(); });

    REQUIRE_NOTHROW(driver->abort_slew());
    REQUIRE(held.wait_entered());  // the cancelled body woke and is held before it takes a driver lock
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK_NOTHROW(driver->set_site_longitude(10.0));
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(body_ended->load());  // all of the above ran while the body was still winding down

    const std::size_t motion_before = mount.motion_log().size();
    held.release();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!body_ended->load() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    REQUIRE(body_ended->load());
    CHECK(mount.motion_log().size() == motion_before);  // the body's tail sent no stop and no motion
    CHECK(read_slewing(*driver) == SlewingRead::False);
    sw::seams_for_testing(*driver).stopped_body_wake.set({});
    driver->set_connected(false);
}

// open-astro#2635: the goto form of the case above. AbortSlew stops both axes and ends the goto before the cancelled
// body unwinds; the body's failure path used to send both ":L" stops again after AbortSlew had returned. The two
// Target forms call the Coordinates ones, so the case runs SlewToCoordinatesAsync and SlewToTargetAsync.
TEST_CASE("SkyWatcher async - a goto cancelled by AbortSlew sends no stop as its body unwinds (#2635)",
          "[skywatcher][async][abort][goto-safety]") {
    const bool to_target = GENERATE(false, true);
    INFO((to_target ? "SlewToTargetAsync" : "SlewToCoordinatesAsync"));
    alpacacore::test::Latch held;  // declared first: it outlives the driver the hook below is set on
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    sw::set_status_poll_paused_for_testing(*driver, true);  // no polled Slewing frame answers for the flags
    const auto body_ended = std::make_shared<std::atomic<bool>>(false);  // the body thread never outlives it
    sw::seams_for_testing(*driver).slew_spawn.set([body_ended](std::function<void()> body) {
        return std::thread([body_ended, body = std::move(body)] {
            body();
            body_ended->store(true);
        });
    });
    const double ra = std::fmod(driver->get_sidereal_time() - 2.0 + 24.0, 24.0);
    if (to_target) {
        driver->set_target_right_ascension(ra);
        driver->set_target_declination(40.0);
        REQUIRE_NOTHROW(driver->slew_to_target_async());
    } else {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(ra, 40.0));
    }
    // The GOTO itself: tracking already runs RA before the body dispatches.
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_in_goto(1); }, std::chrono::milliseconds(10000)));
    // The goto body polls the board between sleeps: AbortSlew must find it in a sleep, so the wake seam holds it.
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));
    sw::seams_for_testing(*driver).stopped_body_wake.set([&held] { held.block(); });

    const std::size_t motion_before_abort = mount.motion_log().size();
    REQUIRE_NOTHROW(driver->abort_slew());
    REQUIRE(held.wait_entered());  // the cancelled body woke and is held before it takes a driver lock
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK_FALSE(mount.axis_in_goto(1));  // RA tracks: AbortSlew keeps Tracking on (#3749)
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(body_ended->load());
    CHECK(mount.motion_log().size() > motion_before_abort);  // AbortSlew's own stops

    const std::size_t motion_before = mount.motion_log().size();
    held.release();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!body_ended->load() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    REQUIRE(body_ended->load());
    CHECK(mount.motion_log().size() == motion_before);  // the body's tail sent no stop and no motion
    CHECK(read_slewing(*driver) == SlewingRead::False);
    sw::seams_for_testing(*driver).stopped_body_wake.set({});
    driver->set_connected(false);
}

// open-astro#2604: a body cancelled in its landing settle wait reads nothing more from the board. The Park lands, its
// body reads RA's position (`:j`) and sleeps the settle interval; AbortSlew cancels it there, and the wake seam holds
// it until the reads AbortSlew makes itself are done. Released, the body ends with no status (`:f`) or position
// (`:j`) read.
TEST_CASE("SkyWatcher async - a body cancelled in its landing settle wait reads nothing more (#2604)",
          "[skywatcher][async][abort][goto-safety]") {
    alpacacore::test::Latch held;  // declared first: it outlives the driver the hook below is set on
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(1, 45.0);
    sw::set_status_poll_paused_for_testing(*driver, true);               // only the body reads the board
    const auto body_ended = std::make_shared<std::atomic<bool>>(false);  // the body thread never outlives it
    sw::seams_for_testing(*driver).slew_spawn.set([body_ended](std::function<void()> body) {
        return std::thread([body_ended, body = std::move(body)] {
            body();
            body_ended->store(true);
        });
    });
    REQUIRE_NOTHROW(driver->park());
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_running(1); }, std::chrono::milliseconds(10000)));
    REQUIRE(run_clock_until(
        clock, [&] { return !mount.axis_running(1) && !mount.axis_running(2); }, std::chrono::milliseconds(60000)));
    // The wait loop reads only `:f`; the settle wait starts with a `:j` and then sleeps.
    const int positions_at_stop = mount.frames_seen('j');
    REQUIRE(run_clock_until(
        clock, [&] { return mount.frames_seen('j') > positions_at_stop; }, std::chrono::milliseconds(5000)));
    REQUIRE(read_slewing(*driver) == SlewingRead::True);  // still parking: the body is in the settle sleep
    sw::seams_for_testing(*driver).stopped_body_wake.set([&held] { held.block(); });

    REQUIRE_NOTHROW(driver->abort_slew());
    REQUIRE(held.wait_entered());
    const int status_reads = mount.frames_seen('f');
    const int position_reads = mount.frames_seen('j');
    held.release();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!body_ended->load() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    REQUIRE(body_ended->load());
    CHECK(mount.frames_seen('f') == status_reads);
    CHECK(mount.frames_seen('j') == position_reads);
    CHECK_FALSE(driver->get_at_park());
    sw::seams_for_testing(*driver).stopped_body_wake.set({});
    driver->set_connected(false);
}

// open-astro#2604: AbortSlew ends a Park only after its own stops were answered. When its RA ":L" is refused,
// AbortSlew throws and leaves the Park to its cancelled body, which still stops both axes as it winds down.
TEST_CASE("SkyWatcher async - a Park whose AbortSlew stop failed is still stopped by its body (#2604)",
          "[skywatcher][async][abort][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(1, 45.0);
    sw::set_status_poll_paused_for_testing(*driver, true);
    const auto body_ended = std::make_shared<std::atomic<bool>>(false);  // the body thread never outlives it
    sw::seams_for_testing(*driver).slew_spawn.set([body_ended](std::function<void()> body) {
        return std::thread([body_ended, body = std::move(body)] {
            body();
            body_ended->store(true);
        });
    });
    REQUIRE_NOTHROW(driver->park());
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_running(1); }, std::chrono::milliseconds(10000)));
    const int ra_stops = mount.stop_count(1);
    const int dec_stops = mount.stop_count(2);
    mount.reject_instant_stop(1, 1);  // AbortSlew's RA ":L" only
    CHECK_THROWS_AS(driver->abort_slew(), alpacacore::AlpacaException);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!body_ended->load() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    REQUIRE(body_ended->load());
    CHECK(mount.stop_count(1) > ra_stops);   // the body's RA stop
    CHECK(mount.stop_count(2) >= dec_stops + 2);  // AbortSlew and the cancelled body both sent Dec its stop
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    // The stop check holds Slewing until it has seen both axes at rest (#3921).
    CHECK(run_clock_until(
        clock, [&] { return read_slewing(*driver) == SlewingRead::False; }, std::chrono::milliseconds(3000)));
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

// open-astro#2604: the other side of the case above. A Park that runs, with no AbortSlew, still refuses SiteLongitude
// (open-astro#2407: it sets the sidereal time the park slew aims by), and AbortSlew lets it through again.
TEST_CASE("SkyWatcher async - SiteLongitude is refused while a Park runs", "[skywatcher][async][park][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(1, 45.0);
    sw::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE_NOTHROW(driver->park());
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_running(1); }, std::chrono::milliseconds(10000)));
    alpacacore::test::require_alpaca_error([&] { driver->set_site_longitude(10.0); },
                                           alpacacore::AlpacaError::InvalidOperation);
    CHECK(driver->get_site_longitude() == Catch::Approx(-104.9903));
    CHECK(read_slewing(*driver) == SlewingRead::True);
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK_NOTHROW(driver->set_site_longitude(10.0));
    driver->set_connected(false);
}

// open-astro#2407: the AbortSlew stop check is what proves an acked ":L" stopped the axes. When that check cannot
// start (the OS refuses its thread), nothing confirms the stop, so the next Slewing read must raise it instead of
// reading as a stopped mount. Dec's ":L" is acked and ignored here, so the axis runs on.
TEST_CASE("SkyWatcher async - an AbortSlew whose stop check does not start raises through Slewing",
          "[skywatcher][async][abort][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    mount.ignore_instant_stops(2, 10);
    sw::seams_for_testing(*driver).abort_verify_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    REQUIRE_NOTHROW(driver->abort_slew());
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("AbortSlew: the stop could not be confirmed") != std::string::npos);
    CHECK(mount.axis_running(2));  // the fake still runs: only the check would have resent the stop
    driver->set_connected(false);
}

// #2966: the AbortSlew stop check runs on util::run_verified_stop(). A status that reads "not running" is not a
// stopped axis while its position still moves: the check sends ":L" again. The first ":L" of the jogged axis is acked
// and ignored, and ":f" reads that axis at rest all the time. Both axes: the check reads each position on its own.
// Falsified by: skywatcher_telescope_driver.cpp run_abort_verify() reading RA as 0 for a held RA axis (Mull, #4190).
TEST_CASE("SkyWatcher AbortSlew - a stop whose status reads stopped while the axis still moves is sent again (#2966)",
          "[skywatcher][async][abort][goto-safety]") {
    const int axis = GENERATE(0, 1);
    const int channel = axis + 1;
    CAPTURE(axis);
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->move_axis(axis, 1.0);
    REQUIRE(mount.axis_running(channel));
    const int stops_before = mount.stop_count(channel);
    mount.ignore_instant_stops(channel, 1);
    mount.hide_running(channel, true);
    driver->abort_slew();
    REQUIRE(run_clock_until(clock, [&] { return !mount.axis_running(channel); }, std::chrono::milliseconds(3000)));
    CHECK(mount.stop_count(channel) - stops_before == 2);
    // Slewing reads false at once (":f" hides the motion, so AbortSlew set no braking watch): it does not show the
    // check's end. Step until only the status poll waits, so the check verified and ended; one jump past its budget
    // would give it a single read in the round and a correct third stop (#2988).
    REQUIRE(
        run_clock_until(clock, [&] { return clock.waiter_count() == kPollerWaiter; }, std::chrono::milliseconds(3000)));
    clock.advance(std::chrono::seconds(4));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(mount.stop_count(channel) - stops_before == 2);
    driver->set_connected(false);
}

// #2966: a stop that never verifies (":f" reads Dec at rest, the position runs on through every ":L") leaves
// util::kStopNotVerifiedText for Slewing after util::kStopResendRounds stops, and the next connect owes the stop.
TEST_CASE("SkyWatcher AbortSlew - a stop that never verifies leaves the not-verified text for Slewing (#2966)",
          "[skywatcher][async][abort][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    const int stops_before = mount.stop_count(2);
    mount.ignore_instant_stops(2, 10);
    mount.hide_running(2, true);
    driver->abort_slew();
    std::string message;
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; }, std::chrono::milliseconds(5000)));
    CHECK(message == alpacacore::util::kStopNotVerifiedText);
    CHECK(mount.stop_count(2) - stops_before == alpacacore::util::kStopResendRounds);
    REQUIRE(mount.axis_running(2));
    mount.hide_running(2, false);
    mount.ignore_instant_stops(2, 0);
    reconnect_through_refused_disconnect_stop(*driver, mount);
    CHECK_FALSE(mount.axis_running(2));  // the stop owed since the check failed went out on the connect
    driver->set_connected(false);
}

// #2966 (the review of OnStep's #2944): a GoTo that starts in the gap between AbortSlew and its stop check's start
// owns the axes. The check, started late, sends no stop into the GoTo and leaves no error.
TEST_CASE("SkyWatcher AbortSlew - a stop check that starts after a newer GoTo sends nothing (#2966)",
          "[skywatcher][async][abort][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    auto gate = std::make_shared<std::promise<void>>();
    std::shared_future<void> opened = gate->get_future().share();
    sw::seams_for_testing(*driver).abort_verify_spawn.set([opened](std::function<void()> body) {
        return std::thread([opened, body = std::move(body)] {
            opened.wait();
            body();
        });
    });
    mount.ignore_instant_stops(2, 1);  // AbortSlew's ":L": acked, Dec runs on, so an owning check would resend
    driver->abort_slew();
    const double lst = driver->get_sidereal_time();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(std::fmod(lst - 2.0 + 24.0, 24.0), 40.0));
    const int instant_stops_before = mount.frames_seen('L');  // the GoTo's own stops are ":K"
    gate->set_value();
    std::string message;
    REQUIRE(run_clock_until(
        clock, [&] { return read_slewing(*driver, &message) != SlewingRead::True; }, std::chrono::milliseconds(60000)));
    CHECK(read_slewing(*driver, &message) == SlewingRead::False);
    CHECK(mount.frames_seen('L') == instant_stops_before);
    CHECK(std::abs(driver->get_declination() - 40.0) < 0.05);
    driver->set_connected(false);
}

// open-astro#2407 (the issue's Decisions, 2026-11-24): a Sync more than util::kMaxSyncOffsetDegrees from where
// the mount points is refused (InvalidValue), and writes nothing. A Sky-Watcher board has no sky reference at power-up,
// so the first Sync after each Connect is exempt: it sets the reference.
namespace {

bool sync_refused_invalid_value(alpacacore::TelescopeDriver& driver, double ra, double dec) {
    try {
        driver.sync_to_coordinates(ra, dec);
    } catch (const alpacacore::AlpacaException& ex) {
        return ex.error_code() == alpacacore::AlpacaError::InvalidValue;
    }
    return false;
}

}  // namespace

TEST_CASE("SkyWatcher sync - a Sync more than 5 degrees off after the first is refused and writes nothing",
          "[skywatcher][sync][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    // The first Sync of the session is far from the power-up frame, and is taken.
    const double first_ra = std::fmod(driver->get_right_ascension() + 3.0, 24.0);
    REQUIRE_NOTHROW(driver->sync_to_coordinates(first_ra, 20.0));
    const double ra = driver->get_right_ascension();
    const double dec = driver->get_declination();
    const int writes_before = mount.frames_seen('E');
    const double axis1_before = mount.axis_degrees(1);
    const double axis2_before = mount.axis_degrees(2);
    CHECK(sync_refused_invalid_value(*driver, ra, dec + 10.0));
    CHECK(mount.frames_seen('E') == writes_before);  // no position write
    CHECK(mount.axis_degrees(1) == axis1_before);
    CHECK(mount.axis_degrees(2) == axis2_before);
    CHECK(std::abs(driver->get_declination() - dec) < 0.01);
    // A Sync within the bound is still taken.
    REQUIRE_NOTHROW(driver->sync_to_coordinates(ra, dec + 2.0));
    CHECK(mount.frames_seen('E') > writes_before);
    CHECK(std::abs(driver->get_declination() - (dec + 2.0)) < 0.01);
    driver->set_connected(false);
}

// #2642: a configured sync bound refuses a Sync just past it and takes one just inside it.
TEST_CASE("SkyWatcher sync - a configured 2 degree bound refuses 2.1 degrees and takes 1.9",
          "[skywatcher][sync][goto-safety][motion-limits]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_max_sync_offset_degrees(2.0);
    const double first_ra = std::fmod(driver->get_right_ascension() + 3.0, 24.0);
    REQUIRE_NOTHROW(driver->sync_to_coordinates(first_ra, 20.0));  // the first Sync of the session is taken
    const double ra = driver->get_right_ascension();
    const double dec = driver->get_declination();
    const int writes_before = mount.frames_seen('E');
    CHECK(sync_refused_invalid_value(*driver, ra, dec + 2.1));
    CHECK(mount.frames_seen('E') == writes_before);
    REQUIRE_NOTHROW(driver->sync_to_coordinates(ra, dec + 1.9));
    CHECK(mount.frames_seen('E') > writes_before);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher sync - each Connect exempts its first Sync again", "[skywatcher][sync][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    REQUIRE_NOTHROW(driver->sync_to_coordinates(std::fmod(driver->get_right_ascension() + 3.0, 24.0), 20.0));
    driver->set_connected(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    // A new session: its first Sync sets the reference however far off.
    const double ra = std::fmod(driver->get_right_ascension() + 6.0, 24.0);
    REQUIRE_NOTHROW(driver->sync_to_coordinates(ra, -10.0));
    CHECK(std::abs(driver->get_declination() - (-10.0)) < 0.01);
    // The second Sync of that session is bounded.
    const int writes_before = mount.frames_seen('E');
    CHECK(sync_refused_invalid_value(*driver, ra, 10.0));
    CHECK(mount.frames_seen('E') == writes_before);
    driver->set_connected(false);
}

// #2818: CommandBlind/CommandBool/CommandString send only an inquiry on the Sky-Watcher allow-list unless the
// device's "Allow raw motion commands" setting is on; a motion or position command is InvalidOperation with nothing
// sent, which also closes the raw path past the #436 motion limits.
namespace {

// The three Command* members, each sending @p command.
std::vector<std::function<void()>> raw_command_members(alpacacore::TelescopeDriver& driver,
                                                       const std::string& command) {
    return {[&driver, command] { (void)driver.command_blind(command, true); },
            [&driver, command] { (void)driver.command_bool(command, true); },
            [&driver, command] { (void)driver.command_string(command, true); }};
}

}  // namespace

TEST_CASE("SkyWatcher raw commands - a motion start or a position write is refused with nothing sent (#2818)",
          "[skywatcher][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    for (const std::string command : {":J1", ":E1000080"}) {
        for (const auto& member : raw_command_members(*driver, command)) {
            CAPTURE(command);
            CHECK(alpacacore::test::error_code_of(member) == alpacacore::AlpacaError::InvalidOperation);
        }
    }
    CHECK(mount.frames_seen('J') == 0);
    CHECK(mount.frames_seen('E') == 0);
    CHECK(mount.start_count(1) == 0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher raw commands - an inquiry with a second frame behind it never reaches the board (#2818)",
          "[skywatcher][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    // The status poll is parked on the task clock, which this case never moves: every frame after this is ours.
    REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));
    const int frames_before = mount.frames_seen();
    // A second ':' restarts the frame on the board, so this one would run :J1.
    for (const auto& member : raw_command_members(*driver, ":j1:J1")) {
        CHECK(alpacacore::test::error_code_of(member) == alpacacore::AlpacaError::InvalidOperation);
    }
    CHECK(mount.frames_seen() == frames_before);
    CHECK(mount.start_count(1) == 0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher raw commands - an inquiry is still sent and answered (#2818)", "[skywatcher][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    const int inquiries_before = mount.frames_seen('e');
    CHECK(driver->command_string(":e1", false) == "=" + mount.profile().version_reply);
    CHECK(mount.frames_seen('e') == inquiries_before + 1);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher raw commands - with Allow raw motion commands on, a motion start reaches the board (#2818)",
          "[skywatcher][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_allow_raw_motion_commands(true);
    REQUIRE_NOTHROW(driver->command_blind(":J1", true));
    CHECK(mount.frames_seen('J') == 1);
    driver->set_connected(false);
}

// ── Issue #2819: the read-only motionsafety Action ───────────────────────────────────────────────────────────
//
// Ara and the guider run automated polar alignment only on a driver that lists motionsafety. The reply comes from
// state the driver already holds, so the mount sees nothing: its command ledger is the same before and after.
TEST_CASE("SkyWatcher motionsafety reports its v1 payload and sends nothing", "[skywatcher][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    REQUIRE(driver->get_connected());
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));  // the poll is parked: only the case talks
    const auto actions = driver->get_supported_actions();
    CHECK(std::find(actions.begin(), actions.end(), "motionsafety") != actions.end());
    CHECK(driver->can_action("MotionSafety"));  // action names are case-insensitive
    const auto sent = mount.frames_seen();
    const std::string expected =
        "{\"version\":1,\"refusal_reaim\":false,\"raw_motion_filter\":true,\"pier_side_source\":\"mechanical\","
        "\"driver_limits\":false}";
    CHECK(driver->action("motionsafety", "") == expected);
    CHECK(driver->action("MotionSafety", "") == expected);
    CHECK(mount.frames_seen() == sent);
    driver->set_connected(false);
    CHECK_FALSE(driver->can_action("motionsafety"));
    alpacacore::test::require_alpaca_error([&] { (void)driver->action("motionsafety", ""); },
                                           alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("SkyWatcher motionsafety reports no raw motion filter while raw motion commands are allowed",
          "[skywatcher][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    REQUIRE(driver->get_connected());
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));  // the poll is parked: only the case talks
    driver->set_allow_raw_motion_commands(true);
    const auto sent = mount.frames_seen();
    CHECK(driver->action("motionsafety", "") ==
          "{\"version\":1,\"refusal_reaim\":false,\"raw_motion_filter\":false,\"pier_side_source\":\"mechanical\","
          "\"driver_limits\":false}");
    CHECK(mount.frames_seen() == sent);
    driver->set_connected(false);
}

// The board has no limits of its own; the driver's are the device settings' (#436), off by default. driver_limits is
// true only when both the altitude and the meridian limit are set.
TEST_CASE("SkyWatcher motionsafety claims driver limits only with both limits configured",
          "[skywatcher][goto-safety]") {
    const auto [altitude, meridian] = GENERATE(std::make_pair(false, false), std::make_pair(true, false),
                                               std::make_pair(false, true), std::make_pair(true, true));
    alpacacore::util::MotionLimits limits;
    if (altitude) limits.min_altitude_deg = 15.0;
    if (meridian) limits.meridian_limit_minutes = 10.0;
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 39.7392, -104.9903, 1609.0, {}, limits, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string both = (altitude && meridian) ? "true" : "false";
    CHECK(driver->action("motionsafety", "") ==
          "{\"version\":1,\"refusal_reaim\":false,\"raw_motion_filter\":true,\"pier_side_source\":\"mechanical\","
          "\"driver_limits\":" +
              both + "}");
    driver->set_connected(false);
}

// #2889: MoveAxis(axis, 0) sends the stop, then hands the wait for the axis to come to rest to a stop body. A body
// the slot cannot start ends the manual motion there: the stop is on the wire, Slewing reads false and the caller is
// told why.
TEST_CASE("SkyWatcher async - a MoveAxis stop whose rest check cannot start ends the jog and throws",
          "[skywatcher][async][moveaxis]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->move_axis(0, 1.0);
    REQUIRE(mount.axis_running(1));
    REQUIRE(read_slewing(*driver) == SlewingRead::True);
    sw::seams_for_testing(*driver).move_axis_stop_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    const int stops = mount.stop_count(1);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->move_axis(0, 0.0); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.find("could not start a background thread") != std::string::npos);
    CHECK(mount.stop_count(1) == stops + 1);
    CHECK_FALSE(mount.axis_running(1));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    sw::seams_for_testing(*driver).move_axis_stop_spawn.set(nullptr);
    driver->set_connected(false);
}

namespace {

std::thread refuse_guard_thread(std::function<void()>) {
    throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
}

std::unique_ptr<alpacacore::TelescopeDriver> limited_driver(const FakeSkyWatcherMount& mount) {
    alpacacore::util::MotionLimits limits;
    limits.min_altitude_deg = 0.0;
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 39.7392, -104.9903, 1609.0, {}, limits);
    driver->set_connected(true);
    return driver;
}

}  // namespace

// #2889, open-astro#3011: with limits enabled, a motion no limit guard can watch is stopped and refused, and Slewing
// keeps the error, instead of running with the limits unenforced.
TEST_CASE("SkyWatcher async - Tracking on whose limit guard cannot start is stopped and refused",
          "[skywatcher][async][limits]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = limited_driver(mount);
    REQUIRE(driver->get_connected());
    sw::seams_for_testing(*driver).limit_guard_spawn.set(refuse_guard_thread);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_tracking(true); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.find("Motion limit guard did not start: ") == 0);
    CHECK(message.find("could not start a background thread") != std::string::npos);
    CHECK_FALSE(driver->get_tracking());
    CHECK_FALSE(mount.axis_running(1));
    CHECK(read_slewing(*driver) == SlewingRead::Threw);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a MoveAxis whose limit guard cannot start is stopped and refused",
          "[skywatcher][async][limits]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = limited_driver(mount);
    REQUIRE(driver->get_connected());
    sw::seams_for_testing(*driver).limit_guard_spawn.set(refuse_guard_thread);
    CHECK(alpacacore::test::error_code_of([&] { driver->move_axis(1, 1.0); }) ==
          alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(mount.axis_running(2));
    CHECK(read_slewing(*driver) == SlewingRead::Threw);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a limit guard startup failure reports a refused stop and still stops tracking",
          "[skywatcher][async][limits]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = limited_driver(mount);
    driver->set_tracking(true);
    sw::seams_for_testing(*driver).limit_guard_spawn.set([&](std::function<void()> body) {
        mount.reject_ramped_stops(2, 1);
        return refuse_guard_thread(std::move(body));
    });
    std::atomic<int> stop_failures{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Error,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.starts_with("Motion limit guard: stop failed: "))
                                               ++stop_failures;
                                       });
    std::string error;
    CHECK(alpacacore::test::error_code_of([&] { driver->move_axis(1, 1.0); }, &error) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(error.starts_with("Motion limit guard did not start: "));
    CHECK(stop_failures.load() == 1);
    CHECK_FALSE(driver->get_tracking());
    CHECK_FALSE(mount.axis_running(1));
    CHECK(mount.axis_running(2));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - an AbortSlew whose restored tracking has no limit guard stops it and throws",
          "[skywatcher][async][limits]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = limited_driver(mount);
    REQUIRE(driver->get_connected());
    driver->set_tracking(true);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    sw::seams_for_testing(*driver).limit_guard_spawn.set(refuse_guard_thread);
    CHECK(alpacacore::test::error_code_of([&] { driver->abort_slew(); }) == alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_tracking());
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}

// #2889: AbortSlew of a Dec jog restores the tracking the jog ran under. A restore the board refuses is logged and
// Tracking reads what the mount does: off.
TEST_CASE("SkyWatcher async - an AbortSlew whose tracking restore is refused leaves Tracking false",
          "[skywatcher][async][abort]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 39.7392, -104.9903, 1609.0);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_tracking(true);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    std::mutex logged_mutex;
    std::vector<std::string> warnings;
    {
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                           [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                               if (level != alpacacore::logging::LogLevel::Warn) return;
                                               std::lock_guard<std::mutex> lock(logged_mutex);
                                               warnings.emplace_back(message);
                                           });
        mount.reject_start_motion(1, 10);
        CHECK(alpacacore::test::error_code_of([&] { driver->abort_slew(); }) == 0);
        mount.reject_start_motion(1, 0);
    }
    CHECK_FALSE(driver->get_tracking());
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    std::lock_guard<std::mutex> lock(logged_mutex);
    CHECK(std::any_of(warnings.begin(), warnings.end(),
                      [](const std::string& w) { return w.find("AbortSlew: failed to restore tracking: ") == 0; }));
    driver->set_connected(false);
}

// #2889: AbortSlew reads each axis it left at rest once after the stop, to see a board still braking. A failed read
// is logged and left to the stop check: the abort itself succeeds.
TEST_CASE("SkyWatcher async - an AbortSlew whose status read fails still returns", "[skywatcher][async][abort]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    // The refused ":f" must be AbortSlew's: the status poll is parked on the clock, and paused it reads nothing.
    sw::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));
    std::mutex logged_mutex;
    std::vector<std::string> warnings;
    {
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                           [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                               if (level != alpacacore::logging::LogLevel::Warn) return;
                                               std::lock_guard<std::mutex> lock(logged_mutex);
                                               warnings.emplace_back(message);
                                           });
        mount.answer_next('f', "!0");
        CHECK(alpacacore::test::error_code_of([&] { driver->abort_slew(); }) == 0);
    }
    std::lock_guard<std::mutex> lock(logged_mutex);
    CHECK(std::any_of(warnings.begin(), warnings.end(), [](const std::string& w) {
        return w.find("AbortSlew: status read after the stop failed: ") == 0;
    }));
    driver->set_connected(false);
}

// #2889: the end of a pulse must stop its axis, or the axis runs on at the guide rate. Three refused stops end the
// pulse with an error logged and raised by IsPulseGuiding (#4328), and Slewing true, the axis still moving, so a client
// sees the runaway.
TEST_CASE("SkyWatcher async - a Dec pulse whose stop is refused three times reports the axis still moving",
          "[skywatcher][async][pulse]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    std::mutex logged_mutex;
    std::vector<std::string> errors;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                       [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                           if (level != alpacacore::logging::LogLevel::Error) return;
                                           std::lock_guard<std::mutex> lock(logged_mutex);
                                           errors.emplace_back(message);
                                       });
    driver->pulse_guide(0, 2000);  // North: Dec only
    // The dispatch's own stop-wait sends ":K" too: refuse only the stops at the pulse end.
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(1000)));
    mount.reject_ramped_stops(2, 3);
    const int stops_before = mount.frames_seen('K');
    const auto pulse_code = [&] {
        return alpacacore::test::error_code_of([&] { static_cast<void>(driver->get_is_pulse_guiding()); });
    };
    REQUIRE(run_clock_until(clock, [&] { return pulse_code() != 0; }, std::chrono::milliseconds(8000)));
    CHECK(pulse_code() == alpacacore::AlpacaError::DriverException);
    CHECK(mount.frames_seen('K') == stops_before + 3);
    CHECK(mount.axis_running(2));
    CHECK(read_slewing(*driver) == SlewingRead::True);
    {
        std::lock_guard<std::mutex> lock(logged_mutex);
        CHECK(std::any_of(errors.begin(), errors.end(), [](const std::string& e) {
            return e.find("PulseGuide STOP FAILED after 3 attempts on axis 1") == 0;
        }));
    }
    driver->set_connected(false);
}

namespace {

std::thread refuse_thread(std::function<void()>) {
    throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
}

}  // namespace

// #2889, open-astro#3011: the status poll is the only silence detector while idle; a connect that cannot start it
// fails and closes the link.
TEST_CASE("SkyWatcher async - a connect whose status poll cannot start fails", "[skywatcher][async]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 39.7392, -104.9903, 1609.0, {}, {}, clock);
    bool refused = false;  // one-shot: the reconnect below gets its poll
    sw::seams_for_testing(*driver).status_poll_spawn.set([&refused](std::function<void()> body) {
        if (!refused) {
            refused = true;
            return refuse_thread(std::move(body));
        }
        return std::thread(std::move(body));
    });
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.find("Status poll did not start: ") == 0);
    CHECK_FALSE(driver->get_connected());
    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - an RA stop refusal during link cleanup still stops Dec", "[skywatcher][async]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 39.7392, -104.9903, 1609.0, {}, {}, clock);
    int dec_stops = 0;
    const auto refuse_ra = [&] {
        dec_stops = mount.stop_count(2);
        mount.set_axis_running(2, true);
        mount.reject_ramped_stops(1, 1);
    };
    SECTION("status poll startup fails") {
        sw::seams_for_testing(*driver).status_poll_spawn.set([&](std::function<void()> body) {
            refuse_ra();
            return refuse_thread(std::move(body));
        });
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) ==
              alpacacore::AlpacaError::DriverException);
        CHECK(message.starts_with("Status poll did not start: "));
    }
    SECTION("client disconnects") {
        driver->set_connected(true);
        refuse_ra();
        driver->set_connected(false);
    }
    CHECK_FALSE(driver->get_connected());
    CHECK(mount.stop_count(2) == dec_stops + 1);
    CHECK_FALSE(mount.axis_running(2));
}

// #2889: the rate-applied check after a live RightAscensionRate write is best effort: a check the slot cannot start
// is logged, and the rate stands.
TEST_CASE("SkyWatcher async - a rate-applied check that cannot start is logged", "[skywatcher][async]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(mount.axis_running(1));
    sw::seams_for_testing(*driver).rate_verify_spawn.set(refuse_thread);
    std::mutex logged_mutex;
    std::vector<std::string> warnings;
    {
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                           [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                               if (level != alpacacore::logging::LogLevel::Warn) return;
                                               std::lock_guard<std::mutex> lock(logged_mutex);
                                               warnings.emplace_back(message);
                                           });
        CHECK(alpacacore::test::error_code_of([&] { driver->set_right_ascension_rate(0.5); }) == 0);
    }
    CHECK(driver->get_right_ascension_rate() == 0.5);
    {
        std::lock_guard<std::mutex> lock(logged_mutex);
        CHECK(std::any_of(warnings.begin(), warnings.end(),
                          [](const std::string& w) { return w.find("RA rate-applied check did not start: ") == 0; }));
    }
    sw::seams_for_testing(*driver).rate_verify_spawn.set(nullptr);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher AbortSlew stops a running Dec jog when a healthy board refuses the RA stop",
          "[skywatcher][async][abort][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    const int dec_stops = mount.stop_count(2);
    mount.reject_instant_stop(1, 1);
    CHECK_THROWS_AS(driver->abort_slew(), alpacacore::AlpacaException);
    CHECK(mount.stop_count(2) == dec_stops + 1);
    CHECK_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}
