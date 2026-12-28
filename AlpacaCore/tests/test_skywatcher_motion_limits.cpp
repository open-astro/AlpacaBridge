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

// open-astro#436: the Sky-Watcher direct driver had no altitude limit, and a
// ConformU run drove a Wave 150i OTA into a tripod leg. These cases pin the
// goto target check over the loopback fake mount: with a floor configured, a
// goto whose target sits below it is refused with InvalidOperation BEFORE any
// motion command reaches the board; with the floor off (the default) or the
// target above it, nothing changes; Park and FindHome are the recovery moves
// and stay exempt.
//
// Geometry: the fake starts at home, which points the tube at the pole
// (altitude = site latitude, 39.7 deg here). Every target below is a fraction
// of a degree from the pole at HA +5.5 h, so the gotos that must go through
// are a few seconds long. The refused cases set the floor ABOVE the pole
// (50 deg): a floor of 15 deg with a target at Dec -89 would be just as
// refused after the fix, but before it the sync form would run a 55 s goto
// to prove the point, and a 55 s RED is a bad test.
//
// The live guard (436b) cases at the end drive the axes across a limit and
// expect the driver to stop the motion on its own.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_limits.h>
#include <alpacacore/vendor/skywatcher/skywatcher_telescope_driver.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <functional>
#include <future>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_skywatcher_mount.h"
#include "fake_task_clock.h"
#include "skywatcher_fake_clock.h"

namespace sw = alpacacore::vendor::skywatcher;
using alpacacore::test::connect_and_park;
using alpacacore::test::FakeMountProfile;
using alpacacore::test::FakeSkyWatcherMount;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::skywatcher_clock::follow_until;
using alpacacore::test::skywatcher_clock::follow_wall_clock;
using alpacacore::test::skywatcher_clock::pump_until;
using alpacacore::util::MotionLimits;

namespace {

constexpr double kLatitude = 39.7392;
constexpr double kLongitude = -104.9903;
constexpr double kElevation = 1609.0;

sw::ConnectionInfo endpoint(const FakeSkyWatcherMount& mount) {
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.udp_port = mount.port();
    info.response_timeout_ms = 250;
    return info;
}

std::unique_ptr<alpacacore::TelescopeDriver> connected_driver(const FakeSkyWatcherMount& mount,
                                                              MotionLimits limits = {}) {
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), kLatitude, kLongitude, kElevation, {}, limits);
    driver->set_connected(true);
    return driver;
}

MotionLimits floor_deg(double deg) {
    MotionLimits limits;
    limits.min_altitude_deg = deg;
    return limits;
}

// The driver on the mount's own FakeTaskClock (decision 0005): its status poll,
// guard body and stop waits park on the clock, so a case moves them with the
// pumps of skywatcher_fake_clock.h and never sleeps.
std::unique_ptr<alpacacore::TelescopeDriver> clocked_driver(const FakeSkyWatcherMount& mount, FakeTaskClock& clock,
                                                            MotionLimits limits = {}) {
    auto driver =
        sw::create_skywatcher_telescope(0, endpoint(mount), kLatitude, kLongitude, kElevation, {}, limits, clock);
    driver->set_connected(true);
    return driver;
}

// ── Fake-clock variants (open-astro#1221) ───────────────────────────────────
//
// A case whose mount runs on a FakeTaskClock (skywatcher_fake_clock.h) moves
// it only while a pump runs, so each of its waits goes through one of these.

// The same two polls, with the fake's virtual time following wall time.
void settle_status_poll(FakeTaskClock& clock, FakeSkyWatcherMount& mount) {
    const int anchors = mount.frames_seen('j');
    REQUIRE(pump_until(
        clock, mount, [&] { return mount.frames_seen('j') >= anchors + 4; }, std::chrono::milliseconds(3000)));
}

// Runs a blocking driver call (a synchronous slew) on a worker thread while
// the test thread pumps virtual time, so the mount moves under it; false when
// the call has not returned within `real_bound`. Rethrows what the call threw.
bool pump_call(FakeTaskClock& clock, FakeSkyWatcherMount& mount, const std::function<void()>& call,
               std::chrono::milliseconds real_bound) {
    std::atomic<bool> finished{false};
    std::exception_ptr error;
    std::thread worker([&] {
        try {
            call();
        } catch (...) {
            error = std::current_exception();
        }
        finished = true;
    });
    const bool done = pump_until(clock, mount, [&] { return finished.load(); }, real_bound);
    if (!done) {
        // Keep the mount moving so the call can return and the worker be joined.
        pump_until(clock, mount, [&] { return finished.load(); }, std::chrono::seconds(60));
    }
    worker.join();
    if (error) {
        std::rethrow_exception(error);
    }
    return done;
}

// A driver call that may wait on the clock (a stop wait, a settle, a blocking
// slew), run on a worker while the pump moves time. Rethrows what the call threw.
void pumped(FakeTaskClock& clock, FakeSkyWatcherMount& mount, const std::function<void()>& call) {
    const bool done = pump_call(clock, mount, call, std::chrono::seconds(30));
    REQUIRE(done);
}

// ── Stepped pumps for a clocked driver (decision 0005 rule 2, #3274) ───────
//
// pump_until() lets virtual time follow wall time whenever no goto runs, so a
// clocked_driver() case waited out the driver's own clock timers in real time:
// the landing hold, a stop wait, a rate-check window, a guard poll. These pumps
// jump a goto as pump_until() does, and otherwise step virtual time by
// kIdleStep once the driver is idle on the clock (its poll and a task parked,
// the same rendezvous as the goto jump), each step after what the last one
// woke has parked again; when it is not idle they follow wall time as
// pump_until() does. Each keeps the bound pump_until() put on virtual time:
// outside a goto jump virtual time followed wall time, so the bound a case
// gives is now also the most virtual time its idle steps and wall time may
// add, and a case that asserts something happens within it still fails when
// it happens later. Virtual time then runs ahead of the driver's LST (host
// time, decision 0001), as a goto jump already makes it: a case that compares
// two RA reads lets virtual time follow wall time between them.
constexpr auto kIdleStep = std::chrono::milliseconds(50);
// The wire is idle once the mount has seen no frame for this long: no thread,
// parked or not, has an exchange under way (a stop task just spawned, say).
constexpr auto kWireQuiet = std::chrono::milliseconds(5);
constexpr auto kStepSettle = std::chrono::milliseconds(2000);

// One move of virtual time: a goto jump (unless `jump` is false: a goto then
// steps like any other idle time), an idle step once `idle_waiters` tasks are
// parked (and, when `caller` is set, that thread among them: a call in flight
// may be on the wire while the poll and a guard are parked) and the wire is
// idle, or the wall time since `last`. Returns the virtual time it added other than a goto jump.
std::chrono::nanoseconds pump_step(FakeTaskClock& clock, FakeSkyWatcherMount& mount,
                                   std::chrono::steady_clock::time_point& last, bool jump, std::size_t idle_waiters,
                                   std::optional<std::thread::id> caller = std::nullopt) {
    using alpacacore::test::skywatcher_clock::kGotoJump;
    using alpacacore::test::skywatcher_clock::kIdleRendezvous;
    using alpacacore::test::skywatcher_clock::kIdleWaiters;
    if (jump && (mount.axis_in_goto(1) || mount.axis_in_goto(2))) {
        clock.wait_for_waiters(kIdleWaiters, kIdleRendezvous);
        clock.advance(kGotoJump);
    } else if (clock.wait_for_waiters(idle_waiters, kIdleRendezvous) &&
               (!caller || clock.wait_for_waiter_thread(*caller, kIdleRendezvous)) &&
               !mount.wait_for_frames(0, mount.frames_seen() + 1, kWireQuiet)) {
        clock.advance(kIdleStep);
        static_cast<void>(clock.wait_for_woken_settled(kStepSettle));
        last = std::chrono::steady_clock::now();
        return kIdleStep;
    }
    mount.wait_for_frames(0, mount.frames_seen() + 1, alpacacore::test::skywatcher_clock::kFrameRendezvous);
    const auto t = std::chrono::steady_clock::now();
    const auto followed = std::chrono::duration_cast<std::chrono::nanoseconds>(t - last);
    clock.advance(followed);
    last = t;
    return followed;
}

// pump_until() with idle steps; false when `bound` of wall time, or `bound`
// of virtual time added outside goto jumps, passes first.
bool step_pump_until(FakeTaskClock& clock, FakeSkyWatcherMount& mount, const std::function<bool()>& pred,
                     std::chrono::milliseconds bound, bool jump = true,
                     std::size_t idle_waiters = alpacacore::test::skywatcher_clock::kIdleWaiters,
                     std::optional<std::thread::id> caller = std::nullopt) {
    const auto deadline = std::chrono::steady_clock::now() + bound;
    auto last = std::chrono::steady_clock::now();
    std::chrono::nanoseconds stepped{0};
    while (!pred()) {
        if (std::chrono::steady_clock::now() >= deadline || stepped >= bound) {
            return pred();
        }
        stepped += pump_step(clock, mount, last, jump, idle_waiters, caller);
    }
    return true;
}

// `d` of virtual time through the same steps: a wait on the driver's timers
// (two guard polls, the position cache's lifetime) that the case asserts
// nothing ended in. `idle_waiters` is the tasks parked when the driver is idle:
// 1 when only the status poll runs.
void step_pump_for(FakeTaskClock& clock, FakeSkyWatcherMount& mount, std::chrono::milliseconds d,
                   std::size_t idle_waiters = alpacacore::test::skywatcher_clock::kIdleWaiters) {
    const auto end = clock.now() + d;
    REQUIRE(step_pump_until(
        clock, mount, [&] { return clock.now() >= end; }, d + std::chrono::seconds(30), true, idle_waiters));
}

// pumped() with idle steps: a driver call that waits on the clock, run on a
// worker while the test thread steps; rethrows what the call threw.
void step_pumped(FakeTaskClock& clock, FakeSkyWatcherMount& mount, const std::function<void()>& call,
                 std::chrono::milliseconds bound = std::chrono::seconds(30)) {
    std::atomic<bool> finished{false};
    std::exception_ptr error;
    std::thread worker([&] {
        try {
            call();
        } catch (...) {
            error = std::current_exception();
        }
        finished = true;
    });
    // Idle steps only while the call itself waits on the clock (a stop wait, a rate check); while it is on the
    // wire virtual time follows wall time, as pumped() lets it.
    const bool done = step_pump_until(
        clock, mount, [&] { return finished.load(); }, bound, true, alpacacore::test::skywatcher_clock::kIdleWaiters,
        worker.get_id());
    if (!done) {
        // Keep the mount moving so the call can return and the worker be joined.
        pump_until(clock, mount, [&] { return finished.load(); }, std::chrono::seconds(60));
    }
    worker.join();
    REQUIRE(done);
    if (error) {
        std::rethrow_exception(error);
    }
}

// The status poll's next two samples (settle_status_poll()), through the same steps.
void step_status_poll(FakeTaskClock& clock, FakeSkyWatcherMount& mount) {
    const int anchors = mount.frames_seen('j');
    REQUIRE(step_pump_until(
        clock, mount, [&] { return mount.frames_seen('j') >= anchors + 4; }, std::chrono::milliseconds(3000)));
}

// A target half a degree from the pole at HA +5.5 h: altitude ~39-40 deg at
// this latitude whatever the time of day, and a short goto from home.
double near_pole_ra(const alpacacore::TelescopeDriver& driver) {
    return std::fmod(driver.get_sidereal_time() - 5.5 + 24.0, 24.0);
}
constexpr double kNearPoleDec = 89.5;

// Every command that moves, aims or re-stamps an axis. A refused goto must
// leave all of them untouched; the status polls (':f', ':j') are free to run.
struct MotionFrames {
    int mode, target, start, stop_ramped, stop_now, set_position;
    static MotionFrames snapshot(FakeSkyWatcherMount& mount) {
        return {mount.frames_seen('G'), mount.frames_seen('S'), mount.frames_seen('J'),
                mount.frames_seen('K'), mount.frames_seen('L'), mount.frames_seen('E')};
    }
    bool operator==(const MotionFrames& o) const {
        return mode == o.mode && target == o.target && start == o.start && stop_ramped == o.stop_ramped &&
               stop_now == o.stop_now && set_position == o.set_position;
    }
};

// The refusal ITelescopeV4 requires for a valid RA and Dec that a mount limit
// forbids: InvalidOperation (#3921), with a message that names the setting.
std::string require_below_floor_refusal(const std::function<void()>& fn) {
    try {
        fn();
        FAIL("Expected InvalidOperation for a target below the altitude floor");
    } catch (const alpacacore::AlpacaException& ex) {
        REQUIRE(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
        CHECK(std::string_view(ex.what()).find("below the Minimum altitude limit") != std::string_view::npos);
        return ex.what();
    }
    return {};
}

using alpacacore::test::require_alpaca_error;

}  // namespace

TEST_CASE("SkyWatcher limits - a synchronous goto below the floor is refused and nothing reaches the board",
          "[skywatcher][telescope][limits]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, floor_deg(50.0));
    const double ra = near_pole_ra(*driver);
    const auto before = MotionFrames::snapshot(mount);

    const std::string message = require_below_floor_refusal([&] { driver->slew_to_coordinates(ra, kNearPoleDec); });
    INFO(message);
    CHECK(message.find("below the Minimum altitude limit (50 deg)") != std::string::npos);
    CHECK(message.find("device settings") != std::string::npos);

    // No motion, mode, target or position write: the refusal came before
    // dispatch_goto_locked() ever ran.
    CHECK(MotionFrames::snapshot(mount) == before);
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    // And no driver state either: Slewing stays false and the target
    // properties were not seeded by the refused call.
    CHECK_FALSE(driver->get_slewing());
    require_alpaca_error([&] { driver->get_target_right_ascension(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->get_target_declination(); }, alpacacore::AlpacaError::InvalidOperation);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - an asynchronous goto below the floor is refused and nothing reaches the board",
          "[skywatcher][telescope][limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = clocked_driver(mount, clock, floor_deg(50.0));
    const double ra = near_pole_ra(*driver);
    const auto before = MotionFrames::snapshot(mount);

    const std::string message =
        require_below_floor_refusal([&] { driver->slew_to_coordinates_async(ra, kNearPoleDec); });
    INFO(message);
    CHECK(message.find("below the Minimum altitude limit (50 deg)") != std::string::npos);
    CHECK(message.find("device settings") != std::string::npos);

    // The async initiator returns at once, so give a wrongly started task
    // time to show itself before asserting the board saw nothing.
    step_pump_for(clock, mount, std::chrono::milliseconds(500));
    CHECK(MotionFrames::snapshot(mount) == before);
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_slewing());
    require_alpaca_error([&] { driver->get_target_right_ascension(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->get_target_declination(); }, alpacacore::AlpacaError::InvalidOperation);
    driver->set_connected(false);
    // The connection check comes before the limit, and the range check before both.
    require_alpaca_error([&] { driver->slew_to_coordinates_async(ra, kNearPoleDec); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->slew_to_coordinates_async(ra, 95.0); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("SkyWatcher limits - a refused goto leaves a goto in flight running", "[skywatcher][telescope][limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = clocked_driver(mount, clock, floor_deg(15.0));
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });  // equatorial slews need Tracking (open-astro#1274)
    const double ra = near_pole_ra(*driver);
    driver->slew_to_coordinates_async(ra, kNearPoleDec);
    REQUIRE(driver->get_slewing());
    REQUIRE(follow_until(clock, [&] { return mount.frames_seen('J') >= 2; }, std::chrono::milliseconds(5000)));

    // Dec -60 peaks at about -10 deg altitude at this latitude, so it is
    // below the floor at any time of day.
    const double low_ra = ra;
    // Not pumped: the refusal is validation before any clock wait, and a pump jumps the goto in flight.
    require_below_floor_refusal([&] { driver->slew_to_coordinates(low_ra, -60.0); });
    require_below_floor_refusal([&] { driver->slew_to_coordinates_async(low_ra, -60.0); });
    CHECK(driver->get_slewing());
    REQUIRE(step_pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(30)));
    CHECK(std::abs(driver->get_declination() - kNearPoleDec) < 0.05);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - a legal goto during a park in flight is refused and the park completes",
          "[skywatcher][telescope][limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, floor_deg(15.0));
    driver->set_tracking(true);  // equatorial slews need Tracking (open-astro#1274)
    mount.jump_axis_degrees(1, 30.0);
    mount.jump_axis_degrees(2, 20.0);
    driver->park();
    REQUIRE(driver->get_slewing());
    REQUIRE(follow_until(clock, [&] { return mount.frames_seen('J') >= 2; }, std::chrono::milliseconds(5000)));
    const auto before = MotionFrames::snapshot(mount);

    // Above the floor, so only the parking gate can refuse it. Refusing before
    // the reap is what keeps the park running; a reap first would cancel it.
    const double ra = near_pole_ra(*driver);
    require_alpaca_error([&] { driver->slew_to_coordinates(ra, kNearPoleDec); },
                         alpacacore::AlpacaError::InvalidWhileParked);
    require_alpaca_error([&] { driver->slew_to_coordinates_async(ra, kNearPoleDec); },
                         alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(driver->get_slewing());
    CHECK(MotionFrames::snapshot(mount) == before);
    REQUIRE(pump_until(clock, mount, [&] { return driver->get_at_park(); }, std::chrono::seconds(30)));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - FindHome during a park refuses without cancelling the park",
          "[skywatcher][telescope][limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    mount.jump_axis_degrees(1, 30.0);
    mount.jump_axis_degrees(2, 20.0);
    driver->park();
    REQUIRE(follow_until(clock, [&] { return mount.frames_seen('J') >= 2; }, std::chrono::milliseconds(5000)));
    const auto before = MotionFrames::snapshot(mount);

    require_alpaca_error([&] { driver->find_home(); }, alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(driver->get_slewing());
    CHECK(MotionFrames::snapshot(mount) == before);
    REQUIRE(pump_until(clock, mount, [&] { return driver->get_at_park(); }, std::chrono::seconds(30)));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - a later Park supersedes a synchronous slew without stale completion",
          "[skywatcher][telescope][limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);  // equatorial slews need Tracking (open-astro#1274)
    mount.jump_axis_degrees(1, 30.0);
    mount.jump_axis_degrees(2, 20.0);
    const double ra = near_pole_ra(*driver);
    std::atomic<int> slew_result{-1};
    std::jthread sync_slew([&] {
        try {
            driver->slew_to_coordinates(ra, kNearPoleDec);
            slew_result.store(0);
        } catch (const alpacacore::AlpacaException& ex) {
            slew_result.store(ex.error_code());
        } catch (...) {
            slew_result.store(-2);
        }
    });
    REQUIRE(follow_until(
        clock, [&] { return mount.axis_in_goto(1) || mount.axis_in_goto(2); }, std::chrono::milliseconds(5000)));

    driver->park();
    REQUIRE(pump_until(clock, mount, [&] { return slew_result.load() != -1; }, std::chrono::seconds(10)));
    sync_slew.join();
    CHECK(slew_result.load() == alpacacore::AlpacaError::InvalidOperation);
    REQUIRE(pump_until(clock, mount, [&] { return driver->get_at_park(); }, std::chrono::seconds(30)));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - AbortSlew supersedes a blocking synchronous slew", "[skywatcher][telescope][limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);
    auto driver = clocked_driver(mount, clock);
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });  // equatorial slews need Tracking (open-astro#1274)
    mount.jump_axis_degrees(1, 30.0);
    mount.jump_axis_degrees(2, 20.0);
    const double ra = near_pole_ra(*driver);
    std::atomic<int> result{-1};
    std::jthread sync_slew([&] {
        try {
            driver->slew_to_coordinates(ra, kNearPoleDec);
            result.store(0);
        } catch (const alpacacore::AlpacaException& ex) {
            result.store(ex.error_code());
        } catch (...) {
            result.store(-2);
        }
    });
    REQUIRE(follow_until(
        clock, [&] { return mount.axis_in_goto(1) || mount.axis_in_goto(2); }, std::chrono::milliseconds(5000)));

    // Followed, not pumped: a pump could jump the goto to its target before the abort lands.
    std::atomic<int> abort_result{-1};
    std::jthread aborter([&] {
        try {
            driver->abort_slew();
            abort_result.store(0);
        } catch (...) {
            abort_result.store(-2);
        }
    });
    REQUIRE(follow_until(clock, [&] { return abort_result.load() != -1; }, std::chrono::milliseconds(5000)));
    CHECK(abort_result.load() == 0);
    REQUIRE(step_pump_until(
        clock, mount, [&] { return result.load() != -1; }, std::chrono::seconds(10), true,
        alpacacore::test::skywatcher_clock::kIdleWaiters, sync_slew.get_id()));
    sync_slew.join();
    CHECK(result.load() == alpacacore::AlpacaError::InvalidOperation);
    CHECK(driver->get_tracking());  // AbortSlew keeps Tracking on (#3749)
    CHECK_FALSE(mount.axis_in_goto(1));
    CHECK_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - a below-floor goto during a park in flight leaves the park running",
          "[skywatcher][telescope][limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, floor_deg(15.0));
    mount.jump_axis_degrees(1, 30.0);
    mount.jump_axis_degrees(2, 20.0);
    driver->park();
    REQUIRE(follow_until(clock, [&] { return mount.frames_seen('J') >= 2; }, std::chrono::milliseconds(5000)));
    const auto before = MotionFrames::snapshot(mount);

    require_alpaca_error([&] { driver->slew_to_coordinates(near_pole_ra(*driver), -60.0); },
                         alpacacore::AlpacaError::InvalidWhileParked);
    require_alpaca_error([&] { driver->slew_to_coordinates_async(near_pole_ra(*driver), -60.0); },
                         alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(MotionFrames::snapshot(mount) == before);
    REQUIRE(pump_until(clock, mount, [&] { return driver->get_at_park(); }, std::chrono::seconds(30)));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - a refused goto leaves a pulse guide in flight running",
          "[skywatcher][telescope][limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = clocked_driver(mount, clock, floor_deg(15.0));
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });
    mount.jump_axis_degrees(2, 45.0);
    driver->pulse_guide(0, 3000);
    REQUIRE(driver->get_is_pulse_guiding());
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(2000)));
    const auto before = MotionFrames::snapshot(mount);

    const double ra = near_pole_ra(*driver);
    require_below_floor_refusal([&] { step_pumped(clock, mount, [&] { driver->slew_to_coordinates(ra, -60.0); }); });
    require_below_floor_refusal([&] { driver->slew_to_coordinates_async(ra, -60.0); });
    // A reap would have stopped the pulse early and written stop frames.
    CHECK(driver->get_is_pulse_guiding());
    CHECK(mount.axis_running(2));
    CHECK(MotionFrames::snapshot(mount) == before);
    REQUIRE(step_pump_until(clock, mount, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::seconds(10)));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - an out-of-range goto leaves a slew in flight running",
          "[skywatcher][telescope][limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = clocked_driver(mount, clock, floor_deg(15.0));
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });  // equatorial slews need Tracking (open-astro#1274)
    const double ra = near_pole_ra(*driver);
    driver->slew_to_coordinates_async(ra, kNearPoleDec);
    REQUIRE(driver->get_slewing());
    REQUIRE(follow_until(clock, [&] { return mount.frames_seen('J') >= 2; }, std::chrono::milliseconds(5000)));
    const auto before = MotionFrames::snapshot(mount);

    for (const auto& bad : {std::pair<double, double>{24.5, 10.0}, std::pair<double, double>{-1.0, 10.0},
                            std::pair<double, double>{ra, 95.0}, std::pair<double, double>{ra, -95.0}}) {
        // Not pumped: the refusal is validation before any clock wait, and a pump jumps the slew in flight.
        require_alpaca_error([&] { driver->slew_to_coordinates(bad.first, bad.second); },
                             alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->slew_to_coordinates_async(bad.first, bad.second); },
                             alpacacore::AlpacaError::InvalidValue);
    }
    CHECK(driver->get_slewing());
    CHECK(MotionFrames::snapshot(mount) == before);
    REQUIRE(step_pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(30)));
    CHECK(std::abs(driver->get_declination() - kNearPoleDec) < 0.05);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - Sync and MoveAxis are exempt from the floor", "[skywatcher][telescope][limits]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, floor_deg(90.0));
    const double ra = near_pole_ra(*driver);
    CHECK_NOTHROW(driver->sync_to_coordinates(ra, kNearPoleDec));
    CHECK_NOTHROW(driver->move_axis(0, 0.5));
    CHECK_NOTHROW(driver->move_axis(0, 0.0));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - the target forms forward to the same check", "[skywatcher][telescope][limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = clocked_driver(mount, clock, floor_deg(50.0));
    driver->set_target_right_ascension(near_pole_ra(*driver));
    driver->set_target_declination(kNearPoleDec);
    const auto before = MotionFrames::snapshot(mount);

    require_below_floor_refusal([&] { step_pumped(clock, mount, [&] { driver->slew_to_target(); }); });
    require_below_floor_refusal([&] { driver->slew_to_target_async(); });
    step_pump_for(clock, mount, std::chrono::milliseconds(500));
    CHECK(MotionFrames::snapshot(mount) == before);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - a goto above the floor is unchanged, sync and async",
          "[skywatcher][telescope][limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = clocked_driver(mount, clock, floor_deg(15.0));
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });  // equatorial slews need Tracking (open-astro#1274)
    const double ra = near_pole_ra(*driver);

    driver->slew_to_coordinates_async(ra, kNearPoleDec);
    REQUIRE(driver->get_slewing());
    REQUIRE(follow_until(clock, [&] { return mount.frames_seen('J') >= 2; }, std::chrono::milliseconds(5000)));
    REQUIRE(step_pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(30)));
    CHECK(std::abs(driver->get_declination() - kNearPoleDec) < 0.05);

    const int starts_before = mount.frames_seen('J');
    step_pumped(clock, mount, [&] { driver->slew_to_coordinates(ra, kNearPoleDec - 0.2); });
    CHECK(mount.frames_seen('J') > starts_before);
    CHECK(std::abs(driver->get_declination() - (kNearPoleDec - 0.2)) < 0.05);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - limits off means no behaviour change", "[skywatcher][telescope][limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    // Default-constructed MotionLimits: both fields disengaged, the shape an
    // absent or null config field produces. The same target the refused
    // cases use must now go through.
    auto driver = clocked_driver(mount, clock, MotionLimits{});
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });  // equatorial slews need Tracking (open-astro#1274)
    const double ra = near_pole_ra(*driver);

    driver->slew_to_coordinates_async(ra, kNearPoleDec);
    REQUIRE(driver->get_slewing());
    REQUIRE(follow_until(clock, [&] { return mount.frames_seen('J') >= 2; }, std::chrono::milliseconds(5000)));
    REQUIRE(step_pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(30)));
    CHECK(std::abs(driver->get_declination() - kNearPoleDec) < 0.05);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - a meridian limit alone never refuses a goto", "[skywatcher][telescope][limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    // #432 keeps every goto target counterweight-down, so the meridian limit
    // is the live guard's business only (436b); the target check must not
    // consult it.
    MotionLimits limits;
    limits.meridian_limit_minutes = 5.0;
    auto driver = clocked_driver(mount, clock, limits);
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });  // equatorial slews need Tracking (open-astro#1274)
    const double ra = near_pole_ra(*driver);

    driver->slew_to_coordinates_async(ra, kNearPoleDec);
    REQUIRE(driver->get_slewing());
    REQUIRE(follow_until(clock, [&] { return mount.frames_seen('J') >= 2; }, std::chrono::milliseconds(5000)));
    REQUIRE(step_pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(30)));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - Park and FindHome are exempt from the floor", "[skywatcher][telescope][limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    // A floor at the zenith puts EVERY position below it, home and the
    // default park position (both the pole, altitude 39.7 deg) included.
    // They are the recovery moves: an operator must always be able to park a
    // mount or send it home, whatever the floor says.
    auto driver = clocked_driver(mount, clock, floor_deg(90.0));
    mount.jump_axis_degrees(1, 30.0);
    mount.jump_axis_degrees(2, 20.0);

    // FindHome first: it early-returns when the driver already believes it is
    // at home, which a completed Park would make true.
    CHECK_NOTHROW(driver->find_home());
    REQUIRE(driver->get_slewing());
    REQUIRE(step_pump_until(clock, mount, [&] { return driver->get_at_home(); }, std::chrono::seconds(60)));
    CHECK(mount.frames_seen('J') >= 2);

    mount.jump_axis_degrees(1, 25.0);
    mount.jump_axis_degrees(2, 15.0);
    const int starts_before = mount.frames_seen('J');
    CHECK_NOTHROW(driver->park());
    REQUIRE(step_pump_until(clock, mount, [&] { return driver->get_at_park(); }, std::chrono::seconds(30)));
    CHECK(mount.frames_seen('J') > starts_before);
    driver->unpark();
    REQUIRE_FALSE(driver->get_at_park());

    // The floor still applies to a goto from the same connected driver, so
    // the exemption is Park/FindHome's, not the session's.
    require_below_floor_refusal([&] { driver->slew_to_coordinates_async(near_pole_ra(*driver), kNearPoleDec); });
    driver->set_connected(false);
}

// ── Live guard (436b) ───────────────────────────────────────────────────────
//
// Geometry: with the RA axis at home (a1 = 0) the tube sits six hours of hour
// angle from the meridian, where altitude depends on declination alone:
// sin(alt) = sin(dec) sin(lat). Dec axis at 30 deg is dec 60, altitude 33.6
// at this latitude whatever the time of day; driving that axis further out
// lowers the tube about 0.4 deg of altitude per degree of axis. The meridian
// limit is read off the RA axis alone: a1 = 92 deg is the counterweight 2 deg
// above horizontal, 8 minutes past the meridian.

namespace {

constexpr double kGuardDecAxisDeg = 30.0;
constexpr double kGuardAltitudeDeg = 33.6;                   // at kGuardDecAxisDeg, see above
const double kMaxMoveAxisRate = 800.0 * 360.0 / 86164.0905;  // the advertised AxisRates maximum
// MoveAxis is sky-referenced (open-astro#297). These cases sit north of the
// equator on the a2 > 0 Dec branch, where a positive secondary rate raises
// Dec and so turns the axis DOWN: the cases that drive the axis outward
// (lowering the tube) therefore pass a negative rate.

MotionLimits meridian_minutes(double minutes) {
    MotionLimits limits;
    limits.meridian_limit_minutes = minutes;
    return limits;
}

}  // namespace

TEST_CASE("SkyWatcher limits - MoveAxis carrying the tube below the floor is stopped",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    // Before the connect, which warms the position cache: a jump after it
    // would not be read back until the cache expires.
    mount.jump_axis_degrees(2, kGuardDecAxisDeg);
    auto driver = clocked_driver(mount, clock, floor_deg(kGuardAltitudeDeg - 1.5));
    REQUIRE(std::abs(driver->get_altitude() - kGuardAltitudeDeg) < 0.2);

    driver->move_axis(1, -kMaxMoveAxisRate);
    // The guard's polls count from here: a body that parked later polled at another phase, up to a poll's lead of the
    // extrapolated position (0.1 deg) before the axis itself was past the floor.
    REQUIRE(clock.wait_for_waiters(alpacacore::test::skywatcher_clock::kIdleWaiters, std::chrono::seconds(5)));
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(2000)));
    // About 1.4 deg of altitude per second: the floor is reached in about a
    // second, and nothing but the guard stops the axis before the timeout.
    CHECK(step_pump_until(clock, mount, [&] { return !mount.axis_running(2); }, std::chrono::seconds(6)));
    CHECK(step_pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(6)));
    // Stopped at the floor, not somewhere far below it: one 250 ms poll and
    // the stop ramp past the crossing.
    const double altitude = driver->get_altitude();
    INFO("altitude after the stop: " << altitude);
    CHECK(altitude < kGuardAltitudeDeg - 1.5);
    CHECK(altitude > kGuardAltitudeDeg - 3.0);
    driver->set_connected(false);
}

// The guard reads the polled frame only while it is fresh. With the poll
// stalled the frame is stale, so the guard must keep its direct read of the
// board: serving the frozen frame would leave it blind to the moving axis.
TEST_CASE("SkyWatcher limits - a stale frame is not served to the guard and it reads the board",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.jump_axis_degrees(2, kGuardDecAxisDeg);
    auto driver = clocked_driver(mount, clock, floor_deg(kGuardAltitudeDeg - 1.5));
    REQUIRE(std::abs(driver->get_altitude() - kGuardAltitudeDeg) < 0.2);

    // A slow MoveAxis: the dead-reckoned model alone never reaches the floor
    // in this test, so only a direct read of the board can see the jump.
    driver->move_axis(1, -kMaxMoveAxisRate / 10.0);
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(2000)));
    sw::set_status_poll_paused_for_testing(*driver, true);
    step_pump_for(clock, mount, std::chrono::milliseconds(400));  // past the freshness bound
    const int reads_before = mount.frames_seen('j');
    mount.jump_axis_degrees(2, kGuardDecAxisDeg + 10.0);  // about 4 deg below the floor, behind the frozen frame
    CHECK(step_pump_until(clock, mount, [&] { return !mount.axis_running(2); }, std::chrono::seconds(6)));
    CHECK(mount.frames_seen('j') > reads_before);
    sw::set_status_poll_paused_for_testing(*driver, false);
    CHECK(step_pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(6)));
    driver->set_connected(false);
}

// No getter clears the slewing flag (decision 0010): a synchronous slew that a
// MoveAxis supersedes clears it, or the guard lets the MoveAxis cross the floor.
TEST_CASE("SkyWatcher limits - a MoveAxis that supersedes a synchronous slew is guarded",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.jump_axis_degrees(2, kGuardDecAxisDeg);
    auto driver = clocked_driver(mount, clock, floor_deg(kGuardAltitudeDeg - 1.5));
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });  // equatorial slews need Tracking (open-astro#1274)
    REQUIRE(std::abs(driver->get_altitude() - kGuardAltitudeDeg) < 0.2);
    const double ra = driver->get_right_ascension();  // same hour angle: a Dec-only goto that raises the tube
    std::atomic<int> result{-1};
    std::jthread sync_slew([&] {
        try {
            driver->slew_to_coordinates(ra, 80.0);
            result.store(0);
        } catch (const alpacacore::AlpacaException& ex) {
            result.store(ex.error_code());
        } catch (...) {
            result.store(-2);
        }
    });
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(5000)));

    // Not pumped: a pump jumps a goto, and the jump would carry the axis far past the floor.
    driver->move_axis(1, -kMaxMoveAxisRate);
    REQUIRE(follow_until(clock, [&] { return result.load() != -1; }, std::chrono::milliseconds(10000)));
    sync_slew.join();
    CHECK(result.load() == alpacacore::AlpacaError::InvalidOperation);
    CHECK(step_pump_until(clock, mount, [&] { return !mount.axis_running(2); }, std::chrono::seconds(10)));
    CHECK(driver->get_altitude() < kGuardAltitudeDeg - 1.5);
    driver->set_connected(false);
}

// Tracking off leaves both axes to the slew (#3903): the slew lands, ends its
// flags and restarts no drive.
TEST_CASE("SkyWatcher limits - Tracking off during a synchronous slew holds after the landing",
          "[skywatcher][telescope][limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    mount.jump_axis_degrees(2, 20.0);
    driver->set_tracking(true);
    const double ra = near_pole_ra(*driver);
    std::atomic<int> result{-1};
    std::jthread sync_slew([&] {
        try {
            driver->slew_to_coordinates(ra, kNearPoleDec);
            result.store(0);
        } catch (const alpacacore::AlpacaException& ex) {
            result.store(ex.error_code());
        } catch (...) {
            result.store(-2);
        }
    });
    // the goto: Dec does not track
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(5000)));

    driver->set_tracking(false);
    REQUIRE(pump_until(clock, mount, [&] { return result.load() != -1; }, std::chrono::seconds(30)));
    sync_slew.join();
    CHECK(result.load() == 0);
    settle_status_poll(clock, mount);
    CHECK_FALSE(driver->get_slewing());
    CHECK_FALSE(driver->get_tracking());
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}

// The mount crosses the floor between the position the driver last knew and
// the guard's first sample (the cache still holds the inside position, the
// board is already outside). The baseline must come from before the dispatch,
// or the outside first sample is accepted unchecked and nothing stops the axis.
// The driver shares the mount's FakeTaskClock: its status poll and the position
// cache's TTL read that clock, so with virtual time standing still from the
// jump to the command no poll can refresh the cache in between (on the wall
// clock one could, open-astro#1796). No goto runs, so pump_until() only lets
// virtual time follow wall time.
TEST_CASE("SkyWatcher limits - a floor crossed before the guard's first sample is stopped",
          "[skywatcher][telescope][limits][guard]") {
    alpacacore::test::CaseLog log;
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.jump_axis_degrees(2, kGuardDecAxisDeg);
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), kLatitude, kLongitude, kElevation, {},
                                                  floor_deg(kGuardAltitudeDeg - 1.5), clock);
    REQUIRE(connect_and_park(*driver, clock, std::chrono::milliseconds(2000)));  // the status poll, parked
    REQUIRE(std::abs(driver->get_altitude() - kGuardAltitudeDeg) < 0.2);
    // Age the polled frame past its freshness bound (still inside the cache's
    // TTL), so the guard's first sample reads the board, not the inside frame.
    sw::set_status_poll_paused_for_testing(*driver, true);
    clock.advance(std::chrono::milliseconds(300));
    REQUIRE(clock.wait_for_woken_settled(std::chrono::milliseconds(2000)));

    mount.jump_axis_degrees(2, kGuardDecAxisDeg + 10.0);  // about 4 deg below the floor
    const int starts = mount.start_count(2);
    driver->move_axis(1, -kMaxMoveAxisRate);
    sw::set_status_poll_paused_for_testing(*driver, false);
    // The ":J" the fake counted, not a sampled axis_running(): the guard can start and stop the axis between two
    // samples on a loaded host (issue #2628).
    REQUIRE(follow_until(clock, [&] { return mount.start_count(2) > starts; }, std::chrono::milliseconds(2000)));
    CHECK(pump_until(clock, mount, [&] { return !mount.axis_running(2); }, std::chrono::seconds(6)));
    CHECK(pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(6)));
    const std::string head = "Minimum altitude limit (32.1 deg) crossed at altitude ";
    REQUIRE(log.count(head, alpacacore::logging::LogLevel::Warn) > 0);
    const auto lines = log.lines(head);
    REQUIRE_FALSE(lines.empty());
    const auto& line = lines.front();
    INFO(line);
    CHECK(line.find("deg: stopping MoveAxis") != std::string::npos);
    driver->set_connected(false);
}

// Tracking start from rest takes the same pre-dispatch baseline as MoveAxis:
// the cache holds the inside position, the board is already past the limit.
// The driver and the mount share one FakeTaskClock, as in the floor case above.
TEST_CASE("SkyWatcher limits - a meridian limit crossed before tracking's first sample is stopped",
          "[skywatcher][telescope][limits][guard]") {
    alpacacore::test::CaseLog log;
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.jump_axis_degrees(1, 92.0);  // 8 min past the meridian: inside the limit
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), kLatitude, kLongitude, kElevation, {},
                                                  meridian_minutes(10.0), clock);
    REQUIRE(connect_and_park(*driver, clock, std::chrono::milliseconds(2000)));  // the status poll, parked

    mount.jump_axis_degrees(1, 94.0);  // 16 min past the meridian, before the dispatch
    driver->set_tracking(true);
    CHECK(pump_until(clock, mount, [&] { return !driver->get_tracking(); }, std::chrono::seconds(8)));
    CHECK(pump_until(clock, mount, [&] { return !mount.axis_running(1); }, std::chrono::seconds(6)));
    const std::string head = "Meridian limit (10.0 min) crossed at ";
    REQUIRE(log.count(head, alpacacore::logging::LogLevel::Warn) > 0);
    const auto lines = log.lines(head);
    REQUIRE_FALSE(lines.empty());
    const auto& line = lines.front();
    INFO(line);
    const double past = std::stod(line.substr(head.size()));
    CHECK(past > 15.0);
    CHECK(past < 17.0);
    CHECK(line.find(" min past the meridian: stopping tracking") != std::string::npos);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - tracking past the meridian limit stops tracking",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.jump_axis_degrees(1, 92.0);  // 8 min past the meridian: inside the limit
    auto driver = clocked_driver(mount, clock, meridian_minutes(10.0));
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(1); }, std::chrono::milliseconds(2000)));
    // Let the guard take its first sample inside the limit, then carry the
    // axis past it: tracking alone would take minutes to cover the distance.
    step_pump_for(clock, mount, std::chrono::milliseconds(500));
    mount.jump_axis_degrees(1, 94.0);  // 16 min past the meridian

    CHECK(step_pump_until(clock, mount, [&] { return !driver->get_tracking(); }, std::chrono::seconds(8)));
    CHECK(step_pump_until(clock, mount, [&] { return !mount.axis_running(1); }, std::chrono::seconds(6)));
    driver->set_connected(false);
}

// Sync moves the frame, not the axes: the guard must not read the jump in the
// reported position as motion across a limit. The floor carries the case: a
// sync always lands counterweight-down (|a1| <= 90), so it can never put the
// frame past a meridian limit.
TEST_CASE("SkyWatcher limits - a sync below the floor does not stop tracking",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.jump_axis_degrees(2, kGuardDecAxisDeg);
    auto driver = clocked_driver(mount, clock, floor_deg(kGuardAltitudeDeg - 1.5));
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(1); }, std::chrono::milliseconds(2000)));
    // The guard's first sample, above the floor, is its baseline.
    REQUIRE(follow_until(
        clock, [&] { return sw::detail::limit_guard_bodies_running() == 1; }, std::chrono::milliseconds(2000)));
    step_pump_for(clock, mount, std::chrono::milliseconds(500));

    // Ten degrees less declination at the same hour angle: about 29 deg of
    // altitude, below the floor, with neither axis moved.
    step_pumped(clock, mount,
                [&] { driver->sync_to_coordinates(driver->get_right_ascension(), driver->get_declination() - 10.0); });
    const double altitude = driver->get_altitude();
    INFO("altitude after the sync: " << altitude);
    REQUIRE(altitude < kGuardAltitudeDeg - 3.0);

    step_pump_for(clock, mount, std::chrono::milliseconds(4500));  // two 2 s polls
    CHECK(driver->get_tracking());
    CHECK(mount.axis_running(1));
    driver->set_connected(false);
}

// A Tracking=false whose stop-wait threw leaves Tracking true until a poll
// sees RA stopped. A slew that starts first takes the axes and will restore
// tracking at the end: a Tracking read while it holds RA stopped must not
// settle the old stop, or the guard exits on its next poll and the restored
// tracking runs with no limit enforced.
TEST_CASE("SkyWatcher limits - a slew after a Tracking=false stop that threw keeps the guard running",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = clocked_driver(mount, clock, floor_deg(-80.0));
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(1); }, std::chrono::milliseconds(2000)));
    REQUIRE(follow_until(
        clock, [&] { return sw::detail::limit_guard_bodies_running() == 1; }, std::chrono::milliseconds(2000)));

    mount.hold_running(1, true);
    CHECK_THROWS(step_pumped(clock, mount, [&] { driver->set_tracking(false); }));  // the 5 s stop timeout
    REQUIRE(step_pump_until(clock, mount, [&] { return !mount.axis_running(1); }, std::chrono::seconds(3)));

    // The slew goes out while ':f' still reports RA running, so the stop is
    // still unconfirmed when the slew reads Tracking. Released first, a status
    // poll (every 100 ms) that read ':f' before the slew confirmed the stop,
    // and the slew was refused for Tracking false, as ITelescopeV4 requires.
    // Same hour angle, 30 deg of declination: RA lands at once, Dec runs ~9 s.
    driver->slew_to_coordinates_async(driver->get_right_ascension(), 60.0);
    mount.hold_running(1, false);
    bool saw_ra_stopped = false;
    bool tracking_read_false = false;
    // Stepped, never jumped: a pump jumps the goto in 20 s steps, and a jump taken before the
    // status poll publishes ages its frame into a lost link when the host is loaded. Each idle
    // step is 50 ms, under the poll's period, and Tracking is read after every one.
    REQUIRE(step_pump_until(
        clock, mount,
        [&] {
            saw_ra_stopped = saw_ra_stopped || !mount.axis_running(1);
            if (!driver->get_tracking()) {
                tracking_read_false = true;
            }
            return !driver->get_slewing();
        },
        std::chrono::milliseconds(30000), /*jump=*/false));
    REQUIRE(saw_ra_stopped);
    CHECK_FALSE(tracking_read_false);
    CHECK(driver->get_tracking());
    CHECK(step_pump_until(clock, mount, [&] { return mount.axis_running(1); }, std::chrono::seconds(3)));
    // The guard body started by the first Tracking=true is still the one
    // watching: the post-slew restore does not start another.
    CHECK(sw::detail::limit_guard_bodies_running() == 1);
    step_pumped(clock, mount, [&] { driver->set_tracking(false); });
    driver->set_connected(false);
}

// AbortSlew during a MoveAxis restores tracking (ITelescopeV4), but publishes
// Tracking false first and then waits on the RA stop with mutex_ released. A
// guard polling in that window (every 250 ms during a jog) exits, and the
// restored tracking then ran with no limit enforced.
TEST_CASE("SkyWatcher limits - AbortSlew restoring tracking after a MoveAxis keeps the guard running",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = clocked_driver(mount, clock, floor_deg(-80.0));
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(1); }, std::chrono::milliseconds(2000)));
    REQUIRE(follow_until(
        clock, [&] { return sw::detail::limit_guard_bodies_running() == 1; }, std::chrono::milliseconds(2000)));

    step_pumped(clock, mount, [&] { driver->move_axis(1, 2.0); });  // a Dec jog: RA keeps tracking
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(2000)));

    // RA keeps reporting running for a second after the instant stop, so the
    // restore's stop-wait spans several guard polls.
    mount.hold_running(1, true);
    std::atomic<bool> aborted{false};
    std::thread abort([&] {
        driver->abort_slew();
        aborted = true;
    });
    // Idle steps only while the AbortSlew caller waits on the clock (its restore's stop-wait), never while it is on
    // the wire.
    step_pump_until(
        clock, mount, [] { return false; }, std::chrono::milliseconds(1000), true,
        alpacacore::test::skywatcher_clock::kIdleWaiters, abort.get_id());
    mount.hold_running(1, false);
    REQUIRE(step_pump_until(
        clock, mount, [&] { return aborted.load(); }, std::chrono::seconds(10), true,
        alpacacore::test::skywatcher_clock::kIdleWaiters, abort.get_id()));
    abort.join();

    REQUIRE(driver->get_tracking());
    REQUIRE(step_pump_until(clock, mount, [&] { return mount.axis_running(1); }, std::chrono::seconds(3)));
    step_pump_for(clock, mount, std::chrono::milliseconds(500));
    // The restore may have started a new guard body, whose thread starts in real time.
    CHECK(follow_until(
        clock, [&] { return sw::detail::limit_guard_bodies_running() == 1; }, std::chrono::milliseconds(2000)));
    step_pumped(clock, mount, [&] { driver->set_tracking(false); });
    driver->set_connected(false);
}

// The guard re-anchors the position cache on hardware every 2 s while
// tracking. An RA guide pulse that changed the dead-reckoning rate without
// re-anchoring then lost the pulse distance driven since that anchor: the read
// after the pulse extrapolated the whole interval at the restored rate, and
// the next hardware read jumped back (EQM-35 Pro ConformU with a floor set:
// PulseGuide RA change short by up to 1.07 s of the 2.51 s expected).
TEST_CASE("SkyWatcher limits - an RA guide pulse under the guard keeps the reported RA continuous",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    // Far below anything the tube reaches: the guard polls but never fires.
    auto driver = clocked_driver(mount, clock, floor_deg(-80.0));
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(1); }, std::chrono::milliseconds(2000)));
    const uint32_t sidereal_preset = mount.step_period(1);
    REQUIRE(follow_until(
        clock, [&] { return sw::detail::limit_guard_bodies_running() == 1; }, std::chrono::milliseconds(2000)));

    // Nothing but the guard reads the position from here on. Start the pulse
    // just after one of its hardware anchors: the poll 4 s later re-anchors
    // (whatever the pulse dispatch did to the cache) about a second before
    // the pulse ends, and the read below falls inside that anchor's lifetime.
    // Up to the pulse's end virtual time is stepped: no RA is read there, and
    // the lead it leaves over the host LST is the same for both reads below.
    const int anchors = mount.frames_seen('j');
    REQUIRE(step_pump_until(
        clock, mount, [&] { return mount.frames_seen('j') >= anchors + 1; }, std::chrono::milliseconds(3000)));
    step_pump_for(clock, mount, std::chrono::milliseconds(100));

    step_pumped(clock, mount,
                [&] { driver->pulse_guide(2, 5000); });  // East, in place on the tracking axis: ConformU's length
    REQUIRE(
        follow_until(clock, [&] { return mount.step_period(1) != sidereal_preset; }, std::chrono::milliseconds(2000)));
    REQUIRE(step_pump_until(
        clock, mount, [&] { return mount.step_period(1) == sidereal_preset; }, std::chrono::seconds(6)));
    follow_wall_clock(clock, std::chrono::milliseconds(100));
    const double ra_after_pulse = driver->get_right_ascension();

    // Past the cache lifetime: this read re-anchors on the axis counts. Virtual
    // time follows wall time from the read above, so the tracking axis and
    // the host LST move together between the two reads.
    follow_wall_clock(clock, std::chrono::milliseconds(2200));
    const double ra_reanchored = driver->get_right_ascension();
    const double jump_arcsec = (ra_reanchored - ra_after_pulse) * 15.0 * 3600.0;
    INFO("RA jump at the re-anchor: " << jump_arcsec << " arcsec");
    // Tracking holds RA still; a lost second of a 0.5x guide pulse is 7.5".
    CHECK(std::abs(jump_arcsec) < 2.0);
    step_pumped(clock, mount, [&] { driver->set_tracking(false); });
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - motion that starts outside a limit is not stopped",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    MotionLimits limits = floor_deg(kGuardAltitudeDeg + 5.0);  // the tube starts below it
    limits.meridian_limit_minutes = 10.0;
    mount.jump_axis_degrees(2, kGuardDecAxisDeg);
    auto driver = clocked_driver(mount, clock, limits);
    REQUIRE(driver->get_altitude() < kGuardAltitudeDeg + 5.0);

    // Further below the floor: recovery moves out of a limit must stay
    // possible, and so must any move that never crossed one.
    driver->move_axis(1, -kMaxMoveAxisRate);
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(2000)));
    step_pump_for(clock, mount, std::chrono::milliseconds(1500));
    CHECK(mount.axis_running(2));
    CHECK(driver->get_slewing());
    step_pumped(clock, mount, [&] { driver->move_axis(1, 0.0); });
    REQUIRE(step_pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(6)));

    // Already past the meridian limit when tracking starts.
    mount.jump_axis_degrees(1, 95.0);
    // The guard's baseline comes from the position cache, valid for 2 s after
    // the last poll: a jump inside that window is invisible to it and the
    // stale in-limit sample reads as a crossing once the guard polls. Only the
    // status poll runs here.
    step_pump_for(clock, mount, std::chrono::milliseconds(2200), 1);
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(1); }, std::chrono::milliseconds(2000)));
    step_pump_for(clock, mount, std::chrono::milliseconds(500));
    mount.jump_axis_degrees(1, 96.0);
    step_pump_for(clock, mount, std::chrono::milliseconds(4500));  // two 2 s polls
    CHECK(driver->get_tracking());
    CHECK(mount.axis_running(1));
    driver->set_connected(false);
}

// A guard body sleeps up to a whole poll before it sees its motion end, and
// a newer motion supersedes it in that window. The newer body must not take
// the finished motion's last sample as its baseline: here that sample is
// inside the meridian limit and tracking restarts past it, which reads as a
// crossing although nothing carried the axis across one while guarded.
TEST_CASE("SkyWatcher limits - a motion started from rest takes no baseline from the last one",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = clocked_driver(mount, clock, meridian_minutes(10.0));  // RA axis home: inside
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(1); }, std::chrono::milliseconds(2000)));
    REQUIRE(follow_until(
        clock, [&] { return sw::detail::limit_guard_bodies_running() == 1; }, std::chrono::milliseconds(2000)));
    // Just after one of the guard's 2 s polls, so the next one is far off:
    // the restart below lands while the old body still sleeps.
    const int anchors = mount.frames_seen('j');
    REQUIRE(step_pump_until(
        clock, mount, [&] { return mount.frames_seen('j') >= anchors + 1; }, std::chrono::milliseconds(3000)));
    step_pump_for(clock, mount, std::chrono::milliseconds(100));

    step_pumped(clock, mount, [&] { driver->set_tracking(false); });
    mount.jump_axis_degrees(1, 95.0);  // 20 min past the meridian
    step_status_poll(clock, mount);    // the status poll takes the jump into the model
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(1); }, std::chrono::milliseconds(2000)));
    step_pump_for(clock, mount, std::chrono::milliseconds(4500));  // two 2 s polls
    CHECK(driver->get_tracking());
    CHECK(mount.axis_running(1));
    driver->set_connected(false);
}

// The same window, closed by a MoveAxis instead of a Tracking restart.
TEST_CASE("SkyWatcher limits - a MoveAxis started from rest takes no baseline from tracking",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = clocked_driver(mount, clock, meridian_minutes(10.0));
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(1); }, std::chrono::milliseconds(2000)));
    REQUIRE(follow_until(
        clock, [&] { return sw::detail::limit_guard_bodies_running() == 1; }, std::chrono::milliseconds(2000)));
    const int anchors = mount.frames_seen('j');
    REQUIRE(step_pump_until(
        clock, mount, [&] { return mount.frames_seen('j') >= anchors + 1; }, std::chrono::milliseconds(3000)));
    step_pump_for(clock, mount, std::chrono::milliseconds(100));

    step_pumped(clock, mount, [&] { driver->set_tracking(false); });
    mount.jump_axis_degrees(1, 95.0);
    step_status_poll(clock, mount);
    driver->move_axis(1, -kMaxMoveAxisRate / 10.0);
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(2000)));
    step_pump_for(clock, mount, std::chrono::milliseconds(1000));  // four 250 ms polls
    CHECK(mount.axis_running(2));
    CHECK(driver->get_slewing());
    step_pumped(clock, mount, [&] { driver->move_axis(1, 0.0); });
    REQUIRE(step_pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(6)));
    driver->set_connected(false);
}

// Tracking on, then MoveAxis on the Dec axis across a floor 1.5 deg below the
// start, with every ":K" from here on ramping for `ramp_ms` (default 7 s): longer
// than the 5 s the tracking stop waits for the RA axis, so that stop always times out.
// Returns the Dec and RA stop counts at the moment the Dec axis started.
std::pair<int, int> start_guarded_move_with_slow_stops(FakeTaskClock& clock, FakeSkyWatcherMount& mount,
                                                       alpacacore::TelescopeDriver& driver, int ramp_ms = 7000) {
    step_pumped(clock, mount, [&] { driver.set_tracking(true); });
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(1); }, std::chrono::milliseconds(2000)));
    mount.set_stop_ramp_ms(ramp_ms);
    driver.move_axis(1, -kMaxMoveAxisRate);
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(2000)));
    return {mount.stop_count(2), mount.stop_count(1)};
}

TEST_CASE("SkyWatcher limits - a tracking stop that times out does not hold back the MoveAxis stop",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.jump_axis_degrees(2, kGuardDecAxisDeg);
    auto driver = clocked_driver(mount, clock, floor_deg(kGuardAltitudeDeg - 1.5));
    const auto [dec_stops, ra_stops] = start_guarded_move_with_slow_stops(clock, mount, *driver);
    static_cast<void>(ra_stops);

    // The floor is reached in about a second; the Dec stop must follow at
    // the next poll, not after the tracking stop's 5 s wait gives up.
    CHECK(step_pump_until(clock, mount, [&] { return mount.stop_count(2) > dec_stops; }, std::chrono::seconds(3)));
    mount.set_stop_ramp_ms(0);
    // The disconnect joins a guard body still in its tracking stop's 5 s wait: step that wait whenever the wire is
    // idle. The disconnect's caller is not the thread parked on the clock, so step_pumped() would follow wall time.
    std::atomic<bool> disconnected{false};
    std::thread disconnect([&] {
        driver->set_connected(false);
        disconnected = true;
    });
    const bool joined = step_pump_until(clock, mount, [&] { return disconnected.load(); }, std::chrono::seconds(30));
    alpacacore::test::join_or_abort(disconnect, [&] { return disconnected.load(); }, clock, kIdleStep);
    REQUIRE(joined);
}

// A MoveAxis start lands while the guard body sits inside its Dec stop (held in the stop slot's thread factory), so
// its next wanted stop, Tracking=false, finds the body superseded and is left to the current one. The order is
// signalled, not timed: the old body parks in the factory, the test supersedes it, the new body's thread is held
// back until the old one has ended, so a stop sent after the supersede can only be the old body's.
// Falsified by: run_limit_guard()'s stop lambda not checking ctx.stop_reason() before each stop (the old body then
// sends Tracking=false after the newer motion took over), or the current body not taking over the stops.
TEST_CASE("SkyWatcher limits - a guard body superseded inside its Dec stop leaves the rest to the current body",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.jump_axis_degrees(2, kGuardDecAxisDeg);
    auto driver = clocked_driver(mount, clock, floor_deg(kGuardAltitudeDeg - 1.5));
    start_guarded_move_with_slow_stops(clock, mount, *driver, 0);

    std::atomic<bool> held{false};
    std::promise<void> release_old;
    std::shared_future<void> old_released = release_old.get_future().share();
    std::atomic<bool> first{true};
    sw::seams_for_testing(*driver).move_axis_stop_spawn.set([&](std::function<void()> body) {
        if (first.exchange(false)) {  // the old body's Dec stop; later stops start at once
            held = true;
            REQUIRE(old_released.wait_for(std::chrono::seconds(30)) == std::future_status::ready);
        }
        return std::thread(std::move(body));
    });
    std::promise<void> release_new;
    std::shared_future<void> new_released = release_new.get_future().share();
    sw::seams_for_testing(*driver).limit_guard_spawn.set([new_released](std::function<void()> body) {
        return std::thread([new_released, body = std::move(body)] {
            new_released.wait();
            body();
        });
    });

    REQUIRE(pump_until(clock, mount, [&] { return held.load(); }, std::chrono::seconds(10)));
    // Supersedes the old body. This way the altitude goes on down: the other way carries the tube back above the floor
    // when the new body starts late, and it then rightly has nothing to stop.
    pumped(clock, mount, [&] { driver->move_axis(0, -kMaxMoveAxisRate / 10.0); });
    const int ra_stops = mount.stop_count(1);
    release_old.set_value();
    REQUIRE(pump_until(
        clock, mount, [&] { return sw::detail::limit_guard_bodies_running() == 0; }, std::chrono::seconds(10)));
    CHECK(mount.stop_count(1) == ra_stops);

    // The current body owns the stops and ends the whole motion.
    release_new.set_value();
    CHECK(pump_until(
        clock, mount, [&] { return !mount.axis_running(1) && !mount.axis_running(2); }, std::chrono::seconds(10)));
    // The hooks stay installed: the guard may still be starting a stop, and the disconnect joins it.
    pumped(clock, mount, [&] { driver->set_connected(false); });
}

TEST_CASE("SkyWatcher limits - a guard stop that fails is retried on the next poll",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.jump_axis_degrees(2, kGuardDecAxisDeg);
    auto driver = clocked_driver(mount, clock, floor_deg(kGuardAltitudeDeg - 1.5));
    const auto [dec_stops, ra_stops] = start_guarded_move_with_slow_stops(clock, mount, *driver, 60000);
    static_cast<void>(dec_stops);

    // The first tracking stop has reached the RA axis and will time out on
    // its 60 s ramp, far past the 12 s below. A stop sent from now on lands
    // at once, so only a retry can turn tracking off.
    REQUIRE(step_pump_until(clock, mount, [&] { return mount.stop_count(1) > ra_stops; }, std::chrono::seconds(4)));
    mount.set_stop_ramp_ms(0);
    CHECK(step_pump_until(clock, mount, [&] { return !driver->get_tracking(); }, std::chrono::seconds(12)));
    CHECK_FALSE(mount.axis_running(1));
    driver->set_connected(false);
}

// The guard stops Dec, then Tracking, then an RA jog. A client's own MoveAxis that lands while the body waits on
// the tracking stop supersedes it, and the body must leave the RA jog to the current body, which may own a MoveAxis
// started since the decision. The order is fixed by signals, not timing: the fake clock is frozen (nothing follows
// or pumps it) from the moment the tracking stop reaches the RA axis until the one 60 ms step below, and ":f" holds
// the RA axis running so no stop wait ends by itself. The old body is parked in its wait when the MoveAxis
// supersedes it and wakes only at that step; the current body is parked in its own tracking stop, so it has not
// reached the RA jog's stop when the old one decides whether to send it.
// Falsified by: removing the stop_reason() check in run_limit_guard's stop lambda; the old body then sends
// the RA jog a ":K" of its own.
TEST_CASE("SkyWatcher limits - a guard body superseded in its tracking stop sends no RA stop",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.jump_axis_degrees(2, kGuardDecAxisDeg);
    auto driver = clocked_driver(mount, clock, floor_deg(kGuardAltitudeDeg - 1.5));
    pumped(clock, mount, [&] { driver->set_tracking(true); });
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(1); }, std::chrono::milliseconds(2000)));
    driver->move_axis(0, kMaxMoveAxisRate / 10.0);  // an RA jog over tracking: the guard owes it a stop too
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(1); }, std::chrono::milliseconds(2000)));
    mount.set_stop_ramp_ms(60000);
    driver->move_axis(1, -kMaxMoveAxisRate);
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(2000)));
    const int ra_stops = mount.stop_count(1);

    // The floor is crossed: Dec is stopped, and the tracking stop is now waiting on the RA axis' 60 s ramp.
    REQUIRE(follow_until(clock, [&] { return mount.stop_count(1) > ra_stops; }, std::chrono::milliseconds(5000)));
    const int stops_before_new = mount.stop_count(1);

    // The clock stands still from here. A Dec jog (its ":K" lands at once with no ramp) supersedes the body.
    // The position still reads below the floor, so the new body crosses too: it stops Dec and sends tracking
    // one ":K", then waits on the held RA axis, short of the RA jog's stop.
    mount.set_stop_ramp_ms(0);
    mount.hold_running(1, true);
    driver->move_axis(1, kMaxMoveAxisRate / 10.0);
    const auto wait_real = [](const std::function<bool()>& done) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (!done() && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return done();
    };
    REQUIRE(wait_real([&] { return mount.stop_count(1) > stops_before_new; }));

    // One step past the tracking stop's 50 ms poll wakes the old body, whose claim on the RA axis is lost; the
    // new body's 250 ms poll is not due.
    clock.advance(std::chrono::milliseconds(60));
    REQUIRE(wait_real([] { return sw::detail::limit_guard_bodies_running() == 1; }));
    CHECK(mount.stop_count(1) == stops_before_new + 1);
    mount.hold_running(1, false);
    pumped(clock, mount, [&] { driver->set_connected(false); });
}

// The guard's order (Dec MoveAxis stop, then Tracking=false), driven by hand:
// the Dec stop task lands while the tracking stop still waits on a slow RA
// ramp, and must not restore the DeclinationRate offset into that wait.
TEST_CASE("SkyWatcher limits - a MoveAxis Dec stop does not restore the Dec rate into a tracking stop",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = clocked_driver(mount, clock);
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });
    step_pumped(clock, mount, [&] { driver->set_declination_rate(30.0); });
    REQUIRE(follow_until(
        clock, [&] { return mount.axis_running(1) && mount.axis_running(2); }, std::chrono::milliseconds(2000)));
    driver->move_axis(1, -kMaxMoveAxisRate);
    REQUIRE(driver->get_slewing());

    mount.set_stop_ramp_ms(300);  // the Dec stop lands first ...
    step_pumped(clock, mount, [&] { driver->move_axis(1, 0.0); });
    mount.set_stop_ramp_ms(2000);  // ... inside the RA stop-wait
    CHECK_NOTHROW(step_pumped(clock, mount, [&] { driver->set_tracking(false); }));
    CHECK_FALSE(driver->get_tracking());
    mount.set_stop_ramp_ms(0);
    CHECK(step_pump_until(clock, mount, [&] { return !mount.axis_running(2); }, std::chrono::seconds(3)));
    step_pump_for(clock, mount, std::chrono::milliseconds(300));
    CHECK_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}

// A position getter fills the cache while an axis still ramps down after
// MoveAxis(axis, 0); the mount coasts past the floor, then the stop completes
// inside the cache lifetime. The next MoveAxis from rest must seed its guard
// baseline from the board, not from that pre-coast cache: a reverse move that
// drives back inside would otherwise read the outside first sample as a
// crossing and stop itself.
TEST_CASE("SkyWatcher limits - a reverse MoveAxis after a stop does not seed from a mid-ramp cache",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.jump_axis_degrees(2, kGuardDecAxisDeg);
    auto driver = clocked_driver(mount, clock, floor_deg(kGuardAltitudeDeg - 1.5));
    REQUIRE(std::abs(driver->get_altitude() - kGuardAltitudeDeg) < 0.2);

    mount.set_stop_ramp_ms(800);
    driver->move_axis(1, -kMaxMoveAxisRate / 10.0);
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(2000)));
    step_pumped(clock, mount, [&] { driver->move_axis(1, 0.0); });
    REQUIRE(driver->get_slewing());
    REQUIRE(std::abs(driver->get_altitude() - kGuardAltitudeDeg) < 0.5);  // fills the cache mid-ramp

    // The status poll fills the position cache mid-ramp, then samples nothing until the reverse MoveAxis, so only
    // the stop's own invalidation keeps the seed off that cache. The coast lands while the stop still ramps, as on
    // a real mount: a jump after the stop let a poll between the two refill the cache before the coast (#3745).
    step_status_poll(clock, mount);
    REQUIRE(driver->get_slewing());
    sw::set_status_poll_paused_for_testing(*driver, true);
    mount.jump_axis_degrees(2, kGuardDecAxisDeg + 10.0);  // coasts about 4 deg past the floor
    mount.set_stop_ramp_ms(0);
    REQUIRE(step_pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(3)));

    driver->move_axis(1, kMaxMoveAxisRate / 10.0);  // back inside
    sw::set_status_poll_paused_for_testing(*driver, false);
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(2000)));
    step_pump_for(clock, mount, std::chrono::milliseconds(1000));  // four 250 ms polls
    CHECK(mount.axis_running(2));
    CHECK(driver->get_slewing());
    step_pumped(clock, mount, [&] { driver->move_axis(1, 0.0); });
    REQUIRE(step_pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(6)));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - with no limit set the guard never starts", "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = clocked_driver(mount, clock);
    const auto started = sw::detail::limit_guard_bodies_started();

    driver->move_axis(1, -kMaxMoveAxisRate);
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });
    step_pump_for(clock, mount, std::chrono::milliseconds(600));
    CHECK(sw::detail::limit_guard_bodies_started() == started);
    CHECK(sw::detail::limit_guard_bodies_running() == 0);
    step_pumped(clock, mount, [&] { driver->move_axis(1, 0.0); });
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher limits - disconnect during a guarded MoveAxis joins the guard",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    // Far below anything the axis reaches: the guard runs but never fires.
    auto driver = clocked_driver(mount, clock, floor_deg(-80.0));
    driver->move_axis(0, kMaxMoveAxisRate);
    REQUIRE(follow_until(
        clock, [&] { return sw::detail::limit_guard_bodies_running() == 1; }, std::chrono::milliseconds(2000)));

    step_pumped(clock, mount, [&] { driver->set_connected(false); });
    // Joined, not merely asked to stop: the body sleeps 250 ms between
    // polls, so a disconnect that only flagged it would return first.
    CHECK(sw::detail::limit_guard_bodies_running() == 0);
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(driver->get_connected());
    driver.reset();
    CHECK(sw::detail::limit_guard_bodies_running() == 0);
}

TEST_CASE("SkyWatcher tracking guard - all four equatorial slews are refused while Tracking is false",
          "[skywatcher][telescope][tracking-guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = clocked_driver(mount, clock);
    REQUIRE_FALSE(driver->get_tracking());
    const double ra = near_pole_ra(*driver);
    const auto before = MotionFrames::snapshot(mount);

    // Argument validation comes first: a bad Dec is InvalidValue even with Tracking off.
    require_alpaca_error([&] { step_pumped(clock, mount, [&] { driver->slew_to_coordinates(ra, 95.0); }); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->slew_to_coordinates_async(ra, 95.0); }, alpacacore::AlpacaError::InvalidValue);

    require_alpaca_error([&] { step_pumped(clock, mount, [&] { driver->slew_to_coordinates(ra, kNearPoleDec); }); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->slew_to_coordinates_async(ra, kNearPoleDec); },
                         alpacacore::AlpacaError::InvalidOperation);
    driver->set_target_right_ascension(ra);
    driver->set_target_declination(kNearPoleDec);
    require_alpaca_error([&] { step_pumped(clock, mount, [&] { driver->slew_to_target(); }); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->slew_to_target_async(); }, alpacacore::AlpacaError::InvalidOperation);

    // The async forms return at once, so give a wrongly started task time to show itself.
    step_pump_for(clock, mount, std::chrono::milliseconds(500));
    CHECK(MotionFrames::snapshot(mount) == before);
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_slewing());

    // With Tracking on the same call goes through.
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });
    driver->slew_to_coordinates_async(ra, kNearPoleDec);
    CHECK(driver->get_slewing());
    REQUIRE(step_pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(30)));
    driver->set_connected(false);
}

// The duty worker's stop and restart are serialised: Tracking=true that lands while another setter is
// joining the duty body must wait for that join, not have its start() refused (#1713). A refusal threw out
// of set_tracking() before start_limit_guard(), so the mount tracked with no limit guard.
TEST_CASE("SkyWatcher limits - Tracking on during a duty worker join still starts the guard",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = clocked_driver(mount, clock, floor_deg(-80.0));
    pumped(clock, mount, [&] { driver->set_tracking(true); });
    pumped(clock, mount, [&] { driver->set_declination_rate(0.1); });  // below the slow-mode floor: duty worker
    REQUIRE(follow_until(
        clock, [&] { return sw::detail::limit_guard_bodies_running() == 1; }, std::chrono::milliseconds(2000)));

    std::atomic<bool> in_hook{false};
    std::atomic<bool> release{false};
    std::atomic<bool> a_done{false};
    std::atomic<bool> b_done{false};
    std::atomic<bool> b_threw{false};
    std::thread a_thread;
    std::thread b_thread;
    struct Cleanup {
        std::atomic<bool>& release;
        std::thread& a;
        std::thread& b;
        ~Cleanup() {
            release = true;
            if (a.joinable()) {
                a.join();
            }
            if (b.joinable()) {
                b.join();
            }
        }
    } cleanup{release, a_thread, b_thread};

    // Holds the duty body just before its safety stop, bounded in real time so a lost release cannot hang.
    sw::seams_for_testing(*driver).duty_before_exit_stop.set([&] {
        in_hook = true;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
        while (!release.load() && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    });
    // A: a rate write stops the worker and joins it; the join waits on the held body.
    a_thread = std::thread([&] {
        try {
            driver->set_declination_rate(0.12);
        } catch (...) {  // NOLINT(bugprone-empty-catch): only the join order is tested
        }
        a_done = true;
    });
    REQUIRE(follow_until(clock, [&] { return in_hook.load(); }, std::chrono::milliseconds(3000)));

    // Tracking off, then on again: the on is what starts the worker and the guard.
    pumped(clock, mount, [&] { driver->set_tracking(false); });
    REQUIRE(follow_until(
        clock, [&] { return sw::detail::limit_guard_bodies_running() == 0; }, std::chrono::milliseconds(8000)));
    b_thread = std::thread([&] {
        try {
            driver->set_tracking(true);
        } catch (...) {
            b_threw = true;
        }
        b_done = true;
    });
    follow_wall_clock(clock, std::chrono::milliseconds(300));  // B reaches the worker restart while A joins

    release = true;
    CHECK(pump_until(clock, mount, [&] { return a_done.load() && b_done.load(); }, std::chrono::seconds(20)));
    if (a_thread.joinable() && a_done.load()) {
        a_thread.join();
    }
    if (b_thread.joinable() && b_done.load()) {
        b_thread.join();
    }
    CHECK_FALSE(b_threw.load());
    CHECK(driver->get_tracking());
    CHECK(follow_until(
        clock, [&] { return sw::detail::limit_guard_bodies_running() == 1; }, std::chrono::milliseconds(2000)));
    sw::seams_for_testing(*driver).duty_before_exit_stop.set(nullptr);
    driver->set_connected(false);
}

// #3371: a jog on RA supersedes the guard body inside the last stop it owes, after that stop has gone out. The position
// of the crossing is then no baseline for the body that guards the new jog: it would read as a start below the floor.
// Falsified by: skywatcher_telescope_driver.cpp run_limit_guard() dropping `ctx.stop_reason() == None &&` where the
// stops have landed, (a jog that starts as the guard stops the mount runs on below the floor).
TEST_CASE("SkyWatcher limits - a guard body superseded in its last stop leaves the baseline to the new jog's guard",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.jump_axis_degrees(2, kGuardDecAxisDeg);
    alpacacore::test::Latch dec_stop;
    alpacacore::test::Latch new_guard;
    auto driver = clocked_driver(mount, clock, floor_deg(kGuardAltitudeDeg - 1.5));
    const alpacacore::test::ReleaseLatchOnExit release_stop{dec_stop};
    const alpacacore::test::ReleaseLatchOnExit release_guard{new_guard};
    driver->move_axis(1, -kMaxMoveAxisRate);
    std::atomic<bool> held{false};
    sw::seams_for_testing(*driver).move_axis_stop_spawn.set([&](std::function<void()> body) {
        if (!held.exchange(true)) dec_stop.block();  // on the guard's own thread, its ":K2" sent
        return std::thread(std::move(body));
    });
    sw::seams_for_testing(*driver).limit_guard_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            new_guard.block();
            body();
        });
    });
    REQUIRE(pump_until(clock, mount, [&] { return held.load(); }, std::chrono::seconds(10)));
    driver->move_axis(0, -kMaxMoveAxisRate / 10.0);  // further down: see the Dec-stop case above
    REQUIRE(mount.axis_running(1));
    dec_stop.release();
    REQUIRE(pump_until(
        clock, mount, [&] { return sw::detail::limit_guard_bodies_running() == 0; }, std::chrono::seconds(10)));
    new_guard.release();
    CHECK(pump_until(clock, mount, [&] { return !mount.axis_running(1); }, std::chrono::seconds(10)));
    // The hooks stay installed: the guard may still be starting a stop, and the disconnect joins it.
    pumped(clock, mount, [&] { driver->set_connected(false); });
}

// #3371: a MoveAxis accepted after a disconnect joined the guard starts a guard body that the disconnect does not join.
// That body finds the connection closed and ends.
// Falsified by: skywatcher_telescope_driver.cpp run_limit_guard() without its `!connected_ || (!manual && !tracking_)`
// return, (a guard polls on for a mount the client has disconnected).
TEST_CASE("SkyWatcher limits - a guard body that starts after the disconnect closed ends at once",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.jump_axis_degrees(2, kGuardDecAxisDeg);
    alpacacore::test::Latch guard;
    std::promise<void> guard_ended;
    auto driver = clocked_driver(mount, clock, floor_deg(kGuardAltitudeDeg - 1.5));
    const alpacacore::test::ReleaseLatchOnExit release_guard{guard};
    sw::seams_for_testing(*driver).limit_guard_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            guard.block();
            body();
            guard_ended.set_value();
        });
    });
    bool jogged = false;
    sw::seams_for_testing(*driver).slots_joined.set([&] {
        driver->move_axis(1, kMaxMoveAxisRate / 10.0);
        jogged = mount.axis_running(2);
    });
    driver->set_connected(false);
    sw::seams_for_testing(*driver).slots_joined.set({});
    REQUIRE(jogged);
    CHECK_FALSE(mount.axis_running(2));
    const int frames = mount.frames_seen();
    auto ended = guard_ended.get_future();
    guard.release();
    CHECK(ended.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    CHECK(mount.frames_seen() == frames);
}

// #3371: a Disconnect that lands during the guard's own position read ends the guard there. The read shows the floor
// crossed, but the stop is the Disconnect's.
// Falsified by: skywatcher_telescope_driver.cpp run_limit_guard() dropping `&& ctx.stop_reason() != Cancelled` (the log
// reports a limit stop for a motion that the Disconnect ended).
TEST_CASE("SkyWatcher limits - a guard cancelled during its position read reports no limit stop",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.jump_axis_degrees(2, kGuardDecAxisDeg);
    alpacacore::test::Latch reply;
    std::atomic<bool> armed{false};
    std::atomic<int> limit_stops{0};
    const alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Warn,
                                            [&](alpacacore::logging::LogLevel, std::string_view line) {
                                                if (line.find("Minimum altitude limit") != std::string_view::npos)
                                                    ++limit_stops;
                                            });
    const alpacacore::test::MotionWorker guard;
    auto driver = clocked_driver(mount, clock, floor_deg(kGuardAltitudeDeg - 1.5));
    const alpacacore::test::ReleaseLatchOnExit release{reply};
    sw::set_status_poll_paused_for_testing(*driver, true);  // the guard then reads the position itself
    sw::seams_for_testing(*driver).limit_guard_spawn.set(guard.spawn());
    const auto no_body = [&](std::function<void()>) { return clock.spawn_without_body(); };
    sw::seams_for_testing(*driver).rate_verify_spawn.set(no_body);  // the guard's replies are the only ones held
    sw::seams_for_testing(*driver).move_axis_cap_spawn.set(no_body);
    driver->move_axis(1, -0.01);
    REQUIRE(guard.parked(clock));
    mount.jump_axis_degrees(2, kGuardDecAxisDeg + 10.0);  // below the floor
    mount.set_reply_hook([&] {
        if (armed.exchange(false)) reply.block();
    });
    armed = true;
    REQUIRE(alpacacore::test::wait_until(
        [&] {
            if (!armed) return true;
            if (clock.wait_for_waiter_thread(guard.state->id.load(), std::chrono::milliseconds(50)) && armed) {
                clock.advance(std::chrono::milliseconds(250));
            }
            return !armed;
        },
        std::chrono::seconds(10)));
    REQUIRE(reply.wait_entered());
    auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
    const bool cancelled = alpacacore::test::wait_until([&] { return !sw::limit_guard_live_for_testing(*driver); },
                                                        std::chrono::seconds(5));
    reply.release();
    CHECK_NOTHROW(disconnect.get());
    mount.set_reply_hook({});
    CHECK(cancelled);
    CHECK(limit_stops == 0);
    CHECK_FALSE(mount.axis_running(2));
}

// #3371: Park is exempt from the limits from the moment it is accepted, also before its GOTO goes out: the guard of the
// tracking that still runs then drops its baseline and stops nothing.
// Falsified by: skywatcher_telescope_driver.cpp run_limit_guard() without `parking_ ||` and `slewing_cached_ ||`, (the
// guard turns Tracking off below the floor and logs a limit stop during the park).
TEST_CASE("SkyWatcher limits - a guard poll between Park and its GOTO stops nothing",
          "[skywatcher][telescope][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.jump_axis_degrees(2, kGuardDecAxisDeg);
    alpacacore::test::Latch park_body;
    std::atomic<int> limit_stops{0};
    const alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Warn,
                                            [&](alpacacore::logging::LogLevel, std::string_view line) {
                                                if (line.find("Minimum altitude limit") != std::string_view::npos)
                                                    ++limit_stops;
                                            });
    const alpacacore::test::MotionWorker guard;
    auto driver = clocked_driver(mount, clock, floor_deg(kGuardAltitudeDeg - 1.5));
    const alpacacore::test::ReleaseLatchOnExit release{park_body};
    sw::set_status_poll_paused_for_testing(*driver, true);  // the guard then reads the position itself
    sw::seams_for_testing(*driver).limit_guard_spawn.set(guard.spawn());
    sw::seams_for_testing(*driver).slew_spawn.set(alpacacore::test::spawn_held_by(park_body));
    step_pumped(clock, mount, [&] { driver->set_tracking(true); });
    REQUIRE(guard.parked(clock));  // its first sample is inside the floor
    driver->park();
    REQUIRE(park_body.wait_entered());
    mount.jump_axis_degrees(2, kGuardDecAxisDeg + 10.0);  // below the floor
    for (int poll = 0; poll < 2; ++poll) {
        REQUIRE(guard.parked(clock));
        clock.advance(std::chrono::milliseconds(2000));
        REQUIRE(clock.wait_for_thread_settled(guard.state->id.load(), std::chrono::seconds(5)));
    }
    CHECK(limit_stops == 0);
    CHECK(driver->get_tracking());
    park_body.release();
    step_pumped(clock, mount, [&] { driver->set_connected(false); });
}
