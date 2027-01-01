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

// Hardware-free coverage of the SkyWatcher driver's async state machines
// (issue #213): the driver connects through its REAL protocol wrapper and UDP
// transport to FakeSkyWatcherMount (the `[eqm35]` cases: through the pty
// transport to FakeSkyWatcherSerialBoard at 115200, open-astro#604), a
// motor-controller simulator with a continuous axis model, so slew dispatch + landing refinement, the
// Park/FindHome tasks, pulse-guide timers, and MoveAxis stop tasks all run
// end-to-end exactly as they do against the Wave 100i.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/host_clock.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/lock_gate.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/vendor/skywatcher/skywatcher_protocol_wrapper.h>
#include <alpacacore/vendor/skywatcher/skywatcher_telescope_driver.h>
#include <netinet/in.h>
#include <sys/resource.h>
#include <sys/socket.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_skywatcher_mount.h"
#include "fake_skywatcher_serial_board.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"
#include "skywatcher_fake_clock.h"

namespace {
using alpacacore::test::require_alpaca_error;
// open-astro#395: pins the host-discipline probe for one case and restores
// the real adjtimex read afterwards, whatever the case does.
struct ProbeGuard {
    explicit ProbeGuard(bool disciplined) {
        alpacacore::vendor::skywatcher::detail::set_host_synchronized_probe([disciplined] { return disciplined; });
    }
    explicit ProbeGuard(std::function<bool()> probe, std::chrono::milliseconds resample_interval)
        : previous_interval_(alpacacore::vendor::skywatcher::detail::host_discipline_resample_interval()) {
        alpacacore::vendor::skywatcher::detail::set_host_synchronized_probe(std::move(probe));
        alpacacore::vendor::skywatcher::detail::set_host_discipline_resample_interval(resample_interval);
    }
    ~ProbeGuard() {
        // Restore the interval BEFORE the probe: from here on nothing may
        // call the lambda this guard installed, whatever it captured.
        alpacacore::vendor::skywatcher::detail::set_host_discipline_resample_interval(previous_interval_);
        alpacacore::vendor::skywatcher::detail::set_host_synchronized_probe(nullptr);
    }
    std::chrono::milliseconds previous_interval_{30000};
};
// Parks the pulse task at a test hook (the restore hook or the release hook,
// named by the setter passed in) until release(). The destructor releases the
// parked task and then clears the process-wide hook, whatever the case does (a
// failed REQUIRE included), so no later case can call into a hook that
// captured this case's locals. The state is shared so a task still inside its
// copy of the hook never touches a dead stack frame.
class ParkedPulseHook {
public:
    using Install = void (*)(std::function<void()>);
    explicit ParkedPulseHook(Install install) : install_(install), state_(std::make_shared<State>()) {
        install_([state = state_] {
            std::unique_lock<std::mutex> lock(state->m);
            state->parked = true;
            state->cv.notify_all();
            state->cv.wait_for(lock, std::chrono::seconds(15), [&] { return state->released; });
        });
    }
    ParkedPulseHook(const ParkedPulseHook&) = delete;
    ParkedPulseHook& operator=(const ParkedPulseHook&) = delete;
    ~ParkedPulseHook() {
        release();
        install_(nullptr);
    }
    bool wait_parked(std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(state_->m);
        return state_->cv.wait_for(lock, timeout, [&] { return state_->parked; });
    }
    bool parked() { return wait_parked(std::chrono::milliseconds(0)); }
    void release() {
        {
            std::lock_guard<std::mutex> lock(state_->m);
            state_->released = true;
        }
        state_->cv.notify_all();
    }

private:
    struct State {
        std::mutex m;
        std::condition_variable cv;
        bool parked = false;
        bool released = false;
    };
    Install install_;
    std::shared_ptr<State> state_;
};
}  // namespace

namespace sw = alpacacore::vendor::skywatcher;
using alpacacore::test::FakeMountProfile;
using alpacacore::test::FakeSkyWatcherMount;
using alpacacore::test::FakeSkyWatcherSerialBoard;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::skywatcher_clock::follow_until;
using alpacacore::test::skywatcher_clock::follow_wall_clock;
using alpacacore::test::skywatcher_clock::pump_until;

namespace {

sw::ConnectionInfo endpoint(const FakeSkyWatcherMount& mount) {
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.udp_port = mount.port();
    info.response_timeout_ms = 250;
    return info;
}

// The EQM-35 Pro's PL2303 runs at 115200. answer_only_at_baud() makes the fake
// deaf at any other rate, so the driver's configured rate is what the cases
// pin (open-astro#604).
sw::ConnectionInfo endpoint(FakeSkyWatcherSerialBoard& board) {
    board.answer_only_at_baud(115200);
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Serial;
    info.port_path = board.slave_path();
    info.baud_rate = 115200;
    info.response_timeout_ms = 250;
    return info;
}

std::unique_ptr<alpacacore::TelescopeDriver> connected_driver(FakeSkyWatcherSerialBoard& board) {
    auto driver = sw::create_skywatcher_telescope(0, endpoint(board), 51.477833, -0.0015, 42.0);
    driver->set_connected(true);
    return driver;
}

std::unique_ptr<alpacacore::TelescopeDriver> connected_driver(const FakeSkyWatcherMount& mount) {
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 51.477833, -0.0015, 42.0);
    driver->set_connected(true);
    return driver;
}

using alpacacore::test::wait_until;
using namespace std::chrono_literals;

// ── Fake-clock cases (open-astro#743, decision 0005) ────────────────────
//
// One FakeTaskClock is shared by the mount and the driver: the mount
// integrates its axes on it, and the driver's task waits (pulse hold, pulse
// and setter rate-verify, MoveAxis stop poll, duty tick) and the deadlines
// those loops read park on it. A case then moves time with advance() and
// never sleeps for a driver timer. Connect, board I/O and the reads that the
// dead-reckoning pointing model stamps from the host clock stay in real time,
// which is what the real-time wait_until() above remains for.

// Real-time bound on every rendezvous with a driver thread: how long a task
// may take between its board I/O and its next wait on the clock. A rendezvous
// that misses it is this slice's RED reason: the driver's task waits are not
// on the injected clock, so nothing ever parks on it.
constexpr auto kRendezvous = std::chrono::milliseconds(2000);
// A connected driver keeps its status poll (decision 0010) parked on the clock
// between polls: one waiter that is always there, counted before any task a
// case is waiting for.
constexpr std::size_t kPollerWaiter = 1;
constexpr auto kClockStep = std::chrono::milliseconds(50);

std::unique_ptr<alpacacore::TelescopeDriver> connected_driver(const FakeSkyWatcherMount& mount, FakeTaskClock& clock,
                                                              double site_latitude_deg = 51.477833,
                                                              double site_longitude_deg = -0.0015,
                                                              double site_elevation_m = 42.0) {
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), site_latitude_deg, site_longitude_deg,
                                                  site_elevation_m, {}, {}, clock);
    driver->set_connected(true);
    return driver;
}

std::unique_ptr<alpacacore::TelescopeDriver> connected_driver(FakeSkyWatcherSerialBoard& board, FakeTaskClock& clock,
                                                              double site_latitude_deg = 51.477833,
                                                              double site_longitude_deg = -0.0015,
                                                              double site_elevation_m = 42.0) {
    auto driver = sw::create_skywatcher_telescope(0, endpoint(board), site_latitude_deg, site_longitude_deg,
                                                  site_elevation_m, {}, {}, clock);
    driver->set_connected(true);
    return driver;
}

// One step of virtual time, taken only once a driver thread is parked on the
// clock (false when none is within kRendezvous). After the step, waits until
// every task it woke has parked again or finished (false when one has not
// within kRendezvous): a task caught between two waits by the next advance()
// would stamp its next deadline from a later now than the mount saw, and the
// mount's motion is what the cases measure.
bool step_clock(FakeTaskClock& clock, std::chrono::milliseconds step) {
    if (!clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous)) {
        return false;
    }
    clock.advance(step);
    return clock.wait_for_woken_settled(kRendezvous);
}

// Moves virtual time forward by `total` through step_clock(); false when a
// step found no driver thread parked on the clock.
bool advance_through(FakeTaskClock& clock, std::chrono::milliseconds total,
                     std::chrono::milliseconds step = kClockStep) {
    for (std::chrono::milliseconds done{0}; done < total; done += step) {
        if (!step_clock(clock, std::min(step, total - done))) {
            return false;
        }
    }
    return true;
}

// Moves virtual time forward in steps until pred() holds; false when `budget`
// of virtual time passes first, or when a step finds no driver thread parked
// on the clock and pred() has not turned true meanwhile (the RED reason).
bool run_clock_until(FakeTaskClock& clock, const std::function<bool()>& pred, std::chrono::milliseconds budget) {
    for (std::chrono::milliseconds done{0}; done < budget; done += kClockStep) {
        // Rendezvous: a parked waiter, or the predicate turning true while
        // the thread the last step woke is still reacting in real time.
        const auto give_up = std::chrono::steady_clock::now() + kRendezvous;
        while (!clock.wait_for_waiters(kPollerWaiter + 1, std::chrono::milliseconds(20))) {
            if (pred()) {
                return true;
            }
            if (std::chrono::steady_clock::now() >= give_up) {
                return pred();
            }
        }
        if (pred()) {
            return true;
        }
        if (!step_clock(clock, kClockStep)) {
            return pred();
        }
    }
    // The last step's waiter may still be reacting.
    return wait_until(pred, 200ms);
}

// Moves virtual time forward by `total` for a case with no driver thread
// parked on the clock (the mount's motion is what it measures). Each step
// waits for whatever it woke to settle.
void elapse(FakeTaskClock& clock, std::chrono::milliseconds total, std::chrono::milliseconds step = kClockStep) {
    for (std::chrono::milliseconds done{0}; done < total; done += step) {
        clock.advance(std::min(step, total - done));
        clock.wait_for_woken_settled(kRendezvous);
    }
}

// Runs a driver call that blocks on the clock itself (a stop-confirm poll,
// a slew-complete wait) on a worker thread, and advances virtual time from the
// test thread until it returns; false when it has not returned within
// `budget` of virtual time. The call needs a real thread: it holds the test
// thread until the clock moves.
bool call_on_clock(FakeTaskClock& clock, const std::function<void()>& call, std::chrono::milliseconds budget) {
    std::atomic<bool> finished{false};
    std::thread worker([&] {
        call();
        finished = true;
    });
    bool ok = true;
    for (std::chrono::milliseconds done{0}; !finished.load() && done < budget; done += kClockStep) {
        if (clock.wait_for_waiters(kPollerWaiter + 1, std::chrono::milliseconds(20))) {
            clock.advance(kClockStep);
            clock.wait_for_woken_settled(kRendezvous);  // the call reacts before the next step
        }
    }
    ok = wait_until([&] { return finished.load(); }, 2s);
    worker.join();
    return ok;
}

// std::async() for a driver call that blocks on the clock and that the case then steps to its end: returns once the
// call waits on the clock or has returned, and fails the case when neither happens.
template <typename Fn>
auto async_on_clock(FakeTaskClock& clock, Fn fn) {
    std::promise<std::thread::id> id;
    auto started = id.get_future();
    auto call = std::async(std::launch::async, [&id, fn = std::move(fn)]() mutable {
        id.set_value(std::this_thread::get_id());
        return fn();
    });
    const auto caller = started.get();
    CHECK(wait_until(
        [&] {
            return call.wait_for(0s) == std::future_status::ready ||
                   clock.wait_for_waiter_thread(caller, std::chrono::milliseconds(0));
        },
        10s));
    return call;
}

// Runs a driver call that may block on the clock to its end. Unlike call_on_clock(), no step is spent before the call
// itself waits on the clock, so another parked thread (a MoveAxis time limit, a duty worker) cannot use up the budget.
template <typename Fn>
void finish_on_clock(FakeTaskClock& clock, Fn fn) {
    auto call = async_on_clock(clock, std::move(fn));
    const auto ready = [&call] { return call.wait_for(0s) == std::future_status::ready; };
    CHECK(run_clock_until(clock, ready, 20000ms));
    REQUIRE(clock.drain_until(ready, kClockStep, 20s));  // no hang in the future's destructor when it failed
    call.get();
}

// RA runs in a burst, and the duty worker waits on the clock beside the status poll.
void require_ra_burst(FakeTaskClock& clock, FakeSkyWatcherMount& mount) {
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 5s));
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));
}

}  // namespace

TEST_CASE("SkyWatcher async - connect and live reads through the fake mount", "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    REQUIRE(driver->get_connected());
    // At count home the pointing model reports the pole.
    REQUIRE(std::abs(driver->get_declination() - 90.0) < 0.1);
    REQUIRE_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - async slew lifecycle lands on target and restores tracking", "[skywatcher][async]") {
    FakeTaskClock clock;  // the mount runs on it; the driver stays on the wall clock
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);

    double lst = driver->get_sidereal_time();
    double target_ra = std::fmod(lst - 2.0 + 24.0, 24.0);
    driver->slew_to_coordinates_async(target_ra, 40.0);
    REQUIRE(driver->get_slewing());

    REQUIRE(pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(30)));
    // Landed within the refinement deadband (plus a small read margin).
    REQUIRE(std::abs(driver->get_declination() - 40.0) < 0.05);
    double ra_err_arcsec = std::abs(driver->get_right_ascension() - target_ra) * 3600.0 * 15.0;
    REQUIRE(ra_err_arcsec < 30.0);
    REQUIRE(driver->get_tracking());
    driver->set_connected(false);
}

// open-astro#1019: shared by the northern and southern cases below. The
// lead's sign follows the hemisphere (landing_lead_seconds_locked()), so
// each hemisphere needs its own case: the pointing tests judge a landing to
// 36 s of RA and cannot see a lead read with the wrong sign.
static void check_ahead_landing_held(double site_latitude, double site_longitude, double site_elevation) {
    // EQM-35 Pro geometry: its gotos cost far less than the 0.5-2.5 s the
    // overhead estimate allows, so every goto lands ahead of the sky. Before
    // #1019 the first slew re-goto'd twice (6 ":S" writes) and every landing
    // restarted tracking 6-18" of RA west of the target; the error never
    // fell below 6" however many slews warmed the estimates.
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro());
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), site_latitude, site_longitude, site_elevation);
    driver->set_connected(true);
    driver->set_tracking(true);

    // ConformU scores a slew by RA difference in arcseconds of RA, with no
    // cos(Dec) (RaDifferenceInArcSeconds).
    auto ra_error_arcsec = [](double actual_ra, double target_ra) {
        return (std::fmod(actual_ra - target_ra + 36.0, 24.0) - 12.0) * 15.0 * 3600.0;
    };
    struct Leg {
        double hour_angle;
        double declination;
    };
    // TelescopeSyncTest's start position, then TelescopeSlewTest's
    // SlewToTargetAsync target (ConformU TelescopeTester.cs).
    // Mirrored below the equator, as ConformU picks them by hemisphere.
    const double north = site_latitude >= 0.0 ? 1.0 : -1.0;
    const Leg legs[] = {{3.0, north * (90.0 - (180.0 - std::abs(site_latitude)) * 0.5)}, {4.0, north * 4.0}};
    auto slew = [&](const Leg& leg, int& goto_target_writes) {
        const double target_ra = std::fmod(driver->get_sidereal_time() - leg.hour_angle + 48.0, 24.0);
        const int writes_before = mount.frames_seen('S');
        driver->set_target_right_ascension(target_ra);
        driver->set_target_declination(leg.declination);
        driver->slew_to_target_async();
        REQUIRE(wait_until([&] { return !driver->get_slewing(); }, 60s));
        REQUIRE(driver->get_tracking());
        goto_target_writes = mount.frames_seen('S') - writes_before;
        // Tracking holds whatever offset the restart left, so a read shortly
        // after Slewing clears is the error ConformU reports.
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        return ra_error_arcsec(driver->get_right_ascension(), target_ra);
    };

    // The first slew lands ahead by the full initial overhead estimate: it
    // is held, so it takes one goto (an RA and a Dec ":S"), not three.
    int writes = 0;
    slew(legs[0], writes);
    CHECK(writes == 2);
    slew(legs[1], writes);

    // With one slew behind it the restart-latency estimate has measured this
    // board, and the hold leaves no lead for tracking to keep.
    for (const Leg& leg : legs) {
        const double err = slew(leg, writes);
        INFO("HA " << leg.hour_angle << " h, Dec " << leg.declination << ": RA error " << err << " arcsec, " << writes
                   << " :S writes");
        CHECK(std::abs(err) <= 4.0);
        CHECK(std::abs(driver->get_declination() - leg.declination) * 3600.0 <= 8.0);
    }
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - an ahead landing is held for the sky, not re-goto'd or left ahead (#1019)",
          "[skywatcher][async]") {
    check_ahead_landing_held(51.477833, -0.0015, 42.0);
}

TEST_CASE("SkyWatcher async - an ahead landing is held for the sky south of the equator too (#1019)",
          "[skywatcher][async]") {
    check_ahead_landing_held(-35.0, 150.0, 80.0);
}

TEST_CASE("SkyWatcher async - Park completes and Unpark cancels an in-flight park", "[skywatcher][async]") {
    FakeTaskClock clock;  // the mount runs on it; the driver stays on the wall clock
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    mount.jump_axis_degrees(1, 30.0);
    mount.jump_axis_degrees(2, 20.0);

    driver->park();
    REQUIRE(driver->get_slewing());  // parking reports Slewing until AtPark
    REQUIRE(pump_until(clock, mount, [&] { return driver->get_at_park(); }, std::chrono::seconds(30)));
    REQUIRE_FALSE(driver->get_slewing());
    REQUIRE_FALSE(driver->get_tracking());

    driver->unpark();
    REQUIRE_FALSE(driver->get_at_park());

    // Unpark DURING a park must win the race and leave the mount unparked.
    // Wait until the park task has actually started the slew so the race
    // window is genuinely exercised, not skipped by a fast dispatch.
    mount.jump_axis_degrees(1, 25.0);
    driver->park();
    REQUIRE(
        follow_until(clock, [&] { return mount.axis_running(1) || mount.axis_running(2); }, std::chrono::seconds(5)));
    driver->unpark();
    REQUIRE_FALSE(driver->get_at_park());
    REQUIRE(pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(30)));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - FindHome runs AutoHome against the index sensors", "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    // Physical home sensor sits 2 degrees away from where the counts claim
    // home is — AutoHome must find it and re-anchor the count frame.
    mount.set_home_index_degrees(1, 2.0);
    mount.set_home_index_degrees(2, 2.0);
    auto driver = connected_driver(mount);

    driver->find_home();
    REQUIRE(driver->get_slewing());
    REQUIRE(wait_until([&] { return driver->get_at_home(); }, 60s));
    REQUIRE_FALSE(driver->get_slewing());
    // The axes physically sit at the sensor position, and the counts were
    // re-stamped so the driver now reads it as home (the pole).
    REQUIRE(std::abs(mount.physical_degrees(1) - 2.0) < 0.2);
    REQUIRE(std::abs(driver->get_declination() - 90.0) < 0.2);
    driver->set_connected(false);
}

// Since decision 0010 no getter clears the driver's slewing flag from a board
// read, so the operation that set it must. AutoHome waits on its own loop, not
// wait_for_slew_complete(), and left the flag set: the axes then read busy for
// the rest of the session, which deferred every rate offset and kept the live
// limit guard exempt.
TEST_CASE("SkyWatcher async - after AutoHome a DeclinationRate offset moves the Dec axis", "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    mount.set_home_index_degrees(1, 2.0);
    mount.set_home_index_degrees(2, 2.0);
    auto driver = connected_driver(mount);

    driver->find_home();
    REQUIRE(wait_until([&] { return driver->get_at_home(); }, 60s));
    REQUIRE_FALSE(driver->get_slewing());

    driver->set_tracking(true);
    driver->set_declination_rate(10.0);  // arcsec/s, continuous (above the floor)
    CHECK(wait_until([&] { return mount.axis_running(2); }, 3s));
    driver->set_declination_rate(0.0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - pulse guide north physically moves Dec and ends cleanly", "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);  // east-pointing branch (a2 > 0)

    double dec_before = mount.axis_degrees(2);
    driver->pulse_guide(0, 1500);  // North, 1.5 s at the 0.5x default rate
    REQUIRE(driver->get_is_pulse_guiding());
    REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 10s));
    // ~0.5x sidereal x 1.5 s ≈ 11 arcsec of physical axis motion; the
    // east-branch sign rule makes +Dec NEGATIVE axis motion.
    double moved_arcsec = (mount.axis_degrees(2) - dec_before) * 3600.0;
    REQUIRE(moved_arcsec < -6.0);
    REQUIRE(moved_arcsec > -20.0);
    // Dec axis stopped again after the pulse.
    REQUIRE(wait_until([&] { return !mount.axis_running(2); }, 3s));
    driver->set_connected(false);
}

// ConformU "PulseGuide North" reads Declination the moment IsPulseGuiding clears. The
// pulse stop zeroed the Dec dead-reckoning rate without folding the motion since the
// last poll into the anchor, so that read froze short of the real position (up to the
// 2 s position cache TTL of motion) until the next status poll, 100 ms later, re-anchored it.
TEST_CASE("SkyWatcher async - Declination read right after a Dec pulse already holds the pulse's full motion",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock, -33.856784, 151.215297, 42.0);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);
    elapse(clock, std::chrono::milliseconds(1200));  // virtual time for a poll to anchor the model

    driver->pulse_guide(0, 3000);  // North at the 0.5x default rate, about 22 arcsec
    // The stale window lasts only until the next status poll (100 ms of virtual time).
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::seconds(10)));
    const double just_after = driver->get_declination();
    elapse(clock, std::chrono::milliseconds(500));  // a poll re-anchors on the board
    const double settled = driver->get_declination();
    CHECK(std::abs(settled - just_after) * 3600.0 < 1.0);
    driver->set_connected(false);
}

// open-astro#559: IsPulseGuiding followed a deadline stamped at dispatch
// (duration + 1000 ms) rather than the pulse task's actual stop, so it stayed
// true about a second after the axis had stopped, and on a stalled stop it
// could clear while the axis was still moving. It must track the real stop.
TEST_CASE("SkyWatcher async - IsPulseGuiding clears when the pulse's axis stops, not a second later (#559)",
          "[skywatcher][async][pulseguide]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);

    driver->pulse_guide(0, 500);  // North
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, 3s));
    REQUIRE(wait_until([&] { return !mount.axis_running(2); }, 3s));
    const auto stopped_at = std::chrono::steady_clock::now();
    REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 3s));
    const auto lag_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - stopped_at).count();
    // The bound is loose on purpose: the claim is not that the flag clears
    // instantly, only that it does not carry a fixed extra second.
    CHECK(lag_ms < 300);
    driver->set_connected(false);
}

// open-astro#559 (thread): a new pulse sets the flag, then reaps the running
// one, and the reaped task's cancel path cleared the flag the NEW pulse had
// just set -- so an autoguider's back-to-back pulses read IsPulseGuiding
// false while the second pulse was still moving the axis.
TEST_CASE("SkyWatcher async - a pulse that supersedes another still reports IsPulseGuiding (#559)",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);

    driver->pulse_guide(0, 2000);                                     // North
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // its hold is parked on the clock
    driver->pulse_guide(0, 2000);                                     // supersedes the first mid-pulse
    REQUIRE(advance_through(clock, std::chrono::milliseconds(300)));
    CHECK(mount.axis_running(2));
    CHECK(driver->get_is_pulse_guiding());
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(3000)));
    driver->set_connected(false);
}

// open-astro#559 under virtual time (decision 0005): the flag follows the
// pulse's real stop. Once the axis has stopped, IsPulseGuiding is false with
// no further virtual time passing -- a flag stamped from a deadline (the old
// duration + 1000 ms) would still read true here.
TEST_CASE("SkyWatcher async - IsPulseGuiding clears with the pulse's stop on virtual time (#559)",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);

    driver->pulse_guide(0, 500);  // North
    REQUIRE(driver->get_is_pulse_guiding());
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(3000)));
    CHECK_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}

// open-astro#521: a disconnect that lands mid-pulse and a reconnect after it
// must leave no axis running and no pulse task to act on the new session. The
// cancelled pulse body does not touch the hardware (the disconnect stops the
// axes); virtual time then passes the pulse's original end and nothing moves.
TEST_CASE("SkyWatcher async - a reconnect after a mid-pulse disconnect leaves no axis running (#521)",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);

    driver->pulse_guide(0, 2000);                                     // North
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // its hold is parked on the clock
    REQUIRE(mount.axis_running(2));
    REQUIRE(call_on_clock(clock, [&] { driver->set_connected(false); }, std::chrono::milliseconds(5000)));
    REQUIRE_FALSE(driver->get_connected());
    REQUIRE(call_on_clock(clock, [&] { driver->set_connected(true); }, std::chrono::milliseconds(5000)));
    REQUIRE(driver->get_connected());
    CHECK_FALSE(driver->get_is_pulse_guiding());
    elapse(clock, std::chrono::milliseconds(2500));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// open-astro#994: the pulse's ownership deadline was stamped and compared on the
// host steady clock while the hold waits on the task clock. Once the host
// backstop (duration + 1 s) passed in real time, any IsPulseGuiding read dropped
// the Dec axis's ownership while the pulse was still running in virtual time,
// so a DeclinationRate write rewrote the running axis instead of deferring.
TEST_CASE("SkyWatcher async - a pulse keeps its axis while virtual time has not reached its end (#994)",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);

    driver->pulse_guide(0, 10);                                       // North, host backstop about 1.01 s
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // its hold is parked on the clock
    std::this_thread::sleep_for(std::chrono::milliseconds(1300));     // real time only
    CHECK(driver->get_is_pulse_guiding());                            // must not release the Dec axis
    const uint32_t period_before = mount.step_period(2);
    driver->set_declination_rate(10.0);  // busy axis: stored, not applied to the running pulse
    CHECK(mount.step_period(2) == period_before);
    driver->set_connected(false);
}

// open-astro#559 (review): once IsPulseGuiding reads false the pulse must also
// have released its axis. A client that waits for the property and then
// writes DeclinationRate is following the ASCOM contract; if the pulse still
// owned the Dec axis, the write took the busy-axis deferral and waited for a
// restore the pulse had already run, so the offset was stranded.
TEST_CASE("SkyWatcher async - a DeclinationRate write right after IsPulseGuiding clears is applied (#559)",
          "[skywatcher][async][pulseguide]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);

    driver->pulse_guide(0, 500);  // North
    REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 3s));
    REQUIRE_FALSE(mount.axis_running(2));
    driver->set_declination_rate(10.0);  // arcsec/s, continuous (above the floor)
    CHECK(wait_until([&] { return mount.axis_running(2); }, 3s));
    driver->set_declination_rate(0.0);
    driver->set_connected(false);
}

// open-astro#620 (regression, fixed below): pulse_guide() USED TO HAVE one
// pulse task slot shared by both axes. stop_pulse_ops() cancelled+joined
// whatever pulse task was running regardless of axis, and a cancelled task's
// cancel path deliberately does not touch the hardware (the reaper is
// supposed to stop or re-command the axes itself -- see the #559 comment on
// the pulse task lambda). goto/park/home/abort/sync/disconnect re-command
// or stop BOTH axes (MoveAxis is per-axis too, #630), but pulse_guide() only
// dispatches its OWN axis: an RA pulse arriving mid-Dec pulse reaped the Dec
// task and only commanded RA, leaving Dec running at guide rate with nothing
// left to stop it. Pulse bodies now run in one slot per axis (pulse_ops_[2]) and
// stop_pulse_op(axis) ends only its own axis's body.
TEST_CASE("SkyWatcher async - an RA pulse does not leave a running Dec pulse's axis turning (#620)",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);  // east-pointing branch (a2 > 0)

    driver->pulse_guide(0, 3000);                                     // Dec North, 3 s
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // its hold is parked on the clock
    REQUIRE(advance_through(clock, std::chrono::milliseconds(500)));
    driver->pulse_guide(2, 300);                                      // RA East, 300 ms -- concurrent, different axis
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 2, kRendezvous));  // both holds parked
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(5000)));
    INFO("IsPulseGuiding=" << driver->get_is_pulse_guiding() << " Slewing=" << driver->get_slewing());
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// open-astro#620 review W3: the mirror direction of the case above has no
// coverage without this -- a Dec pulse arriving mid-RA-pulse must not strand
// RA at the (in-place) guide-rate step period. This is the harder direction
// to catch: a stuck RA axis is still `axis_running(1) == true` (it keeps
// turning, just at the wrong rate), so only a step-period check can see it.
TEST_CASE("SkyWatcher async - a Dec pulse does not leave a running RA pulse's axis at the guide rate (#620)",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);  // east-pointing branch, as the case above
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const uint32_t sidereal_preset = mount.step_period(1);

    driver->pulse_guide(2, 3000);  // RA East, 3 s -- default guide rate, in-place branch
    REQUIRE(wait_until([&] { return mount.step_period(1) != sidereal_preset; }, 3s));
    // Through the dispatch rate check (settle + window) and into the hold.
    REQUIRE(advance_through(clock, std::chrono::milliseconds(500)));
    driver->pulse_guide(0, 300);                                      // Dec North, 300 ms -- concurrent, different axis
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 2, kRendezvous));  // both holds parked
    // The RA pulse ends with its restore and the post-stop rate check.
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(5000)));
    INFO("IsPulseGuiding=" << driver->get_is_pulse_guiding() << " step_period(1)=" << mount.step_period(1)
                           << " sidereal=" << sidereal_preset);
    CHECK(mount.step_period(1) == sidereal_preset);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// open-astro#620: two concurrent callers, one per axis, repeated -- both must
// always end with their own axis released (RA back to the sidereal tracking
// PERIOD, not merely "running" -- open-astro#620 review W2: RA stuck at the
// East pulse rate is still `axis_running(1) == true`, so that check alone
// cannot see the RA-stranded-at-guide-rate failure this case exists to
// catch -- and Dec stopped), never leaving the other's pulse cancelled
// without a replacement command.
TEST_CASE("SkyWatcher async - concurrent RA and Dec PulseGuide callers both end with their axes released (#620)",
          "[skywatcher][async][pulseguide]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const uint32_t sidereal_preset = mount.step_period(1);

    for (int round = 0; round < 10; ++round) {
        std::thread ra_caller([&] { driver->pulse_guide(2, 300); });
        std::thread dec_caller([&] { driver->pulse_guide(0, 300); });
        ra_caller.join();
        dec_caller.join();
        REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 4s));
        REQUIRE(wait_until([&] { return !mount.axis_running(2); }, 3s));
        REQUIRE(wait_until([&] { return mount.step_period(1) == sidereal_preset; }, 3s));
        CHECK(mount.axis_running(1));  // RA restored to tracking, not stranded stopped
    }
    driver->set_connected(false);
}

// open-astro#630: move_axis() and sync_to_coordinates() used to reap BOTH
// pulse tasks, and a reaped task leaves its axis to the reaper -- but neither
// re-commanded the other axis, so a Dec pulse was cancelled with Dec still
// turning at guide rate and IsPulseGuiding false. MoveAxis now reaps only its
// own axis's pulse (and none for a no-op), so a Dec pulse survives a
// MoveAxis on RA and ends itself; sync stops Dec before its ":E" writes.
TEST_CASE("SkyWatcher async - MoveAxis(RA, 0) with no manual motion leaves a running Dec pulse to end itself (#630)",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);

    driver->pulse_guide(0, 3000);                                     // Dec North, 3 s
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // its hold is parked on the clock
    REQUIRE(advance_through(clock, std::chrono::milliseconds(500)));
    CHECK(mount.axis_running(2));
    driver->move_axis(0, 0.0);              // RA, no manual motion: commands nothing
    CHECK(driver->get_is_pulse_guiding());  // the Dec pulse survives
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(5000)));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// #2605: Sky-Watcher's MoveAxis stop is |rate| <= 1e-9. With RA at rest, 1e-9 and the largest double under it are
// stops (a no-op: nothing moves and Slewing stays false), and the smallest double over it starts a jog. Green before
// and after the threshold moved into the gate limits; it pins that the move doesn't change where the stop starts.
TEST_CASE("SkyWatcher async - MoveAxis 1e-9 is a stop and the next double up is a move (#2605)",
          "[skywatcher][async][moveaxis]") {
    const double stop_rate = GENERATE(1e-9, std::nextafter(1e-9, 0.0), -1e-9);
    CAPTURE(stop_rate);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    REQUIRE_FALSE(mount.axis_running(1));

    driver->move_axis(0, stop_rate);
    CHECK_FALSE(driver->get_slewing());
    CHECK_FALSE(mount.axis_running(1));

    driver->move_axis(0, std::nextafter(1e-9, 1.0));
    CHECK(driver->get_slewing());
    CHECK(mount.axis_running(1));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - MoveAxis(RA, rate) leaves a running Dec pulse to end itself (#630)",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);

    driver->pulse_guide(0, 3000);                                     // Dec North, 3 s
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // its hold is parked on the clock
    REQUIRE(advance_through(clock, std::chrono::milliseconds(500)));
    CHECK(mount.axis_running(2));
    driver->move_axis(0, 1.0);              // RA jog: commands RA only
    CHECK(driver->get_is_pulse_guiding());  // the Dec pulse survives
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(5000)));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(mount.axis_running(1));  // the RA jog is untouched by the pulse end
    driver->move_axis(0, 0.0);
    driver->set_connected(false);
}

// #2263, decision 0006 rule 3: a MoveAxis supersedes the pulse on its own axis and never joins its body. The
// Dec pulse is parked in its dispatch stop-wait (Dec reads running; a jogging Dec would refuse it, #2503) on the clock.
// A MoveAxis(Dec) that joined the pulse body would wait there for the clock; one that supersedes it parks in its own
// Dec stop-wait beside it, and the pulse body then leaves Dec alone: it never starts its guide motion.
TEST_CASE("SkyWatcher async - MoveAxis(Dec) supersedes a Dec pulse in its dispatch stop-wait without a join (#2263)",
          "[skywatcher][async][pulseguide][motion-owner]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    mount.hold_running(2, true);  // Dec reads running: the pulse's dispatch parks in its stop-wait (#2503: no jog)
    const uint32_t period_at_1x = mount.step_period(2);

    driver->pulse_guide(0, 2000);
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // the pulse dispatch, in the Dec stop-wait
    const int dec_starts = mount.start_count(2);
    std::atomic<bool> done{false};
    std::atomic<bool> threw{false};
    std::thread mover([&] {
        try {
            driver->move_axis(1, 2.0);
        } catch (const alpacacore::AlpacaException&) {
            threw = true;
        }
        done = true;
    });
    // No join: the MoveAxis reaches its own stop-wait while the pulse body still sleeps in its own.
    const bool beside_pulse = clock.wait_for_waiters(kPollerWaiter + 2, kRendezvous);
    CHECK(beside_pulse);
    const bool guiding_after_claim = driver->get_is_pulse_guiding();
    mount.hold_running(2, false);
    const bool settled = run_clock_until(clock, [&] { return done.load(); }, std::chrono::milliseconds(10000));
    mover.join();
    REQUIRE(settled);
    CHECK_FALSE(guiding_after_claim);  // the pulse ended when the MoveAxis took Dec
    CHECK_FALSE(threw.load());
    // Past the pulse's own end: the superseded body sent Dec nothing, the MoveAxis's start is the only one.
    elapse(clock, std::chrono::milliseconds(2500));
    CHECK(mount.start_count(2) == dec_starts + 1);
    CHECK(mount.axis_running(2));
    CHECK(mount.step_period(2) != period_at_1x);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->move_axis(1, 0.0);
    driver->set_connected(false);
}

// #2263: the same rule on the RA in-place pulse. Its end-of-pulse restore is parked between its ':I' and its
// ':J', outside the locks. A MoveAxis(RA) returns without waiting for it, and the superseded body sends RA
// nothing more: no ':J' re-latch, no ':I' and no stop over the MoveAxis's motion.
TEST_CASE(
    "SkyWatcher async - MoveAxis(RA) supersedes an RA pulse in its restore and the pulse sends RA nothing (#2263)",
    "[skywatcher][async][pulseguide][motion-owner]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    ParkedPulseHook hook(sw::detail::set_pulse_restore_hook);
    driver->pulse_guide(2, 300);  // East: an in-place rate change on the tracking RA axis
    REQUIRE(hook.wait_parked(std::chrono::seconds(5)));
    const uint32_t restored_period = mount.step_period(1);

    auto mover = std::async(std::launch::async, [&] { driver->move_axis(0, 1.0); });
    const bool returned = mover.wait_for(kRendezvous) == std::future_status::ready;
    CHECK(returned);
    const bool guiding_after_claim = driver->get_is_pulse_guiding();
    const int starts = mount.start_count(1);
    const int stops = mount.stop_count(1);
    const int rate_writes = mount.frames_seen('I');
    hook.release();
    mover.get();
    CHECK_FALSE(guiding_after_claim);
    // The disconnect joins the pulse body and sends only ':K'.
    driver->set_connected(false);
    if (returned) {
        CHECK(mount.start_count(1) == starts);
        CHECK(mount.frames_seen('I') == rate_writes);
        CHECK(mount.stop_count(1) == stops + 1);         // the disconnect's own stop
        CHECK(mount.step_period(1) != restored_period);  // the MoveAxis rate, not the tracking restore
    }
}

// #2263 (decision, 2026-11-16): one rule on every mount. A PulseGuide while a slew, Park or FindHome runs is
// refused and changes nothing: no pulse starts and the operation keeps running. InvalidOperation for the slew
// and FindHome; a Park keeps its older InvalidWhileParked refusal ("not allowed while parking").
TEST_CASE("SkyWatcher async - PulseGuide during a slew, Park or FindHome is refused and changes nothing (#2263)",
          "[skywatcher][async][pulseguide][motion-owner]") {
    const int operation = GENERATE(0, 1, 2);
    CAPTURE(operation);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(1, 30.0);
    mount.jump_axis_degrees(2, 20.0);
    if (operation == 0) {
        driver->slew_to_coordinates_async(std::fmod(driver->get_sidereal_time() - 2.0 + 24.0, 24.0), 40.0);
    } else if (operation == 1) {
        driver->park();
    } else {
        driver->find_home();
    }
    REQUIRE(driver->get_slewing());
    const auto refusal =
        operation == 1 ? alpacacore::AlpacaError::InvalidWhileParked : alpacacore::AlpacaError::InvalidOperation;
    for (const int direction : {0, 2}) {  // a Dec pulse and an RA pulse
        require_alpaca_error([&] { driver->pulse_guide(direction, 500); }, refusal);
    }
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK_FALSE(sw::pulse_hold_active_for_testing(*driver, 1));
    CHECK_FALSE(sw::pulse_hold_active_for_testing(*driver, 2));
    CHECK(driver->get_slewing());
    driver->abort_slew();
    driver->set_connected(false);
}

// #2263, PR #2361 review: a slew operation that ends by a throw still lets PulseGuide in again, and so does a
// slew start the slot refuses after its claim. Leg 0 fails the goto body, leg 1 the Park body (both through a
// rejected ':J'), leg 2 refuses the slew body's thread.
TEST_CASE("SkyWatcher async - a slew operation that fails or is refused leaves PulseGuide accepted (#2263)",
          "[skywatcher][async][pulseguide][motion-owner]") {
    const int leg = GENERATE(0, 1, 2);
    CAPTURE(leg);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 20.0);
    const double target_ra = std::fmod(driver->get_sidereal_time() - 2.0 + 24.0, 24.0);
    if (leg == 2) {
        sw::set_slew_spawn_for_testing(*driver, [](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
        require_alpaca_error([&] { driver->slew_to_coordinates_async(target_ra, 40.0); },
                             alpacacore::AlpacaError::DriverException);
    } else {
        mount.reject_start_motion(leg == 0 ? 1 : 2, 1);
        if (leg == 0) {
            driver->slew_to_coordinates_async(target_ra, 40.0);
        } else {
            driver->park();
        }
        const auto failed = [&] {
            try {
                return !driver->get_slewing();
            } catch (const alpacacore::AlpacaException&) {
                return true;  // the stored failure (#575)
            }
        };
        REQUIRE(run_clock_until(clock, failed, std::chrono::milliseconds(10000)));
        REQUIRE_FALSE(driver->get_at_park());
    }
    REQUIRE_NOTHROW(driver->pulse_guide(0, 300));
    CHECK(driver->get_is_pulse_guiding());
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(5000)));
    driver->set_connected(false);
}

// #2263: a one-axis stop-wait is not lost to a command on the other axis. Tracking=false waits for a ramping
// RA axis with the locks released; a MoveAxis on Dec in that window used to bump the driver-wide counter and
// the setter threw "Tracking change superseded by a concurrent motion command" with tracking still on.
TEST_CASE("SkyWatcher async - a Dec MoveAxis during the Tracking=false RA stop-wait does not supersede it (#2263)",
          "[skywatcher][async][motion-owner]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    driver->set_tracking(true);
    REQUIRE(mount.axis_running(1));
    mount.set_stop_ramp_ms(800);

    std::atomic<bool> done{false};
    std::atomic<bool> threw{false};
    std::thread off([&] {
        try {
            driver->set_tracking(false);
        } catch (const alpacacore::AlpacaException&) {
            threw = true;
        }
        done = true;
    });
    // The setter is parked in its RA stop-wait; Dec is idle, so the MoveAxis does not wait.
    const bool parked = clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous);
    driver->move_axis(1, 1.0);
    const bool settled = run_clock_until(clock, [&] { return done.load(); }, std::chrono::milliseconds(10000));
    off.join();
    REQUIRE(parked);
    REQUIRE(settled);
    CHECK_FALSE(threw.load());
    CHECK_FALSE(driver->get_tracking());
    CHECK(mount.axis_running(2));  // the Dec jog runs on
    mount.set_stop_ramp_ms(0);
    driver->move_axis(1, 0.0);
    driver->set_connected(false);
}

// #1706: the pulse's dispatch stop-waits a ramping Dec axis with mutex_ released. An RA MoveAxis
// landing in that window bumped the shared motion_generation_, so the pulse threw "Motion
// superseded before dispatch" and never started: the correction was dropped.
TEST_CASE(
    "SkyWatcher async - MoveAxis(RA, rate) during a Dec pulse's dispatch stop-wait does not drop the pulse (#1706)",
    "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    mount.hold_running(2, true);  // Dec reads running: the pulse's dispatch parks in its stop-wait (#2503: no jog)
    const int dec_starts = mount.start_count(2);

    driver->pulse_guide(0, 500);
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // dispatch is parked in the Dec stop-wait
    driver->move_axis(0, 1.0);                                        // RA only; RA is idle, so it does not wait
    mount.hold_running(2, false);
    REQUIRE(run_clock_until(clock, [&] { return mount.start_count(2) > dec_starts; }, std::chrono::milliseconds(5000)));
    CHECK(mount.axis_running(1));  // the RA jog survives the pulse
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(10000)));
    driver->move_axis(0, 0.0);
    driver->set_connected(false);
}

// #2067: the mirror of the #1706 cases. A MoveAxis already parked in its own axis's stop-wait must
// survive a pulse that starts on the OTHER axis: the pulse's generation bump carried only a pulse
// slot forward, so the MoveAxis threw "Motion superseded before dispatch". Both orders.
TEST_CASE("SkyWatcher async - a pulse on the other axis does not supersede a MoveAxis stop-wait (#2067)",
          "[skywatcher][async][pulseguide]") {
    const bool move_ra = GENERATE(true, false);
    CAPTURE(move_ra);
    const int moved_axis = move_ra ? 0 : 1;
    const int moved_channel = moved_axis + 1;
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    driver->move_axis(moved_axis, 1.0);
    REQUIRE(mount.axis_running(moved_channel));
    const uint32_t period_at_1x = mount.step_period(moved_channel);
    std::atomic<bool> done{false};
    std::atomic<bool> threw{false};
    std::thread mover([&] {
        try {
            driver->move_axis(moved_axis, 2.0);
        } catch (const alpacacore::AlpacaException&) {
            threw = true;
        }
        done = true;
    });
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // MoveAxis parked in its stop-wait
    driver->pulse_guide(move_ra ? 0 : 2, 500);                        // North, or East: the other axis
    const bool settled = run_clock_until(
        clock, [&] { return done.load() && !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(20000));
    mover.join();
    CHECK(settled);
    CHECK_FALSE(threw.load());
    CHECK(mount.axis_running(moved_channel));  // the MoveAxis restarted its axis at the new rate
    CHECK(mount.step_period(moved_channel) != period_at_1x);
    driver->move_axis(moved_axis, 0.0);
    driver->set_connected(false);
}

// #1706, #2067, #2503: a MoveAxis(Dec) re-command parked in its Dec stop-wait owns Dec from its claim. A North
// pulse there used to supersede it (the MoveAxis threw "Motion superseded before dispatch" and the pulse took Dec);
// since #2503 (maintainer decision of 2026-11-22) the pulse is refused with InvalidOperation, sends nothing, and the
// MoveAxis lands its new rate.
TEST_CASE("SkyWatcher async - a Dec pulse during an older MoveAxis(Dec) stop-wait is refused (#1706, #2503)",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    const uint32_t period_at_1x = mount.step_period(2);
    std::atomic<bool> done{false};
    std::atomic<bool> threw{false};
    std::thread mover([&] {
        try {
            driver->move_axis(1, 2.0);
        } catch (const alpacacore::AlpacaException&) {
            threw = true;
        }
        done = true;
    });
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // MoveAxis parked in the Dec stop-wait
    const int dec_starts = mount.start_count(2);
    int code = 0;
    try {
        driver->pulse_guide(0, 500);
    } catch (const alpacacore::AlpacaException& ex) {
        code = ex.error_code();
    }
    const bool settled = run_clock_until(clock, [&] { return done.load(); }, std::chrono::milliseconds(20000));
    mover.join();
    CHECK(code == alpacacore::AlpacaError::InvalidOperation);
    CHECK(settled);
    CHECK_FALSE(threw.load());
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(mount.start_count(2) == dec_starts + 1);  // the MoveAxis's own start only
    CHECK(mount.axis_running(2));
    CHECK(mount.step_period(2) != period_at_1x);
    mount.set_stop_ramp_ms(0);
    driver->move_axis(1, 0.0);
    driver->set_connected(false);
}

// #1706 gate: a second Dec pulse joins the first pulse's body before it dispatches, so the first
// pulse's exit cannot clear the second's slot, and an RA MoveAxis during the second pulse's
// stop-wait still leaves it to run.
TEST_CASE("SkyWatcher async - MoveAxis(RA, rate) during a back-to-back Dec pulse's stop-wait does not drop it (#1706)",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    mount.hold_running(2, true);  // Dec reads running: the pulse's dispatch parks in its stop-wait (#2503: no jog)

    driver->pulse_guide(0, 2000);
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // first pulse parked in the Dec stop-wait
    std::atomic<bool> second_returned{false};
    std::atomic<bool> second_threw{false};
    std::thread second([&] {
        try {
            driver->pulse_guide(1, 500);  // joins the first pulse's body, then dispatches
        } catch (const alpacacore::AlpacaException&) {
            second_threw = true;
        }
        second_returned = true;
    });
    const bool first_exited =
        run_clock_until(clock, [&] { return second_returned.load(); }, std::chrono::milliseconds(5000));
    second.join();
    REQUIRE(first_exited);
    REQUIRE_FALSE(second_threw.load());
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // second pulse parked in the Dec stop-wait
    const int dec_starts = mount.start_count(2);

    driver->move_axis(0, 1.0);  // RA only; RA is idle, so it does not wait
    mount.hold_running(2, false);
    REQUIRE(run_clock_until(clock, [&] { return mount.start_count(2) > dec_starts; }, std::chrono::milliseconds(5000)));
    CHECK(driver->get_is_pulse_guiding());
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(10000)));
    clock.advance(std::chrono::milliseconds(2000));  // the end-of-pulse stop ramps on after IsPulseGuiding drops
    clock.wait_for_woken_settled(kRendezvous);
    CHECK_FALSE(mount.axis_running(2));
    CHECK(mount.axis_running(1));  // the RA jog survives both pulses
    driver->move_axis(0, 0.0);
    driver->set_connected(false);
}

// #1706 review: the end of an RA jog commands RA only too. MoveAxis(RA, 0) bumped the generation
// without carrying the Dec pulse's wait along, so the pulse threw "Motion superseded before
// dispatch" and never started.
TEST_CASE("SkyWatcher async - MoveAxis(RA, 0) during a Dec pulse's dispatch stop-wait does not drop the pulse (#1706)",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    driver->move_axis(0, 1.0);
    REQUIRE(mount.axis_running(1));
    mount.hold_running(2, true);  // Dec reads running: the pulse's dispatch parks in its stop-wait (#2503: no jog)
    const int dec_starts = mount.start_count(2);

    driver->pulse_guide(0, 500);
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // dispatch parked in the Dec stop-wait
    driver->move_axis(0, 0.0);                                        // stop the RA jog only
    mount.hold_running(2, false);
    CHECK(run_clock_until(clock, [&] { return mount.start_count(2) > dec_starts; }, std::chrono::milliseconds(5000)));
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(10000)));
    clock.advance(std::chrono::milliseconds(2000));  // the end-of-pulse stop ramps on after IsPulseGuiding drops
    clock.wait_for_woken_settled(kRendezvous);
    CHECK_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}

// #1706 review: an RA pulse that stops RA before it starts waits the same way, on both of its
// stop-and-start branches: tracking off, and tracking with a pulse rate under the in-place floor
// (0.97x sidereal East leaves 0.03x, so RA stops and restarts). A Dec MoveAxis in that window
// commands Dec only and must leave the pulse to run.
TEST_CASE(
    "SkyWatcher async - MoveAxis(Dec, rate) during an RA pulse's dispatch stop-wait does not drop the pulse (#1706)",
    "[skywatcher][async][pulseguide]") {
    const bool tracking = GENERATE(false, true);
    CAPTURE(tracking);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);
    auto driver = connected_driver(mount, clock);
    if (tracking) {
        driver->set_guide_rate(
            {0.97 * FakeSkyWatcherMount::kSiderealDegPerSec, 0.5 * FakeSkyWatcherMount::kSiderealDegPerSec});
        driver->set_tracking(true);
    } else {
        mount.hold_running(1, true);  // RA reads running: the dispatch parks in its stop-wait (#2503: no jog)
    }
    if (tracking) {
        REQUIRE(mount.axis_running(1));
    }
    const int ra_starts = mount.start_count(1);

    driver->pulse_guide(2, 500);                                      // East
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // dispatch parked in the RA stop-wait
    driver->move_axis(1, 1.0);                                        // Dec only; Dec is idle, so it does not wait
    mount.hold_running(1, false);
    CHECK(run_clock_until(clock, [&] { return mount.start_count(1) > ra_starts; }, std::chrono::milliseconds(5000)));
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(10000)));
    clock.advance(std::chrono::milliseconds(2000));  // the end-of-pulse stop ramps on after IsPulseGuiding drops
    clock.wait_for_woken_settled(kRendezvous);
    CHECK(mount.axis_running(1) == tracking);  // stopped, or handed back to tracking
    CHECK(mount.axis_running(2));              // the Dec jog survives the pulse
    driver->move_axis(1, 0.0);
    driver->set_connected(false);
}

// #1706 review: Tracking=false, and a RightAscensionRate that takes RA under the slow-mode floor
// (1.0 cancels the sidereal drive), stop RA only. Their bump left a Dec pulse's wait behind.
// Falsified by: skywatcher_telescope_driver.cpp:4820 a bare ++motion_generation_ in place of
// bump_motion_generation_locked(kAxisRa) (the Tracking=false instance; the same change at :4732, the rate one).
TEST_CASE("SkyWatcher async - an RA-only stop during a Dec pulse's dispatch stop-wait does not drop the pulse (#1706)",
          "[skywatcher][async][pulseguide]") {
    const bool tracking_off = GENERATE(true, false);  // else RightAscensionRate 1.0
    CAPTURE(tracking_off);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    driver->set_tracking(true);
    mount.hold_running(2, true);  // Dec reads running: the pulse's dispatch parks in its stop-wait (#2503: no jog)
    REQUIRE(mount.axis_running(1));
    const int dec_starts = mount.start_count(2);

    driver->pulse_guide(0, 500);
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // dispatch parked in the Dec stop-wait
    std::atomic<bool> command_done{false};
    std::thread command([&] {
        if (tracking_off) {
            driver->set_tracking(false);
        } else {
            driver->set_right_ascension_rate(1.0);
        }
        command_done = true;
    });
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 2, kRendezvous));  // the command parked in its RA stop-wait
    mount.hold_running(2, false);
    CHECK(run_clock_until(clock, [&] { return mount.start_count(2) > dec_starts; }, std::chrono::milliseconds(5000)));
    mount.set_stop_ramp_ms(0);  // stops land at once from here: a ramping duty stop-wait would block the disconnect
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(10000)));
    // The command may still poll its RA stop on the clock after the pulse ended.
    const bool command_returned =
        run_clock_until(clock, [&] { return command_done.load(); }, std::chrono::milliseconds(10000));
    command.join();
    REQUIRE(command_returned);
    clock.advance(std::chrono::milliseconds(2000));  // a stop sent under the 800 ms ramp lands
    clock.wait_for_woken_settled(kRendezvous);
    CHECK_FALSE(mount.axis_running(2));
    CHECK(driver->get_tracking() != tracking_off);
    driver->set_connected(false);
}

// #1706 review: a DeclinationRate write that stops a running Dec offset, to zero or down to a
// duty-cycled rate under the floor, commands Dec only. An RA pulse that stops and restarts RA
// (0.97x sidereal East under tracking) was dropped and left RA stopped: tracking lost.
// Falsified by: skywatcher_telescope_driver.cpp:4541 a bare ++motion_generation_ in place of
// bump_motion_generation_locked(kAxisDec) (the 0.0 instance; the same change at :4566, the 0.1 one).
TEST_CASE(
    "SkyWatcher async - a Dec offset stop during an RA pulse's dispatch stop-wait does not drop the pulse (#1706)",
    "[skywatcher][async][pulseguide]") {
    const double dec_rate = GENERATE(0.0, 0.1);  // arcsec/s: off, or under the ~0.26 floor
    CAPTURE(dec_rate);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    driver->set_guide_rate(
        {0.97 * FakeSkyWatcherMount::kSiderealDegPerSec, 0.5 * FakeSkyWatcherMount::kSiderealDegPerSec});
    driver->set_tracking(true);
    driver->set_declination_rate(10.0);  // continuous Dec offset
    REQUIRE(mount.axis_running(1));
    REQUIRE(mount.axis_running(2));
    const int ra_starts = mount.start_count(1);

    driver->pulse_guide(2, 500);                                      // East
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // dispatch parked in the RA stop-wait
    std::thread write([&] { driver->set_declination_rate(dec_rate); });
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 2, kRendezvous));  // the write parked in its Dec stop-wait
    CHECK(run_clock_until(clock, [&] { return mount.start_count(1) > ra_starts; }, std::chrono::milliseconds(5000)));
    mount.set_stop_ramp_ms(0);  // stops land at once from here: a ramping duty stop-wait would block the disconnect
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(10000)));
    write.join();
    clock.advance(std::chrono::milliseconds(2000));  // a stop sent under the 800 ms ramp lands
    clock.wait_for_woken_settled(kRendezvous);
    CHECK(mount.axis_running(1));  // handed back to tracking
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher - a Dec jog keeps its reported rate when it supersedes a sub-floor rate write",
          "[skywatcher][async][motion-owner]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.jump_axis_degrees(2, 45.0);
    auto driver = connected_driver(mount, clock);
    sw::set_status_poll_paused_for_testing(*driver, true);
    driver->set_tracking(true);
    driver->set_declination_rate(10.0);
    REQUIRE(mount.axis_running(2));
    mount.hold_running(2, true);
    const int stops = mount.frames_seen('K');
    auto writing = std::async(std::launch::async, [&] { driver->set_declination_rate(0.1); });
    const bool braking = wait_until([&] { return mount.frames_seen('K') > stops; }, kRendezvous);
    const bool waiting = clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous);
    mount.hold_running(2, false);
    driver->move_axis(1, 1.0);
    const bool finished =
        run_clock_until(clock, [&] { return writing.wait_for(0ms) == std::future_status::ready; }, 5s);
    REQUIRE(braking);
    REQUIRE(waiting);
    REQUIRE(finished);
    REQUIRE_NOTHROW(writing.get());
    const double measured = mount.axis_degrees(2);
    const double reported = driver->get_declination();
    elapse(clock, 500ms);
    const double travelled = std::abs(mount.axis_degrees(2) - measured);
    REQUIRE(travelled > 0.4);
    CHECK(std::abs(std::abs(driver->get_declination() - reported) - travelled) < 0.05);
    driver->set_connected(false);
}

// #1706 review: the duty worker stops a sub-floor RA burst with its own bump, at the burst's end and
// when a rate write restarts the worker. A Dec pulse in its stop-wait must still run.
// Falsified by: skywatcher_telescope_driver.cpp:4635 a bare ++motion_generation_ in place of
// bump_motion_generation_locked(channel) (the burst-end instance; the same change at :4702, the restart one).
TEST_CASE("SkyWatcher async - an RA duty stop during a Dec pulse's dispatch stop-wait does not drop the pulse (#1706)",
          "[skywatcher][async][pulseguide]") {
    const bool burst_end = GENERATE(true, false);  // else a DeclinationRate write restarts the worker
    CAPTURE(burst_end);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    driver->set_tracking(true);
    driver->set_right_ascension_rate(0.99);  // ~0.15 arcsec/s: 1590 ms floor-rate bursts every 3 s
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // the worker started a burst and parked
    REQUIRE(mount.axis_running(1));
    mount.hold_running(2, true);  // Dec reads running: the pulse's dispatch parks in its stop-wait (#2503: no jog)
    mount.set_stop_ramp_ms(800);
    if (burst_end) {
        REQUIRE(advance_through(clock, std::chrono::milliseconds(1000)));  // the burst ends inside the stop-wait
    }
    const int dec_starts = mount.start_count(2);

    // Names the duty worker's thread when it stops (the write below joins it). Shared state: the worker started
    // after the write runs this hook at the disconnect too.
    auto exit_thread = std::make_shared<std::promise<std::thread::id>>();
    auto named = std::make_shared<std::atomic<bool>>(false);
    sw::set_duty_before_exit_stop_hook_for_testing(*driver, [exit_thread, named] {
        if (!named->exchange(true)) {
            exit_thread->set_value(std::this_thread::get_id());
        }
    });
    driver->pulse_guide(0, 500);
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 2, kRendezvous));  // the duty tick and the Dec stop-wait
    std::thread write;
    std::atomic<bool> wrote{false};
    if (!burst_end) {
        const int stops = mount.frames_seen('K');
        write = std::thread([&] {
            driver->set_declination_rate(10.0);  // Dec busy: stored for the pulse end
            wrote = true;
        });
        REQUIRE(mount.wait_for_frames('K', stops + 1, kRendezvous));  // the old worker's exit stop
        auto exit_future = exit_thread->get_future();
        REQUIRE(exit_future.wait_for(kRendezvous) == std::future_status::ready);
        const std::thread::id duty = exit_future.get();
        REQUIRE(clock.wait_for_waiter_thread(duty, kRendezvous));  // parked in its exit stop-wait
        // The write stores its rate only once its stop_duty_worker() has joined the worker, after that stop lands
        // on the clock. Step until the worker is gone, then wait for the write in real time, while the pulse still
        // owns Dec. run_clock_until() steps whenever the pulse's own wait is parked, so on a loaded runner the pulse
        // could end first; the write then found Dec idle and applied at once, before the pulse end (#2431).
        int steps = 0;
        do {
            REQUIRE(step_clock(clock, kClockStep));
        } while (clock.wait_for_waiter_thread(duty, std::chrono::milliseconds(0)) && ++steps < 40);
        REQUIRE(wait_until([&] { return wrote.load(); }, 2s));
        REQUIRE(driver->get_is_pulse_guiding());
    }
    mount.hold_running(2, false);
    CHECK(run_clock_until(clock, [&] { return mount.start_count(2) > dec_starts; }, std::chrono::milliseconds(5000)));
    mount.set_stop_ramp_ms(0);  // stops land at once from here: a ramping duty stop-wait would block the disconnect
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(10000)));
    if (write.joinable()) {
        write.join();
    }
    clock.advance(std::chrono::milliseconds(2000));  // a stop sent under the 800 ms ramp lands
    clock.wait_for_woken_settled(kRendezvous);
    CHECK(mount.axis_running(2) == !burst_end);  // stopped, or running the offset the pulse end applied
    driver->set_connected(false);
}

// #2431: a rate write that lands after a pulse's end-of-pulse restore, but before the pulse lets go of its axis,
// takes the busy-axis deferral: the setter stores the rate and leaves the axis to the pulse's restore, which has
// already run. The release must apply it. The release hook parks the pulse in that window. Before the fix the write
// was stranded until the next rate write or tracking toggle; the "RA duty stop" case above hit the window by chance
// on a loaded runner (its DeclinationRate write is late when the duty worker's exit stop holds it).
TEST_CASE("SkyWatcher async - a DeclinationRate write between a Dec pulse's restore and its release is applied (#2431)",
          "[skywatcher][async][pulseguide]") {
    const double rate = GENERATE(10.0, 0.0);  // arcsec/s: start an offset, or stop the one the restore re-applied
    CAPTURE(rate);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    driver->set_tracking(true);
    if (rate == 0.0) {
        driver->set_declination_rate(10.0);  // continuous: the pulse end re-applies it
        REQUIRE(mount.axis_running(2));
    }
    ParkedPulseHook hook(sw::detail::set_pulse_release_hook);

    driver->pulse_guide(0, 500);  // North
    REQUIRE(run_clock_until(clock, [&] { return hook.parked(); }, std::chrono::milliseconds(5000)));
    CHECK(mount.axis_running(2) == (rate == 0.0));  // the restore ran: the old offset, or a stopped axis
    driver->set_declination_rate(rate);             // Dec still busy: stored for a restore that already ran
    hook.release();
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(5000)));
    clock.advance(std::chrono::milliseconds(2000));
    clock.wait_for_woken_settled(kRendezvous);
    CHECK(mount.axis_running(2) == (rate != 0.0));
    driver->set_connected(false);
}

// #2431, the RA side: a RightAscensionRate write in the same window (after the restore and, on a long pulse, during
// its post-stop rate check) kept RA at the rate the restore applied.
TEST_CASE(
    "SkyWatcher async - a RightAscensionRate write between an RA pulse's restore and its release is applied "
    "(#2431)",
    "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    driver->set_tracking(true);
    REQUIRE(mount.axis_running(1));
    const uint32_t sidereal_period = mount.step_period(1);
    ParkedPulseHook hook(sw::detail::set_pulse_release_hook);

    driver->pulse_guide(2, 500);  // East: an in-place rate change under tracking
    REQUIRE(run_clock_until(clock, [&] { return hook.parked(); }, std::chrono::milliseconds(5000)));
    REQUIRE(mount.step_period(1) == sidereal_period);  // the restore ran
    driver->set_right_ascension_rate(0.1);             // RA still busy: stored for a restore that already ran
    hook.release();
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(5000)));
    clock.advance(std::chrono::milliseconds(2000));
    clock.wait_for_woken_settled(kRendezvous);
    CHECK(mount.axis_running(1));
    CHECK(mount.step_period(1) > sidereal_period);  // +RA rate: the drive runs slower
    driver->set_connected(false);
}

// #2431 review: the same window, from a drive that is not a continuous rate. A sub-floor RightAscensionRate runs RA
// in bursts (the duty worker), and a rate that cancels the drive leaves RA stopped. A write in the window that asks
// for a continuous rate found RA busy and only stored it; the release then skipped RA because a duty rate was armed
// or RA was stopped, and the old regime went on until the next rate write or tracking toggle.
TEST_CASE(
    "SkyWatcher async - a continuous RightAscensionRate written between a duty-cycled RA pulse's restore and its "
    "release is applied (#2431)",
    "[skywatcher][async][pulseguide]") {
    // The RightAscensionRate (s/sidereal s) that cancels the sidereal drive, to within an ulp: RA stopped or in
    // the shortest bursts. 0.99 leaves ~0.15 arcsec/s: floor-rate bursts.
    const double cancelling = (360.0 / 86164.0905) / (15.0 / (0.9972695663 * 3600.0));
    const double rate = GENERATE_COPY(0.99, cancelling);
    CAPTURE(rate);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    driver->set_tracking(true);
    REQUIRE(mount.axis_running(1));
    const uint32_t sidereal_period = mount.step_period(1);
    driver->set_right_ascension_rate(rate);
    ParkedPulseHook hook(sw::detail::set_pulse_release_hook);

    driver->pulse_guide(2, 500);  // East
    REQUIRE(run_clock_until(clock, [&] { return hook.parked(); }, std::chrono::milliseconds(5000)));
    driver->set_right_ascension_rate(0.0);  // RA still busy: stored for a restore that already ran
    hook.release();
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(5000)));
    // Plain steps: with the fix no duty worker is left on the clock, so advance_through() would find no waiter.
    for (int i = 0; i < 20; ++i) {
        clock.advance(std::chrono::milliseconds(100));
        clock.wait_for_woken_settled(kRendezvous);
    }
    const int stops = mount.stop_count(1);
    for (int i = 0; i < 40; ++i) {  // longer than a 3 s duty period
        clock.advance(std::chrono::milliseconds(100));
        clock.wait_for_woken_settled(kRendezvous);
    }
    CHECK(mount.axis_running(1));
    CHECK(mount.step_period(1) == sidereal_period);  // continuous sidereal, not floor-rate bursts
    CHECK(mount.stop_count(1) == stops);             // no burst ends
    driver->set_connected(false);
}

// #2431 review: a DeclinationRate written away from the restored rate and back again inside the window. The two
// deferred writes cleared the offset's running flag without touching the axis, and the release compared only the
// rate: equal, so it did nothing. The axis kept the offset with the flag false, and a later DeclinationRate = 0 on
// the free axis skipped its stop and left Dec moving.
TEST_CASE(
    "SkyWatcher async - a DeclinationRate written away and back between a Dec pulse's restore and its release "
    "stays stoppable (#2431)",
    "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    driver->set_tracking(true);
    driver->set_declination_rate(10.0);  // continuous: the pulse end re-applies it
    REQUIRE(mount.axis_running(2));
    ParkedPulseHook hook(sw::detail::set_pulse_release_hook);

    driver->pulse_guide(0, 500);  // North
    REQUIRE(run_clock_until(clock, [&] { return hook.parked(); }, std::chrono::milliseconds(5000)));
    REQUIRE(mount.axis_running(2));      // the restore re-applied the 10 arcsec/s offset
    driver->set_declination_rate(20.0);  // Dec still busy: both writes are deferred
    driver->set_declination_rate(10.0);
    hook.release();
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(5000)));
    CHECK(mount.axis_running(2));  // the client's last rate is the one running

    auto stop = std::async(std::launch::async, [&] { driver->set_declination_rate(0.0); });  // Dec free now
    REQUIRE(run_clock_until(
        clock, [&] { return stop.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready; },
        std::chrono::milliseconds(5000)));
    stop.get();
    clock.advance(std::chrono::milliseconds(2000));
    clock.wait_for_woken_settled(kRendezvous);
    CHECK_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}

// #2431 review: the restore's applier drops the lock too. A DeclinationRate offset running before a Dec pulse is
// re-applied at its end through start_speed_motion_locked(), whose stop-wait polls the board with the lock
// released; a write there still finds Dec busy and is only stored, and the restore goes on to start the rate it read
// before the wait. The release compares against that rate, so it applies the write.
TEST_CASE("SkyWatcher async - a DeclinationRate write during a Dec pulse restore's stop-wait is applied (#2431)",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    driver->set_tracking(true);
    driver->set_declination_rate(10.0);  // continuous: the pulse end re-applies it
    REQUIRE(mount.axis_running(2));
    const int starts = mount.start_count(2);

    driver->pulse_guide(0, 500);  // North
    REQUIRE(run_clock_until(clock, [&] { return mount.start_count(2) > starts; }, std::chrono::milliseconds(5000)));
    // From here Dec reads running whatever it does: the restore's stop-wait keeps polling with the lock released.
    mount.hold_running(2, true);
    const int stops = mount.frames_seen('K');
    // The pulse end's stop, then the restore's stop-wait stop.
    REQUIRE(
        run_clock_until(clock, [&] { return mount.frames_seen('K') >= stops + 2; }, std::chrono::milliseconds(5000)));
    driver->set_declination_rate(0.0);  // lands in the stop-wait: Dec still busy, so only stored
    REQUIRE(driver->get_is_pulse_guiding());
    mount.hold_running(2, false);
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(5000)));
    clock.advance(std::chrono::milliseconds(2000));
    clock.wait_for_woken_settled(kRendezvous);
    CHECK_FALSE(mount.axis_running(2));  // the client's 0, not the 10 arcsec/s the restore started
    driver->set_connected(false);
}

// #2431 review: the release applies a write only while the pulse still owns its axis. A MoveAxis in the window takes
// the pulse over (supersede_pulse_locked(): a new pulse sequence and a cancelled slot, no join) and owns the axis
// from then on, and a rate written after it is stored for the MoveAxis's stop. The old body must send that axis
// nothing more: a re-apply would take the axis claim from the MoveAxis and stop or retime its motion.
TEST_CASE("SkyWatcher async - a pulse superseded in its release window sends its axis nothing (#2431)",
          "[skywatcher][async][pulseguide]") {
    // 1: an East pulse and RightAscensionRate. 2: a North pulse and DeclinationRate.
    const int channel = GENERATE(1, 2);
    CAPTURE(channel);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    driver->set_tracking(true);
    if (channel == 2) {
        driver->set_declination_rate(10.0);  // continuous: the pulse end re-applies it
        REQUIRE(mount.axis_running(2));
    }
    // Fires when the pulse body's thread has run to its end: the release is over.
    auto body_done = std::make_shared<std::promise<void>>();
    auto body_finished = body_done->get_future();
    auto fired = std::make_shared<std::atomic<bool>>(false);
    sw::set_pulse_spawn_for_testing(*driver, channel, [body_done, fired](std::function<void()> body) {
        return std::thread([body = std::move(body), body_done, fired] {
            body();
            if (!fired->exchange(true)) {
                body_done->set_value();
            }
        });
    });
    ParkedPulseHook hook(sw::detail::set_pulse_release_hook);

    driver->pulse_guide(channel == 1 ? 2 : 0, 500);
    REQUIRE(run_clock_until(clock, [&] { return hook.parked(); }, std::chrono::milliseconds(5000)));
    driver->move_axis(channel - 1, 1.0);  // takes the pulse over: the MoveAxis owns the axis from here
    REQUIRE_FALSE(driver->get_is_pulse_guiding());
    REQUIRE(mount.axis_running(channel));
    const int starts = mount.start_count(channel);
    const int stops = mount.stop_count(channel);
    const uint32_t move_period = mount.step_period(channel);
    if (channel == 1) {
        driver->set_right_ascension_rate(0.1);  // RA busy with the MoveAxis: stored for its stop
    } else {
        driver->set_declination_rate(20.0);  // Dec busy with the MoveAxis: stored for its stop
    }
    hook.release();
    REQUIRE(body_finished.wait_for(kRendezvous) == std::future_status::ready);
    CHECK(mount.start_count(channel) == starts);
    CHECK(mount.stop_count(channel) == stops);
    CHECK(mount.step_period(channel) == move_period);
    CHECK(mount.axis_running(channel));
    driver->set_connected(false);
}

// #2431 review: the supersede can also land inside the release's applier. A sub-floor rate written in the window
// makes the release stop the axis (the Dec offset running, or the RA drive) and poll it with the lock released. A
// MoveAxis there takes the axis and starts its motion. The old body then finds its claim lost, and it must leave the
// MoveAxis's commanded rate alone: the dead-reckoned position follows that rate until the next hardware read, and
// a sub-floor rate written over it froze the reported position while the axis slewed at 1 deg/s.
TEST_CASE("SkyWatcher async - a pulse superseded in its release's stop-wait keeps the MoveAxis rate (#2431)",
          "[skywatcher][async][pulseguide]") {
    // 1: an East pulse and RightAscensionRate. 2: a North pulse and DeclinationRate.
    const int channel = GENERATE(1, 2);
    CAPTURE(channel);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    driver->set_tracking(true);
    if (channel == 2) {
        driver->set_declination_rate(10.0);  // continuous: the pulse end re-applies it, so the release stops it
        REQUIRE(mount.axis_running(2));
    }
    auto body_done = std::make_shared<std::promise<void>>();
    auto body_finished = body_done->get_future();
    auto fired = std::make_shared<std::atomic<bool>>(false);
    sw::set_pulse_spawn_for_testing(*driver, channel, [body_done, fired](std::function<void()> body) {
        return std::thread([body = std::move(body), body_done, fired] {
            body();
            if (!fired->exchange(true)) {
                body_done->set_value();
            }
        });
    });
    ParkedPulseHook hook(sw::detail::set_pulse_release_hook);

    driver->pulse_guide(channel == 1 ? 2 : 0, 500);
    REQUIRE(run_clock_until(clock, [&] { return hook.parked(); }, std::chrono::milliseconds(5000)));
    // Sub-floor, and the axis is busy: only stored (RA also arms the duty rate and starts the duty worker).
    if (channel == 1) {
        driver->set_right_ascension_rate(0.99);
    } else {
        driver->set_declination_rate(0.1);
    }
    // The release's stop: the axis keeps reading running, so the body polls it with the lock released.
    mount.hold_running(channel, true);
    const int stops = mount.frames_seen('K');
    hook.release();
    REQUIRE(wait_until([&] { return mount.frames_seen('K') > stops; }, 3s));
    // The status poll, the body in its stop-wait sleep, and for RA the duty worker's tick.
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + (channel == 1 ? 2 : 1), kRendezvous));
    mount.hold_running(channel, false);
    driver->move_axis(channel - 1, 1.0);  // takes the pulse over and starts at once: the axis reads stopped
    REQUIRE_FALSE(driver->get_is_pulse_guiding());
    REQUIRE(mount.axis_running(channel));
    clock.advance(std::chrono::milliseconds(100));  // the old body wakes and finds its claim lost
    REQUIRE(body_finished.wait_for(kRendezvous) == std::future_status::ready);
    clock.wait_for_woken_settled(kRendezvous);

    const auto read = [&] { return channel == 1 ? driver->get_right_ascension() * 15.0 : driver->get_declination(); };
    // RA follows the host's sidereal time. Set the clock so it reads 359.5 deg here and crosses 0h during the measured
    // second, as it did in main CI on 9678fbee1: the case then pins the wrap on every run, not a few minutes a day.
    const ProbeGuard probe_guard(false);
    const double ra_deg = driver->get_right_ascension() * 15.0;
    const double shift_deg = std::fmod(359.5 - ra_deg + 360.0, 360.0);
    driver->set_utc_date(std::chrono::system_clock::now() +
                         std::chrono::duration_cast<std::chrono::system_clock::duration>(
                             std::chrono::duration<double>(shift_deg / 360.98564736629 * 86400.0)));
    const double axis_before = mount.axis_degrees(channel);
    const double before = read();
    elapse(clock, std::chrono::milliseconds(1000));
    const double axis_moved = mount.axis_degrees(channel) - axis_before;
    // RA wraps at 24 h: the move is the difference taken into -180..180 deg.
    const double reported_moved = std::remainder(read() - before, 360.0);
    CAPTURE(axis_moved, reported_moved);
    REQUIRE(std::abs(axis_moved) > 0.5);  // the MoveAxis slews at 1 deg/s
    // The model follows the axis (RA reads the sky, so its sign is the hemisphere's).
    CHECK(std::abs(std::abs(reported_moved) - std::abs(axis_moved)) < 0.1);
    driver->set_connected(false);
}

// #1706 review, then #2263: a Dec pulse sent into an async slew's landing hold used to dispatch
// before the restore and sit in its stop-wait while the post-slew rate check stopped and restarted
// RA. Since #2263 the slew owns both axes until it ends, so that pulse is refused with
// InvalidOperation and the check still restarts RA. A 1 deg slew lands with no refining goto, so
// the hold follows the landing waits.
TEST_CASE(
    "SkyWatcher async - a Dec pulse sent into the post-slew landing hold is refused and the rate check runs "
    "(#1706, #2263)",
    "[skywatcher][async][pulseguide][motion-owner]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    driver->set_tracking(true);
    REQUIRE(mount.axis_running(1));
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    std::atomic<bool> condemned{false};
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn &&
                message.find("Post-slew tracking restart") != std::string_view::npos) {
                condemned.store(true);
            }
        });
    mount.restart_tracking_at_wrong_rate(1, 1);  // the restore's ":J" latches at 2x, so the check stops RA

    driver->slew_to_coordinates_async(driver->get_right_ascension(), driver->get_declination() - 1.0);
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_in_goto(2); }, std::chrono::milliseconds(5000)));
    REQUIRE(run_clock_until(
        clock, [&] { return !mount.axis_in_goto(1) && !mount.axis_in_goto(2); }, std::chrono::milliseconds(20000)));
    const int ra_starts = mount.start_count(1);
    REQUIRE(advance_through(clock, std::chrono::milliseconds(500), std::chrono::milliseconds(10)));
    REQUIRE(mount.start_count(1) == ra_starts);  // in the hold: no refining goto, tracking not restarted yet
    REQUIRE_FALSE(mount.axis_running(1));
    const int dec_starts = mount.start_count(2);

    REQUIRE(driver->get_slewing());
    require_alpaca_error([&] { driver->pulse_guide(0, 500); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    REQUIRE(run_clock_until(clock, [&] { return condemned.load(); }, std::chrono::milliseconds(10000)));
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, std::chrono::milliseconds(10000)));
    clock.advance(std::chrono::milliseconds(2000));
    clock.wait_for_woken_settled(kRendezvous);
    CHECK(mount.start_count(2) == dec_starts);  // no pulse ever started Dec
    CHECK_FALSE(mount.axis_running(2));
    CHECK(mount.axis_running(1));  // the check restarted tracking
    driver->set_tracking(false);
    driver->set_connected(false);
}

// The same-axis no-op: reaping the Dec pulse here would leave Dec turning,
// because MoveAxis(Dec, 0) with no manual motion commands nothing.
TEST_CASE("SkyWatcher async - MoveAxis(Dec, 0) with no manual motion leaves a running Dec pulse to end itself (#630)",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);

    driver->pulse_guide(0, 3000);                                     // Dec North, 3 s
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // its hold is parked on the clock
    REQUIRE(advance_through(clock, std::chrono::milliseconds(500)));
    CHECK(mount.axis_running(2));
    driver->move_axis(1, 0.0);              // Dec, no manual motion: commands nothing
    CHECK(driver->get_is_pulse_guiding());  // the Dec pulse survives
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(5000)));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - SyncToCoordinates during a Dec pulse succeeds and does not leave Dec turning (#630)",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);

    driver->pulse_guide(0, 3000);                                     // Dec North, 3 s
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // its hold is parked on the clock
    REQUIRE(advance_through(clock, std::chrono::milliseconds(500)));
    CHECK(mount.axis_running(2));
    REQUIRE_NOTHROW(driver->sync_to_coordinates(driver->get_right_ascension(), driver->get_declination()));
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(5000)));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(mount.axis_running(1));  // tracking resumed after the sync
    driver->set_connected(false);
}

// open-astro#870: sync used to write ":E" to an axis MoveAxis was turning.
TEST_CASE("SkyWatcher async - SyncToCoordinates during a Dec MoveAxis jog is refused and leaves the jog running (#870)",
          "[skywatcher][async][moveaxis]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);

    driver->move_axis(1, 1.0);
    CHECK(mount.axis_running(2));
    require_alpaca_error([&] { driver->sync_to_coordinates(driver->get_right_ascension(), 20.0); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(mount.axis_running(2));  // the jog was neither stopped nor written to
    try {
        driver->sync_to_coordinates(1.0, 20.0);
        FAIL("sync during a jog must throw");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()).find("secondary (Dec)") != std::string::npos);
    }
    driver->move_axis(1, 0.0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - SyncToCoordinates during an RA MoveAxis jog with tracking off is refused (#870)",
          "[skywatcher][async][moveaxis]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(false);

    driver->move_axis(0, 1.0);
    CHECK(mount.axis_running(1));
    require_alpaca_error([&] { driver->sync_to_coordinates(1.0, 20.0); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(mount.axis_running(1));
    driver->move_axis(0, 0.0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a refused SyncToCoordinates during a Dec pulse leaves the pulse to end itself (#630)",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);

    driver->pulse_guide(0, 3000);                                     // Dec North, 3 s
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // its hold is parked on the clock
    REQUIRE(advance_through(clock, std::chrono::milliseconds(500)));
    CHECK(mount.axis_running(2));
    require_alpaca_error([&] { driver->sync_to_coordinates(25.0, 0.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_is_pulse_guiding());  // the refusal cancelled nothing
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(5000)));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a refused MoveAxis(Dec) during a Dec pulse leaves the pulse to end itself (#630)",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);

    driver->pulse_guide(0, 3000);                                     // Dec North, 3 s
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // its hold is parked on the clock
    REQUIRE(advance_through(clock, std::chrono::milliseconds(500)));
    CHECK(mount.axis_running(2));
    // Above the advertised AxisRates maximum (800x sidereal, ~3.34 deg/s).
    require_alpaca_error([&] { driver->move_axis(1, 1000.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_is_pulse_guiding());  // the refusal cancelled nothing
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(5000)));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// open-astro#306: the CONTROL for the hardware measurement on that issue.
// An EQ-AL55i Pro delivers 99.0% of a 5000 ms Dec pulse but only 47.6% of a
// 500 ms one, which fits a fixed per-start cost rather than a rate error.
// This fake has no start ramp -- Axis::advance() moves at rate_counts for
// the whole time the axis is running -- so a correct driver on a perfect
// board must deliver the same fraction at EVERY duration. That is what makes
// the hardware numbers attributable to the board rather than to the driver's
// dispatch, and it is where a compensation would be pinned: when the fake
// learns a start ramp, this case is what says the driver corrects for it.
// Tolerance is asymmetric: at least (rate x duration) - 1 count, at most
// + 3. A flat percentage band admits exactly one integer count value at
// 500 ms, pinning real axis-on time to a ~40 ms window and turning ordinary
// scheduling jitter into a flaky failure -- the first fix for that (a flat
// +-1 count) was itself still spent entirely on overshoot, since undershoot
// is structurally impossible here: the slot wait ctx.wait_for(remaining) never returns
// early and the fake starts integrating at ":J", before the driver's own
// dispatch cost is paid, so delivered counts can only be AT LEAST
// trunc(rate x duration) (Axis::advance()'s remainder carry keeps that
// floor under one count at any duration) and can exceed it by however long
// the slot wait's (ctx.wait_for) wakeup, the ":K" round trip and stop_axis()'s mutex
// acquisition take. A flat +-1 band therefore left ~70-90 ms of real budget
// entirely on the overshoot side while still failing on a few ms of it --
// four review rounds on open-astro#603 measured the same ~80 ms figure
// independently. -1/+3 keeps the tight lower bound that actually catches
// the regression this branch fixes (a ~21% shortfall does not survive -1)
// while giving overshoot the room the timing actually needs.
TEST_CASE("SkyWatcher async - Dec pulse delivery is flat across durations on a board with no start cost (#306)",
          "[skywatcher][async][pulseguide]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);  // east-pointing branch, as the cases above

    const double rate_deg_per_sec = driver->get_guide_rate().dec;
    REQUIRE(rate_deg_per_sec > 0.0);

    for (int duration : {500, 1000, 2000, 5000}) {
        for (int direction : {0, 1}) {  // North, South -- alternating, so the axis stays put
            const double before = mount.axis_degrees(2);
            driver->pulse_guide(direction, duration);
            // Both edges, not just the trailing one: a bare "not running" wait
            // is satisfied at t=0, before the task thread commands motion.
            REQUIRE(wait_until([&] { return mount.axis_running(2); }, 3s));
            REQUIRE(wait_until([&] { return !mount.axis_running(2); }, std::chrono::milliseconds(duration + 5000)));
            REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); },
                               std::chrono::milliseconds(duration + 5000)));

            const double moved_deg = std::abs(mount.axis_degrees(2) - before);
            const double expected_deg = rate_deg_per_sec * duration / 1000.0;
            const double counts_per_deg = mount.kCpr / 360.0;
            const double moved_counts = moved_deg * counts_per_deg;
            const double expected_counts = expected_deg * counts_per_deg;
            INFO("duration " << duration << " ms, direction " << direction << ": moved " << moved_counts
                             << " counts of " << expected_counts << " expected (" << moved_deg * 3600.0 << " arcsec of "
                             << expected_deg * 3600.0 << ")");
            // -1/+3 counts of rate x duration: undershoot is impossible (see
            // the header comment), so the lower bound stays at the fake's own
            // quantisation floor -- tight enough to catch the ~21% shortfall
            // this branch fixes -- while the upper bound absorbs the real
            // overshoot budget (ctx.wait_for wakeup + the ":K" round trip +
            // stop_axis()'s mutex) instead of spending a flat +-1 band
            // entirely on one side of a symmetric check.
            CHECK(moved_counts >= expected_counts - 1.0);
            CHECK(moved_counts <= expected_counts + 3.0);
        }
    }
    driver->set_connected(false);
}

// open-astro#306, hardware row: the case above proves the fake has no
// per-start cost using the DEFAULT profile (Wave 100i, 4,147,200 cpr,
// 14 MHz timer) -- geometry that has never belonged to the board the #306
// hardware numbers (48% at 500 ms, 99% at 5 s) were measured on. This repeats
// it against FakeMountProfile::eq_al55i(): 4,032,000 cpr RA / 3,600,000 Dec
// (the only profile here where the two axes differ), 16 MHz timer, mount
// code 0x09. Different cpr changes how many counts a given arcsecond of
// motion quantises to, so a rounding-driven bug in Axis::advance() could
// pass on one profile's numbers and fail on the other's -- this closes that
// gap rather than trusting the default profile to stand in for every board.
TEST_CASE("SkyWatcher async - Dec pulse delivery is flat across durations on the EQ-AL55i Pro's own geometry (#306)",
          "[skywatcher][async][pulseguide][al55i]") {
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::eq_al55i());
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);  // east-pointing branch, as the cases above

    const double rate_deg_per_sec = driver->get_guide_rate().dec;
    REQUIRE(rate_deg_per_sec > 0.0);

    for (int duration : {500, 1000, 2000, 5000}) {
        for (int direction : {0, 1}) {  // North, South -- alternating, so the axis stays put
            const double before = mount.axis_degrees(2);
            driver->pulse_guide(direction, duration);
            REQUIRE(wait_until([&] { return mount.axis_running(2); }, 3s));
            REQUIRE(wait_until([&] { return !mount.axis_running(2); }, std::chrono::milliseconds(duration + 5000)));
            REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); },
                               std::chrono::milliseconds(duration + 5000)));

            const double moved_deg = std::abs(mount.axis_degrees(2) - before);
            const double expected_deg = rate_deg_per_sec * duration / 1000.0;
            // Dec-axis cpr, NOT mount.kCpr (that's RA's) -- this is the one
            // profile here where the two differ.
            const double counts_per_deg = mount.kCprDec / 360.0;
            const double moved_counts = moved_deg * counts_per_deg;
            const double expected_counts = expected_deg * counts_per_deg;
            INFO("duration " << duration << " ms, direction " << direction << ": moved " << moved_counts
                             << " counts of " << expected_counts << " expected (" << moved_deg * 3600.0 << " arcsec of "
                             << expected_deg * 3600.0 << ")");
            // Same -1/+3 count rationale as the default-profile case above.
            CHECK(moved_counts >= expected_counts - 1.0);
            CHECK(moved_counts <= expected_counts + 3.0);
        }
    }
    driver->set_connected(false);
}

// open-astro#306: the EQ-AL55i Pro's owner read ":s1"/":s2" through
// CommandString(Raw=true) on 2026-09-22 and got "=000000" on both axes, twice
// -- a real zero, not the "!0" the fixture used to send for every board whose
// steps-per-worm is 0. A board that answers 0 and a board that rejects ":s"
// are different captures; the fake has to be able to reproduce both.
TEST_CASE("SkyWatcher async - ':s' replies match each captured board (#306)", "[skywatcher][async][al55i]") {
    SECTION("EQ-AL55i Pro answers zero on both axes") {
        FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::eq_al55i());
        REQUIRE(mount.ok());
        auto driver = connected_driver(mount);
        CHECK(driver->command_string(":s1", true) == "=000000");
        CHECK(driver->command_string(":s2", true) == "=000000");
        driver->set_connected(false);
    }
    SECTION("EQM-35 Pro answers 68266") {
        FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::eqm35_pro());
        REQUIRE(mount.ok());
        auto driver = connected_driver(mount);
        CHECK(driver->command_string(":s1", true) == "=AA0A01");  // 68266 = 0x010AAA
        driver->set_connected(false);
    }
    SECTION("Wave 100i rejects the command") {
        FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i());
        REQUIRE(mount.ok());
        auto driver = connected_driver(mount);
        CHECK(driver->command_string(":s1", true) == "!0");
        driver->set_connected(false);
    }
}

TEST_CASE("SkyWatcher async - MoveAxis stop task clears Slewing and restores tracking", "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);

    driver->move_axis(0, 2.0);
    REQUIRE(driver->get_slewing());
    driver->move_axis(0, 0.0);
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }, 10s));
    REQUIRE(wait_until([&] { return driver->get_tracking(); }, 5s));

    // MoveAxis(0) on an already-stationary axis stays a no-op.
    driver->move_axis(1, 0.0);
    REQUIRE_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// ITelescopeV4 AbortSlew: "In the case of MoveAxis() or SlewToAltAzAsync(),
// Tracking must be returned to the state before the slew stopped." AbortSlew
// cleared tracking_ whatever it aborted, so a MoveAxis jog stopped by AbortSlew
// left the mount untracked, and a later goto then landed untracked too.
TEST_CASE("SkyWatcher async - AbortSlew during an RA MoveAxis returns tracking to its earlier state",
          "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);

    driver->move_axis(0, 2.0);
    REQUIRE(driver->get_slewing());
    driver->abort_slew();
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }, 10s));
    REQUIRE(wait_until([&] { return driver->get_tracking() && mount.axis_running(1); }, 5s));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - AbortSlew during a Dec MoveAxis returns tracking to its earlier state",
          "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);

    driver->move_axis(1, 2.0);
    REQUIRE(driver->get_slewing());
    driver->abort_slew();
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }, 10s));
    REQUIRE_FALSE(mount.axis_running(2));
    REQUIRE(wait_until([&] { return driver->get_tracking() && mount.axis_running(1); }, 5s));
    driver->set_connected(false);
}

// open-astro#1341 item 1: a MoveAxis(RA, 0) stop body still polling when
// AbortSlew lands. AbortSlew restores tracking itself and cancels the stop
// body; before that, the body restored it a second time (another RA stop
// ahead of the restart). The restore must happen exactly once: AbortSlew's
// own instant stop plus the restore's one stop make two ':L'/':K' on RA.
TEST_CASE("SkyWatcher async - AbortSlew with a MoveAxis stop pending restarts tracking once", "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(mount.axis_running(1));

    driver->move_axis(0, 2.0);
    REQUIRE(mount.axis_running(1));
    mount.set_stop_ramp_ms(2000);  // the stop body is still polling when AbortSlew lands
    driver->move_axis(0, 0.0);
    REQUIRE(driver->get_slewing());
    const int starts_before = mount.start_count(1);
    const int stops_before = mount.stop_count(1);
    driver->abort_slew();

    // The cancelled stop body must not restore again; let the time its 5 s
    // timeout would have run to pass in virtual time to show it does not.
    run_clock_until(clock, [] { return false; }, std::chrono::milliseconds(9000));
    REQUIRE_FALSE(driver->get_slewing());
    CHECK(driver->get_tracking());
    CHECK(mount.axis_running(1));
    CHECK(mount.stop_count(1) - stops_before == 2);  // instant stop + one restore's stop
    CHECK(mount.start_count(1) - starts_before == 1);
    driver->set_connected(false);
}

namespace {
// Counts ERROR-level "telescope" log lines mentioning the #547 watchdog, so
// a case can assert it fired (or didn't) without depending on log text
// beyond the one word that identifies it.
struct WatchdogLogGuard {
    alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
    std::atomic<int> count{0};
    WatchdogLogGuard() {
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Error && component == "telescope" &&
                    message.find("watchdog") != std::string_view::npos) {
                    ++count;
                }
            });
    }
    ~WatchdogLogGuard() { alpacacore::logging::set_log_sink(previous); }
};
}  // namespace

// open-astro#743 rules 2 and 3: the MoveAxis(axis, 0) stop task polls the
// board's braking ramp through the slot wait (ctx.wait_for) and gives up at kAxisStopTimeout
// (5 s), both on the injected clock. The fake's ramp is on the same clock, so
// the poll sees the axis stop exactly when virtual time reaches the ramp's
// end, and the timeout fires at 5 s of virtual time while the board still
// reports the axis running. Dec is used so the MoveAxis START finds a
// stationary axis: a running one would go through stop_axis_and_wait_locked,
// whose poll now runs on the injected clock too.
TEST_CASE("SkyWatcher async - MoveAxis stop polls the ramp and times out on the injected clock (#743)",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);

    driver->move_axis(1, 1.0);  // Dec, degrees/sec
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, 3s));
    mount.set_stop_ramp_ms(800);
    driver->move_axis(1, 0.0);  // async stop: the task polls the ramp
    REQUIRE(driver->get_slewing());

    // Inside the ramp: Slewing stays true and no real time passes for it.
    REQUIRE(advance_through(clock, std::chrono::milliseconds(400)));
    CHECK(driver->get_slewing());
    CHECK(mount.axis_running(2));
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, std::chrono::milliseconds(1000)));
    CHECK_FALSE(mount.axis_running(2));
    CHECK(driver->get_tracking());

    // A ramp longer than the stop deadline: the task gives up at 5 s of
    // virtual time, with the board still ramping.
    mount.set_stop_ramp_ms(20000);
    driver->move_axis(1, 1.0);
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, 3s));
    driver->move_axis(1, 0.0);
    REQUIRE(driver->get_slewing());
    REQUIRE(advance_through(clock, std::chrono::milliseconds(4500)));
    CHECK(driver->get_slewing());
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, std::chrono::milliseconds(1000)));
    CHECK(mount.axis_running(2));  // the deadline, not the board, cleared Slewing

    clock.advance(std::chrono::seconds(20));  // end the ramp so the disconnect stop is instant
    driver->set_connected(false);
}

// Part 2 of #743: the synchronous axis stop-confirm poll (stop_axis_and_wait_locked,
// reached when MoveAxis starts on a running axis) sleeps and reads its 5 s
// deadline on the injected clock. The board's ramp is 20 s of virtual time, so
// the poll must give up at 5 s of VIRTUAL time; on a real-time poll virtual time
// does not move and the elapsed check below fails.
TEST_CASE("SkyWatcher async - the axis stop-confirm poll times out at 5 s of clock time (#743)",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(20000);
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    std::string error;
    const auto start = clock.now();
    REQUIRE(call_on_clock(
        clock,
        [&] {
            try {
                driver->move_axis(0, 2.0);  // RA is tracking: stop it first, wait for the board
            } catch (const std::exception& e) {
                error = e.what();
            }
        },
        std::chrono::milliseconds(8000)));
    const auto elapsed = clock.now() - start;
    CHECK(error.find("Timed out waiting for axis") != std::string::npos);
    CHECK(elapsed >= std::chrono::seconds(5));
    CHECK(elapsed < std::chrono::milliseconds(5500));

    clock.advance(std::chrono::seconds(25));  // end the ramp so the disconnect stop is instant
    driver->set_connected(false);
}

// open-astro#743: a reaper's cancel must not be lost between a parked task's
// predicate check and its block. The real condition_variable::wait_for hides a
// lost notify behind its timeout; the fake clock has no deadline of its own,
// so the task would stay parked until the next advance() and the reaper's join
// would hang with it. The pulse body waits through the AsyncOperation slot,
// which checks and blocks under the slot mutex that cancel() takes.
// FakeTaskClock's before_block hook holds the task in exactly that window
// while the reaper runs.
TEST_CASE("SkyWatcher async - a reaper's cancel is not lost between a parked task's check and its block (#743)",
          "[skywatcher][async][pulseguide]") {
    std::atomic<bool> at_window{false};
    std::atomic<int> fired{0};
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);

    // Only the status poll is parked on the clock (it sets no hook below and
    // is not woken), so the pulse task below is the first thread to reach it.
    REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));
    clock.set_before_block([&](const std::function<bool()>& pred) {
        if (fired.fetch_add(1) == 0) {
            at_window.store(true);
            // The slot runs the predicate and the block under its one mutex,
            // so the reaper's cancel() cannot even reach the flag until the
            // task blocks: hold the task in the window for a moment of real
            // time and let the outcome below say whether the cancel was lost.
            const auto give_up = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
            while (!pred() && std::chrono::steady_clock::now() < give_up) {
                std::this_thread::yield();
            }
        }
    });
    driver->pulse_guide(0, 2000);  // North: its hold parks on the clock
    REQUIRE(wait_until([&] { return at_window.load(); }, 3s));

    // The superseding pulse ends the parked one: cancel, wake, join -- with no
    // virtual time passing, so a lost wake leaves the join hanging.
    std::atomic<bool> reaped{false};
    std::thread reaper([&] {
        driver->pulse_guide(0, 300);
        reaped.store(true);
    });
    CHECK(wait_until([&] { return reaped.load(); }, 2s));

    // Whatever happened, reaching the hold's deadline wakes it, so the case
    // ends cleanly instead of hanging in a join.
    clock.advance(std::chrono::seconds(5));
    reaper.join();
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(1000)));
    driver->set_connected(false);
    driver.reset();
    clock.set_before_block(nullptr);
}

// open-astro#547: the client-silence motion watchdog. Written RED FIRST
// against unmodified code -- before TelescopeDriver grew
// note_client_activity()/stop_motion_if_client_silent(), this case (and the
// three below it) failed to COMPILE (no such member on TelescopeDriver),
// which is the compile-time form of red for a seam that does not exist yet.
TEST_CASE("SkyWatcher async - client-silence watchdog stops a moving axis after the interval",
          "[skywatcher][async][watchdog]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const uint32_t sidereal_period = mount.step_period(1);
    WatchdogLogGuard log_guard;

    const auto t0 = std::chrono::steady_clock::now();
    driver->note_client_activity(t0);
    driver->move_axis(0, 2.0);
    REQUIRE(wait_until([&] { return mount.axis_running(1) && mount.step_period(1) != sidereal_period; }, 3s));
    REQUIRE(driver->get_slewing());
    const int stops_before = mount.stop_count(1);

    REQUIRE(driver->stop_motion_if_client_silent(t0 + std::chrono::seconds(31), std::chrono::seconds(30)));

    // The watchdog stops the jog through AbortSlew, and ITelescopeV4 AbortSlew
    // returns Tracking to its state before a MoveAxis: tracking was on, so RA
    // goes back to the sidereal rate instead of standing still.
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }, 5s));
    CHECK(mount.stop_count(1) > stops_before);
    REQUIRE(wait_until(
        [&] { return driver->get_tracking() && mount.axis_running(1) && mount.step_period(1) == sidereal_period; },
        5s));
    CHECK_FALSE(mount.axis_running(2));
    CHECK(log_guard.count.load() == 1);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - client-silence watchdog never trips while a client keeps polling",
          "[skywatcher][async][watchdog]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    WatchdogLogGuard log_guard;

    const auto t0 = std::chrono::steady_clock::now();
    driver->note_client_activity(t0);
    driver->move_axis(0, 2.0);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    // A client polling every second (well inside the 30 s interval) must
    // never see the watchdog fire, however long the slew runs.
    for (int i = 1; i <= 45; ++i) {
        const auto tick = t0 + std::chrono::seconds(i);
        driver->note_client_activity(tick);
        REQUIRE_FALSE(driver->stop_motion_if_client_silent(tick, std::chrono::seconds(30)));
    }
    CHECK(mount.axis_running(1));
    CHECK(driver->get_slewing());
    CHECK(log_guard.count.load() == 0);

    driver->move_axis(0, 0.0);
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }, 10s));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - client-silence watchdog never trips a tracking-only mount",
          "[skywatcher][async][watchdog]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    WatchdogLogGuard log_guard;

    const auto t0 = std::chrono::steady_clock::now();
    driver->note_client_activity(t0);
    REQUIRE_FALSE(driver->get_slewing());
    const int stops_before = mount.stop_count(1);

    // Ten minutes of silence on a mount that is only tracking, never armed
    // because Slewing was never true.
    REQUIRE_FALSE(driver->stop_motion_if_client_silent(t0 + std::chrono::seconds(600), std::chrono::seconds(30)));

    CHECK(driver->get_tracking());
    CHECK(mount.stop_count(1) == stops_before);
    CHECK(log_guard.count.load() == 0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - client-silence watchdog never trips on a pulse guide", "[skywatcher][async][watchdog]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    WatchdogLogGuard log_guard;

    const auto t0 = std::chrono::steady_clock::now();
    driver->note_client_activity(t0);
    driver->pulse_guide(0, 3000);  // North, 3 s
    REQUIRE(driver->get_is_pulse_guiding());
    REQUIRE_FALSE(driver->get_slewing());

    REQUIRE_FALSE(driver->stop_motion_if_client_silent(t0 + std::chrono::seconds(31), std::chrono::seconds(30)));

    CHECK(log_guard.count.load() == 0);
    REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 10s));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - client-silence watchdog is disabled by a non-positive interval",
          "[skywatcher][async][watchdog]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    WatchdogLogGuard log_guard;

    const auto t0 = std::chrono::steady_clock::now();
    driver->note_client_activity(t0);
    driver->move_axis(0, 2.0);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    REQUIRE_FALSE(driver->stop_motion_if_client_silent(t0 + std::chrono::seconds(600), std::chrono::seconds(0)));
    CHECK(mount.axis_running(1));
    CHECK(log_guard.count.load() == 0);

    driver->move_axis(0, 0.0);
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }, 10s));
    driver->set_connected(false);
}

TEST_CASE(
    "SkyWatcher async - independent MoveAxis stops on both axes do not strand Slewing "
    "or block the RA tracking restore",
    "[skywatcher][async]") {
    // Regression (found during EQM-35 Pro hardware bring-up, 2026-09-06), fixed in two
    // steps:
    //
    // (1) The stop-completion machinery used to cancel+join a SINGLE thread shared by
    //     both axes. Stopping axis 1 while axis 0's stop task was still polling a
    //     ramping mount (CCDciel issues MoveAxis stop pairs ~44ms apart on button
    //     release -- see .github/instructions/skywatcher.instructions.md) cancelled the RA task before it reached
    //     manual_axis_slewing_[0] = false, stranding Slewing true FOREVER
    //     (get_hardware_slewing_locked() ORs both axes' flags) -- exactly the hardware
    //     symptom. Fixed: each axis now has its own stop slot (and generation).
    //
    // (2) That fix alone was not sufficient: the RA stop task's tracking-restore tail
    //     guarded itself with `motion_generation_ == stop_task_generation`, a counter
    //     bumped by EVERY motion command on EITHER axis. Dispatching the Dec stop
    //     bumped it for a reason unrelated to RA, so the RA tail read a mismatch and
    //     silently skipped restoring RA's tracking, even though Slewing correctly
    //     cleared. Fixed by applying the same `same_axis_owner` idiom already used by
    //     the duty-cycle worker: only treat a generation mismatch as a real
    //     supersession when something that can actually own THIS axis (goto/park/home/
    //     pulse-guide on this channel) is responsible for it.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);  // long enough for the second stop to race it
    auto driver = connected_driver(mount);
    driver->set_tracking(true);

    driver->move_axis(0, 2.0);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    driver->move_axis(1, 2.0);
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, 3s));

    driver->move_axis(0, 0.0);  // RA stop task starts polling; ramp takes 800ms
    driver->move_axis(1, 0.0);  // Dec stop dispatched almost immediately after

    // Under the old shared-thread bug this hung until the wait_until timeout
    // (Slewing stuck true forever); it must now clear promptly.
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }, 5s));
    // Under the (now-fixed) generation-counter bug, Slewing cleared correctly but
    // the RA axis stayed stopped on the mount despite Tracking still reading true.
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 5s));
    CHECK(driver->get_tracking());

    driver->set_connected(false);
}

TEST_CASE("SkyWatcher slot - a stop on one axis does not supersede the other axis's stop body",
          "[skywatcher][async][slot]") {
    // Each axis's MoveAxis(axis, 0) body runs in its own slot with its own
    // generation (decision 0006, pilot re-check 2): the Dec stop dispatched
    // while the RA body still polls must leave that body Current, so its tail
    // clears manual_axis_slewing_[0] and restores the RA drive. One generation
    // shared by both stop slots would mark the RA body Superseded and skip
    // both.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);

    REQUIRE(call_on_clock(clock, [&] { driver->move_axis(0, 2.0); }, std::chrono::milliseconds(5000)));
    REQUIRE(mount.axis_running(1));
    REQUIRE(call_on_clock(clock, [&] { driver->move_axis(1, 2.0); }, std::chrono::milliseconds(5000)));
    REQUIRE(mount.axis_running(2));

    REQUIRE(call_on_clock(
        clock, [&] { driver->move_axis(0, 0.0); },
        std::chrono::milliseconds(5000)));  // RA body starts polling; the ramp takes 800 ms
    REQUIRE(call_on_clock(
        clock, [&] { driver->move_axis(1, 0.0); },
        std::chrono::milliseconds(5000)));  // Dec body starts on the other slot

    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, std::chrono::milliseconds(5000)));
    REQUIRE(run_clock_until(
        clock, [&] { return mount.axis_running(1) && !mount.axis_running(2); }, std::chrono::milliseconds(5000)));
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher slot - a slew that replaces a FindHome in flight does not leave Slewing true",
          "[skywatcher][async][slot]") {
    // The slew slot starts the new body without waiting for the homing body,
    // so that body is Superseded and no longer clears homing_ itself: the
    // initiator's claim has to. A claim that leaves homing_ set reads Slewing
    // true for ever (the homing body, being Superseded, never clears it). A
    // slew during a park is refused at the gate, so FindHome is the other
    // body a slew can replace.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(1, 25.0);

    driver->find_home();
    REQUIRE(run_clock_until(
        clock, [&] { return mount.axis_running(1) || mount.axis_running(2); }, std::chrono::milliseconds(5000)));

    const double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 2.0 + 24.0, 24.0), 40.0);

    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, std::chrono::seconds(120)));
    CHECK_FALSE(driver->get_at_home());
    CHECK(std::abs(driver->get_declination() - 40.0) < 0.05);
    driver->set_connected(false);
}

namespace {

// Holds back the thread of every body started while it is closed, so a case
// can let a replaced body run its whole tail before the new body takes mutex_
// (the order that exposes a tail which writes without checking ownership).
// Declare it before the driver: the driver joins the gated threads.
// The destructor opens the gate and waits until every spawned thread has left
// it, since the driver may still hold threads that have not reached or left
// the gate when a helper's gate goes out of scope (open-astro#3180).
struct FakeSlotGate {
    std::mutex m;
    std::condition_variable cv;
    bool open = true;
    int inside = 0;  // threads spawned that have not left the gate yet; guarded by m
    // Test-only, null by default: runs on a spawned thread before it takes m.
    std::function<void()> before_enter;

    ~FakeSlotGate() {
        release();
        std::unique_lock<std::mutex> lock(m);
        cv.wait(lock, [this] { return inside == 0; });
    }

    std::function<std::thread(std::function<void()>)> spawn() {
        return [this](std::function<void()> f) {
            {
                std::lock_guard<std::mutex> lock(m);
                ++inside;  // counted before the thread exists, so the destructor waits for one not yet started
            }
            try {
                return std::thread([this, f = std::move(f)]() mutable {
                    if (before_enter) before_enter();
                    {
                        std::unique_lock<std::mutex> lock(m);
                        cv.wait(lock, [this] { return open; });
                        --inside;
                        cv.notify_all();
                    }
                    f();
                });
            } catch (...) {
                std::lock_guard<std::mutex> lock(m);
                --inside;
                throw;
            }
        };
    }
    void close() {
        std::lock_guard<std::mutex> lock(m);
        open = false;
    }
    void release() {
        {
            std::lock_guard<std::mutex> lock(m);
            open = true;
        }
        cv.notify_all();
    }
};

// Replaces the running goto with a second one while the new body's thread is
// held back, lets the replaced body run to its end, and returns whether
// Slewing still read true. `settle_s` > 0 puts the replaced body in the
// post-landing settle sleep (stage 2); 0 puts it at offset_ms after the mount
// stopped (stage 1). Stage 2 also requires that a rate write does not start
// the RA axis.
bool slewing_after_replaced_body_finishes(int settle_s, int offset_ms) {
    FakeSlotGate gate;
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    if (settle_s > 0) {
        driver->set_slew_settle_time(settle_s);
    }

    const double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 3.0 + 24.0, 24.0), 20.0);
    bool stopped = false;
    for (int i = 0; i < 4000 && !stopped; ++i) {
        REQUIRE(step_clock(clock, std::chrono::milliseconds(10)));
        stopped = !mount.axis_running(1) && !mount.axis_running(2) && driver->get_slewing();
    }
    REQUIRE(stopped);
    if (settle_s > 0) {
        // Slewing stays true to the end of the body, so the settle sleep is
        // reached by time: the landing waits take well under 700 ms.
        offset_ms = 700;
    }
    if (offset_ms > 0) {
        REQUIRE(advance_through(clock, std::chrono::milliseconds(offset_ms), std::chrono::milliseconds(10)));
    }

    gate.close();
    sw::set_slew_spawn_for_testing(*driver, gate.spawn());
    driver->slew_to_coordinates_async(std::fmod(lst - 1.0 + 24.0, 24.0), 35.0);

    // The replaced body is Superseded and parked on the clock or woken by the
    // replacement; give it time to run its tail while the new body is held.
    // 2.5 s of virtual time covers the longest settle.
    for (int i = 0; i < 5; ++i) {
        clock.advance(std::chrono::milliseconds(500));
        clock.wait_for_woken_settled(kRendezvous);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    bool slewing = driver->get_slewing();
    if (settle_s > 0) {
        // slewing_cached_ is invisible through Slewing here (the new call's
        // force window answers first) but it decides whether an axis is busy:
        // a resumed old tail that cleared it would let this rate write drive
        // the RA axis while the new goto is still waiting to start.
        const int before = mount.frames_seen();
        driver->set_right_ascension_rate(0.01);
        slewing = slewing && mount.frames_seen() == before;
    }

    gate.release();
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, std::chrono::seconds(120)));
    CHECK(std::abs(driver->get_declination() - 35.0) < 0.05);
    driver->set_connected(false);
    return slewing;
}

}  // namespace

// open-astro#3180: start_after_wait() let its gate go out of scope while
// the driver still held gated threads; a thread that reached the gate later
// locked a destroyed mutex and the process aborted.
TEST_CASE("SkyWatcher FakeSlotGate - destroying the gate waits for a spawned thread that has not reached it",
          "[skywatcher][async][slot]") {
    std::atomic<bool> entered{false};
    std::atomic<bool> ran{false};
    auto gate = std::make_unique<FakeSlotGate>();
    gate->close();
    gate->before_enter = [&entered] {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        entered = true;
    };
    std::thread body = gate->spawn()([&ran] { ran = true; });
    gate.reset();  // the helper returns; the driver still owns the thread
    CHECK(entered.load());
    body.join();
    CHECK(ran.load());
}

TEST_CASE("SkyWatcher slot - a slew started in the landing polls of another keeps Slewing true",
          "[skywatcher][async][slot]") {
    // The landing waits release mutex_. A new SlewToCoordinatesAsync that
    // claims the slot meanwhile marks the old body Superseded; when that body
    // resumes it must write nothing (it used to clear slewing_cached_ and the
    // new slew's force window, so Slewing read false right after the new
    // async call returned). The new body's thread is held back until the old
    // body has finished, which is the order that exposes the old tail; the
    // second slew is issued at several offsets across the polls and settles.
    for (int offset_ms = 0; offset_ms <= 440; offset_ms += 40) {
        CAPTURE(offset_ms);
        CHECK(slewing_after_replaced_body_finishes(0, offset_ms));
    }
}

TEST_CASE("SkyWatcher slot - a slew started in the settle sleep of another keeps Slewing true",
          "[skywatcher][async][slot]") {
    // With a slew settle time the old body sleeps after its landing writes,
    // then runs refine_goto_landing's tail. Replaced during that sleep, the
    // tail must not write slewing_cached_ = false over the new slew's window.
    CHECK(slewing_after_replaced_body_finishes(2, 0));
}

TEST_CASE("SkyWatcher async - AbortSlew cancels the slew task without a refinement re-goto", "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);

    double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 5.0 + 24.0, 24.0), 20.0);
    REQUIRE(driver->get_slewing());
    REQUIRE(advance_through(clock, std::chrono::milliseconds(400)));
    driver->abort_slew();
    REQUIRE_FALSE(driver->get_slewing());

    // The cancelled slew task must not fire a refinement goto afterwards.
    elapse(clock, std::chrono::milliseconds(1500));
    REQUIRE_FALSE(driver->get_slewing());
    REQUIRE_FALSE(mount.axis_running(1));
    REQUIRE_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - reads stay responsive while an axis stop is ramping", "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);  // real Wave axes take ~1 s to decelerate
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);

    REQUIRE(call_on_clock(clock, [&] { driver->move_axis(0, 2.0); }, std::chrono::milliseconds(5000)));
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    driver->move_axis(0, 0.0);  // async stop: the mount now ramps down for 800 ms

    // Issue #212: the stop-wait must RELEASE the driver mutex between polls,
    // so concurrent position reads answer promptly while the axis ramps.
    int slow_reads = 0;
    for (int i = 0; i < 6; ++i) {
        auto t0 = std::chrono::steady_clock::now();
        static_cast<void>(driver->get_right_ascension());
        static_cast<void>(driver->get_slewing());
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0);
        if (ms.count() > 250) {
            ++slow_reads;
        }
        REQUIRE(advance_through(clock, std::chrono::milliseconds(100)));  // 600 ms of the 800 ms ramp
    }
    REQUIRE(slow_reads == 0);
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, std::chrono::milliseconds(10000)));
    REQUIRE(run_clock_until(clock, [&] { return driver->get_tracking(); }, std::chrono::milliseconds(5000)));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - AbortSlew during the dispatch stop-wait kills the goto", "[skywatcher][async]") {
    // PR #216 review race: a goto dispatch stop-waits a ramping axis with the
    // mutex released; an AbortSlew landing in that window must supersede the
    // dispatch — the old code re-commanded the aborted goto afterwards.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);  // wide unlock window during dispatch
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);  // RA axis moving: dispatch must stop-wait it

    double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 4.0 + 24.0, 24.0), 30.0);
    // Abort while the dispatch is still ramping the RA axis down.
    REQUIRE(advance_through(clock, std::chrono::milliseconds(200)));
    driver->abort_slew();
    REQUIRE_FALSE(driver->get_slewing());
    int ra_starts = mount.start_count(1);
    int dec_starts = mount.start_count(2);

    // The superseded dispatch must never re-command the goto — not even a
    // brief start-then-stop burst: NO ":J" may reach the controller after
    // AbortSlew returned (PR #216 round-2 finding).
    elapse(clock, std::chrono::milliseconds(2000));
    REQUIRE(mount.start_count(1) == ra_starts);
    REQUIRE(mount.start_count(2) == dec_starts);
    REQUIRE_FALSE(driver->get_slewing());
    REQUIRE_FALSE(mount.axis_running(1));
    REQUIRE_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - NaN slew is rejected before any motion command (#574)", "[skywatcher][async]") {
    // #574: validate_ra_dec used `x < min || x > max`, which is false for
    // NaN, so a NaN declination reached the goto dispatch and started
    // motion. Pin that it is rejected before slewing_cached_ is set and
    // before any ":J" start command reaches the controller.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);

    int ra_starts_before = mount.start_count(1);
    int dec_starts_before = mount.start_count(2);

    require_alpaca_error([&] { driver->slew_to_coordinates_async(std::nan(""), 0.0); },
                         alpacacore::AlpacaError::InvalidValue);

    REQUIRE_FALSE(driver->get_slewing());
    REQUIRE(mount.start_count(1) == ra_starts_before);
    REQUIRE(mount.start_count(2) == dec_starts_before);
    require_alpaca_error([&] { driver->get_target_declination(); }, alpacacore::AlpacaError::ValueNotSet);

    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - superseded dispatch neither strands nor clobbers the other axis", "[skywatcher][async]") {
    // PR #216 rounds 4+6: when RA's stop-wait is superseded mid-dispatch,
    // the dispatch must abort without emitting stale stops — a MoveAxis that
    // legitimately claimed Dec during the wait keeps its motion (round 6),
    // and the abandoned dispatch leaves no inconsistent Slewing/tracking
    // bookkeeping behind (round 4).
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);

    double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 3.0 + 24.0, 24.0), 25.0);
    // While the dispatch stop-waits the ramping RA axis, a concurrent client
    // starts a Dec MoveAxis — bumping the generation and claiming the axes.
    REQUIRE(advance_through(clock, std::chrono::milliseconds(200)));
    driver->move_axis(1, 1.0);
    int dec_stops_after_claim = mount.stop_count(2);

    // Dec's fresh motion must SURVIVE the aborted dispatch: no stale stop.
    elapse(clock, std::chrono::milliseconds(1500));
    REQUIRE(mount.stop_count(2) == dec_stops_after_claim);
    REQUIRE(mount.axis_running(2));
    REQUIRE(driver->get_slewing());  // the manual Dec motion reports Slewing

    // And the normal MoveAxis stop path still cleans up consistently.
    driver->move_axis(1, 0.0);
    REQUIRE(run_clock_until(clock, [&] { return !mount.axis_running(2); }, std::chrono::milliseconds(10000)));
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, std::chrono::milliseconds(10000)));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - MoveAxis stop restore yields to a newer tracking command", "[skywatcher][async]") {
    // PR #216 round-5 finding: the MoveAxis(0) background restore-tracking
    // task must not re-start tracking that a concurrent SetTracking(false)
    // stopped while the task was polling the deceleration.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);

    // The RA axis is tracking: the start stops it first and waits on the clock.
    REQUIRE(call_on_clock(clock, [&] { driver->move_axis(0, 2.0); }, std::chrono::milliseconds(5000)));
    REQUIRE(driver->get_slewing());
    driver->move_axis(0, 0.0);  // async stop; restore task polls the ramp
    REQUIRE(advance_through(clock, std::chrono::milliseconds(200)));
    // A newer motion command supersedes the restore; its own stop waits on the clock.
    REQUIRE(call_on_clock(clock, [&] { driver->set_tracking(false); }, std::chrono::milliseconds(5000)));

    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, std::chrono::milliseconds(10000)));
    clock.advance(std::chrono::milliseconds(1500));  // mount motion only: a restore would have started by now
    REQUIRE_FALSE(driver->get_tracking());
    REQUIRE(wait_until([&] { return !mount.axis_running(1); }, 5s));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - MoveAxis stop restore tail running inside an in-flight SetTracking(false)",
          "[skywatcher][async]") {
    // Issue #535, interleaved by hand. The mount's braking ramp ends at 800 ms
    // (a second stop does not extend it). The restore task polls on 50 ms
    // multiples; SetTracking(false) starts at 225 ms, so its polls fall on
    // 25 ms offsets and it is parked, mutex released, when the restore task
    // sees the axis stopped at 800 ms. The restore tail runs inside that window.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(call_on_clock(clock, [&] { driver->move_axis(0, 2.0); }, std::chrono::milliseconds(5000)));
    driver->move_axis(0, 0.0);
    REQUIRE(advance_through(clock, std::chrono::milliseconds(225), std::chrono::milliseconds(25)));

    std::atomic<bool> finished{false};
    std::string thrown;
    std::thread caller([&] {
        try {
            driver->set_tracking(false);
        } catch (const std::exception& e) {
            thrown = e.what();
        }
        finished = true;
    });
    // Step only once the caller is parked beside the restore task and the
    // poller, so its polls keep the 25 ms offset from the restore task's.
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 2, kRendezvous));
    bool stepped = true;
    for (int steps = 0; steps < 80 && !finished.load() && stepped; ++steps) {
        stepped = step_clock(clock, std::chrono::milliseconds(25));
    }
    const bool done = wait_until([&] { return finished.load(); }, 2s);
    caller.join();
    REQUIRE(done);
    CHECK(thrown.empty());
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, std::chrono::milliseconds(10000)));
    elapse(clock, std::chrono::milliseconds(1500));
    REQUIRE_FALSE(driver->get_tracking());
    REQUIRE(wait_until([&] { return !mount.axis_running(1); }, 5s));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - DeclinationRate drives Dec with the east-branch sign", "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);

    // At the power-on position the Dec axis angle is 0 (east branch, a2 >= 0),
    // where dec = 90 - a2: +DeclinationRate must move the axis NEGATIVE.
    driver->set_declination_rate(10.0);  // arcsec/s, well above the ~0.26 floor
    REQUIRE(driver->get_declination_rate() == 10.0);
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, 3s));
    double start = mount.physical_degrees(2);
    elapse(clock, std::chrono::milliseconds(2000));
    double moved_arcsec = (mount.physical_degrees(2) - start) * 3600.0;
    REQUIRE(moved_arcsec < -10.0);
    REQUIRE(moved_arcsec > -40.0);

    // Zeroing the rate stops the offset motion.
    driver->set_declination_rate(0.0);
    REQUIRE(run_clock_until(clock, [&] { return !mount.axis_running(2); }, std::chrono::milliseconds(5000)));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - RightAscensionRate offset is subtracted from the drive", "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    // +10 s/sidereal-s = +150 arcsec/s of RA drift; sidereal is ~15 arcsec/s,
    // so the RA axis must REVERSE (RA = LST - HA -> offset subtracts).
    driver->set_right_ascension_rate(10.0);
    REQUIRE(driver->get_right_ascension_rate() == 10.0);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    double start = mount.physical_degrees(1);
    elapse(clock, std::chrono::milliseconds(1500));
    REQUIRE(mount.physical_degrees(1) < start);

    driver->set_right_ascension_rate(0.0);
    elapse(clock, std::chrono::milliseconds(500));
    double resume = mount.physical_degrees(1);
    elapse(clock, std::chrono::milliseconds(1500));
    REQUIRE(mount.physical_degrees(1) > resume);  // back to plain sidereal
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - rate offsets require Sidereal and zero on drive-rate change", "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);

    driver->set_tracking_rate(1);  // Lunar
    require_alpaca_error([&] { driver->set_declination_rate(1.0); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->set_right_ascension_rate(1.0); }, alpacacore::AlpacaError::InvalidOperation);

    driver->set_tracking_rate(0);  // Sidereal
    driver->set_declination_rate(5.0);
    driver->set_right_ascension_rate(2.0);
    driver->set_tracking_rate(1);  // ASCOM: drive-rate change zeroes offsets
    REQUIRE(driver->get_declination_rate() == 0.0);
    REQUIRE(driver->get_right_ascension_rate() == 0.0);
    REQUIRE(wait_until([&] { return !mount.axis_running(2); }, 5s));
    driver->set_connected(false);
}

namespace {

// #2889: the messages a case logs at or above `level`, from every driver thread. `on_trace` sees each message first
// and may throw from it (decision of the #2877 lead: a non-std throw from a log line reaches a catch (...) arm).
class PulseLogCapture {
public:
    explicit PulseLogCapture(alpacacore::logging::LogLevel level,
                             std::function<void(std::string_view)> on_message = nullptr)
        : on_message_(std::move(on_message)),
          sink_(level, [this](alpacacore::logging::LogLevel, std::string_view message) {
              {
                  std::lock_guard<std::mutex> lock(mutex_);
                  messages_.emplace_back(message);
              }
              if (on_message_) on_message_(message);
          }) {}
    bool has_prefix(std::string_view prefix) {
        std::lock_guard<std::mutex> lock(mutex_);
        return std::any_of(messages_.begin(), messages_.end(),
                           [&](const std::string& m) { return m.rfind(prefix, 0) == 0; });
    }

private:
    std::mutex mutex_;
    std::vector<std::string> messages_;
    std::function<void(std::string_view)> on_message_;
    alpacacore::test::CaseLogSink sink_;
};

// A wrapper that reports the link as lost an hour ago, on the wall clock, so a connect stops a surviving axis.
class HourOutageWrapper : public sw::SkyWatcherProtocolWrapper {
public:
    std::optional<std::chrono::steady_clock::time_point> consume_link_lost_at() override {
        return std::chrono::steady_clock::now() - std::chrono::hours(1);
    }
};

// The text IsPulseGuiding raises as a DriverException, empty when it answers (#4328).
std::string failed_pulse_error(alpacacore::TelescopeDriver& driver) {
    std::string text;
    const int code = alpacacore::test::error_code_of([&] { static_cast<void>(driver.get_is_pulse_guiding()); }, &text);
    CHECK((code == 0 || code == alpacacore::AlpacaError::DriverException));
    return code == 0 ? std::string() : text;
}

struct PulseHooksReset {
    ~PulseHooksReset() {
        sw::detail::set_pulse_dispatch_failure_hook(nullptr);
        sw::detail::set_pulse_stop_hook(nullptr);
    }
};

}  // namespace

// #2889: the dispatch ":J" after the live ":I" fails with a non-std error, and so does every drive-rate restore (a
// non-std error, then two refusals): the pulse logs that RA may still run at the guide rate.
TEST_CASE("SkyWatcher async - an RA pulse whose dispatch and every drive-rate restore fail logs the runaway risk",
          "[skywatcher][async][pulse]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    std::atomic<int> relatches{0};
    PulseLogCapture log(alpacacore::logging::LogLevel::Trace, [&](std::string_view message) {
        if (message.rfind("MC :J1 -> ", 0) != 0) return;
        const int n = ++relatches;
        if (n <= 2) throw 7;                                       // the dispatch, then the first restore
        if (n <= 4) throw std::runtime_error("board refused :J");  // the second and third restores
    });
    driver->pulse_guide(2, 300);  // East: an in-place rate change on the tracking RA axis
    REQUIRE(wait_until([&] { return log.has_prefix("PulseGuide dispatch failed AFTER the RA pulse rate"); }, 8s));
    CHECK(log.has_prefix("PulseGuide dispatch failed with unknown exception"));
    CHECK(relatches.load() == 4);
    CHECK(
        log.has_prefix("PulseGuide dispatch failed AFTER the RA pulse rate was written and the drive-rate restore "
                       "failed 3 times: RA may be running at the guide rate: board refused :J"));
    // #4328: IsPulseGuiding says it too. RA still counts as tracking, so Slewing stays false.
    CHECK(wait_until([&] { return !failed_pulse_error(*driver).empty(); }, 5s));
    CHECK(failed_pulse_error(*driver).starts_with("PulseGuide failed and could not restore the RA drive rate"));
    CHECK_FALSE(driver->get_slewing());
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

// #2889: a MoveAxis that takes RA after a failed pulse dispatch, before the drive-rate recovery, keeps its rate:
// the recovery writes nothing.
TEST_CASE("SkyWatcher async - a MoveAxis that takes RA after a failed pulse dispatch keeps its rate",
          "[skywatcher][async][pulse]") {
    PulseHooksReset reset;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    ParkedPulseHook hook(sw::detail::set_pulse_dispatch_failure_hook);
    mount.reject_start_motion(1, 1);  // the dispatch ":J" after the live ":I"
    driver->pulse_guide(2, 800);
    REQUIRE(hook.wait_parked(std::chrono::seconds(5)));
    driver->move_axis(0, 1.0);
    const int rate_writes = mount.frames_seen('I');
    hook.release();
    driver->set_connected(false);  // joins the pulse body
    CHECK(mount.frames_seen('I') == rate_writes);
}

// #2889: a RightAscensionRate written while an RA pulse ends is applied when the pulse releases RA. That apply
// fails with the locks released (here: the rate-applied check's start), and the release logs it and goes on.
TEST_CASE("SkyWatcher async - an RA rate re-apply that fails as a pulse releases RA is logged",
          "[skywatcher][async][pulse]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    PulseLogCapture log(alpacacore::logging::LogLevel::Warn);
    {
        ParkedPulseHook hook(sw::detail::set_pulse_release_hook);
        driver->pulse_guide(2, 300);
        REQUIRE(hook.wait_parked(std::chrono::seconds(5)));
        driver->set_right_ascension_rate(0.3);  // deferred: the pulse still owns RA
        sw::set_rate_verify_before_start_hook_for_testing(*driver,
                                                          [] { throw std::runtime_error("no rate check today"); });
        const int rate_writes = mount.frames_seen('I');
        hook.release();
        CHECK(wait_until([&] { return log.has_prefix("Pulse end: failed to re-apply the RA drive rate"); }, 5s));
        CHECK(mount.frames_seen('I') == rate_writes + 1);
    }
    CHECK(log.has_prefix("Pulse end: failed to re-apply the RA drive rate: no rate check today"));
    sw::set_rate_verify_before_start_hook_for_testing(*driver, {});
    driver->set_connected(false);
}

// #2889: the Dec sibling: a DeclinationRate written while a Dec pulse ends is applied at the release; the board
// refuses its start, and the release logs it.
TEST_CASE("SkyWatcher async - a DeclinationRate apply refused as a pulse releases Dec is logged",
          "[skywatcher][async][pulse]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    driver->set_declination_rate(10.0);
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, 3s));
    PulseLogCapture log(alpacacore::logging::LogLevel::Warn);
    {
        ParkedPulseHook hook(sw::detail::set_pulse_release_hook);
        driver->pulse_guide(0, 300);  // North: Dec
        REQUIRE(hook.wait_parked(std::chrono::seconds(5)));
        driver->set_declination_rate(20.0);  // deferred: the pulse still owns Dec
        mount.reject_start_motion(2, 1);
        hook.release();
        CHECK(wait_until([&] { return log.has_prefix("Pulse end: failed to apply the Dec rate offset"); }, 5s));
    }
    driver->set_declination_rate(0.0);
    driver->set_connected(false);
}

// #2889: a Dec pulse that ends over a DeclinationRate offset re-applies it; the board refuses that start, and the
// pulse logs it and still ends.
TEST_CASE("SkyWatcher async - a Dec pulse whose rate offset restore is refused at its end is logged",
          "[skywatcher][async][pulse]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    driver->set_declination_rate(10.0);
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, 3s));
    PulseLogCapture log(alpacacore::logging::LogLevel::Warn);
    const int starts = mount.start_count(2);
    driver->pulse_guide(0, 300);
    REQUIRE(wait_until([&] { return mount.start_count(2) > starts; }, 3s));  // the pulse's own start
    mount.reject_start_motion(2, 1);                                         // the offset's restart at the end
    CHECK(wait_until([&] { return log.has_prefix("Pulse end: failed to restore Dec rate offset"); }, 5s));
    CHECK(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 5s));
    driver->set_declination_rate(0.0);
    driver->set_connected(false);
}

// #2889: Tracking=false lands just before an RA pulse releases its axis, and the board refuses the three stops the
// release sends after it: the pulse logs that RA may still move and Slewing reads true.
TEST_CASE("SkyWatcher async - a pulse whose stop after Tracking=false is refused three times flags RA moving",
          "[skywatcher][async][pulse]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    PulseLogCapture log(alpacacore::logging::LogLevel::Error);
    {
        ParkedPulseHook hook(sw::detail::set_pulse_release_hook);
        driver->pulse_guide(2, 300);
        REQUIRE(hook.wait_parked(std::chrono::seconds(5)));
        driver->set_tracking(false);
        REQUIRE_FALSE(mount.axis_running(1));
        const int stops = mount.frames_seen('K');
        mount.reject_ramped_stops(1, 3);
        hook.release();
        CHECK(wait_until([&] { return log.has_prefix("Pulse: failed to stop RA after Tracking=false (3 attempts)"); },
                         5s));
        CHECK(mount.frames_seen('K') == stops + 3);
    }
    CHECK(driver->get_slewing());
    CHECK(failed_pulse_error(*driver).starts_with("PulseGuide could not stop RA after Tracking=false"));  // #4328
    driver->set_connected(false);
}

// #2889 (#1720): a sub-floor RightAscensionRate written between an in-place restore's ":I" and its ":J" hands RA to
// the duty drive at once: the restore stops RA, with no rate check that would hold the pulse on the clock.
TEST_CASE("SkyWatcher async - a sub-floor RA rate written inside a pulse restore stops RA for the duty drive",
          "[skywatcher][async][pulse]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    ParkedPulseHook hook(sw::detail::set_pulse_restore_hook);
    driver->pulse_guide(2, 1500);  // long enough for the rate checks
    REQUIRE(run_clock_until(clock, [&] { return hook.parked(); }, std::chrono::milliseconds(6000)));
    driver->set_right_ascension_rate(0.995);  // deferred; below the slow-mode floor
    const int stops = mount.stop_count(1);
    hook.release();
    // No clock advance: only a restore that skips the post-stop rate check reaches the stop.
    CHECK(wait_until([&] { return mount.stop_count(1) > stops; }, 3s));
    driver->set_right_ascension_rate(0.0);
    driver->set_connected(false);
}

// #2889: a MoveAxis that takes Dec just before a pulse's end-of-pulse stop: the pulse sends Dec nothing more.
TEST_CASE("SkyWatcher async - a pulse taken over just before its end stop sends its axis nothing",
          "[skywatcher][async][pulse]") {
    PulseHooksReset reset;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    int stops = 0;
    {
        ParkedPulseHook hook(sw::detail::set_pulse_stop_hook);
        driver->pulse_guide(0, 300);  // North: Dec, tracking off
        REQUIRE(hook.wait_parked(std::chrono::seconds(5)));
        driver->move_axis(1, 1.0);
        stops = mount.stop_count(2);
        hook.release();
        driver->set_connected(false);  // joins the pulse body; sends its own stop
    }
    CHECK(mount.stop_count(2) == stops + 1);
}

// #2889: the dispatch rate check of a long RA pulse wakes only after the whole pulse length (a late wake): the pulse
// holds no longer and restores the drive at once.
TEST_CASE("SkyWatcher async - a pulse whose dispatch rate check outlasts it restores at once",
          "[skywatcher][async][pulse]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const uint32_t drive_period = mount.step_period(1);
    driver->pulse_guide(2, 1500);
    REQUIRE(wait_until([&] { return mount.step_period(1) != drive_period; }, 3s));
    REQUIRE(step_clock(clock, std::chrono::milliseconds(5000)));  // the settle
    REQUIRE(step_clock(clock, std::chrono::milliseconds(5000)));  // the sample window
    CHECK(wait_until([&] { return mount.step_period(1) == drive_period; }, 3s));
    driver->set_connected(false);
}

// #2889: a pulse stop that fails with a non-std error is retried like any other failed stop.
TEST_CASE("SkyWatcher async - a pulse stop that fails with a non-std error is retried", "[skywatcher][async][pulse]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    std::atomic<bool> armed{false};
    PulseLogCapture log(alpacacore::logging::LogLevel::Trace, [&](std::string_view message) {
        if (message.rfind("MC :K2 -> ", 0) == 0 && armed.exchange(false)) throw 7;
    });
    const int starts = mount.start_count(2);
    driver->pulse_guide(0, 300);
    REQUIRE(wait_until([&] { return mount.start_count(2) > starts; }, 3s));
    const int stops = mount.stop_count(2);
    armed = true;
    REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 5s));
    CHECK_FALSE(armed.load());
    CHECK(mount.stop_count(2) == stops + 2);
    CHECK_FALSE(log.has_prefix("PulseGuide STOP FAILED"));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// #2889: a newer pulse takes Dec while the old pulse waits to retry its refused stop: the old pulse ends quietly,
// with no runaway report, and the newer one owns the axis.
TEST_CASE("SkyWatcher async - a pulse taken over while it waits to retry its stop reports no runaway",
          "[skywatcher][async][pulse]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    PulseLogCapture log(alpacacore::logging::LogLevel::Error);
    driver->pulse_guide(0, 500);
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(1000)));
    mount.reject_ramped_stops(2, 1);  // the pulse-end stop only (the dispatch stop-wait is done)
    const int stops = mount.frames_seen('K');
    REQUIRE(run_clock_until(clock, [&] { return mount.frames_seen('K') > stops; }, std::chrono::milliseconds(2000)));
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // the retry wait
    driver->pulse_guide(0, 500);
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(4000)));
    CHECK_FALSE(log.has_prefix("PulseGuide STOP FAILED"));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// #2889: a connect that stops an axis nobody controls confirms the stop by polling; a poll that fails is retried.
TEST_CASE("SkyWatcher async - a connect stop-confirm whose status read fails keeps polling",
          "[skywatcher][async][relink]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    mount.set_axis_running(1, true);
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 51.477833, -0.0015, 42.0,
                                                  std::make_unique<HourOutageWrapper>());
    std::atomic<bool> stop_seen{false};
    std::atomic<bool> failed{false};
    {
        PulseLogCapture log(alpacacore::logging::LogLevel::Trace, [&](std::string_view message) {
            if (message.rfind("MC :K1 -> ", 0) == 0) stop_seen = true;
            if (message.rfind("MC :f1 -> ", 0) == 0 && stop_seen.load() && !failed.exchange(true)) {
                throw std::runtime_error("status read lost");
            }
        });
        driver->set_connected(true);
        CHECK(log.has_prefix("stop_surviving_axis_locked: transient poll failure: status read lost"));
    }
    CHECK(failed.load());
    CHECK(driver->get_connected());
    CHECK_FALSE(mount.axis_running(1));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - Dec pulse guide restores an active DeclinationRate offset", "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);  // east branch, well away from the pole

    driver->set_declination_rate(10.0);  // continuous (above-floor) offset
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, 3s));

    driver->pulse_guide(0, 600);                                      // North pulse pre-empts the offset motion
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // its hold is parked on the clock
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(2000)));

    // The offset motion must resume by itself after the pulse ends.
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, 3s));
    double start = mount.physical_degrees(2);
    clock.advance(std::chrono::milliseconds(1500));                // mount motion only: no driver wait is crossed
    REQUIRE((mount.physical_degrees(2) - start) * 3600.0 < -7.0);  // still ~-10 as/s
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - MoveAxis Dec stop restores an active DeclinationRate offset", "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);  // east branch, well away from the pole

    driver->set_declination_rate(10.0);
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, 3s));

    driver->move_axis(1, 1.0);                      // manual Dec nudge
    clock.advance(std::chrono::milliseconds(300));  // mount motion only
    driver->move_axis(1, 0.0);                      // stop task must re-apply the offset
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, std::chrono::milliseconds(10000)));

    REQUIRE(run_clock_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(5000)));
    double start = mount.physical_degrees(2);
    clock.advance(std::chrono::milliseconds(1500));  // mount motion only
    REQUIRE((mount.physical_degrees(2) - start) * 3600.0 < -7.0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - sub-floor DeclinationRate duty-cycles the axis", "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);

    int starts = mount.start_count(2);
    int stops = mount.stop_count(2);
    driver->set_declination_rate(0.1);  // below the ~0.26 arcsec/s slow-mode floor
    // ~1.0s bursts on a 3s period: expect at least two on/off cycles in 7.5s
    // of virtual time (the burst end and the next start are clock deadlines).
    REQUIRE(run_clock_until(
        clock, [&] { return mount.start_count(2) >= starts + 2 && mount.stop_count(2) >= stops + 2; },
        std::chrono::milliseconds(7500)));

    // Tracking off stops the bursts (the worker exits instead of idling).
    driver->set_tracking(false);
    REQUIRE(wait_until([&] { return !mount.axis_running(2); }, 5s));
    int idle_starts = mount.start_count(2);
    clock.advance(std::chrono::milliseconds(3500));  // more than a duty period: nothing may start
    REQUIRE_FALSE(wait_until([&] { return mount.start_count(2) != idle_starts; }, 300ms));
    REQUIRE(mount.start_count(2) == idle_starts);

    // Tracking back on resumes duty-cycling from the stored DeclinationRate.
    driver->set_tracking(true);
    REQUIRE(
        run_clock_until(clock, [&] { return mount.start_count(2) > idle_starts; }, std::chrono::milliseconds(7500)));

    driver->set_declination_rate(0.0);
    REQUIRE(wait_until([&] { return !mount.axis_running(2); }, 5s));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher AbortSlew resumes a sub-floor Dec tracking burst as soon as a jog ends",
          "[skywatcher][async][duty][abort]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    driver->set_declination_rate(0.1);
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, kRendezvous));
    const int first_burst = mount.start_count(2);
    REQUIRE(run_clock_until(clock, [&] { return !mount.axis_running(2); }, 1800ms));
    REQUIRE(mount.start_count(2) == first_burst);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    const int with_jog = mount.start_count(2);
    driver->abort_slew();
    REQUIRE(driver->get_tracking());
    CHECK(wait_until([&] { return mount.start_count(2) > with_jog; }, kRendezvous));
    CHECK(mount.axis_running(2));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - duty burst end does not truncate a concurrent Dec pulse", "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);

    // 0.2 arcsec/s is sub-floor: ~2.2 s bursts on a 3 s period, so a pulse
    // dispatched 1.4 s into a burst overlaps the burst's own end-of-burst stop.
    driver->set_declination_rate(0.2);
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, 7500ms));
    REQUIRE(advance_through(clock, std::chrono::milliseconds(1400)));

    double before = mount.physical_degrees(2);
    driver->pulse_guide(0, 1500);  // North, 1.5 s at the 0.5x default rate
    REQUIRE(driver->get_is_pulse_guiding());
    // Mid-pulse (after the burst's off-timer has fired) the axis must still run.
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 2, kRendezvous));  // the duty tick and the pulse hold
    REQUIRE(advance_through(clock, std::chrono::milliseconds(1000)));
    REQUIRE(driver->get_is_pulse_guiding());
    REQUIRE(mount.axis_running(2));
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(2000)));
    // Full-length pulse displacement (~11 arcsec), not a truncated one.
    double moved_arcsec = (mount.physical_degrees(2) - before) * 3600.0;
    REQUIRE(moved_arcsec < -6.0);
    REQUIRE(moved_arcsec > -20.0);

    driver->set_declination_rate(0.0);
    REQUIRE(wait_until([&] { return !mount.axis_running(2); }, 5s));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - idempotent SetTracking/rate rewrites do not churn the offset", "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);

    driver->set_declination_rate(10.0);  // continuous offset motion
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, 3s));
    int stops = mount.stop_count(2);
    int starts = mount.start_count(2);

    // Keep-alive reassertion and same-value rewrites: common ASCOM client
    // behavior — must leave the running Dec offset motion untouched.
    for (int i = 0; i < 3; ++i) {
        driver->set_tracking(true);
        driver->set_declination_rate(10.0);
        driver->set_right_ascension_rate(0.0);
    }
    elapse(clock, std::chrono::milliseconds(500));
    REQUIRE(mount.stop_count(2) == stops);
    REQUIRE(mount.start_count(2) == starts);
    REQUIRE(mount.axis_running(2));

    driver->set_declination_rate(0.0);
    REQUIRE(run_clock_until(clock, [&] { return !mount.axis_running(2); }, std::chrono::milliseconds(5000)));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - rate setters during a goto defer instead of hijacking it", "[skywatcher][async]") {
    FakeTaskClock clock;  // the mount runs on it; the driver stays on the wall clock
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);

    double lst = driver->get_sidereal_time();
    double target_ra = std::fmod(lst - 2.0 + 24.0, 24.0);
    driver->slew_to_coordinates_async(target_ra, 40.0);
    REQUIRE(driver->get_slewing());

    // Mid-flight rate writes must not replace the goto motion with
    // tracking-rate motion (which would read as "not slewing" and leave the
    // mount silently off-target).
    driver->set_declination_rate(10.0);
    driver->set_right_ascension_rate(1.0);
    REQUIRE(driver->get_slewing());

    REQUIRE(pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(30)));
    REQUIRE(std::abs(driver->get_declination() - 40.0) < 0.05);

    // The deferred Dec offset is live after the landing restore.
    REQUIRE(pump_until(clock, mount, [&] { return mount.axis_running(2); }, std::chrono::seconds(5)));
    REQUIRE(driver->get_declination_rate() == 10.0);
    REQUIRE(driver->get_right_ascension_rate() == 1.0);

    driver->set_declination_rate(0.0);
    driver->set_right_ascension_rate(0.0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - ConformU chained measured-rate choreography (RA offset)", "[skywatcher][async]") {
    // Mirrors ConformU 4.5's RightAscensionRate test: probe writes (including
    // direction reversals), a slew, then a low-rate write with the achieved
    // rate measured from reported RA over wall time. The 2026-08-23 hardware
    // failure of this exact sequence was Pi clock slew, not the driver — this
    // pins the driver side of it.
    FakeTaskClock clock;  // the mount runs on it; the driver stays on the wall clock
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    for (double r : {0.0, 0.0033, -0.0033, 2.667, -2.667, 0.0}) {
        driver->set_right_ascension_rate(r);
    }
    double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 2.0 + 24.0, 24.0), 40.0);
    REQUIRE(pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(30)));

    driver->set_right_ascension_rate(0.0033);
    double ra0 = driver->get_right_ascension();
    auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < 8; ++i) {  // ConformU-style polling during the window
        // Wall time: the reported RA rate is read from the host-clock pointing model, so the interval must be
        // host time, and the mount's virtual time follows it.
        follow_wall_clock(clock, std::chrono::milliseconds(500));
        (void)driver->get_slewing();
        (void)driver->get_declination();
    }
    double ra1 = driver->get_right_ascension();
    double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    double rate = (ra1 - ra0) * 3600.0 / dt;  // seconds of RA per SI second
    REQUIRE(rate > 0.0033 * 0.95);
    REQUIRE(rate < 0.0033 * 1.08);  // sidereal factor puts the exact value ~0.27% high

    driver->set_right_ascension_rate(0.0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - RA offset canceling the drive stops the axis, not creeps", "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    // Offset of exactly +1.0 s-RA per sidereal second cancels the sidereal
    // drive: the axis must STOP (":I" would otherwise clamp at the ~0.26
    // arcsec/s floor and creep). Reported RA then advances at the LST rate.
    driver->set_right_ascension_rate(1.0);
    REQUIRE(wait_until([&] { return !mount.axis_running(1); }, 5s));
    double phys0 = mount.physical_degrees(1);
    double ra0 = driver->get_right_ascension();
    // real time: reported RA drift comes from the host-clock pointing model (out of scope), so the interval must be
    // host time
    std::this_thread::sleep_for(std::chrono::milliseconds(2000));
    REQUIRE(std::abs(mount.physical_degrees(1) - phys0) * 3600.0 < 0.5);  // no creep
    double drift = (driver->get_right_ascension() - ra0) * 3600.0 / 2.0;
    REQUIRE(drift > 0.9);  // ~+1.0027 s-RA/s reported
    REQUIRE(drift < 1.1);

    driver->set_right_ascension_rate(0.0);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 5s));  // sidereal resumes
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - sub-floor effective RA rate duty-cycles the RA axis", "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    // +0.99 s-RA/sidereal-s leaves ~0.15 arcsec/s of effective drive - below
    // the slow-mode floor: the axis must duty-cycle, never run continuously
    // at the clamped floor rate.
    int starts = mount.start_count(1);
    int stops = mount.stop_count(1);
    driver->set_right_ascension_rate(0.99);
    REQUIRE(wait_until([&] { return mount.start_count(1) >= starts + 2 && mount.stop_count(1) >= stops + 2; }, 9s));

    driver->set_right_ascension_rate(0.0);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 5s));  // back to continuous sidereal
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - Dec rate change does not orphan a live RA duty cycle", "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);

    driver->set_right_ascension_rate(0.99);  // sub-floor effective RA: duty mode
    int starts = mount.start_count(1);
    REQUIRE(wait_until([&] { return mount.start_count(1) >= starts + 1; }, 7500ms));

    // A continuous (non-duty) Dec rate reaps the SHARED worker; it must be
    // restarted for the still-active RA duty cycle.
    driver->set_declination_rate(10.0);
    starts = mount.start_count(1);
    REQUIRE(wait_until([&] { return mount.start_count(1) >= starts + 2; }, 9s));

    driver->set_declination_rate(0.0);
    driver->set_right_ascension_rate(0.0);
    REQUIRE(wait_until([&] { return !mount.axis_running(2); }, 5s));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - rate offset entry keeps the reported RA continuous", "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);
    driver->set_right_ascension_rate(0.0);
    const double before = driver->get_right_ascension();

    // Hardware and model disagree by 18 arcsec (count quantization / start
    // latency, exaggerated): entering an offset must NOT re-anchor on
    // hardware and jump the reported RA — ConformU samples RA before the
    // rate write and 10 s after it, so a jump reads as a rate error.
    mount.jump_axis_degrees(1, 0.005);
    driver->set_right_ascension_rate(0.5);
    const double after = driver->get_right_ascension();
    REQUIRE(std::abs(after - before) < 3e-5);  // ~1.6 arcsec: model motion only

    driver->set_right_ascension_rate(0.0);
    driver->set_connected(false);
}

// ── EQM-35 Pro (Synta EQ board) ─────────────────────────────────────────
// The driver was written against the Wave 100i. These cases pin the behaviour
// that differs on a classic Synta board, using the geometry captured from real
// EQM-35 Pro hardware (see FakeMountProfile::eqm35_pro).

TEST_CASE("SkyWatcher EQM-35 - identity from the mount code byte", "[skywatcher][telescope][eqm35]") {
    FakeSkyWatcherSerialBoard mount(alpacacore::test::FakeMountProfile::eqm35_pro());
    auto driver = connected_driver(mount);

    // ":e" -> "=032732": firmware 3.39, mount code 0x32. The third byte is an
    // identity, NOT a patch level, so the version must read "3.39" and never
    // "3.39.50".
    CHECK(driver->get_name() == "Sky-Watcher EQM-35 Pro");
    CHECK(driver->get_description() == "Sky-Watcher EQMOD direct mount, eps: measured");
    auto firmware = driver->get_device_firmware();
    REQUIRE(firmware.has_value());
    CHECK(*firmware == "3.39");

    // A clean disconnect must keep the last known-good identity: the web UI
    // and configureddevices listing read these while disconnected, and the
    // rig showed the direct connection reverting to a generic name after
    // every disconnect while the synscan driver kept its model (2026-09-10).
    driver->set_connected(false);
    CHECK(driver->get_name() == "Sky-Watcher EQM-35 Pro");
    CHECK(driver->get_description() == "Sky-Watcher EQMOD direct mount, eps: measured");
    firmware = driver->get_device_firmware();
    REQUIRE(firmware.has_value());
    CHECK(*firmware == "3.39");
}

// Decision 0024: a board mount_code_to_name() does not know has no model to name. Falsified by:
// skywatcher_telescope_driver.cpp get_name() returning "Sky-Watcher " + model_cache_ for an unknown board.
TEST_CASE("SkyWatcher - an unknown board is Sky-Watcher Telescope with its code in the Description",
          "[skywatcher][telescope][eqm35]") {
    auto profile = alpacacore::test::FakeMountProfile::eqm35_pro();
    profile.version_reply = "03277E";  // fw 3.39, mount code 0x7E: in no row of mount_code_to_name()
    FakeSkyWatcherSerialBoard mount(profile);
    auto driver = connected_driver(mount);
    CHECK(driver->get_name() == "Sky-Watcher Telescope");
    CHECK(driver->get_description() ==
          "Sky-Watcher EQMOD direct mount, unknown board code 0x7E, eps: unmeasured default");
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher EQM-35 - the connect log names the mount code in hex (#458)", "[skywatcher][telescope][eqm35]") {
    // measured_dec_axis_sense(), the instructions and #579 name boards as
    // 0x32, 0x45, ...; a bench reading taken from the log must not need a
    // decimal-to-hex conversion to find its row.
    std::atomic<int> hits{0};
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    alpacacore::logging::set_log_sink([&](alpacacore::logging::LogLevel, std::string_view, std::string_view message) {
        if (message.find("Motor board: EQM-35 Pro (mount code 0x32, 50)") != std::string_view::npos) {
            ++hits;
        }
    });
    FakeSkyWatcherSerialBoard mount(alpacacore::test::FakeMountProfile::eqm35_pro());
    auto driver = connected_driver(mount);
    CHECK(hits.load() == 1);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher EQM-35 - FindHome uses the count-frame fallback", "[skywatcher][telescope][eqm35]") {
    // ":q" 0x000001 answers 0x7000 on this board: POLAR_LED |
    // COMMON_SLEW_START | HALF_CURRENT_TRACKING, with NO HOME_INDEXER (0x04).
    // The inquiry succeeds -- the bit is simply absent -- so the driver must
    // take the count-frame branch. This is the safety-relevant case: running
    // the AutoHome sensor hunt on a mount with no index sensors would drive
    // the axes looking for an edge that never arrives.
    FakeSkyWatcherSerialBoard mount(alpacacore::test::FakeMountProfile::eqm35_pro());
    auto driver = connected_driver(mount);

    // CanFindHome is unconditionally true by design
    // (.github/instructions/skywatcher.instructions.md): boards
    // without the sensor fall back to a goto of the power-on count frame.
    CHECK(driver->get_can_find_home() == true);

    // Move both axes away from the count home, then home them.
    mount.jump_axis_degrees(1, 5.0);
    mount.jump_axis_degrees(2, -4.0);

    driver->find_home();
    REQUIRE(wait_until([&] { return !driver->get_slewing() && driver->get_at_home(); }, 20s));

    // Landed on the count frame origin, not wherever a sensor hunt drifted to.
    CHECK(std::fabs(mount.axis_degrees(1)) < 0.2);
    CHECK(std::fabs(mount.axis_degrees(2)) < 0.2);

    driver->set_connected(false);
}

TEST_CASE("SkyWatcher Wave - home indexer still enables FindHome", "[skywatcher][telescope][eqm35]") {
    // Guard against the EQM-35 work regressing the Wave: same code path, the
    // 0x100C feature word, and FindHome must stay available and must take the
    // index-sensor path (CanFindHome is true on every board, so the property
    // alone proves nothing about the indexer).
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i());
    REQUIRE(mount.ok());
    mount.set_home_index_degrees(1, 2.0);
    mount.set_home_index_degrees(2, 2.0);
    auto driver = connected_driver(mount);

    CHECK(driver->get_name() == "Sky-Watcher Wave 100i");
    CHECK(driver->get_description() == "Sky-Watcher EQMOD direct mount, eps: unmeasured default");
    CHECK(driver->get_can_find_home() == true);

    driver->find_home();
    REQUIRE(wait_until([&] { return !driver->get_slewing() && driver->get_at_home(); }, 60s));
    // AutoHome parks the axis on the sensor 2 degrees from count home; the
    // count-frame fallback of a board without the indexer lands at 0.
    CHECK(std::abs(mount.physical_degrees(1) - 2.0) < 0.2);

    driver->set_connected(false);
}

TEST_CASE("SkyWatcher EQM-35 - tracking uses the board's own sidereal period", "[skywatcher][telescope][eqm35]") {
    // The EQM-35's motor board reports its sidereal step period via ":D" as
    // 149592. The driver derives it independently as
    //   T1 = timer_freq * 360 / rate / CPR
    //      = 16e6 * 360 / 9216000 / (360.98564736629/86400 deg/s)
    // Agreement to ~1e-5 is what makes the Wave-derived rate math correct on
    // this mount unchanged, so assert the driver actually tracks at that rate.
    FakeTaskClock clock;
    FakeSkyWatcherSerialBoard mount(alpacacore::test::FakeMountProfile::eqm35_pro(), clock);
    auto driver = connected_driver(mount, clock);

    const double before = mount.physical_degrees(1);
    driver->set_tracking(true);
    CHECK(driver->get_tracking());

    elapse(clock, std::chrono::milliseconds(600));
    const double after = mount.physical_degrees(1);

    // Sidereal is ~0.004178 deg/s; over 0.6 s that is ~2.5e-3 deg. Assert the
    // axis moved in the tracking direction within 20-25% of the sidereal rate
    // rather than pinning an exact figure; a doubled rate is 2x and fails.
    const double moved = std::fabs(after - before);
    const double expected = FakeSkyWatcherSerialBoard::kSiderealDegPerSec * 0.6;
    CHECK(moved > expected * 0.8);
    CHECK(moved < expected * 1.25);

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher EQM-35 - a serial link severed mid-goto is a lost connection (#604, #445)",
          "[skywatcher][telescope][eqm35][serial][linkloss]") {
    // The adapter leaves the bus while a goto runs (the Sky-Watcher direct
    // driver's documented outcome, skywatcher.instructions.md): Connected
    // goes false, every operation answers NotConnected, and the goto body
    // that was talking to the dead fd neither hangs the disconnect nor
    // leaves Slewing true. The board is on a FakeTaskClock nobody advances,
    // so the goto is still in flight when the cable is pulled.
    FakeTaskClock clock;
    FakeSkyWatcherSerialBoard mount(FakeMountProfile::eqm35_pro(), clock);
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    const double target_ra = std::fmod(driver->get_sidereal_time() - 3.0 + 24.0, 24.0);
    driver->slew_to_coordinates_async(target_ra, -20.0);
    REQUIRE(driver->get_slewing());
    // The goto is dispatched from the slot's body, not from the call.
    REQUIRE(wait_until([&] { return mount.axis_in_goto(1) || mount.axis_in_goto(2); }, 5s));

    mount.sever_link();

    // Detected on the next transaction (the status poll), not by a timeout.
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, 6s));
    require_alpaca_error([&] { driver->get_slewing(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->slew_to_coordinates_async(target_ra, -20.0); },
                         alpacacore::AlpacaError::NotConnected);
    driver->set_connected(false);  // returns: the goto body did not wedge the teardown
    CHECK_FALSE(driver->get_connected());
}

// ── Southern hemisphere tracking direction ──────────────────────────────────

TEST_CASE("SkyWatcher southern hemisphere - tracking turns RA the right way",
          "[skywatcher][telescope][eqm35][hemisphere]") {
    // History: #250 removed the southern RA reversal from
    // start_speed_motion_locked() because the driver's REPORTED RA advanced
    // at 2x sidereal with it in place. That report came from a pointing
    // model that read the RA axis angle as the hour angle in both
    // hemispheres; #432 showed the model was wrong (the counterweight-down
    // home puts the dec-axis sweep on the HA = +/-6 h circle, and south of
    // the equator the mount faces the other pole, so HA = -(a1/15) +/- 6).
    // With the corrected model, holding a star below the equator needs the
    // counts to go DOWN -- indi-eqmod's `RAInverted = (Hemisphere == SOUTH)`.
    //
    // The RATE was correct the whole time (0.99995x sidereal on hardware);
    // only the direction is at stake, so this asserts the sign. The
    // hardware-anchored version of this assertion is in
    // test_skywatcher_pointing.cpp, which checks the same tracking sense
    // against the measured rows rather than against the driver's report.
    FakeTaskClock clock;
    FakeSkyWatcherSerialBoard mount(alpacacore::test::FakeMountProfile::eqm35_pro(), clock);
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), -35.0000, 150.0000, 80.0, {}, {}, clock);
    driver->set_connected(true);

    const double before = mount.axis_degrees(1);
    driver->set_tracking(true);
    REQUIRE(driver->get_tracking());
    elapse(clock, std::chrono::milliseconds(800));
    const double after = mount.axis_degrees(1);

    // South of the equator the sky hour angle increases as the axis angle
    // DEcreases, so tracking must drive the counts down.
    INFO("axis1 moved from " << before << " to " << after << " deg");
    CHECK(after < before);

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher northern hemisphere - tracking direction unchanged", "[skywatcher][telescope][hemisphere]") {
    // North of the equator increasing counts move the OTA west (EQMOD's
    // convention and what the Wave 100i was validated on), so tracking must
    // drive the counts UP; the southern sibling above asserts the mirror.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 51.477833, -0.0015, 42.0, {}, {}, clock);
    driver->set_connected(true);

    const double before = mount.axis_degrees(1);
    driver->set_tracking(true);
    elapse(clock, std::chrono::milliseconds(800));
    const double after = mount.axis_degrees(1);

    INFO("axis1 moved from " << before << " to " << after << " deg");
    CHECK(after > before);

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher - a SiteLatitude write across the equator re-applies the RA drive",
          "[skywatcher][telescope][hemisphere]") {
    // The drive direction comes from the latitude (effective_ra_rate_locked()),
    // so a client pushing its own site after connect -- the ordinary way in,
    // and the usual way a sign typo in the web-UI site config gets corrected --
    // can leave the axis running the way the OLD hemisphere wanted. Nothing
    // else re-applies until Tracking, TrackingRate, RightAscensionRate or a
    // slew happens to, so the axis holds the wrong direction at 1x and the star
    // trails at 2x: the #250 signature, from the other end.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 51.477833, 150.0000, 80.0, {}, {}, clock);
    driver->set_connected(true);
    driver->set_tracking(true);

    const double north_before = mount.axis_degrees(1);
    elapse(clock, std::chrono::milliseconds(800));
    const double north_after = mount.axis_degrees(1);
    INFO("north: axis1 " << north_before << " -> " << north_after << " deg");
    REQUIRE(north_after > north_before);

    driver->set_site_latitude(-35.0);

    const double south_before = mount.axis_degrees(1);
    elapse(clock, std::chrono::milliseconds(800));
    const double south_after = mount.axis_degrees(1);
    INFO("after crossing the equator: axis1 " << south_before << " -> " << south_after << " deg");
    CHECK(south_after < south_before);

    // A write that stays in the same hemisphere must not disturb the drive.
    driver->set_site_latitude(-33.856784);
    const double same_before = mount.axis_degrees(1);
    elapse(clock, std::chrono::milliseconds(800));
    const double same_after = mount.axis_degrees(1);
    INFO("same hemisphere: axis1 " << same_before << " -> " << same_after << " deg");
    CHECK(same_after < same_before);

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher southern hemisphere - a positive RightAscensionRate still slows the axis",
          "[skywatcher][telescope][eqm35][hemisphere]") {
    // effective_ra_rate_locked() subtracts the offset and then applies the
    // hemisphere sign, so a positive RightAscensionRate has to make the sky
    // hour angle advance more slowly in both hemispheres. South of the equator
    // the axis rate is negative, so "slower" is a SMALLER magnitude, not a
    // smaller signed value. Only the plain tracking case covered this sign.
    FakeTaskClock clock;
    FakeSkyWatcherSerialBoard mount(alpacacore::test::FakeMountProfile::eqm35_pro(), clock);
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), -35.0000, 150.0000, 80.0, {}, {}, clock);
    driver->set_connected(true);
    driver->set_tracking(true);

    const double plain_start = mount.axis_degrees(1);
    elapse(clock, std::chrono::milliseconds(800));
    const double plain_travel = std::abs(mount.axis_degrees(1) - plain_start);

    driver->set_right_ascension_rate(driver->get_right_ascension_rate() + 0.5);

    const double offset_start = mount.axis_degrees(1);
    elapse(clock, std::chrono::milliseconds(800));
    const double offset_end = mount.axis_degrees(1);
    const double offset_travel = std::abs(offset_end - offset_start);

    INFO("south: plain travel " << plain_travel << " deg, with +0.5 s/s offset " << offset_travel << " deg");
    CHECK(offset_end < offset_start);     // still tracking the right way
    CHECK(offset_travel < plain_travel);  // and more slowly

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher - a SiteLatitude write during an RA pulse restores the NEW hemisphere's direction",
          "[skywatcher][telescope][hemisphere]") {
    // Review finding: set_site_latitude() skips a busy RA axis on the grounds
    // that the restore paths recompute -- but the pulse path captured
    // ra_restore_rate_deg_per_sec at DISPATCH and wrote it back verbatim at
    // pulse end. Autoguiding keeps pulse_axis_active_[i] true for most of
    // every guide cycle (PHD2: duration + 1 s), so a site correction made
    // mid-session lands here rather than in the setter's re-apply, and the
    // pulse restored the pre-write direction. RA then ran backwards until
    // something else re-applied the drive.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock, 51.477833, 150.0000, 80.0);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    const auto ra_drift = [&] {
        const double p0 = mount.physical_degrees(1);
        clock.advance(std::chrono::milliseconds(400));  // mount motion only
        return mount.physical_degrees(1) - p0;
    };
    const double north_drift = ra_drift();
    REQUIRE(std::abs(north_drift) > 0.0);

    // An East/West pulse keeps the RA axis busy; the site is corrected while
    // it is in flight, so the setter takes its busy-axis skip.
    driver->pulse_guide(2, 1200);                                     // East, 1.2 s
    REQUIRE(advance_through(clock, std::chrono::milliseconds(200)));  // the hold is parked on the clock
    driver->set_site_latitude(-51.477833);

    // Once the pulse has restored tracking, the axis must be running the way
    // the NEW hemisphere wants. With the dispatch-time capture it keeps the
    // old direction and this comparison fails.
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(2000)));
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const double south_drift = ra_drift();
    REQUIRE(std::abs(south_drift) > 0.0);
    CHECK((north_drift > 0.0) != (south_drift > 0.0));

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher - a SiteLatitude write during a DEC pulse still re-applies the RA drive",
          "[skywatcher][telescope][hemisphere]") {
    // Round-2 review finding, the other half of the sibling above: the busy
    // skip was decided from axes_busy_locked(), which is true for ANY pulse,
    // but only an RA pulse's restore re-derives the RA drive. A North/South
    // pulse takes the stop_axis() else-branch -- it stops the DEC axis and
    // re-applies the Dec offset, and never touches RA. So the setter skipped,
    // the pulse skipped, and RA kept counting the old hemisphere's way
    // indefinitely: the 2x-trailing #250 signature again. Autoguiding makes
    // this the COMMON case -- roughly half of PHD2's corrections are Dec.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock, 51.477833, 150.0000, 80.0);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    const auto ra_drift = [&] {
        const double p0 = mount.physical_degrees(1);
        clock.advance(std::chrono::milliseconds(400));  // mount motion only: the Dec hold is not due
        return mount.physical_degrees(1) - p0;
    };
    const double north_drift = ra_drift();
    REQUIRE(std::abs(north_drift) > 0.0);

    // A North pulse keeps the DEC axis busy; the RA axis is untouched and
    // still tracking, so the setter must re-apply it rather than skip.
    driver->pulse_guide(0, 1200);                                     // North, 1.2 s
    REQUIRE(advance_through(clock, std::chrono::milliseconds(200)));  // the hold is parked on the clock
    driver->set_site_latitude(-51.477833);

    // RA reverses immediately -- it is not the pulse's axis, so there is
    // nothing to wait for. Checked again after the pulse ends to prove the
    // Dec restore does not undo it.
    const double mid_drift = ra_drift();
    REQUIRE(std::abs(mid_drift) > 0.0);
    INFO("north RA drift " << north_drift << " deg, during the Dec pulse " << mid_drift << " deg");
    CHECK((north_drift > 0.0) != (mid_drift > 0.0));

    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(2000)));
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const double south_drift = ra_drift();
    REQUIRE(std::abs(south_drift) > 0.0);
    INFO("after the Dec pulse: RA drift " << south_drift << " deg");
    CHECK((north_drift > 0.0) != (south_drift > 0.0));

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher - a RightAscensionRate write during a long East pulse survives the post-stop verify",
          "[skywatcher][telescope][hemisphere]") {
    // Round-4 review note: stop_axis() re-derives the restore rate under the
    // lock -- that is what makes set_right_ascension_rate()'s RA-axis skip
    // safe, since the setter defers to "the busy operation's restore path".
    // But the post-stop verify that follows was still handed the DISPATCH-time
    // capture. With the two disagreeing, live_rate_change_took() measures the
    // correctly restored axis, finds it nearer the pulse rate than the stale
    // expectation, calls it "did not take" and resends ":I" at the pre-write
    // period. The client's offset is silently dropped and
    // cmd_axis_rate_deg_s_[0] stops describing what the axis is running.
    //
    // Needs a pulse at or past kMinPulseForRateVerifyMs (1500 ms) for that
    // verify to run at all, and an offset big enough to move the
    // classification: East, 2 s, +0.3 s/s (the threshold works out near
    // 0.25 s/s, and only on East).
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock, 51.477833, 150.0000, 80.0);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    const auto ra_travel = [&] {
        const double p0 = mount.physical_degrees(1);
        clock.advance(std::chrono::milliseconds(500));  // mount motion only
        return std::abs(mount.physical_degrees(1) - p0);
    };
    const double plain_travel = ra_travel();
    REQUIRE(plain_travel > 0.0);

    driver->pulse_guide(2, 2000);  // East, 2 s
    // Into the dispatch rate check's sample window, which runs on the clock.
    REQUIRE(advance_through(clock, std::chrono::milliseconds(300)));
    REQUIRE(driver->get_is_pulse_guiding());
    driver->set_right_ascension_rate(0.3);  // deferred: the RA axis is the pulse's
    REQUIRE(driver->get_right_ascension_rate() == 0.3);

    // IsPulseGuiding clears only after the post-stop verify has run
    // (open-astro#559), so nothing is left to wait out past it.
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(4000)));
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    // The restore applied sidereal * (1 - 0.3). Resent at the stale rate the
    // axis runs at plain sidereal and travels the full distance.
    const double offset_travel = ra_travel();
    INFO("plain travel " << plain_travel << " deg, with +0.3 s/s written mid-pulse " << offset_travel << " deg");
    CHECK(offset_travel < 0.85 * plain_travel);

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a sub-floor RA offset written during a pulse resumes duty-cycling after it",
          "[skywatcher][async]") {
    // PR #221 continuity: a deferred RightAscensionRate write pre-arms the RA
    // duty rate with no hardware touch while a pulse owns the RA axis; the
    // duty body idles on the axis-ownership recheck at burst start, and takes
    // over once the pulse releases the axis. The pulse's restore stops RA
    // for it (open-astro#1720), rather than writing the clamped floor rate.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock, 51.477833, 150.0000, 80.0);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    driver->pulse_guide(2, 2000);  // East, 2 s: the pulse owns the RA axis
    REQUIRE(advance_through(clock, std::chrono::milliseconds(300)));
    REQUIRE(driver->get_is_pulse_guiding());
    driver->set_right_ascension_rate(0.995);  // deferred; ~0.075 arcsec/s, below the EQM-35 floor
    REQUIRE(driver->get_right_ascension_rate() == 0.995);
    mount.clear_motion_log();  // the deferred write sent nothing; what follows is the pulse end

    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(4000)));
    // open-astro#1720: the pulse's restore goes through the RA drive applier, so the first RA command after the
    // pulse is the stop that hands the axis to the duty worker (whose bursts then start with a stop of their own).
    // Writing the sub-floor rate with ":I" clamped it at the floor (":I1FFFFFF") and left RA tracking at the floor
    // rate until the first burst.
    std::string first_ra_frame;
    for (const auto& frame : mount.motion_log()) {
        if (frame.size() > 2 && frame[2] == '1') {
            first_ra_frame = frame;
            break;
        }
    }
    INFO("first RA motion frame after the pulse: " << first_ra_frame);
    CHECK((first_ra_frame.rfind(":K1", 0) == 0 || first_ra_frame.rfind(":L1", 0) == 0));
    // The worker then bursts it on its own period.
    const int starts = mount.start_count(1);
    REQUIRE(
        run_clock_until(clock, [&] { return mount.start_count(1) >= starts + 2; }, std::chrono::milliseconds(9000)));

    driver->set_right_ascension_rate(0.0);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher - a DeclinationRate write during an RA pulse is applied, not stranded",
          "[skywatcher][telescope][hemisphere]") {
    // Round-3 review finding, and the third instance of the same guard: the
    // whole-mount predicate reaches apply_dec_rate_offset_locked() as
    // defer_motion, so an East/West pulse -- which owns only the RA axis --
    // made it true and the continuous branch returned without starting any
    // Dec motion. The pulse's stop_axis() restore only rewrites the RA step
    // period and never calls apply_dec_rate_offset_locked(), so the offset
    // was stranded until the next DeclinationRate write, tracking toggle or
    // slew. Comet or satellite tracking while autoguiding is the way in.
    //
    // Only the CONTINUOUS branch: a sub-floor rate is recovered by the duty
    // worker's own start gate once the axes are free, so 10 arcsec/s (well
    // above the ~0.26 arcsec/s floor) is the rate that shows it.
    //
    // No hemisphere is involved, so this is northern like the RA sibling.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock, 51.477833, 150.0000, 80.0);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    REQUIRE_FALSE(mount.axis_running(2));

    // An East pulse owns the RA axis only, and on the fake clock it stays in
    // flight until this case says otherwise, so the Dec motion below cannot
    // be the pulse's own restore path.
    driver->pulse_guide(2, 3000);                                     // East, 3 s
    REQUIRE(advance_through(clock, std::chrono::milliseconds(200)));  // dispatched and parked
    REQUIRE(driver->get_is_pulse_guiding());

    driver->set_declination_rate(10.0);  // arcsec/s, continuous (above the floor)
    REQUIRE(driver->get_declination_rate() == 10.0);

    // The Dec axis must start while the RA pulse is still in flight.
    CHECK(wait_until([&] { return mount.axis_running(2); }, 1500ms));
    CHECK(driver->get_is_pulse_guiding());

    driver->set_declination_rate(0.0);
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(5000)));
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher - a RightAscensionRate write during a DEC pulse is applied, not stranded",
          "[skywatcher][telescope][hemisphere]") {
    // Round-2 review note: set_right_ascension_rate() asked the whole-mount
    // axes_busy_locked() for the same "the owner's restore will re-apply it"
    // skip that set_site_latitude() had to learn is a per-axis question. A
    // North/South pulse makes that predicate true while owning only the DEC
    // axis, and its restore path never touches RA, so the new rate sat in the
    // field with nothing scheduled to drive it -- the client's
    // RightAscensionRate silently did nothing until the next re-apply.
    //
    // Not hemisphere-specific (no sign is involved), which is why it needs its
    // own case rather than riding on the latitude ones above.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock, 51.477833, 150.0000, 80.0);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    const auto ra_travel = [&] {
        const double p0 = mount.physical_degrees(1);
        // Mount motion; the second call also runs the setter's background
        // rate check through its settle, which does not change the rate.
        clock.advance(std::chrono::milliseconds(400));
        return std::abs(mount.physical_degrees(1) - p0);
    };
    const double plain_travel = ra_travel();
    REQUIRE(plain_travel > 0.0);

    // A North pulse owns the Dec axis only; RA is still tracking.
    driver->pulse_guide(0, 1200);                                     // North, 1.2 s
    REQUIRE(advance_through(clock, std::chrono::milliseconds(200)));  // the hold is parked on the clock
    driver->set_right_ascension_rate(driver->get_right_ascension_rate() + 0.5);

    // +0.5 s/s slows the drive: the axis must already be travelling less far
    // per unit time, without waiting for the Dec pulse to end.
    const double offset_travel = ra_travel();
    INFO("plain travel " << plain_travel << " deg, with +0.5 s/s during a Dec pulse " << offset_travel << " deg");
    CHECK(offset_travel < plain_travel);

    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(2000)));
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher - a SiteLatitude write during a DEC MoveAxis still re-applies the RA drive",
          "[skywatcher][telescope][hemisphere]") {
    // The MoveAxis half of the same finding: manual_axis_slewing_[1] made
    // axes_busy_locked() true, and the Dec stop task's restore only calls
    // apply_dec_rate_offset_locked() for channel == kAxisDec. RA was left on
    // the old hemisphere's direction with nothing scheduled to re-derive it.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock, 51.477833, 150.0000, 80.0);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    const auto ra_drift = [&] {
        const double p0 = mount.physical_degrees(1);
        clock.advance(std::chrono::milliseconds(400));  // mount motion only
        return mount.physical_degrees(1) - p0;
    };
    const double north_drift = ra_drift();
    REQUIRE(std::abs(north_drift) > 0.0);

    driver->move_axis(1, 0.5);  // Dec axis nudge, degrees/sec
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, 3s));
    driver->set_site_latitude(-51.477833);

    const double mid_drift = ra_drift();
    REQUIRE(std::abs(mid_drift) > 0.0);
    INFO("north RA drift " << north_drift << " deg, during the Dec MoveAxis " << mid_drift << " deg");
    CHECK((north_drift > 0.0) != (mid_drift > 0.0));

    driver->move_axis(1, 0.0);
    REQUIRE(run_clock_until(clock, [&] { return !mount.axis_running(2); }, std::chrono::milliseconds(5000)));
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_running(1); }, std::chrono::milliseconds(3000)));
    const double south_drift = ra_drift();
    REQUIRE(std::abs(south_drift) > 0.0);
    INFO("after the Dec MoveAxis stop: RA drift " << south_drift << " deg");
    CHECK((north_drift > 0.0) != (south_drift > 0.0));

    driver->set_tracking(false);
    driver->set_connected(false);
}

// ── Southern hemisphere Dec-rate sign (DeclinationRate / PulseGuide) ────────
//
// Found by static review, not on hardware: apply_dec_rate_offset_locked() and
// pulse_guide()'s North/South branch both flip axis direction with the plain
// rule "a2 >= 0 -> negate", derived from the NORTHERN pointing formula
// dec = 90 - a2 (d(dec)/d(a2) = -1 there). compute_ra_dec_locked() negates
// the whole dec value below the equator (dec_sky = -(90 - a2) = a2 - 90 on
// the same branch), which flips the SIGN of that derivative
// (d(dec_sky)/d(a2) = +1 south of the equator on the a2 >= 0 branch). Neither
// call site consulted hemisphere_south_locked(), so both carry the exact
// class of bug already found and fixed for RA tracking in
// start_speed_motion_locked() (see 48afe0d) -- just for Dec, and for
// DeclinationRate/PulseGuide instead of plain tracking.
//
// The hardware-validated MoveAxis data point
// (.github/instructions/skywatcher.instructions.md, EQM-35 Pro at
// a southern site: pressing N increased reported Dec, i.e. a POSITIVE a1/a2
// axis rate on the a2 >= 0 branch increases sky Dec below the equator) is
// the independent check that the south-of-equator direction asserted here
// is the physically correct one, not just internally consistent.

TEST_CASE("SkyWatcher southern hemisphere - DeclinationRate drives Dec the right way",
          "[skywatcher][telescope][eqm35][hemisphere]") {
    FakeSkyWatcherSerialBoard mount(alpacacore::test::FakeMountProfile::eqm35_pro());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), -35.0000, 150.0000, 80.0);
    driver->set_connected(true);
    driver->set_tracking(true);

    // Power-on position: Dec axis angle 0 (east branch, a2 >= 0). South of
    // the equator that branch has dec_sky = a2 - 90, so +DeclinationRate
    // (increasing sky Dec) requires the axis to move POSITIVE -- the mirror
    // image of the northern-hemisphere assertion in the sibling test above.
    driver->set_declination_rate(10.0);  // arcsec/s, well above the ~0.26 floor
    REQUIRE(driver->get_declination_rate() == 10.0);
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, 3s));
    double start = mount.physical_degrees(2);
    const double reported_dec_start = driver->get_declination();
    // real time: the reported Declination comes from the host-clock pointing model (out of scope), so the interval must
    // be host time
    std::this_thread::sleep_for(std::chrono::milliseconds(2000));
    double moved_arcsec = (mount.physical_degrees(2) - start) * 3600.0;
    INFO("axis2 moved " << moved_arcsec << " arcsec");
    CHECK(moved_arcsec > 10.0);
    CHECK(moved_arcsec < 40.0);
    // The ASCOM contract, asserted against the driver's OWN pointing model:
    // a positive DeclinationRate must make the reported Declination rise.
    // Before the fix this read as Dec FALLING at 10 arcsec/s below the equator.
    const double reported_dec_end = driver->get_declination();
    INFO("reported Dec " << reported_dec_start << " -> " << reported_dec_end);
    CHECK(reported_dec_end > reported_dec_start);

    driver->set_declination_rate(0.0);
    REQUIRE(wait_until([&] { return !mount.axis_running(2); }, 5s));
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher southern hemisphere - pulse guide north moves Dec the right way",
          "[skywatcher][telescope][eqm35][hemisphere]") {
    FakeSkyWatcherSerialBoard mount(alpacacore::test::FakeMountProfile::eqm35_pro());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), -35.0000, 150.0000, 80.0);
    driver->set_connected(true);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);  // east-pointing branch (a2 > 0)

    double dec_before = mount.axis_degrees(2);
    const double reported_dec_before = driver->get_declination();
    driver->pulse_guide(0, 1500);  // North, 1.5 s at the 0.5x default rate
    REQUIRE(driver->get_is_pulse_guiding());
    REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 10s));
    // ~0.5x sidereal x 1.5 s ~ 11 arcsec; south of the equator the
    // east-branch sign rule makes +Dec (guide North) POSITIVE axis motion --
    // the mirror image of the northern-hemisphere test above.
    double moved_arcsec = (mount.axis_degrees(2) - dec_before) * 3600.0;
    INFO("axis2 moved " << moved_arcsec << " arcsec");
    CHECK(moved_arcsec > 6.0);
    CHECK(moved_arcsec < 20.0);
    REQUIRE(wait_until([&] { return !mount.axis_running(2); }, 3s));
    // The ASCOM contract, asserted against the driver's OWN pointing model: a
    // North pulse must leave the reported Declination higher than it started.
    // This is what an autoguider relies on -- before the fix a North
    // correction below the equator pushed the star further south.
    const double reported_dec_after = driver->get_declination();
    INFO("reported Dec " << reported_dec_before << " -> " << reported_dec_after);
    CHECK(reported_dec_after > reported_dec_before);
    driver->set_tracking(false);
    driver->set_connected(false);
}

// ── Pier side across the meridian (open-astro#261) ──────────────────────────
//
// These tests assert the ASCOM contract only: the reported side flips with
// hour angle and agrees with DestinationSideOfPier (the same shape OnStep's
// ConformU-validated fix above requires: "WE", not constant). Which
// MECHANICAL branch realises each side is the #261 question, and #432
// settled it: the goto picks the branch from the SKY hour angle, so
// HA >= 0 takes the branch with k * branch > 0, and get_side_of_pier() reads
// pierEast (0) back off it. Both profiles below run with k = +1 (EQM-35 Pro
// south, Wave 100i unmeasured), so that is the a2 >= 0 branch in both
// hemispheres, which is why the labels match the northern case. A board with
// a measured sense mirrors the branch where s * eps = -1 (#458); the label
// does not change.

TEST_CASE("SkyWatcher southern hemisphere - SideOfPier flips with hour angle and agrees with destination",
          "[skywatcher][telescope][eqm35][hemisphere]") {
    FakeTaskClock clock;  // the mount runs on it; the driver stays on the wall clock
    FakeSkyWatcherSerialBoard mount(alpacacore::test::FakeMountProfile::eqm35_pro(), clock);
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), -35.0000, 150.0000, 80.0);
    driver->set_connected(true);
    driver->set_tracking(true);

    double lst = driver->get_sidereal_time();
    // West of the meridian (HA > 0) -> pierEast (0) on the a2 >= 0 branch.
    double west_ra = std::fmod(lst - 2.0 + 24.0, 24.0);
    // East of the meridian (HA < 0) -> pierWest (1) on the a2 < 0 branch.
    double east_ra = std::fmod(lst + 2.0, 24.0);
    const double dec = -40.0;

    REQUIRE(driver->get_destination_side_of_pier(west_ra, dec) == 0);
    REQUIRE(driver->get_destination_side_of_pier(east_ra, dec) == 1);

    driver->slew_to_coordinates_async(west_ra, dec);
    REQUIRE(pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(30)));
    CHECK(driver->get_side_of_pier() == 0);

    // A branch crossing swings the RA axis (a1) from +60 to -60 deg and the
    // Dec axis from +50 to -50 -- that IS a real meridian flip, not a test
    // artifact: at kMaxMoveAxisRateDegPerSec (~3.3 deg/s) the 120 deg RA leg
    // is a ~36 s goto plus ramp (measured 57 s end to end in the loopback
    // before the mount moved onto the fake clock, open-astro#1221), not the
    // ~15 s one-branch slew above. (This comment used to say "close
    // to 180 deg"; it was 120 under the old model too, so the figure was
    // always wrong -- corrected here because #432 rewrites the section
    // header just above.)
    driver->slew_to_coordinates_async(east_ra, dec);
    REQUIRE(pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(90)));
    // The branch must actually flip on the second goto, not just relabel the
    // same axis position.
    CHECK(driver->get_side_of_pier() == 1);

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher northern hemisphere - SideOfPier flips with hour angle and agrees with destination",
          "[skywatcher][telescope][hemisphere]") {
    // Mirrors the southern-hemisphere test above with an unchanged (Wave)
    // profile: the side label follows the sky HA in both hemispheres, and both
    // profiles here run with k = +1, so the branch is the same too.
    FakeTaskClock clock;  // the mount runs on it; the driver stays on the wall clock
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 51.477833, -0.0015, 42.0);
    driver->set_connected(true);
    driver->set_tracking(true);

    double lst = driver->get_sidereal_time();
    double west_ra = std::fmod(lst - 2.0 + 24.0, 24.0);
    double east_ra = std::fmod(lst + 2.0, 24.0);
    const double dec = 40.0;

    REQUIRE(driver->get_destination_side_of_pier(west_ra, dec) == 0);
    REQUIRE(driver->get_destination_side_of_pier(east_ra, dec) == 1);

    driver->slew_to_coordinates_async(west_ra, dec);
    REQUIRE(pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(30)));
    CHECK(driver->get_side_of_pier() == 0);

    driver->slew_to_coordinates_async(east_ra, dec);  // 120 deg RA jump, see sibling test
    REQUIRE(pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(90)));
    CHECK(driver->get_side_of_pier() == 1);

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a step-period readback mismatch is logged, not resent and not thrown",
          "[skywatcher][async]") {
    // 6b4988b read every ":I" preset back with ":i" and resent, then threw,
    // on a mismatch. Reverted to the contract INDI's skywatcherAPI.cpp and
    // indi-eqmod use (PR #1 review): a transport failure throws, what the
    // board STORED never does -- the rounding tolerance was measured on one
    // board, and on the real EQM-35 a matching readback proved nothing anyway
    // (the board stores a live preset without applying it; a follow-up commit
    // handles that). The fake acks and drops one write: the rate change must
    // return normally, the dropped write must not be resent, and the axis
    // must not be stopped, and the mismatch must reach the log as one WARN.
    std::atomic<int> readback_warns{0};
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn &&
                message.find("step period readback") != std::string_view::npos) {
                ++readback_warns;
            }
        });
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const uint32_t sidereal_preset = mount.step_period(1);
    const int stops_before = mount.stop_count(1);

    mount.drop_step_period_writes(1, 1);
    REQUIRE_NOTHROW(driver->set_right_ascension_rate(0.5));  // live ":I" on the tracking axis

    REQUIRE(mount.step_period(1) == sidereal_preset);  // logged, not resent
    REQUIRE(mount.stop_count(1) == stops_before);      // and the axis was left running
    CHECK(readback_warns.load() == 1);                 // ...but the mismatch is logged, once
    driver->set_right_ascension_rate(0.0);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a live step-period change the board stores but never spins up is re-kicked",
          "[skywatcher][async]") {
    // Same hardware failure as above, but the ":i" readback DID match what
    // was written (6b4988b's fix saw nothing to resend) -- ConformU still
    // failed, and count-sampling on the mount showed the axis holding
    // exactly its old rate through the whole pulse. The wrapper now follows
    // every live in-place ":I" with a ":J" (matching INDI's skywatcherAPI.cpp
    // recipe) on every board except the EQ-AL55i Pro (0x09, #666), and the
    // driver double-checks by sampling the position across a short window and
    // re-kicking if the axis didn't actually change speed.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    // Baseline sidereal physical rate, measured the same way the assertion
    // below re-measures it.
    auto measure_rate = [&] {
        double p0 = mount.physical_degrees(1);
        clock.advance(std::chrono::milliseconds(300));  // mount motion only
        double p1 = mount.physical_degrees(1);
        return (p1 - p0) / 0.3;
    };
    const double sidereal_rate = measure_rate();
    const int stops_before = mount.stop_count(1);
    const int starts_before = mount.start_count(1);

    // Stall exactly one live write: the fake mount stores it (":i" agrees,
    // matching the real board's behavior) but the fake's own ":J" re-latch
    // (added for this fix) is what actually moves the axis at the new rate
    // -- proving the driver's ":J" kick reached the board.
    mount.stall_live_rate_writes(1, 1);
    driver->set_right_ascension_rate(0.5);  // continuous, same direction: live ":I" on the tracking axis

    REQUIRE(mount.start_count(1) > starts_before);  // the ":J" kick reached the board
    REQUIRE(mount.stop_count(1) == stops_before);   // never a stop/restart, only a kick
    // The axis is ACTUALLY running at the new, non-sidereal rate now --
    // not silently stuck at the old one (a matching ":i" readback is not
    // enough, per the real hardware failure this models).
    const double new_rate = measure_rate();
    REQUIRE(std::abs(new_rate - sidereal_rate) > std::abs(sidereal_rate) * 0.1);

    driver->set_right_ascension_rate(0.0);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a ':J' failure after the pulse-rate ':I' restores the drive rate",
          "[skywatcher][async]") {
    // The live-rate pulse dispatch writes ":I" (pulse rate) then ":J". If the
    // ":J" throws, the ":I" has already gone out and the board may well have
    // applied it, so the axis is running at the guide rate with the pulse
    // aborted and nothing scheduled to bring it back (#249 review). The
    // dispatch failure path must restore the drive rate.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const uint32_t sidereal_preset = mount.step_period(1);
    const int stops_before = mount.stop_count(1);

    mount.reject_start_motion(1, 1);  // the ":J" after the pulse-rate ":I" is refused
    driver->pulse_guide(3, 5000);     // West: sidereal + guide rate, same direction -> live ":I"
    // The dispatch fails, the pulse is abandoned...
    REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 3s));
    // ...and the axis is back on the drive rate, never stopped.
    REQUIRE(mount.step_period(1) == sidereal_preset);
    REQUIRE(mount.axis_running(1));
    REQUIRE(mount.stop_count(1) == stops_before);

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - the rate-applied check still catches a stall at a small guide rate",
          "[skywatcher][async]") {
    // Fork PR #6 review: the check used a fixed 25% tolerance on the expected
    // pulse rate, so at guide rates below ~0.33x sidereal (East) / ~0.2x
    // (West) an axis still stuck at sidereal read as "rate applied" and the
    // re-kick never fired -- and 0.1-0.3x is a common autoguider setting. The
    // check now classifies the observed rate by which commanded rate it is
    // nearer to. Model a stall that survives the dispatch's own ":I"+":J"
    // (the fake stores the preset, ignores one kick) at 0.1x sidereal and
    // assert the sampled check re-kicks within the pulse.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_guide_rate(
        {0.1 * FakeSkyWatcherMount::kSiderealDegPerSec, 0.1 * FakeSkyWatcherMount::kSiderealDegPerSec});
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const int starts_before = mount.start_count(1);
    const int stops_before = mount.stop_count(1);

    mount.stall_live_rate_writes(1, 1);
    mount.ignore_start_relatches(1, 1);
    driver->pulse_guide(2, 3000);  // East, long enough for the ~450 ms sampled check
    REQUIRE(driver->get_is_pulse_guiding());

    // Dispatch sends one ":J"; only the re-kick sends a second one before the
    // end-of-pulse restore (which cannot arrive before the 3 s hold expires).
    REQUIRE(wait_until([&] { return mount.start_count(1) >= starts_before + 2; }, 1500ms));
    REQUIRE(mount.stop_count(1) == stops_before);  // a kick, never a stop/restart

    REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 10s));
    REQUIRE(mount.axis_running(1));  // tracking restored after the pulse
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a short RA guide pulse is not stretched by the rate-applied check",
          "[skywatcher][async]") {
    // The rate-applied check (verify_live_rate_or_rekick) samples the axis
    // for ~450 ms DURING the pulse. On real hardware (EQM-35 Pro,
    // 2026-09-07) counting that window twice overshot a 5 s ConformU pulse
    // by ~9% (RA change 2.74s vs 2.51s expected). A real autoguider sends
    // 50-500 ms pulses, where the check would BE the pulse and no deduction
    // could give the time back -- so short pulses must skip it entirely and
    // keep the requested ON time.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const uint32_t sidereal_preset = mount.step_period(1);

    constexpr int kPulseMs = 150;      // typical autoguider correction
    driver->pulse_guide(2, kPulseMs);  // East: live in-place rate change
    // Time the ON window itself: from the pulse step period landing on the
    // axis to the sidereal preset being restored. pulse_guide() is
    // asynchronous, so the change appears only once the task dispatches.
    REQUIRE(wait_until([&] { return mount.step_period(1) != sidereal_preset; }, 3s));
    auto t0 = std::chrono::steady_clock::now();
    REQUIRE(wait_until([&] { return mount.step_period(1) == sidereal_preset; }, 5s));
    double elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    // Upper bound sits well below the ~450 ms sample window: if the check
    // ever runs on a pulse this short, the ON time jumps to ~450 ms and this
    // fails. Lower bound is loose (poll granularity only).
    REQUIRE(elapsed_ms >= 30.0);
    REQUIRE(elapsed_ms < 300.0);

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - the pulse restore hook guard clears the hook when a REQUIRE unwinds",
          "[skywatcher][async]") {
    // A failed REQUIRE throws; the guard must still clear the process-wide hook
    // so a later pulse case does not call into this case's dead stack locals.
    std::atomic<int> calls{0};
    try {
        ParkedPulseHook guard(sw::detail::set_pulse_restore_hook);
        sw::detail::set_pulse_restore_hook([&] { ++calls; });  // stands in for a hook capturing locals
        throw std::runtime_error("REQUIRE failed");
    } catch (const std::runtime_error&) {
    }
    sw::detail::run_pulse_restore_hook();
    CHECK(calls.load() == 0);
}

TEST_CASE("SkyWatcher async - Tracking=false between a pulse restore :I and :J leaves RA stopped",
          "[skywatcher][async][pulseguide]") {
    // The pulse task restores the drive with ":I" then ":J", both outside
    // mutex_. The hook parks it between them while Tracking=false sends its
    // ":K"; the late ":J" then restarts RA after that stop (main CI, test #967).
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const uint32_t sidereal_preset = mount.step_period(1);

    ParkedPulseHook hook(sw::detail::set_pulse_restore_hook);
    auto release = [&] { hook.release(); };

    driver->pulse_guide(2, 300);
    REQUIRE(hook.wait_parked(std::chrono::seconds(5)));
    REQUIRE(mount.step_period(1) == sidereal_preset);
    const int stops_before = mount.stop_count(1);
    const int starts_before = mount.start_count(1);
    // A real mount brakes over a ramp (#212), so RA is still running when the
    // setter polls after its ":K": the late ":J" then lands INSIDE the
    // stop-wait, the order the unramped fake never enters.
    mount.set_stop_ramp_ms(400);

    std::atomic<bool> threw{false};
    std::thread off([&] {
        try {
            driver->set_tracking(false);
        } catch (const std::exception&) {
            threw = true;
        }
    });
    // Release once the setter's ":K" is on the board.
    const bool k_seen = wait_until([&] { return mount.stop_count(1) > stops_before; }, 3s);
    release();
    off.join();
    REQUIRE(k_seen);

    CHECK_FALSE(threw.load());
    CHECK_FALSE(driver->get_tracking());
    // The task's ':J' did land after the setter's ':K' (the ordering under test).
    CHECK(wait_until([&] { return mount.start_count(1) > starts_before; }, 3s));
    CHECK(wait_until([&] { return !mount.axis_running(1); }, 3s));
    driver->set_connected(false);
}

// Shared body of the Tracking=false-vs-pulse-end cases below: the setter runs
// with a braking ramp long enough that the pulse task's end-of-pulse restore
// lands inside its stop-wait, and must still succeed with RA stopped.
static void expect_tracking_off_succeeds_with_ramp(FakeSkyWatcherMount& mount, alpacacore::TelescopeDriver& driver,
                                                   FakeTaskClock& clock, int ramp_ms) {
    mount.set_stop_ramp_ms(ramp_ms);
    std::atomic<bool> threw{false};
    std::string what;
    // Parked in its stop-wait before the clock moves: a late setter would meet another point of the pulse or burst.
    auto off = async_on_clock(clock, [&] {
        try {
            driver.set_tracking(false);
        } catch (const std::exception& e) {
            what = e.what();
            threw = true;
        }
    });
    REQUIRE(run_clock_until(
        clock, [&] { return off.wait_for(0s) == std::future_status::ready; }, std::chrono::milliseconds(10000)));
    INFO(what);
    CHECK_FALSE(threw.load());
    CHECK_FALSE(driver.get_tracking());
    CHECK(run_clock_until(clock, [&] { return !mount.axis_running(1); }, std::chrono::milliseconds(4000)));
    mount.set_stop_ramp_ms(0);
}

// #2889: a driver destroyed while connected disconnects in its destructor; a disconnect that throws something
// that is no std::exception there is swallowed, not let out of the destructor.
TEST_CASE("SkyWatcher async - a destructor whose disconnect throws a non-standard exception completes",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    int calls = 0;
    sw::set_disconnect_before_close_hook_for_testing(*driver, [&] {
        ++calls;
        throw 7;
    });
    const int stops = mount.frames_seen('K');
    driver.reset();
    CHECK(calls == 1);
    CHECK(mount.frames_seen('K') == stops + 2);  // both stops went out before the close threw
}

// #2889: a Sync stops the tracking drive and waits for RA to come to rest with the locks released. An AbortSlew
// in that window takes both axes, and the Sync ends as superseded instead of writing the counts.
TEST_CASE("SkyWatcher async - a Sync whose stop-wait an AbortSlew takes over is superseded", "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    const double ra = driver->get_right_ascension();
    const double dec = driver->get_declination();
    mount.hold_running(1, true);  // RA still reads running after the Sync's stop
    const int sets = mount.frames_seen('E');
    std::atomic<int> code{-2};
    std::thread syncer([&] { code = alpacacore::test::worker_code_of([&] { driver->sync_to_coordinates(ra, dec); }); });
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // the Sync is parked in its stop-wait
    driver->abort_slew();
    mount.hold_running(1, false);
    REQUIRE(wait_until(
        [&] {
            if (clock.wait_for_waiters(kPollerWaiter + 1, std::chrono::milliseconds(20))) {
                clock.advance(kClockStep);
                clock.wait_for_woken_settled(kRendezvous);
            }
            return code.load() != -2;
        },
        5s));
    syncer.join();
    CHECK(code.load() == static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(mount.frames_seen('E') == sets);  // no count written
    driver->set_connected(false);
}

// #2889: a client's UTCDate offset is a delta against the host clock; a host clock stepped after the write drops
// it for good, and the driver answers with the host clock again.
TEST_CASE("SkyWatcher async - a host clock step after a UTCDate write drops the client's offset",
          "[skywatcher][async]") {
    struct Restore {
        ~Restore() {
            sw::detail::set_host_synchronized_probe({});
            sw::detail::set_host_clock_step_probe({});
        }
    } restore;
    sw::detail::set_host_synchronized_probe([] { return false; });
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    const auto off_host = [&] { return std::chrono::abs(driver->get_utc_date() - std::chrono::system_clock::now()); };
    driver->set_utc_date(std::chrono::system_clock::now() + std::chrono::hours(1));
    CHECK(off_host() > std::chrono::minutes(59));
    sw::detail::set_host_clock_step_probe([] { return true; });
    CHECK(off_host() < std::chrono::minutes(1));
    sw::detail::set_host_clock_step_probe({});
    CHECK(off_host() < std::chrono::minutes(1));  // dropped, not just skipped once
    driver->set_connected(false);
}

// #2889: a getter is served from the status poll's frame. Before any frame it is a DriverException, and DeviceState
// with no frame is stamped at the request.
TEST_CASE("SkyWatcher async - a getter before the first polled frame is refused", "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 51.477833, -0.0015, 42.0, {}, {}, clock);
    sw::set_status_poll_paused_for_testing(*driver, true);
    mount.answer_next('j', "!0");  // the connect's warm-up read: no frame is published
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));  // the paused poll is parked
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_right_ascension(); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(message.find("the first status poll has not been answered") != std::string::npos);
    CHECK_FALSE(driver->get_device_state().empty());
    driver->set_connected(false);
}

// #2889: a forced position read that the board refuses fails while the cache holds nothing usable: an invalidated
// cache (the UTCDate write's read-back), or one older than the stale limit (a Dec pulse's pier-side read).
TEST_CASE("SkyWatcher async - a refused position read fails with no cache or a stale one", "[skywatcher][async]") {
    struct Restore {
        ~Restore() { sw::detail::set_host_synchronized_probe({}); }
    } restore;
    sw::detail::set_host_synchronized_probe([] { return false; });
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    sw::set_status_poll_paused_for_testing(*driver, true);        // the case's reads are the only ':j' traffic
    REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));  // parked: it reads nothing more
    std::string message;
    SECTION("an invalidated cache: the read-back says why it failed") {
        std::mutex logged_mutex;
        std::vector<std::string> messages;
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Debug,
                                           [&](alpacacore::logging::LogLevel, std::string_view m) {
                                               std::lock_guard<std::mutex> lock(logged_mutex);
                                               messages.emplace_back(m);
                                           });
        mount.answer_next('j', "!0");
        driver->set_utc_date(std::chrono::system_clock::now());
        std::lock_guard<std::mutex> lock(logged_mutex);
        CHECK(std::any_of(messages.begin(), messages.end(),
                          [](const std::string& m) { return m.rfind("Position read-back failed: ", 0) == 0; }));
    }
    SECTION("a cache past the stale limit: the pulse that needs it is refused") {
        clock.advance(std::chrono::seconds(11));
        mount.answer_next('j', "!0");
        const int starts = mount.frames_seen('J');
        CHECK(alpacacore::test::error_code_of([&] { driver->pulse_guide(0, 200); }, &message) != 0);
        CHECK(mount.frames_seen('J') == starts);
    }
    driver->set_connected(false);
}

// #2889: a slew start the slot refuses after its claim displaced a running goto stops both axes itself. A stop
// that throws something that is no std::exception ends that best-effort stop; the refusal still reaches the
// caller and the drive reads stopped.
TEST_CASE("SkyWatcher async - a refused slew start whose stop throws a non-standard exception still refuses",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    const double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 3.0 + 24.0, 24.0), 30.0);
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_in_goto(1) || mount.axis_in_goto(2); }, 10000ms));
    sw::set_slew_spawn_for_testing(*driver, [](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    std::atomic<bool> thrown{false};
    const int instant_stops = mount.frames_seen('L');
    {
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                           [&](alpacacore::logging::LogLevel, std::string_view m) {
                                               if (m.rfind("MC :L1 -> ", 0) == 0 && !thrown.exchange(true)) {
                                                   throw 7;
                                               }
                                           });
        require_alpaca_error([&] { driver->slew_to_coordinates_async(std::fmod(lst - 1.0 + 24.0, 24.0), 40.0); },
                             alpacacore::AlpacaError::DriverException);
    }
    CHECK(thrown.load());
    CHECK(mount.frames_seen('L') == instant_stops + 2);  // RA's exception still leaves Dec its own stop
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

// #2889: a failed Park stops both axes; a stop that throws something that is no std::exception is reported as an
// unknown stop error in the stored failure, and the next connect owes the axes a stop.
TEST_CASE("SkyWatcher async - a failed Park whose stop throws a non-standard exception reports an unknown stop error",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 20.0);
    mount.reject_start_motion(2, 1);
    std::atomic<bool> thrown{false};
    std::mutex logged_mutex;
    std::vector<std::string> errors;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel level, std::string_view m) {
                                           if (m.rfind("MC :L1 -> ", 0) == 0 && !thrown.exchange(true)) {
                                               throw 7;
                                           }
                                           if (level == alpacacore::logging::LogLevel::Error) {
                                               std::lock_guard<std::mutex> lock(logged_mutex);
                                               errors.emplace_back(m);
                                           }
                                       });
    driver->park();
    const auto failed = [&] {
        try {
            return !driver->get_slewing();
        } catch (const alpacacore::AlpacaException&) {
            return true;  // the stored failure (#575)
        }
    };
    REQUIRE(run_clock_until(clock, failed, std::chrono::milliseconds(10000)));
    CHECK(thrown.load());
    std::lock_guard<std::mutex> lock(logged_mutex);
    CHECK(std::any_of(errors.begin(), errors.end(), [](const std::string& m) {
        return m.find("Stop after async motion failure failed: axis 1: unknown stop error") == 0;
    }));
}

namespace {
// Fills this thread's LockGate table (decision 0016 Rule 6) with locks on gates of its own and keeps them until the
// thread exits, so the driver's next lock on this thread is refused with a DriverException.
void fill_lock_table_until_thread_exit() {
    struct Held {
        std::array<std::mutex, 2 * alpacacore::util::kLockGateTableSize> mutexes;
        std::vector<std::unique_ptr<alpacacore::util::LockGate>> gates;
        std::vector<std::unique_ptr<alpacacore::util::StateLock>> locks;
    };
    thread_local Held held;
    for (std::size_t i = 0; i < alpacacore::util::kLockGateTableSize; ++i) {
        held.gates.push_back(
            std::make_unique<alpacacore::util::LockGate>(held.mutexes[2 * i], held.mutexes[2 * i + 1], "filler"));
        held.locks.push_back(std::make_unique<alpacacore::util::StateLock>(*held.gates.back()));
    }
}
}  // namespace

// #2889: a synchronous SlewToCoordinates whose lock is refused when it takes it back after a wait leaves the wait
// with the lock released. The claim scope's destructor takes it back to end the claim, and when that is refused
// too it gives up quietly: the refusal reaches the caller.
TEST_CASE("SkyWatcher async - a synchronous slew whose lock is refused after a wait ends with the refusal",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    const double ra = std::fmod(driver->get_sidereal_time() - 2.0 + 24.0, 24.0);
    std::atomic<std::thread::id> worker{};
    std::atomic<bool> armed{true};
    clock.set_before_sleep([&] {
        if (std::this_thread::get_id() == worker.load() && armed.exchange(false)) {
            fill_lock_table_until_thread_exit();
        }
    });
    std::atomic<int> code{-2};
    std::string message;
    REQUIRE(call_on_clock(
        clock,
        [&] {
            worker = std::this_thread::get_id();
            code = alpacacore::test::worker_code_of([&] {
                try {
                    driver->slew_to_coordinates(ra, 40.0);
                } catch (const alpacacore::AlpacaException& e) {
                    message = e.what();
                    throw;
                }
            });
        },
        10000ms));
    CHECK_FALSE(armed.load());
    CHECK(code.load() == static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(message.find("lock table full") != std::string::npos);
    driver->set_connected(false);
    clock.set_before_sleep(nullptr);
}

// #2889: the same for a MoveAxis whose dispatch stop-wait takes the lock back: the PulseGuide refusal count it
// raised still drops, so a PulseGuide on that axis is accepted once the jog is over.
TEST_CASE("SkyWatcher async - a MoveAxis whose lock is refused after its stop-wait ends with the refusal",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);  // RA runs, so the jog's dispatch stop-wait sleeps
    mount.hold_running(1, true);
    std::atomic<std::thread::id> worker{};
    std::atomic<bool> armed{true};
    clock.set_before_sleep([&] {
        if (std::this_thread::get_id() == worker.load() && armed.exchange(false)) {
            fill_lock_table_until_thread_exit();
        }
    });
    std::atomic<int> code{-2};
    REQUIRE(call_on_clock(
        clock,
        [&] {
            worker = std::this_thread::get_id();
            code = alpacacore::test::worker_code_of([&] { driver->move_axis(0, 1.0); });
        },
        10000ms));
    mount.hold_running(1, false);
    CHECK_FALSE(armed.load());
    CHECK(code.load() == static_cast<int>(alpacacore::AlpacaError::DriverException));
    driver->set_tracking(false);
    CHECK_NOTHROW(driver->pulse_guide(2, 100));  // East: RA
    driver->set_connected(false);
    clock.set_before_sleep(nullptr);
}

// #2889 (#2942): a MoveAxis(axis, 0) stop check polls the axis status until it reads at rest. A status read that
// fails is retried at the next poll, and the check still ends the jog.
TEST_CASE("SkyWatcher async - a MoveAxis stop check whose status read fails polls again", "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    // Parked before the jog: once the jog's cap body waits on the clock too, one waiter no longer proves it.
    sw::set_status_poll_paused_for_testing(*driver, true);  // the stop check's reads are the only ':f' traffic
    REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));
    driver->move_axis(1, 1.0);  // a Dec jog
    mount.answer_next('f', "!0");
    const int reads = mount.frames_seen('f');
    driver->move_axis(1, 0.0);
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, 5000ms));
    CHECK(mount.frames_seen('f') >= reads + 2);  // the refused read, then the one that saw the axis at rest
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - Tracking=false as a reversing pulse restore ends stops RA",
          "[skywatcher][async][pulseguide]") {
    // The restore at pulse end takes the stop-and-restart branch (the guide
    // rate is below sidereal, so the East pulse reverses RA). That restart
    // supersedes a Tracking=false stop-wait unless the pulse task reads the
    // pending Tracking=false as "tracking off".
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_guide_rate(
        {0.97 * FakeSkyWatcherMount::kSiderealDegPerSec, 0.5 * FakeSkyWatcherMount::kSiderealDegPerSec});
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    driver->pulse_guide(2, 1500);
    REQUIRE(advance_through(clock, std::chrono::milliseconds(1000)));
    expect_tracking_off_succeeds_with_ramp(mount, *driver, clock, 2000);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - Tracking=false as a pulse dispatched with tracking off ends stops RA",
          "[skywatcher][async][pulseguide]") {
    // open-astro#821 branch: Tracking=true mid-pulse makes the pulse end
    // re-apply the drive. That re-apply must not run inside a later
    // Tracking=false stop-wait.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->pulse_guide(2, 1500);
    REQUIRE(advance_through(clock, std::chrono::milliseconds(300)));
    driver->set_tracking(true);
    REQUIRE(advance_through(clock, std::chrono::milliseconds(700)));
    expect_tracking_off_succeeds_with_ramp(mount, *driver, clock, 2000);
    driver->set_connected(false);
}

// #4034: a sub-floor RightAscensionRate runs RA in bursts. A Tracking=false inside a burst takes RA from it and waits
// for its own stop. The duty worker must not stop the burst with a fresh claim: that ends the setter's wait with
// "superseded" and Tracking stays on.
TEST_CASE("SkyWatcher async - Tracking=false inside an RA duty burst stops RA (#4034)", "[skywatcher][async][duty]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    driver->set_right_ascension_rate(0.99);
    require_ra_burst(clock, mount);  // the worker's first tick started a burst
    const int starts = mount.start_count(1);
    expect_tracking_off_succeeds_with_ramp(mount, *driver, clock, 2000);
    elapse(clock, std::chrono::milliseconds(4000));  // past the next burst's start
    CHECK(mount.start_count(1) == starts);
    driver->set_connected(false);
}

// #4034: a DeclinationRate write joins the duty worker, whose exit stop claims each axis with a duty rate. RA belongs
// to a Tracking=false that still waits for its stop.
TEST_CASE("SkyWatcher async - a duty worker's exit stop leaves RA to a Tracking=false in its stop-wait (#4034)",
          "[skywatcher][async][duty]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    driver->set_right_ascension_rate(0.99);
    require_ra_burst(clock, mount);  // the worker's first tick started a burst
    mount.set_stop_ramp_ms(1000);
    int off_code = -2;
    int rate_code = -2;
    auto off = async_on_clock(
        clock, [&] { off_code = alpacacore::test::worker_code_of([&] { driver->set_tracking(false); }); });
    auto rate = async_on_clock(
        clock, [&] { rate_code = alpacacore::test::worker_code_of([&] { driver->set_declination_rate(10.0); }); });
    const auto ready = [](const auto& call) { return call.wait_for(0s) == std::future_status::ready; };
    REQUIRE(run_clock_until(clock, [&] { return ready(off) && ready(rate); }, std::chrono::milliseconds(20000)));
    CHECK(off_code == 0);
    CHECK(rate_code == 0);
    CHECK_FALSE(driver->get_tracking());
    CHECK(run_clock_until(clock, [&] { return !mount.axis_running(1); }, std::chrono::milliseconds(4000)));
    mount.set_stop_ramp_ms(0);
    // On the clock: when the case fails, the worker still runs and its exit stop waits.
    CHECK(call_on_clock(clock, [&] { driver->set_connected(false); }, std::chrono::milliseconds(20000)));
}

TEST_CASE(
    "SkyWatcher async - RA stops beside a Dec jog when a Tracking=false fails after the duty worker ended (#4070)",
    "[skywatcher][async][duty]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    driver->set_right_ascension_rate(0.99);
    require_ra_burst(clock, mount);  // the worker's first tick started a burst
    driver->move_axis(1, 1.0);       // no new burst starts while Dec is busy
    REQUIRE(mount.axis_running(1));
    mount.ignore_ramped_stops(1, 1);  // the board accepts the stop of Tracking=false, and RA runs on
    int off_code = -2;
    int rate_code = -2;
    auto off = async_on_clock(
        clock, [&] { off_code = alpacacore::test::worker_code_of([&] { driver->set_tracking(false); }); });
    // Ends the burst's worker while that call waits, and starts the next one.
    auto rate = async_on_clock(
        clock, [&] { rate_code = alpacacore::test::worker_code_of([&] { driver->set_declination_rate(10.0); }); });
    const auto ready = [](const auto& call) { return call.wait_for(0s) == std::future_status::ready; };
    REQUIRE(run_clock_until(clock, [&] { return ready(off) && ready(rate); }, std::chrono::milliseconds(20000)));
    CHECK(off_code == static_cast<int>(alpacacore::AlpacaError::DriverException));  // RA did not stop in time
    CHECK(rate_code == 0);
    CHECK(run_clock_until(clock, [&] { return !mount.axis_running(1); }, std::chrono::milliseconds(2000)));
    CHECK(mount.axis_running(2));  // the jog goes on
    CHECK(call_on_clock(clock, [&] { driver->set_connected(false); }, std::chrono::milliseconds(20000)));
}

// #4048: AbortSlew of a jog turns Tracking on again once RA has braked. A Tracking=false that arrives in that wait, for
// RA or for the Dec offset after it, is the last command: both axes rest and Tracking reads false.
TEST_CASE("SkyWatcher async - a Tracking=false while AbortSlew restores Tracking holds (#4048)",
          "[skywatcher][async][abort]") {
    const int waits_for = GENERATE(1, 2);
    CAPTURE(waits_for);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::rig_mc347(), clock);  // ":L" ramps down
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    if (waits_for == 2) driver->set_declination_rate(10.0);
    finish_on_clock(clock, [&] { driver->set_tracking(true); });
    finish_on_clock(clock, [&] { driver->move_axis(0, 3.0); });
    elapse(clock, 2000ms);
    mount.hold_running(waits_for, true);
    const int ra_starts = mount.start_count(1);
    auto abort = async_on_clock(clock, [&] { driver->abort_slew(); });
    if (waits_for == 2) {
        REQUIRE(run_clock_until(clock, [&] { return mount.start_count(1) > ra_starts; }, 5000ms));
        elapse(clock, 200ms);
    }
    REQUIRE(abort.wait_for(0s) != std::future_status::ready);
    int code = -2;
    auto off =
        async_on_clock(clock, [&] { code = alpacacore::test::worker_code_of([&] { driver->set_tracking(false); }); });
    elapse(clock, 300ms);
    mount.hold_running(waits_for, false);
    const auto ready = [](const auto& call) { return call.wait_for(0s) == std::future_status::ready; };
    REQUIRE(run_clock_until(clock, [&] { return ready(off) && ready(abort); }, 10000ms));
    REQUIRE_NOTHROW(abort.get());
    CHECK(code == 0);
    elapse(clock, 3000ms);
    CHECK_FALSE(driver->get_tracking());
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    CHECK(run_clock_until(clock, [&] { return !driver->get_slewing(); }, 5000ms));
    CHECK(call_on_clock(clock, [&] { driver->set_connected(false); }, 20000ms));
}

// #4048: the same while a client's Tracking=true waits, for RA or for the Dec offset.
TEST_CASE("SkyWatcher async - a Tracking=false while a Tracking=true waits holds (#4048)", "[skywatcher][async]") {
    const int waits_for = GENERATE(1, 2);
    const double ra_rate = GENERATE(0.0, 0.99);  // 0.99: under the slow-mode floor, so RA would run in duty bursts
    CAPTURE(waits_for, ra_rate);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_right_ascension_rate(ra_rate);
    driver->set_declination_rate(10.0);
    const int stops = mount.stop_count(waits_for);
    mount.hold_running(waits_for, true);
    int on_code = -2;
    auto on =
        async_on_clock(clock, [&] { on_code = alpacacore::test::worker_code_of([&] { driver->set_tracking(true); }); });
    REQUIRE(run_clock_until(clock, [&] { return mount.stop_count(waits_for) > stops; }, 2000ms));
    REQUIRE(on.wait_for(0s) != std::future_status::ready);
    int off_code = -2;
    auto off = async_on_clock(
        clock, [&] { off_code = alpacacore::test::worker_code_of([&] { driver->set_tracking(false); }); });
    elapse(clock, 300ms);
    mount.hold_running(waits_for, false);
    const auto ready = [](const auto& call) { return call.wait_for(0s) == std::future_status::ready; };
    REQUIRE(run_clock_until(clock, [&] { return ready(on) && ready(off); }, 10000ms));
    CHECK(off_code == 0);
    CHECK((on_code != 0) == (waits_for == 1));  // it lost RA, and says so
    const int ra_starts = mount.start_count(1);
    elapse(clock, 4000ms);  // past the next burst's start
    CHECK(mount.start_count(1) == ra_starts);
    CHECK_FALSE(driver->get_tracking());
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    CHECK(call_on_clock(clock, [&] { driver->set_connected(false); }, 20000ms));
}

// #4048: a Tracking=true that arrives while that Tracking=false waits for Dec to stop is the last command: the older
// write leaves RA, the offset and Tracking to it.
TEST_CASE("SkyWatcher async - a Tracking=true after a Tracking=false during an AbortSlew holds (#4048)",
          "[skywatcher][async][abort]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_declination_rate(10.0);
    finish_on_clock(clock, [&] { driver->set_tracking(true); });
    finish_on_clock(clock, [&] { driver->move_axis(0, 1.0); });
    mount.hold_running(1, true);
    mount.hold_running(2, true);
    auto abort = async_on_clock(clock, [&] { driver->abort_slew(); });
    int off_code = -2;
    auto off = async_on_clock(
        clock, [&] { off_code = alpacacore::test::worker_code_of([&] { driver->set_tracking(false); }); });
    const int dec_stops = mount.stop_count(2);
    mount.hold_running(1, false);
    REQUIRE(run_clock_until(clock, [&] { return mount.stop_count(2) > dec_stops; }, 2000ms));  // it has stopped RA
    // Dec rests now, but the Tracking=false still sleeps on the clock: the newer write has started both axes by then.
    mount.hold_running(2, false);
    int on_code = -2;
    auto on =
        async_on_clock(clock, [&] { on_code = alpacacore::test::worker_code_of([&] { driver->set_tracking(true); }); });
    REQUIRE(on.wait_for(0s) == std::future_status::ready);
    const auto ready = [](const auto& call) { return call.wait_for(0s) == std::future_status::ready; };
    REQUIRE(run_clock_until(clock, [&] { return ready(abort) && ready(off); }, 10000ms));
    REQUIRE_NOTHROW(abort.get());
    CHECK(off_code == 0);
    CHECK(on_code == 0);
    elapse(clock, 1000ms);
    CHECK(driver->get_tracking());
    CHECK(mount.axis_running(1));
    CHECK(mount.axis_running(2));
    finish_on_clock(clock, [&] { driver->set_tracking(false); });
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    CHECK(call_on_clock(clock, [&] { driver->set_connected(false); }, 20000ms));
}

// #4048: Tracking reads true once RA runs, before the Dec offset has started. A Dec start that the board refuses still
// fails the call and leaves Tracking false, so the same write again is no repeated value: it starts both axes.
TEST_CASE("SkyWatcher async - a Tracking=true whose DeclinationRate offset is refused can be sent again (#4048)",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_declination_rate(10.0);
    mount.reject_start_motion(2, 1);
    int code = -2;
    const auto track = [&] { code = alpacacore::test::worker_code_of([&] { driver->set_tracking(true); }); };
    finish_on_clock(clock, track);
    CHECK(code != 0);
    CHECK_FALSE(driver->get_tracking());
    elapse(clock, 1000ms);
    CHECK_FALSE(mount.axis_running(1));  // Tracking=false would be a no-op now, so RA must not run on
    finish_on_clock(clock, track);
    CHECK(code == 0);
    CHECK(driver->get_tracking());
    CHECK(mount.axis_running(1));
    CHECK(mount.axis_running(2));
    CHECK(call_on_clock(clock, [&] { driver->set_connected(false); }, 20000ms));
}

// #4048: RA runs in duty bursts, and the end of the burst that a MoveAxis replaced falls inside AbortSlew's wait for
// RA. The duty worker leaves RA to that restore, on its next tick and when a DeclinationRate write ends it.
TEST_CASE("SkyWatcher async - AbortSlew restores a duty-cycled Tracking past the end of the old burst (#4048)",
          "[skywatcher][async][abort]") {
    const bool write_dec_rate = GENERATE(false, true);
    CAPTURE(write_dec_rate);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_right_ascension_rate(0.99);
    finish_on_clock(clock, [&] { driver->set_tracking(true); });
    require_ra_burst(clock, mount);
    finish_on_clock(clock, [&] { driver->move_axis(0, 3.0); });
    mount.hold_running(1, true);
    auto abort = async_on_clock(clock, [&] { driver->abort_slew(); });
    REQUIRE(abort.wait_for(0s) != std::future_status::ready);
    int code = 0;
    std::future<void> write;
    if (write_dec_rate) {
        write = async_on_clock(
            clock, [&] { code = alpacacore::test::worker_code_of([&] { driver->set_declination_rate(10.0); }); });
    }
    elapse(clock, 3500ms);  // past the end of any burst, and inside the 5 s wait
    mount.hold_running(1, false);
    const int ra_starts = mount.start_count(1);
    const auto ready = [](const auto& call) { return call.wait_for(0s) == std::future_status::ready; };
    REQUIRE(run_clock_until(clock, [&] { return ready(abort) && (!write.valid() || ready(write)); }, 10000ms));
    REQUIRE_NOTHROW(abort.get());
    CHECK(code == 0);
    CHECK(driver->get_tracking());
    CHECK(run_clock_until(clock, [&] { return mount.start_count(1) >= ra_starts + 2; }, 10000ms));  // bursts go on
    CHECK(mount.axis_running(2) == write_dec_rate);
    finish_on_clock(clock, [&] { driver->set_tracking(false); });
    CHECK(call_on_clock(clock, [&] { driver->set_connected(false); }, 20000ms));
}

// #4048: the same for a client's Tracking=true that waits for RA after an AbortSlew of a slew.
TEST_CASE("SkyWatcher async - a duty-cycled Tracking=true waits past the end of the old burst (#4048)",
          "[skywatcher][async][abort]") {
    const bool write_dec_rate = GENERATE(false, true);
    CAPTURE(write_dec_rate);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_right_ascension_rate(0.99);
    finish_on_clock(clock, [&] { driver->set_tracking(true); });
    require_ra_burst(clock, mount);
    mount.hold_running(1, true);
    driver->abort_slew();
    int on_code = -2;
    auto on =
        async_on_clock(clock, [&] { on_code = alpacacore::test::worker_code_of([&] { driver->set_tracking(true); }); });
    REQUIRE(on.wait_for(0s) != std::future_status::ready);
    int code = 0;
    std::future<void> write;
    if (write_dec_rate) {
        write = async_on_clock(
            clock, [&] { code = alpacacore::test::worker_code_of([&] { driver->set_declination_rate(10.0); }); });
    }
    elapse(clock, 3500ms);
    mount.hold_running(1, false);
    const int ra_starts = mount.start_count(1);
    const auto ready = [](const auto& call) { return call.wait_for(0s) == std::future_status::ready; };
    REQUIRE(run_clock_until(clock, [&] { return ready(on) && (!write.valid() || ready(write)); }, 10000ms));
    CHECK(on_code == 0);
    CHECK(code == 0);
    CHECK(driver->get_tracking());
    CHECK(run_clock_until(clock, [&] { return mount.start_count(1) >= ra_starts + 2; }, 10000ms));
    CHECK(mount.axis_running(2) == write_dec_rate);
    finish_on_clock(clock, [&] { driver->set_tracking(false); });
    CHECK(call_on_clock(clock, [&] { driver->set_connected(false); }, 20000ms));
}

// #4048: a Tracking=true that arrives while a plain Tracking=false waits, for RA or for Dec, is the last command.
TEST_CASE("SkyWatcher async - a Tracking=true while a Tracking=false waits holds (#4048)", "[skywatcher][async]") {
    const int waits_for = GENERATE(1, 2);
    CAPTURE(waits_for);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_declination_rate(10.0);
    finish_on_clock(clock, [&] { driver->set_tracking(true); });
    const int stops = mount.stop_count(waits_for);
    mount.hold_running(waits_for, true);
    int off_code = -2;
    auto off = async_on_clock(
        clock, [&] { off_code = alpacacore::test::worker_code_of([&] { driver->set_tracking(false); }); });
    REQUIRE(run_clock_until(clock, [&] { return mount.stop_count(waits_for) > stops; }, 2000ms));
    REQUIRE(off.wait_for(0s) != std::future_status::ready);
    int on_code = -2;
    auto on =
        async_on_clock(clock, [&] { on_code = alpacacore::test::worker_code_of([&] { driver->set_tracking(true); }); });
    elapse(clock, 300ms);
    mount.hold_running(waits_for, false);
    const auto ready = [](const auto& call) { return call.wait_for(0s) == std::future_status::ready; };
    REQUIRE(run_clock_until(clock, [&] { return ready(on) && ready(off); }, 10000ms));
    CHECK(on_code == 0);
    CHECK((off_code != 0) == (waits_for == 1));  // it lost RA, and says so
    elapse(clock, 1000ms);
    CHECK(driver->get_tracking());
    CHECK(mount.axis_running(1));
    CHECK(mount.axis_running(2));
    finish_on_clock(clock, [&] { driver->set_tracking(false); });
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    CHECK(call_on_clock(clock, [&] { driver->set_connected(false); }, 20000ms));
}

// #4048: Tracking is off once RA rests. A DeclinationRate write while the Tracking=false still waits for Dec is stored
// for the next Tracking=true and starts nothing.
TEST_CASE("SkyWatcher async - a DeclinationRate write while a Tracking=false waits for Dec starts nothing (#4048)",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_declination_rate(10.0);
    finish_on_clock(clock, [&] { driver->set_tracking(true); });
    const int stops = mount.stop_count(2);
    mount.hold_running(2, true);
    int off_code = -2;
    auto off = async_on_clock(
        clock, [&] { off_code = alpacacore::test::worker_code_of([&] { driver->set_tracking(false); }); });
    REQUIRE(run_clock_until(clock, [&] { return mount.stop_count(2) > stops; }, 2000ms));
    REQUIRE(off.wait_for(0s) != std::future_status::ready);
    int code = -2;
    auto write = async_on_clock(
        clock, [&] { code = alpacacore::test::worker_code_of([&] { driver->set_declination_rate(12.0); }); });
    elapse(clock, 300ms);
    mount.hold_running(2, false);
    const auto ready = [](const auto& call) { return call.wait_for(0s) == std::future_status::ready; };
    REQUIRE(run_clock_until(clock, [&] { return ready(off) && ready(write); }, 10000ms));
    CHECK(off_code == 0);
    CHECK(code == 0);
    elapse(clock, 1000ms);
    CHECK_FALSE(driver->get_tracking());
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    CHECK(driver->get_declination_rate() == 12.0);
    finish_on_clock(clock, [&] { driver->set_tracking(true); });
    CHECK(mount.axis_running(2));
    CHECK(call_on_clock(clock, [&] { driver->set_connected(false); }, 20000ms));
}

// #4048: a Tracking=false whose wait for Dec fails still reads Tracking true, so the same write again stops Dec.
TEST_CASE("SkyWatcher async - a Tracking=false that does not stop Dec can be sent again (#4048)",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_declination_rate(10.0);
    finish_on_clock(clock, [&] { driver->set_tracking(true); });
    mount.hold_running(2, true);
    int code = -2;
    const auto off = [&] { code = alpacacore::test::worker_code_of([&] { driver->set_tracking(false); }); };
    finish_on_clock(clock, off);
    CHECK(code != 0);
    CHECK(driver->get_tracking());
    mount.hold_running(2, false);
    const int stops = mount.stop_count(2);
    finish_on_clock(clock, off);
    CHECK(code == 0);
    CHECK(mount.stop_count(2) > stops);
    CHECK_FALSE(driver->get_tracking());
    CHECK(call_on_clock(clock, [&] { driver->set_connected(false); }, 20000ms));
}

// #4048: a Park and a FindHome end with Tracking off, so a Tracking=false during one changes nothing in it.
TEST_CASE("SkyWatcher async - Tracking=false during a Park or FindHome leaves the motion alone (#4048)",
          "[skywatcher][async][park]") {
    const std::string motion = GENERATE("Park", "count-frame FindHome", "AutoHome");
    const auto delay = GENERATE(0ms, 500ms, 3000ms);
    CAPTURE(motion, delay.count());
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(motion == "AutoHome" ? FakeMountProfile::wave_100i() : FakeMountProfile::eqm35_pro(),
                              clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_declination_rate(10.0);
    mount.jump_axis_degrees(1, 20.0);
    mount.jump_axis_degrees(2, 20.0);
    finish_on_clock(clock, [&] { driver->set_tracking(true); });
    motion == "Park" ? driver->park() : driver->find_home();
    elapse(clock, delay);
    int code = -2;
    finish_on_clock(clock, [&] { code = alpacacore::test::worker_code_of([&] { driver->set_tracking(false); }); });
    CHECK(code == 0);
    CHECK_FALSE(driver->get_tracking());
    std::string error;
    REQUIRE(run_clock_until(
        clock,
        [&] {
            bool slewing = true;
            return alpacacore::test::error_code_of([&] { slewing = driver->get_slewing(); }, &error) != 0 || !slewing;
        },
        300000ms));
    CHECK(error.empty());
    CHECK((motion == "Park" ? driver->get_at_park() : driver->get_at_home()));
    CHECK(std::abs(mount.axis_degrees(1)) < 0.1);
    CHECK(std::abs(mount.axis_degrees(2)) < 0.1);
    CHECK_FALSE(driver->get_tracking());
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    CHECK(call_on_clock(clock, [&] { driver->set_connected(false); }, 20000ms));
}

// #4048: Tracking=false stops the DeclinationRate offset, not a MoveAxis that has Dec. The MoveAxis runs to its own
// end, and no offset follows it.
TEST_CASE("SkyWatcher async - Tracking=false leaves a Dec MoveAxis alone with a DeclinationRate set (#4048)",
          "[skywatcher][async][moveaxis]") {
    const bool in_wait = GENERATE(false, true);  // the MoveAxis still waits for Dec to stop
    CAPTURE(in_wait);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_declination_rate(5.0);
    finish_on_clock(clock, [&] { driver->set_tracking(true); });
    REQUIRE(mount.axis_running(2));
    mount.hold_running(2, in_wait);
    int jog_code = -2;
    auto jog =
        async_on_clock(clock, [&] { jog_code = alpacacore::test::worker_code_of([&] { driver->move_axis(1, 1.0); }); });
    REQUIRE((jog.wait_for(0s) != std::future_status::ready) == in_wait);
    const int stops = mount.stop_count(2);
    int code = -2;
    finish_on_clock(clock, [&] { code = alpacacore::test::worker_code_of([&] { driver->set_tracking(false); }); });
    CHECK(code == 0);
    CHECK_FALSE(driver->get_tracking());
    CHECK_FALSE(mount.axis_running(1));
    mount.hold_running(2, false);
    elapse(clock, 1000ms);
    REQUIRE(wait_until([&] { return jog.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK(jog_code == 0);
    CHECK(mount.axis_running(2));
    CHECK(mount.stop_count(2) == stops);
    finish_on_clock(clock, [&] { driver->move_axis(1, 0.0); });
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, 10000ms));
    elapse(clock, 2000ms);
    CHECK_FALSE(mount.axis_running(2));
    CHECK(call_on_clock(clock, [&] { driver->set_connected(false); }, 20000ms));
}

// #4048: a MoveAxis on Dec, sent while AbortSlew waits for RA, waits for Dec itself. AbortSlew's restore of Tracking
// starts no DeclinationRate offset then, which would end the MoveAxis: not at once, and not from the duty worker.
TEST_CASE("SkyWatcher async - a Dec MoveAxis during an AbortSlew keeps Dec with a DeclinationRate set (#4048)",
          "[skywatcher][async][abort][moveaxis]") {
    const double dec_rate = GENERATE(10.0, 0.1);  // 0.1: under the slow-mode floor, so Dec runs in duty bursts
    const bool in_wait = GENERATE(false, true);   // Dec is still braking when RA has stopped
    CAPTURE(dec_rate, in_wait);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::rig_mc347(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_declination_rate(dec_rate);
    finish_on_clock(clock, [&] { driver->set_tracking(true); });
    finish_on_clock(clock, [&] { driver->move_axis(0, 3.0); });
    elapse(clock, 4000ms);  // past the end of a burst
    const int ra_starts = mount.start_count(1);
    auto abort = async_on_clock(clock, [&] { driver->abort_slew(); });
    REQUIRE(abort.wait_for(0s) != std::future_status::ready);
    mount.hold_running(2, in_wait);
    int code = -2;
    auto jog =
        async_on_clock(clock, [&] { code = alpacacore::test::worker_code_of([&] { driver->move_axis(1, 1.0); }); });
    REQUIRE(run_clock_until(clock, [&] { return mount.start_count(1) > ra_starts; }, 5000ms));
    elapse(clock, 500ms);  // RA tracks again, and the duty worker has had its ticks
    mount.hold_running(2, false);
    const auto ready = [](const auto& call) { return call.wait_for(0s) == std::future_status::ready; };
    CHECK(run_clock_until(clock, [&] { return ready(jog) && ready(abort); }, 10000ms));
    REQUIRE(clock.drain_until([&] { return ready(jog) && ready(abort); }, kClockStep, 20s));  // no hang when it failed
    REQUIRE_NOTHROW(abort.get());
    CHECK(code == 0);
    elapse(clock, 1000ms);
    CHECK(driver->get_tracking());
    CHECK(mount.axis_running(1));
    CHECK(driver->get_slewing());
    CHECK(mount.axis_running(2));
    finish_on_clock(clock, [&] { driver->move_axis(1, 0.0); });
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, 10000ms));
    CHECK(run_clock_until(clock, [&] { return mount.axis_running(2); }, 5000ms));  // the offset runs again
    finish_on_clock(clock, [&] { driver->set_tracking(false); });                  // a burst would hold the Disconnect
    CHECK(call_on_clock(clock, [&] { driver->set_connected(false); }, 20000ms));
}

// #4048: AbortSlew ends a Dec MoveAxis that still waits for Dec to stop. That MoveAxis has no end that would put the
// DeclinationRate offset back, so AbortSlew's restore of Tracking does.
TEST_CASE("SkyWatcher async - AbortSlew of a Dec MoveAxis in its wait restores the DeclinationRate offset (#4048)",
          "[skywatcher][async][abort][moveaxis]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_declination_rate(10.0);
    finish_on_clock(clock, [&] { driver->set_tracking(true); });
    finish_on_clock(clock, [&] { driver->move_axis(0, 1.0); });
    mount.hold_running(2, true);
    int code = -2;
    auto jog =
        async_on_clock(clock, [&] { code = alpacacore::test::worker_code_of([&] { driver->move_axis(1, 1.0); }); });
    REQUIRE(jog.wait_for(0s) != std::future_status::ready);
    auto abort = async_on_clock(clock, [&] { driver->abort_slew(); });
    mount.hold_running(2, false);
    const auto ready = [](const auto& call) { return call.wait_for(0s) == std::future_status::ready; };
    REQUIRE(run_clock_until(clock, [&] { return ready(jog) && ready(abort); }, 10000ms));
    REQUIRE_NOTHROW(abort.get());
    CHECK(code != 0);
    elapse(clock, 1000ms);
    CHECK(driver->get_tracking());
    CHECK(mount.axis_running(1));
    CHECK(mount.axis_running(2));
    CHECK(run_clock_until(clock, [&] { return !driver->get_slewing(); }, 5000ms));
    CHECK(call_on_clock(clock, [&] { driver->set_connected(false); }, 20000ms));
}

TEST_CASE("SkyWatcher async - Tracking=false as a Dec pulse with a rate offset ends stops RA",
          "[skywatcher][async][pulseguide]") {
    // The Dec pulse end re-applies the DeclinationRate offset, which bumps the
    // motion generation and would supersede a Tracking=false RA stop-wait.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    driver->set_declination_rate(10.0);
    driver->pulse_guide(0, 1500);
    REQUIRE(advance_through(clock, std::chrono::milliseconds(1000)));
    expect_tracking_off_succeeds_with_ramp(mount, *driver, clock, 2000);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a second Tracking=false does not clear the first one's pending state",
          "[skywatcher][async][pulseguide]") {
    // Setter B supersedes setter A inside A's stop-wait poll; A's exit must not
    // clear the pending-off state B still depends on when the parked restore
    // ":J" lands.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    ParkedPulseHook hook(sw::detail::set_pulse_restore_hook);
    driver->pulse_guide(2, 300);
    REQUIRE(hook.wait_parked(std::chrono::seconds(5)));
    const int stops_before = mount.stop_count(1);
    mount.set_stop_ramp_ms(1500);
    std::atomic<bool> threw_b{false};
    std::string what_b;
    std::thread a([&] {
        try {
            driver->set_tracking(false);
        } catch (const std::exception&) {  // superseded by B: expected
        }
    });
    const bool k_seen = wait_until([&] { return mount.stop_count(1) > stops_before; }, 3s);
    std::thread b([&] {
        try {
            driver->set_tracking(false);
        } catch (const std::exception& e) {
            what_b = e.what();
            threw_b = true;
        }
    });
    a.join();
    hook.release();
    b.join();
    REQUIRE(k_seen);
    INFO(what_b);
    CHECK_FALSE(threw_b.load());
    CHECK_FALSE(driver->get_tracking());
    CHECK(wait_until([&] { return !mount.axis_running(1); }, 4s));
    mount.set_stop_ramp_ms(0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - an RA guide pulse sends no :J re-latch on the EQ-AL55i Pro (#666)",
          "[skywatcher][async][pulseguide][al55i]") {
    // open-astro#666: on the EQ-AL55i Pro (0x09) every ":J" on the tracking RA
    // axis re-anchors the board's trajectory on the encoder and steps the
    // position by the servo's following error (~2 counts, sign set by the
    // mount's balance), and a bare ":I" is applied on its own. So an East/West
    // pulse there changes the step period in place with no ":J" at dispatch or
    // at restore. Every other board keeps both kicks.
    // The eq_al55i() fixture reports MC firmware 3.46, read from the same mount
    // before its update to 3.48, which is where the hardware evidence behind the
    // gate comes from. The gate keys on the mount code alone, so the fixture's
    // firmware does not change the rule.
    struct Case {
        const char* name;
        alpacacore::test::FakeMountProfile profile;
        int expected_starts;
    };
    const Case cases[] = {
        {"EQ-AL55i Pro (0x09)", alpacacore::test::FakeMountProfile::eq_al55i(), 0},
        {"Wave 100i (0x44)", alpacacore::test::FakeMountProfile::wave_100i(), 2},
    };
    for (const auto& c : cases) {
        INFO(c.name);
        FakeSkyWatcherMount mount(c.profile);
        REQUIRE(mount.ok());
        auto driver = connected_driver(mount);
        driver->set_tracking(true);
        REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
        const uint32_t sidereal_preset = mount.step_period(1);
        const int starts_before = mount.start_count(1);
        const int stops_before = mount.stop_count(1);

        driver->pulse_guide(2, 300);  // East, short: no rate-applied check
        REQUIRE(wait_until([&] { return mount.step_period(1) != sidereal_preset; }, 3s));
        REQUIRE(wait_until([&] { return mount.step_period(1) == sidereal_preset; }, 5s));
        REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 5s));

        CHECK(mount.start_count(1) - starts_before == c.expected_starts);
        CHECK(mount.stop_count(1) == stops_before);  // in place: the axis never stopped
        CHECK(mount.axis_running(1));

        driver->set_tracking(false);
        driver->set_connected(false);
    }
}

TEST_CASE("SkyWatcher async - a reconnect that fails to identify the EQ-AL55i Pro restores the :J re-latch (#666)",
          "[skywatcher][async][pulseguide][al55i]") {
    // The skip belongs to the board that answered ":e" on THIS connect. The
    // same driver reconnected to a board that does not identify must fall
    // back to the re-latch every other board gets, not keep the previous
    // connection's 0x09 answer. Same shape as the #458 sense test in
    // test_skywatcher_pointing.cpp.
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::eq_al55i());
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);

    auto east_pulse_starts = [&] {
        driver->set_tracking(true);
        REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
        const uint32_t sidereal_preset = mount.step_period(1);
        const int starts_before = mount.start_count(1);
        driver->pulse_guide(2, 300);  // East, short: no rate-applied check
        REQUIRE(wait_until([&] { return mount.step_period(1) != sidereal_preset; }, 3s));
        REQUIRE(wait_until([&] { return mount.step_period(1) == sidereal_preset; }, 5s));
        REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 5s));
        const int starts = mount.start_count(1) - starts_before;
        driver->set_tracking(false);
        return starts;
    };

    CHECK(east_pulse_starts() == 0);  // identified as 0x09: no re-latch

    driver->set_connected(false);
    mount.set_garbled_version_replies(true);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    CHECK(east_pulse_starts() == 2);  // unidentified: dispatch and restore both re-latch

    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a RightAscensionRate write sends no :J re-latch on the EQ-AL55i Pro (#666)",
          "[skywatcher][async][al55i]") {
    // The setter path (apply_ra_tracking_rate_locked) makes the same live
    // in-place change as a pulse, so it follows the same per-board rule.
    // (Fixture firmware is MC 3.46, the same mount before its 3.48 update -- see above.)
    struct Case {
        const char* name;
        alpacacore::test::FakeMountProfile profile;
        int expected_starts;
    };
    const Case cases[] = {
        {"EQ-AL55i Pro (0x09)", alpacacore::test::FakeMountProfile::eq_al55i(), 0},
        {"Wave 100i (0x44)", alpacacore::test::FakeMountProfile::wave_100i(), 1},
    };
    for (const auto& c : cases) {
        INFO(c.name);
        FakeTaskClock clock;
        FakeSkyWatcherMount mount(c.profile, clock);
        REQUIRE(mount.ok());
        auto driver = connected_driver(mount, clock);
        driver->set_tracking(true);
        REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
        const uint32_t sidereal_preset = mount.step_period(1);
        const int starts_before = mount.start_count(1);

        driver->set_right_ascension_rate(0.5);  // continuous, same direction: live ":I"
        REQUIRE(mount.step_period(1) != sidereal_preset);
        REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // the check is parked in its settle
        // Run the background rate-applied check to its verdict (two ":j"
        // samples across its settle and window, both on the clock); the fake
        // applies the bare ":I", so it must not resend.
        const int reads_before = mount.frames_seen('j');
        REQUIRE(run_clock_until(
            clock, [&] { return mount.frames_seen('j') >= reads_before + 2; }, std::chrono::milliseconds(4000)));
        REQUIRE_FALSE(wait_until([&] { return mount.start_count(1) - starts_before > c.expected_starts; }, 300ms));
        CHECK(mount.start_count(1) - starts_before == c.expected_starts);
        CHECK(mount.axis_running(1));

        driver->set_right_ascension_rate(0.0);
        driver->set_tracking(false);
        driver->set_connected(false);
    }
}

TEST_CASE("SkyWatcher async - a stalled bare :I on the EQ-AL55i Pro is still caught by the rate-applied check (#666)",
          "[skywatcher][async][pulseguide][al55i]") {
    // Dropping the ":J" re-latch on 0x09 leaves the sampled check as the only
    // guard against a live ":I" that is stored but not applied. On a pulse long
    // enough to run it, that check must still resend ":I"+":J".
    // (Fixture firmware is MC 3.46, the same mount before its 3.48 update -- see above.)
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::eq_al55i());
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const int starts_before = mount.start_count(1);

    mount.stall_live_rate_writes(1, 1);  // the pulse-rate ":I" is stored, not applied
    driver->pulse_guide(2, 2000);        // East, >= kMinPulseForRateVerifyMs: verified
    REQUIRE(wait_until([&] { return mount.start_count(1) >= starts_before + 1; }, 3s));
    REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 8s));
    // Exactly the check's resend: no dispatch kick and no restore kick.
    CHECK(mount.start_count(1) - starts_before == 1);

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a RightAscensionRate stall that survives the :J kick is caught in the background",
          "[skywatcher][async]") {
    // open-astro/AlpacaBridge#248: the RightAscensionRate / TrackingRate
    // setters (apply_ra_tracking_rate_locked) got the ":J" kick but not the
    // sampled rate-applied check -- they run under mutex_ inside a property
    // call and the check needs an unlocked ~450 ms window. A stall there has
    // no natural end point: RA would track at the wrong rate until the next
    // rate change. The setter now spawns a one-shot background check that
    // re-kicks the axis, without the property call itself waiting for it.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    auto measure_rate = [&] {
        double p0 = mount.physical_degrees(1);
        clock.advance(std::chrono::milliseconds(300));  // mount motion only
        double p1 = mount.physical_degrees(1);
        return (p1 - p0) / 0.3;
    };
    const double sidereal_rate = measure_rate();
    const int starts_before = mount.start_count(1);
    const int stops_before = mount.stop_count(1);

    // A stall that survives the setter's own ":I"+":J": the preset is stored
    // (":i" agrees) and the kick is acknowledged but swallowed. Only the
    // sampled check can recover this.
    mount.stall_live_rate_writes(1, 1);
    mount.ignore_start_relatches(1, 1);
    const auto t0 = std::chrono::steady_clock::now();
    driver->set_right_ascension_rate(0.5);  // continuous, same direction: live ":I" on the tracking axis
    const double setter_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    // The property call must not absorb the ~450 ms sample window.
    REQUIRE(setter_ms < 200.0);
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // the check is parked in its settle

    // The setter's kick, then the background check's re-kick after its
    // settle and sample window on the clock -- and never a stop/restart, the
    // axis keeps running throughout.
    REQUIRE(run_clock_until(
        clock, [&] { return mount.start_count(1) >= starts_before + 2; }, std::chrono::milliseconds(1500)));
    REQUIRE(mount.stop_count(1) == stops_before);
    const double new_rate = measure_rate();
    REQUIRE(std::abs(new_rate - sidereal_rate) > std::abs(sidereal_rate) * 0.1);

    driver->set_right_ascension_rate(0.0);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a pending RightAscensionRate check is reaped by Tracking off and by disconnect",
          "[skywatcher][async]") {
    // The background check is owned like the pulse task: whatever takes the
    // RA axis while its sample window is open reaps it, so its ":I"+":J"
    // resend can never land on an axis someone else just stopped (which
    // would silently restart tracking), and a disconnect joins it instead of
    // leaking a thread into the destructor.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const int starts_before = mount.start_count(1);

    mount.stall_live_rate_writes(1, 1);
    mount.ignore_start_relatches(1, 1);
    driver->set_right_ascension_rate(0.5);
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // the check is parked in its sample window
    driver->set_tracking(false);                                      // lands inside that window
    REQUIRE(wait_until([&] { return !mount.axis_running(1); }, 3s));
    // Give a leaked check its whole window and then some: nothing may
    // restart the axis, and no second ":J" may reach the board.
    clock.advance(std::chrono::milliseconds(3500));
    REQUIRE_FALSE(wait_until([&] { return mount.start_count(1) != starts_before + 1; }, 300ms));
    REQUIRE_FALSE(mount.axis_running(1));
    REQUIRE(mount.start_count(1) == starts_before + 1);  // the setter's own kick only

    // Disconnect racing a fresh check: set_connected(false) must return
    // promptly (the check is cancelled, not waited out) and cleanly.
    driver->set_tracking(true);  // offset 0.5 still stored: restarts at the offset rate
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    mount.stall_live_rate_writes(1, 1);
    mount.ignore_start_relatches(1, 1);
    driver->set_right_ascension_rate(0.0);                            // live change back to sidereal: spawns a check
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // parked in its settle
    const auto t0 = std::chrono::steady_clock::now();
    driver->set_connected(false);
    const double disconnect_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    // Cancelled, not waited out: a check left running holds the disconnect for
    // its settle + window (450 ms measured), a cancelled one for microseconds.
    REQUIRE(disconnect_ms < 200.0);
    REQUIRE_FALSE(driver->get_connected());
    // The disconnect reaped the check: nothing is still parked on the clock.
    CHECK(clock.waiter_count() == 0);
}

TEST_CASE("SkyWatcher async - a rate check past its last wait does not resend after Tracking off",
          "[skywatcher][async]") {
    // The reap case above cancels while the check is parked in a wait. The
    // check's cancel does not join, so a check already past its last wait,
    // with its ":f" status read in flight, must still not put ":I"+":J" into
    // an axis Tracking off just stopped: the resend re-checks its start epoch
    // under the driver mutex.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const int starts_before = mount.start_count(1);

    mount.stall_live_rate_writes(1, 1);
    mount.ignore_start_relatches(1, 1);
    driver->set_right_ascension_rate(0.5);
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // the check is parked in its settle

    // Every reply now takes 150 ms of wall time. The check reads the position
    // twice around its window, then sends ":f"; stop the clock-driving once
    // the second read has been answered, so ":f" is the transaction in flight.
    const int served_before = mount.transactions_served();
    mount.set_reply_latency(std::chrono::milliseconds(150));
    // A watcher stops tracking as soon as the second read is counted (the fake
    // counts a reply just before it sends it), on real time: the clock-driving loop below reacts too slowly to land
    // inside the held ":f" read.
    std::atomic<bool> stopped{false};
    std::thread watcher([&] {
        const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (mount.transactions_served() < served_before + 2 && std::chrono::steady_clock::now() < give_up) {
            std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
        driver->set_tracking(false);  // lands while the check's ":f" read is held
        stopped = true;
    });
    const bool drove = run_clock_until(clock, [&] { return stopped.load(); }, std::chrono::milliseconds(8000));
    watcher.join();
    REQUIRE(drove);
    mount.set_reply_latency(std::chrono::milliseconds(0));
    REQUIRE(wait_until([&] { return !mount.axis_running(1); }, 3s));
    clock.advance(std::chrono::milliseconds(3500));
    REQUIRE_FALSE(wait_until([&] { return mount.start_count(1) != starts_before + 1; }, 600ms));
    REQUIRE_FALSE(mount.axis_running(1));
    REQUIRE(mount.start_count(1) == starts_before + 1);  // the setter's own kick only

    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - the rate-applied check stretches its window to resolve a Lunar TrackingRate stall",
          "[skywatcher][async]") {
    // Hardware 2026-09-10 (EQM-35 Pro): a TrackingRate=Lunar write produced a
    // spurious "did not take" + resend. Lunar is 3.5% off sidereal -- about
    // one count over the fixed 300 ms window, inside the two-read truncation
    // error, so the nearest-rate verdict was a coin flip. The window now
    // stretches until the two candidate rates are >= 4 counts apart (this
    // fake: ~2.4 s), so a REAL Lunar stall is still caught...
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const int starts_before = mount.start_count(1);
    const int stops_before = mount.stop_count(1);
    const uint32_t sidereal_preset = mount.step_period(1);

    mount.stall_live_rate_writes(1, 1);
    mount.ignore_start_relatches(1, 1);
    driver->set_tracking_rate(1);                      // Lunar: live in-place ":I", 3.5% slower
    REQUIRE(mount.step_period(1) != sidereal_preset);  // stored...
    REQUIRE(wait_until([&] { return mount.start_count(1) >= starts_before + 2; }, 4500ms));  // ...and re-kicked
    REQUIRE(mount.stop_count(1) == stops_before);

    driver->set_tracking_rate(0);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a sub-resolution TrackingRate change is not spuriously re-kicked",
          "[skywatcher][async]") {
    // ...while Solar (0.27% off sidereal: 0.09 counts over 300 ms, ~30 s to
    // resolve) is below anything the check can see inside its 3 s cap, so it
    // must NOT sample-and-guess: exactly one ":J" (the setter's own kick),
    // never a resend, on a healthy board.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const int starts_before = mount.start_count(1);

    driver->set_tracking_rate(2);  // Solar
    // A skipped check ends at once; one that went on to sample parks in its
    // settle wait on the clock (the same rendezvous the reap cases use), and
    // the exact fake would still say "took" afterwards, so the park is the
    // only trace of the missing skip.
    CHECK_FALSE(clock.wait_for_waiters(kPollerWaiter + 1, std::chrono::milliseconds(300)));
    elapse(clock, std::chrono::milliseconds(1200));  // well past settle + min window
    REQUIRE(mount.start_count(1) == starts_before + 1);

    driver->set_tracking_rate(0);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE(
    "SkyWatcher async - a pulse whose rate delta is unresolvable within its own duration "
    "does not overshoot the commanded on-time",
    "[skywatcher][async]") {
    // Bot review round 1 on open-astro/AlpacaBridge#248: the pulse dispatch's
    // rate-applied check samples the axis WHILE it is already running at the
    // pulse rate, and the pulse's remaining hold is duration MINUS the time
    // the check took -- clamped at zero, never extended. Before this fix,
    // a low guide rate (small pulse-vs-tracking delta) at a duration right at
    // kMinPulseForRateVerifyMs could stretch the adaptive window toward its
    // 3 s ceiling, well past the 1.5 s commanded duration: the pulse would
    // physically hold the guide rate for however long the check took, over
    // 2x its commanded on-time. The dispatch call now caps its window at
    // (duration - settle), so an unresolvable delta is skipped immediately
    // (an INFO log, not a wait) instead of stretching past the pulse itself.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    // 0.02x sidereal: on this fake's counts-per-revolution, resolving this
    // delta to kMinResolvableDeltaCounts needs several seconds -- more than
    // (kMinPulseForRateVerifyMs - settle) leaves room for.
    driver->set_guide_rate(
        {0.02 * FakeSkyWatcherMount::kSiderealDegPerSec, 0.02 * FakeSkyWatcherMount::kSiderealDegPerSec});
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const uint32_t sidereal_preset = mount.step_period(1);

    constexpr int kPulseMs = 1500;  // exactly kMinPulseForRateVerifyMs: the check DOES run
    driver->pulse_guide(2, kPulseMs);
    REQUIRE(wait_until([&] { return mount.step_period(1) != sidereal_preset; }, 3s));
    auto t0 = std::chrono::steady_clock::now();
    REQUIRE(wait_until([&] { return mount.step_period(1) == sidereal_preset; }, 5s));
    double elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    // Must land close to the commanded 1500 ms, nowhere near the ~3150 ms an
    // unbounded window would have produced.
    REQUIRE(elapsed_ms >= 1300.0);
    REQUIRE(elapsed_ms < 2000.0);

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - re-asserting the same TrackingRate leaves a pending rate check running",
          "[skywatcher][async]") {
    // open-astro/AlpacaBridge#258 review: apply_ra_tracking_rate_locked()
    // reaped any pending check unconditionally, BEFORE its own "nothing
    // changed" early return. set_tracking_rate() has no idempotent-rewrite
    // guard (unlike set_right_ascension_rate), so a client re-asserting the
    // same TrackingRate mid-check cancelled it and spawned no replacement:
    // a stalled ":I" from the first write was then never caught -- the
    // exact unbounded-stall failure the background check exists for.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const int starts_before = mount.start_count(1);
    const int stops_before = mount.stop_count(1);

    // Lunar stall that survives the setter's own ":I"+":J" (fake's lower
    // CPR needs ~2.4 s of window to resolve, so the check is still in
    // flight when the rewrite lands).
    mount.stall_live_rate_writes(1, 1);
    mount.ignore_start_relatches(1, 1);
    driver->set_tracking_rate(1);
    REQUIRE(advance_through(clock, std::chrono::milliseconds(300)));  // inside the sample window
    driver->set_tracking_rate(1);                                     // same value: must NOT drop the check
    REQUIRE(mount.start_count(1) == starts_before + 1);               // and must not write/kick again itself

    REQUIRE(run_clock_until(
        clock, [&] { return mount.start_count(1) >= starts_before + 2; },
        std::chrono::milliseconds(4500)));  // check re-kicked
    REQUIRE(mount.stop_count(1) == stops_before);

    driver->set_tracking_rate(0);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a Dec pulse leaves a pending RA rate check running", "[skywatcher][async]") {
    // open-astro/AlpacaBridge#258 review: the pulse dispatch reaped a pending
    // RA rate-verify check unconditionally, so a North/South pulse (Dec axis
    // only) cancelled it with nothing to replace it. Dec corrections landing
    // inside the check's window are routine while autoguiding; a stalled
    // ":I" from a RightAscensionRate write would then never be caught.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const int starts_before = mount.start_count(1);
    const int stops_before = mount.stop_count(1);

    mount.stall_live_rate_writes(1, 1);
    mount.ignore_start_relatches(1, 1);
    driver->set_right_ascension_rate(0.5);                            // spawns the check
    REQUIRE(advance_through(clock, std::chrono::milliseconds(100)));  // inside its settle
    driver->pulse_guide(0, 200);                                      // North: Dec axis only
    REQUIRE(mount.start_count(1) == starts_before + 1);               // the pulse itself touched no RA

    REQUIRE(run_clock_until(
        clock, [&] { return mount.start_count(1) >= starts_before + 2; },
        std::chrono::milliseconds(1500)));  // check re-kicked
    REQUIRE(mount.stop_count(1) == stops_before);
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(1000)));

    driver->set_right_ascension_rate(0.0);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - UTCDate, SiderealTime and pointing read one time source (#287, #301, #1472)",
          "[skywatcher][async]") {
    // Decision 0001: the driver has one time source at a time. On an
    // NTP-disciplined host a UTCDate write throws PropertyNotImplemented and
    // changes nothing, and all three read the host clock. On an undisciplined
    // host the write is accepted and its offset moves all three. Before #1472
    // the readback honoured every write while a disciplined host's pointing
    // ignored it, so SiderealTime could not be explained from UTCDate. The
    // discipline probe is a seam (#395), so both branches run on every host.
    const bool host_disciplined = GENERATE(true, false);
    const ProbeGuard probe_guard(host_disciplined);
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    REQUIRE(driver->get_connected());

    const auto wrap24 = [](double h) {
        h = std::fmod(h, 24.0);
        return h < 0.0 ? h + 24.0 : h;
    };
    const auto ms_from = [](std::chrono::system_clock::time_point a, std::chrono::system_clock::time_point b) {
        return std::abs(std::chrono::duration_cast<std::chrono::milliseconds>(a - b).count());
    };
    const double lst0 = driver->get_sidereal_time();
    const double ra0 = driver->get_right_ascension();
    if (host_disciplined) {
        require_alpaca_error([&] { driver->set_utc_date(std::chrono::system_clock::now() + std::chrono::hours(1)); },
                             alpacacore::AlpacaError::PropertyNotImplemented);
    } else {
        driver->set_utc_date(std::chrono::system_clock::now() + std::chrono::hours(1));
    }
    const auto expected_utc =
        std::chrono::system_clock::now() + (host_disciplined ? std::chrono::hours(0) : std::chrono::hours(1));
    CHECK(ms_from(driver->get_utc_date(), expected_utc) < 500);

    // The axes have not moved (tracking off, counts fixed) so reported RA
    // follows LST one-for-one: RA = LST - HA. One UT hour is 1.0027379
    // sidereal hours.
    const double d_lst = wrap24(driver->get_sidereal_time() - lst0);
    const double d_ra = wrap24(driver->get_right_ascension() - ra0);
    if (host_disciplined) {
        CHECK((d_lst < 0.002 || d_lst > 23.998));
        CHECK((d_ra < 0.002 || d_ra > 23.998));
        driver->set_connected(false);
        return;
    }
    CHECK(d_lst > 1.0027379 - 0.002);
    CHECK(d_lst < 1.0027379 + 0.002);
    CHECK(d_ra > 1.0027379 - 0.002);
    CHECK(d_ra < 1.0027379 + 0.002);

    // Setting the clock back to the host's time moves all three back.
    driver->set_utc_date(std::chrono::system_clock::now());
    const double d_back = wrap24(driver->get_sidereal_time() - lst0);
    CHECK((d_back < 0.002 || d_back > 23.998));
    CHECK(ms_from(driver->get_utc_date(), std::chrono::system_clock::now()) < 500);

    // open-astro#414: the offset is session state. Arm it again, then
    // disconnect and reconnect: all three are back on the host clock until
    // the client writes UTCDate once more.
    driver->set_utc_date(std::chrono::system_clock::now() + std::chrono::hours(1));
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(ms_from(driver->get_utc_date(), std::chrono::system_clock::now()) < 500);
    const double d_reconnect = wrap24(driver->get_sidereal_time() - lst0);
    CHECK((d_reconnect < 0.002 || d_reconnect > 23.998));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher - the pointing clock ignores a client offset on an NTP-disciplined host (#301)",
          "[skywatcher][unit]") {
    // Since #1472 UTCDate, SiderealTime and pointing all read the clock this
    // rule picks (decision 0001). Pure, so it is testable without an NTP
    // daemon and without stepping the test host's clock.
    using alpacacore::vendor::skywatcher::detail::pointing_uses_client_offset;

    // No surviving offset: nothing to apply, whatever the host is doing. That
    // covers both "the client never wrote one" and "the host clock was
    // stepped afterwards, so the delta describes a clock that no longer
    // exists" (#291 review) -- client_offset_survives() collapses the
    // two before the rule is asked.
    CHECK_FALSE(pointing_uses_client_offset(false, false));
    CHECK_FALSE(pointing_uses_client_offset(false, true));

    // The off-grid case #289 exists for: no NTP, so the client's time is the
    // only correct time the host will ever see, and it must reach the mount.
    CHECK(pointing_uses_client_offset(true, false));

    // An NTP-disciplined host has the better clock, and the router already
    // refused to step it. A tablet 30 minutes out must not skew every goto by
    // 7.5 degrees of RA on a rig whose own time is good.
    CHECK_FALSE(pointing_uses_client_offset(true, true));
}

TEST_CASE("SkyWatcher async - an accepted UTCDate write reads back on an undisciplined host (#301, #1472)",
          "[skywatcher][async]") {
    // ConformU writes UTCDate and reads it back. On a host without NTP the
    // write is the time source, so the readback is the client's value.
    const ProbeGuard probe_guard(false);
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    REQUIRE(driver->get_connected());

    for (const auto skew : {std::chrono::minutes(37), std::chrono::minutes(-37)}) {
        driver->set_utc_date(std::chrono::system_clock::now() + skew);
        const auto error = std::chrono::duration_cast<std::chrono::milliseconds>(
            driver->get_utc_date() - (std::chrono::system_clock::now() + skew));
        CHECK(std::abs(error.count()) < 500);
    }
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - connects without a site and refuses what needs one (#1474)", "[skywatcher][async]") {
    // Decision 0019: the mount stores no site of its own, and the sky frame,
    // the RA tracking direction and the Dec rate and guide sign all depend on
    // the hemisphere. A client may connect first and write its site after, so
    // the connect succeeds and every member that would point by an unknown
    // site throws InvalidOperation instead; site-free members keep answering.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());

    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), std::nullopt, std::nullopt, std::nullopt);
    REQUIRE_NOTHROW(driver->set_connected(true));
    REQUIRE(driver->get_connected());
    // The connect sent no motion: nothing hemisphere-dependent reached the board.
    CHECK(mount.start_count(1) == 0);
    CHECK(mount.start_count(2) == 0);

    const int invalid_operation = alpacacore::AlpacaError::InvalidOperation;
    require_alpaca_error([&] { driver->get_site_latitude(); }, invalid_operation);
    require_alpaca_error([&] { driver->get_site_longitude(); }, invalid_operation);
    require_alpaca_error([&] { driver->get_site_elevation(); }, invalid_operation);
    require_alpaca_error([&] { driver->get_right_ascension(); }, invalid_operation);
    require_alpaca_error([&] { driver->get_declination(); }, invalid_operation);
    require_alpaca_error([&] { driver->get_altitude(); }, invalid_operation);
    require_alpaca_error([&] { driver->get_azimuth(); }, invalid_operation);
    require_alpaca_error([&] { driver->get_sidereal_time(); }, invalid_operation);
    require_alpaca_error([&] { driver->get_side_of_pier(); }, invalid_operation);
    require_alpaca_error([&] { driver->get_destination_side_of_pier(5.0, 10.0); }, invalid_operation);
    require_alpaca_error([&] { driver->set_tracking(true); }, invalid_operation);
    require_alpaca_error([&] { driver->slew_to_coordinates_async(5.0, 10.0); }, invalid_operation);
    require_alpaca_error([&] { driver->sync_to_coordinates(5.0, 10.0); }, invalid_operation);
    require_alpaca_error([&] { driver->move_axis(0, 1.0); }, invalid_operation);
    require_alpaca_error([&] { driver->pulse_guide(0, 100); }, invalid_operation);
    require_alpaca_error([&] { driver->set_right_ascension_rate(0.01); }, invalid_operation);
    require_alpaca_error([&] { driver->set_declination_rate(1.0); }, invalid_operation);
    // Nothing the refusals above reached moved the board.
    CHECK(mount.start_count(1) == 0);
    CHECK(mount.start_count(2) == 0);

    // Members that do not depend on the site keep answering.
    CHECK_FALSE(driver->get_tracking());
    CHECK_FALSE(driver->get_slewing());
    CHECK_FALSE(driver->get_at_park());
    CHECK_NOTHROW(driver->get_utc_date());
    CHECK_NOTHROW(driver->abort_slew());
    // DeviceState leaves out what throws and still reports the rest.
    const auto state = driver->get_device_state();
    const auto has = [&](const std::string& name) {
        return std::any_of(state.begin(), state.end(), [&](const auto& item) { return item.name == name; });
    };
    CHECK_FALSE(has("RightAscension"));
    CHECK_FALSE(has("SiderealTime"));
    CHECK(has("Tracking"));

    // Writing the second coordinate makes the mount usable without a reconnect.
    driver->set_site_latitude(-33.856784);
    require_alpaca_error([&] { driver->get_right_ascension(); }, invalid_operation);
    driver->set_site_longitude(151.215297);
    CHECK_NOTHROW(driver->get_right_ascension());
    CHECK_NOTHROW(driver->get_sidereal_time());
    CHECK(driver->get_site_latitude() == -33.856784);
    REQUIRE_NOTHROW(driver->set_tracking(true));
    CHECK(driver->get_tracking());
    // Elevation waits for its own write, not for the coordinates.
    require_alpaca_error([&] { driver->get_site_elevation(); }, invalid_operation);
    driver->set_site_elevation(15.0);
    CHECK(driver->get_site_elevation() == 15.0);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - SiteElevation never waits behind device I/O (decision 0016)", "[skywatcher][async]") {
    // Falsified by: taking mutex_ in get_site_elevation(), which queues the
    // getter behind SetPark's position refresh held up on the wire.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), -33.856784, 151.215297, 42.0);
    REQUIRE_NOTHROW(driver->set_connected(true));

    constexpr auto kHold = std::chrono::milliseconds(1500);
    mount.hold_next_reply(kHold);
    std::thread parking([&] { driver->set_park(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(150));  // SetPark is inside its exchange

    const auto started = std::chrono::steady_clock::now();
    CHECK(driver->get_site_elevation() == 42.0);
    driver->set_site_elevation(15.0);
    CHECK(driver->get_site_elevation() == 15.0);
    const auto waited = std::chrono::steady_clock::now() - started;
    parking.join();
    CHECK(waited < kHold / 3);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - one configured coordinate is not enough to point (#274, #1474)", "[skywatcher][async]") {
    // Latitude alone: the hemisphere is known but LST is not; longitude alone,
    // the reverse. Either connects and still refuses to point, and the getter
    // of the coordinate that was set answers.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    const int invalid_operation = alpacacore::AlpacaError::InvalidOperation;

    auto lat_only = sw::create_skywatcher_telescope(0, endpoint(mount), -33.87, std::nullopt, std::nullopt);
    REQUIRE_NOTHROW(lat_only->set_connected(true));
    CHECK(lat_only->get_site_latitude() == -33.87);
    require_alpaca_error([&] { lat_only->get_site_longitude(); }, invalid_operation);
    require_alpaca_error([&] { lat_only->get_right_ascension(); }, invalid_operation);
    require_alpaca_error([&] { lat_only->set_tracking(true); }, invalid_operation);
    lat_only->set_connected(false);

    auto lon_only = sw::create_skywatcher_telescope(0, endpoint(mount), std::nullopt, 151.21, std::nullopt);
    REQUIRE_NOTHROW(lon_only->set_connected(true));
    CHECK(lon_only->get_site_longitude() == 151.21);
    require_alpaca_error([&] { lon_only->get_site_latitude(); }, invalid_operation);
    require_alpaca_error([&] { lon_only->get_sidereal_time(); }, invalid_operation);
    require_alpaca_error([&] { lon_only->set_tracking(true); }, invalid_operation);
    lon_only->set_connected(false);
}

TEST_CASE("SkyWatcher async - 0.0/0.0 configured explicitly is accepted (#274)", "[skywatcher][async]") {
    // Null island is a real place. The guard is about provenance, not about
    // the value, so a device deliberately configured there must connect.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());

    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 0.0, 0.0, 0.0);
    REQUIRE_NOTHROW(driver->set_connected(true));
    CHECK(driver->get_connected());
    CHECK(driver->get_site_latitude() == 0.0);
    CHECK(driver->get_site_longitude() == 0.0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - the ASCOM setters before Connected supply the site (#274, #1474)",
          "[skywatcher][async]") {
    // A raw Alpaca client that writes SiteLatitude and SiteLongitude before
    // Connected has supplied what the config would have. Both setters work
    // while disconnected.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());

    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), std::nullopt, std::nullopt, std::nullopt);
    driver->set_site_latitude(-33.87);
    driver->set_site_longitude(151.21);
    REQUIRE_NOTHROW(driver->set_connected(true));
    CHECK(driver->get_connected());
    CHECK_NOTHROW(driver->get_right_ascension());
    REQUIRE_NOTHROW(driver->set_tracking(true));
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher - a host clock step drops the client UTCDate offset (#291 review)", "[skywatcher][unit]") {
    // The offset is a delta against the host clock at write time. When the
    // host clock is corrected afterwards (Sync Time, NTP, `date`), applying
    // the stale delta on top of it would move every LST-derived value by the
    // old error, so client_offset_survives() drops it -- for the
    // UTCDate readback as well as for pointing, since both time paths ask it
    // (#301). The rule is pure: the system clock and the steady clock must
    // have advanced by the same amount.
    using namespace std::chrono;
    using alpacacore::vendor::skywatcher::detail::host_clock_stepped;
    // Both clocks advanced together: no step.
    CHECK_FALSE(host_clock_stepped(seconds(90), seconds(90)));
    CHECK_FALSE(host_clock_stepped(milliseconds(90400), milliseconds(90000)));
    // Host clock jumped 20 minutes forward (Sync Time on a slow clock) or
    // 20 minutes back while the steady clock advanced 90 s: stepped.
    CHECK(host_clock_stepped(seconds(90) + minutes(20), seconds(90)));
    CHECK(host_clock_stepped(seconds(90) - minutes(20), seconds(90)));
    // Right at the tolerance edge: 1 s drift is not a step, 1.5 s is.
    CHECK_FALSE(host_clock_stepped(seconds(91), seconds(90)));
    CHECK(host_clock_stepped(milliseconds(91500), seconds(90)));
}

TEST_CASE("SkyWatcher async - target properties are independently set (#304, #391)", "[skywatcher][async]") {
    // Moved here from the unit file when the getters gained check_connected()
    // (#391): ASCOM treats the two target properties as independent, each
    // throwing ValueNotSet until that property itself has been written.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    REQUIRE(driver->get_connected());

    require_alpaca_error([&] { driver->get_target_right_ascension(); }, alpacacore::AlpacaError::ValueNotSet);
    require_alpaca_error([&] { driver->get_target_declination(); }, alpacacore::AlpacaError::ValueNotSet);

    // Writing RA must not unlock Dec.
    driver->set_target_right_ascension(7.25);
    CHECK(driver->get_target_right_ascension() == 7.25);
    require_alpaca_error([&] { driver->get_target_declination(); }, alpacacore::AlpacaError::ValueNotSet);
    require_alpaca_error([&] { driver->slew_to_target(); }, alpacacore::AlpacaError::ValueNotSet);

    // Writing Dec unlocks the second property without disturbing the first.
    driver->set_target_declination(-12.5);
    CHECK(driver->get_target_right_ascension() == 7.25);
    CHECK(driver->get_target_declination() == -12.5);

    // Updating one leaves the other intact.
    driver->set_target_right_ascension(3.0);
    CHECK(driver->get_target_declination() == -12.5);
    driver->set_connected(false);

    // Disconnected, the getters say NotConnected first, whatever was set.
    require_alpaca_error([&] { driver->get_target_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_target_declination(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("SkyWatcher async - Dec written first leaves RA unset (#304)", "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_target_declination(41.0);
    CHECK(driver->get_target_declination() == 41.0);
    require_alpaca_error([&] { driver->get_target_right_ascension(); }, alpacacore::AlpacaError::ValueNotSet);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a slew refused at dispatch still publishes the target (#404)", "[skywatcher][async]") {
    // The three writers agree: the target is what the client asked for, set
    // before dispatch. The fake refuses the next ":J" start, so the
    // synchronous slew throws at dispatch; the target must still read back.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);       // equatorial slews need Tracking (open-astro#1274)
    mount.reject_start_motion(1, 1);  // kAxisRa; the goto starts RA first, so that throw is the dispatch failure
    require_alpaca_error([&] { driver->slew_to_coordinates(5.5, -25.0); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_slewing());
    CHECK(std::abs(driver->get_target_right_ascension() - 5.5) < 1e-9);
    CHECK(std::abs(driver->get_target_declination() + 25.0) < 1e-9);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a synchronous goto that fails after RA started stops the axes (#2407)",
          "[skywatcher][async]") {
    // The blocking SlewToCoordinates half of #2407: RA's goto starts, Dec's
    // ":J" is refused, and the call throws to the client. Slewing reads false
    // from then on, so nothing may still be moving.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);       // equatorial slews need Tracking (open-astro#1274)
    mount.reject_start_motion(2, 1);  // kAxisDec: RA has started its goto when this throws
    const double lst = driver->get_sidereal_time();
    CHECK_THROWS_AS(driver->slew_to_coordinates(std::fmod(lst - 5.0 + 24.0, 24.0), 20.0), alpacacore::AlpacaException);
    CHECK_FALSE(driver->get_slewing());
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a sync that fails after its writes still publishes the target (#404)",
          "[skywatcher][async]") {
    // The sync half of #404: with tracking on, the sync stops RA, writes both
    // ":E" positions, then restarts tracking. The fake refuses that restart
    // (":J" answered "!2"), so sync_to_coordinates() throws after the point
    // the old code published the target. The pair must still read back.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 5s));
    mount.reject_start_motion(1, 1);
    require_alpaca_error([&] { driver->sync_to_coordinates(5.5, -25.0); }, alpacacore::AlpacaError::DriverException);
    CHECK(std::abs(driver->get_target_right_ascension() - 5.5) < 1e-9);
    CHECK(std::abs(driver->get_target_declination() + 25.0) < 1e-9);
    driver->set_connected(false);
}

TEST_CASE(
    "SkyWatcher async - discipline gained after the write moves UTCDate and pointing to the host clock (#405, #1472)",
    "[skywatcher][async]") {
    // Host undisciplined at the write: the client's +1 h reaches LST. The
    // host then becomes disciplined without a step (NTP slewing a clock that
    // was already close), which the step detector cannot see. The pointing
    // path re-samples the probe at most once per interval and drops back to
    // the host clock, and the UTCDate readback with it (#1472).
    // Process-wide probe state is installed and restored by the guard, so a
    // REQUIRE that throws out of the case cannot leave a lambda that
    // captures this frame in the global slot.
    std::atomic<bool> disciplined{false};
    const ProbeGuard probe_guard([&] { return disciplined.load(); }, std::chrono::milliseconds(50));
    {
        FakeSkyWatcherMount mount;
        REQUIRE(mount.ok());
        auto driver = connected_driver(mount);
        const auto wrap24 = [](double h) {
            h = std::fmod(h, 24.0);
            return h < 0.0 ? h + 24.0 : h;
        };
        const double lst0 = driver->get_sidereal_time();
        driver->set_utc_date(std::chrono::system_clock::now() + std::chrono::hours(1));
        const double d_before = wrap24(driver->get_sidereal_time() - lst0);
        CHECK(d_before > 1.0027379 - 0.002);

        disciplined = true;
        // real time: the discipline resample runs on the host clock (out of scope for the task clock)
        std::this_thread::sleep_for(std::chrono::milliseconds(80));
        static_cast<void>(driver->get_sidereal_time());  // the read that re-samples
        const double d_after = wrap24(driver->get_sidereal_time() - lst0);
        CHECK((d_after < 0.002 || d_after > 23.998));
        // #1472: the readback moved back to the host clock with LST, and the
        // next write is refused.
        const auto readback = std::chrono::duration_cast<std::chrono::milliseconds>(driver->get_utc_date() -
                                                                                    std::chrono::system_clock::now());
        CHECK(std::abs(readback.count()) < 500);
        require_alpaca_error([&] { driver->set_utc_date(std::chrono::system_clock::now()); },
                             alpacacore::AlpacaError::PropertyNotImplemented);
        driver->set_connected(false);
    }
}

// #2889: a zero resample interval turns the #405 re-sample off: a host that becomes disciplined after the write
// leaves the client's offset in force, with no probe call.
TEST_CASE("SkyWatcher async - a zero discipline resample interval keeps the client's offset (#405)",
          "[skywatcher][async]") {
    std::atomic<bool> disciplined{false};
    std::atomic<int> probes{0};
    const ProbeGuard probe_guard(
        [&] {
            ++probes;
            return disciplined.load();
        },
        std::chrono::milliseconds(0));
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_utc_date(std::chrono::system_clock::now() + std::chrono::hours(1));
    const int probes_at_write = probes.load();
    disciplined = true;
    const auto offset =
        std::chrono::duration_cast<std::chrono::minutes>(driver->get_utc_date() - std::chrono::system_clock::now());
    CHECK(offset.count() >= 59);
    CHECK(probes.load() == probes_at_write);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - syncing by coordinates sets both target flags (#304)", "[skywatcher][async]") {
    // The split half of #304 that the unit cases do not reach: the three
    // writers that set BOTH coordinates at once must keep doing so. A future
    // edit that dropped one assignment would leave the other target property
    // throwing ValueNotSet after a sync, and nothing else in the suite would
    // notice -- the unit cases only exercise the per-property setters.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);

    // Nothing is set on a fresh connect: reset_runtime_state_locked() clears
    // both, which is what makes ConformU's read-before-write check pass.
    require_alpaca_error([&] { (void)driver->get_target_right_ascension(); }, alpacacore::AlpacaError::ValueNotSet);
    require_alpaca_error([&] { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::ValueNotSet);

    // Sync rather than slew: it sets the same pair through the same locked
    // path and returns without leaving a task running.
    driver->sync_to_coordinates(5.5, -25.0);
    CHECK(std::abs(driver->get_target_right_ascension() - 5.5) < 1e-9);
    CHECK(std::abs(driver->get_target_declination() + 25.0) < 1e-9);

    // And a reconnect clears both again, so the pair never survives a session.
    // get_connected() is asserted between the two calls on purpose: without
    // it the case is self-satisfying, since a reconnect that silently failed
    // would leave both getters throwing and everything below would pass.
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_target_right_ascension(); }, alpacacore::AlpacaError::ValueNotSet);
    require_alpaca_error([&] { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::ValueNotSet);
    driver->set_connected(false);
}

// ---------------------------------------------------------------------------
// PR #448: the post-slew tracking-rate check, the landing-settle wait, and the
// Slewing/restore ordering. Before these, deleting either
// verify_post_slew_tracking_rate_locked() or wait_axis_stationary_locked()
// left the suite green.
// ---------------------------------------------------------------------------

TEST_CASE("SkyWatcher async - a goto whose tracking restarts at the wrong rate is stopped and restarted",
          "[skywatcher][async]") {
    // The #432 failure: the goto lands, tracking is re-applied, the board
    // acknowledges it and ":i" reads back exactly what was written -- and the
    // axis still runs at the wrong rate. Only the sampled ":j1" check can see
    // that, which is why it exists.
    //
    // The signal asserted here is the check's OWN WARN. Stop counts cannot
    // isolate it: dispatch_goto_locked() stops the RA axis before every goto
    // and refine_goto_landing() re-gotos up to three more times, so
    // stop_count(1) has already moved several times before the check runs.
    FakeTaskClock clock;  // the mount runs on it; the driver stays on the wall clock
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(pump_until(clock, mount, [&] { return mount.axis_running(1); }, std::chrono::seconds(3)));

    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    std::atomic<bool> condemned{false};
    std::atomic<bool> gave_up{false};
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
            if (level != alpacacore::logging::LogLevel::Warn) {
                return;
            }
            if (message.find("Post-slew tracking restart") != std::string_view::npos) {
                condemned.store(true);
            }
            if (message.find("restart did not correct it") != std::string_view::npos) {
                gave_up.store(true);
            }
        });

    // The restart's ":J" latches at 2x the commanded rate.
    mount.restart_tracking_at_wrong_rate(1, 1);

    const double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 0.15 + 24.0, 24.0), 20.0);
    REQUIRE(pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(60)));

    // The check saw it and recovered on the first attempt: the WARN fired,
    // the "did not correct it" second-attempt WARN did not, and the axis is
    // left running.
    CHECK(condemned.load());
    CHECK_FALSE(gave_up.load());
    REQUIRE(mount.axis_running(1));

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - the rate check recovers on a mount that decelerates slowly", "[skywatcher][async]") {
    // The same recovery as the case above, on a mount whose ":K" leaves the
    // axis ramping for 800 ms, so the stop/restart spans a real deceleration
    // rather than an instant stop.
    //
    // What this does NOT pin: wait_axis_stationary_locked() itself. In this
    // fake, stop_axis_and_wait_locked() already waits for ":f" to report
    // stopped and the fake stops advancing counts at that same moment, so
    // there is no window for the stationary check to close and the case
    // passes with it deleted (verified). A ramped ":K" cannot open one
    // either: it keeps ":f" RUNNING for the whole ramp, which the ordinary
    // stop-wait already covers. The window the stationary check exists for
    // is the GOTO LANDING, and it is pinned by its own case below
    // ("a goto landing that reports stopped early"), through the
    // land_short_by() seam.
    FakeTaskClock clock;  // the mount runs on it; the driver stays on the wall clock
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(pump_until(clock, mount, [&] { return mount.axis_running(1); }, std::chrono::seconds(3)));

    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    std::atomic<bool> condemned{false};
    std::atomic<bool> gave_up{false};
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
            if (level != alpacacore::logging::LogLevel::Warn) {
                return;
            }
            if (message.find("Post-slew tracking restart") != std::string_view::npos) {
                condemned.store(true);
            }
            if (message.find("restart did not correct it") != std::string_view::npos) {
                gave_up.store(true);
            }
        });

    mount.restart_tracking_at_wrong_rate(1, 1);

    const double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 0.15 + 24.0, 24.0), 22.0);
    REQUIRE(pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(60)));

    // Recovered despite the ramp.
    CHECK(condemned.load());
    CHECK_FALSE(gave_up.load());
    REQUIRE(mount.axis_running(1));

    // Nothing pumps the fake clock from here on, so a ramped ":K" would never
    // finish its virtual ramp and the teardown stop-wait would time out.
    mount.set_stop_ramp_ms(0);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - the rate check reports a restart that did not take", "[skywatcher][async]") {
    // Round-1 review finding on #448: the second attempt of the rate check was
    // unreachable, so a restart that ALSO latched wrong was never re-verified
    // and the "restart did not correct it" WARN could never be emitted. The
    // axis then ran at 2x for the rest of the session with no further signal
    // -- the exact #432 symptom the check exists to surface, arrived at from
    // inside the check.
    //
    // Mechanism: entry_generation was captured once before the loop, and the
    // attempt-0 recovery bumps motion_generation_ twice (its own
    // ++motion_generation_ and again inside start_speed_motion_locked()), so
    // attempt 1's first sleep_unlocked() saw a mismatch, read it as "another
    // command owns the axis" and returned immediately.
    //
    // Two bad latches instead of one: the restore's ":J" and the check's own
    // restart both come up at 2x.
    FakeTaskClock clock;  // the mount runs on it; the driver stays on the wall clock
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(pump_until(clock, mount, [&] { return mount.axis_running(1); }, std::chrono::seconds(3)));

    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    std::atomic<int> condemned{0};
    std::atomic<bool> gave_up{false};
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
            if (level != alpacacore::logging::LogLevel::Warn) {
                return;
            }
            if (message.find("Post-slew tracking restart") != std::string_view::npos) {
                condemned.fetch_add(1);
            }
            if (message.find("restart did not correct it") != std::string_view::npos) {
                gave_up.store(true);
            }
        });

    mount.restart_tracking_at_wrong_rate(1, 2);

    const double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 0.15 + 24.0, 24.0), 24.0);
    REQUIRE(pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(60)));

    // Both attempts ran, and the second one said so. Without the re-seed the
    // loop exits after attempt 0 and gave_up can never become true.
    CHECK(condemned.load() >= 2);
    CHECK(gave_up.load());

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - the goto aim-ahead is measured, not the seeded constants", "[skywatcher][async]") {
    // Round-3 review finding on #448: replacing kGotoRampSeconds (2.5 s) and
    // kTrackingResumeSeconds (0.7 s) with measured EMAs
    // (goto_overhead_seconds_, resume_latency_seconds_) is a behaviour change
    // that nothing pinned -- delete both update blocks, re-seed from the
    // constants, and the suite stayed green. That is exactly the failure mode
    // this PR's own rule in .github/instructions/skywatcher.instructions.md warns about.
    //
    // The estimates are private, so the observable is what they steer: the
    // landing residual in RA, which is pure aim-ahead error (Dec has no time
    // term and comes out exactly 0 every slew). Run the same slew shape
    // repeatedly and watch the spread. Measured, the estimate walks as the EMA
    // takes in each landing and the residual walks with it: ~9.3 arcsec of
    // spread over five slews, stable to +/-0.1 across runs. Frozen at the
    // constants it is ~0.13 arcsec -- the residual barely moves, because
    // nothing is adapting. A 2 arcsec floor sits a factor of four below the
    // live value and fifteen above the frozen one.
    //
    // What this case does NOT claim is that the measured estimate lands the
    // mount BETTER. On this fake it does not: frozen residuals run about
    // -0.8 arcsec and measured ones about -3 to -13, because the fake's goto
    // and restart timing is not the real MC's (the EQM-35 measures ~0.26 s for
    // a 259-count goto, see kGotoRampSeconds); the gap is not shown to be a
    // missing floor, and the constants were wrong on an EQM-35. The evidence
    // that measuring helps is the hardware ConformU run in this PR
    // ("SlewToCoordinates 10.8 arc seconds away" -> clean), not this file.
    // Pinned here: that the aim-ahead is driven by something that moves.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    // Residual in arcsec of RA, signed, measured once the slew has fully
    // finished (Slewing covers the restore, so the read lands after it).
    const auto landing_residual_arcsec = [&](int i) {
        const double lst = driver->get_sidereal_time();
        const double target_ra = std::fmod(lst - 0.15 + 24.0, 24.0);
        const double target_dec = 20.0 + 2.0 * i;
        driver->slew_to_coordinates_async(target_ra, target_dec);
        REQUIRE(wait_until([&] { return !driver->get_slewing(); }, 60s));
        CHECK(std::abs(driver->get_declination() - target_dec) < 0.01);
        return (driver->get_right_ascension() - target_ra) * 15.0 * 3600.0;
    };

    double lowest = 1e9;
    double highest = -1e9;
    for (int i = 0; i < 5; ++i) {
        const double residual = landing_residual_arcsec(i);
        lowest = std::min(lowest, residual);
        highest = std::max(highest, residual);
    }

    INFO("landing residual spread over five slews: " << (highest - lowest) << " arcsec");
    CHECK((highest - lowest) > 2.0);

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a rate write during the post-slew restore is applied", "[skywatcher][async]") {
    // Round-2 review finding on #448: holding goto_in_progress_ across the
    // restore made Slewing stay true (which is the point) but ALSO made
    // axes_busy_locked() true, and the rate setters read that as "a goto owns
    // the axes, its restore will re-apply this when it releases them". By
    // then the restore had already run, and nothing re-applies after
    // goto_in_progress_ clears: the write returned 200, RightAscensionRate
    // read back the new value, and the axis kept the old rate for good.
    // Before this PR the flag was already false during the restore, so the
    // same write applied -- a regression introduced by the Slewing fix.
    // restoring_tracking_ now carries the Slewing half on its own.
    //
    // Landing the write INSIDE the window has to be deterministic, and simply
    // writing once Slewing is true is not: most of a slew is the refinement
    // loop, where the axes really are busy and the restore that follows does
    // re-apply the rate, so the write takes effect either way (measured).
    // The one anchor that is inside the window and nowhere else is the rate
    // check's own recovery: arm ONE wrong latch, so the restore's ":J" comes
    // up at 2x, attempt 0 condemns it ("Post-slew tracking restart"), and the
    // recovery stops and restarts the axis -- correctly this time, the knob
    // being spent. The write goes in the moment that restart's ":J" lands,
    // which is the top of attempt 1's ~450 ms sample, with mutex_ released
    // and the restore long since finished.
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    const auto ra_travel = [&] {
        const double p0 = mount.physical_degrees(1);
        elapse(clock, std::chrono::milliseconds(400));
        return std::abs(mount.physical_degrees(1) - p0);
    };
    const double plain_travel = ra_travel();
    REQUIRE(plain_travel > 0.0);

    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    std::atomic<bool> condemned{false};
    std::atomic<int> starts_at_warn{0};
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn &&
                message.find("Post-slew tracking restart") != std::string_view::npos && !condemned.load()) {
                // The fake's own mutex, not the driver's: safe to take here.
                starts_at_warn.store(mount.start_count(1));
                condemned.store(true);
            }
        });

    mount.restart_tracking_at_wrong_rate(1, 1);
    const double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 0.15 + 24.0, 24.0), 30.0);

    // Attempt 0 condemned the restore, then its recovery's restart went out.
    REQUIRE(run_clock_until(clock, [&] { return condemned.load(); }, std::chrono::milliseconds(60000)));
    REQUIRE(run_clock_until(
        clock, [&] { return mount.start_count(1) > starts_at_warn.load(); }, std::chrono::milliseconds(20000)));
    REQUIRE(driver->get_slewing());  // the Slewing half of the contract still holds

    driver->set_right_ascension_rate(driver->get_right_ascension_rate() + 0.5);
    REQUIRE(driver->get_right_ascension_rate() == 0.5);

    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, std::chrono::milliseconds(60000)));
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    // +0.5 s/s slows the drive. Stranded, the axis keeps the rate the restore
    // left it at and travels exactly as far as it did before the slew.
    const double offset_travel = ra_travel();
    INFO("plain travel " << plain_travel << " deg, after a +0.5 s/s write in the restore window " << offset_travel
                         << " deg");
    CHECK(offset_travel < plain_travel);

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a goto landing that reports stopped early is waited out", "[skywatcher][async]") {
    // Round-1 review finding on #448: wait_axis_stationary_locked() is the
    // headline change and nothing in the suite failed without it. This case
    // closes that, and it needs a seam the fake did not have -- ":f" clearing
    // its running bit while the last counts are still arriving
    // (land_short_by()), which is what the #432 session measured on the
    // EQM-35 Pro. A ramped ":K" cannot stand in: it keeps ":f" RUNNING for
    // the whole ramp, so the driver's ordinary stop-wait already covers it
    // and the stationary check has no window left to close. That is why the
    // slow-deceleration case above still says it does not pin this.
    //
    // The signal is the check's OWN WARN, and it is deterministic. Goto
    // counts were not the signal: when this case was written,
    // refine_goto_landing() burned all three iterations on this fake whether
    // or not a landing coasted (measured: 4 Dec gotos either way), so the
    // count was saturated before the coast could move it. Since #1019 a
    // plain landing takes one goto and a coasting one four, but the WARN
    // stays the sharper signal. Wall-clock timing cannot be the signal either -- the
    // tracking restore sits between the landing and Slewing clearing (as the
    // 3 s slew hold window also did before #715), and it swamps a
    // coast short enough to be waited out.
    //
    // So: coast for longer than kLandingSettleTimeout (2 s). The stationary
    // check gives up and says so, in a string nothing else in the driver
    // emits. Delete the call and the WARN cannot appear.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    std::atomic<bool> still_moving{false};
    alpacacore::logging::set_log_sink([&](alpacacore::logging::LogLevel level, std::string_view,
                                          std::string_view message) {
        if (level == alpacacore::logging::LogLevel::Warn && message.find("still moving ") != std::string_view::npos &&
            message.find(" s after the controller reported it stopped") != std::string_view::npos) {
            still_moving.store(true);
        }
    });

    // Control first: an ordinary landing must NOT trip the check.
    double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 0.15 + 24.0, 24.0), 26.0);
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }, 60s));
    CHECK_FALSE(still_moving.load());

    // Now land the Dec axis 0.05 deg short and creep it in over 3 s, past
    // the 2 s the check is willing to wait.
    mount.land_short_by(2, 20, 0.05, 3000);
    lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 0.15 + 24.0, 24.0), 28.0);
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }, 90s));
    CHECK(still_moving.load());

    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - the synchronous slew reports Slewing until tracking is restored", "[skywatcher][async]") {
    // Review finding on PR #448: the async task was reordered to clear
    // goto_in_progress_ AFTER restore_tracking_after_slew_locked(), but the
    // synchronous slew_to_coordinates() still cleared it before. Since the
    // restore now releases mutex_ for the rate check (450 ms, and seconds
    // more if the retry fires), a client polling Slewing saw the slew finish
    // and could fire MoveAxis/PulseGuide into the restart window.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    // Force the slow path: the restart latches at the wrong rate, so the
    // check must run its sample window and then stop and restart the axis.
    // All of that has to happen while Slewing is still true.
    mount.restart_tracking_at_wrong_rate(1, 1);

    // The slew runs on its own thread so this one can watch Slewing while the
    // synchronous call is still inside restore_tracking_after_slew_locked().
    //
    // open-astro#537: the original shape had a defect in each direction.
    //
    // FALSE FAILURE. The driver legitimately clears Slewing as the call
    // returns, and the slewer published its completion flag only afterwards.
    // The poller tested that flag and read Slewing as two separate operations,
    // so it could interleave between them, read "not slewing" with the flag
    // still unset, and score a correct driver as broken. Fixed by stamping
    // when the call actually returned and requiring that a false reading
    // COMPLETED before that instant to count: the value get_slewing() returns
    // describes some instant no later than the moment the call completed, so a
    // read completing before the return provably observed a pre-return state,
    // while one completing after it proves nothing either way.
    //
    // VACUOUS PASS. The gating wait accepted EITHER Slewing going true or the
    // slew finishing, so a slew that completed before the first poll satisfied
    // it by completion, the loop body never ran, and the case passed having
    // asserted nothing about the invariant it exists to protect -- the #512 /
    // #514 shape. Fixed by gating on Slewing alone and pairing the negative
    // check with a positive "this actually ran" assertion, which is the remedy
    // #334 already landed for the stress harness (StressCallGuard::total_calls,
    // documented in ci-gates.instructions.md as one of three lines that must always appear
    // together). "Never polled" is a failure here, not a pass.
    //
    // Keeping the slew past the first poll is the fake's job, by name: every
    // reply pays kSlewPastFirstPollLatency, so the slew's board traffic alone
    // outlasts the poller's first read and "never polled" cannot come from a
    // fast fake.
    mount.set_reply_latency(FakeSkyWatcherMount::kSlewPastFirstPollLatency);
    std::atomic<bool> slew_returned{false};
    std::atomic<std::chrono::steady_clock::rep> returned_at_tick{0};
    const double lst = driver->get_sidereal_time();
    std::thread slewer([&] {
        driver->slew_to_coordinates(std::fmod(lst - 0.15 + 24.0, 24.0), 18.0);
        returned_at_tick.store(std::chrono::steady_clock::now().time_since_epoch().count());
        slew_returned.store(true);
    });

    // Gate on Slewing alone: a slew that finished before we looked leaves this
    // case unable to say anything, which is a failure rather than a pass.
    // Share ONE counter between the gate and the polling loop below (PR review,
    // 2026-09-18): two independent "did we see Slewing true" signals left a
    // window where the gate's read counted but a fast-finishing slew skipped
    // the loop's own first read entirely, so saw_slewing_true could read 0
    // despite the gate having genuinely observed Slewing true moments earlier.
    std::atomic<int> saw_slewing_true{0};
    const bool observed_slewing = wait_until(
        [&] {
            const bool slewing = driver->get_slewing();
            if (slewing) {
                ++saw_slewing_true;
            }
            return slewing;
        },
        5s);

    bool saw_slewing_false = false;
    std::chrono::steady_clock::time_point false_read_completed{};
    while (!slew_returned.load()) {
        const bool slewing = driver->get_slewing();
        if (slewing) {
            ++saw_slewing_true;
            // real time: a poller thread racing a real slewer thread; the interval between reads is what the case
            // measures
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }
        // Timestamp AFTER the read: the observation it reports happened at or
        // before this instant, so comparing it against the return stamp is
        // conservative in the direction that matters (it can only ever fail to
        // report a violation, never invent one).
        false_read_completed = std::chrono::steady_clock::now();
        saw_slewing_false = true;
        break;
    }
    slewer.join();
    mount.set_reply_latency(std::chrono::milliseconds(0));
    const auto returned_at =
        std::chrono::steady_clock::time_point(std::chrono::steady_clock::duration(returned_at_tick.load()));

    // Positive: the invariant was actually exercised.
    REQUIRE(observed_slewing);
    CHECK(saw_slewing_true > 0);
    // Negative: Slewing may only go false once the synchronous call has
    // returned, by which point tracking is restored.
    const bool violated = saw_slewing_false && false_read_completed < returned_at;
    CHECK_FALSE(violated);
    REQUIRE_FALSE(driver->get_slewing());

    driver->set_tracking(false);
    driver->set_connected(false);
}

namespace {
// A thread joined however the case ends; `unblock` runs first when the case left early (a failed REQUIRE).
class JoinOnExit {
public:
    JoinOnExit(std::function<void()> body, std::function<void()> unblock)
        : unblock_(std::move(unblock)), thread_([this, body = std::move(body)] {
              body();
              done_ = true;
          }) {}
    JoinOnExit(const JoinOnExit&) = delete;
    JoinOnExit& operator=(const JoinOnExit&) = delete;
    ~JoinOnExit() {
        if (!done_.load() && unblock_) unblock_();
        thread_.join();
    }

private:
    std::function<void()> unblock_;
    std::atomic<bool> done_{false};
    std::thread thread_;
};

// Slewing raises a stored operation failure: true, with its text, once it does.
bool slewing_raised(alpacacore::TelescopeDriver& driver, std::string* message = nullptr) {
    return alpacacore::test::error_code_of([&] { (void)driver.get_slewing(); }, message) != 0;
}
}  // namespace

// #2889: the Park, FindHome and async slew bodies end a non-std throw the way they end a std one: as the operation's
// failure, which Slewing raises.
TEST_CASE("SkyWatcher async - a Park, FindHome or async slew body that throws a non-std value fails the operation",
          "[skywatcher][async][homefailure]") {
    FakeTaskClock clock;
    const int op = GENERATE(0, 1, 2);
    const char* const names[] = {"Park", "FindHome", "SlewToCoordinatesAsync"};
    INFO(names[op]);
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);  // no index sensors: FindHome is a goto
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 20.0);  // away from home, so each operation sends a goto target
    std::atomic<bool> thrown{false};
    {
        // The goto target's trace line, on the body's thread: no std::exception reaches the body.
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                           [&](alpacacore::logging::LogLevel, std::string_view message) {
                                               if (message.rfind("MC :S", 0) == 0 && !thrown.exchange(true)) {
                                                   throw 7;
                                               }
                                           });
        if (op == 0) {
            driver->park();
        } else if (op == 1) {
            driver->find_home();
        } else {
            driver->set_tracking(true);  // a goto needs Tracking
            driver->slew_to_coordinates_async(std::fmod(driver->get_sidereal_time() - 1.0 + 24.0, 24.0), 40.0);
        }
        REQUIRE(run_clock_until(clock, [&] { return slewing_raised(*driver); }, std::chrono::milliseconds(10000)));
    }
    std::string message;
    CHECK(slewing_raised(*driver, &message));
    const char* const expected[] = {"Park failed with unknown exception", "FindHome failed with unknown exception",
                                    "SlewToCoordinatesAsync failed with an unknown error"};
    CHECK(message.find(expected[op]) != std::string::npos);
    CHECK_FALSE(driver->get_at_park());
    CHECK_FALSE(driver->get_at_home());
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a Park or FindHome body a disconnect cancels stops both axes after a non-std throw",
          "[skywatcher][async][homefailure]") {
    FakeTaskClock clock;
    const bool park = GENERATE(true, false);
    INFO((park ? "Park" : "FindHome"));
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(1, 30.0);
    mount.jump_axis_degrees(2, 20.0);
    if (park) {
        driver->park();
    } else {
        driver->find_home();
    }
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_running(1) && mount.axis_running(2); }, 10s));
    std::atomic<int> thrown{0};
    // The cancelled body's sleep returns into a non-std throw.
    sw::set_stopped_body_wake_hook_for_testing(*driver, [&] {
        if (thrown.fetch_add(1) == 0) throw 7;
    });
    mount.reject_instant_stop(1, 1);  // the cancelled body must still send Dec its instant stop
    const int instant_stops = mount.frames_seen('L');
    driver->set_connected(false);
    sw::set_stopped_body_wake_hook_for_testing(*driver, {});
    CHECK(thrown.load() == 1);
    CHECK(mount.frames_seen('L') == instant_stops + 2);  // the cancelled body stopped both axes
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
}

namespace {
// #2889: a log the cases below read from any thread, plus the frame trace lines of one body thread (the thread that
// traced the post-slew restore's ":I1", the first frame of the tracking restart).
struct SlewLog {
    std::mutex m;
    std::vector<std::string> lines;
    std::atomic<bool> restarted{false};  // the restore's ":I1" went out
    std::atomic<int> body_j_reads{0};    // ":j1" frames the restoring thread sent after it
    std::thread::id body;
    std::function<void(std::string_view)> on_line;  // runs on the logging thread, before the line is kept

    void record(alpacacore::logging::LogLevel level, std::string_view message) {
        if (level == alpacacore::logging::LogLevel::Trace) {
            if (message.rfind("MC :I1", 0) == 0 && !restarted.load()) {
                {
                    std::lock_guard<std::mutex> lock(m);
                    body = std::this_thread::get_id();
                }
                restarted = true;
            } else if (message.rfind("MC :j1", 0) == 0 && restarted.load()) {
                std::lock_guard<std::mutex> lock(m);
                if (std::this_thread::get_id() == body) body_j_reads.fetch_add(1);
            }
        }
        if (on_line) on_line(message);
        if (level == alpacacore::logging::LogLevel::Trace) return;
        std::lock_guard<std::mutex> lock(m);
        lines.emplace_back(message);
    }
    std::string dump() {
        std::lock_guard<std::mutex> lock(m);
        std::string all;
        for (const auto& line : lines) all += line + "\n";
        return all;
    }
    bool has(std::string_view text) {
        std::lock_guard<std::mutex> lock(m);
        return std::any_of(lines.begin(), lines.end(),
                           [&](const std::string& line) { return line.find(text) != std::string::npos; });
    }
};

// A tracking Wave whose 1 degree Dec slew lands with no refining goto: the post-slew check follows the landing hold.
struct PostSlewRig {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount{FakeMountProfile::wave_100i(), clock};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    PostSlewRig() {
        REQUIRE(mount.ok());
        driver = connected_driver(mount, clock);
        mount.jump_axis_degrees(2, 45.0);
        driver->set_tracking(true);
        REQUIRE(mount.axis_running(1));
    }
    void slew() { driver->slew_to_coordinates_async(driver->get_right_ascension(), driver->get_declination() - 1.0); }
    ~PostSlewRig() {
        mount.set_stop_ramp_ms(0);
        driver->set_connected(false);
    }
};
}  // namespace

// #2889: the post-slew rate check ends without a measurement, and says so, when the client takes the RA axis or
// cancels the slew while it samples.
TEST_CASE("SkyWatcher async - a post-slew rate check that loses the axis while it samples says it was skipped",
          "[skywatcher][async][postslew]") {
    PostSlewRig rig;
    SlewLog log;
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Trace,
        [&](alpacacore::logging::LogLevel level, std::string_view message) { log.record(level, message); });
    rig.slew();
    SECTION("Tracking off during the settle") {
        REQUIRE(run_clock_until(rig.clock, [&] { return log.restarted.load(); }, std::chrono::milliseconds(20000)));
        rig.driver->set_tracking(false);
        REQUIRE(
            run_clock_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, std::chrono::milliseconds(5000)));
        CHECK(log.has("Post-slew tracking rate check skipped: a newer motion command took the RA axis"));
    }
    SECTION("AbortSlew during the settle or in the sample window") {
        const bool window = GENERATE(false, true);
        INFO((window ? "in the sample window" : "during the settle"));
        REQUIRE(run_clock_until(rig.clock, [&] { return log.restarted.load(); }, std::chrono::milliseconds(20000)));
        REQUIRE(rig.clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // the check's settle sleep
        int reads = log.body_j_reads.load();
        if (window) {
            REQUIRE(run_clock_until(
                rig.clock, [&] { return log.body_j_reads.load() == reads + 1; }, std::chrono::milliseconds(5000)));
            REQUIRE(rig.clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // the window sleep
            reads += 1;
        }
        rig.driver->abort_slew();
        REQUIRE(
            run_clock_until(rig.clock, [&] { return log.has("rate check skipped"); }, std::chrono::milliseconds(5000)));
        CHECK(log.has("Post-slew tracking rate check skipped: slew cancelled"));
        CHECK(log.body_j_reads.load() == reads);  // no further sample was read
    }
}

// #2889: a board refusal inside the tracking restore or the post-slew check is logged, and the slew still ends.
TEST_CASE("SkyWatcher async - a refusal in the post-slew restore or rate check is reported",
          "[skywatcher][async][postslew]") {
    PostSlewRig rig;
    SlewLog log;
    std::string expected;
    SECTION("the restore's start is refused") {
        log.on_line = [&](std::string_view message) {
            if (message.rfind("MC :I1", 0) == 0) rig.mount.reject_start_motion(1, 1);
        };
        expected = "Failed to restore tracking after slew: ";
    }
    SECTION("a sample cannot be read") {
        sw::set_status_poll_paused_for_testing(*rig.driver, true);  // the check's reads are the only ':j' traffic
        log.on_line = [&](std::string_view message) {
            // After the restart's own position read-back of both axes: the check's first sample.
            if (message.rfind("MC :J1", 0) == 0 && log.restarted.load()) rig.mount.answer_next('j', "!0", 1, 2);
        };
        expected = "Post-slew tracking rate check skipped: could not read position: ";
    }
    SECTION("the restart's stop is refused") {
        rig.mount.restart_tracking_at_wrong_rate(1, 1);
        log.on_line = [&](std::string_view message) {
            if (message.rfind("Post-slew tracking restart", 0) == 0) rig.mount.reject_ramped_stops(1, 1);
        };
        expected =
            "Post-slew tracking rate check skipped: tracking is running, but the check threw before it "
            "completed a measurement: ";
    }
    SECTION("the restart is refused") {
        rig.mount.restart_tracking_at_wrong_rate(1, 1);
        log.on_line = [&](std::string_view message) {
            if (message.rfind("Post-slew tracking restart", 0) == 0) rig.mount.reject_start_motion(1, 1);
        };
        expected =
            "Post-slew tracking rate check skipped: the restart failed; RA axis left stopped and Tracking now "
            "reports false: ";
    }
    INFO(expected);
    // Installed after on_line is set: the log is read from other threads from here on.
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Trace,
        [&](alpacacore::logging::LogLevel level, std::string_view message) { log.record(level, message); });
    rig.slew();
    const bool seen = run_clock_until(rig.clock, [&] { return log.has(expected); }, std::chrono::milliseconds(20000));
    INFO(log.dump());
    REQUIRE(seen);
    REQUIRE(run_clock_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, std::chrono::milliseconds(5000)));
}

// #2889: the check's own restart is a motion command: an AbortSlew during its stop-wait, or Tracking off while the
// stopped axis settles, owns the axis from then on, and the check says it ended there.
TEST_CASE("SkyWatcher async - a post-slew restart a newer command takes over is not finished",
          "[skywatcher][async][postslew]") {
    PostSlewRig rig;
    SlewLog log;
    std::atomic<bool> condemned{false};
    const bool abort = GENERATE(true, false);
    INFO((abort ? "AbortSlew during the stop-wait" : "Tracking off while the axis settles"));
    log.on_line = [&](std::string_view message) {
        if (message.rfind("Post-slew tracking restart", 0) == 0) {
            if (abort) rig.mount.set_stop_ramp_ms(5000);  // the ":K" leaves RA running: the stop-wait polls
            condemned = true;
        }
    };
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Trace,
        [&](alpacacore::logging::LogLevel level, std::string_view message) { log.record(level, message); });
    rig.mount.restart_tracking_at_wrong_rate(1, 1);
    rig.slew();
    REQUIRE(run_clock_until(rig.clock, [&] { return condemned.load(); }, std::chrono::milliseconds(20000)));
    const int starts = rig.mount.start_count(1);
    if (abort) {
        REQUIRE(rig.clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // in the stop-wait
        rig.driver->abort_slew();
        REQUIRE(
            run_clock_until(rig.clock, [&] { return log.has("rate check skipped"); }, std::chrono::milliseconds(5000)));
        CHECK(
            log.has("Post-slew tracking rate check skipped: a newer motion command took the RA axis during the "
                    "restart, which now owns it"));
    } else {
        REQUIRE(run_clock_until(
            rig.clock, [&] { return !rig.mount.axis_running(1); },
            std::chrono::milliseconds(5000)));  // stopped: the settle wait polls it
        rig.driver->set_tracking(false);
        REQUIRE(
            run_clock_until(rig.clock, [&] { return log.has("rate check skipped"); }, std::chrono::milliseconds(5000)));
        CHECK(
            log.has("Post-slew tracking rate check skipped: tracking was turned off while the axis settled, so the "
                    "drive was not restarted"));
    }
    CHECK(rig.mount.start_count(1) == starts);  // the check restarted nothing
}

// #4034: the same settle wait ends while a Tracking=false still waits for its own stop: Tracking reads true until
// then, and a restart would end that wait with "superseded" and leave RA running.
TEST_CASE("SkyWatcher async - a post-slew restart yields to a Tracking=false in its stop-wait (#4034)",
          "[skywatcher][async][postslew]") {
    PostSlewRig rig;
    SlewLog log;
    std::atomic<bool> condemned{false};
    log.on_line = [&](std::string_view message) {
        if (message.rfind("Post-slew tracking restart", 0) == 0) condemned = true;
    };
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Trace,
        [&](alpacacore::logging::LogLevel level, std::string_view message) { log.record(level, message); });
    rig.mount.restart_tracking_at_wrong_rate(1, 1);
    rig.slew();
    REQUIRE(run_clock_until(rig.clock, [&] { return condemned.load(); }, std::chrono::milliseconds(20000)));
    REQUIRE(run_clock_until(rig.clock, [&] { return !rig.mount.axis_running(1); }, std::chrono::milliseconds(5000)));
    const int starts = rig.mount.start_count(1);
    rig.mount.hold_running(1, true);  // RA reads running again: both waits go on, the settle for 2 s, the stop for 5 s
    int code = -2;
    auto off = async_on_clock(
        rig.clock, [&] { code = alpacacore::test::worker_code_of([&] { rig.driver->set_tracking(false); }); });
    const bool skipped =
        run_clock_until(rig.clock, [&] { return log.has("rate check skipped"); }, std::chrono::milliseconds(4000));
    CHECK(off.wait_for(0s) != std::future_status::ready);  // the check decided inside the setter's wait
    rig.mount.hold_running(1, false);
    REQUIRE(run_clock_until(
        rig.clock, [&] { return off.wait_for(0s) == std::future_status::ready; }, std::chrono::milliseconds(6000)));
    CHECK(run_clock_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, std::chrono::milliseconds(20000)));
    CHECK(skipped);
    CHECK(code == 0);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK(rig.mount.start_count(1) == starts);
}

// #2889: a synchronous slew that fails before it lands stops both axes; a refused stop is logged, since the mount
// may still be moving.
TEST_CASE("SkyWatcher async - a synchronous slew whose failure stop is refused says the mount may still move",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    SlewLog log;
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Error,
        [&](alpacacore::logging::LogLevel level, std::string_view message) { log.record(level, message); });
    driver->set_tracking(true);       // a goto needs Tracking
    mount.reject_start_motion(1, 1);  // the goto's RA start
    mount.reject_instant_stop(1, 1);  // and the failure's RA stop
    const double ra = std::fmod(driver->get_sidereal_time() - 1.0 + 24.0, 24.0);
    CHECK(alpacacore::test::error_code_of([&] { driver->slew_to_coordinates(ra, 40.0); }) != 0);
    CHECK(log.has("Stop after slew failure failed: axis 1: "));
    CHECK(log.has("; the mount may still be moving"));
    driver->set_connected(false);
}

// #2889: a non-std throw out of a synchronous slew's tracking restore still ends the restoring window, so Slewing
// does not stay true behind the failed call.
TEST_CASE("SkyWatcher async - a synchronous slew whose tracking restore throws a non-std value stops reading Slewing",
          "[skywatcher][async]") {
    PostSlewRig rig;
    std::atomic<bool> thrown{false};
    std::atomic<int> caught{0};
    std::atomic<bool> returned{false};
    {
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                           [&](alpacacore::logging::LogLevel, std::string_view message) {
                                               if (message.rfind("MC :I1", 0) == 0 && !thrown.exchange(true)) {
                                                   throw 7;
                                               }
                                           });
        const double ra = rig.driver->get_right_ascension();
        const double dec = rig.driver->get_declination() - 1.0;
        std::thread slewer([&] {
            try {
                rig.driver->slew_to_coordinates(ra, dec);
            } catch (int value) {
                caught = value;
            } catch (...) {
                caught = -1;
            }
            returned = true;
        });
        const bool done = run_clock_until(rig.clock, [&] { return returned.load(); }, std::chrono::milliseconds(20000));
        if (!done) rig.driver->abort_slew();
        slewer.join();
        REQUIRE(done);
    }
    CHECK(caught.load() == 7);
    CHECK_FALSE(rig.driver->get_slewing());
}

// #2889: AutoHome's phase 2. The RA indexer reads "below" when the axis sits above its sensor, so the 5 degree
// step-off goes down across the sensor and latches it: AutoHome steps on past it, re-arms and still finds home.
TEST_CASE("SkyWatcher async - an AutoHome step-off that latches the index steps past it and still homes",
          "[skywatcher][async][autohome]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_home_index_degrees(1, -2.0);  // RA sits 2 degrees above its sensor
    mount.set_home_index_degrees(2, 2.0);
    auto driver = connected_driver(mount, clock);
    SlewLog log;
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info,
        [&](alpacacore::logging::LogLevel level, std::string_view message) { log.record(level, message); });
    mount.answer_next('q', "=000000");  // the first RA indexer read after arming: "below"
    driver->find_home();
    REQUIRE(run_clock_until(clock, [&] { return driver->get_at_home(); }, std::chrono::milliseconds(400000)));
    CHECK(log.has("AutoHome phase 2: stepping past a latched index"));
    CHECK(std::abs(mount.physical_degrees(1) + 2.0) < 0.2);  // RA ends on its sensor
    CHECK(std::abs(mount.physical_degrees(2) - 2.0) < 0.2);
    driver->set_connected(false);
}

// #2889: AutoHome's coarse hunt and its index detect each end at the home-search bound (#2823) when the indexer
// never reports the side they wait for, and the FindHome failure names the phase.
TEST_CASE("SkyWatcher async - an AutoHome hunt whose index never changes gives up at the home-search bound",
          "[skywatcher][async][autohome][deadline]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_home_index_degrees(1, 2.0);
    mount.set_home_index_degrees(2, 2.0);
    auto driver = connected_driver(mount, clock);
    const bool coarse = GENERATE(true, false);
    INFO((coarse ? "coarse hunt: always above" : "index detect: always below, never latched"));
    mount.answer_next('q', coarse ? "=FFFFFF" : "=000000", 1000000);
    driver->find_home();
    std::string message;
    REQUIRE(
        run_clock_until(clock, [&] { return slewing_raised(*driver, &message); }, std::chrono::milliseconds(400000)));
    INFO(message);
    CHECK(message.find(coarse ? "FindHome failed: AutoHome: coarse hunt timed out"
                              : "FindHome failed: AutoHome: index detect timed out") != std::string::npos);
    CHECK_FALSE(driver->get_at_home());
    mount.answer_next('q', "=000000", 0);
    driver->abort_slew();
    driver->set_connected(false);
}

// #2889: AutoHome stops an axis before each phase and between them; an AbortSlew during that stop-wait takes the
// axes, and AutoHome ends there, sending nothing more (no indexer re-arm).
TEST_CASE("SkyWatcher async - an AbortSlew during an AutoHome stop-wait ends AutoHome",
          "[skywatcher][async][autohome]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    const int phase = GENERATE(1, 3, 4);
    INFO("phase " << phase);
    // Phase 3 hunts an axis that sits above its sensor; phases 1 and 4 start below it.
    mount.set_home_index_degrees(1, phase == 3 ? -2.0 : 2.0);
    mount.set_home_index_degrees(2, phase == 3 ? -2.0 : 2.0);
    auto driver = connected_driver(mount, clock);
    SlewLog log;
    std::atomic<int> stops_at_phase{-1};
    const std::string phase_line = phase == 3 ? "AutoHome phase 3" : "AutoHome phase 4";
    log.on_line = [&](std::string_view message) {
        if (phase != 1 && message.rfind(phase_line, 0) == 0) {
            stops_at_phase = mount.frames_seen('K');
            mount.set_stop_ramp_ms(2000);  // from here a stop leaves its axis running: the stop-wait polls
        }
    };
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info,
        [&](alpacacore::logging::LogLevel level, std::string_view message) { log.record(level, message); });
    int stop_waits_at = 0;
    if (phase == 1) {
        driver->set_tracking(true);  // RA runs: phase 1's stop has to wait for it
        REQUIRE(mount.axis_running(1));
        mount.set_stop_ramp_ms(2000);
        stops_at_phase = mount.frames_seen('K');
        stop_waits_at = stops_at_phase.load() + 1;  // the RA stop
    }
    driver->find_home();
    if (phase != 1) {
        REQUIRE(run_clock_until(clock, [&] { return stops_at_phase.load() >= 0; }, std::chrono::milliseconds(60000)));
        stop_waits_at = stops_at_phase.load() + 3;  // the two stops before the speed starts, then an axis' stop
    }
    REQUIRE(run_clock_until(
        clock, [&] { return mount.frames_seen('K') >= stop_waits_at; }, std::chrono::milliseconds(60000)));
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // in the stop-wait
    const int rearms = mount.frames_seen('W');
    const int reads = mount.frames_seen('q');
    driver->abort_slew();
    mount.set_stop_ramp_ms(0);
    REQUIRE(advance_through(clock, std::chrono::milliseconds(500)));
    CHECK(mount.frames_seen('W') == rearms);  // no indexer re-arm after the abort
    CHECK(mount.frames_seen('q') == reads);   // and no indexer read
    CHECK_FALSE(driver->get_slewing());
    CHECK_FALSE(driver->get_at_home());
    driver->set_connected(false);
}

// #2889: a slew-complete wait that cannot read the board status keeps its last answer for a moment, but not past
// the stale limit: a Park whose first status read fails after a long idle fails with the read's error.
TEST_CASE("SkyWatcher async - a Park whose landing wait cannot read the status fails with the read error",
          "[skywatcher][async][homefailure]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 20.0);
    // Every RA status read after the goto's RA start fails: kept as the last answer for 10 s, then raised.
    mount.fail_status_replies(1, 1000000, /*after_next_start=*/true);
    driver->park();
    std::string message;
    REQUIRE(
        run_clock_until(clock, [&] { return slewing_raised(*driver, &message); }, std::chrono::milliseconds(30000)));
    CHECK(message.find("Park failed: ") == 0);
    CHECK_FALSE(driver->get_at_park());
    mount.fail_status_replies(1, 0, true);
    driver->abort_slew();
    driver->set_connected(false);
}

// #2889: the landing settle check reads the position; a read the board refuses ends that check with a warning, and
// the Park still lands.
TEST_CASE("SkyWatcher async - a landing settle check that cannot read the position warns and the Park lands",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    sw::set_status_poll_paused_for_testing(*driver, true);        // the landing's reads are the only ':j' traffic
    REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));  // parked: it reads nothing more
    mount.jump_axis_degrees(2, 20.0);
    SlewLog log;
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Warn,
        [&](alpacacore::logging::LogLevel level, std::string_view message) { log.record(level, message); });
    driver->park();
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_in_goto(2); }, std::chrono::milliseconds(5000)));
    mount.answer_next('j', "!0");  // the first position read after the goto: the RA settle check's
    REQUIRE(run_clock_until(clock, [&] { return driver->get_at_park(); }, std::chrono::milliseconds(60000)));
    CHECK(log.has("Axis 1 landing settle check could not read the board: "));
    sw::set_status_poll_paused_for_testing(*driver, false);
    driver->set_connected(false);
}

// #2889: a synchronous slew an AbortSlew takes over during its landing settle check returns at once, without its
// slew settle time, and says it was superseded.
TEST_CASE("SkyWatcher async - a synchronous slew aborted in its landing settle check returns without settling",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_slew_settle_time(30);
    driver->set_tracking(true);                                   // a goto needs Tracking
    sw::set_status_poll_paused_for_testing(*driver, true);        // the slew's reads are the only ':j' traffic
    REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));  // parked: it reads nothing more
    std::atomic<int> code{-1};
    const double ra = std::fmod(driver->get_sidereal_time() - 1.0 + 24.0, 24.0);
    JoinOnExit slewer([&] { code = alpacacore::test::error_code_of([&] { driver->slew_to_coordinates(ra, 40.0); }); },
                      [&] {
                          driver->abort_slew();
                          for (int i = 0; i < 40; ++i) clock.advance(std::chrono::seconds(1));
                      });
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_in_goto(1); }, std::chrono::milliseconds(5000)));
    REQUIRE(run_clock_until(
        clock, [&] { return !mount.axis_in_goto(1) && !mount.axis_in_goto(2); }, std::chrono::milliseconds(60000)));
    const int reads = mount.frames_seen('j');
    REQUIRE(run_clock_until(clock, [&] { return mount.frames_seen('j') > reads; }, std::chrono::milliseconds(5000)));
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // the settle check's sleep
    driver->abort_slew();
    // A few settle polls: well short of the 30 s slew settle time.
    REQUIRE(run_clock_until(clock, [&] { return code.load() != -1; }, std::chrono::milliseconds(3000)));
    CHECK(code.load() == static_cast<int>(alpacacore::AlpacaError::InvalidOperation));
    sw::set_status_poll_paused_for_testing(*driver, false);
    driver->set_connected(false);
}

// #2889: a synchronous slew whose landing falls short re-gotos; an AbortSlew during that re-goto's wait ends the
// slew as superseded, with no further re-goto.
TEST_CASE("SkyWatcher async - a synchronous slew aborted during a refining re-goto sends no further goto",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);             // a goto needs Tracking
    mount.land_short_by(2, 1, 0.5, 60000);  // the first Dec landing stops half a degree short
    std::atomic<int> code{-1};
    const double ra = std::fmod(driver->get_sidereal_time() - 1.0 + 24.0, 24.0);
    const int targets = mount.frames_seen('S');
    JoinOnExit slewer([&] { code = alpacacore::test::error_code_of([&] { driver->slew_to_coordinates(ra, 40.0); }); },
                      [&] {
                          driver->abort_slew();
                          for (int i = 0; i < 40; ++i) clock.advance(std::chrono::seconds(1));
                      });
    // The first goto writes both targets; the re-goto writes at least one more.
    REQUIRE(
        run_clock_until(clock, [&] { return mount.frames_seen('S') > targets + 2; }, std::chrono::milliseconds(60000)));
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // the re-goto's wait
    driver->abort_slew();
    const int after_abort = mount.frames_seen('S');
    REQUIRE(run_clock_until(clock, [&] { return code.load() != -1; }, std::chrono::milliseconds(5000)));
    CHECK(code.load() == static_cast<int>(alpacacore::AlpacaError::InvalidOperation));
    CHECK(mount.frames_seen('S') == after_abort);  // no goto after the abort
    driver->set_connected(false);
}

// #2889: an AbortSlew in the landing hold of a slew ends the hold: a synchronous slew returns superseded at the next
// hold step, an async one at once; neither restarts tracking.
TEST_CASE("SkyWatcher async - an AbortSlew in the landing hold ends the slew there", "[skywatcher][async]") {
    const bool sync = GENERATE(true, false);
    INFO((sync ? "SlewToCoordinates" : "SlewToCoordinatesAsync"));
    PostSlewRig rig;
    std::atomic<int> code{-1};
    const double ra = rig.driver->get_right_ascension();
    const double dec = rig.driver->get_declination() - 1.0;
    std::optional<JoinOnExit> slewer;
    if (sync) {
        slewer.emplace(
            [&] { code = alpacacore::test::error_code_of([&] { rig.driver->slew_to_coordinates(ra, dec); }); },
            [&] {
                rig.driver->abort_slew();
                for (int i = 0; i < 40; ++i) rig.clock.advance(std::chrono::seconds(1));
            });
    } else {
        rig.driver->slew_to_coordinates_async(ra, dec);
    }
    REQUIRE(run_clock_until(rig.clock, [&] { return rig.mount.axis_in_goto(2); }, std::chrono::milliseconds(5000)));
    REQUIRE(run_clock_until(
        rig.clock, [&] { return !rig.mount.axis_in_goto(1) && !rig.mount.axis_in_goto(2); },
        std::chrono::milliseconds(20000)));
    const int ra_starts = rig.mount.start_count(1);
    REQUIRE(advance_through(rig.clock, std::chrono::milliseconds(500), std::chrono::milliseconds(10)));
    REQUIRE(rig.mount.start_count(1) == ra_starts);  // in the hold: tracking not restarted yet
    rig.driver->abort_slew();
    if (sync) {
        // One hold step (100 ms), not the rest of the hold.
        REQUIRE(advance_through(rig.clock, std::chrono::milliseconds(100), std::chrono::milliseconds(100)));
        REQUIRE(wait_until([&] { return code.load() != -1; }, 5s));
        CHECK(code.load() == static_cast<int>(alpacacore::AlpacaError::InvalidOperation));
    }
    rig.clock.advance(std::chrono::seconds(6));  // past the hold: nothing restarts tracking
    rig.clock.wait_for_woken_settled(kRendezvous);
    CHECK(rig.mount.start_count(1) == ra_starts);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.driver->get_slewing());
}

// #2889: a Park or count-frame FindHome that AbortSlew cancels in its slew settle time, and that a newer slew
// supersedes before it wakes, leaves the axes and the end to that slew: no AtPark, no AtHome, the slew lands.
TEST_CASE("SkyWatcher async - a Park or FindHome superseded during its slew settle time leaves the axes to the slew",
          "[skywatcher][async][slot]") {
    const bool park = GENERATE(true, false);
    INFO((park ? "Park" : "FindHome"));
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    sw::set_status_poll_paused_for_testing(*driver, true);        // the body's reads are the only traffic
    REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));  // parked: it reads nothing more
    driver->set_slew_settle_time(30);
    mount.jump_axis_degrees(1, 10.0);
    mount.jump_axis_degrees(2, 20.0);
    if (park) {
        driver->park();
    } else {
        driver->find_home();
    }
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_in_goto(2); }, std::chrono::milliseconds(5000)));
    // Step a second at a time until a step passes with no frame: the body is in its 30 s settle sleep.
    bool settling = false;
    for (int i = 0; i < 120 && !settling; ++i) {
        const int frames = mount.frames_seen();
        REQUIRE(step_clock(clock, std::chrono::milliseconds(1000)));
        settling = !mount.axis_running(1) && !mount.axis_running(2) && mount.frames_seen() == frames;
    }
    REQUIRE(settling);
    // The cancelled body wakes into this hook and waits there until the newer slew has superseded it.
    std::mutex m;
    std::condition_variable cv;
    bool superseded = false;
    std::atomic<bool> woke{false};
    sw::set_stopped_body_wake_hook_for_testing(*driver, [&] {
        woke = true;
        std::unique_lock<std::mutex> lock(m);
        cv.wait_for(lock, std::chrono::seconds(10), [&] { return superseded; });
    });
    driver->abort_slew();
    REQUIRE(wait_until([&] { return woke.load(); }, 5s));
    sw::set_status_poll_paused_for_testing(*driver, false);
    driver->set_tracking(true);  // a goto needs Tracking
    const double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 1.0 + 24.0, 24.0), 40.0);
    {
        std::lock_guard<std::mutex> lock(m);
        superseded = true;
    }
    cv.notify_all();
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, std::chrono::milliseconds(120000)));
    sw::set_stopped_body_wake_hook_for_testing(*driver, {});
    CHECK_FALSE(slewing_raised(*driver));
    CHECK_FALSE(driver->get_at_park());
    CHECK_FALSE(driver->get_at_home());
    CHECK(std::abs(driver->get_declination() - 40.0) < 0.1);  // the newer slew landed
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

// #2889: a Park or FindHome failure a disconnect cancels while its stop is on the wire, and a Park deadline a
// disconnect cancels while its wait reads the board or its verified stop runs, are left to the disconnect: no
// failure is stored or logged.
TEST_CASE("SkyWatcher async - a Park failure or deadline a disconnect cancels is not reported",
          "[skywatcher][async][homefailure]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    sw::set_status_poll_paused_for_testing(*driver, true);        // the body's exchanges are the only traffic
    REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));  // parked: it reads nothing more
    mount.jump_axis_degrees(2, 20.0);
    // The body's thread parks in the trace of `held` until the disconnect has cancelled every slot.
    std::mutex m;
    std::condition_variable cv;
    bool cancelled = false;
    std::atomic<bool> holding{false};
    std::atomic<bool> armed{false};
    const int where = GENERATE(0, 1, 2);
    const char* const names[] = {"the failure's stop", "the deadline's status read", "the verified stop"};
    INFO(names[where]);
    const std::string held = where == 0 ? "MC :L1" : "MC :f1";
    SlewLog log;
    log.on_line = [&](std::string_view message) {
        if (!armed.load() || message.rfind(held, 0) != 0 || holding.exchange(true)) return;
        std::unique_lock<std::mutex> lock(m);
        cv.wait_for(lock, std::chrono::seconds(10), [&] { return cancelled; });
    };
    sw::set_slots_cancelled_hook_for_testing(*driver, [&] {
        {
            std::lock_guard<std::mutex> lock(m);
            cancelled = true;
        }
        cv.notify_all();
    });
    const auto timed_out = [&] {
        driver->park();
        REQUIRE(run_clock_until(clock, [&] { return mount.axis_in_goto(2); }, std::chrono::milliseconds(5000)));
        mount.hold_running(1, true);  // the park never lands
        mount.hold_running(2, true);
        REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));
    };
    if (where == 0) {
        mount.reject_start_motion(1, 1);  // the goto fails at its RA start; the failure stops both axes
        armed = true;
    }
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Trace,
        [&](alpacacore::logging::LogLevel level, std::string_view message) { log.record(level, message); });
    std::thread disconnector;
    if (where == 0) {
        driver->park();
        REQUIRE(wait_until([&] { return holding.load(); }, 5s));
        disconnector = std::thread([&] { driver->set_connected(false); });
    } else if (where == 1) {
        timed_out();
        // The body's own polls keep the link fresh up to a second before the deadline; one jump then puts the
        // next status read past it.
        sw::set_status_poll_paused_for_testing(*driver, false);  // its polls keep the link fresh meanwhile
        const bool near = advance_through(
            clock,
            std::chrono::duration_cast<std::chrono::milliseconds>(alpacacore::util::park_time_budget()) -
                std::chrono::seconds(1),
            std::chrono::milliseconds(250));
        sw::set_status_poll_paused_for_testing(*driver, true);
        REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));  // parked: it reads nothing more
        INFO(log.dump());
        REQUIRE(near);
        REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));
        armed = true;
        clock.advance(std::chrono::seconds(2));
        const bool held_read = wait_until([&] { return holding.load(); }, 5s);
        INFO(log.dump());
        REQUIRE(held_read);
        disconnector = std::thread([&] { driver->set_connected(false); });
    } else {
        timed_out();
        const int stops = mount.frames_seen('L');
        sw::set_status_poll_paused_for_testing(*driver, false);  // its polls keep the link fresh meanwhile
        const bool near = advance_through(
            clock,
            std::chrono::duration_cast<std::chrono::milliseconds>(alpacacore::util::park_time_budget()) -
                std::chrono::seconds(1),
            std::chrono::milliseconds(250));
        sw::set_status_poll_paused_for_testing(*driver, true);
        REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));  // parked: it reads nothing more
        INFO(log.dump());
        REQUIRE(near);
        REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));
        clock.advance(std::chrono::seconds(2));
        REQUIRE(run_clock_until(
            clock, [&] { return mount.frames_seen('L') >= stops + 2; }, std::chrono::milliseconds(5000)));
        const bool waiting = clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous);  // the verified stop's poll wait
        INFO(log.dump());
        REQUIRE(waiting);
        disconnector = std::thread([&] { driver->set_connected(false); });
    }
    disconnector.join();
    sw::set_slots_cancelled_hook_for_testing(*driver, {});
    CHECK_FALSE(log.has("Park failed"));
    mount.hold_running(1, false);
    mount.hold_running(2, false);
}

TEST_CASE("SkyWatcher async - a near-cancelled RA rate is not condemned by the post-slew check",
          "[skywatcher][async]") {
    // Review finding on PR #448: observed_cps is a whole-count delta over a
    // fixed window judged against a fixed 25% tolerance, so when the
    // effective RA rate nearly cancels sidereal -- RightAscensionRate = 0.9,
    // the documented satellite/geostationary use -- the window expects ~1.5
    // counts and ":j1" can only answer 1 or 2. BOTH are outside the
    // tolerance, so the check condemned an axis that was tracking correctly:
    // a stop, a restart, a second failed sample and a "restart did not
    // correct it" WARN after every slew for the rest of the session.
    FakeTaskClock clock;  // the mount runs on it; the driver stays on the wall clock
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(pump_until(clock, mount, [&] { return mount.axis_running(1); }, std::chrono::seconds(3)));
    driver->set_right_ascension_rate(0.9);
    REQUIRE(pump_until(clock, mount, [&] { return mount.axis_running(1); }, std::chrono::seconds(3)));

    // Counting stops cannot isolate this: refine_goto_landing's re-gotos each
    // stop the axis too. The rate check's own verdict is what matters, so
    // capture its WARN -- it is emitted only when the check decides the axis
    // is running at the wrong rate.
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    std::atomic<bool> condemned{false};
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn &&
                message.find("Post-slew tracking restart") != std::string_view::npos) {
                condemned.store(true);
            }
        });

    const double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 0.15 + 24.0, 24.0), 21.0);
    REQUIRE(pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(60)));

    // The axis is healthy, so the check must leave it alone entirely.
    CHECK_FALSE(condemned.load());
    REQUIRE(mount.axis_running(1));

    driver->set_right_ascension_rate(0.0);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - the EQ-AL55i Pro is not asked for the ':i' step-period readback (#686)",
          "[skywatcher][async][al55i]") {
    // open-astro#686: the EQ-AL55i Pro (0x09) answers ":i" with FFFFFF whatever
    // ":I" stored, so comparing it logged a false "step period readback"
    // WARN on every checked write. The driver turns the readback off for that
    // board at connect; every other board keeps it. The writes below are the
    // ones that ask for it: a tracking start and a North pulse (speed-mode
    // starts) and a RightAscensionRate change (the live in-place ":I").
    struct Case {
        const char* name;
        alpacacore::test::FakeMountProfile profile;
        bool expect_readback;
    };
    const Case cases[] = {
        {"EQ-AL55i Pro (0x09)", alpacacore::test::FakeMountProfile::eq_al55i(), false},
        {"Wave 100i (0x44)", alpacacore::test::FakeMountProfile::wave_100i(), true},
        {"EQM-35 Pro (0x32)", alpacacore::test::FakeMountProfile::eqm35_pro(), true},
    };
    for (const auto& c : cases) {
        INFO(c.name);
        // Declared before the guard so it outlives the sink that writes to it.
        std::atomic<int> readback_warnings{0};
        struct SinkGuard {
            alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
            ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
        } sink_guard;
        alpacacore::logging::set_log_sink(
            [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Warn &&
                    message.find("step period readback") != std::string_view::npos) {
                    readback_warnings.fetch_add(1);
                }
            });

        FakeSkyWatcherMount mount(c.profile);
        REQUIRE(mount.ok());
        auto driver = connected_driver(mount);
        driver->set_tracking(true);
        REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
        driver->set_right_ascension_rate(0.5);
        driver->pulse_guide(0, 500);  // North
        REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 10s));

        const int inquiries = mount.step_period_inquiry_count(1) + mount.step_period_inquiry_count(2);
        if (c.expect_readback) {
            CHECK(inquiries > 0);
        } else {
            CHECK(inquiries == 0);
        }
        // Only the 0x09 fake answers FFFFFF, so no profile may log a mismatch:
        // the other boards read back what was written.
        CHECK(readback_warnings.load() == 0);

        driver->set_right_ascension_rate(0.0);
        driver->set_tracking(false);
        driver->set_connected(false);
    }
}

TEST_CASE("SkyWatcher async - a MoveAxis stop-wait cannot dispatch into a reconnected session",
          "[skywatcher][telescope][async][connection]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    mount.set_stop_ramp_ms(1500);
    driver->move_axis(1, 2.0);
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, 3s));

    const int stops_before = mount.frames_seen('K');
    std::atomic<int> old_call_result{-1};
    std::jthread old_call([&] {
        try {
            driver->move_axis(1, -2.0);
            old_call_result.store(0);
        } catch (const alpacacore::AlpacaException& ex) {
            old_call_result.store(ex.error_code());
        } catch (...) {
            old_call_result.store(-2);
        }
    });
    REQUIRE(wait_until([&] { return mount.frames_seen('K') > stops_before; }, 3s));

    driver->set_connected(false);
    driver->set_connected(true);
    const int starts_after_reconnect = mount.start_count(2);
    old_call.join();

    CHECK(old_call_result.load() != 0);
    CHECK(mount.start_count(2) == starts_after_reconnect);
    driver->set_connected(false);
}

// open-astro#770: Tracking=false during an East/West pulse stops RA, but the
// pulse task's end-of-pulse restore used to put the drive step period back and
// send ":J" regardless, so RA ran at sidereal while Tracking read false.
// Same contract as the MoveAxis(0) restore (#535/#630): a restore never
// restarts an axis the client has switched off. In these three cases the fake stops RA immediately, so the
// caller sets Tracking=false at the chosen virtual time without advancing the pulse or its verification window.
TEST_CASE("SkyWatcher async - Tracking=false during an East pulse stays stopped after the pulse (#770)",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);

    driver->pulse_guide(2, 2000);  // East, 2 s
    REQUIRE(advance_through(clock, std::chrono::milliseconds(500)));
    driver->set_tracking(false);
    REQUIRE_FALSE(driver->get_tracking());

    REQUIRE(run_clock_until(
        clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(3000)));  // pulse over
    CHECK_FALSE(driver->get_tracking());
    CHECK_FALSE(mount.axis_running(1));
    driver->set_connected(false);
}

// open-astro#770, the window after the restore: a pulse of 1.5 s or more checks
// that the restored rate took, with IsPulseGuiding still true. Tracking=false
// landing there stops RA, the check reads the stopped axis as "did not take"
// and its resend of ":I"+":J" used to restart RA while Tracking read false.
TEST_CASE("SkyWatcher async - Tracking=false during the post-pulse rate check stays stopped (#770)",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    const uint32_t drive_period = mount.step_period(1);

    driver->pulse_guide(2, 2000);  // East, 2 s
    // The pulse task's board I/O is real; its waits are on the clock, which has not moved.
    REQUIRE(wait_until([&] { return mount.step_period(1) != drive_period; }, 3s));
    // The pulse-end restore lands at 2 s; the check settles 150 ms before its
    // first position sample, so the 50 ms steps land inside that window.
    REQUIRE(
        run_clock_until(clock, [&] { return mount.step_period(1) == drive_period; }, std::chrono::milliseconds(3000)));
    REQUIRE(driver->get_is_pulse_guiding());
    driver->set_tracking(false);

    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(5000)));
    elapse(clock, std::chrono::milliseconds(300));
    CHECK_FALSE(driver->get_tracking());
    CHECK_FALSE(mount.axis_running(1));
    driver->set_connected(false);
}

// open-astro#770, the window after dispatch: a West pulse of 1.5 s or more
// checks that the faster pulse rate took. Tracking=false landing there stops
// RA, the stopped axis reads nearer the old drive rate than the pulse rate, and
// the check's resend of ":I"+":J" used to run RA at the pulse rate until the
// pulse ended, while Tracking read false and IsPulseGuiding read true.
TEST_CASE("SkyWatcher async - Tracking=false during the West pulse dispatch check stays stopped (#770)",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    const uint32_t drive_period = mount.step_period(1);

    driver->pulse_guide(3, 3000);  // West, 3 s
    // Tracking=false has to land inside the check's 150 ms settle: no clock step has run yet.
    REQUIRE(wait_until([&] { return mount.step_period(1) != drive_period; }, 3s));  // the in-place dispatch landed
    driver->set_tracking(false);
    REQUIRE_FALSE(driver->get_tracking());

    elapse(clock, std::chrono::milliseconds(1200));  // check over, pulse still on
    REQUIRE(driver->get_is_pulse_guiding());
    CHECK_FALSE(mount.axis_running(1));
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(5000)));
    CHECK_FALSE(driver->get_tracking());
    CHECK_FALSE(mount.axis_running(1));
    driver->set_connected(false);
}

// open-astro#821: mirror of #770. Tracking=true landing during a pulse that was
// dispatched with Tracking off started the RA drive, and the pulse's
// unconditional stop at its end then left RA stopped while Tracking read true.
TEST_CASE("SkyWatcher async - Tracking=true during a non-restoring RA pulse keeps RA running (#821)",
          "[skywatcher][async][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    // The drive the pulse end must leave RA on: step period and sense.
    driver->set_tracking(true);
    const uint32_t drive_period = mount.step_period(1);
    const double drive_start = mount.physical_degrees(1);
    clock.advance(std::chrono::seconds(10));
    const double drive_moved = mount.physical_degrees(1) - drive_start;
    REQUIRE(drive_moved != 0.0);
    driver->set_tracking(false);
    REQUIRE_FALSE(mount.axis_running(1));

    driver->pulse_guide(2, 2000);                                     // East, 2 s, Tracking off: software-timed
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // its hold is parked on the clock
    REQUIRE(advance_through(clock, std::chrono::milliseconds(500)));
    driver->set_tracking(true);
    REQUIRE(driver->get_tracking());

    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(3000)));
    CHECK(driver->get_tracking());
    CHECK(mount.axis_running(1));
    CHECK(mount.step_period(1) == drive_period);
    const double start = mount.physical_degrees(1);
    clock.advance(std::chrono::seconds(10));
    CHECK((mount.physical_degrees(1) - start > 0.0) == (drive_moved > 0.0));
    driver->set_tracking(false);
    driver->set_connected(false);
}

// ── Clock-driven deadlines (open-astro#743) ────────────────────────────────
//
// Each case parks the driver in one wait whose deadline the mount can be held
// open for, then moves virtual time across that deadline. A wait whose
// deadline still ran on the host clock would never end (the fake clock never
// reaches it) or would end after 0 s of virtual time.

namespace {

// A wait that polls ':f' every 250 ms of clock time must still be polling
// `limit` - 5 s into the wait and must have given up by `limit` + 10 s. The
// status poll (decision 0010) also asks ':f' once per step of this clock, so
// the wait's own polls are what a step adds on top of that: the rate of ':f'
// frames per step must be higher while it waits than once it gave up, when
// only the status poll is left asking. Virtual time is measured from the
// caller's start of wait.
void check_wait_gives_up_at(FakeTaskClock& clock, FakeSkyWatcherMount& mount, std::chrono::seconds limit) {
    constexpr auto kPollStep = std::chrono::milliseconds(250);
    constexpr int kWaitingSteps = 20;  // 5 s
    constexpr int kGaveUpSteps = 40;   // 10 s
    REQUIRE(advance_through(clock, limit - std::chrono::seconds(10), kPollStep));
    const int polls_before = mount.frames_seen('f');
    REQUIRE(advance_through(clock, std::chrono::seconds(5), kPollStep));
    const double waiting_rate = static_cast<double>(mount.frames_seen('f') - polls_before) / kWaitingSteps;
    elapse(clock, std::chrono::seconds(15), kPollStep);
    const int polls_after = mount.frames_seen('f');
    elapse(clock, std::chrono::seconds(10), kPollStep);
    const double gave_up_rate = static_cast<double>(mount.frames_seen('f') - polls_after) / kGaveUpSteps;
    INFO("':f' frames per step: waiting " << waiting_rate << ", after giving up " << gave_up_rate);
    CHECK(waiting_rate > gave_up_rate + 0.5);  // the wait polled up to its deadline
    CHECK(gave_up_rate > 0.0);                 // and the status poll is still the one asking after it
}

// Moves virtual time until the first ':J' of a dispatched goto has reached `axis`.
bool run_until_started(FakeTaskClock& clock, FakeSkyWatcherMount& mount, int axis) {
    return run_clock_until(clock, [&] { return mount.start_count(axis) >= 1; }, std::chrono::milliseconds(5000));
}

}  // namespace

TEST_CASE("SkyWatcher async - the slew-complete wait times out at 180 s of clock time (#743)",
          "[skywatcher][async][deadline]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(1, 5.0);
    mount.jump_axis_degrees(2, -4.0);

    driver->find_home();  // no indexer: a goto to the count origin, then wait_for_slew_complete()
    REQUIRE(run_until_started(clock, mount, 1));
    mount.hold_running(1, true);  // the board never reports the landing
    mount.hold_running(2, true);
    check_wait_gives_up_at(clock, mount, std::chrono::seconds(180));
    CHECK_FALSE(driver->get_at_home());
    mount.hold_running(1, false);
    mount.hold_running(2, false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - the slew-complete wait waits out its 2 s start grace on the clock (#743)",
          "[skywatcher][async][deadline]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);  // already at the count origin
    mount.hide_running(1, true);                   // the board never shows the goto running
    mount.hide_running(2, true);

    const auto started = clock.now();
    driver->find_home();
    REQUIRE(advance_through(clock, std::chrono::milliseconds(1500)));
    CHECK_FALSE(driver->get_at_home());  // grace not over: the wait still expects a slew to begin
    REQUIRE(run_clock_until(clock, [&] { return driver->get_at_home(); }, std::chrono::milliseconds(5000)));
    CHECK(clock.now() - started >= std::chrono::seconds(2));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - AutoHome gives up waiting for the axes to stop at 300 s of clock time (#743)",
          "[skywatcher][async][deadline]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_home_index_degrees(1, 2.0);
    mount.set_home_index_degrees(2, 2.0);
    auto driver = connected_driver(mount, clock);

    driver->find_home();
    REQUIRE(run_until_started(clock, mount, 1));  // phase 1's step-off goto
    mount.hold_running(1, true);                  // RA never reports at rest
    check_wait_gives_up_at(clock, mount, std::chrono::seconds(300));
    CHECK_FALSE(driver->get_at_home());
    mount.hold_running(1, false);
    driver->set_connected(false);
}

namespace {
// A wrapper that reports the link as lost long ago, so a reconnect takes the
// stop branch. The stamp is on the driver's task clock (decision 0009).
class LongOutageWrapper : public sw::SkyWatcherProtocolWrapper {
public:
    explicit LongOutageWrapper(const FakeTaskClock& clock) : clock_(clock) {}
    std::optional<std::chrono::steady_clock::time_point> consume_link_lost_at() override {
        return clock_.now() - std::chrono::hours(1);
    }

private:
    const FakeTaskClock& clock_;
};
}  // namespace

TEST_CASE("SkyWatcher async - the connect stop-confirm gives up at 2 s of clock time (#743)",
          "[skywatcher][async][deadline]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto first = connected_driver(mount, clock);
    first->set_tracking(true);  // RA runs: a surviving axis for the second connect to find
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    mount.set_stop_ramp_ms(60000);  // the stop is accepted but the axis never reports at rest

    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    std::atomic<bool> gave_up{false};
    alpacacore::logging::set_log_sink([&](alpacacore::logging::LogLevel level, std::string_view, std::string_view m) {
        if (level == alpacacore::logging::LogLevel::Error && m.find("shared stop-confirm budget") != m.npos) {
            gave_up = true;
        }
    });

    auto second = sw::create_skywatcher_telescope(0, endpoint(mount), 51.477833, -0.0015, 42.0,
                                                  std::make_unique<LongOutageWrapper>(clock), {}, clock);
    const auto started = clock.now();
    REQUIRE(call_on_clock(clock, [&] { second->set_connected(true); }, std::chrono::milliseconds(20000)));
    const auto elapsed = clock.now() - started;
    CHECK(gave_up.load());
    CHECK(elapsed >= std::chrono::seconds(2));
    CHECK(elapsed < std::chrono::seconds(5));
    second->set_connected(false);
    first->set_connected(false);
}

TEST_CASE("FakeSkyWatcherMount - a steady reply latency is paid by every transaction and counted",
          "[skywatcher][async][fake]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    sw::SkyWatcherProtocolWrapper proto;
    REQUIRE(proto.connect(endpoint(mount)));

    const auto timed_reads = [&](int n) {
        const auto start = std::chrono::steady_clock::now();
        for (int i = 0; i < n; ++i) (void)proto.inquire_position(sw::kAxisRa);
        return std::chrono::steady_clock::now() - start;
    };
    const int before = mount.transactions_served();
    mount.set_reply_latency(std::chrono::milliseconds(40));
    const auto slow = timed_reads(5);
    CHECK(mount.transactions_served() - before == 5);
    CHECK(slow >= std::chrono::milliseconds(5 * 40));

    mount.set_reply_latency(std::chrono::milliseconds(0));
    const auto fast = timed_reads(5);
    CHECK(mount.transactions_served() - before == 10);
    CHECK(fast < std::chrono::milliseconds(5 * 40));
    proto.disconnect();
}

TEST_CASE("SkyWatcher UDP - silence is a timeout that latches a fault, a late datagram is a frame seen",
          "[skywatcher][async][linkhealth]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    sw::SkyWatcherProtocolWrapper proto;
    REQUIRE(proto.connect(endpoint(mount)));
    REQUIRE_FALSE(proto.link_faulted());

    // exchange_timed_out_ outcome: no datagram at all, three exchanges latch.
    mount.set_silent(true);
    const int served = mount.transactions_served();
    for (int i = 0; i < 3; ++i) {
        require_alpaca_error([&] { (void)proto.inquire_position(sw::kAxisRa); },
                             alpacacore::AlpacaError::DriverException);
    }
    CHECK(proto.link_faulted());
    CHECK(mount.transactions_served() > served);

    // Recovery: the first answered exchange clears the latch.
    mount.set_silent(false);
    CHECK(proto.inquire_position(sw::kAxisRa) == 0x800000);
    CHECK_FALSE(proto.link_faulted());

    // exchange_saw_frame_ outcome: the exchange still fails, but a late reply
    // to it arrives on the wire, so the board is talking and the failure is
    // not counted. One timeout banks 1/3; a held reply that lands after
    // the exchange gave up is seen by the next exchange; that exchange fails
    // silent yet resets the count, so two more silences stay below 3.
    // Held past the whole exchange (3 attempts of 250 ms plus the resync
    // settle), so the exchange gives up before the datagram is sent.
    const int served_before_hold = mount.transactions_served();
    mount.hold_next_reply(std::chrono::milliseconds(4000));
    require_alpaca_error([&] { (void)proto.inquire_position(sw::kAxisRa); },
                         alpacacore::AlpacaError::DriverException);                             // timed out: 1
    REQUIRE(wait_until([&] { return mount.transactions_served() > served_before_hold; }, 8s));  // late reply sent
    mount.set_silent(true);
    require_alpaca_error([&] { (void)proto.inquire_position(sw::kAxisRa); },
                         alpacacore::AlpacaError::DriverException);  // sees stale frame: reset
    require_alpaca_error([&] { (void)proto.inquire_position(sw::kAxisRa); },
                         alpacacore::AlpacaError::DriverException);  // 1
    require_alpaca_error([&] { (void)proto.inquire_position(sw::kAxisRa); },
                         alpacacore::AlpacaError::DriverException);  // 2
    CHECK_FALSE(proto.link_faulted());
    proto.disconnect();
}

namespace {

// Starts a goto, then issues `second` while the slot's thread factory refuses
// (EAGAIN). The claim has by then superseded the running body, which skips its
// own stop, so the refusal path has to stop the axes itself.
void refused_slot_start_stops_axes(const std::function<void(alpacacore::TelescopeDriver&)>& second) {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);

    const double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 3.0 + 24.0, 24.0), 20.0);
    REQUIRE(run_clock_until(
        clock, [&] { return mount.axis_running(1) || mount.axis_running(2); }, std::chrono::milliseconds(5000)));

    sw::set_slew_spawn_for_testing(*driver, [](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    require_alpaca_error([&] { second(*driver); }, alpacacore::AlpacaError::DriverException);

    // Let the superseded body unwind on the virtual clock.
    for (int i = 0; i < 20; ++i) {
        clock.advance(std::chrono::milliseconds(500));
        clock.wait_for_woken_settled(kRendezvous);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    CHECK_FALSE(driver->get_slewing());
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_at_park());
    CHECK_FALSE(driver->get_at_home());
    // Stopped like AbortSlew: Tracking must not claim a drive that is not running.
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

}  // namespace

namespace {
// The fifth slew waits for room in AsyncOperation while its slot mutex is free. Hold just the
// initiating thread at that wait until a disconnect has drained the old slot, exactly as an
// OS scheduler can do. All motor and driver timers still share the normal fake clock.
class SlewReapClock final : public alpacacore::util::TaskClock {
public:
    clock::time_point now() const override { return base_.now(); }
    void sleep_for(std::chrono::nanoseconds duration) override { base_.sleep_for(duration); }

    bool wait_for(std::unique_lock<std::mutex>& lock, std::condition_variable& cv, std::chrono::nanoseconds timeout,
                  const std::function<bool()>& pred) override {
        if (std::this_thread::get_id() == initiator_ && at_reap_wait && !pred() &&
            timeout == alpacacore::util::AsyncOperation::kStaleReapTimeout) {
            auto run = std::move(at_reap_wait);
            lock.unlock();
            run();
            lock.lock();
        }
        return base_.wait_for(lock, cv, timeout, pred);
    }
    std::function<void()> at_reap_wait;

private:
    const std::thread::id initiator_ = std::this_thread::get_id();
    FakeTaskClock base_;
};

// Keep four bodies from entering the slot until a fifth command is in the bounded reap wait.
// Releasing them there lets a complete disconnect retire them before the new thread can start.
void fill_slew_slot(alpacacore::TelescopeDriver& driver, FakeSlotGate& gate, double target_ra) {
    gate.close();
    sw::set_slew_spawn_for_testing(driver, gate.spawn());
    for (std::size_t i = 0; i <= alpacacore::util::AsyncOperation::kMaxStaleBodies; ++i) {
        driver.slew_to_coordinates_async(target_ra, 30.0);
    }
}
}  // namespace

TEST_CASE("SkyWatcher slot - a refused Park after a disconnect leaves the next connection alone",
          "[skywatcher][async][slot]") {
    SlewReapClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 51.477833, -0.0015, 42.0, {}, {}, clock);
    driver->set_connected(true);
    driver->set_tracking(true);
    FakeSlotGate gate;
    const double ra = std::fmod(driver->get_sidereal_time() + 21.0, 24.0);
    fill_slew_slot(*driver, gate, ra);

    sw::set_slew_spawn_for_testing(*driver, [](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    bool reconnect = false;
    SECTION("the session stays disconnected") {}
    SECTION("the new session has already started tracking") { reconnect = true; }
    bool drained = false;
    clock.at_reap_wait = [&] {
        gate.release();
        driver->set_connected(false);
        if (reconnect) {
            driver->set_connected(true);
            driver->set_tracking(true);
        }
        drained = true;
    };
    require_alpaca_error([&] { driver->park(); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(drained);
    CHECK(driver->get_connected() == reconnect);
    if (reconnect) {
        CHECK(driver->get_tracking());
        CHECK(mount.axis_running(1));
        driver->set_connected(false);
    }
}

TEST_CASE("SkyWatcher slot - a motion accepted after reconnect cannot drive the new session",
          "[skywatcher][async][slot]") {
    SlewReapClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    std::atomic<bool> returned{false};
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 51.477833, -0.0015, 42.0, {}, {}, clock);
    driver->set_connected(true);
    driver->set_tracking(true);
    FakeSlotGate gate;
    const double ra = std::fmod(driver->get_sidereal_time() + 22.0, 24.0);
    fill_slew_slot(*driver, gate, ra);

    sw::set_slew_spawn_for_testing(*driver, [&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)]() mutable {
            body();
            returned = true;
        });
    });
    clock.at_reap_wait = [&] {
        gate.release();
        driver->set_connected(false);
        driver->set_connected(true);
        driver->set_tracking(true);
        mount.clear_motion_log();
    };
    SECTION("Park") { driver->park(); }
    SECTION("FindHome") { driver->find_home(); }
    SECTION("SlewToCoordinatesAsync") { driver->slew_to_coordinates_async(ra, 40.0); }
    REQUIRE(wait_until([&] { return returned.load() || !mount.motion_log().empty(); }));
    CHECK(mount.motion_log().empty());
    CHECK(driver->get_tracking());
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher slot - a refused goto start leaves the axes stopped when it replaced a goto",
          "[skywatcher][async][slot]") {
    refused_slot_start_stops_axes([](alpacacore::TelescopeDriver& d) {
        d.slew_to_coordinates_async(std::fmod(d.get_sidereal_time() - 1.0 + 24.0, 24.0), 35.0);
    });
}

TEST_CASE("SkyWatcher slot - a refused park start leaves the axes stopped when it replaced a goto",
          "[skywatcher][async][slot]") {
    refused_slot_start_stops_axes([](alpacacore::TelescopeDriver& d) { d.park(); });
}

TEST_CASE("SkyWatcher slot - a refused FindHome start leaves the axes stopped when it replaced a goto",
          "[skywatcher][async][slot]") {
    refused_slot_start_stops_axes([](alpacacore::TelescopeDriver& d) { d.find_home(); });
}

TEST_CASE("SkyWatcher slot - a refused goto start on an idle tracking mount keeps it tracking",
          "[skywatcher][async][slot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(mount.axis_running(1));

    sw::set_slew_spawn_for_testing(*driver, [](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    require_alpaca_error(
        [&] { driver->slew_to_coordinates_async(std::fmod(driver->get_sidereal_time() - 1.0 + 24.0, 24.0), 35.0); },
        alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_tracking());
    CHECK(mount.axis_running(1));
    driver->set_connected(false);
}

// open-astro#3071: Park waits for room behind four gated bodies with no lock held. A disconnect joins them, and the
// woken Park is not scheduled again until the client has reconnected and turned Tracking on. Its refused start then
// belongs to a session that is gone: it must leave the new session's drive and Tracking alone.
TEST_CASE("SkyWatcher slot - a delayed Park refusal leaves the next connection tracking (#3071)",
          "[skywatcher][async][slot]") {
    FakeSlotGate gate;
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);

    gate.close();
    sw::set_slew_spawn_for_testing(*driver, gate.spawn());
    for (int i = 0; i < 4; ++i) {
        driver->slew_to_coordinates_async(std::fmod(driver->get_sidereal_time() - 1.0 - i + 24.0, 24.0), 30.0 + i);
    }
    sw::set_slew_spawn_for_testing(*driver, [](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    std::string park_error;
    std::thread parking([&] {
        try {
            driver->park();
        } catch (const std::exception& e) {
            park_error = e.what();
        }
    });
    const bool waiting = clock.wait_for_waiter_thread(parking.get_id(), kRendezvous);

    // Holds Park, off the slot lock, from the wake that finds room (the disconnect emptied the slot) until resumed.
    std::mutex m;
    std::condition_variable cv;
    bool held = false;
    bool resume = false;
    const auto park_id = parking.get_id();
    clock.set_after_wake([&](std::unique_lock<std::mutex>& lock, const std::function<bool()>& pred) {
        if (std::this_thread::get_id() != park_id || !pred()) {
            return;
        }
        lock.unlock();
        {
            std::unique_lock<std::mutex> g(m);
            held = true;
            cv.notify_all();
            cv.wait(g, [&] { return resume; });
        }
        lock.lock();
    });
    std::thread disconnecting([&] { driver->set_connected(false); });
    bool park_held = false;
    {
        std::unique_lock<std::mutex> g(m);
        park_held = cv.wait_for(g, kRendezvous, [&] { return held; });
    }
    gate.release();  // the disconnect's join needs the gated bodies to run
    disconnecting.join();

    std::string session_error;
    bool tracking_before = false;
    try {
        driver->set_connected(true);
        driver->set_tracking(true);
        tracking_before = mount.axis_running(1);
    } catch (const std::exception& e) {
        session_error = e.what();
    }
    {
        std::lock_guard<std::mutex> g(m);
        resume = true;
    }
    cv.notify_all();
    parking.join();
    clock.set_after_wake(nullptr);

    REQUIRE(waiting);
    REQUIRE(park_held);
    CAPTURE(session_error, park_error);
    REQUIRE(session_error.empty());
    REQUIRE(tracking_before);
    CHECK_FALSE(park_error.empty());
    CHECK(driver->get_tracking());
    CHECK(mount.axis_running(1));
    driver->set_connected(false);
}

namespace {

// open-astro#3071 review: a GoTo runs with three gated bodies stale behind it, so `second` claims the slot (the GoTo
// is Superseded and will not stop itself) and then waits for room with no lock held. `during_wait` runs to its end in
// that wait; room then appears, and the thread factory refuses the start, or with `refused` false starts the body.
// Returns what `second` threw.
std::string start_after_wait(FakeTaskClock& clock, FakeSkyWatcherMount& mount, alpacacore::TelescopeDriver& driver,
                             const std::function<void(alpacacore::TelescopeDriver&)>& second,
                             const std::function<void(alpacacore::TelescopeDriver&)>& during_wait,
                             bool refused = true) {
    FakeSlotGate gate;
    driver.set_tracking(true);
    gate.close();
    sw::set_slew_spawn_for_testing(driver, gate.spawn());
    for (int i = 0; i < 3; ++i) {
        driver.slew_to_coordinates_async(std::fmod(driver.get_sidereal_time() - 1.0 - i + 24.0, 24.0), 30.0 + i);
    }
    sw::set_slew_spawn_for_testing(driver, [](std::function<void()> f) { return std::thread(std::move(f)); });
    driver.slew_to_coordinates_async(std::fmod(driver.get_sidereal_time() - 3.0 + 24.0, 24.0), 20.0);
    REQUIRE(run_clock_until(
        clock, [&] { return mount.axis_running(1) || mount.axis_running(2); }, std::chrono::milliseconds(5000)));

    sw::set_slew_spawn_for_testing(driver, [refused](std::function<void()> f) -> std::thread {
        if (!refused) return std::thread(std::move(f));
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    std::string error;
    std::thread starting([&] {
        try {
            second(driver);
        } catch (const std::exception& e) {
            error = e.what();
        }
    });
    const bool waiting = clock.wait_for_waiter_thread(starting.get_id(), kRendezvous);
    // Room can appear before the call in the wait returns: the start is held there until it has.
    alpacacore::test::Latch room;
    const auto starting_id = starting.get_id();
    clock.set_after_wake([&room, starting_id](std::unique_lock<std::mutex>& lock, const std::function<bool()>& pred) {
        if (std::this_thread::get_id() != starting_id || !pred()) return;
        lock.unlock();
        room.block();
        lock.lock();
    });
    std::string wait_error;
    std::thread waiting_call([&] {
        try {
            during_wait(driver);
        } catch (const std::exception& e) {
            wait_error = e.what();
        }
    });
    gate.release();
    waiting_call.join();
    room.release();
    starting.join();
    clock.set_after_wake(nullptr);
    REQUIRE(waiting);
    CAPTURE(wait_error);
    REQUIRE(wait_error.empty());
    return error;
}

}  // namespace

// AbortSlew in the wait stops the displaced GoTo itself; the refusal after it leaves nothing slewing.
TEST_CASE("SkyWatcher slot - an AbortSlew in a Park's wait for room leaves the refused Park stopped",
          "[skywatcher][async][slot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    const std::string error = start_after_wait(
        clock, mount, *driver, [](alpacacore::TelescopeDriver& d) { d.park(); },
        [](alpacacore::TelescopeDriver& d) { d.abort_slew(); });
    CHECK_FALSE(error.empty());
    CHECK_FALSE(driver->get_slewing());
    CHECK_NOTHROW(driver->set_site_longitude(driver->get_site_longitude()));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

// #3921: the stop finds no body to cancel, because the slot has not started it yet. The body must see it all the same.
TEST_CASE("SkyWatcher slot - a slew, Park or FindHome stopped in its wait for room never drives the mount (#3921)",
          "[skywatcher][async][slot][goto-safety]") {
    const std::string command = GENERATE("Park", "FindHome", "FindHome without sensors", "slew");
    const std::string stop = GENERATE("AbortSlew", "refused AbortSlew", "Unpark");
    if (stop == "Unpark" && command != "Park") return;
    CAPTURE(command, stop);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(
        command == "FindHome without sensors" ? FakeMountProfile::eqm35_pro() : FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    int starts = 0;
    const std::string error = start_after_wait(
        clock, mount, *driver,
        [&](alpacacore::TelescopeDriver& d) {
            if (command == "Park") {
                d.park();
            } else if (command == "slew") {
                d.slew_to_coordinates_async(std::fmod(d.get_sidereal_time() - 1.0 + 24.0, 24.0), 45.0);
            } else {
                d.find_home();
            }
        },
        [&](alpacacore::TelescopeDriver& d) {
            if (stop == "Unpark") {
                d.unpark();
            } else if (stop == "AbortSlew") {
                d.abort_slew();
            } else {
                mount.reject_instant_stop(2, 1);
                if (alpacacore::test::error_code_of([&] { d.abort_slew(); }) == 0) {
                    throw std::runtime_error("the board took both stops");
                }
            }
            starts = mount.frames_seen('J');
        },
        /*refused=*/false);
    CHECK(error.empty());
    elapse(clock, std::chrono::seconds(5));
    CHECK(mount.frames_seen('J') == starts);
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_slewing());
    CHECK_FALSE(driver->get_at_park());
    CHECK_FALSE(driver->get_at_home());
    driver->set_connected(false);
}

// #3921: a Tracking=true after that AbortSlew takes RA from the claim of the slew. The body must still see the stop.
TEST_CASE("SkyWatcher slot - Tracking after an AbortSlew in the wait for room does not let the slew go on (#3921)",
          "[skywatcher][async][slot][goto-safety]") {
    const std::string command = GENERATE("FindHome", "slew");
    const bool refused = GENERATE(false, true);
    CAPTURE(command, refused);
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    int starts = 0;
    const std::string error = start_after_wait(
        clock, mount, *driver,
        [&](alpacacore::TelescopeDriver& d) {
            if (command == "FindHome") {
                d.find_home();
            } else {
                d.slew_to_coordinates_async(std::fmod(d.get_sidereal_time() - 1.0 + 24.0, 24.0), 45.0);
            }
        },
        [&](alpacacore::TelescopeDriver& d) {
            if (refused) mount.reject_instant_stop(2, 1);
            if ((alpacacore::test::error_code_of([&] { d.abort_slew(); }) != 0) != refused) {
                throw std::runtime_error("the AbortSlew ended otherwise");
            }
            d.set_tracking(true);
            starts = mount.frames_seen('J');
        },
        /*refused=*/false);
    CHECK(error.empty());
    elapse(clock, std::chrono::seconds(5));
    CHECK(mount.frames_seen('J') == starts);
    CHECK_FALSE(mount.axis_in_goto(1));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_slewing());
    CHECK_FALSE(driver->get_at_home());
    if (command == "slew") {
        CHECK(driver->get_tracking());
        CHECK(mount.axis_running(1));
    }
    driver->set_connected(false);
}

TEST_CASE(
    "SkyWatcher slot - a refused start that displaced an undispatched goto ends a pending RightAscensionRate check",
    "[skywatcher][async][slot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    // Negative: a stopped axis must not read as "took" for the check.
    driver->set_right_ascension_rate(-0.5);
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // the check is parked in its settle

    FakeSlotGate gate;
    gate.close();
    sw::set_slew_spawn_for_testing(*driver, gate.spawn());
    driver->slew_to_coordinates_async(std::fmod(driver->get_sidereal_time() - 1.0 + 24.0, 24.0), 35.0);

    sw::set_slew_spawn_for_testing(*driver, [](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    require_alpaca_error([&] { driver->park(); }, alpacacore::AlpacaError::DriverException);
    gate.release();

    const int starts_before = mount.start_count(1);
    for (int i = 0; i < 20; ++i) {
        clock.advance(std::chrono::milliseconds(500));
        clock.wait_for_woken_settled(kRendezvous);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    CHECK(driver->get_tracking() == mount.axis_running(1));
    CHECK(mount.start_count(1) == starts_before);
    driver->set_connected(false);
}

// ── Slew hold window and pulse deadline on util::HoldWindow (decision 0022) ──
//
// All on the shared FakeTaskClock: virtual time only, no real sleep.

namespace {

// Slews to (lst - 5 h, 20 deg) and waits for the landing, so a later slew a
// fraction of a degree away lands in about a second of virtual time.
void land_at_reference_point(FakeTaskClock& clock, alpacacore::TelescopeDriver& driver) {
    const double ra = std::fmod(driver.get_sidereal_time() - 5.0 + 24.0, 24.0);
    driver.slew_to_coordinates_async(ra, 20.0);
    REQUIRE(run_clock_until(clock, [&] { return !driver.get_slewing(); }, std::chrono::milliseconds(120000)));
}

}  // namespace

// The #580/#715 regression: landing is the board's answer, never the 8 s
// hold. A 0.5 deg goto lands in about a second of virtual time, and Slewing
// reads false then, long before the hold would have ended.
TEST_CASE("SkyWatcher async - a short goto reports landed before the 8 s hold ends (#580, #715)",
          "[skywatcher][async][hold-window]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    land_at_reference_point(clock, *driver);

    const double ra = driver->get_right_ascension();
    const auto dispatched = clock.now();
    driver->slew_to_coordinates_async(ra, 20.5);
    REQUIRE(driver->get_slewing());
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, std::chrono::milliseconds(20000)));
    CHECK(clock.now() - dispatched < std::chrono::seconds(8));
    driver->set_connected(false);
}

// The dispatch gap: Slewing is true the moment the call returns, before the
// task has asked the board anything or set goto_in_progress_.
TEST_CASE("SkyWatcher async - Slewing is true as soon as SlewToCoordinatesAsync returns",
          "[skywatcher][async][hold-window]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);

    driver->slew_to_coordinates_async(std::fmod(driver->get_sidereal_time() - 5.0 + 24.0, 24.0), 20.0);
    CHECK(driver->get_slewing());
    driver->abort_slew();
    driver->set_connected(false);
}

// An abort inside the hold closes it: Slewing reads false at once, with
// virtual time still inside the 8 s.
TEST_CASE("SkyWatcher async - AbortSlew inside the hold clears Slewing at once", "[skywatcher][async][hold-window]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);

    driver->slew_to_coordinates_async(std::fmod(driver->get_sidereal_time() - 5.0 + 24.0, 24.0), 20.0);
    REQUIRE(driver->get_slewing());
    driver->abort_slew();
    CHECK_FALSE(driver->get_slewing());
    elapse(clock, std::chrono::milliseconds(500));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// A reconnect starts without the old session's hold.
TEST_CASE("SkyWatcher async - a reconnect inside the hold leaves Slewing false", "[skywatcher][async][hold-window]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);

    driver->slew_to_coordinates_async(std::fmod(driver->get_sidereal_time() - 5.0 + 24.0, 24.0), 20.0);
    REQUIRE(driver->get_slewing());
    REQUIRE(call_on_clock(clock, [&] { driver->set_connected(false); }, std::chrono::milliseconds(5000)));
    REQUIRE(call_on_clock(clock, [&] { driver->set_connected(true); }, std::chrono::milliseconds(5000)));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - SiteLatitude crossing the equator inside the pulse-end restore window reverses RA",
          "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);  // northern site
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const char north_dir = mount.axis_dir(1);

    std::atomic<bool> fired{false};
    alpacacore::vendor::skywatcher::detail::set_pulse_restore_hook([&] {
        if (!fired.exchange(true)) {
            // After the pulse end's rate read and its ":I", before its ":J".
            driver->set_site_latitude(-33.856784);
        }
    });
    driver->pulse_guide(2, 600);
    REQUIRE(wait_until([&] { return fired.load(); }, 5s));
    REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 5s));
    alpacacore::vendor::skywatcher::detail::set_pulse_restore_hook(nullptr);
    REQUIRE(driver->get_site_latitude() < 0.0);
    // South of the equator RA tracks the other way round.
    CHECK(mount.axis_dir(1) != north_dir);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE(
    "SkyWatcher - a hemisphere crossing prearms the new RA burst direction if the pulse release cannot restore it",
    "[skywatcher][async][duty][pulseguide]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    driver->set_right_ascension_rate(0.99);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, kRendezvous));
    const char northern_drive = mount.axis_dir(1);
    ParkedPulseHook hook(sw::detail::set_pulse_release_hook);
    driver->pulse_guide(2, 500);
    REQUIRE(run_clock_until(clock, [&] { return hook.parked(); }, 5s));
    driver->set_site_latitude(-33.0);
    // The first restore already stopped RA. The crossing changed its sign while
    // the pulse owns it. Make the release's second restore fail at its stop.
    mount.answer_next('K', "!0");
    const int starts = mount.start_count(1);
    hook.release();
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, 5s));
    REQUIRE(run_clock_until(clock, [&] { return mount.start_count(1) > starts; }, 5s));
    CHECK(mount.axis_dir(1) != northern_drive);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - SiteLatitude crossing on an idle tracking mount reverses RA", "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const char north_dir = mount.axis_dir(1);
    driver->set_site_latitude(-33.856784);
    CHECK(mount.axis_dir(1) != north_dir);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - SiteLatitude crossing inside the pulse-end restart stop-wait reverses RA",
          "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);  // northern site
    driver->set_guide_rate({FakeSkyWatcherMount::kSiderealDegPerSec,
                            FakeSkyWatcherMount::kSiderealDegPerSec});  // 1.0x: the restart branch
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const char north_dir = mount.axis_dir(1);
    const int stops_before = mount.stop_count(1);
    const int starts_before = mount.start_count(1);

    driver->pulse_guide(2, 1000);  // East
    // The dispatch ":J" comes after its stop-wait read the axis stopped; its ":K" alone does not show that.
    REQUIRE(wait_until([&] { return mount.start_count(1) > starts_before; }, 5s));
    REQUIRE(mount.stop_count(1) == stops_before + 1);  // the dispatch stop
    mount.hold_running(1, true);                       // the pulse-end stop-wait cannot finish
    REQUIRE(wait_until([&] { return mount.stop_count(1) > stops_before + 1; }, 5s));
    // The pulse holds RA, so the setter skips it: the restart must notice.
    driver->set_site_latitude(-33.856784);
    mount.hold_running(1, false);
    REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 8s));
    REQUIRE(driver->get_site_latitude() < 0.0);
    CHECK(driver->get_tracking());
    CHECK(mount.axis_running(1));
    CHECK(mount.axis_dir(1) != north_dir);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - SiteLatitude crossing inside the post-restore rate check reverses RA",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);  // northern site
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const char north_dir = mount.axis_dir(1);

    std::atomic<bool> restored{false};
    alpacacore::vendor::skywatcher::detail::set_pulse_restore_hook([&] { restored = true; });
    struct HookReset {
        ~HookReset() { alpacacore::vendor::skywatcher::detail::set_pulse_restore_hook(nullptr); }
    } hook_reset;
    driver->pulse_guide(2, 2000);  // East, long enough for the post-stop rate check
    REQUIRE(run_clock_until(clock, [&] { return restored.load(); }, std::chrono::milliseconds(4000)));
    // Inside the ~450 ms check: the pulse still holds RA, so the setter skips it.
    REQUIRE(advance_through(clock, std::chrono::milliseconds(150)));
    REQUIRE(driver->get_is_pulse_guiding());
    driver->set_site_latitude(-33.856784);
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(4000)));
    REQUIRE(driver->get_site_latitude() < 0.0);
    CHECK(driver->get_tracking());
    CHECK(mount.axis_running(1));
    CHECK(mount.axis_dir(1) != north_dir);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a pulse dispatch failure after the live :I restores the drive in the new hemisphere",
          "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    const char north_dir = mount.axis_dir(1);

    std::atomic<bool> fired{false};
    alpacacore::vendor::skywatcher::detail::set_pulse_dispatch_failure_hook([&] {
        if (!fired.exchange(true)) {
            // Between the failed dispatch ":J" and the drive-rate recovery.
            driver->set_site_latitude(-33.856784);
        }
    });
    mount.reject_start_motion(1, 1);  // the dispatch ":J" after the live ":I"
    driver->pulse_guide(2, 800);
    REQUIRE(wait_until([&] { return fired.load(); }, 5s));
    REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 8s));
    alpacacore::vendor::skywatcher::detail::set_pulse_dispatch_failure_hook(nullptr);
    REQUIRE(driver->get_site_latitude() < 0.0);
    CHECK(mount.axis_dir(1) != north_dir);
    CHECK(mount.axis_running(1));
    driver->set_tracking(false);
    driver->set_connected(false);
}

// #3921: the recovery is a start. Tracking=false leaves it the stop alone.
TEST_CASE("SkyWatcher async - a pulse dispatch failure restarts no RA drive after Tracking=false (#3921)",
          "[skywatcher][async][pulse]") {
    const bool south = GENERATE(false, true);
    CAPTURE(south);
    PulseHooksReset reset;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    if (south) driver->set_site_latitude(-33.856784);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    std::atomic<int> rate_writes{-1};
    std::atomic<int> stops{0};
    alpacacore::vendor::skywatcher::detail::set_pulse_dispatch_failure_hook([&] {
        driver->set_tracking(false);
        // The failed ":J" may still have reached the board: RA turns, and the recovery owes it a stop.
        stops = mount.stop_count(1);
        rate_writes = mount.frames_seen('I');
    });
    mount.reject_start_motion(1, 1);  // the dispatch ":J" after the live ":I"
    driver->pulse_guide(2, 800);
    REQUIRE(wait_until([&] { return rate_writes >= 0; }, 20s));
    REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 20s));
    CHECK(mount.stop_count(1) > stops);
    CHECK_FALSE(wait_until([&] { return mount.frames_seen('I') != rate_writes || mount.axis_running(1); }, 1s));
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

// open-astro#1720, the dispatch-failure sibling of the pulse-end restore: a sub-floor RightAscensionRate written
// between the failed dispatch and the drive-rate recovery is applied by stopping RA for the duty worker, not by a
// floor-clamped ":I".
TEST_CASE("SkyWatcher async - a pulse dispatch failure after the live :I hands a sub-floor RA rate to the duty worker",
          "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));

    std::atomic<bool> fired{false};
    std::size_t log_at_recovery = 0;
    alpacacore::vendor::skywatcher::detail::set_pulse_dispatch_failure_hook([&] {
        if (!fired.exchange(true)) {
            // Between the failed dispatch ":J" and the drive-rate recovery: deferred (the pulse owns RA), so the
            // setter only pre-arms the duty rate and starts the worker, which waits for the pulse to release RA.
            driver->set_right_ascension_rate(0.995);  // ~0.075 arcsec/s, below the slow-mode floor
            log_at_recovery = mount.motion_log().size();
        }
    });
    struct HookReset {
        ~HookReset() { alpacacore::vendor::skywatcher::detail::set_pulse_dispatch_failure_hook(nullptr); }
    } hook_reset;
    mount.reject_start_motion(1, 1);  // the dispatch ":J" after the live ":I"
    driver->pulse_guide(2, 800);
    REQUIRE(wait_until([&] { return fired.load(); }, 5s));
    REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 8s));
    REQUIRE(driver->get_right_ascension_rate() == 0.995);

    // The recovery's first RA command stops the axis; the old path wrote the clamped floor period with ":I".
    const auto log = mount.motion_log();
    std::string first_ra_frame;
    for (std::size_t i = log_at_recovery; i < log.size() && first_ra_frame.empty(); ++i) {
        if (log[i].size() > 2 && log[i][2] == '1') first_ra_frame = log[i];
    }
    INFO("first RA motion frame of the recovery: " << first_ra_frame);
    CHECK((first_ra_frame.rfind(":K1", 0) == 0 || first_ra_frame.rfind(":L1", 0) == 0));
    driver->set_right_ascension_rate(0.0);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - Tracking reads false once a Tracking=false stop-wait that threw sees RA stopped",
          "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    mount.hold_running(1, true);
    CHECK_THROWS(driver->set_tracking(false));  // the 5 s stop timeout
    // The axis may still be moving: Tracking stays true.
    CHECK(driver->get_tracking());
    mount.hold_running(1, false);
    REQUIRE(wait_until([&] { return !mount.axis_running(1); }, 3s));
    CHECK(wait_until([&] { return !driver->get_tracking(); }, 3s));
    // A later Tracking=true is not undone by the settled stop.
    driver->set_tracking(true);
    CHECK(driver->get_tracking());
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - MoveAxis(RA) during the RightAscensionRate check is not overridden",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    mount.stall_live_rate_writes(1, 1);
    mount.ignore_start_relatches(1, 1);
    driver->set_right_ascension_rate(0.5);  // spawns the rate-applied check
    driver->move_axis(0, 1.0);
    const uint32_t move_period = mount.step_period(1);
    elapse(clock, std::chrono::milliseconds(2500));  // past settle + window
    CHECK(mount.step_period(1) == move_period);
    CHECK(mount.axis_running(1));
    driver->move_axis(0, 0.0);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - MoveAxis(RA) during the pulse rate check is not overridden", "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    mount.stall_live_rate_writes(1, 1);
    mount.ignore_start_relatches(1, 1);
    driver->pulse_guide(2, 3000);  // long enough to be rate-verified
    REQUIRE(wait_until([&] { return mount.step_period(1) != 0 && mount.frames_seen('I') > 0; }, 3s));
    std::this_thread::sleep_for(std::chrono::milliseconds(400));  // inside the sample window
    driver->move_axis(0, 1.0);
    const uint32_t move_period = mount.step_period(1);
    std::this_thread::sleep_for(std::chrono::milliseconds(2500));
    CHECK(mount.step_period(1) == move_period);
    CHECK(mount.axis_running(1));
    driver->move_axis(0, 0.0);
    driver->set_tracking(false);
    driver->set_connected(false);
}

// open-astro#2407 (#2396 AB-9): the MoveAxis dead-man. A jog with no new MoveAxis call for kMaxMoveAxisDuration
// (60 s) is stopped and the next Slewing read raises why; a new MoveAxis call restarts the cap.
TEST_CASE("SkyWatcher async - a MoveAxis with no new call is stopped after 60 s",
          "[skywatcher][async][moveaxis][goto-safety]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    // Two threads park on the clock while a jog runs: the status poll and the cap's body (#2651).
    const auto poll_steps = [&](int seconds) {
        for (int i = 0; i < seconds; ++i) {
            if (!clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous)) return false;
            clock.advance(std::chrono::seconds(1));
            if (!clock.wait_for_woken_settled(kRendezvous)) return false;
        }
        return true;
    };
    driver->move_axis(1, 1.0);  // Dec jog
    REQUIRE(mount.axis_running(2));
    REQUIRE(poll_steps(30));
    driver->move_axis(1, 1.0);  // a new call: the cap runs from here
    REQUIRE(poll_steps(59));
    CHECK(mount.axis_running(2));  // 89 s since the first call, 59 s since the last: still wanted
    CHECK(driver->get_slewing());
    // The cap's body wakes at 60 s and verifies its stop, one read per 250 ms round (#2651): finer steps than the
    // poll's.
    for (int i = 0; i < 24; ++i) {
        REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));  // the body's end leaves the poll alone
        clock.advance(std::chrono::milliseconds(250));
        REQUIRE(clock.wait_for_woken_settled(kRendezvous));
    }
    CHECK_FALSE(mount.axis_running(2));
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_slewing(); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(message == "MoveAxis on axis 1 ran 60 s, the longest allowed; the driver stopped it");
    driver->abort_slew();  // clears the stored error
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// #2642: a configured cap stops a MoveAxis at its own time, not at the 60 s default.
TEST_CASE("SkyWatcher async - a configured 20 s cap stops a MoveAxis at 20 s, not 60 s",
          "[skywatcher][async][moveaxis][goto-safety][motion-limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_move_axis_time_limit(std::chrono::seconds(20));
    const auto poll_steps = [&](int seconds) {
        for (int i = 0; i < seconds; ++i) {
            if (!clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous)) return false;
            clock.advance(std::chrono::seconds(1));
            if (!clock.wait_for_woken_settled(kRendezvous)) return false;
        }
        return true;
    };
    driver->move_axis(1, 1.0);  // Dec jog
    REQUIRE(mount.axis_running(2));
    REQUIRE(poll_steps(19));
    CHECK(mount.axis_running(2));
    CHECK(driver->get_slewing());
    for (int i = 0; i < 24; ++i) {
        REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));
        clock.advance(std::chrono::milliseconds(250));
        REQUIRE(clock.wait_for_woken_settled(kRendezvous));
    }
    CHECK_FALSE(mount.axis_running(2));
    std::string message;
    try {
        (void)driver->get_slewing();
    } catch (const alpacacore::AlpacaException& e) {
        message = e.what();
    }
    CHECK(message.find("ran 20 s, the longest allowed") != std::string::npos);
    driver->set_connected(false);
}

// #2856: the cap's stop ends the MoveAxis in the lease book, so a later slew no route started gets the configured
// silence interval.
TEST_CASE("SkyWatcher async - a MoveAxis cap stop ends that MoveAxis in the lease book",
          "[skywatcher][async][moveaxis][goto-safety][move-axis-lease]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    auto& book = driver->move_axis_leases();
    driver->move_axis(1, 1.0);
    book.note_move_axis("client-1", 1, 1.0, std::chrono::steady_clock::now(), book.generation());
    REQUIRE(mount.axis_running(2));
    for (int i = 0; i < 59; ++i) {
        REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));
        clock.advance(std::chrono::seconds(1));
        REQUIRE(clock.wait_for_woken_settled(kRendezvous));
    }
    CHECK(book.move_axis_running());
    for (int i = 0; i < 24; ++i) {
        REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));
        clock.advance(std::chrono::milliseconds(250));
        REQUIRE(clock.wait_for_woken_settled(kRendezvous));
    }
    REQUIRE_THROWS_AS(driver->get_slewing(), alpacacore::AlpacaException);  // the cap's verified stop was kept
    CHECK_FALSE(book.move_axis_running());
    driver->set_connected(false);
}

// open-astro#2407: SiteLongitude sets the sidereal time a goto aims by and the limit guard measures by, so it is
// refused while a driver motion runs and accepted again once it ends. UTCDate is not (decision 0001 rule 2).
TEST_CASE("SkyWatcher async - SiteLongitude is refused while a MoveAxis runs",
          "[skywatcher][async][moveaxis][goto-safety]") {
    struct ProbeGuard {
        ProbeGuard() {
            sw::detail::set_host_synchronized_probe([] { return false; });
        }
        ~ProbeGuard() { sw::detail::set_host_synchronized_probe(nullptr); }
    } probe;
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    require_alpaca_error([&] { driver->set_site_longitude(10.0); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(driver->get_site_longitude() == Catch::Approx(-0.0015));
    REQUIRE_NOTHROW(driver->set_utc_date(std::chrono::system_clock::now()));  // rule 2: accepted while undisciplined
    driver->abort_slew();
    REQUIRE_NOTHROW(driver->set_site_longitude(10.0));
    driver->set_connected(false);
}

// open-astro#2407 (#2396 AB-4): an acked ":L" is not an axis at rest. AbortSlew reads the axes back and sends
// ":L" again while one still runs, at most three stops in all; a mount that runs on past them raises through
// Slewing.
TEST_CASE("SkyWatcher async - AbortSlew sends the stop again while the axis still runs",
          "[skywatcher][async][abort][goto-safety]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    const int stops_before = mount.stop_count(2);
    mount.ignore_instant_stops(2, 1);
    driver->abort_slew();
    REQUIRE(run_clock_until(clock, [&] { return !mount.axis_running(2); }, std::chrono::milliseconds(3000)));
    CHECK(mount.stop_count(2) - stops_before == 2);
    // Let the check body read the stopped axis and end (it is the only waiter besides the poll).
    for (int i = 0; i < 8 && clock.wait_for_waiters(kPollerWaiter + 1, std::chrono::milliseconds(200)); ++i) {
        REQUIRE(step_clock(clock, std::chrono::milliseconds(250)));
    }
    CHECK(mount.stop_count(2) - stops_before == 2);  // verified: no more stops
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - AbortSlew that three stops do not stop raises through Slewing",
          "[skywatcher][async][abort][goto-safety]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    const int stops_before = mount.stop_count(2);
    mount.ignore_instant_stops(2, 10);
    driver->abort_slew();
    bool raised = false;
    REQUIRE(run_clock_until(
        clock,
        [&] {
            try {
                (void)driver->get_slewing();
            } catch (const alpacacore::AlpacaException& e) {
                raised = std::string(e.what()).find("still reports motion after 3 stops") != std::string::npos;
            }
            return raised;
        },
        std::chrono::milliseconds(4000)));
    CHECK(mount.stop_count(2) - stops_before == 3);
    driver->set_connected(false);
}

// The rig board's ramps (FakeMountProfile::rig_mc347, measured 2026-11-29): every goto accelerates and brakes at
// 47,100 counts/s^2 and ":f" reads running ~75 ms past the last count, so a slew lands only after its braking ramp.
TEST_CASE("SkyWatcher - a slew on the rig board's ramps lands on target and Slewing holds until it does",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::rig_mc347(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);

    const double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 2.0 + 24.0, 24.0), 40.0);
    CHECK(driver->get_slewing());
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, std::chrono::seconds(120)));
    CHECK_FALSE(mount.axis_running(2));
    CHECK(std::abs(driver->get_declination() - 40.0) < 0.05);
    driver->set_connected(false);
}

// Issue #2872. Rig, 2026-11-29 (this board, MC 3.47, through AlpacaBridge 6.0.0-beta.6): AbortSlew 4.2 degrees into a
// 10 degree Dec slew returned in 6 ms with Slewing false, Dec moved on another 2.18 degrees over 728 ms, and the next
// Slewing read raised "AbortSlew: the mount still reports motion after 3 stops". ":L" brakes like ":K" on this board
// (FakeMountProfile::rig_mc347), so Slewing must read true until the braking axes are at rest, and a stop that is
// braking is not a failed stop.
TEST_CASE("SkyWatcher - AbortSlew on a braking board reads Slewing until the axes stop and raises no stop error",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::rig_mc347(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);

    const double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 4.0 + 24.0, 24.0), 10.0);
    REQUIRE(run_clock_until(
        clock, [&] { return std::abs(mount.axis_degrees(1)) > 2.0 || std::abs(mount.axis_degrees(2)) > 2.0; },
        std::chrono::seconds(30)));
    driver->abort_slew();
    const double ra_at_abort = mount.axis_degrees(1);
    const double dec_at_abort = mount.axis_degrees(2);
    clock.advance(std::chrono::milliseconds(300));
    REQUIRE((std::abs(mount.axis_degrees(1) - ra_at_abort) > 0.01 ||
             std::abs(mount.axis_degrees(2) - dec_at_abort) > 0.01));  // the board is still braking
    CHECK(driver->get_slewing());
    REQUIRE(run_clock_until(
        clock, [&] { return !mount.axis_running(2) && !driver->get_slewing(); }, std::chrono::seconds(10)));
    clock.advance(std::chrono::seconds(4));  // past the stop check's whole budget
    bool slewing = true;
    CHECK_NOTHROW(slewing = driver->get_slewing());
    CHECK_FALSE(slewing);
    driver->set_connected(false);
}

// Decision 0022 rule 2: the ownership window ends with the operation that armed
// it. pulse_hold_ is read only behind pulse_axis_active_, so the seam reads the
// window itself.
TEST_CASE("SkyWatcher async - a pulse whose dispatch fails leaves no armed hold window (#2066)",
          "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    alpacacore::vendor::skywatcher::set_pulse_spawn_for_testing(*driver, 2, [](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    REQUIRE_THROWS(driver->pulse_guide(0, 1500));
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK_FALSE(alpacacore::vendor::skywatcher::pulse_hold_active_for_testing(*driver, 2));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - AbortSlew during a pulse leaves no armed hold window (#2066)", "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    driver->pulse_guide(0, 8000);
    REQUIRE(alpacacore::vendor::skywatcher::pulse_hold_active_for_testing(*driver, 2));
    driver->abort_slew();
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK_FALSE(alpacacore::vendor::skywatcher::pulse_hold_active_for_testing(*driver, 2));
    driver->set_connected(false);
}

// Decision 0006 rule 3: a synchronous goto supersedes the slew body in flight,
// it does not join it. The body's thread is held back, so a join would stall
// the goto until the release.
// ── #2889: MoveAxis, rate-check, duty and limit-guard failure paths ───────────────────────────────────────────────

namespace {

// The log lines of one case at `level` and above. `on_line` runs for each on the logging thread and may throw from
// it: a value that is not a std::exception reaches a driver's catch (...) arm.
class CaseLog {
public:
    explicit CaseLog(alpacacore::logging::LogLevel level, std::function<void(std::string_view)> on_line = {})
        : sink_(level, [this, fn = std::move(on_line)](alpacacore::logging::LogLevel, std::string_view message) {
              {
                  std::lock_guard<std::mutex> lock(mutex_);
                  lines_.emplace_back(message);
              }
              if (fn) fn(message);
          }) {}

    // True once a line starting with `prefix` was logged.
    bool saw(std::string_view prefix) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return std::any_of(lines_.begin(), lines_.end(),
                           [&](const std::string& line) { return line.rfind(prefix, 0) == 0; });
    }

private:
    mutable std::mutex mutex_;
    std::vector<std::string> lines_;
    alpacacore::test::CaseLogSink sink_;
};

// Throws `value` from the first log line equal to `line` once armed, and records the thread it was thrown on.
template <typename T>
struct ThrowOnLine {
    ThrowOnLine(std::string thrown_on, T thrown) : line(std::move(thrown_on)), value(std::move(thrown)) {}
    std::string line;
    T value;
    std::atomic<bool> armed{true};
    std::atomic<bool> thrown{false};
    std::thread::id thread;
    void operator()(std::string_view message) {
        if (message == line && armed.exchange(false)) {
            thread = std::this_thread::get_id();
            thrown = true;
            throw value;
        }
    }
};

// Steps virtual time past a MoveAxis cap (60 s) and through its verified stop's 250 ms rounds.
bool run_past_move_axis_cap(FakeTaskClock& clock) {
    for (int i = 0; i < 60; ++i) {
        if (!clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous)) return false;
        clock.advance(std::chrono::seconds(1));
        if (!clock.wait_for_woken_settled(kRendezvous)) return false;
    }
    for (int i = 0; i < 24 && clock.wait_for_waiters(kPollerWaiter + 1, std::chrono::milliseconds(200)); ++i) {
        clock.advance(std::chrono::milliseconds(250));
        clock.wait_for_woken_settled(kRendezvous);
    }
    return true;
}

}  // namespace

TEST_CASE("SkyWatcher async - a MoveAxis RA stop whose tracking restart the board refuses says so",
          "[skywatcher][async][moveaxis]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    CaseLog log(alpacacore::logging::LogLevel::Warn);
    driver->move_axis(0, 2.0);
    mount.reject_start_motion(1, 3);  // the restore's ':J1'
    driver->move_axis(0, 0.0);
    CHECK(wait_until([&] { return log.saw("MoveAxis stop: failed to restore tracking: "); }, 10s));
    CHECK(wait_until([&] { return !driver->get_slewing(); }, 5s));
    mount.reject_start_motion(1, 0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a MoveAxis Dec stop whose DeclinationRate restart the board refuses says so",
          "[skywatcher][async][moveaxis]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);
    driver->set_declination_rate(10.0);  // a continuous offset: the stop restarts Dec at it
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, 3s));
    CaseLog log(alpacacore::logging::LogLevel::Warn);
    driver->move_axis(1, 1.0);
    mount.reject_start_motion(2, 3);  // the restore's ':J2'
    driver->move_axis(1, 0.0);
    CHECK(wait_until([&] { return log.saw("MoveAxis stop: failed to restore Dec rate offset: "); }, 10s));
    CHECK(wait_until([&] { return !driver->get_slewing(); }, 5s));
    mount.reject_start_motion(2, 0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a rate change that did not take is resent even when the status read fails",
          "[skywatcher][async][rate-check]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    sw::set_status_poll_paused_for_testing(*driver, true);  // the check's reads are the only ':j' and ':f' traffic
    driver->set_tracking(true);
    REQUIRE(mount.axis_running(1));
    CaseLog log(alpacacore::logging::LogLevel::Warn);
    mount.stall_live_rate_writes(1, 1);  // the ':I' is stored, not applied
    mount.ignore_start_relatches(1, 1);  // and its ':J' kick does not latch it either
    driver->set_right_ascension_rate(0.5);
    const int period_writes = mount.frames_seen('I');
    mount.fail_status_replies(1, 1);
    REQUIRE(run_clock_until(clock, [&] { return mount.frames_seen('I') > period_writes; }, std::chrono::seconds(5)));
    CHECK(log.saw("Axis 1 step-period change did not take: "));
    CHECK_FALSE(log.saw("Resend after rate-applied check failed"));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a rate check whose axis a newer command took does not resend",
          "[skywatcher][async][rate-check]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    sw::set_status_poll_paused_for_testing(*driver, true);
    driver->set_tracking(true);
    REQUIRE(mount.axis_running(1));
    std::atomic<bool> reaped{false};
    // Tracking=false takes RA in the window after the verdict, before the resend takes the lock.
    CaseLog log(alpacacore::logging::LogLevel::Warn, [&](std::string_view message) {
        if (message.rfind("Axis 1 step-period change did not take: ", 0) == 0 && !reaped.exchange(true)) {
            driver->set_tracking(false);
        }
    });
    mount.stall_live_rate_writes(1, 1);
    mount.ignore_start_relatches(1, 1);
    driver->set_right_ascension_rate(0.5);
    const int period_writes = mount.frames_seen('I');
    const int starts = mount.frames_seen('J');
    REQUIRE(run_clock_until(clock, [&] { return reaped.load() && !driver->get_tracking(); }, std::chrono::seconds(5)));
    sw::set_status_poll_paused_for_testing(*driver, false);
    driver->set_connected(false);  // joins the check
    CHECK(mount.frames_seen('I') == period_writes);
    CHECK(mount.frames_seen('J') == starts);
}

TEST_CASE("SkyWatcher async - a rate check that throws a std::exception is logged and ends",
          "[skywatcher][async][rate-check]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    // A Solar drive is 0.27 % off sidereal, below what the check resolves: it says so, and that line throws.
    std::atomic<bool> thrown{false};
    CaseLog log(alpacacore::logging::LogLevel::Info, [&](std::string_view message) {
        if (message.find("below the rate-applied check's resolution") != std::string_view::npos &&
            !thrown.exchange(true)) {
            throw std::runtime_error("log sink refused");
        }
    });
    driver->set_tracking_rate(2);
    CHECK(wait_until([&] { return log.saw("RA rate-applied check failed: log sink refused"); }, 5s));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a rate check that throws a non-standard value is logged and ends",
          "[skywatcher][async][rate-check]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    REQUIRE(wait_until([&] { return mount.axis_running(1); }, 3s));
    std::atomic<bool> thrown{false};
    CaseLog log(alpacacore::logging::LogLevel::Info, [&](std::string_view message) {
        if (message.find("below the rate-applied check's resolution") != std::string_view::npos &&
            !thrown.exchange(true)) {
            throw 7;
        }
    });
    driver->set_tracking_rate(2);
    CHECK(wait_until([&] { return log.saw("RA rate-applied check failed with unknown exception"); }, 5s));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a duty burst whose start throws a non-standard value keeps the duty cycle running",
          "[skywatcher][async][duty]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    ThrowOnLine<int> start_throws{"MC :J2 -> =", 7};
    CaseLog log(alpacacore::logging::LogLevel::Trace, std::ref(start_throws));
    driver->set_declination_rate(0.1);  // below the slow-mode floor: duty-cycled
    REQUIRE(run_clock_until(clock, [&] { return start_throws.thrown.load(); }, std::chrono::milliseconds(7500)));
    const int starts = mount.start_count(2);
    CHECK(run_clock_until(clock, [&] { return mount.start_count(2) > starts; }, std::chrono::milliseconds(7500)));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a duty exit stop that throws a non-standard value still lets the disconnect end",
          "[skywatcher][async][duty]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    const int starts = mount.start_count(2);
    driver->set_declination_rate(0.1);
    REQUIRE(run_clock_until(clock, [&] { return mount.start_count(2) > starts; }, std::chrono::milliseconds(7500)));
    REQUIRE(mount.axis_running(2));  // mid-burst: the worker's exit stop owes Dec a stop
    ThrowOnLine<int> stop_throws{"MC :K2 -> =", 7};
    CaseLog log(alpacacore::logging::LogLevel::Trace, std::ref(stop_throws));
    driver->set_connected(false);
    CHECK(stop_throws.thrown.load());
    CHECK(stop_throws.thread != std::this_thread::get_id());  // the worker's exit stop, not the disconnect's
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("SkyWatcher async - a guarded MoveAxis whose pre-dispatch sample fails still starts",
          "[skywatcher][async][limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    alpacacore::util::MotionLimits limits;
    limits.min_altitude_deg = 10.0;
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 51.477833, -0.0015, 42.0, {}, limits, clock);
    driver->set_connected(true);
    sw::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));  // parked: the refused ':j' is the sample's
    driver->move_axis(1, 0.0);  // a no-op that leaves the position cache to be read again
    CaseLog log(alpacacore::logging::LogLevel::Debug);
    mount.answer_next('j', "!0");
    driver->move_axis(1, 1.0);
    CHECK(log.saw("Motion limit guard: no pre-dispatch sample: "));
    CHECK(mount.axis_running(2));
    sw::set_status_poll_paused_for_testing(*driver, false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a limit-guard stop that throws a std::exception is reported and retried",
          "[skywatcher][async][limits][guard]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.jump_axis_degrees(2, 30.0);  // altitude ~33.6 deg at this latitude
    alpacacore::util::MotionLimits limits;
    limits.min_altitude_deg = 32.1;
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 39.7392, -104.9903, 1609.0, {}, limits, clock);
    driver->set_connected(true);
    driver->move_axis(1, -800.0 * 360.0 / 86164.0905);
    REQUIRE(follow_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(2000)));
    ThrowOnLine<std::runtime_error> stop_throws{"MC :K2 -> =", std::runtime_error("log sink refused")};
    CaseLog log(alpacacore::logging::LogLevel::Trace, std::ref(stop_throws));
    CHECK(pump_until(
        clock, mount, [&] { return log.saw("Motion limit guard: stop failed: log sink refused"); },
        std::chrono::seconds(6)));
    CHECK(pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(6)));
    CHECK_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a MoveAxis whose cap cannot start and whose stop the board refuses says both",
          "[skywatcher][async][moveaxis]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    sw::set_move_axis_cap_spawn_for_testing(*driver, [](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    mount.reject_instant_stop(2, 1);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->move_axis(1, 1.0); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(message.find("MoveAxis on axis 1: the cap could not start (") == 0);
    CHECK(message.find("; the emergency stop failed: ") != std::string::npos);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - an RA MoveAxis the cap stops leaves Tracking false", "[skywatcher][async][moveaxis]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    driver->move_axis(0, 1.0);
    REQUIRE(run_past_move_axis_cap(clock));
    CHECK_FALSE(mount.axis_running(1));
    CHECK_THROWS_AS(driver->get_slewing(), alpacacore::AlpacaException);
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a MoveAxis stop that lands in the cap's stop window sends no cap stop",
          "[skywatcher][async][moveaxis]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    std::atomic<bool> landed{false};
    sw::set_move_axis_cap_stop_hook_for_testing(*driver, [&](bool outcome) {
        if (!outcome && !landed.exchange(true)) driver->move_axis(1, 0.0);  // the client's stop, first
    });
    driver->move_axis(1, 1.0);
    const int instant_stops = mount.frames_seen('L');
    REQUIRE(run_past_move_axis_cap(clock));
    CHECK(landed.load());
    CHECK(mount.frames_seen('L') == instant_stops);  // only the client's ramped ':K' went out
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, std::chrono::seconds(5)));
    sw::set_move_axis_cap_stop_hook_for_testing(*driver, {});
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a MoveAxis stop that lands before the cap keeps its outcome leaves Slewing clean",
          "[skywatcher][async][moveaxis]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    std::atomic<bool> landed{false};
    sw::set_move_axis_cap_stop_hook_for_testing(*driver, [&](bool outcome) {
        if (outcome && !landed.exchange(true)) driver->move_axis(1, 0.0);
    });
    driver->move_axis(1, 1.0);
    REQUIRE(run_past_move_axis_cap(clock));
    CHECK(landed.load());
    bool slewing = true;
    REQUIRE(run_clock_until(
        clock,
        [&] {
            try {
                slewing = driver->get_slewing();
            } catch (const alpacacore::AlpacaException&) {
                return true;  // the cap's text: the outcome was kept over the client's stop
            }
            return !slewing;
        },
        std::chrono::seconds(5)));
    CHECK_NOTHROW(driver->get_slewing());
    CHECK_FALSE(slewing);
    sw::set_move_axis_cap_stop_hook_for_testing(*driver, {});
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - an AbortSlew stop check that resends a stop the board refuses says so",
          "[skywatcher][async][abort]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->move_axis(1, 1.0);
    CaseLog log(alpacacore::logging::LogLevel::Warn);
    mount.hold_running(2, true);  // ':f' keeps reporting Dec running after the stop
    driver->abort_slew();
    mount.reject_instant_stop(2, 1);  // the check's repeated ':L2'
    REQUIRE(
        run_clock_until(clock, [&] { return log.saw("AbortSlew: repeated stop failed: "); }, std::chrono::seconds(10)));
    CHECK(log.saw("AbortSlew: the mount still reports motion; sending the stop again"));
    mount.hold_running(2, false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a DeclinationRate write that loses the Sidereal drive in the duty join is refused",
          "[skywatcher][async][duty]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    driver->set_declination_rate(0.1);  // the duty worker runs
    std::atomic<bool> changed{false};
    // On the worker's thread, while the write joins it with the locks released: a Lunar drive lands first.
    sw::set_duty_before_exit_stop_hook_for_testing(*driver, [&] {
        if (!changed.exchange(true)) driver->set_tracking_rate(1);
    });
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_declination_rate(0.2); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::InvalidOperation));
    CHECK(changed.load());
    CHECK(message == "DeclinationRate can only be set at the Sidereal drive rate");
    sw::set_duty_before_exit_stop_hook_for_testing(*driver, {});
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a SiteLatitude crossing keeps a sub-floor DeclinationRate duty-cycling",
          "[skywatcher][async][duty][hemisphere]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    driver->set_declination_rate(0.1);
    REQUIRE(call_on_clock(clock, [&] { driver->set_site_latitude(-33.856784); }, std::chrono::seconds(10)));
    const int starts = mount.start_count(2);
    CHECK(run_clock_until(clock, [&] { return mount.start_count(2) > starts; }, std::chrono::milliseconds(7500)));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a SiteLatitude crossing whose RA stop the board refuses keeps the duty cycle",
          "[skywatcher][async][duty][hemisphere]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    driver->set_declination_rate(0.1);
    // RA tracks on, so Tracking stays true and the Dec offset with it. A refused restart ends both (#4388).
    mount.reject_ramped_stops(1, 3);
    int code = 0;
    REQUIRE(call_on_clock(
        clock, [&] { code = alpacacore::test::error_code_of([&] { driver->set_site_latitude(-33.856784); }); },
        std::chrono::seconds(10)));
    mount.reject_ramped_stops(1, 0);
    CHECK(code != 0);
    CHECK(driver->get_tracking());
    const int starts = mount.start_count(2);
    CHECK(run_clock_until(clock, [&] { return mount.start_count(2) > starts; }, std::chrono::milliseconds(7500)));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a synchronous goto supersedes a running slew body without joining it (#2066)",
          "[skywatcher][async]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    std::promise<void> release;
    auto released = release.get_future().share();
    std::promise<void> finished;
    alpacacore::vendor::skywatcher::set_slew_spawn_for_testing(
        *driver, [released, &finished](std::function<void()> body) {
            return std::thread([released, &finished, body = std::move(body)] {
                released.wait();
                body();
                finished.set_value();
            });
        });
    const double lst = driver->get_sidereal_time();
    driver->slew_to_coordinates_async(std::fmod(lst - 2.0 + 24.0, 24.0), 40.0);  // body held back

    std::thread slewer([&] {
        try {
            driver->slew_to_coordinates(std::fmod(lst - 1.0 + 24.0, 24.0), 30.0);
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch) cancelled by the abort below
        }
    });
    // The goto dispatched while the first body is still parked.
    const bool dispatched = wait_until([&] { return mount.axis_running(2); }, 5s);
    const bool joined = finished.get_future().wait_for(std::chrono::milliseconds(0)) == std::future_status::ready;
    release.set_value();
    CHECK(dispatched);
    CHECK_FALSE(joined);
    driver->abort_slew();
    slewer.join();
    alpacacore::vendor::skywatcher::set_slew_spawn_for_testing(*driver, nullptr);
    driver->set_connected(false);
}

// #2416, decision 0006 rule 3: a slew, Park or FindHome supersedes a running pulse and never waits for it. The East
// pulse's end-of-pulse restore is parked between its ':I' and its ':J', outside the locks, so a join would wait
// there. The asynchronous initiators return with the pulse still parked; the synchronous SlewToCoordinates reaches
// its dispatch (its ':K' stops) before the pulse is let go. Each operation's own body is held back, so nothing else
// is on the wire when the superseded pulse resumes: it sends RA no ':I', no ':J' and no stop.
TEST_CASE("SkyWatcher async - a slew, Park or FindHome supersedes an RA pulse in its restore without a join (#2416)",
          "[skywatcher][async][pulseguide][motion-owner]") {
    // 0 SlewToCoordinatesAsync, 1 Park, 2 FindHome, 3 the synchronous SlewToCoordinates.
    const int operation = GENERATE(0, 1, 2, 3);
    CAPTURE(operation);
    FakeSlotGate gate;  // declared before the driver, which joins the held slew thread
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(1, 30.0);
    mount.jump_axis_degrees(2, 20.0);
    driver->set_tracking(true);
    REQUIRE(mount.axis_running(1));
    // Fires when the pulse body's thread has returned.
    auto body_done = std::make_shared<std::promise<void>>();
    auto body_finished = body_done->get_future();
    auto fired = std::make_shared<std::atomic<bool>>(false);
    sw::set_pulse_spawn_for_testing(*driver, 1, [body_done, fired](std::function<void()> body) {
        return std::thread([body = std::move(body), body_done, fired] {
            body();
            if (!fired->exchange(true)) {
                body_done->set_value();
            }
        });
    });
    ParkedPulseHook hook(sw::detail::set_pulse_restore_hook);
    driver->pulse_guide(2, 300);  // East: an in-place rate change on the tracking RA axis
    REQUIRE(run_clock_until(clock, [&] { return hook.parked(); }, std::chrono::milliseconds(5000)));
    REQUIRE(driver->get_is_pulse_guiding());

    gate.close();
    sw::set_slew_spawn_for_testing(*driver, gate.spawn());
    const double target_ra = std::fmod(driver->get_sidereal_time() - 2.0 + 24.0, 24.0);
    const int dec_stops = mount.stop_count(2);
    std::atomic<bool> done{false};
    std::thread initiator([&] {
        try {
            if (operation == 0) {
                driver->slew_to_coordinates_async(target_ra, 40.0);
            } else if (operation == 1) {
                driver->park();
            } else if (operation == 2) {
                driver->find_home();
            } else {
                driver->slew_to_coordinates(target_ra, 40.0);
            }
        } catch (const alpacacore::AlpacaException&) {  // NOLINT(bugprone-empty-catch): the abort below ends it
        }
        done = true;
    });
    // The operation got past the pulse: returned (asynchronous), or its dispatch stopped Dec (synchronous).
    const bool past_pulse = operation == 3 ? wait_until([&] { return mount.stop_count(2) > dec_stops; }, 2s)
                                           : wait_until([&] { return done.load(); }, 2s);
    const bool pulse_still_parked =
        hook.parked() && body_finished.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready;
    const bool guiding_after_claim = driver->get_is_pulse_guiding();
    const int ra_starts = mount.start_count(1);
    const int ra_stops = mount.stop_count(1);
    const int rate_writes = mount.frames_seen('I');
    const int relatches = mount.frames_seen('J');
    hook.release();
    const bool body_returned = body_finished.wait_for(kRendezvous) == std::future_status::ready;
    CHECK(past_pulse);
    CHECK(pulse_still_parked);
    CHECK_FALSE(guiding_after_claim);  // the pulse ended when the operation took both axes
    CHECK(body_returned);
    if (operation != 3) {
        // Only the superseded pulse could send anything here: the operation's body is still held back.
        CHECK(mount.start_count(1) == ra_starts);
        CHECK(mount.stop_count(1) == ra_stops);
        CHECK(mount.frames_seen('I') == rate_writes);
        CHECK(mount.frames_seen('J') == relatches);
    }
    gate.release();
    driver->abort_slew();
    CHECK(run_clock_until(clock, [&] { return done.load() && !driver->get_slewing(); }, std::chrono::seconds(120)));
    initiator.join();
    sw::set_slew_spawn_for_testing(*driver, nullptr);
    driver->set_connected(false);
}

// #2416: a second PulseGuide on an axis supersedes the running pulse there and does not wait for it. The first
// North pulse is parked in its dispatch stop-wait (Dec reads running), with the locks released and its claim
// on Dec still held; the second pulse's body is held back. The second PulseGuide returns at once, and the first
// body, woken by the end of the ramp, finds its claim taken and sends Dec no start.
TEST_CASE(
    "SkyWatcher async - a second pulse on an axis supersedes one in its dispatch stop-wait without a join (#2416)",
    "[skywatcher][async][pulseguide][motion-owner]") {
    FakeSlotGate gate;  // declared before the driver, which joins the held pulse thread
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_stop_ramp_ms(800);
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);
    mount.hold_running(2, true);  // Dec reads running: the pulse's dispatch parks in its stop-wait (#2503: no jog)
    // The first pulse body signals its return; the second runs behind the gate.
    auto first_done = std::make_shared<std::promise<void>>();
    auto first_finished = first_done->get_future();
    auto spawned = std::make_shared<std::atomic<int>>(0);
    auto held = gate.spawn();
    sw::set_pulse_spawn_for_testing(*driver, 2, [first_done, spawned, held](std::function<void()> body) {
        if (spawned->fetch_add(1) > 0) {
            return held(std::move(body));
        }
        return std::thread([body = std::move(body), first_done] {
            body();
            first_done->set_value();
        });
    });

    driver->pulse_guide(0, 2000);
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // the first dispatch, in the Dec stop-wait
    const int dec_starts = mount.start_count(2);
    gate.close();
    std::atomic<bool> done{false};
    std::thread second([&] {
        try {
            driver->pulse_guide(1, 500);
        } catch (const alpacacore::AlpacaException&) {  // NOLINT(bugprone-empty-catch): CHECKed through `done`
        }
        done = true;
    });
    const bool returned = wait_until([&] { return done.load(); }, 2s);
    const bool first_still_waiting = first_finished.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready;
    // Past the ramp: the first body wakes in its stop-wait and returns.
    const bool first_returned = run_clock_until(
        clock, [&] { return first_finished.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready; },
        std::chrono::milliseconds(5000));
    CHECK(returned);
    CHECK(first_still_waiting);
    CHECK(first_returned);
    CHECK(mount.start_count(2) == dec_starts);  // the superseded pulse sent Dec no start
    CHECK(driver->get_is_pulse_guiding());      // the second pulse's
    mount.hold_running(2, false);
    gate.release();
    CHECK(run_clock_until(
        clock, [&] { return done.load() && !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(10000)));
    second.join();
    CHECK(mount.start_count(2) == dec_starts + 1);  // the second pulse's own start
    mount.set_stop_ramp_ms(0);
    driver->set_connected(false);
}

// #2416: a slew start the slot refuses after its claim superseded a running pulse stops the pulse's axis. The
// superseded pulse sends nothing more, so no one else would: the Dec axis would run on at the guide rate.
TEST_CASE("SkyWatcher async - a refused slew start that superseded a pulse stops the pulse's axis (#2416)",
          "[skywatcher][async][pulseguide][motion-owner]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 20.0);
    driver->set_tracking(true);
    driver->pulse_guide(0, 3000);  // North: a Dec speed-mode nudge
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_running(2); }, std::chrono::milliseconds(5000)));
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // the pulse body, in its wait
    sw::set_slew_spawn_for_testing(*driver, [](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    require_alpaca_error(
        [&] { driver->slew_to_coordinates_async(std::fmod(driver->get_sidereal_time() - 2.0 + 24.0, 24.0), 40.0); },
        alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK_FALSE(mount.axis_running(2));
    sw::set_slew_spawn_for_testing(*driver, nullptr);
    driver->set_connected(false);
}

// #2503 (maintainer decision of 2026-11-22, as #2467 for SynScan and #2506 for ZWO): a PulseGuide on the axis a
// non-zero MoveAxis is driving is refused with InvalidOperation and changes nothing: no frame reaches the board,
// IsPulseGuiding stays false and the jog runs on. It is refused from the jog's claim, while its dispatch stop-waits
// the axis with the locks released (the "claim gap" leg: the axis reads running, so the MoveAxis parks there), not
// only once its flag is set. A pulse on the other axis is still accepted and leaves the jog running, and the refusal
// ends with the jog.
// Falsified by: skywatcher_telescope_driver.cpp pulse_guide(): dropping the jog refusal (every leg), or refusing on
// the jog's flag alone without jog_pending_ (the claim-gap leg).
TEST_CASE("SkyWatcher async - PulseGuide on the axis a MoveAxis is driving is refused and changes nothing (#2503)",
          "[skywatcher][async][pulseguide][motion-owner][goto-safety]") {
    const int axis = GENERATE(0, 1);
    const std::string when = GENERATE(as<std::string>{}, "jogging", "claim gap");
    CAPTURE(axis, when);
    const int channel = axis + 1;
    const int other_channel = 3 - channel;
    const int direction = axis == 0 ? 2 : 0;        // East on RA, North on Dec
    const int other_direction = axis == 0 ? 0 : 2;  // North on Dec, East on RA
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 45.0);

    int code = 0;
    const auto pulse = [&](int dir) {
        try {
            driver->pulse_guide(dir, 1000);
        } catch (const alpacacore::AlpacaException& ex) {
            code = ex.error_code();
        }
    };
    std::size_t sent_before = 0;
    if (when == "jogging") {
        driver->move_axis(axis, 1.0);
        REQUIRE(mount.axis_running(channel));
        sent_before = mount.motion_log().size();
        pulse(direction);
    } else {
        mount.hold_running(channel, true);  // the jog's dispatch stop-wait polls with the locks released
        std::atomic<bool> threw{false};
        std::atomic<bool> done{false};
        std::thread mover([&] {
            try {
                driver->move_axis(axis, 1.0);
            } catch (const alpacacore::AlpacaException&) {
                threw = true;
            }
            done = true;
        });
        REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));  // the jog, parked in its stop-wait
        sent_before = mount.motion_log().size();
        pulse(direction);
        const bool parked_nothing_sent = mount.motion_log().size() == sent_before;
        mount.hold_running(channel, false);
        const bool jog_returned = run_clock_until(clock, [&] { return done.load(); }, std::chrono::milliseconds(2000));
        mover.join();
        REQUIRE(jog_returned);
        CHECK(parked_nothing_sent);
        CHECK_FALSE(threw.load());  // the refused pulse did not take the jog's claim
        REQUIRE(mount.axis_running(channel));
        sent_before = mount.motion_log().size();
    }
    CHECK(code == alpacacore::AlpacaError::InvalidOperation);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    const int starts = mount.start_count(channel);
    const int stops = mount.stop_count(channel);
    const int other_starts = mount.start_count(other_channel);
    // Past the refused pulse's duration. Only the status poll waits on the clock, so step it directly.
    for (int i = 0; i < 6; ++i) {
        clock.advance(std::chrono::milliseconds(250));
        clock.wait_for_woken_settled(kRendezvous);
    }
    CHECK(mount.motion_log().size() == sent_before);  // nothing at all reached the board
    CHECK(mount.axis_running(channel));               // the jog still runs
    CHECK(driver->get_slewing());

    // The other axis is not refused, and its pulse leaves the jog alone.
    REQUIRE_NOTHROW(driver->pulse_guide(other_direction, 500));
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(10000)));
    CHECK(mount.start_count(other_channel) > other_starts);
    CHECK(mount.start_count(channel) == starts);
    CHECK(mount.stop_count(channel) == stops);
    CHECK(mount.axis_running(channel));

    // The refusal ends with the jog.
    driver->move_axis(axis, 0.0);
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_slewing(); }, std::chrono::milliseconds(5000)));
    REQUIRE_NOTHROW(driver->pulse_guide(direction, 500));
    CHECK(driver->get_is_pulse_guiding());
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(10000)));
    driver->set_connected(false);
}

// #2503: a jog that lands between a SlewToCoordinatesAsync's or FindHome's start and its body (the slot thread is
// held back) makes a one-axis claim that takes an axis from the slew claim, so slew_running() reads false while
// Slewing reads true and the body is still to dispatch. A pulse on the other axis there is refused with
// InvalidOperation and sends nothing: the body would otherwise dispatch both axes over the running pulse.
// Falsified by: skywatcher_telescope_driver.cpp pulse_guide(): dropping the own_slew_in_flight_locked() term from the
// slew refusal.
TEST_CASE(
    "SkyWatcher async - a jog between a GOTO's or FindHome's start and its body leaves PulseGuide refused (#2503)",
    "[skywatcher][async][pulseguide][motion-owner][goto-safety]") {
    const std::string op = GENERATE(as<std::string>{}, "goto", "home");
    CAPTURE(op);
    FakeSlotGate gate;  // declared before the driver, which joins the held slew thread
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 20.0);
    driver->set_tracking(true);
    gate.close();
    sw::set_slew_spawn_for_testing(*driver, gate.spawn());
    if (op == "goto") {
        driver->slew_to_coordinates_async(std::fmod(driver->get_sidereal_time() - 2.0 + 24.0, 24.0), 40.0);
    } else {
        driver->find_home();
    }
    driver->move_axis(0, 1.0);  // RA jog in the gap: initiator_mutex_ is free, the body is held
    CHECK(mount.axis_running(1));
    CHECK(driver->get_slewing());
    const std::size_t sent_before = mount.motion_log().size();
    const int dec_starts = mount.start_count(2);
    // Not a REQUIRE: the held slew thread must be released before the driver joins it.
    int code = 0;
    try {
        driver->pulse_guide(0, 1000);
    } catch (const alpacacore::AlpacaException& ex) {
        code = ex.error_code();
    }
    CHECK(code == alpacacore::AlpacaError::InvalidOperation);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(mount.motion_log().size() == sent_before);
    CHECK(mount.start_count(2) == dec_starts);
    driver->abort_slew();
    gate.release();
    sw::set_slew_spawn_for_testing(*driver, nullptr);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher slot - a FindHome held across a jog on the same connection still dispatches its home move",
          "[skywatcher][async][slot]") {
    FakeSlotGate gate;
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.set_stop_ramp_ms(0);
    mount.jump_axis_degrees(2, 1.0);
    driver->set_tracking(true);
    gate.close();
    sw::set_slew_spawn_for_testing(*driver, gate.spawn());
    driver->find_home();
    driver->move_axis(0, 1.0);  // a jog claims RA without replacing the homing slot
    const int targets = mount.frames_seen('S');
    gate.release();
    // The no-indexer home writes a target for each axis. No motion clock advancement is needed to see those writes.
    CHECK(mount.wait_for_frames('S', targets + 2, kRendezvous));

    driver->abort_slew();
    driver->set_connected(false);
}

// ── Wi-Fi discovery and the UDP transport's failure paths (#2889) ──────────────────────────────────────────────────

namespace {

sw::SkyWatcherDiscoveryTargets loopback_targets(const FakeSkyWatcherMount& mount, std::string ap_host,
                                                std::vector<std::string> broadcast) {
    sw::SkyWatcherDiscoveryTargets targets;
    targets.ap_host = std::move(ap_host);
    targets.port = mount.port();
    targets.broadcast = std::move(broadcast);
    return targets;
}

sw::ConnectionInfo udp_endpoint(const FakeSkyWatcherMount& mount, std::string host = "127.0.0.1") {
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Network;
    info.host = std::move(host);
    info.udp_port = mount.port();
    info.response_timeout_ms = 250;
    return info;
}

// Lowers the soft descriptor limit to zero for its scope, so every socket() fails with EMFILE. Nothing that needs a
// descriptor, a Catch2 assertion included, may run inside it.
class NoFreeDescriptors {
public:
    NoFreeDescriptors() {
        ok_ = ::getrlimit(RLIMIT_NOFILE, &saved_) == 0;
        if (ok_) {
            rlimit none = saved_;
            none.rlim_cur = 0;
            ok_ = ::setrlimit(RLIMIT_NOFILE, &none) == 0;
        }
    }
    ~NoFreeDescriptors() {
        if (ok_) ::setrlimit(RLIMIT_NOFILE, &saved_);
    }
    NoFreeDescriptors(const NoFreeDescriptors&) = delete;
    NoFreeDescriptors& operator=(const NoFreeDescriptors&) = delete;
    bool ok() const { return ok_; }

private:
    rlimit saved_{};
    bool ok_ = false;
};

}  // namespace

TEST_CASE("SkyWatcher Wi-Fi discovery - the AP address answers and its broadcast reply is not listed twice",
          "[skywatcher][async][discovery]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    const auto hosts = sw::discover_skywatcher_hosts(300, loopback_targets(mount, "127.0.0.1", {"127.0.0.1"}));
    REQUIRE(hosts.size() == 1);
    CHECK(hosts[0].host == "127.0.0.1");
    CHECK(hosts[0].udp_port == mount.port());
    CHECK(hosts[0].firmware_version == "3.58");
    CHECK(mount.frames_seen('e') == 2);  // the AP probe and the loopback broadcast
}

TEST_CASE("SkyWatcher Wi-Fi discovery - a broadcast responder is listed and an unusable address is skipped",
          "[skywatcher][async][discovery]") {
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro());
    REQUIRE(mount.ok());
    const auto hosts =
        sw::discover_skywatcher_hosts(300, loopback_targets(mount, "not-an-address", {"not-an-address", "127.0.0.1"}));
    REQUIRE(hosts.size() == 1);
    CHECK(hosts[0].host == "127.0.0.1");
    CHECK(hosts[0].firmware_version == "3.39");
    CHECK(mount.frames_seen('e') == 1);
}

TEST_CASE("SkyWatcher Wi-Fi discovery - a reply that is not a version reads as unknown, a refusal is no mount",
          "[skywatcher][async][discovery]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    SECTION("the AP probe") {
        mount.answer_next('e', "=1234\r");  // seven bytes on the wire, five hex digits once the frame ends are cut
        const auto hosts = sw::discover_skywatcher_hosts(300, loopback_targets(mount, "127.0.0.1", {}));
        REQUIRE(hosts.size() == 1);
        CHECK(hosts[0].firmware_version == "unknown");
    }
    SECTION("the broadcast") {
        mount.answer_next('e', "=1234\r");
        const auto hosts = sw::discover_skywatcher_hosts(300, loopback_targets(mount, "not-an-address", {"127.0.0.1"}));
        REQUIRE(hosts.size() == 1);
        CHECK(hosts[0].firmware_version == "unknown");
    }
    SECTION("a refusal to both") {
        mount.answer_next('e', "!0", 2);
        CHECK(sw::discover_skywatcher_hosts(300, loopback_targets(mount, "127.0.0.1", {"127.0.0.1"})).empty());
        CHECK(mount.frames_seen('e') == 2);
    }
}

TEST_CASE("SkyWatcher Wi-Fi discovery - no socket, no probe and no wait", "[skywatcher][async][discovery]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto targets = loopback_targets(mount, "127.0.0.1", {"127.0.0.1"});
    int waits = 0;
    targets.on_receive_wait = [&](bool) { ++waits; };
    std::vector<sw::SkyWatcherHostInfo> hosts;
    bool limited = false;
    {
        NoFreeDescriptors none;
        limited = none.ok();
        if (limited) hosts = sw::discover_skywatcher_hosts(300, targets);
    }
    REQUIRE(limited);
    CHECK(hosts.empty());
    CHECK(mount.frames_seen('e') == 0);
    CHECK(waits == 0);  // the broadcast window is not waited out with no socket
}

TEST_CASE("SkyWatcher Wi-Fi discovery - an AP address the socket may not send to is not waited on",
          "[skywatcher][async][discovery]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    // A datagram to the limited broadcast address without SO_BROADCAST is refused by sendto().
    auto targets = loopback_targets(mount, "255.255.255.255", {"127.0.0.1"});
    int ap_waits = 0;
    int broadcast_waits = 0;
    targets.on_receive_wait = [&](bool ap_probe) { ++(ap_probe ? ap_waits : broadcast_waits); };
    const auto hosts = sw::discover_skywatcher_hosts(300, targets);
    REQUIRE(hosts.size() == 1);
    CHECK(hosts[0].host == "127.0.0.1");
    CHECK(ap_waits == 0);  // no reply wait for a probe that never left
    CHECK(broadcast_waits > 0);
}

TEST_CASE("SkyWatcher Wi-Fi discovery - the resolver falls back to Wi-Fi when no serial port answers",
          "[skywatcher][async][discovery]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    alpacacore::test::FakeUsbSerialTree tree;  // no serial port at all
    std::string message;
    SECTION("the mount found is the one connected") {
        const auto info = sw::resolve_skywatcher_auto(0, tree.roots(), loopback_targets(mount, "127.0.0.1", {}));
        CHECK(info.type == sw::ConnectionType::Network);
        CHECK(info.host == "127.0.0.1");
        CHECK(info.udp_port == mount.port());
    }
    SECTION("an index past the mounts found") {
        CHECK(alpacacore::test::error_code_of(
                  [&] { sw::resolve_skywatcher_auto(1, tree.roots(), loopback_targets(mount, "127.0.0.1", {})); },
                  &message) != 0);
        CHECK(message == "Mount index 1 out of range (found 1 mount(s))");
    }
    SECTION("nothing answers") {
        CHECK(alpacacore::test::error_code_of(
                  [&] { sw::resolve_skywatcher_auto(0, tree.roots(), loopback_targets(mount, "not-an-address", {})); },
                  &message) != 0);
        CHECK(message.find("No Sky-Watcher motor controller found") == 0);
    }
}

TEST_CASE("SkyWatcher auto factory - Connect discovers mounts using the requested index", "[skywatcher][discovery]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    alpacacore::test::FakeUsbSerialTree tree;
    auto driver = sw::create_skywatcher_telescope_auto(0, 1, {}, {}, {}, {}, sw::DecAxisSenseSetting::Auto, {},
                                                       tree.roots(), loopback_targets(mount, "127.0.0.1", {}));
    CHECK(mount.frames_seen('e') == 0);
    std::string message;
    REQUIRE(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) != 0);
    CHECK(message.find("Mount index 1 out of range (found 1 mount(s))") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("SkyWatcher UDP - a Wi-Fi connect names why it failed", "[skywatcher][async][udp]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    sw::SkyWatcherProtocolWrapper proto;
    SECTION("a host name is resolved") {
        REQUIRE(proto.connect(udp_endpoint(mount, "localhost")));
        CHECK(proto.get_motor_board_version() == "3.58");
    }
    SECTION("a host name that does not resolve") {
        CHECK_FALSE(proto.connect(udp_endpoint(mount, "skywatcher.invalid")));
        CHECK(proto.connect_failure() == "the host name could not be resolved");
    }
    SECTION("a broadcast address cannot be connected") {
        CHECK_FALSE(proto.connect(udp_endpoint(mount, "255.255.255.255")));
        CHECK(proto.connect_failure().find("the network address is unreachable (") == 0);
    }
    SECTION("a refused handshake") {
        mount.answer_next('e', "!0");
        CHECK_FALSE(proto.connect(udp_endpoint(mount)));
        CHECK(proto.connect_failure() == "the mount did not reply to the handshake");
    }
    SECTION("no socket") {
        bool connected = true;
        bool limited = false;
        {
            NoFreeDescriptors none;
            limited = none.ok();
            if (limited) connected = proto.connect(udp_endpoint(mount));
        }
        REQUIRE(limited);
        CHECK_FALSE(connected);
        CHECK(proto.connect_failure().find("no network socket could be created (") == 0);
    }
    proto.disconnect();
}

TEST_CASE("SkyWatcher UDP - a refusal after a timeout, a wrong-shape or an empty datagram is not the reply",
          "[skywatcher][async][udp]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    sw::SkyWatcherProtocolWrapper proto;
    REQUIRE(proto.connect(udp_endpoint(mount)));
    mount.set_counts(1, 0x812345);
    const int j_frames = mount.frames_seen('j');
    SECTION("a refusal straight after a timeout is the timed-out command's, and is retransmitted") {
        mount.set_silent(true);
        require_alpaca_error([&] { (void)proto.inquire_position(2); }, alpacacore::AlpacaError::DriverException);
        mount.set_silent(false);
        const int after_timeout = mount.frames_seen('j');
        mount.answer_next('j', "!3");
        CHECK(proto.inquire_position(1) == 0x812345);
        CHECK(mount.frames_seen('j') == after_timeout + 2);
    }
    SECTION("an OK reply of the wrong length waits out the attempt and retransmits") {
        mount.answer_next('j', "=00");
        CHECK(proto.inquire_position(1) == 0x812345);
        CHECK(mount.frames_seen('j') == j_frames + 2);
    }
    SECTION("an empty datagram is skipped") {
        mount.send_empty_datagram_first();
        CHECK(proto.inquire_position(1) == 0x812345);
        CHECK(mount.frames_seen('j') == j_frames + 1);
    }
    proto.disconnect();
}

TEST_CASE("SkyWatcher UDP - a send the kernel refuses rebuilds a stale socket and fails on any other error",
          "[skywatcher][async][udp]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    // The errno the next send fails with, once; 0 sends. probe_only fails only the ":e1" resync probe.
    std::atomic<int> fail_with{0};
    std::atomic<bool> probe_only{false};
    auto send = [&](int fd, const char* data, std::size_t n) -> std::ptrdiff_t {
        const bool probe = std::string_view(data, n) == ":e1\r";
        if (fail_with.load() != 0 && (!probe_only.load() || probe)) {
            errno = fail_with.exchange(0);
            return -1;
        }
        return ::send(fd, data, n, MSG_NOSIGNAL);
    };
    sw::SkyWatcherProtocolWrapper proto{{}, {}, send};
    std::string message;
    SECTION("a stale socket is rebuilt against the host name and the frame resent") {
        REQUIRE(proto.connect(udp_endpoint(mount, "localhost")));
        mount.set_counts(1, 0x812345);
        const int j_frames = mount.frames_seen('j');
        fail_with = ENETUNREACH;
        CHECK(proto.inquire_position(1) == 0x812345);
        CHECK(mount.frames_seen('j') == j_frames + 1);
        CHECK(proto.is_connected());
    }
    SECTION("an error that says nothing about the socket fails the command and keeps the link") {
        REQUIRE(proto.connect(udp_endpoint(mount)));
        fail_with = EPERM;
        CHECK(alpacacore::test::error_code_of([&] { (void)proto.inquire_position(1); }, &message) ==
              alpacacore::AlpacaError::DriverException);
        CHECK(message == "UDP send failed: " + alpacacore::util::errno_string(EPERM));
        CHECK(proto.is_connected());
    }
    SECTION("an unusable socket loses the link") {
        REQUIRE(proto.connect(udp_endpoint(mount)));
        fail_with = ENOTCONN;
        CHECK(alpacacore::test::error_code_of([&] { (void)proto.inquire_position(1); }, &message) ==
              alpacacore::AlpacaError::NotConnected);
        CHECK(message.find("network link to the motor controller lost") != std::string::npos);
        CHECK_FALSE(proto.is_connected());
    }
    SECTION("an unusable socket during the handshake is a refused connect") {
        fail_with = ENOTCONN;
        CHECK_FALSE(proto.connect(udp_endpoint(mount)));
        CHECK(proto.connect_failure() == "the mount did not reply to the handshake");
        CHECK(mount.frames_seen('e') == 0);
    }
    SECTION("a resync probe that cannot be sent burns its attempt") {
        REQUIRE(proto.connect(udp_endpoint(mount)));
        mount.set_counts(1, 0x812345);
        mount.set_silent(true);
        require_alpaca_error([&] { (void)proto.inquire_position(1); }, alpacacore::AlpacaError::DriverException);
        mount.set_silent(false);
        const int e_frames = mount.frames_seen('e');
        probe_only = true;
        fail_with = EPERM;
        CHECK(proto.inquire_position(1) == 0x812345);
        CHECK(fail_with.load() == 0);
        CHECK(mount.frames_seen('e') == e_frames + 1);  // the second attempt's probe
    }
    proto.disconnect();
}

TEST_CASE("SkyWatcher UDP - a reply wait that runs out on a stray datagram retransmits after a settle and resync",
          "[skywatcher][async][udp]") {
    // The UDP waits run on the seam's clock: the empty datagram that comes first uses up the whole reply wait, and
    // the retransmission settles first. The first blocking read of that settle gets a stray datagram from the seam
    // (the non-blocking drain before it may already have taken the late reply), and the settle absorbs it.
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    std::atomic<int> skew_ms{0};
    std::atomic<bool> armed{false};
    std::atomic<bool> stray{false};
    sw::SkyWatcherOsCalls os;
    os.now = [&] { return std::chrono::steady_clock::now() + std::chrono::milliseconds(skew_ms.load()); };
    os.recv = [&](int fd, char* buf, std::size_t len, int flags) -> std::ptrdiff_t {
        if (flags == 0 && stray.exchange(false)) {
            const std::string_view late = "=452381\r";
            std::copy(late.begin(), late.end(), buf);
            return static_cast<std::ptrdiff_t>(late.size());
        }
        const auto n = ::recv(fd, buf, len, flags);
        if (n == 0 && armed.exchange(false)) {
            skew_ms += 10000;
            stray = true;
        }
        return n;
    };
    sw::SkyWatcherProtocolWrapper proto{{}, {}, {}, os};
    REQUIRE(proto.connect(udp_endpoint(mount)));
    mount.set_counts(1, 0x812345);
    const int j_frames = mount.frames_seen('j');
    const int e_frames = mount.frames_seen('e');
    mount.send_empty_datagram_first();
    armed = true;
    CHECK(proto.inquire_position(1) == 0x812345);
    CHECK_FALSE(armed.load());
    CHECK_FALSE(stray.load());
    CHECK(mount.frames_seen('j') == j_frames + 2);  // retransmitted once
    CHECK(mount.frames_seen('e') == e_frames + 1);  // after a resync probe
    CHECK_FALSE(proto.link_faulted());
    proto.disconnect();
}

TEST_CASE("SkyWatcher async - SyncToTarget and the synchronous SlewToTarget use the target pair",
          "[skywatcher][async]") {
    FakeTaskClock clock;  // the mount runs on it; the driver stays on the wall clock
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    driver->set_tracking(true);
    const double ra = std::fmod(driver->get_sidereal_time() - 2.0 + 24.0, 24.0);
    driver->set_target_right_ascension(ra);
    driver->set_target_declination(40.0);
    driver->sync_to_target();
    CHECK(std::abs(driver->get_declination() - 40.0) < 0.01);
    CHECK(mount.frames_seen('E') >= 1);

    driver->set_target_declination(45.0);
    std::atomic<bool> returned{false};
    std::atomic<int> code{-2};
    std::thread slewer([&] {
        code = alpacacore::test::worker_code_of([&] { driver->slew_to_target(); });
        returned = true;
    });
    const bool landed = pump_until(clock, mount, [&] { return returned.load(); }, std::chrono::seconds(30));
    if (!landed) driver->abort_slew();
    slewer.join();
    REQUIRE(landed);
    CHECK(code.load() == 0);
    CHECK_FALSE(driver->get_slewing());
    CHECK(std::abs(driver->get_declination() - 45.0) < 0.05);
    driver->set_connected(false);
}

// Hold the worker until AbortSlew returns. Its cancellation must prevent either command from sending a GOTO.
TEST_CASE("SkyWatcher slot - a Park body cancelled before it starts sends no goto", "[skywatcher][async][slot]") {
    FakeSlotGate gate;
    std::promise<void> finished;
    auto done = finished.get_future();
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);  // FindHome goes to the power-on index.
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 20.0);
    gate.close();
    sw::set_slew_spawn_for_testing(*driver, [&](std::function<void()> body) {
        return gate.spawn()([&, body = std::move(body)] {
            body();
            finished.set_value();
        });
    });
    SECTION("Park") { driver->park(); }
    SECTION("FindHome") { driver->find_home(); }
    driver->abort_slew();
    const std::size_t sent = mount.motion_log().size();
    gate.release();
    const bool returned = done.wait_for(kRendezvous) == std::future_status::ready;
    const auto log = mount.motion_log();
    CHECK(std::none_of(log.begin() + static_cast<std::ptrdiff_t>(sent), log.end(), [](const std::string& frame) {
        return frame.rfind(":S", 0) == 0 || frame.rfind(":G", 0) == 0;
    }));
    CHECK(returned);
    CHECK_FALSE(driver->get_at_home());
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

// #2889 (#2942): a Disconnect that runs while an async Connect's task has not started yet records itself against
// the connect and returns; the connect task then finds it and stays down, sending nothing.
TEST_CASE("SkyWatcher slot - a Disconnect before the async Connect task runs keeps the mount down",
          "[skywatcher][async][slot]") {
    FakeSlotGate gate;
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 51.477833, -0.0015, 42.0, {}, {}, clock);
    gate.close();
    sw::set_connection_spawn_for_testing(*driver, gate.spawn());
    driver->connect();
    REQUIRE(driver->get_connecting());
    driver->set_connected(false);  // the connect task is held before it starts
    gate.release();
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }, 5s));
    CHECK_FALSE(driver->get_connected());
    CHECK(mount.frames_seen() == 0);
}

// #2889 (#2942): a Disconnect while a Park's goto runs cancels the Park body, which stops both axes with ":L"
// before the disconnect's own ":K" pair (stop_axes_if_cancelled_locked()): the link is still up when it ends.
TEST_CASE("SkyWatcher slot - a Disconnect during a Park stops both axes from the cancelled body",
          "[skywatcher][async][slot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(1, 30.0);
    mount.jump_axis_degrees(2, 20.0);
    driver->park();
    REQUIRE(run_clock_until(clock, [&] { return mount.axis_running(1) && mount.axis_running(2); }, 10s));
    const int instant_stops = mount.frames_seen('L');
    driver->set_connected(false);
    CHECK(mount.frames_seen('L') == instant_stops + 2);
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
}

// #2889 (#2942): a pulse superseded by a newer pulse on its axis before its body ran sends nothing; only the newer
// pulse dispatches. Both bodies are held at their thread start, then run in either order.
TEST_CASE("SkyWatcher slot - a pulse superseded before its body runs dispatches nothing",
          "[skywatcher][async][slot][pulse]") {
    FakeSlotGate gate;
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    gate.close();
    sw::set_pulse_spawn_for_testing(*driver, 2, gate.spawn());
    const std::size_t sent = mount.motion_log().size();
    const int starts = mount.frames_seen('J');
    driver->pulse_guide(0, 2000);  // North: Dec
    driver->pulse_guide(0, 2000);  // supersedes the first before either body has run
    gate.release();
    REQUIRE(mount.wait_for_frames('J', starts + 1, std::chrono::seconds(5)));
    driver->set_connected(false);  // joins both bodies
    const auto log = mount.motion_log();
    CHECK(std::count_if(log.begin() + static_cast<std::ptrdiff_t>(sent), log.end(),
                        [](const std::string& frame) { return frame.rfind(":J2", 0) == 0; }) == 1);
}

// #2889: the rate-applied check after a live RightAscensionRate write samples the RA position twice. A sample the
// board refuses ends the check with a warning, and nothing is resent.
TEST_CASE("SkyWatcher async - a rate-applied check that cannot read the position gives up and says so",
          "[skywatcher][async]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    sw::set_status_poll_paused_for_testing(*driver, true);  // the check's reads are the only ':j' traffic
    driver->set_tracking(true);
    REQUIRE(mount.axis_running(1));
    std::atomic<bool> gave_up{false};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn &&
                message.find("Rate-applied check on axis 1 could not read position: ") == 0) {
                gave_up = true;
            }
        });
    driver->set_right_ascension_rate(0.5);  // a live ':I' on the tracking axis, checked in the background
    const int period_writes = mount.frames_seen('I');
    mount.answer_next('j', "!0", 100);
    REQUIRE(run_clock_until(clock, [&] { return gave_up.load(); }, std::chrono::seconds(5)));
    mount.answer_next('j', "!0", 0);
    CHECK(mount.frames_seen('I') == period_writes);
    driver->set_connected(false);
}

// #2889: FindHome while homing, or at home, and Park while parking, or parked, are the documented no-ops: nothing is
// sent and the operation in flight is not restarted.
TEST_CASE("SkyWatcher async - a second FindHome or Park changes nothing", "[skywatcher][async]") {
    FakeTaskClock clock;  // the mount runs on it; the driver stays on the wall clock
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro(), clock);  // no index sensor: FindHome is a goto
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount);
    mount.jump_axis_degrees(2, 30.0);
    const auto sent_after = [&](std::size_t from) { return mount.motion_log().size() - from; };
    SECTION("FindHome") {
        driver->find_home();
        // The goto is dispatched (the fake's axis moves only on its clock, so it is still in flight).
        REQUIRE(wait_until([&] { return mount.axis_in_goto(2) && mount.axis_running(2); }));
        std::size_t sent = mount.motion_log().size();
        driver->find_home();  // while homing
        CHECK(sent_after(sent) == 0);
        REQUIRE(pump_until(clock, mount, [&] { return !driver->get_slewing(); }, std::chrono::seconds(30)));
        REQUIRE(driver->get_at_home());
        sent = mount.motion_log().size();
        driver->find_home();  // at home
        CHECK(sent_after(sent) == 0);
        CHECK_FALSE(driver->get_slewing());
    }
    SECTION("Park") {
        driver->park();
        REQUIRE(wait_until([&] { return mount.axis_in_goto(2) && mount.axis_running(2); }));
        std::size_t sent = mount.motion_log().size();
        driver->park();  // while parking
        CHECK(sent_after(sent) == 0);
        REQUIRE(pump_until(clock, mount, [&] { return driver->get_at_park(); }, std::chrono::seconds(30)));
        sent = mount.motion_log().size();
        driver->park();  // parked
        CHECK(sent_after(sent) == 0);
        CHECK(driver->get_at_park());
    }
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher duty - a short Dec pulse releases its claim before the burst stop is due",
          "[skywatcher][async][duty]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);
    driver->set_declination_rate(0.2);  // roughly 2.2 seconds on, followed by a rest until 3 seconds
    REQUIRE(wait_until([&] { return mount.axis_running(2); }, kRendezvous));
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));
    driver->pulse_guide(0, 100);
    REQUIRE(clock.wait_for_waiters(kPollerWaiter + 2, kRendezvous));
    REQUIRE(run_clock_until(clock, [&] { return !driver->get_is_pulse_guiding(); }, 500ms));
    const int stops_after_pulse = mount.stop_count(2);
    REQUIRE(advance_through(clock, 2400ms));
    CHECK(mount.stop_count(2) == stops_after_pulse + 1);
    CHECK_FALSE(mount.axis_running(2));
    driver->set_declination_rate(0.0);
    driver->set_connected(false);
}

// #3306: a jog on RA ends the GOTO's flags, and the 8 s slew window hides it only until it closes.
TEST_CASE("SkyWatcher async - after a jog, a pulse on the axis the GOTO still drives is refused (#3306)",
          "[skywatcher][async][pulseguide][motion-owner][goto-safety]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 20.0);
    driver->set_tracking(true);
    driver->slew_to_coordinates_async(std::fmod(driver->get_sidereal_time() - 2.0 + 24.0, 24.0), 10.0);
    REQUIRE(run_clock_until(
        clock, [&] { return mount.axis_running(1) && mount.axis_running(2); }, std::chrono::milliseconds(5000)));
    auto jog = std::async(std::launch::async, [&] { driver->move_axis(0, 1.0); });
    REQUIRE(run_clock_until(
        clock, [&] { return jog.wait_for(std::chrono::seconds(0)) == std::future_status::ready; },
        std::chrono::milliseconds(5000)));
    REQUIRE_NOTHROW(jog.get());
    for (int i = 0; i < 36; ++i) {  // 9 s: past the slew window
        clock.advance(std::chrono::milliseconds(250));
        clock.wait_for_woken_settled(kRendezvous);
    }
    REQUIRE(mount.axis_running(2));  // the GOTO still drives Dec
    const int stops = mount.stop_count(2);
    SECTION("the pulse") {
        int code = 0;
        try {
            driver->pulse_guide(0, 1000);
        } catch (const alpacacore::AlpacaException& ex) {
            code = ex.error_code();
        }
        CHECK(code == alpacacore::AlpacaError::InvalidOperation);
        CHECK(mount.stop_count(2) == stops);
        CHECK(mount.axis_running(2));
    }
    SECTION("the end of the jog") {
        driver->move_axis(0, 0.0);
        for (int i = 0; i < 8; ++i) {
            clock.advance(std::chrono::milliseconds(250));
            clock.wait_for_woken_settled(kRendezvous);
        }
        CAPTURE(driver->get_slewing(), mount.axis_running(2));
        CHECK(mount.stop_count(2) > stops);
        CHECK_FALSE(mount.axis_running(2));
    }
    driver->abort_slew();
    driver->set_connected(false);
}

// #3306: the MoveAxis cap of a jog that took RA from a goto also stops Dec, which the goto still drives, and so does
// the stop of a jog whose cap cannot start: neither may leave Dec moving with nothing owning it.
TEST_CASE("SkyWatcher async - the cap of a jog that took RA from a goto also stops Dec (#3306)",
          "[skywatcher][async][moveaxis][motion-owner][goto-safety][motion-limits]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    const bool refused = GENERATE(false, true);
    CAPTURE(refused);
    if (refused) {
        sw::set_move_axis_cap_spawn_for_testing(*driver, [](const std::function<void()>&) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    } else {
        driver->set_move_axis_time_limit(std::chrono::seconds(12));
    }
    mount.jump_axis_degrees(2, 20.0);
    driver->set_tracking(true);
    driver->slew_to_coordinates_async(std::fmod(driver->get_sidereal_time() - 2.0 + 24.0, 24.0), 10.0);
    REQUIRE(run_clock_until(
        clock, [&] { return mount.axis_running(1) && mount.axis_running(2); }, std::chrono::milliseconds(5000)));
    int stops = mount.stop_count(2);
    auto jog = std::async(std::launch::async,
                          [&] { return alpacacore::test::error_code_of([&] { driver->move_axis(0, 1.0); }); });
    REQUIRE(run_clock_until(
        clock, [&] { return jog.wait_for(std::chrono::seconds(0)) == std::future_status::ready; },
        std::chrono::milliseconds(5000)));
    if (refused) {
        CHECK(jog.get() == alpacacore::AlpacaError::DriverException);
    } else {
        REQUIRE(jog.get() == 0);
        for (int i = 0; i < 36; ++i) {  // 9 s: past the slew window, the cap 3 s away
            clock.advance(std::chrono::milliseconds(250));
            clock.wait_for_woken_settled(kRendezvous);
        }
        REQUIRE(mount.axis_running(2));  // the goto still drives Dec
        stops = mount.stop_count(2);
        // The cap at 12 s, its stop after it: read the board as Dec's stop count rises, before tracking restarts.
        run_clock_until(clock, [&] { return mount.stop_count(2) > stops; }, std::chrono::milliseconds(5000));
    }
    CHECK(mount.stop_count(2) > stops);
    CHECK_FALSE(mount.axis_running(2));
    driver->abort_slew();
    driver->set_connected(false);
}

// #3306: the refusal lasts only while the goto drives that axis. Once the board reports it at rest, a pulse there is
// accepted beside the jog (#2503).
TEST_CASE("SkyWatcher async - after a jog, a pulse is accepted once the goto on the other axis is done (#3306)",
          "[skywatcher][async][pulseguide][motion-owner][goto-safety]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    mount.jump_axis_degrees(2, 20.0);
    driver->set_tracking(true);
    driver->slew_to_coordinates_async(std::fmod(driver->get_sidereal_time() - 2.0 + 24.0, 24.0), 10.0);
    REQUIRE(run_clock_until(
        clock, [&] { return mount.axis_running(1) && mount.axis_running(2); }, std::chrono::milliseconds(5000)));
    auto jog = std::async(std::launch::async, [&] { driver->move_axis(0, 1.0); });
    REQUIRE(run_clock_until(
        clock, [&] { return jog.wait_for(std::chrono::seconds(0)) == std::future_status::ready; },
        std::chrono::milliseconds(5000)));
    REQUIRE_NOTHROW(jog.get());
    REQUIRE(alpacacore::test::error_code_of([&] { driver->pulse_guide(0, 1000); }) ==
            alpacacore::AlpacaError::InvalidOperation);
    // The goto lands its Dec axis; the jog runs on well inside its 60 s cap.
    REQUIRE(run_clock_until(clock, [&] { return !mount.axis_running(2); }, std::chrono::seconds(40)));
    for (int i = 0; i < 8; ++i) {  // 2 s: a poll sampled after the landing
        clock.advance(std::chrono::milliseconds(250));
        clock.wait_for_woken_settled(kRendezvous);
    }
    REQUIRE(mount.axis_running(1));
    CHECK_NOTHROW(driver->pulse_guide(0, 1000));
    CHECK(driver->get_is_pulse_guiding());
    driver->abort_slew();
    driver->set_connected(false);
}

// #3306: the same for FindHome. A pulse on Dec after a jog took RA is refused and sends Dec nothing. On the fake this
// holds on main too. The jog ends the home sensor search and stops Dec (#3903), and its leftover record refuses the
// pulse until a poll reads Dec at rest.
TEST_CASE("SkyWatcher async - after a jog takes RA from FindHome, a pulse on Dec is refused (#3306)",
          "[skywatcher][async][pulseguide][motion-owner][goto-safety]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    mount.set_home_index_degrees(1, 30.0);
    mount.set_home_index_degrees(2, 30.0);
    auto driver = connected_driver(mount, clock);
    driver->find_home();
    REQUIRE(run_clock_until(
        clock, [&] { return mount.axis_running(1) && mount.axis_running(2); }, std::chrono::milliseconds(5000)));
    auto jog = std::async(std::launch::async, [&] { driver->move_axis(0, 1.0); });
    REQUIRE(run_clock_until(
        clock, [&] { return jog.wait_for(std::chrono::seconds(0)) == std::future_status::ready; },
        std::chrono::milliseconds(5000)));
    REQUIRE_NOTHROW(jog.get());
    const int stops = mount.stop_count(2);
    CHECK(alpacacore::test::error_code_of([&] { driver->pulse_guide(0, 1000); }) ==
          alpacacore::AlpacaError::InvalidOperation);
    CHECK(mount.stop_count(2) == stops);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->abort_slew();
    driver->set_connected(false);
}

namespace {

// A tracking mount with a goto under way on both axes, two hours west of the meridian, on the fake clock (#3903).
struct GotoRig {
    explicit GotoRig(const FakeMountProfile& profile = FakeMountProfile::wave_100i(),
                     const alpacacore::util::MotionLimits& limits = {})
        : mount(profile, clock) {
        REQUIRE(mount.ok());
        driver = sw::create_skywatcher_telescope(0, endpoint(mount), 51.477833, -0.0015, 42.0, {}, limits, clock);
        driver->set_connected(true);
        // The status poll waits on the clock before anything else does. step() accepts any waiter, so a first poll that
        // was still on the wire let a goto body stand in for it, and the clock ran on with no poll.
        REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));
        mount.jump_axis_degrees(2, 20.0);
        call([&] { driver->set_tracking(true); });
    }
    // A failed REQUIRE leaves the driver in motion. Its destructor joins bodies that may sleep on this clock, so the
    // clock runs on until the driver is gone, or the test process hangs.
    ~GotoRig() {
        try {
            const auto gone = std::async(std::launch::async, [this] { driver.reset(); });
            clock.drain_until([&] { return gone.wait_for(0s) == std::future_status::ready; }, kClockStep, 20s);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "~GotoRig: %s\n", e.what());
        }
    }
    GotoRig(const GotoRig&) = delete;
    GotoRig& operator=(const GotoRig&) = delete;
    void start_goto() {
        target_ra = std::fmod(driver->get_sidereal_time() - 2.0 + 24.0, 24.0);
        driver->slew_to_coordinates_async(target_ra, kTargetDec);
    }
    void start_goto_under_way() {
        start_goto();
        REQUIRE(until([&] { return mount.axis_in_goto(1) && mount.axis_in_goto(2); }));
        run_for(500ms);
    }
    // One step of 50 ms of virtual time, once every woken thread has parked again.
    void step() {
        REQUIRE(clock.wait_for_waiters(kPollerWaiter, kRendezvous));
        clock.advance(kClockStep);
        clock.wait_for_woken_settled(kRendezvous);
    }
    // Steps until `done`, for at most `limit` of virtual time. The body of an operation starts on its own thread, and
    // on a loaded machine the clock can spend the limit before that thread first waits on it. A limit that ran out
    // therefore counts once more, after a second of real time in which the clock stands still.
    bool until(const std::function<bool()>& done, std::chrono::milliseconds limit = 60s) {
        for (int round = 0; round < 2; ++round) {
            for (auto spent = 0ms; spent < limit; spent += kClockStep) {
                if (done()) return true;
                step();
            }
            if (round == 0 && wait_until(done, 1s)) return true;
        }
        return done();
    }
    void run_for(std::chrono::milliseconds total) {
        for (auto spent = 0ms; spent < total; spent += kClockStep) step();
    }
    // Steps the clock until `result` is ready, also when a failed REQUIRE unwinds the case: the destructor of the
    // future joins a driver call that waits on this clock, and hung the test process. Declare it after the future.
    struct Drain {
        FakeTaskClock& clock;
        const std::future<int>& result;
        ~Drain() {
            try {
                clock.drain_until([&] { return !result.valid() || result.wait_for(0s) == std::future_status::ready; },
                                  kClockStep, 20s);
            } catch (const std::exception& e) {
                std::fprintf(stderr, "GotoRig::Drain: %s\n", e.what());
            }
        }
    };
    // Runs a driver call that may wait on the clock, and returns its Alpaca error code (0 for none).
    int call(const std::function<void()>& fn) {
        auto done = async_on_clock(clock, [&] { return alpacacore::test::worker_code_of(fn); });
        const Drain drain{clock, done};
        REQUIRE(until([&] { return done.wait_for(0s) == std::future_status::ready; }));
        return done.get();
    }
    int jog(int axis, double rate) {
        return call([&, axis, rate] { driver->move_axis(axis, rate); });
    }
    bool slewing_raises() {
        return alpacacore::test::error_code_of([&] { static_cast<void>(driver->get_slewing()); }) != 0;
    }
    bool on_target() {
        return std::abs(driver->get_declination() - kTargetDec) < 0.01 &&
               std::abs(driver->get_right_ascension() - target_ra) < 0.01;
    }
    bool ra_tracks() { return mount.axis_running(1) && !mount.axis_in_goto(1); }
    // The rate of an axis over `window`, in degrees per second.
    double axis_rate(int channel, std::chrono::milliseconds window) {
        const double before = mount.physical_degrees(channel);
        run_for(window);
        return (mount.physical_degrees(channel) - before) / std::chrono::duration<double>(window).count();
    }
    // RA turns forward at about the sidereal rate (0.00418 deg/s; the lunar rate is 3.5 % less).
    bool ra_turns_at_the_drive_rate() { return std::abs(axis_rate(1, 10s) - 0.00418) < 0.0004; }

    static constexpr double kTargetDec = 40.0;
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;  // last: destroyed before the board it talks to
    double target_ra = 0.0;
};

// A motion limit that no case here reaches: it only makes the driver run its guard.
alpacacore::util::MotionLimits far_floor() {
    alpacacore::util::MotionLimits limits;
    limits.min_altitude_deg = -80.0;
    return limits;
}

FakeMountProfile goto_profile(int index) {
    if (index == 0) return FakeMountProfile::wave_100i();
    return index == 1 ? FakeMountProfile::eqm35_pro() : FakeMountProfile::eq_al55i();
}

}  // namespace

// #3903: the end of the jog read as the landing, and the driver slewed on to the target the client had left. A Dec jog
// also took the restart of the RA drive away with the goto, so its end puts the drive back.
TEST_CASE("SkyWatcher async - a GoTo that a MoveAxis ended does not resume after the stop (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    GotoRig rig;
    rig.start_goto_under_way();
    const int targets = rig.mount.frames_seen('S');
    rig.mount.set_stop_ramp_ms(1000);  // the goto's body wakes while the jog waits for its axis
    REQUIRE(rig.jog(axis, 1.0) == 0);
    CHECK(rig.mount.axis_in_goto(2 - axis));  // the jog takes its own axis alone (#3306)
    rig.run_for(2s);
    REQUIRE(rig.mount.axis_running(axis + 1));
    CHECK(rig.driver->get_slewing());
    REQUIRE(rig.jog(axis, 0.0) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    rig.run_for(15s);
    CHECK(rig.mount.frames_seen('S') == targets);
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK_FALSE(rig.driver->get_slewing());
    // The next goto is a new one: it runs to its target.
    rig.start_goto_under_way();
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }));
    CHECK(rig.on_target());
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

// #3903: a short goto lands ahead of the sky and is held at rest until the sky is there. A jog in that hold ends the
// goto too, and no tracking restart follows it into the jog.
TEST_CASE("SkyWatcher async - a MoveAxis in the hold after a landing keeps its axis (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    GotoRig rig{FakeMountProfile::eqm35_pro()};
    rig.driver->slew_to_coordinates_async(rig.driver->get_right_ascension(), rig.driver->get_declination() - 1.0);
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(2); }));
    REQUIRE(rig.until([&] { return !rig.mount.axis_in_goto(1) && !rig.mount.axis_in_goto(2); }));
    rig.run_for(500ms);  // past the landing settle
    REQUIRE(rig.driver->get_slewing());
    REQUIRE_FALSE(rig.mount.axis_running(1));  // in the hold: tracking not restarted yet
    const int starts = rig.mount.start_count(1);
    REQUIRE(rig.jog(0, 1.0) == 0);
    rig.run_for(3s);
    CHECK(rig.mount.start_count(1) == starts + 1);  // the jog's own start
    REQUIRE(rig.jog(0, 0.0) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing() && rig.ra_tracks(); }, 5s));
    rig.driver->set_connected(false);
}

// #3903: the same when the MoveAxis time limit ends the jog. It restores no tracking, and RA stands still.
TEST_CASE("SkyWatcher async - a GoTo that a MoveAxis ended does not resume after the time limit (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    rig.start_goto_under_way();
    const int targets = rig.mount.frames_seen('S');
    REQUIRE(rig.jog(axis, 1.0) == 0);
    REQUIRE(rig.until([&] { return rig.slewing_raises(); }, 15s));
    rig.run_for(15s);
    CHECK(rig.mount.frames_seen('S') == targets);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// #3903: the jog arrives between the goto's start and its body, which then has nothing to send. In the second section
// the operation slot is full of held bodies, so the goto has no body yet for the jog to cancel. RA still tracks then,
// and the end of a Dec jog stops it as the other axis of the goto, so it has to start again.
TEST_CASE("SkyWatcher async - a GoTo that a MoveAxis ended before its body ran is never sent (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    alpacacore::test::Latch bodies;  // before the driver, which joins the held bodies
    GotoRig rig;
    sw::set_slew_spawn_for_testing(*rig.driver, [&](std::function<void()> run) {
        return std::thread([&bodies, run = std::move(run)] {
            bodies.block();
            run();
        });
    });
    const int targets = rig.mount.frames_seen('S');
    std::future<int> waiting;
    const GotoRig::Drain drain{rig.clock, waiting};
    SECTION("the body is held") { rig.start_goto(); }
    SECTION("the goto waits for a place in the slot") {
        for (std::size_t i = 0; i <= alpacacore::util::AsyncOperation::kMaxStaleBodies; ++i) rig.start_goto();
        waiting =
            std::async(std::launch::async, [&] { return alpacacore::test::worker_code_of([&] { rig.start_goto(); }); });
        REQUIRE(rig.clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));
    }
    rig.mount.set_stop_ramp_ms(0);
    rig.driver->move_axis(axis, 1.0);
    bodies.release();
    if (waiting.valid()) REQUIRE(waiting.get() == 0);
    rig.run_for(3s);
    CHECK(rig.mount.frames_seen('S') == targets);
    CHECK(rig.mount.axis_running(axis + 1));  // the jog runs on
    REQUIRE(rig.jog(axis, 0.0) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    CHECK(rig.until([&] { return rig.ra_tracks(); }, 5s));
    rig.driver->set_connected(false);
}

// #3903: the goto is over once the jog took its axis. When the board then refuses the jog, no jog's end is left to
// stop the axis the goto still drives.
TEST_CASE("SkyWatcher async - a MoveAxis the board refuses during a GoTo stops both axes (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    GotoRig rig;
    rig.start_goto_under_way();
    const int targets = rig.mount.frames_seen('S');
    rig.mount.reject_start_motion(1, 1);
    CHECK(rig.jog(0, 1.0) != 0);
    rig.run_for(15s);
    CHECK(rig.mount.frames_seen('S') == targets);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.driver->get_slewing());
    rig.driver->set_connected(false);
}

// #3903: under a Dec jog the RA leg of the ended goto lands and RA stands still. A rate write then has no running drive
// to change in place, so it starts one.
TEST_CASE("SkyWatcher async - a rate write starts the RA drive that an ended GoTo left stopped (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    GotoRig rig;
    rig.start_goto_under_way();
    REQUIRE(rig.jog(1, 0.5) == 0);
    REQUIRE(rig.call([&] { rig.driver->set_right_ascension_rate(0.2); }) == 0);
    CHECK(rig.mount.axis_in_goto(1));  // not over the leg that still runs
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(1); }, 40s));
    rig.run_for(1s);  // a poll sampled after the landing
    REQUIRE(rig.mount.axis_running(2));
    const int stops = rig.mount.stop_count(1);
    REQUIRE(rig.call([&] { rig.driver->set_right_ascension_rate(0.5); }) == 0);
    CHECK(rig.ra_tracks());
    CHECK(rig.mount.stop_count(1) > stops);  // a full start, not a step period written to a stopped axis
    REQUIRE(rig.jog(1, 0.0) == 0);
    rig.driver->set_connected(false);
}

// #4388: a rate write that needs a stop and a new start of RA left Tracking true when the board refused that start, and
// the next Tracking=true did nothing over RA at rest.
TEST_CASE("SkyWatcher async - Tracking reads false when the RA restart of a rate write is refused (#4388)",
          "[skywatcher][async][goto-safety]") {
    enum class Write : std::uint8_t { RightAscensionRate, TrackingRate, SiteLatitude };
    const auto write = GENERATE(Write::RightAscensionRate, Write::TrackingRate, Write::SiteLatitude);
    CAPTURE(static_cast<int>(write));
    GotoRig rig;
    // TrackingRate zeroes the offset, so it turns a drive that the offset had reversed.
    if (write == Write::TrackingRate) {
        REQUIRE(rig.call([&] { rig.driver->set_right_ascension_rate(3.0); }) == 0);
    } else {
        REQUIRE(rig.call([&] { rig.driver->set_declination_rate(30.0); }) == 0);
        REQUIRE(rig.mount.axis_running(2));
    }
    REQUIRE(rig.ra_tracks());
    rig.mount.reject_start_motion(1, 1);
    CHECK(rig.call([&] {
        if (write == Write::RightAscensionRate) rig.driver->set_right_ascension_rate(3.0);
        if (write == Write::TrackingRate) rig.driver->set_tracking_rate(1);
        if (write == Write::SiteLatitude) rig.driver->set_site_latitude(-33.856784);
    }) != 0);
    rig.run_for(1s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));  // no DeclinationRate offset over Tracking false
    REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

// #4388: a stop that fails says nothing about RA. Tracking reads true while RA turns, and false once a poll sees it at
// rest.
TEST_CASE("SkyWatcher async - a rate write whose RA stop fails keeps Tracking true while RA turns (#4388)",
          "[skywatcher][async][goto-safety]") {
    GotoRig rig;
    SECTION("the stop is refused: RA tracks on") {
        rig.mount.reject_ramped_stops(1, 1);
        CHECK(rig.call([&] { rig.driver->set_right_ascension_rate(3.0); }) != 0);
        rig.run_for(2s);
        CHECK(rig.mount.axis_running(1));
        CHECK(rig.driver->get_tracking());
        REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
        CHECK_FALSE(rig.mount.axis_running(1));
    }
    SECTION("the wait for the stop runs out: RA stops later") {
        rig.mount.hold_running(1, true);
        CHECK(rig.call([&] { rig.driver->set_right_ascension_rate(3.0); }) != 0);
        rig.run_for(2s);
        CHECK(rig.driver->get_tracking());
        rig.mount.hold_running(1, false);
        rig.run_for(2s);
        CHECK_FALSE(rig.driver->get_tracking());
        REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
        CHECK(rig.ra_tracks());
    }
    SECTION("one refused stop of a duty-cycled RA: the bursts go on") {
        REQUIRE(rig.call([&] { rig.driver->set_right_ascension_rate(0.99); }) == 0);
        REQUIRE(rig.until([&] { return rig.mount.axis_running(1); }, 8s));
        REQUIRE(rig.until([&] { return !rig.mount.axis_running(1); }, 8s));
        rig.run_for(200ms);
        rig.mount.reject_ramped_stops(1, 1);
        CHECK(rig.call([&] { rig.driver->set_right_ascension_rate(0.991); }) != 0);
        const int starts = rig.mount.start_count(1);
        for (int i = 0; i < 40; ++i) {
            rig.run_for(250ms);
            CHECK(rig.driver->get_tracking());
        }
        CHECK(rig.mount.start_count(1) > starts);
    }
    rig.driver->set_connected(false);
}

// #4388: Tracking=false stops a DeclinationRate offset, and does nothing once Tracking reads false. So a poll that sees
// RA at rest after a failed stop does not turn Tracking off while the offset runs.
TEST_CASE("SkyWatcher async - Tracking=false stops the Dec offset after an RA stop that failed (#4388)",
          "[skywatcher][async][goto-safety]") {
    enum class Offset : std::uint8_t { BeforeRateWrite, AfterRateWrite, BeforeTrackingOff };
    const auto offset = GENERATE(Offset::BeforeRateWrite, Offset::AfterRateWrite, Offset::BeforeTrackingOff);
    CAPTURE(static_cast<int>(offset));
    GotoRig rig;
    const auto start_offset = [&] { REQUIRE(rig.call([&] { rig.driver->set_declination_rate(30.0); }) == 0); };
    if (offset != Offset::AfterRateWrite) start_offset();
    rig.mount.hold_running(1, true);
    CHECK(rig.call([&] {
        if (offset == Offset::BeforeTrackingOff) {
            rig.driver->set_tracking(false);
        } else {
            rig.driver->set_right_ascension_rate(3.0);
        }
    }) != 0);
    if (offset == Offset::AfterRateWrite) start_offset();
    rig.mount.hold_running(1, false);
    rig.run_for(2s);
    REQUIRE(rig.mount.axis_running(2));
    CHECK(rig.driver->get_tracking());
    SECTION("Tracking=false") {
        REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
        CHECK_FALSE(rig.mount.axis_running(2));
        CHECK_FALSE(rig.driver->get_tracking());
    }
    SECTION("DeclinationRate = 0: nothing turns, so Tracking reads false") {
        REQUIRE(rig.call([&] { rig.driver->set_declination_rate(0.0); }) == 0);
        rig.run_for(1s);
        CHECK_FALSE(rig.driver->get_tracking());
        REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
        CHECK(rig.ra_tracks());
    }
    rig.driver->set_connected(false);
}

// #4388: the end of a Dec MoveAxis that ended a GoTo still owes the start of RA, so Tracking stays on.
TEST_CASE("SkyWatcher async - a refused rate write leaves the RA start to the end of a Dec MoveAxis (#4388)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    GotoRig rig;
    rig.start_goto_under_way();
    REQUIRE(rig.jog(1, 0.5) == 0);
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(1); }, 40s));
    rig.run_for(1s);
    rig.mount.reject_start_motion(1, 1);
    CHECK(rig.call([&] { rig.driver->set_right_ascension_rate(0.5); }) != 0);
    rig.run_for(1s);
    CHECK(rig.driver->get_tracking());
    REQUIRE(rig.jog(1, 0.0) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    rig.run_for(1s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

// #3903: only a MoveAxis ends a goto. A Tracking write takes the RA claim too, and the goto still reaches its target.
TEST_CASE("SkyWatcher async - a Tracking write during a GoTo does not end it (#3903)",
          "[skywatcher][async][goto-safety]") {
    GotoRig rig;
    rig.start_goto_under_way();
    REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }));
    CHECK(rig.on_target());
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

// #3903: the landing put back the tracking that the goto found at its start, over the client's Tracking=false, and
// the motion-limit guard had ended with that write.
TEST_CASE("SkyWatcher async - Tracking=false during a GoTo holds after the landing (#3903)",
          "[skywatcher][async][goto-safety]") {
    GotoRig rig{FakeMountProfile::wave_100i(), far_floor()};
    rig.start_goto_under_way();
    REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }));
    CHECK(rig.on_target());  // the goto still reaches its target
    rig.run_for(3s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(wait_until([] { return sw::detail::limit_guard_bodies_running() == 0; }));  // nothing left to watch
    rig.driver->set_connected(false);
}

// #3903: a Tracking=false whose Dec stop fails reads Tracking true again (#4048), so the landing owes the restart
// again too. Without it the goto landed with Tracking true and RA at rest. The motion-limit guard read Tracking false
// in the wait for Dec, and the landing starts none, so it must not end before the landing.
TEST_CASE("SkyWatcher async - a Tracking=false that fails on Dec during a GoTo leaves the landing its restart (#3903)",
          "[skywatcher][async][goto-safety]") {
    GotoRig rig{FakeMountProfile::wave_100i(), far_floor()};
    rig.driver->set_declination_rate(10.0);  // a Dec offset, which a Tracking=false stops after RA
    rig.start_goto_under_way();
    rig.mount.hold_running(2, true);  // Dec never reports at rest: the stop-wait of the write times out
    CHECK(rig.call([&] { rig.driver->set_tracking(false); }) != 0);
    rig.mount.hold_running(2, false);
    CHECK(rig.driver->get_tracking());
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }));
    CHECK(rig.on_target());
    rig.run_for(3s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK(sw::detail::limit_guard_bodies_running() == 1);
    rig.driver->set_connected(false);
}

// The guard decides to stop a jog, and a newer jog takes the axis before the stop goes out. The stop belongs to the
// current guard body then, so the old one sends nothing.
TEST_CASE("SkyWatcher async - a limit guard that a newer MoveAxis superseded does not stop it",
          "[skywatcher][async][moveaxis][limits][guard]") {
    alpacacore::util::MotionLimits limits;
    limits.min_altitude_deg = 45.0;   // the rig starts at 47.3 degrees
    alpacacore::test::Latch decided;  // before the driver, which joins the held guard
    GotoRig rig{FakeMountProfile::wave_100i(), limits};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message.find(": stopping") != std::string_view::npos) {
                                                     decided.block();
                                                 }
                                             });
    REQUIRE(rig.jog(1, 0.1) == 0);
    rig.run_for(1s);
    rig.mount.jump_axis_degrees(2, 30.0);  // 42.6 degrees: below the limit
    REQUIRE(rig.clock.drain_until(
        [&] {
            const std::lock_guard<std::mutex> lock(decided.mutex);
            return decided.entered;
        },
        kClockStep, 20s));
    rig.mount.jump_axis_degrees(2, 20.0);
    // Until the status poll has published it: the newer guard samples that frame.
    REQUIRE(rig.clock.drain_until([&] { return rig.driver->get_altitude() > 46.0; }, kClockStep, 20s));
    rig.driver->move_axis(1, -0.1);
    const int stops = rig.mount.stop_count(2);
    decided.release();
    REQUIRE(wait_until([] { return sw::detail::limit_guard_bodies_running() == 1; }));
    rig.run_for(2s);
    CHECK(rig.mount.stop_count(2) == stops);
    CHECK(rig.mount.axis_running(2));
    CHECK(rig.driver->get_slewing());
    CHECK(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// #3903: under a Dec jog that ended a goto, and in the stop after it, RA has no drive that a guide pulse can change in
// place. The ":J" of the pulse drove RA on to the target of the goto that the client had stopped.
TEST_CASE("SkyWatcher async - a PulseGuide after a MoveAxis ended a GoTo does not drive RA to the old target (#3903)",
          "[skywatcher][async][moveaxis][pulseguide][goto-safety]") {
    const int profile = GENERATE(0, 1, 2);
    const int direction = GENERATE(2, 3);
    CAPTURE(profile, direction);
    GotoRig rig{goto_profile(profile)};
    rig.start_goto_under_way();
    const int targets = rig.mount.frames_seen('S');
    REQUIRE(rig.jog(1, 0.5) == 0);
    rig.run_for(1s);
    rig.mount.set_stop_ramp_ms(1000);
    REQUIRE(rig.jog(1, 0.0) == 0);
    REQUIRE(rig.mount.axis_in_goto(1));  // still ramps down
    CHECK(rig.call([&] { rig.driver->pulse_guide(direction, 300); }) == 0);
    REQUIRE(rig.until([&] { return !rig.mount.axis_in_goto(1); }, 2s));
    const double stopped_at = rig.mount.physical_degrees(1);
    REQUIRE(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 5s));
    rig.run_for(20s);
    CHECK(std::abs(rig.mount.physical_degrees(1) - stopped_at) < 0.5);
    CHECK(rig.mount.frames_seen('S') == targets);
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_turns_at_the_drive_rate());
    rig.driver->set_connected(false);
}

// #3903: the same pulse once the RA leg has landed under the Dec jog. RA stood still for good with Tracking true, or
// turned the way of the last goto leg.
TEST_CASE("SkyWatcher async - a PulseGuide under a MoveAxis that ended a GoTo leaves RA tracking (#3903)",
          "[skywatcher][async][moveaxis][pulseguide][goto-safety]") {
    const int profile = GENERATE(0, 1, 2);
    const int direction = GENERATE(2, 3);
    CAPTURE(profile, direction);
    GotoRig rig{goto_profile(profile)};
    rig.start_goto_under_way();
    REQUIRE(rig.jog(1, 0.1) == 0);
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(1); }));
    rig.run_for(1s);  // a poll sampled after the landing
    REQUIRE(rig.mount.axis_running(2));
    CHECK(rig.call([&] { rig.driver->pulse_guide(direction, 300); }) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 5s));
    REQUIRE(rig.jog(1, 0.0) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_turns_at_the_drive_rate());
    rig.driver->set_connected(false);
}

// #3903: a TrackingRate write set the commanded RA rate while the goto had RA. The end of the Dec jog, or its time
// limit, then read RA as driven, and Tracking stayed true over RA at rest.
TEST_CASE("SkyWatcher async - a TrackingRate write during a GoTo that a MoveAxis ends keeps RA honest (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const bool under_the_jog = GENERATE(false, true);
    const bool time_limit = GENERATE(false, true);
    CAPTURE(under_the_jog, time_limit);
    GotoRig rig;
    if (time_limit) rig.driver->set_move_axis_time_limit(30s);
    rig.start_goto_under_way();
    const auto write = [&] { return rig.call([&] { rig.driver->set_tracking_rate(1); }); };
    if (!under_the_jog) REQUIRE(write() == 0);
    REQUIRE(rig.jog(1, 0.1) == 0);
    if (under_the_jog) REQUIRE(write() == 0);
    CHECK(rig.mount.axis_in_goto(1));  // the write leaves the leg alone
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(1); }, 25s));
    rig.run_for(1s);
    if (time_limit) {
        REQUIRE(rig.until([&] { return rig.slewing_raises(); }, 40s));
        CHECK_FALSE(rig.driver->get_tracking());
        CHECK_FALSE(rig.mount.axis_running(1));
    } else {
        REQUIRE(rig.jog(1, 0.0) == 0);
        REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
        CHECK(rig.driver->get_tracking());
        CHECK(rig.ra_turns_at_the_drive_rate());
    }
    CHECK(rig.driver->get_tracking_rate() == 1);
    rig.driver->set_connected(false);
}

// #3903: with no goto, the write took the axis from the jog: an RA jog fell to the tracking rate, and a Dec jog over a
// DeclinationRate offset stopped, both with Slewing true.
TEST_CASE("SkyWatcher async - a TrackingRate write leaves a MoveAxis at its rate (#3903)",
          "[skywatcher][async][moveaxis]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    GotoRig rig;
    REQUIRE(rig.call([&] { rig.driver->set_declination_rate(10.0); }) == 0);
    REQUIRE(rig.jog(axis, 1.0) == 0);
    rig.run_for(1s);
    REQUIRE(rig.call([&] { rig.driver->set_tracking_rate(1); }) == 0);
    CHECK(std::abs(std::abs(rig.axis_rate(axis + 1, 2s)) - 1.0) < 0.05);
    CHECK(rig.driver->get_slewing());
    REQUIRE(rig.jog(axis, 0.0) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    rig.run_for(1s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_turns_at_the_drive_rate());
    CHECK_FALSE(rig.mount.axis_running(2));  // the write set DeclinationRate to zero
    rig.driver->set_connected(false);
}

// #3903: a Tracking write between the goto's start and its body took RA from the goto's claim, so the jog did not see a
// goto to end. The body then sent the goto over the jog, and again after its end.
TEST_CASE("SkyWatcher async - a MoveAxis ends a GoTo that a Tracking write met before its body ran (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const bool tracking = GENERATE(false, true);
    CAPTURE(tracking);
    alpacacore::test::Latch bodies;  // before the driver, which joins the held bodies
    GotoRig rig;
    sw::set_slew_spawn_for_testing(*rig.driver, [&](std::function<void()> run) {
        return std::thread([&bodies, run = std::move(run)] {
            bodies.block();
            run();
        });
    });
    const int targets = rig.mount.frames_seen('S');
    rig.start_goto();
    REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    if (tracking) REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    REQUIRE(rig.jog(1, 0.5) == 0);
    bodies.release();
    rig.run_for(3s);
    CHECK(rig.mount.axis_running(2));
    CHECK_FALSE(rig.mount.axis_in_goto(2));  // the jog runs on
    REQUIRE(rig.jog(1, 0.0) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    rig.run_for(10s);
    CHECK(rig.mount.frames_seen('S') == targets);
    CHECK(rig.driver->get_tracking() == tracking);
    CHECK(rig.ra_tracks() == tracking);
    rig.driver->set_connected(false);
}

// #3903: the board refuses the restart of the drive at the end of the jog. Tracking read true over RA at rest, so the
// client's next Tracking=true was a no-op and RA never started.
TEST_CASE("SkyWatcher async - Tracking reads false when the restart after a MoveAxis is refused (#3903)",
          "[skywatcher][async][moveaxis]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    GotoRig rig;
    rig.start_goto_under_way();
    REQUIRE(rig.jog(axis, 0.5) == 0);
    rig.run_for(1s);
    rig.mount.reject_start_motion(1, 1);
    REQUIRE(rig.jog(axis, 0.0) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));  // and raises nothing
    rig.run_for(1s);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.driver->get_tracking());
    REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

// #3903: the same for the restart at the landing of a goto. The refusal is set in the hold before that restart.
TEST_CASE("SkyWatcher async - Tracking reads false when the restart after a GoTo is refused (#3903)",
          "[skywatcher][async][goto-safety]") {
    GotoRig rig{FakeMountProfile::eqm35_pro()};
    rig.driver->slew_to_coordinates_async(rig.driver->get_right_ascension(), rig.driver->get_declination() - 1.0);
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(2); }));
    REQUIRE(rig.until([&] { return !rig.mount.axis_in_goto(1) && !rig.mount.axis_in_goto(2); }));
    rig.run_for(500ms);  // past the landing settle
    REQUIRE_FALSE(rig.mount.axis_running(1));
    rig.mount.reject_start_motion(1, 1);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }));
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.driver->get_tracking());
    REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

namespace {

// A FindHome that searches for the home index sensors, on the rig of the goto cases: RA starts below its sensor and Dec
// above, so the search runs every phase but the second.
struct HomeRig : GotoRig {
    enum class Moment : std::uint8_t { StepOff, Detect, RaLatched, BackOff, BetweenPhases };
    HomeRig() {
        mount.set_home_index_degrees(1, 8.0);
        mount.set_home_index_degrees(2, 8.0);
    }
    void search_until(Moment moment) {
        driver->find_home();
        const auto gotos = [&] { return mount.axis_in_goto(1) && mount.axis_in_goto(2); };
        REQUIRE(until(gotos));
        if (moment == Moment::StepOff) return;
        REQUIRE(until([&] { return ra_tracks() && mount.axis_running(2) && !mount.axis_in_goto(2); }));
        if (moment == Moment::Detect) return;
        REQUIRE(until([&] { return !mount.axis_running(1); }));
        if (moment == Moment::RaLatched) return;
        REQUIRE(until(gotos));
        if (moment == Moment::BackOff) return;
        REQUIRE(until([&] { return !mount.axis_running(1) && !mount.axis_running(2); }));
    }
    // The jog on this thread with the clock at rest, so that the search cannot send its next phase first. The axes stop
    // at once.
    int jog_now(int axis, double rate) {
        mount.set_stop_ramp_ms(0);
        return alpacacore::test::error_code_of([&] { driver->move_axis(axis, rate); });
    }
    int starts() { return mount.start_count(1) + mount.start_count(2); }
    // The search is over: nothing drives Dec, and RA only tracks, when `tracking` says so.
    void check_search_is_over(bool tracking) {
        const int targets = mount.frames_seen('S');
        REQUIRE(until([&] { return !driver->get_slewing(); }, 5s));  // and it raises nothing
        run_for(1s);
        const int before = starts();
        run_for(15s);
        CHECK(starts() == before);
        CHECK(mount.frames_seen('S') == targets);
        CHECK_FALSE(mount.axis_running(2));
        CHECK(driver->get_tracking() == tracking);
        CHECK(ra_tracks() == tracking);
        CHECK_FALSE(driver->get_at_home());
    }
    void check_next_search_homes() {
        driver->find_home();
        CHECK(until([&] { return driver->get_at_home(); }, 200s));
        CHECK_FALSE(driver->get_slewing());
        CHECK(std::abs(mount.physical_degrees(1) - 8.0) < 0.2);
        CHECK(std::abs(mount.physical_degrees(2) - 8.0) < 0.2);
    }
};

}  // namespace

// #3903: a jog took its axis from the home sensor search, and the next phase of the search drove both axes again, also
// after the client had stopped the jog. The jog ends the search now, as it ends a goto, and stops its other axis.
TEST_CASE("SkyWatcher async - a FindHome sensor search that a MoveAxis ended does not go on (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    using Moment = HomeRig::Moment;
    const auto moment =
        GENERATE(Moment::StepOff, Moment::Detect, Moment::RaLatched, Moment::BackOff, Moment::BetweenPhases);
    const int axis = GENERATE(0, 1);
    const bool tracking = GENERATE(true, false);
    CAPTURE(static_cast<int>(moment), axis, tracking);
    HomeRig rig;
    if (!tracking) REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    rig.search_until(moment);
    if (moment == Moment::BetweenPhases) {
        REQUIRE(rig.jog_now(axis, 0.5) == 0);
    } else {
        rig.mount.set_stop_ramp_ms(1000);  // the search's body wakes while the jog waits for its axis
        REQUIRE(rig.jog(axis, 0.5) == 0);
    }
    rig.run_for(1s);
    const int starts = rig.starts();
    rig.run_for(3s);
    CHECK(rig.starts() == starts);
    CHECK(rig.mount.axis_running(axis + 1));
    CHECK_FALSE(rig.mount.axis_running(2 - axis));  // no search is left to stop it at its sensor
    CHECK(rig.driver->get_slewing());
    REQUIRE(rig.jog(axis, 0.0) == 0);
    rig.check_search_is_over(tracking);
    rig.check_next_search_homes();
    rig.driver->set_connected(false);
}

// #3903: the jog arrives between the start of the search and its body.
TEST_CASE("SkyWatcher async - a FindHome sensor search that a MoveAxis ended before its body ran is never sent (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    alpacacore::test::Latch bodies;  // before the driver, which joins the held bodies
    HomeRig rig;
    sw::set_slew_spawn_for_testing(*rig.driver, [&](std::function<void()> run) {
        return std::thread([&bodies, run = std::move(run)] {
            bodies.block();
            run();
        });
    });
    std::future<int> waiting;
    const GotoRig::Drain drain{rig.clock, waiting};
    SECTION("the body is held") { rig.driver->find_home(); }
    SECTION("the search waits for a place in the slot") {
        for (std::size_t i = 0; i <= alpacacore::util::AsyncOperation::kMaxStaleBodies; ++i) rig.start_goto();
        waiting = std::async(std::launch::async,
                             [&] { return alpacacore::test::worker_code_of([&] { rig.driver->find_home(); }); });
        REQUIRE(rig.clock.wait_for_waiters(kPollerWaiter + 1, kRendezvous));
    }
    const int targets = rig.mount.frames_seen('S');
    rig.mount.set_stop_ramp_ms(0);
    rig.driver->move_axis(axis, 0.5);
    bodies.release();
    if (waiting.valid()) REQUIRE(waiting.get() == 0);
    rig.run_for(3s);
    CHECK(rig.mount.frames_seen('S') == targets);
    CHECK(rig.mount.axis_running(axis + 1));
    REQUIRE(rig.jog(axis, 0.0) == 0);
    rig.check_search_is_over(true);
    rig.check_next_search_homes();
    rig.driver->set_connected(false);
}

// #3903: the board refuses the jog. The search is over, and no jog's end is left to stop an axis.
TEST_CASE("SkyWatcher async - a MoveAxis the board refuses during a FindHome sensor search stops both axes (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    using Moment = HomeRig::Moment;
    const auto moment = GENERATE(Moment::StepOff, Moment::Detect, Moment::BetweenPhases);
    const int axis = GENERATE(0, 1);
    CAPTURE(static_cast<int>(moment), axis);
    HomeRig rig;
    rig.search_until(moment);
    rig.mount.reject_start_motion(axis + 1, 1);
    CHECK(rig.jog_now(axis, 0.5) != 0);
    rig.check_search_is_over(false);
    rig.check_next_search_homes();
    rig.driver->set_connected(false);
}

// #3903: the time limit ends the jog and restores no tracking.
TEST_CASE("SkyWatcher async - a FindHome sensor search does not go on after the time limit of a MoveAxis (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    HomeRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    rig.search_until(HomeRig::Moment::Detect);
    REQUIRE(rig.jog(axis, 0.5) == 0);
    REQUIRE(rig.until([&] { return rig.slewing_raises(); }, 15s));  // the error of the time limit, as for any jog
    REQUIRE(rig.jog(axis, 0.0) == 0);                               // clears it
    rig.check_search_is_over(false);
    rig.check_next_search_homes();
    rig.driver->set_connected(false);
}

// #3903: Tracking reads false during the search already, and the client's Tracking=false there still counts.
TEST_CASE("SkyWatcher async - Tracking=false during a FindHome sensor search holds after a MoveAxis (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    HomeRig rig;
    rig.search_until(HomeRig::Moment::Detect);
    REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    REQUIRE(rig.jog(axis, 0.5) == 0);
    rig.run_for(1s);
    CHECK_FALSE(rig.driver->get_tracking());
    REQUIRE(rig.jog(axis, 0.0) == 0);
    rig.check_search_is_over(false);
    rig.driver->set_connected(false);
}

// #3903: with no goto, tracking on and the RA rate at zero mean only that a command waits for RA to stop. The end of a
// Dec jog must not read that as the lost drive of an ended goto: its tracking restart took RA from the jog that waited.
TEST_CASE("SkyWatcher async - the end of a Dec MoveAxis leaves an RA MoveAxis start alone (#3903)",
          "[skywatcher][async][moveaxis]") {
    GotoRig rig;
    REQUIRE(rig.jog(1, 0.5) == 0);
    rig.run_for(1s);
    rig.mount.set_stop_ramp_ms(800);
    const int starts = rig.mount.start_count(1);
    REQUIRE(rig.jog(1, 0.0) == 0);
    rig.run_for(300ms);  // the Dec stop body ends while the RA jog below waits for the tracking drive to stop
    CHECK(rig.jog(0, 1.0) == 0);
    rig.run_for(2s);
    CHECK(rig.mount.start_count(1) == starts + 1);  // the jog's own start, and no tracking restart under it
    CHECK(rig.mount.axis_running(1));
    CHECK(rig.driver->get_tracking());
    rig.mount.set_stop_ramp_ms(0);
    REQUIRE(rig.jog(0, 0.0) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing() && rig.ra_tracks(); }, 5s));
    rig.driver->set_connected(false);
}

// #3903: the same for the time limit of a Dec jog. It reaches the driver while an RA jog waits for the tracking drive
// to stop, and Tracking stays on: the end of the RA jog restores the drive.
TEST_CASE("SkyWatcher async - the time limit of a Dec MoveAxis leaves Tracking on under an RA MoveAxis start (#3903)",
          "[skywatcher][async][moveaxis]") {
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    REQUIRE(rig.jog(1, 0.5) == 0);
    rig.run_for(4500ms);
    rig.mount.set_stop_ramp_ms(2000);
    const int ra_stops = rig.mount.stop_count(1);
    auto ra_jog = async_on_clock(
        rig.clock, [&] { return alpacacore::test::worker_code_of([&] { rig.driver->move_axis(0, 1.0); }); });
    const GotoRig::Drain drain{rig.clock, ra_jog};
    REQUIRE(rig.mount.stop_count(1) > ra_stops);  // sent in no virtual time; RA ramps down for 2 s from here
    rig.mount.set_stop_ramp_ms(0);                // the Dec stop of the time limit lands at once
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(2); }, 1s));
    REQUIRE(ra_jog.wait_for(0s) != std::future_status::ready);  // the limit ended Dec inside the wait for RA
    REQUIRE(rig.until([&] { return ra_jog.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK(ra_jog.get() == 0);
    CHECK(rig.driver->get_tracking());
    REQUIRE(rig.jog(0, 0.0) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    CHECK(rig.driver->get_tracking());
    CHECK(rig.until([&] { return rig.ra_tracks(); }, 5s));
    rig.driver->set_connected(false);
}

namespace {

// A driver call that waits on the clock, in flight. Drains when a failed REQUIRE unwinds the case.
struct InFlight {
    InFlight(GotoRig& on, const std::function<void()>& fn)
        : rig(on),
          result(async_on_clock(on.clock, [fn] { return alpacacore::test::worker_code_of(fn); })),
          drain{on.clock, result} {}
    bool ready() const { return result.wait_for(0s) == std::future_status::ready; }
    int code() {
        REQUIRE(rig.until([&] { return ready(); }));
        return result.get();
    }
    GotoRig& rig;
    std::future<int> result;
    const GotoRig::Drain drain;
};

// Counts the steps of 50 ms, until `done`, at which Slewing reads false.
int steps_not_slewing(GotoRig& rig, const std::function<bool()>& done, std::chrono::milliseconds limit = 10s) {
    int count = 0;
    for (auto spent = 0ms; spent < limit && !done(); spent += kClockStep) {
        if (!rig.driver->get_slewing()) ++count;
        rig.step();
    }
    CHECK(done());
    return count;
}

}  // namespace

// #3903: with no goto, a commanded RA rate of zero also means that a Tracking=false waits for RA to stop. The full
// start of a guide pulse took RA from that write there: it failed, and the mount tracked on.
TEST_CASE("SkyWatcher async - Tracking=false holds when a PulseGuide meets it while RA stops (#3903)",
          "[skywatcher][async][pulseguide][goto-safety]") {
    const int profile = GENERATE(0, 1, 2);
    const int direction = GENERATE(2, 3);
    CAPTURE(profile, direction);
    GotoRig rig{goto_profile(profile)};
    rig.run_for(2s);
    rig.mount.set_stop_ramp_ms(400);
    InFlight off(rig, [&] { rig.driver->set_tracking(false); });
    REQUIRE_FALSE(off.ready());
    rig.driver->pulse_guide(direction, 300);
    CHECK(off.code() == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 10s));
    rig.run_for(5s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    rig.driver->set_connected(false);
}

// #3903: a client starts both axes at once, as a joystick does. The second MoveAxis took the first one's axis for the
// other axis of the goto, so its own stop stopped the first one too, with Slewing true over it.
TEST_CASE("SkyWatcher async - the stop of one MoveAxis leaves the other that began with it in a GoTo (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int first = GENERATE(0, 1);
    CAPTURE(first);
    GotoRig rig;
    rig.start_goto_under_way();
    rig.mount.set_stop_ramp_ms(1000);
    InFlight one(rig, [&] { rig.driver->move_axis(first, 1.0); });
    REQUIRE_FALSE(one.ready());
    rig.mount.set_stop_ramp_ms(1500);  // the second one waits longer: the first has started by then
    InFlight two(rig, [&] { rig.driver->move_axis(1 - first, 1.0); });
    REQUIRE_FALSE(two.ready());
    CHECK(two.code() == 0);
    CHECK(one.code() == 0);
    rig.run_for(1s);
    REQUIRE(rig.mount.axis_running(2 - first));
    REQUIRE(rig.jog(1 - first, 0.0) == 0);
    rig.run_for(3s);
    CHECK(std::abs(rig.axis_rate(2 - first, 1s)) < 0.01);  // at rest, or RA at the tracking rate
    CHECK(std::abs(std::abs(rig.axis_rate(first + 1, 2s)) - 1.0) < 0.05);
    REQUIRE(rig.jog(first, 0.0) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    CHECK(rig.driver->get_tracking());
    CHECK(rig.until([&] { return rig.ra_tracks(); }, 5s));
    rig.driver->set_connected(false);
}

// #3903: one of two such MoveAxis calls fails, because its axis does not take the stop. The other one runs on, and its
// end stops both axes: a search phase has no target that would end it.
TEST_CASE("SkyWatcher async - a MoveAxis that fails in a FindHome sensor search leaves the other one (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int failing = GENERATE(0, 1);
    CAPTURE(failing);
    HomeRig rig;
    rig.search_until(HomeRig::Moment::Detect);
    rig.mount.set_stop_ramp_ms(0);
    InFlight one(rig, [&] {
        rig.mount.ignore_ramped_stops(failing + 1, 1);
        rig.driver->move_axis(failing, 0.5);
    });
    REQUIRE_FALSE(one.ready());
    REQUIRE(rig.jog(1 - failing, 0.5) == 0);
    CHECK(one.code() != 0);
    rig.run_for(1s);
    CHECK(rig.mount.axis_running(failing + 1));  // it never stopped
    CHECK(std::abs(std::abs(rig.axis_rate(2 - failing, 2s)) - 0.5) < 0.05);
    CHECK(rig.driver->get_slewing());
    REQUIRE(rig.jog(1 - failing, 0.0) == 0);
    rig.check_search_is_over(true);
    rig.driver->set_connected(false);
}

// #3903: the search ended before the axes had stopped, and Slewing read false until the jog had started. A client that
// waits for FindHome took that for its end. The second jog takes the axis from the first, which must not end the wait.
TEST_CASE("SkyWatcher async - Slewing stays true while a MoveAxis takes over a FindHome sensor search (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    const bool renewed = GENERATE(false, true);
    CAPTURE(axis, renewed);
    HomeRig rig;
    rig.search_until(HomeRig::Moment::Detect);
    rig.run_for(300ms);
    rig.mount.set_stop_ramp_ms(1000);
    InFlight jog(rig, [&] { rig.driver->move_axis(axis, 0.5); });
    REQUIRE_FALSE(jog.ready());
    if (renewed) {
        CHECK(steps_not_slewing(rig, [n = 0]() mutable { return ++n > 4; }) == 0);
        InFlight newer(rig, [&] { rig.driver->move_axis(axis, 0.3); });
        CHECK(steps_not_slewing(rig, [&] { return newer.ready(); }) == 0);
        CHECK(newer.code() == 0);
        CHECK(jog.code() != 0);
    } else {
        CHECK(steps_not_slewing(rig, [&] { return jog.ready(); }) == 0);
        CHECK(jog.code() == 0);
    }
    CHECK(rig.driver->get_slewing());
    REQUIRE(rig.jog(axis, 0.0) == 0);
    rig.check_search_is_over(true);
    rig.driver->set_connected(false);
}

// #3903: the link is silent while the jog ends the search, so no stop reaches the board. A search phase has no target
// that ends it: RA ran on at the search speed, with Slewing false and nothing left to stop it.
TEST_CASE("SkyWatcher async - a MoveAxis on a silent link in a FindHome sensor search leaves no axis running (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    HomeRig rig;
    rig.search_until(HomeRig::Moment::Detect);
    rig.run_for(300ms);
    rig.mount.set_silent(true);
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->move_axis(axis, 0.5); }) != 0);
    REQUIRE((rig.mount.axis_running(1) || rig.mount.axis_running(2)));
    rig.mount.set_silent(false);
    // Slewing is true or raises until both axes are at rest.
    const auto at_rest = [&] { return !rig.mount.axis_running(1) && !rig.mount.axis_running(2); };
    int unseen = 0;
    for (auto spent = 0ms; spent < 10s && !at_rest(); spent += kClockStep) {
        bool slewing = true;
        static_cast<void>(alpacacore::test::error_code_of([&] { slewing = rig.driver->get_slewing(); }));
        if (!slewing) ++unseen;
        rig.step();
    }
    CHECK(unseen == 0);
    CHECK(at_rest());
    rig.check_search_is_over(false);
    rig.driver->set_connected(false);
}

// #3903: the new goto had ended the MoveAxis and its time limit when its body could not start. The body of the goto
// that the MoveAxis had ended was gone, so no stop went out: the axis ran on, with Slewing false.
TEST_CASE("SkyWatcher async - a GoTo that cannot start stops the MoveAxis it replaced (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    std::atomic<bool> refuse{false};
    GotoRig rig;
    sw::set_slew_spawn_for_testing(*rig.driver, [&](std::function<void()> run) {
        if (refuse) throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        return std::thread(std::move(run));
    });
    rig.start_goto_under_way();
    REQUIRE(rig.jog(axis, 1.0) == 0);
    rig.run_for(1s);
    refuse = true;
    CHECK(alpacacore::test::error_code_of([&] { rig.start_goto(); }) != 0);
    rig.run_for(3s);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// #3903: the jog turns Tracking on again as it ends the search, whose start had ended the motion limit guard. A goto
// that then takes the axes from the jog lands with tracking on, so the guard has to run.
TEST_CASE("SkyWatcher async - a GoTo over the MoveAxis that ended a FindHome search keeps the limit guard (#3903)",
          "[skywatcher][async][moveaxis][goto-safety][motion-limits]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    GotoRig rig{FakeMountProfile::wave_100i(), far_floor()};
    rig.mount.set_home_index_degrees(1, 8.0);
    rig.mount.set_home_index_degrees(2, 8.0);
    rig.driver->find_home();
    REQUIRE(rig.until([&] { return rig.ra_tracks() && rig.mount.axis_running(2) && !rig.mount.axis_in_goto(2); }));
    REQUIRE(rig.until([&] { return sw::detail::limit_guard_bodies_running() == 0; }));
    rig.mount.set_stop_ramp_ms(1000);
    InFlight jog(rig, [&] { rig.driver->move_axis(axis, 0.5); });
    REQUIRE_FALSE(jog.ready());
    rig.start_goto();
    CHECK(jog.code() != 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }));
    rig.run_for(2s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK(sw::detail::limit_guard_bodies_running() == 1);
    rig.driver->set_connected(false);
}

// #3903: MoveAxis(1, 0) stops RA too, the other axis of the ended goto. The slow Dec jog is at rest at once, and
// Slewing read false while RA still ramped down from the slew speed.
TEST_CASE("SkyWatcher async - Slewing stays true until the other axis of an ended GoTo has stopped (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    GotoRig rig;
    rig.start_goto_under_way();
    REQUIRE(rig.jog(axis, 0.05) == 0);
    rig.run_for(1s);
    REQUIRE(rig.mount.axis_in_goto(2 - axis));
    rig.mount.set_axis_running(axis + 1, false);  // the jogged axis is at rest at once
    rig.mount.set_stop_ramp_ms(1500);
    rig.driver->move_axis(axis, 0.0);
    CHECK(steps_not_slewing(rig, [&] { return !rig.mount.axis_in_goto(2 - axis); }) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    CHECK(rig.until([&] { return rig.ra_tracks(); }, 5s));
    CHECK(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// #3903: the end of that MoveAxis restarts RA, and a newer MoveAxis on RA takes it. The DeclinationRate must come back.
TEST_CASE("SkyWatcher async - the stop of a MoveAxis does not wait for a newer one on the other axis (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    GotoRig rig;
    REQUIRE(rig.call([&] { rig.driver->set_declination_rate(10.0); }) == 0);
    rig.start_goto_under_way();
    REQUIRE(rig.jog(1, 0.05) == 0);
    rig.run_for(1s);
    REQUIRE(rig.mount.axis_in_goto(1));
    rig.mount.set_axis_running(2, false);
    rig.mount.set_stop_ramp_ms(2000);
    const int dec_starts = rig.mount.start_count(2);
    const int ra_stops = rig.mount.stop_count(1);
    rig.driver->move_axis(1, 0.0);
    // The stop of the leftover RA, then the one of the restart, with the clock at rest: the restart waits for RA now.
    REQUIRE(wait_until([&] { return rig.mount.stop_count(1) >= ra_stops + 2; }, 5s));
    InFlight newer(rig, [&] { rig.driver->move_axis(0, 1.0); });
    rig.run_for(500ms);
    REQUIRE_FALSE(newer.ready());                       // RA still ramps down
    CHECK(rig.mount.start_count(2) == dec_starts + 1);  // the DeclinationRate offset is back
    CHECK(newer.code() == 0);
    rig.driver->abort_slew();
    rig.driver->set_connected(false);
}

// #3903: a Tracking=false takes RA from the jog that ended the goto, so no jog runs. The goto still drives Dec to the
// target, and Slewing read false until the next poll.
TEST_CASE("SkyWatcher async - Slewing stays true when Tracking=false takes RA from a MoveAxis in a GoTo (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    GotoRig rig;
    rig.start_goto_under_way();
    rig.mount.set_stop_ramp_ms(1000);
    InFlight jog(rig, [&] { rig.driver->move_axis(0, 1.0); });
    REQUIRE_FALSE(jog.ready());
    InFlight off(rig, [&] { rig.driver->set_tracking(false); });
    CHECK(steps_not_slewing(rig, [&] { return !rig.mount.axis_in_goto(2); }, 60s) == 0);
    CHECK(jog.code() != 0);
    CHECK(off.code() == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 1s));  // and ends with the landing
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    rig.driver->set_connected(false);
}

// #3903: a rate write that reverses RA waits for RA to stop, with the commanded rate at zero. The time limit of a Dec
// jog in that wait read RA as the lost drive of an earlier goto: Tracking read false, and the write then started RA.
TEST_CASE("SkyWatcher async - the time limit of a Dec MoveAxis leaves Tracking on under a rate write (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const bool same_jog = GENERATE(false, true);
    CAPTURE(same_jog);
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(30s);
    rig.start_goto_under_way();
    const auto jog_until_the_last_half_second = [&] {
        rig.driver->set_move_axis_time_limit(5s);
        REQUIRE(rig.jog(1, 0.1) == 0);  // a renewal of the same jog, or a new one with no goto
        rig.run_for(4500ms);
    };
    REQUIRE(rig.jog(1, 0.1) == 0);
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(1); }, 25s));
    rig.run_for(1s);
    REQUIRE(rig.call([&] { rig.driver->pulse_guide(2, 300); }) == 0);  // starts RA again
    REQUIRE(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 5s));
    if (!same_jog) {
        REQUIRE(rig.jog(1, 0.0) == 0);
        REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
        rig.run_for(20s);
    }
    jog_until_the_last_half_second();
    rig.mount.set_stop_ramp_ms(2500);
    InFlight write(rig, [&] { rig.driver->set_right_ascension_rate(2.0); });
    REQUIRE_FALSE(write.ready());
    rig.mount.set_stop_ramp_ms(0);
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(2); }, 1s));
    REQUIRE_FALSE(write.ready());  // the limit ended Dec inside the wait for RA
    CHECK(write.code() == 0);
    rig.run_for(1s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    CHECK_FALSE(rig.mount.axis_running(1));
    rig.driver->set_connected(false);
}

// #3903: MoveAxis on RA, then on Dec, in a goto. RA ramps down longer, and the client stops the Dec jog meanwhile. Its
// end read the waiting RA as the drive that the goto had stopped, and its tracking restart took RA from the jog.
TEST_CASE("SkyWatcher async - the end of a Dec MoveAxis in a GoTo leaves an RA MoveAxis that waits alone (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    GotoRig rig;
    rig.start_goto_under_way();
    rig.mount.set_stop_ramp_ms(2000);
    InFlight ra(rig, [&] { rig.driver->move_axis(0, 1.0); });
    REQUIRE_FALSE(ra.ready());
    rig.mount.set_stop_ramp_ms(0);
    REQUIRE(rig.jog(1, 0.5) == 0);
    rig.run_for(300ms);
    REQUIRE(rig.jog(1, 0.0) == 0);
    rig.run_for(300ms);
    REQUIRE_FALSE(ra.ready());
    CHECK(ra.code() == 0);
    CHECK(std::abs(std::abs(rig.axis_rate(1, 2s)) - 1.0) < 0.05);
    CHECK(rig.driver->get_slewing());
    REQUIRE(rig.jog(0, 0.0) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing() && rig.ra_tracks(); }, 5s));
    rig.driver->set_connected(false);
}

// #3903: a joystick changes speed while the jog that ended the goto still waits for its axis, and the board refuses the
// new one. The 8 s window of the goto is over by then. The new jog has to end what the first one left to it: the flag
// of the goto stayed set, which exempts the axes from the motion limits, and Tracking read true over RA at rest.
TEST_CASE("SkyWatcher async - a renewed MoveAxis that the board refuses late in a GoTo stops both axes (#3903)",
          "[skywatcher][async][moveaxis][goto-safety][motion-limits]") {
    const bool third = GENERATE(false, true);  // a MoveAxis between the two, which the board takes
    CAPTURE(third);
    alpacacore::util::MotionLimits limits;
    limits.min_altitude_deg = 20.0;
    GotoRig rig{FakeMountProfile::wave_100i(), limits};
    rig.mount.jump_axis_degrees(2, 5.0);  // far from the target, so Dec is still on its way below
    rig.start_goto_under_way();
    rig.run_for(8s);
    REQUIRE((rig.mount.axis_in_goto(1) && rig.mount.axis_in_goto(2)));
    rig.mount.set_stop_ramp_ms(1000);
    InFlight one(rig, [&] { rig.driver->move_axis(0, 1.0); });
    REQUIRE_FALSE(one.ready());
    rig.run_for(100ms);
    std::optional<InFlight> between;
    if (third) {
        between.emplace(rig, [&] { rig.driver->move_axis(0, 0.7); });
        CHECK(one.code() != 0);
        REQUIRE_FALSE(between->ready());
    }
    rig.mount.reject_start_motion(1, 1);
    REQUIRE(rig.mount.axis_in_goto(2));
    InFlight two(rig, [&] { rig.driver->move_axis(0, 0.5); });
    CHECK(two.code() != 0);
    CHECK_FALSE(rig.mount.axis_running(2));  // at once, and not at the target
    CHECK((third ? *between : one).code() != 0);
    rig.run_for(3s);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->set_site_longitude(0.0); }) == 0);
    // The motion limits watch the tracking that the client starts next.
    rig.mount.jump_axis_degrees(2, 50.0);
    REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    rig.run_for(5s);
    rig.mount.jump_axis_degrees(1, rig.mount.physical_degrees(1) + 95.0);
    CHECK(rig.until([&] { return !rig.driver->get_tracking(); }, 10s));
    rig.driver->set_connected(false);
}

// #3903: an RA jog beside the Dec jog that ended the goto fails. RA stands still, so the end of the Dec jog still owes
// the drive that the goto had stopped. The RA jog had taken that over before it ran.
TEST_CASE("SkyWatcher async - the end of a Dec MoveAxis starts RA after a refused RA MoveAxis in a GoTo (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const bool overlap = GENERATE(true, false);
    CAPTURE(overlap);
    GotoRig rig;
    rig.start_goto_under_way();
    rig.mount.set_stop_ramp_ms(1000);
    InFlight dec(rig, [&] { rig.driver->move_axis(1, 0.5); });
    REQUIRE_FALSE(dec.ready());
    if (!overlap) CHECK(dec.code() == 0);
    rig.mount.reject_start_motion(1, 1);
    CHECK(rig.jog(0, 0.5) != 0);
    if (overlap) CHECK(dec.code() == 0);
    rig.run_for(1s);
    CHECK(rig.mount.axis_running(2));
    CHECK(rig.driver->get_slewing());
    REQUIRE(rig.jog(1, 0.0) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    CHECK(rig.until([&] { return rig.ra_tracks(); }, 5s));
    CHECK(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #3903: the Dec jog that ended the goto is over when the board refuses the RA jog, so no end of a jog is left to start
// the drive. Tracking reads false, and Dec does not run on at the DeclinationRate, which its jog had restored.
TEST_CASE("SkyWatcher async - Tracking reads false when an RA MoveAxis fails after a Dec one ended a GoTo (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    GotoRig rig;
    REQUIRE(rig.call([&] { rig.driver->set_declination_rate(30.0); }) == 0);
    rig.start_goto_under_way();
    rig.mount.set_stop_ramp_ms(0);
    REQUIRE(rig.jog(1, 0.5) == 0);
    rig.run_for(500ms);
    rig.mount.set_stop_ramp_ms(2000);
    InFlight ra(rig, [&] { rig.driver->move_axis(0, 0.5); });
    REQUIRE_FALSE(ra.ready());
    rig.mount.set_stop_ramp_ms(0);
    REQUIRE(rig.jog(1, 0.0) == 0);
    REQUIRE(rig.until([&] { return rig.mount.axis_running(2) && std::abs(rig.axis_rate(2, 100ms)) < 0.1; }, 1s));
    REQUIRE_FALSE(ra.ready());
    rig.mount.reject_start_motion(1, 1);
    CHECK(ra.code() != 0);
    rig.run_for(2s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);  // not a no-op: it starts both axes
    CHECK(rig.ra_tracks());
    CHECK(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #3903: the restart after an RA jog is refused, and Tracking reads false. Dec ran on at the DeclinationRate then, and
// a Tracking=false was a no-op over it. When Dec does not take its stop either, Tracking stays true, so that one stops
// it.
TEST_CASE("SkyWatcher async - a refused tracking restart after a MoveAxis stops the Dec offset (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const bool dec_refuses = GENERATE(false, true);
    CAPTURE(dec_refuses);
    GotoRig rig;
    REQUIRE(rig.call([&] { rig.driver->set_declination_rate(30.0); }) == 0);
    REQUIRE(rig.jog(0, 0.5) == 0);
    rig.run_for(1s);
    REQUIRE(rig.mount.axis_running(2));
    rig.mount.reject_start_motion(1, 1);
    if (dec_refuses) rig.mount.reject_ramped_stops(2, 1);
    REQUIRE(rig.jog(0, 0.0) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    rig.run_for(2s);
    CHECK(rig.driver->get_tracking() == dec_refuses);
    CHECK(rig.mount.axis_running(2) == dec_refuses);
    REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #3903: the stop of the Dec jog went out, but nothing can wait for its end and start the RA drive of the ended goto.
TEST_CASE("SkyWatcher async - Tracking reads false when the stop of a Dec MoveAxis cannot restore RA (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    GotoRig rig;
    rig.start_goto_under_way();
    REQUIRE(rig.jog(1, 0.5) == 0);
    rig.run_for(1s);
    sw::set_move_axis_stop_spawn_for_testing(*rig.driver, [](const std::function<void()>&) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK(rig.jog(1, 0.0) != 0);
    sw::set_move_axis_stop_spawn_for_testing(*rig.driver, nullptr);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_tracking());
    REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

// #3903: Tracking=false takes RA from the jog that ended the search. No jog runs then, and both axes still ramp down
// from the search speed: Slewing read false, because a search phase runs in speed mode as tracking does.
TEST_CASE("SkyWatcher async - Slewing stays true when Tracking=false takes RA from a MoveAxis in a search (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    HomeRig rig;
    rig.search_until(HomeRig::Moment::Detect);
    rig.run_for(300ms);
    rig.mount.set_stop_ramp_ms(2000);
    InFlight jog(rig, [&] { rig.driver->move_axis(0, 0.5); });
    REQUIRE_FALSE(jog.ready());
    rig.run_for(200ms);
    InFlight off(rig, [&] { rig.driver->set_tracking(false); });
    const auto at_rest = [&] { return !rig.mount.axis_running(1) && !rig.mount.axis_running(2); };
    CHECK(steps_not_slewing(rig, at_rest) == 0);
    CHECK(jog.code() != 0);
    CHECK(off.code() == 0);
    rig.check_search_is_over(false);
    rig.driver->set_connected(false);
}

// #3903: a client repeats MoveAxis(axis, 0), as on a key release. The second stop replaced the first one's wait for the
// other axis of the ended goto, and Slewing read false while that axis still ramped down.
TEST_CASE("SkyWatcher async - Slewing stays true over a second stop of the MoveAxis that ended a GoTo (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    GotoRig rig;
    rig.start_goto_under_way();
    REQUIRE(rig.jog(axis, 0.05) == 0);
    rig.run_for(1s);
    REQUIRE(rig.mount.axis_in_goto(2 - axis));
    rig.mount.set_axis_running(axis + 1, false);
    rig.mount.set_stop_ramp_ms(1500);
    rig.driver->move_axis(axis, 0.0);
    rig.run_for(200ms);
    rig.driver->move_axis(axis, 0.0);
    CHECK(steps_not_slewing(rig, [&] { return !rig.mount.axis_in_goto(2 - axis); }) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing() && rig.ra_tracks(); }, 5s));
    CHECK(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// #3903: the jog ended the search on a silent link, and the link is back. The client sends its next command before a
// repeated stop has taken effect. It took one axis and ended the repeated stop for both: the other one ran on at the
// search speed, with Slewing false. In the last form the command fails too, so it has not stopped its own axis either.
TEST_CASE("SkyWatcher async - a command after a MoveAxis failed in a silent search leaves no axis unseen (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    enum class Next : std::uint8_t { OtherAxis, SameAxis, Tracking, Pulse, RefusedStop };
    const auto next = GENERATE(Next::OtherAxis, Next::SameAxis, Next::Tracking, Next::Pulse, Next::RefusedStop);
    const int axis = GENERATE(0, 1);
    CAPTURE(static_cast<int>(next), axis);
    HomeRig rig;
    rig.search_until(HomeRig::Moment::Detect);
    rig.run_for(300ms);
    // No stop takes effect until the command below has been sent.
    const auto ignore_stops = [&](int ramped, int instant) {
        for (const int channel : {1, 2}) {
            rig.mount.ignore_ramped_stops(channel, ramped);
            rig.mount.ignore_instant_stops(channel, instant);
        }
    };
    ignore_stops(1000, 1000);
    rig.mount.set_silent(true);
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->move_axis(axis, 0.5); }) != 0);
    ignore_stops(0, 1000);
    rig.mount.set_silent(false);
    int jogged = -1;
    const auto send = [&] {
        if (next == Next::Tracking) return rig.driver->set_tracking(true);
        // On the axis of the failed MoveAxis: a pulse on the other one is refused until that has stopped.
        if (next == Next::Pulse) return rig.driver->pulse_guide(axis == 0 ? 2 : 0, 500);
        jogged = next == Next::OtherAxis ? 1 - axis : axis;
        rig.driver->move_axis(jogged, 0.5);
    };
    // Refused until a good reply ends the fault.
    const auto fault_ends = [&] {
        return alpacacore::test::error_code_of([&] { static_cast<void>(rig.driver->get_slewing()); }) == 0;
    };
    REQUIRE(rig.until(fault_ends, 1s));
    if (next == Next::RefusedStop) rig.mount.reject_ramped_stops(axis + 1, 1);
    REQUIRE((rig.mount.axis_running(1) && rig.mount.axis_running(2)));
    if (next == Next::RefusedStop) {
        CHECK(rig.call(send) != 0);
        jogged = -1;
    } else {
        CHECK(rig.call(send) == 0);
    }
    ignore_stops(0, 0);
    if (jogged >= 0) {
        rig.run_for(1s);
        CHECK(rig.driver->get_slewing());
        REQUIRE(rig.jog(jogged, 0.0) == 0);
    }
    // Neither axis turns faster than the drive once Slewing reads false.
    REQUIRE(rig.until(
        [&] {
            bool slewing = true;
            static_cast<void>(alpacacore::test::error_code_of([&] { slewing = rig.driver->get_slewing(); }));
            return !slewing;
        },
        10s));
    rig.run_for(1s);
    CHECK(std::abs(rig.axis_rate(1, 2s)) < 0.01);
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.ra_tracks() == rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// #3903: the two jogs in a search again. The stop of the RA jog went out before the Dec jog failed, so no end of a jog
// is left that would stop Dec, which had taken none of the stops.
TEST_CASE("SkyWatcher async - a MoveAxis that fails while the other one stops leaves no axis running (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    HomeRig rig;
    rig.search_until(HomeRig::Moment::Detect);
    rig.run_for(300ms);
    rig.mount.set_stop_ramp_ms(1000);
    rig.mount.ignore_ramped_stops(2, 2);
    InFlight ra(rig, [&] { rig.driver->move_axis(0, 0.5); });
    REQUIRE_FALSE(ra.ready());
    InFlight dec(rig, [&] { rig.driver->move_axis(1, 0.5); });
    CHECK(ra.code() == 0);
    rig.run_for(2s);
    rig.mount.set_stop_ramp_ms(4000);
    REQUIRE_FALSE(dec.ready());
    REQUIRE(rig.jog(0, 0.0) == 0);
    CHECK(dec.code() != 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 10s));
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// #3903: a rate write that turns RA back from a retrograde rate waits for RA to stop. A guide pulse there made a full
// start of its own, which took RA from the write: it failed with "superseded". On a board that takes a rate with no new
// start (the EQ-AL55i), the pulse leaves the start to the write.
TEST_CASE("SkyWatcher async - a rate write that turns RA round holds when a PulseGuide meets it (#3903)",
          "[skywatcher][async][pulseguide][goto-safety]") {
    const int direction = GENERATE(2, 3);
    CAPTURE(direction);
    GotoRig rig{FakeMountProfile::eq_al55i()};
    REQUIRE(rig.call([&] { rig.driver->set_right_ascension_rate(3.0); }) == 0);
    rig.run_for(2s);
    REQUIRE(rig.axis_rate(1, 2s) < 0.0);
    rig.mount.set_stop_ramp_ms(400);
    InFlight write(rig, [&] { rig.driver->set_right_ascension_rate(0.0); });
    REQUIRE_FALSE(write.ready());
    rig.driver->pulse_guide(direction, 300);
    CHECK(write.code() == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 10s));
    rig.run_for(2s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_turns_at_the_drive_rate());
    rig.driver->set_connected(false);
}

// #3903: a MoveAxis that waits for its axis has it. After a jog had ended a goto, a rate write in the wait of the other
// jog took Dec from it, or changed the RA rate in place: the ":J" sent RA on to the target of the ended goto.
TEST_CASE("SkyWatcher async - a rate write leaves a MoveAxis that waits after an ended GoTo its axis (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    enum class Write : std::uint8_t { RightAscensionRate, TrackingRate, DeclinationRate };
    const auto kind = GENERATE(Write::RightAscensionRate, Write::TrackingRate, Write::DeclinationRate);
    CAPTURE(static_cast<int>(kind));
    const int axis = kind == Write::DeclinationRate ? 1 : 0;  // the axis that the write moves
    GotoRig rig;
    rig.start_goto_under_way();
    REQUIRE(rig.jog(1 - axis, 0.5) == 0);
    rig.run_for(1s);
    REQUIRE(rig.mount.axis_in_goto(axis + 1));
    rig.mount.set_stop_ramp_ms(1500);
    InFlight jog(rig, [&] { rig.driver->move_axis(axis, 1.0); });
    REQUIRE_FALSE(jog.ready());
    rig.run_for(200ms);
    const int starts = rig.mount.start_count(axis + 1);
    CHECK(rig.call([&] {
        if (kind == Write::RightAscensionRate) rig.driver->set_right_ascension_rate(0.5);
        if (kind == Write::TrackingRate) rig.driver->set_tracking_rate(1);
        if (kind == Write::DeclinationRate) rig.driver->set_declination_rate(-15.0);
    }) == 0);
    REQUIRE_FALSE(jog.ready());
    CHECK(rig.mount.start_count(axis + 1) == starts);
    CHECK(jog.code() == 0);
    rig.run_for(500ms);
    CHECK(std::abs(std::abs(rig.axis_rate(axis + 1, 2s)) - 1.0) < 0.05);
    // The ends of the jogs apply the rate.
    rig.mount.set_stop_ramp_ms(0);
    REQUIRE(rig.jog(axis, 0.0) == 0);
    REQUIRE(rig.jog(1 - axis, 0.0) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing() && rig.ra_tracks(); }, 5s));
    rig.run_for(1s);
    if (kind == Write::RightAscensionRate) CHECK(std::abs(rig.axis_rate(1, 10s) - 0.00209) < 0.0002);
    if (kind == Write::TrackingRate) CHECK(rig.ra_turns_at_the_drive_rate());
    if (kind == Write::DeclinationRate) CHECK(std::abs(std::abs(rig.axis_rate(2, 10s)) - 0.00417) < 0.0004);
    rig.driver->set_connected(false);
}

// #3903: the end of a Dec jog stops RA too, which ramps down from the slew speed for longer than Dec. A rate write in
// that time changed the RA rate in place: the ":J" sent RA on to the target of the ended goto, at full speed, and the
// restart of the drive timed out, with Tracking true over an RA at rest.
TEST_CASE("SkyWatcher async - a rate write while RA stops after an ended GoTo does not send it on (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const bool drive_rate = GENERATE(false, true);
    CAPTURE(drive_rate);
    GotoRig rig;
    rig.start_goto_under_way();
    REQUIRE(rig.jog(1, 0.05) == 0);
    rig.run_for(1s);
    REQUIRE(rig.mount.axis_in_goto(1));
    rig.mount.set_axis_running(2, false);  // Dec is at rest at once
    rig.mount.set_stop_ramp_ms(1500);
    rig.driver->move_axis(1, 0.0);
    rig.run_for(300ms);
    REQUIRE(rig.mount.axis_in_goto(1));
    InFlight write(rig,
                   [&] { drive_rate ? rig.driver->set_tracking_rate(1) : rig.driver->set_right_ascension_rate(0.5); });
    CHECK(rig.until([&] { return rig.ra_tracks(); }, 3s));  // the ramp that runs, or one more
    CHECK(write.code() == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 3s));
    CHECK(rig.driver->get_tracking());
    CHECK(std::abs(rig.axis_rate(1, 10s) - (drive_rate ? 0.00403 : 0.00209)) < 0.0002);
    rig.driver->set_connected(false);
}

// #3903: Tracking=false takes RA from the ended goto and waits for it to stop. A rate write or a guide pulse in that
// wait sent the ":J" that drives RA on to the target of that goto.
TEST_CASE("SkyWatcher async - nothing sends RA on while Tracking=false stops it after an ended GoTo (#3903)",
          "[skywatcher][async][moveaxis][pulseguide][goto-safety]") {
    const bool pulse = GENERATE(false, true);
    CAPTURE(pulse);
    GotoRig rig;
    rig.start_goto_under_way();
    REQUIRE(rig.jog(1, 0.5) == 0);
    rig.run_for(1s);
    REQUIRE(rig.mount.axis_in_goto(1));
    rig.mount.set_stop_ramp_ms(1500);
    InFlight off(rig, [&] { rig.driver->set_tracking(false); });
    REQUIRE_FALSE(off.ready());
    rig.run_for(200ms);
    const int starts = rig.mount.start_count(1);
    CHECK(rig.call([&] { pulse ? rig.driver->pulse_guide(2, 3000) : rig.driver->set_right_ascension_rate(0.5); }) == 0);
    CHECK(rig.until([&] { return !rig.mount.axis_running(1); }, 2s));
    CHECK(off.code() == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 10s));
    rig.run_for(1s);
    CHECK(rig.mount.start_count(1) == starts);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    REQUIRE(rig.jog(1, 0.0) == 0);
    rig.driver->set_connected(false);
}

// #3903: a rate write starts the RA drive that the ended goto left stopped, and the board refuses it. The write had
// taken the restart from the end of the Dec jog all the same: Tracking read true over an RA at rest for good.
TEST_CASE("SkyWatcher async - the end of a Dec MoveAxis starts RA after a refused rate write (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    GotoRig rig;
    rig.start_goto_under_way();
    REQUIRE(rig.jog(1, 0.1) == 0);
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(1); }, 40s));
    rig.run_for(1s);  // a poll sampled after the landing
    rig.mount.reject_start_motion(1, 1);
    CHECK(rig.call([&] { rig.driver->set_right_ascension_rate(0.5); }) != 0);
    REQUIRE_FALSE(rig.mount.axis_running(1));
    REQUIRE(rig.jog(1, 0.0) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    CHECK(rig.driver->get_tracking());
    CHECK(rig.until([&] { return rig.ra_tracks(); }, 5s));
    rig.driver->set_connected(false);
}

// #3903: the repeated stop after a failed MoveAxis stopped both axes at once. Within its 3 s the client starts the next
// search and ends it with a MoveAxis. The old stop took that one's ramp-down for its own: Slewing raised "still reports
// motion" on a mount that had obeyed every stop, and the next connect owed it one.
TEST_CASE("SkyWatcher async - a repeated stop that is over leaves the next ended search alone (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    HomeRig rig;
    rig.search_until(HomeRig::Moment::Detect);
    rig.run_for(300ms);
    rig.mount.reject_start_motion(1, 1);
    rig.mount.reject_instant_stop(1, 1);
    rig.mount.reject_instant_stop(2, 1);
    rig.mount.set_stop_ramp_ms(1000);  // past every answer of the failed MoveAxis
    CHECK(rig.call([&] { rig.driver->move_axis(0, 0.5); }) != 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 1s));
    rig.driver->find_home();
    // The step-off lands, and the hunt for the sensors runs: no target ends the ramp-down early.
    const auto hunts = [&](int channel) { return rig.mount.axis_running(channel) && !rig.mount.axis_in_goto(channel); };
    REQUIRE(rig.until([&] { return hunts(1) && hunts(2); }, 2500ms));
    rig.mount.set_stop_ramp_ms(3000);
    InFlight jog(rig, [&] { rig.driver->move_axis(1, 0.5); });
    rig.run_for(2500ms);  // past the 3 s
    CHECK_FALSE(jog.ready());
    CHECK_FALSE(rig.slewing_raises());
    CHECK(jog.code() == 0);
    REQUIRE(rig.jog(1, 0.0) == 0);
    rig.driver->set_connected(false);
}

// #3903: the route goes, every send fails, and the rebuild leaves no socket. The route comes back: the next stop is
// sent on a new socket, with no Connect in between.
TEST_CASE("SkyWatcher async - AbortSlew reaches the mount when the network route is back (#3903)",
          "[skywatcher][async][udp][abort][goto-safety]") {
    std::atomic<bool> route{true};
    auto send = [&](int fd, const char* data, std::size_t n) -> std::ptrdiff_t {
        if (!route.load()) {
            errno = ENETUNREACH;
            return -1;
        }
        return ::send(fd, data, n, MSG_NOSIGNAL);
    };
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(
        0, endpoint(mount), 51.477833, -0.0015, 42.0,
        std::make_unique<sw::SkyWatcherProtocolWrapper>(sw::SkyWatcherProtocolWrapper::SerialRead{},
                                                        sw::SkyWatcherProtocolWrapper::SerialWrite{}, send),
        {}, clock);
    driver->set_connected(true);
    sw::set_status_poll_paused_for_testing(*driver, true);  // one exchange at a time, on this thread
    mount.set_stop_ramp_ms(0);
    driver->move_axis(1, 1.0);
    REQUIRE(mount.axis_running(2));
    bool limited = false;
    int refused = 0;
    {
        const NoFreeDescriptors none;
        limited = none.ok();
        route = false;
        refused = alpacacore::test::error_code_of([&] { driver->abort_slew(); });
    }
    REQUIRE(limited);
    CHECK(refused == alpacacore::AlpacaError::DriverException);
    REQUIRE(mount.axis_running(2));
    route = true;
    finish_on_clock(clock, [&] { driver->abort_slew(); });
    CHECK_FALSE(mount.axis_running(2));
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

namespace {

// The local port of a socket: the rebuilt one may get the old descriptor number.
int local_port(int fd) {
    sockaddr_in addr{};
    socklen_t len = sizeof(addr);
    return ::getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &len) == 0 ? ntohs(addr.sin_port) : -1;
}

}  // namespace

// #3903: the interface got a new address while the link was dirty, so the resync probe is the first frame to meet the
// socket that no longer sends. Without the rebuild every attempt ends at its probe and the command never goes out.
TEST_CASE("SkyWatcher async - a UDP resync probe on a stale socket rebuilds the socket (#3903)",
          "[skywatcher][async][udp]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    int stale_port = 0;
    int last_port = 0;
    auto send = [&](int fd, const char* data, std::size_t n) -> std::ptrdiff_t {
        last_port = local_port(fd);
        if (last_port == stale_port) {
            errno = ENETUNREACH;
            return -1;
        }
        return ::send(fd, data, n, MSG_NOSIGNAL);
    };
    sw::SkyWatcherProtocolWrapper proto{{}, {}, send};
    sw::ConnectionInfo info = endpoint(mount);
    info.response_timeout_ms = 400;  // real time: a loaded machine can hold a reply back
    REQUIRE(proto.connect(info));
    mount.set_silent(true);
    REQUIRE(alpacacore::test::error_code_of([&] { static_cast<void>(proto.inquire_position(1)); }) ==
            alpacacore::AlpacaError::DriverException);
    mount.set_silent(false);
    mount.set_counts(1, 0x812345);
    const int probes = mount.frames_seen('e');
    stale_port = last_port;
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { CHECK(proto.inquire_position(1) == 0x812345); }, &message) == 0);
    CAPTURE(message);
    CHECK(last_port != stale_port);
    CHECK(mount.frames_seen('e') > probes);  // the probe, on the new socket
    proto.disconnect();
}

namespace {

int code_of(const std::function<void()>& fn, std::string* message = nullptr) {
    return alpacacore::test::error_code_of(fn, message);
}

// A thread factory that a slot cannot start a body with.
std::thread no_thread(const std::function<void()>&) {
    throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
}

}  // namespace

// #3921: the renewal stopped the old MoveAxis and the board refused the new one, so none is left. Slewing, the time
// limit and the lease book say so, and Tracking when RA was the axis. A DeclinationRate offset ends with Tracking.
TEST_CASE("SkyWatcher async - a second MoveAxis that the board refuses ends the first one (#3921)",
          "[skywatcher][async][moveaxis][move-axis-lease]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    GotoRig rig;
    if (axis == 0) REQUIRE(rig.call([&] { rig.driver->set_declination_rate(30.0); }) == 0);
    rig.driver->set_move_axis_time_limit(5s);
    auto& book = rig.driver->move_axis_leases();
    REQUIRE(rig.jog(axis, 1.0) == 0);
    book.note_move_axis("client-1", axis, 1.0, std::chrono::steady_clock::now(), book.generation());
    rig.mount.reject_start_motion(axis + 1, 1);
    CHECK(rig.jog(axis, 2.0) != 0);
    CHECK_FALSE(book.move_axis_running());
    rig.run_for(1s);
    CHECK_FALSE(rig.mount.axis_running(axis + 1));
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.driver->get_tracking() == (axis == 1));
    CHECK(rig.mount.axis_running(2 - axis) == (axis == 1));
    rig.run_for(8s);
    CHECK_FALSE(rig.slewing_raises());
    rig.driver->set_connected(false);
}

// #3921: no stop gets through, so the first MoveAxis runs on. It keeps Slewing, its hold on the axis and a time limit.
TEST_CASE("SkyWatcher async - a second MoveAxis whose stop is lost leaves the axis its time limit (#3921)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    REQUIRE(rig.jog(1, 1.0) == 0);
    rig.mount.lose_frames("KL");
    CHECK(code_of([&] { rig.driver->move_axis(1, 2.0); }) != 0);
    rig.mount.lose_frames("");
    rig.run_for(1s);
    REQUIRE(rig.mount.axis_running(2));
    CHECK(rig.driver->get_slewing());
    std::string refusal;
    CHECK(code_of([&] { rig.driver->pulse_guide(0, 100); }, &refusal) == alpacacore::AlpacaError::InvalidOperation);
    CHECK(refusal.find("an axis MoveAxis is moving") != std::string::npos);
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 10s));
    CHECK(rig.until([&] { return rig.slewing_raises(); }, 5s));
    rig.driver->set_connected(false);
}

// #3921: a MoveAxis(axis, 0) that never reached the board dropped the time limit, with the axis still moving.
TEST_CASE("SkyWatcher async - a MoveAxis stop that is lost leaves the MoveAxis its time limit (#3921)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    REQUIRE(rig.jog(axis, 1.0) == 0);
    rig.mount.lose_frames("KL");
    CHECK(code_of([&] { rig.driver->move_axis(axis, 0.0); }) != 0);
    rig.mount.lose_frames("");
    rig.run_for(1s);
    REQUIRE(rig.mount.axis_running(axis + 1));
    CHECK(rig.driver->get_slewing());
    CHECK(rig.until([&] { return !rig.mount.axis_running(axis + 1); }, 10s));
    CHECK(rig.until([&] { return rig.slewing_raises(); }, 5s));
    rig.driver->set_connected(false);
}

// #3921: the same with an AbortSlew that the board refuses on the axis of the MoveAxis.
TEST_CASE("SkyWatcher async - an AbortSlew that the board refuses leaves the MoveAxis its time limit (#3921)",
          "[skywatcher][async][moveaxis][abort][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    REQUIRE(rig.jog(axis, 1.0) == 0);
    rig.mount.reject_instant_stop(axis + 1, 1);
    CHECK(rig.call([&] { rig.driver->abort_slew(); }) != 0);
    rig.run_for(1s);
    REQUIRE(rig.mount.axis_running(axis + 1));
    CHECK(rig.driver->get_slewing());
    CHECK(rig.until([&] { return !rig.mount.axis_running(axis + 1); }, 10s));
    CHECK(rig.until([&] { return rig.slewing_raises(); }, 5s));
    rig.driver->set_connected(false);
}

// #3921: an AbortSlew takes the axis from a second MoveAxis that waits for the first one to stop, and its own stop is
// refused. That MoveAxis then stops the axis itself: answered, it is over; refused too, it keeps a time limit.
TEST_CASE("SkyWatcher async - a second MoveAxis that a failed AbortSlew overtook stops the axis (#3921)",
          "[skywatcher][async][moveaxis][abort][goto-safety]") {
    const int refusals = GENERATE(1, 2);
    CAPTURE(refusals);
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    REQUIRE(rig.jog(1, 1.0) == 0);
    rig.mount.ignore_ramped_stops(2, 1);  // the stop of the second MoveAxis is answered and the axis runs on
    const int stops = rig.mount.stop_count(2);
    InFlight renewal(rig, [&] { rig.driver->move_axis(1, 2.0); });
    REQUIRE(wait_until([&] { return rig.mount.stop_count(2) > stops; }, 5s));
    rig.mount.reject_instant_stop(2, refusals);
    CHECK(code_of([&] { rig.driver->abort_slew(); }) != 0);
    REQUIRE(rig.until([&] { return renewal.ready(); }, 2s));
    CHECK(renewal.code() != 0);
    if (refusals == 1) {
        CHECK_FALSE(rig.mount.axis_running(2));
        CHECK_FALSE(rig.driver->get_slewing());
        rig.run_for(8s);
        CHECK_FALSE(rig.slewing_raises());
    } else {
        REQUIRE(rig.mount.axis_running(2));
        CHECK(rig.driver->get_slewing());
        CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 10s));
    }
    rig.driver->set_connected(false);
}

// #3921: the start of an RA MoveAxis has stopped the drive when an AbortSlew that fails on Dec ends it. Nothing turns
// RA, so Tracking says so, and a Tracking=true starts it.
TEST_CASE("SkyWatcher async - an RA MoveAxis that a failed AbortSlew overtook turns Tracking off (#3921)",
          "[skywatcher][async][moveaxis][abort]") {
    GotoRig rig;
    rig.mount.set_stop_ramp_ms(1000);
    const int stops = rig.mount.stop_count(1);
    InFlight jog(rig, [&] { rig.driver->move_axis(0, 1.0); });
    REQUIRE(wait_until([&] { return rig.mount.stop_count(1) > stops; }, 5s));
    rig.mount.reject_instant_stop(2, 1);
    CHECK(code_of([&] { rig.driver->abort_slew(); }) != 0);
    REQUIRE(rig.until([&] { return jog.ready(); }, 2s));
    CHECK(jog.code() != 0);
    rig.run_for(2s);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.driver->get_slewing());
    REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

// #3921: a disconnect stops the axes itself. A MoveAxis that waited for its axis meanwhile sends no stop after it and
// starts no time limit.
TEST_CASE("SkyWatcher async - a MoveAxis that a disconnect overtook leaves the stop to the disconnect (#3921)",
          "[skywatcher][async][moveaxis]") {
    std::atomic<int> limits{0};  // outlives the driver
    GotoRig rig;
    rig.mount.set_stop_ramp_ms(1000);
    sw::set_move_axis_cap_spawn_for_testing(*rig.driver, [&](std::function<void()> body) {
        limits.fetch_add(1);
        return std::thread(std::move(body));
    });
    const int stops = rig.mount.stop_count(1);
    InFlight jog(rig, [&] { rig.driver->move_axis(0, 1.0); });
    REQUIRE(wait_until([&] { return rig.mount.stop_count(1) > stops; }, 5s));
    rig.driver->set_connected(false);  // the clock stands still, so the MoveAxis waits until it is over
    REQUIRE_FALSE(jog.ready());
    CHECK(jog.code() == alpacacore::AlpacaError::NotConnected);
    CHECK(limits.load() == 0);
    sw::set_move_axis_cap_spawn_for_testing(*rig.driver, nullptr);
}

// #3921: the wait for the first MoveAxis to stop reaches its deadline in a sleep, and a goto takes the axes in that
// sleep. The second MoveAxis has lost the axis: it must not stop the goto's.
TEST_CASE("SkyWatcher async - a MoveAxis that times out after a goto took its axis leaves the goto alone (#3921)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    GotoRig rig;
    REQUIRE(rig.jog(1, 1.0) == 0);
    rig.mount.ignore_ramped_stops(2, 1);  // answered, and the axis runs on
    // One struct: with two results the callback is too big for std::function's own storage, and clang-tidy then reports
    // a leak in InFlight that is none.
    struct {
        int code = 0;
        std::string error;
    } got;
    InFlight renewal(rig, [&] { got.code = code_of([&] { rig.driver->move_axis(1, 2.0); }, &got.error); });
    rig.run_for(4950ms);  // the stop-wait's 5 s end in the next sleep
    REQUIRE_FALSE(renewal.ready());
    rig.start_goto_under_way();
    REQUIRE(renewal.ready());
    CHECK(renewal.code() == 0);
    CHECK(got.code != 0);
    CHECK(got.error == "Motion superseded before dispatch");
    CHECK(rig.until([&] { return !rig.mount.axis_in_goto(2) && !rig.driver->get_slewing(); }, 120s));
    CHECK(rig.on_target());
    rig.driver->set_connected(false);
}

// #3921: Tracking=false takes RA from a second MoveAxis whose own stop the board has answered. No MoveAxis is left:
// no Slewing, nothing in the lease book, and no time limit that would raise an error later.
TEST_CASE("SkyWatcher async - a second MoveAxis that a Tracking write overtook ends the first one (#3921)",
          "[skywatcher][async][moveaxis][move-axis-lease]") {
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    REQUIRE(rig.jog(0, 1.0) == 0);
    auto& book = rig.driver->move_axis_leases();
    book.note_move_axis("client-1", 0, 1.0, std::chrono::steady_clock::now(), book.generation());
    rig.mount.set_stop_ramp_ms(1000);
    const int stops = rig.mount.stop_count(1);
    InFlight renewal(rig, [&] { rig.driver->move_axis(0, 2.0); });
    REQUIRE(wait_until([&] { return rig.mount.stop_count(1) > stops; }, 5s));
    REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    REQUIRE(rig.until([&] { return renewal.ready(); }, 2s));
    CHECK(renewal.code() != 0);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(book.move_axis_running());
    rig.run_for(8s);
    CHECK_FALSE(rig.slewing_raises());
    rig.driver->set_connected(false);
}

// #3921: the Dec leg of the goto that an RA MoveAxis ended runs on when AbortSlew's stop is refused. It stays with the
// MoveAxis, whose end stops it.
TEST_CASE("SkyWatcher async - a failed AbortSlew leaves the ended goto's other axis to the MoveAxis (#3921)",
          "[skywatcher][async][moveaxis][abort][goto-safety]") {
    GotoRig rig;
    rig.start_goto_under_way();
    REQUIRE(rig.jog(0, 1.0) == 0);
    REQUIRE(rig.mount.axis_in_goto(2));
    rig.mount.reject_instant_stop(2, 1);
    CHECK(rig.call([&] { rig.driver->abort_slew(); }) != 0);
    rig.run_for(200ms);
    REQUIRE(rig.mount.axis_in_goto(2));
    std::string refusal;
    CHECK(code_of([&] { rig.driver->pulse_guide(0, 100); }, &refusal) == alpacacore::AlpacaError::InvalidOperation);
    CHECK(refusal.find("while a slew") != std::string::npos);
    REQUIRE(rig.jog(0, 0.0) == 0);
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #3921: AbortSlew ended the pulse and its stop of Dec was refused. No flag says that Dec still moves, so the stop is
// owed to the next connect.
TEST_CASE("SkyWatcher async - a stop that a failed AbortSlew could not send is owed to the next connect (#3921)",
          "[skywatcher][async][pulse][abort][goto-safety]") {
    GotoRig rig;
    rig.driver->pulse_guide(0, 5000);
    REQUIRE(rig.until([&] { return rig.mount.axis_running(2); }, 5s));
    rig.mount.reject_instant_stop(2, 1);
    CHECK(rig.call([&] { rig.driver->abort_slew(); }) != 0);
    REQUIRE(rig.mount.axis_running(2));
    rig.mount.reject_ramped_stops(2, 10);
    rig.driver->set_connected(false);
    REQUIRE(rig.mount.axis_running(2));  // the board refused the disconnect's own stop too
    rig.mount.reject_ramped_stops(2, 0);
    REQUIRE(rig.call([&] { rig.driver->set_connected(true); }) == 0);
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

namespace {

// With no status poll the frame ages past the bound, which is a lost link.
void lose_link(GotoRig& rig) {
    sw::set_status_poll_paused_for_testing(*rig.driver, true);
    rig.run_for(alpacacore::util::kLinkStalenessBound + 1s);
    REQUIRE_FALSE(rig.driver->get_connected());
}

void reconnect(GotoRig& rig) {
    REQUIRE(rig.call([&] { rig.driver->set_connected(true); }) == 0);
    sw::set_status_poll_paused_for_testing(*rig.driver, false);
}

// The link is lost during a Dec MoveAxis, and the board refuses the stop that the next connect sends.
void reconnect_with_refused_stop(GotoRig& rig) {
    REQUIRE(rig.jog(1, 1.0) == 0);
    lose_link(rig);
    rig.mount.reject_ramped_stops(2, 1);
    reconnect(rig);
}

// A short link loss while RA tracks: nothing is owed, so the connect sends RA no stop.
void require_tracks_through_link_loss(GotoRig& rig) {
    REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing() && rig.ra_tracks(); }, 5s));
    rig.run_for(5s);  // the stop check has ended
    lose_link(rig);
    const int stops = rig.mount.stop_count(1);
    reconnect(rig);
    CHECK(rig.mount.stop_count(1) == stops);
    CHECK(rig.ra_tracks());
}

}  // namespace

// #3921: a stop is owed, from an AbortSlew that failed or from a relink whose stop was refused. The AbortSlew after it
// was answered on both axes, so nothing is owed any more and a short link loss leaves the tracking axis running.
TEST_CASE("SkyWatcher async - an answered AbortSlew settles the stop that an earlier failure owed (#3921)",
          "[skywatcher][async][abort][goto-safety]") {
    const bool relink = GENERATE(false, true);
    CAPTURE(relink);
    GotoRig rig;
    if (relink) {
        reconnect_with_refused_stop(rig);
        REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);  // takes RA from the relink's stop check
    } else {
        rig.mount.reject_instant_stop(2, 1);
        CHECK(rig.call([&] { rig.driver->abort_slew(); }) != 0);
    }
    REQUIRE(rig.call([&] { rig.driver->abort_slew(); }) == 0);
    require_tracks_through_link_loss(rig);
    rig.driver->set_connected(false);
}

// #3921: the stop check sent the refused stop again and saw both axes at rest, so nothing is owed any more.
TEST_CASE("SkyWatcher async - a stop that the stop check verified is no longer owed (#3921)",
          "[skywatcher][async][abort][goto-safety]") {
    const bool relink = GENERATE(false, true);
    CAPTURE(relink);
    GotoRig rig;
    if (relink) {
        reconnect_with_refused_stop(rig);
        REQUIRE(rig.mount.axis_running(2));
    } else {
        rig.start_goto_under_way();
        for (const int axis : {1, 2}) rig.mount.reject_instant_stop(axis, 2);  // the AbortSlew's and the body's
        CHECK(rig.call([&] { rig.driver->abort_slew(); }) != 0);
    }
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(2) && !rig.driver->get_slewing(); }, 5s));
    require_tracks_through_link_loss(rig);
    rig.driver->set_connected(false);
}

namespace {

// The service is killed and started again: no stop of the old driver reaches the board.
void restart_killed_service(GotoRig& rig) {
    rig.mount.lose_frames("KL");
    rig.driver.reset();
    rig.mount.lose_frames("");
    rig.driver = sw::create_skywatcher_telescope(0, endpoint(rig.mount), 51.477833, -0.0015, 42.0, {}, {}, rig.clock);
    rig.driver->set_connected(true);
    REQUIRE(rig.clock.wait_for_waiters(kPollerWaiter, kRendezvous));
}

// A DeclinationRate offset that outlived its session: both axes turn, and the new session knows neither. The connect
// sends no stop.
void connect_over_dec_offset(GotoRig& rig, bool killed) {
    REQUIRE(rig.call([&] { rig.driver->set_declination_rate(10.0); }) == 0);
    REQUIRE(rig.mount.axis_running(2));
    const int stops = rig.mount.stop_count(1) + rig.mount.stop_count(2);
    if (killed) {
        restart_killed_service(rig);
    } else {
        lose_link(rig);
        reconnect(rig);
    }
    rig.run_for(1s);
    REQUIRE(rig.mount.stop_count(1) + rig.mount.stop_count(2) == stops);
    REQUIRE(rig.ra_tracks());
    REQUIRE(rig.mount.axis_running(2));
    REQUIRE_FALSE(rig.driver->get_tracking());
    REQUIRE(rig.driver->get_declination_rate() == 0.0);
}

// Tracking=true stops that Dec, but the board only answers the stop: Tracking is on and Dec still turns.
void track_over_dec_that_turns(GotoRig& rig) {
    rig.mount.ignore_ramped_stops(2, 1);
    REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    REQUIRE(rig.driver->get_tracking());
    REQUIRE(rig.mount.axis_running(2));
}

}  // namespace

// #4394: only AbortSlew stopped that Dec. Tracking=false stopped RA alone (#4009), also with Tracking on.
TEST_CASE("SkyWatcher async - Tracking=false stops a Dec offset that outlived its session (#4394)",
          "[skywatcher][async][relink][goto-safety]") {
    const bool killed = GENERATE(false, true);
    const bool tracking_on_first = GENERATE(false, true);
    CAPTURE(killed, tracking_on_first);
    GotoRig rig;
    connect_over_dec_offset(rig, killed);
    if (tracking_on_first) track_over_dec_that_turns(rig);
    REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.run_for(1s);
    const int stops = rig.mount.stop_count(2);
    REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    CHECK(rig.mount.stop_count(2) == stops);  // at rest: a no-op again
    rig.driver->set_connected(false);
}

// #4394: Tracking read true and DeclinationRate 0 while Dec drifted on.
TEST_CASE("SkyWatcher async - Tracking=true stops a Dec offset that outlived its session (#4394)",
          "[skywatcher][async][relink][goto-safety]") {
    const bool killed = GENERATE(false, true);
    const bool tracking_already_on = GENERATE(false, true);
    CAPTURE(killed, tracking_already_on);
    GotoRig rig;
    connect_over_dec_offset(rig, killed);
    if (tracking_already_on) track_over_dec_that_turns(rig);
    rig.mount.clear_motion_log();
    REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_turns_at_the_drive_rate());
    const std::vector<std::string> log = rig.mount.motion_log();
    REQUIRE_FALSE(log.empty());
    CHECK(log.front() == ":K2");  // before RA stops and starts
    CHECK(std::count_if(log.begin(), log.end(), [](const std::string& frame) { return frame[2] == '2'; }) == 1);
    // Dec has been read at rest: the next Tracking=true sends nothing at all.
    sw::set_status_poll_paused_for_testing(*rig.driver, true);
    rig.run_for(500ms);
    const int frames = rig.mount.frames_seen();
    REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    CHECK(rig.mount.frames_seen() == frames);
    sw::set_status_poll_paused_for_testing(*rig.driver, false);
    rig.driver->set_connected(false);
}

// #4394: DeclinationRate already reads 0, so that write was a no-op over a Dec that turned.
TEST_CASE("SkyWatcher async - DeclinationRate=0 stops a Dec offset that outlived its session (#4394)",
          "[skywatcher][async][relink][goto-safety]") {
    const bool tracking_on_first = GENERATE(false, true);
    CAPTURE(tracking_on_first);
    GotoRig rig;
    connect_over_dec_offset(rig, false);
    if (tracking_on_first) track_over_dec_that_turns(rig);
    REQUIRE(rig.call([&] { rig.driver->set_declination_rate(0.0); }) == 0);
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.ra_tracks());
    CHECK(rig.driver->get_tracking() == tracking_on_first);
    rig.driver->set_connected(false);
}

// #4394: a client ends its session with both writes, faster than the next status poll. Tracking=false finds the RA that
// outlived its session in the last poll (#4009), so the stop of Dec must leave that poll valid.
TEST_CASE("SkyWatcher async - Tracking=false right after DeclinationRate=0 stops both leftover axes (#4394)",
          "[skywatcher][async][relink][goto-safety]") {
    GotoRig rig;
    connect_over_dec_offset(rig, false);
    sw::set_status_poll_paused_for_testing(*rig.driver, true);
    rig.run_for(500ms);
    REQUIRE(rig.call([&] { rig.driver->set_declination_rate(0.0); }) == 0);
    CHECK_FALSE(rig.mount.axis_running(2));
    REQUIRE(rig.ra_tracks());
    REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    CHECK_FALSE(rig.mount.axis_running(1));
    sw::set_status_poll_paused_for_testing(*rig.driver, false);
    rig.driver->set_connected(false);
}

// #4394: the board refuses the stop, or the status read before it. The call fails, and the next one tries again. A
// Tracking=true that fails here has not started RA.
TEST_CASE("SkyWatcher async - a refused stop of a Dec that outlived its session is sent again (#4394)",
          "[skywatcher][async][relink][goto-safety]") {
    enum class Write : std::uint8_t { TrackingOff, TrackingOn, RateZero };
    const auto write = GENERATE(Write::TrackingOff, Write::TrackingOn, Write::RateZero);
    const bool status_fails = GENERATE(false, true);
    CAPTURE(static_cast<int>(write), status_fails);
    GotoRig rig;
    connect_over_dec_offset(rig, false);
    sw::set_status_poll_paused_for_testing(*rig.driver, true);  // the poll reads the status too
    rig.run_for(500ms);
    const auto send = [&] {
        return rig.call([&] {
            if (write == Write::RateZero) {
                rig.driver->set_declination_rate(0.0);
            } else {
                rig.driver->set_tracking(write == Write::TrackingOn);
            }
        });
    };
    const int stops = rig.mount.stop_count(2);
    const int ra_starts = rig.mount.start_count(1);
    if (status_fails) {
        rig.mount.fail_status_replies(2, 1);
    } else {
        rig.mount.reject_ramped_stops(2, 1);
    }
    CHECK(send() != 0);
    CHECK(rig.mount.stop_count(2) == stops);
    REQUIRE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK(rig.mount.start_count(1) == ra_starts);
    REQUIRE(send() == 0);
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.driver->get_tracking() == (write == Write::TrackingOn));
    sw::set_status_poll_paused_for_testing(*rig.driver, false);
    rig.driver->set_connected(false);
}

// #4394: a command that has Dec keeps it from its claim on, before the axis has come to rest for it.
TEST_CASE("SkyWatcher async - a Tracking write leaves a Dec that outlived its session to a newer command (#4394)",
          "[skywatcher][async][relink][moveaxis][goto-safety]") {
    enum class Owner : std::uint8_t { MoveAxis, PulseGuide, Park };
    const auto owner = GENERATE(Owner::MoveAxis, Owner::PulseGuide, Owner::Park);
    const bool tracking_on = GENERATE(false, true);
    CAPTURE(static_cast<int>(owner), tracking_on);
    GotoRig rig;
    connect_over_dec_offset(rig, false);
    const int stops = rig.mount.stop_count(2);
    const int starts = rig.mount.start_count(2);
    // A Park refuses Tracking=true.
    const int tracking_code =
        tracking_on && owner == Owner::Park ? static_cast<int>(alpacacore::AlpacaError::InvalidWhileParked) : 0;
    rig.mount.set_stop_ramp_ms(1500);
    std::future<int> command = async_on_clock(rig.clock, [&] {
        return alpacacore::test::worker_code_of([&] {
            if (owner == Owner::MoveAxis) rig.driver->move_axis(1, 1.0);
            if (owner == Owner::PulseGuide) rig.driver->pulse_guide(0, 5000);
            if (owner == Owner::Park) rig.driver->park();
        });
    });
    const GotoRig::Drain drain{rig.clock, command};
    REQUIRE(rig.until([&] { return rig.mount.stop_count(2) == stops + 1; }, 5s));
    REQUIRE(rig.mount.start_count(2) == starts);
    REQUIRE(rig.call([&] { rig.driver->set_declination_rate(0.0); }) == 0);
    REQUIRE(rig.call([&] { rig.driver->set_tracking(tracking_on); }) == tracking_code);
    CHECK(rig.mount.stop_count(2) == stops + 1);  // the command's own stop
    REQUIRE(rig.until([&] { return rig.mount.start_count(2) == starts + 1; }, 5s));
    REQUIRE(rig.until([&] { return command.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK(command.get() == 0);
    REQUIRE(rig.call([&] { rig.driver->set_tracking(tracking_on); }) == tracking_code);
    CHECK(rig.mount.stop_count(2) == stops + 1);
    CHECK(rig.mount.axis_running(2));
    REQUIRE(rig.call([&] { rig.driver->abort_slew(); }) == 0);
    rig.driver->set_connected(false);
}

// #4394: only a Dec that has turned since the connect counts, and the board says whether it still does.
TEST_CASE("SkyWatcher async - a Tracking write leaves a Dec that came to rest after the connect alone (#4394)",
          "[skywatcher][async][relink][goto-safety]") {
    GotoRig rig;
    connect_over_dec_offset(rig, false);
    const int stops = rig.mount.stop_count(2);
    const bool tracking_on = GENERATE(false, true);
    CAPTURE(tracking_on);
    SECTION("the last poll is older than the rest") {
        sw::set_status_poll_paused_for_testing(*rig.driver, true);
        rig.run_for(500ms);
        rig.mount.set_axis_running(2, false);
        REQUIRE(rig.call([&] { rig.driver->set_tracking(tracking_on); }) == 0);
        CHECK(rig.mount.stop_count(2) == stops);
        sw::set_status_poll_paused_for_testing(*rig.driver, false);
    }
    SECTION("a new DeclinationRate has Dec") {
        track_over_dec_that_turns(rig);
        REQUIRE(rig.call([&] { rig.driver->set_declination_rate(5.0); }) == 0);
        REQUIRE(rig.mount.stop_count(2) == stops + 2);
        REQUIRE(rig.call([&] { rig.driver->set_tracking(tracking_on); }) == 0);
        CHECK(rig.mount.axis_running(2) == tracking_on);
        REQUIRE(rig.call([&] { rig.driver->set_declination_rate(0.0); }) == 0);
        CHECK(rig.mount.stop_count(2) == stops + 3);  // the new offset's own stop, none for the old one
        CHECK_FALSE(rig.mount.axis_running(2));
    }
    SECTION("Dec turns again, from another controller") {
        rig.mount.set_axis_running(2, false);
        rig.run_for(500ms);
        rig.mount.set_axis_running(2, true);
        rig.run_for(500ms);
        REQUIRE(rig.call([&] { rig.driver->set_tracking(tracking_on); }) == 0);
        CHECK(rig.mount.stop_count(2) == stops);
        CHECK(rig.mount.axis_running(2));
    }
    rig.driver->set_connected(false);
}

// #4394: a Dec in GOTO mode is no DeclinationRate offset: a goto runs there that this session did not start.
TEST_CASE("SkyWatcher async - Tracking and DeclinationRate writes leave a Dec in GOTO mode alone (#4394)",
          "[skywatcher][async][relink][goto-safety]") {
    GotoRig rig;
    const auto write_all = [&] {
        for (const bool tracking : {false, true, true, false}) {
            CAPTURE(tracking);
            REQUIRE(rig.call([&] { rig.driver->set_tracking(tracking); }) == 0);
            REQUIRE(rig.call([&] { rig.driver->set_declination_rate(0.0); }) == 0);
        }
    };
    SECTION("found by the first connect") {
        rig.start_goto_under_way();
        restart_killed_service(rig);
        const int stops = rig.mount.stop_count(2);
        REQUIRE(rig.mount.axis_in_goto(2));
        write_all();
        CHECK(rig.mount.axis_in_goto(2));
        // Another controller turns Dec at a speed before a poll reads it at rest: not what the connect left either.
        rig.mount.set_axis_running(2, true);
        write_all();
        CHECK(rig.mount.axis_running(2));
        CHECK(rig.mount.stop_count(2) == stops);
    }
    SECTION("started by another controller over the old offset") {
        connect_over_dec_offset(rig, false);
        const int stops = rig.mount.stop_count(2);
        rig.mount.set_axis_running(2, true, /*speed_mode=*/false);
        write_all();
        CHECK(rig.mount.axis_running(2));
        CHECK(rig.mount.stop_count(2) == stops);
    }
    rig.driver->set_connected(false);
}

// #3921: the board starts the axis and nothing it answers arrives, the stop's answer included. That counts as a start.
TEST_CASE("SkyWatcher async - a MoveAxis whose start and stop go unanswered keeps Slewing and a time limit (#3921)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    const int starts = rig.mount.start_count(2);
    rig.mount.ignore_instant_stops(2, 3);
    rig.mount.set_reply_hook([&] {
        if (rig.mount.start_count(2) <= starts) return;
        rig.mount.ignore_ramped_stops(2, 10);
        rig.mount.set_silent(true);
    });
    CHECK(code_of([&] { rig.driver->move_axis(1, 1.0); }) != 0);
    rig.mount.set_reply_hook({});
    rig.mount.ignore_instant_stops(2, 0);
    rig.mount.ignore_ramped_stops(2, 0);
    rig.mount.set_silent(false);
    REQUIRE(rig.until([&] { return rig.driver->get_link_fault().empty(); }, 2s));
    REQUIRE(rig.mount.axis_running(2));
    CHECK(rig.driver->get_slewing());
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 10s));
    rig.driver->set_connected(false);
}

// #3921: the body that waits for a stopped MoveAxis to come to rest ends it. A failed AbortSlew has not taken it over.
TEST_CASE("SkyWatcher async - a failed AbortSlew leaves the end of a stopped MoveAxis to its stop (#3921)",
          "[skywatcher][async][moveaxis][abort]") {
    GotoRig rig;
    REQUIRE(rig.jog(1, 1.0) == 0);
    rig.mount.set_stop_ramp_ms(1000);
    rig.driver->move_axis(1, 0.0);
    rig.mount.reject_instant_stop(2, 1);
    CHECK(code_of([&] { rig.driver->abort_slew(); }) != 0);
    CHECK(rig.driver->get_slewing());
    CHECK(rig.until([&] { return !rig.mount.axis_running(2) && !rig.driver->get_slewing(); }, 5s));
    rig.driver->set_connected(false);
}

// #3921: the limit guard cannot start, and the stop that follows is refused. The MoveAxis still has its time limit.
TEST_CASE("SkyWatcher async - a MoveAxis with no limit guard whose stop is refused keeps its time limit (#3921)",
          "[skywatcher][async][moveaxis][limits][goto-safety]") {
    GotoRig rig(FakeMountProfile::wave_100i(), far_floor());
    rig.driver->set_move_axis_time_limit(5s);
    sw::set_limit_guard_spawn_for_testing(*rig.driver, [&](const std::function<void()>& body) -> std::thread {
        rig.mount.reject_ramped_stops(2, 1);
        return no_thread(body);
    });
    CHECK(rig.jog(1, 1.0) == alpacacore::AlpacaError::DriverException);
    REQUIRE(rig.mount.axis_running(2));
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 10s));
    rig.driver->set_connected(false);
}

// #3921: neither the time limit nor its stop, or neither the start nor the stop after it, is answered. The axis may
// run, so the motion limits watch it, also when nothing moved before.
TEST_CASE("SkyWatcher async - a MoveAxis that the driver could not stop is watched by the motion limits (#3921)",
          "[skywatcher][async][moveaxis][limits][goto-safety]") {
    const bool limit_refused = GENERATE(true, false);
    CAPTURE(limit_refused);
    alpacacore::util::MotionLimits limits;
    limits.min_altitude_deg = 45.0;  // the rig starts at 47.3 degrees
    GotoRig rig{FakeMountProfile::wave_100i(), limits};
    REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    rig.run_for(5s);  // the guard of the tracking has ended
    REQUIRE(sw::detail::limit_guard_bodies_running() == 0);
    if (limit_refused) {
        sw::set_move_axis_cap_spawn_for_testing(*rig.driver, [&](const std::function<void()>& body) -> std::thread {
            rig.mount.reject_instant_stop(2, 1);
            return no_thread(body);
        });
        CHECK(rig.jog(1, -1.0) != 0);
    } else {
        const int starts = rig.mount.start_count(2);
        rig.mount.ignore_instant_stops(2, 3);
        rig.mount.set_reply_hook([&] {
            if (rig.mount.start_count(2) <= starts) return;
            rig.mount.ignore_ramped_stops(2, 10);
            rig.mount.set_silent(true);
        });
        CHECK(code_of([&] { rig.driver->move_axis(1, -1.0); }) != 0);
        rig.mount.set_reply_hook({});
        rig.mount.ignore_instant_stops(2, 0);
        rig.mount.ignore_ramped_stops(2, 0);
        rig.mount.set_silent(false);
    }
    REQUIRE(rig.mount.axis_running(2));
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 20s));  // the time limit is 60 s
    CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    rig.driver->set_connected(false);
}

// #3921: a slew, Park or FindHome takes the axis of a MoveAxis and ends its time limit. When the board refuses the
// stop, and the one after the failure too, the MoveAxis drove on with no limit. The driver now stops it.
TEST_CASE("SkyWatcher async - a slew that fails over a MoveAxis it could not stop stops it later (#3921)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const std::string command = GENERATE("GoTo", "Park", "FindHome", "refused GoTo");
    CAPTURE(command);
    GotoRig rig(FakeMountProfile::eqm35_pro());
    REQUIRE(rig.jog(1, 1.0) == 0);
    rig.mount.reject_ramped_stops(2, 1);
    rig.mount.reject_instant_stop(2, 1);
    if (command == "refused GoTo") {
        sw::set_slew_spawn_for_testing(*rig.driver, no_thread);
        CHECK(code_of([&] { rig.start_goto(); }) != 0);
    } else if (command == "GoTo") {
        rig.start_goto();
    } else {
        command == "Park" ? rig.driver->park() : rig.driver->find_home();
    }
    rig.run_for(500ms);
    REQUIRE(rig.mount.axis_running(2));
    if (command == "refused GoTo") {
        CHECK(rig.driver->get_slewing());  // the call itself reported the failure
    } else {
        CHECK(rig.until([&] { return rig.slewing_raises(); }, 5s));  // the body may start late on a busy host
    }
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 3s));  // the time limit was 60 s
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.driver->get_tracking());
    if (command == "refused GoTo") {
        CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 3s));
    }
    rig.driver->set_connected(false);
}

namespace {

// Starts `command` (GoTo, Park or FindHome) so that it fails: the board refuses Dec's start with RA on its way, or,
// `at_dispatch` false, the stop of the tracking RA before the first leg, with a DeclinationRate offset on Dec. It
// refuses the failure's own stop of `refused_axis` too, `refused_stops` times.
void fail_with_refused_stop(GotoRig& rig, const std::string& command, bool at_dispatch, int refused_axis,
                            int refused_stops = 1) {
    if (at_dispatch) {
        rig.mount.reject_start_motion(2, 1);
    } else {
        REQUIRE(rig.call([&] { rig.driver->set_declination_rate(30.0); }) == 0);
        rig.mount.reject_ramped_stops(1, 1);
    }
    rig.mount.reject_instant_stop(refused_axis, refused_stops);
    if (command == "GoTo") {
        rig.start_goto();
    } else {
        command == "Park" ? rig.driver->park() : rig.driver->find_home();
    }
    REQUIRE(rig.until([&] { return rig.slewing_raises(); }, 5s));
}

// The way to go to the park and home position, which is the count frame's zero.
constexpr double kFarFromHomeDeg = 40.0;

std::string slewing_error(GotoRig& rig) {
    try {
        static_cast<void>(rig.driver->get_slewing());
    } catch (const std::exception& e) {
        return e.what();
    }
    return {};
}

bool gave_up_on_stop(GotoRig& rig) {
    return rig.until([&] { return slewing_error(rig) == alpacacore::util::kStopNotVerifiedText; }, 10s);
}

}  // namespace

// #4395: the failed Park or FindHome kept the slew flag. Tracking read true over RA at rest, Tracking=true did nothing,
// rate writes were only stored, and an axis that still turned was left to AbortSlew. The GoTo dropped the flag but not
// Tracking, and sent no second stop either.
TEST_CASE("SkyWatcher async - a slew that fails with a refused stop stops the mount and can track again (#4395)",
          "[skywatcher][async][goto-safety]") {
    const std::string command = GENERATE("GoTo", "Park", "FindHome");
    const bool at_dispatch = GENERATE(true, false);
    const int refused_axis = GENERATE(1, 2);
    CAPTURE(command, at_dispatch, refused_axis);
    GotoRig rig(FakeMountProfile::eqm35_pro());
    rig.mount.jump_axis_degrees(1, kFarFromHomeDeg);
    rig.run_for(1s);
    fail_with_refused_stop(rig, command, at_dispatch, refused_axis);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.driver->get_at_park());
    CHECK_FALSE(rig.driver->get_at_home());
    CHECK(rig.until([&] { return !rig.mount.axis_running(1) && !rig.mount.axis_running(2); }, 3s));
    rig.run_for(5s);
    CHECK(slewing_error(rig).find("the mount may still be moving") != std::string::npos);  // until the next command
    CHECK(rig.call([&] { rig.driver->set_site_longitude(rig.driver->get_site_longitude()); }) == 0);
    if (command == "Park") CHECK(rig.call([&] { rig.driver->unpark(); }) == 0);
    REQUIRE(rig.call([&] { rig.driver->set_declination_rate(0.0); }) == 0);
    REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    CHECK(rig.ra_turns_at_the_drive_rate());
    REQUIRE(rig.call([&] { rig.driver->set_declination_rate(10.0); }) == 0);
    CHECK(std::abs(std::abs(rig.axis_rate(2, 10s)) - 10.0 / 3600.0) < 0.0003);
    REQUIRE(rig.call([&] { rig.driver->set_right_ascension_rate(0.5); }) == 0);  // half a sidereal rate slower
    CHECK(std::abs(rig.axis_rate(1, 10s) - 0.00418 / 2.0) < 0.0004);
    rig.driver->set_connected(false);
}

// #4395: a command right after the failure takes its axis from the check of the stop, which goes on for the other one.
TEST_CASE("SkyWatcher async - a command right after a slew failed with a refused stop keeps its axis (#4395)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const std::string command = GENERATE("GoTo", "Park", "FindHome");
    const std::string next = GENERATE("Tracking", "new GoTo", "MoveAxis");
    CAPTURE(command, next);
    GotoRig rig(FakeMountProfile::eqm35_pro());
    rig.mount.jump_axis_degrees(1, kFarFromHomeDeg);
    rig.run_for(1s);
    fail_with_refused_stop(rig, command, /*at_dispatch=*/true, /*refused_axis=*/1);
    REQUIRE(rig.mount.axis_in_goto(1));  // the refused stop
    if (next == "MoveAxis") {
        REQUIRE(rig.jog(1, 1.0) == 0);
        CHECK(rig.until([&] { return !rig.mount.axis_running(1); }, 3s));
        rig.run_for(5s);
        CHECK(rig.mount.axis_running(2));
        CHECK(rig.driver->get_slewing());
        REQUIRE(rig.jog(1, 0.0) == 0);
        CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
        CHECK_FALSE(rig.driver->get_tracking());
    } else {
        REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
        if (next == "new GoTo") {
            rig.start_goto();
            REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }));
            CHECK(rig.on_target());
        } else {
            rig.run_for(5s);
        }
        CHECK(rig.driver->get_tracking());
        CHECK(rig.ra_turns_at_the_drive_rate());
        CHECK_FALSE(rig.mount.axis_running(2));
    }
    rig.driver->set_connected(false);
}

// #4395: the board refuses the stops of the check too, and the driver gives up. The axis runs on at a speed, with no
// command that owns it, so the client's own stop has to reach it. In the home sensor search the axis turns at the
// search speed, also when the search fails on the other axis. The last way is a search past its deadline, with a board
// that ignores the stop.
TEST_CASE("SkyWatcher async - a Tracking write stops what a failed slew could not stop (#4395)",
          "[skywatcher][async][goto-safety]") {
    const std::string way = GENERATE("Dec offset", "Dec search", "RA search", "Dec deadline");
    const std::string write = GENERATE("Tracking=false", "Tracking=true", "DeclinationRate=0");
    const int axis = way == "RA search" ? 1 : 2;
    if (axis == 1 && write == "DeclinationRate=0") return;
    CAPTURE(way, write);
    HomeRig rig;
    if (way == "Dec offset") {
        rig.mount.jump_axis_degrees(1, kFarFromHomeDeg);
        fail_with_refused_stop(rig, GENERATE("GoTo", "Park"), /*at_dispatch=*/false, axis, 100);
        REQUIRE(gave_up_on_stop(rig));
    } else if (way == "Dec deadline") {
        rig.mount.set_home_index_degrees(axis, 3000.0);  // never found
        rig.search_until(HomeRig::Moment::Detect);
        rig.mount.ignore_instant_stops(axis, 100);
        REQUIRE(rig.until([&] { return rig.slewing_raises(); }, 400s));
    } else {
        if (axis == 2) rig.mount.jump_axis_degrees(2, -40.0);  // the other axis finds its sensor first
        rig.search_until(HomeRig::Moment::Detect);
        rig.mount.reject_ramped_stops(3 - axis, 1);  // the search's own stop there
        rig.mount.reject_instant_stop(axis, 100);
        REQUIRE(gave_up_on_stop(rig));
    }
    rig.run_for(2s);
    REQUIRE(rig.mount.axis_running(axis));
    REQUIRE_FALSE(rig.mount.axis_in_goto(axis));
    CHECK_FALSE(rig.driver->get_tracking());
    REQUIRE(rig.call([&] {
        if (write == "DeclinationRate=0") {
            rig.driver->set_declination_rate(0.0);
        } else {
            rig.driver->set_tracking(write == "Tracking=true");
        }
    }) == 0);
    rig.run_for(2s);
    if (way == "Dec offset" && write == "Tracking=true") {
        CHECK(std::abs(std::abs(rig.axis_rate(2, 10s)) - 30.0 / 3600.0) < 0.0003);  // the offset starts again
    } else {
        CHECK_FALSE(rig.mount.axis_running(2));
    }
    if (write == "Tracking=true") {
        CHECK(rig.ra_turns_at_the_drive_rate());
    } else {
        CHECK_FALSE(rig.mount.axis_running(1));
    }
    rig.mount.reject_instant_stop(axis, 0);
    rig.mount.ignore_instant_stops(axis, 0);
    rig.driver->set_connected(false);
}

// #4395: with the slew flag down, the refused stop itself is what the next connect owes.
TEST_CASE("SkyWatcher async - the refused stop of a failed Park or FindHome is owed to the next connect (#4395)",
          "[skywatcher][async][relink][goto-safety]") {
    const std::string command = GENERATE("Park", "FindHome");
    const bool gave_up = GENERATE(false, true);
    CAPTURE(command, gave_up);
    GotoRig rig(FakeMountProfile::eqm35_pro());
    rig.mount.jump_axis_degrees(2, 60.0);
    rig.run_for(1s);
    fail_with_refused_stop(rig, command, /*at_dispatch=*/false, /*refused_axis=*/2, gave_up ? 100 : 1);
    if (gave_up) REQUIRE(gave_up_on_stop(rig));
    REQUIRE(rig.mount.axis_running(2));
    rig.mount.reject_instant_stop(2, 0);
    rig.mount.reject_ramped_stops(2, 1);  // the disconnect's stop
    REQUIRE(rig.call([&] { rig.driver->set_connected(false); }) == 0);
    REQUIRE(rig.mount.axis_running(2));
    REQUIRE(rig.call([&] { rig.driver->set_connected(true); }) == 0);
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4395: a MoveAxis takes Dec during a count-frame FindHome, which runs on and waits for both axes until its deadline.
// The failure stops both, as before, and so does the check of the refused stop. That check leaves a new MoveAxis alone.
TEST_CASE("SkyWatcher async - a FindHome that fails beside a MoveAxis stops both axes (#4395)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int refused_axis = GENERATE(1, 2);
    CAPTURE(refused_axis);
    GotoRig rig(FakeMountProfile::eqm35_pro());
    rig.mount.jump_axis_degrees(1, kFarFromHomeDeg);
    rig.run_for(1s);
    rig.driver->find_home();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1); }));
    rig.driver->set_move_axis_time_limit(600s);
    REQUIRE(rig.jog(1, 0.1) == 0);
    rig.mount.set_axis_running(1, true, /*speed_mode=*/false);  // RA hangs in its goto
    // The three stops of the deadline, and the failure's own.
    rig.mount.reject_instant_stop(refused_axis, alpacacore::util::kStopResendRounds + 1);
    REQUIRE(rig.until([&] { return rig.slewing_raises(); }, 200s));
    REQUIRE(rig.mount.axis_running(refused_axis));
    CHECK(rig.until([&] { return !rig.mount.axis_running(1) && !rig.mount.axis_running(2); }, 3s));
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.driver->get_at_home());
    REQUIRE(rig.jog(1, 1.0) == 0);
    rig.run_for(5s);
    CHECK(rig.mount.axis_running(2));
    CHECK(rig.driver->get_slewing());
    REQUIRE(rig.jog(1, 0.0) == 0);
    CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    rig.driver->set_connected(false);
}

// #4395: the same for the two other failures of a GoTo: a new one whose thread does not start ends the one under way,
// and the synchronous SlewToCoordinates fails in the call.
TEST_CASE("SkyWatcher async - a GoTo that ends in its call with a refused stop sends the stop again (#4395)",
          "[skywatcher][async][slot][goto-safety]") {
    const bool synchronous = GENERATE(false, true);
    CAPTURE(synchronous);
    GotoRig rig;
    if (synchronous) {
        rig.mount.reject_start_motion(2, 1);
        rig.mount.reject_instant_stop(1, 1);
        rig.target_ra = std::fmod(rig.driver->get_sidereal_time() - 5.0 + 24.0, 24.0);
        CHECK(rig.call([&] { rig.driver->slew_to_coordinates(rig.target_ra, GotoRig::kTargetDec); }) != 0);
    } else {
        rig.start_goto_under_way();
        rig.mount.reject_instant_stop(1, 1);
        sw::set_slew_spawn_for_testing(*rig.driver, no_thread);
        CHECK(code_of([&] { rig.start_goto(); }) != 0);
        sw::set_slew_spawn_for_testing(*rig.driver, nullptr);
    }
    REQUIRE(rig.mount.axis_in_goto(1));
    CHECK(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK(rig.until([&] { return !rig.mount.axis_running(1); }, 3s));
    CHECK(std::abs(rig.driver->get_right_ascension() - rig.target_ra) > 0.1);  // stopped, not landed
    CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 3s));
    rig.driver->set_connected(false);
}

// #4395: the client does not have to wait until the check of a refused stop gives up. Tracking=false and
// DeclinationRate=0 stop Dec in the call. A command that stops Dec itself takes it from the check, and when the board
// refuses that stop too, Dec is still the client's to stop: it ran on, and Tracking=false sent nothing. The last way is
// a connect whose stop was refused.
TEST_CASE("SkyWatcher async - a Tracking write stops Dec while a refused stop is still checked (#4395)",
          "[skywatcher][async][relink][goto-safety]") {
    const std::string way = GENERATE("GoTo", "Park", "FindHome", "connect");
    const std::string next = GENERATE("Tracking=false", "DeclinationRate=0", "Tracking=true", "Sync");
    CAPTURE(way, next);
    GotoRig rig(FakeMountProfile::eqm35_pro());
    if (way == "connect") {
        reconnect_with_refused_stop(rig);
    } else {
        rig.mount.jump_axis_degrees(1, kFarFromHomeDeg);
        rig.run_for(1s);
        fail_with_refused_stop(rig, way, /*at_dispatch=*/false, /*refused_axis=*/2);
    }
    REQUIRE(rig.mount.axis_running(2));
    REQUIRE_FALSE(rig.mount.axis_in_goto(2));
    if (next == "Tracking=false" || next == "DeclinationRate=0") {
        const int stops = rig.mount.stop_count(2);
        CHECK(code_of([&] {
                  next == "Tracking=false" ? rig.driver->set_tracking(false) : rig.driver->set_declination_rate(0.0);
              }) == 0);
        CHECK(rig.mount.stop_count(2) == stops + 1);
        CHECK_FALSE(rig.mount.axis_running(2));
    } else if (next == "Tracking=true") {
        rig.mount.reject_ramped_stops(2, 1);
        CHECK(rig.call([&] { rig.driver->set_tracking(true); }) != 0);
        CHECK_FALSE(rig.driver->get_tracking());
        CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 3s));  // it left Dec to the check
    } else {
        if (way == "Park") REQUIRE(rig.call([&] { rig.driver->unpark(); }) == 0);
        rig.mount.reject_ramped_stops(2, 1);
        CHECK(rig.call([&] {
            rig.driver->sync_to_coordinates(rig.driver->get_right_ascension(), rig.driver->get_declination());
        }) != 0);
        rig.run_for(5s);
        REQUIRE(rig.mount.axis_running(2));  // the check has left it to that command
        CHECK(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
        CHECK_FALSE(rig.mount.axis_running(2));
    }
    rig.run_for(5s);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4395: the driver knew a rate for an axis whose stop was refused, and went on counting with it after the check had
// stopped the axis. The reported position then swung over a mount at rest.
TEST_CASE("SkyWatcher async - the position stands still once the check of a refused stop has stopped the mount (#4395)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const bool search = GENERATE(false, true);
    const int axis = GENERATE(0, 1);
    CAPTURE(search, axis);
    HomeRig rig;
    if (search) {
        // A MoveAxis ends the home sensor search. Its start fails, and so does the stop of both axes after it.
        rig.search_until(HomeRig::Moment::Detect);
        rig.mount.reject_ramped_stops(2 - axis, 1);
        rig.mount.reject_instant_stop(axis + 1, 1);
        CHECK(rig.jog_now(axis, 0.5) != 0);
    } else {
        // A GoTo that does not start ends the MoveAxis.
        REQUIRE(rig.jog(axis, 1.0) == 0);
        rig.mount.reject_instant_stop(axis + 1, 1);
        sw::set_slew_spawn_for_testing(*rig.driver, no_thread);
        CHECK(code_of([&] { rig.start_goto(); }) != 0);
    }
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(1) && !rig.mount.axis_running(2); }, 5s));
    rig.run_for(500ms);  // and a poll has read it
    const auto position = [&] {
        return std::pair{std::fmod(rig.driver->get_sidereal_time() - rig.driver->get_right_ascension() + 48.0, 24.0),
                         rig.driver->get_declination()};
    };
    const auto [hour_angle, dec] = position();
    double ra_swing = 0.0;
    double dec_swing = 0.0;
    for (int i = 0; i < 100; ++i) {
        rig.step();
        const auto [now_hour_angle, now_dec] = position();
        ra_swing = std::max(ra_swing, std::abs(now_hour_angle - hour_angle) * 15.0);
        dec_swing = std::max(dec_swing, std::abs(now_dec - dec));
    }
    CHECK(ra_swing < 0.005);
    CHECK(dec_swing < 0.005);
    rig.driver->set_connected(false);
}

// #4395: the board answers the stop of an AbortSlew and does not obey it. The client can stop that Dec too, when the
// check of the stop gives up and when it has no thread to run on.
TEST_CASE("SkyWatcher async - a Tracking write stops a Dec offset that an AbortSlew did not stop (#4395)",
          "[skywatcher][async][abort][goto-safety]") {
    const bool checked = GENERATE(true, false);
    CAPTURE(checked);
    GotoRig rig;
    REQUIRE(rig.call([&] { rig.driver->set_declination_rate(30.0); }) == 0);
    REQUIRE(rig.mount.axis_running(2));
    rig.mount.ignore_instant_stops(2, 100);
    if (!checked) sw::set_abort_verify_spawn_for_testing(*rig.driver, no_thread);
    REQUIRE(rig.call([&] { rig.driver->abort_slew(); }) == 0);
    REQUIRE(rig.until([&] { return rig.slewing_raises(); }, 10s));
    CHECK((slewing_error(rig) == alpacacore::util::kStopNotVerifiedText) == checked);
    rig.run_for(5s);
    REQUIRE(rig.mount.axis_running(2));
    CHECK(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.mount.axis_running(1));
    rig.mount.ignore_instant_stops(2, 0);
    rig.driver->set_connected(false);
}

// #4407: an Unpark during a Park left Tracking true over RA at rest, and Tracking=true then did nothing. In the settle
// time the park's body still had a stop of RA to send, and would have parked the mount again.
TEST_CASE("SkyWatcher async - Tracking can be turned on after an Unpark ended a Park (#4407)",
          "[skywatcher][async][park][goto-safety]") {
    const bool settling = GENERATE(false, true);
    const bool at_once = GENERATE(false, true);
    CAPTURE(settling, at_once);
    GotoRig rig(FakeMountProfile::eqm35_pro());
    rig.driver->set_slew_settle_time(10);
    rig.mount.jump_axis_degrees(1, kFarFromHomeDeg);
    rig.run_for(1s);
    rig.driver->park();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1); }));
    if (settling) {
        REQUIRE(rig.until([&] { return !rig.mount.axis_running(1) && !rig.mount.axis_running(2); }));
        rig.run_for(5s);
    }
    REQUIRE(code_of([&] { rig.driver->unpark(); }) == 0);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.driver->get_at_park());
    CHECK(rig.driver->get_slewing());  // until the check has read both axes at rest
    if (!at_once) {
        const int stops = rig.mount.stop_count(1) + rig.mount.stop_count(2);
        REQUIRE(rig.call([&] { rig.driver->unpark(); }) == 0);  // a second one does nothing
        CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 3s));
        rig.run_for(15s);
        CHECK(rig.mount.stop_count(1) + rig.mount.stop_count(2) == stops);
        CHECK_FALSE(rig.mount.axis_running(1));
        CHECK_FALSE(rig.mount.axis_running(2));
    }
    REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 3s));
    rig.run_for(15s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_turns_at_the_drive_rate());
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_at_park());
    rig.start_goto();
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }));
    CHECK(rig.on_target());
    rig.driver->set_connected(false);
}

// #4407: an Unpark while the Park still waits for the axes to stop. The ended Park must send neither its goto nor a
// stop of its own, which would end a tracking that the client starts at once.
TEST_CASE("SkyWatcher async - an Unpark ends a Park that still waits for the axes to stop (#4407)",
          "[skywatcher][async][park][goto-safety]") {
    const bool track_at_once = GENERATE(false, true);
    CAPTURE(track_at_once);
    GotoRig rig(FakeMountProfile::eqm35_pro());
    rig.mount.jump_axis_degrees(1, kFarFromHomeDeg);
    rig.run_for(1s);
    rig.mount.set_stop_ramp_ms(1000);
    const int ramps = rig.mount.frames_seen('K');
    const int targets = rig.mount.frames_seen('S');
    rig.driver->park();
    REQUIRE(rig.until([&] { return rig.mount.frames_seen('K') > ramps; }));
    REQUIRE(rig.mount.axis_running(1));
    REQUIRE(code_of([&] { rig.driver->unpark(); }) == 0);
    if (track_at_once) REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    rig.run_for(15s);
    CHECK(rig.mount.frames_seen('S') == targets);
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_park());
    CHECK(rig.driver->get_tracking() == track_at_once);
    CHECK(rig.mount.axis_running(1) == track_at_once);
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4407: the same settle time, ended by an AbortSlew. AtPark went true when the settle time had passed.
TEST_CASE("SkyWatcher async - an AbortSlew in the settle time of a Park leaves AtPark false (#4407)",
          "[skywatcher][async][park][goto-safety]") {
    GotoRig rig(FakeMountProfile::eqm35_pro());
    rig.driver->set_slew_settle_time(10);
    rig.mount.jump_axis_degrees(1, kFarFromHomeDeg);
    rig.run_for(1s);
    rig.driver->park();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1); }));
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(1) && !rig.mount.axis_running(2); }));
    rig.run_for(5s);
    REQUIRE_FALSE(rig.driver->get_at_park());
    REQUIRE(code_of([&] { rig.driver->abort_slew(); }) == 0);
    rig.run_for(15s);
    CHECK_FALSE(rig.driver->get_at_park());
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.driver->get_slewing());
    REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    CHECK(rig.ra_turns_at_the_drive_rate());
    rig.driver->set_connected(false);
}

// #4407: the board refuses the stop of the Unpark, or answers it and goes on. The axis ran on to the park position.
TEST_CASE("SkyWatcher async - an Unpark that does not stop the Park sends the stop again (#4407)",
          "[skywatcher][async][park][relink][goto-safety]") {
    const int axis = GENERATE(1, 2);
    const bool refused = GENERATE(true, false);
    const bool gives_up = GENERATE(false, true);
    CAPTURE(axis, refused, gives_up);
    GotoRig rig(FakeMountProfile::eqm35_pro());
    rig.mount.jump_axis_degrees(1, kFarFromHomeDeg);
    rig.mount.jump_axis_degrees(2, kFarFromHomeDeg);
    rig.run_for(1s);
    rig.driver->park();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1) && rig.mount.axis_in_goto(2); }));
    const int stops = gives_up ? 100 : 1;
    refused ? rig.mount.reject_instant_stop(axis, stops) : rig.mount.ignore_instant_stops(axis, stops);
    REQUIRE(rig.call([&] { rig.driver->unpark(); }) == 0);
    REQUIRE(rig.mount.axis_in_goto(axis));
    CHECK_FALSE(rig.mount.axis_running(3 - axis));
    CHECK(rig.driver->get_slewing());
    if (!gives_up) {
        CHECK(rig.until([&] { return !rig.mount.axis_running(axis); }, 3s));
        CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 3s));
    } else {
        REQUIRE(gave_up_on_stop(rig));
        refused ? rig.mount.reject_instant_stop(axis, 0) : rig.mount.ignore_instant_stops(axis, 0);
        rig.mount.set_axis_running(axis, true);  // it still turns at the next connect
        rig.mount.reject_ramped_stops(axis, 1);  // the disconnect's stop
        REQUIRE(rig.call([&] { rig.driver->set_connected(false); }) == 0);
        REQUIRE(rig.mount.axis_running(axis));
        REQUIRE(rig.call([&] { rig.driver->set_connected(true); }) == 0);
        CHECK_FALSE(rig.mount.axis_running(axis));
    }
    rig.driver->set_connected(false);
}

// #4407: with no Park under way, an Unpark still only clears AtPark. It sends nothing and leaves Tracking as it is.
TEST_CASE("SkyWatcher async - an Unpark with no Park under way leaves the mount alone (#4407)",
          "[skywatcher][async][park]") {
    const bool parked = GENERATE(false, true);
    CAPTURE(parked);
    GotoRig rig(FakeMountProfile::eqm35_pro());
    if (parked) {
        rig.driver->park();
        REQUIRE(rig.until([&] { return rig.driver->get_at_park(); }));
        rig.run_for(1s);
    }
    const auto sent = [&] {
        int frames = 0;
        for (const char command : {'G', 'H', 'I', 'J', 'K', 'L', 'S'}) frames += rig.mount.frames_seen(command);
        return frames;
    };
    const int before = sent();
    REQUIRE(code_of([&] { rig.driver->unpark(); }) == 0);
    CHECK_FALSE(rig.driver->get_at_park());
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.driver->get_tracking() == !parked);
    rig.run_for(5s);
    CHECK(sent() == before);
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.driver->get_tracking() == !parked);
    CHECK(rig.ra_tracks() == !parked);
    rig.driver->set_connected(false);
}

namespace {

// The board answers each stop of `axis` (0 RA, 1 Dec) and the axis turns on, or it obeys again.
void ignore_stops(GotoRig& rig, int axis, bool ignore) {
    rig.mount.ignore_instant_stops(axis + 1, ignore ? 1000 : 0);
    rig.mount.ignore_ramped_stops(axis + 1, ignore ? 1000 : 0);
}

// A MoveAxis runs into its time limit and the board ignores that stop: until the driver gives up on it, or only until
// the first stop is out.
void run_into_ignored_limit(GotoRig& rig, int axis, bool gave_up = true) {
    rig.driver->set_move_axis_time_limit(5s);
    REQUIRE(rig.jog(axis, -1.0) == 0);
    ignore_stops(rig, axis, true);
    const int stops = rig.mount.frames_seen('L');
    REQUIRE(rig.until(
        [&] {
            return gave_up ? slewing_error(rig).find("the stop failed: ") != std::string::npos
                           : rig.mount.frames_seen('L') > stops;
        },
        15s));
    REQUIRE(rig.mount.axis_running(axis + 1));
}

// A Disconnect joins a stop that still waits for its axis on the clock, so the clock runs on until it returns.
void end_session(GotoRig& rig, bool link_lost) {
    if (link_lost) {
        lose_link(rig);
        return;
    }
    auto done = std::async(std::launch::async, [&] { rig.driver->set_connected(false); });
    REQUIRE(rig.clock.drain_until([&] { return done.wait_for(0s) == std::future_status::ready; }, kClockStep, 20s));
    REQUIRE_NOTHROW(done.get());
}

// The board obeys again. The next connect sends the axis, which still turns, one stop and has nothing left to send: an
// axis that another client starts after that session is left alone.
void require_stopped_by_next_connect(GotoRig& rig, int axis) {
    REQUIRE(rig.mount.axis_running(axis + 1));
    ignore_stops(rig, axis, false);
    const int stops = rig.mount.stop_count(axis + 1);
    reconnect(rig);
    CHECK(rig.mount.stop_count(axis + 1) == stops + 1);
    CHECK_FALSE(rig.mount.axis_running(axis + 1));
    end_session(rig, false);
    rig.mount.set_axis_running(axis + 1, true);
    reconnect(rig);
    CHECK(rig.mount.axis_running(axis + 1));
    rig.driver->set_connected(false);
}

}  // namespace

// #4408: the board answers the stop of a time limit and ignores it. It ignores the next stop too, that of the
// Disconnect or one that ends the MoveAxis, so nobody has seen the axis at rest when the session ends. The next connect
// sent no stop, and kept the axis as one that tracks.
TEST_CASE("SkyWatcher async - the next connect stops an axis that ignored its time limit and the stop after it (#4408)",
          "[skywatcher][async][moveaxis][relink][goto-safety]") {
    // "in the check": the driver still repeats the stop of the time limit. A lost link owes the stop of a MoveAxis that
    // still runs anyway (#2407); the last five end the MoveAxis.
    const std::string then = GENERATE("Disconnect in the check", "Disconnect", "MoveAxis 0 in the check", "MoveAxis 0",
                                      "AbortSlew", "MoveAxis", "AbortSlew and a MoveAxis");
    const bool link_lost = then.starts_with("Disconnect") ? false : GENERATE(false, true);
    const int axis = GENERATE(0, 1);
    CAPTURE(then, link_lost, axis);
    GotoRig rig;
    run_into_ignored_limit(rig, axis, !then.ends_with(" in the check"));
    if (then.starts_with("MoveAxis 0")) {
        REQUIRE(rig.jog(axis, 0.0) == 0);
        rig.run_for(12s);  // its wait for the axis has ended, and the one for the drive
    } else if (then == "AbortSlew") {
        REQUIRE(rig.call([&] { rig.driver->abort_slew(); }) == 0);
    } else if (then == "MoveAxis") {
        CHECK(rig.jog(axis, 0.5) != 0);  // the axis does not stop for it
    } else if (then == "AbortSlew and a MoveAxis") {
        // The MoveAxis takes its axis from the check of the AbortSlew, which then verifies the other axis alone.
        REQUIRE(rig.call([&] { rig.driver->abort_slew(); }) == 0);
        CHECK(rig.jog(axis, 0.5) != 0);
        rig.run_for(12s);
    }
    end_session(rig, link_lost);
    require_stopped_by_next_connect(rig, axis);
}

// #4408: the same for a command that takes the axes from the MoveAxis, sends its stop first and then fails.
TEST_CASE("SkyWatcher async - the next connect stops an axis that ignored its time limit and a failed command (#4408)",
          "[skywatcher][async][moveaxis][relink][goto-safety]") {
    const std::string command = GENERATE("GoTo", "GoTo with no thread", "Park", "FindHome", "Sync");
    const bool link_lost = GENERATE(false, true);
    const int axis = GENERATE(0, 1);
    CAPTURE(command, link_lost, axis);
    GotoRig rig(FakeMountProfile::eqm35_pro());
    run_into_ignored_limit(rig, axis);
    if (command == "GoTo with no thread") {
        sw::set_slew_spawn_for_testing(*rig.driver, no_thread);
        CHECK(code_of([&] { rig.start_goto(); }) != 0);
        sw::set_slew_spawn_for_testing(*rig.driver, nullptr);
    } else if (command == "Sync") {  // refused while the MoveAxis runs
        REQUIRE(rig.jog(axis, 0.0) == 0);
        rig.run_for(12s);
        CHECK(rig.call([&] {
            rig.driver->sync_to_coordinates(rig.driver->get_right_ascension(), rig.driver->get_declination());
        }) != 0);
    } else {
        if (command == "GoTo") {
            rig.start_goto();
        } else {
            command == "Park" ? rig.driver->park() : rig.driver->find_home();
        }
        const std::string failed = command == "GoTo" ? "SlewToCoordinatesAsync failed: " : command + " failed: ";
        REQUIRE(rig.until([&] { return slewing_error(rig).find(failed) != std::string::npos; }, 15s));
    }
    end_session(rig, link_lost);
    require_stopped_by_next_connect(rig, axis);
}

// #4408: the motion limits stop a MoveAxis through the same stop as the client, also one whose time limit is over.
TEST_CASE("SkyWatcher async - the next connect stops an axis that ignored its time limit and a motion limit (#4408)",
          "[skywatcher][async][moveaxis][limits][relink][goto-safety]") {
    alpacacore::util::MotionLimits limits;
    limits.min_altitude_deg = 30.0;  // the rig starts at 47.3 degrees
    GotoRig rig{FakeMountProfile::wave_100i(), limits};
    run_into_ignored_limit(rig, 1);
    const int stops = rig.mount.frames_seen('K');
    REQUIRE(rig.until([&] { return rig.mount.frames_seen('K') > stops; }, 20s));
    rig.run_for(12s);  // and its wait for the axis has ended
    end_session(rig, false);
    require_stopped_by_next_connect(rig, 1);
}

// #4408: the board ignores the stop of the connect too, or refuses it, and the client disconnects again. The stop is
// owed until the axis has been seen at rest.
TEST_CASE("SkyWatcher async - an ignored time limit stays owed when the connect cannot stop the axis either (#4408)",
          "[skywatcher][async][moveaxis][relink][goto-safety]") {
    const std::string connect_stop = GENERATE("ignored", "ignored, check over", "refused");
    CAPTURE(connect_stop);
    GotoRig rig;
    run_into_ignored_limit(rig, 1);
    end_session(rig, false);
    if (connect_stop == "refused") rig.mount.reject_ramped_stops(2, 1);
    reconnect(rig);
    REQUIRE(rig.mount.axis_running(2));
    CHECK(rig.driver->get_slewing());
    if (connect_stop == "ignored, check over") REQUIRE(gave_up_on_stop(rig));
    end_session(rig, false);
    require_stopped_by_next_connect(rig, 1);
}

// #4408: a stop that the check could not verify is owed after the Disconnect, also when the axis has come to rest since
// (a maintainer decision). Slewing raises that failure until the next command.
TEST_CASE("SkyWatcher async - a time limit that was not verified is owed after a Disconnect at rest (#4408)",
          "[skywatcher][async][moveaxis][relink][goto-safety]") {
    GotoRig rig;
    run_into_ignored_limit(rig, 1);
    rig.mount.set_axis_running(2, false);
    rig.run_for(2s);  // the polls see it
    CHECK(rig.slewing_raises());
    end_session(rig, false);
    rig.mount.set_axis_running(2, true);
    require_stopped_by_next_connect(rig, 1);
}

// #4408: an axis that was seen at rest after the time limit owes nothing, and neither does one whose MoveAxis ended
// with no time limit. The next connect leaves the GOTO of another client alone.
TEST_CASE("SkyWatcher async - the next connect owes no stop once a time limit is done with (#4408)",
          "[skywatcher][async][moveaxis][relink][goto-safety]") {
    const std::string then = GENERATE("verified", "MoveAxis 0", "polls", "AbortSlew", "new MoveAxis", "GoTo", "Park",
                                      "FindHome", "connect", "no limit");
    const int axis = GENERATE(0, 1);
    CAPTURE(then, axis);
    GotoRig rig(FakeMountProfile::eqm35_pro());
    const int channel = axis + 1;
    // The AbortSlew would wait for RA itself to restart the drive.
    if (then == "AbortSlew") REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    if (then == "no limit") {
        REQUIRE(rig.jog(axis, -1.0) == 0);
    } else if (then == "verified") {
        rig.driver->set_move_axis_time_limit(5s);
        REQUIRE(rig.jog(axis, -1.0) == 0);
        REQUIRE(rig.until([&] { return slewing_error(rig).find("the driver stopped it") != std::string::npos; }, 15s));
    } else {
        run_into_ignored_limit(rig, axis);
        ignore_stops(rig, axis, false);
    }
    // Where the driver reads the axis at rest itself, no poll does it first. Slewing holds until it did.
    if (then == "MoveAxis 0" || then == "AbortSlew") sw::set_status_poll_paused_for_testing(*rig.driver, true);
    if (then == "MoveAxis 0") {
        REQUIRE(rig.jog(axis, 0.0) == 0);
        REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    } else if (then == "polls") {  // nothing else waits for the axis
        sw::set_move_axis_stop_spawn_for_testing(*rig.driver, no_thread);
        CHECK(rig.jog(axis, 0.0) != 0);
        rig.run_for(2s);
    } else if (then == "AbortSlew") {
        ignore_stops(rig, axis, true);  // the board obeys the repeated stop of the check
        REQUIRE(rig.call([&] { rig.driver->abort_slew(); }) == 0);
        REQUIRE(rig.driver->get_slewing());
        ignore_stops(rig, axis, false);
        REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 10s));
    } else if (then == "new MoveAxis") {
        REQUIRE(rig.jog(axis, -1.0) == 0);
    } else if (then == "connect") {
        rig.mount.set_axis_running(channel, false);
        end_session(rig, false);
        sw::set_status_poll_paused_for_testing(*rig.driver, true);
        REQUIRE(rig.call([&] { rig.driver->set_connected(true); }) == 0);
    } else if (then == "GoTo" || then == "Park" || then == "FindHome") {
        if (then == "GoTo") {
            rig.start_goto();
        } else {
            then == "Park" ? rig.driver->park() : rig.driver->find_home();
        }
        REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(channel); }, 15s));
    }
    if (then == "no limit" || then == "new MoveAxis") {  // the board ignores the stop of the client this time
        ignore_stops(rig, axis, true);
        REQUIRE(rig.jog(axis, 0.0) == 0);
        rig.run_for(12s);
    }
    end_session(rig, false);
    ignore_stops(rig, axis, false);
    rig.mount.set_axis_running(channel, true, /*speed_mode=*/false);
    const int stops = rig.mount.stop_count(channel);
    reconnect(rig);
    rig.run_for(1s);
    CHECK(rig.mount.stop_count(channel) == stops);
    CHECK(rig.mount.axis_running(channel));
    rig.driver->set_connected(false);
}

// #4408: the same for the tracking that a connect after a short link loss keeps (#521). The record of the time limit
// outlived the stop that the board obeyed, and the connect stopped a healthy mount.
TEST_CASE("SkyWatcher async - a short link loss leaves tracking on once a time limit is done with (#4408)",
          "[skywatcher][async][moveaxis][relink][goto-safety]") {
    const std::string then = GENERATE("MoveAxis 0", "GoTo");
    const int axis = GENERATE(0, 1);
    CAPTURE(then, axis);
    GotoRig rig;
    run_into_ignored_limit(rig, axis);
    ignore_stops(rig, axis, false);
    if (then == "MoveAxis 0") {
        REQUIRE(rig.jog(axis, 0.0) == 0);
    } else {
        rig.start_goto_under_way();
        REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }));
    }
    require_tracks_through_link_loss(rig);
    rig.driver->set_connected(false);
}

// #4408: a poll took its sample before the MoveAxis started, and its frame arrives after the time limit. The rest in it
// is not that of the axis after the stop.
TEST_CASE("SkyWatcher async - a frame from before a MoveAxis does not settle its time limit (#4408)",
          "[skywatcher][async][moveaxis][relink][goto-safety]") {
    alpacacore::test::Latch frame;
    std::atomic<bool> hold{true};
    GotoRig rig;
    const alpacacore::test::ReleaseLatchOnExit release{frame};
    sw::set_status_poll_after_sample_hook_for_testing(*rig.driver, [&] {
        if (hold.exchange(false)) frame.block();
    });
    rig.clock.advance(100ms);
    REQUIRE(frame.wait_entered());
    rig.driver->set_move_axis_time_limit(5s);
    REQUIRE(code_of([&] { rig.driver->move_axis(1, -1.0); }) == 0);
    ignore_stops(rig, 1, true);
    const int stops = rig.mount.frames_seen('L');
    REQUIRE(rig.clock.wait_for_waiters(1, kRendezvous));  // the time limit: the poll is held
    rig.clock.advance(5s);
    REQUIRE(wait_until([&] { return rig.mount.frames_seen('L') > stops; }, 10s));
    sw::set_move_axis_stop_spawn_for_testing(*rig.driver, no_thread);
    CHECK(code_of([&] { rig.driver->move_axis(1, 0.0); }) != 0);
    frame.release();
    rig.run_for(1s);
    REQUIRE(rig.mount.axis_running(2));
    end_session(rig, false);
    require_stopped_by_next_connect(rig, 1);
}

// #3921: a stop waits for room in its slot with the locks free, and a new MoveAxis takes the axis there. The stop's
// body starts after it, or not at all, and must leave the new one its Slewing and its time limit.
TEST_CASE("SkyWatcher async - a MoveAxis stop whose check starts late leaves a newer MoveAxis alone (#3921)",
          "[skywatcher][async][moveaxis][slot][goto-safety]") {
    const bool refused = GENERATE(false, true);
    CAPTURE(refused);
    FakeSlotGate gate;
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(10s);
    gate.close();
    sw::set_move_axis_stop_spawn_for_testing(*rig.driver, gate.spawn());
    for (int i = 0; i < 4; ++i) {  // three stale bodies and a current one
        REQUIRE(rig.jog(1, 1.0) == 0);
        REQUIRE(rig.jog(1, 0.0) == 0);
    }
    REQUIRE(rig.jog(1, 1.0) == 0);
    int stopped = 0;
    std::thread stop([&] { stopped = alpacacore::test::worker_code_of([&] { rig.driver->move_axis(1, 0.0); }); });
    const bool waiting = rig.clock.wait_for_waiter_thread(stop.get_id(), kRendezvous);
    int newer = -1;
    std::thread jog([&] { newer = alpacacore::test::worker_code_of([&] { rig.driver->move_axis(1, 2.0); }); });
    jog.join();
    if (refused) {
        // The slot is changed while the start waits in it: the factory is read when room appears.
        sw::set_move_axis_stop_spawn_for_testing(*rig.driver, no_thread);
    }
    gate.release();
    stop.join();
    sw::set_move_axis_stop_spawn_for_testing(*rig.driver, nullptr);
    REQUIRE(waiting);
    REQUIRE(newer == 0);
    CHECK((stopped != 0) == refused);
    rig.run_for(7s);  // the late check gives up after 5 s, and the time limit is not reached
    CHECK(rig.mount.axis_running(2));
    CHECK(rig.driver->get_slewing());
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 15s));
    rig.driver->set_connected(false);
}

// #3921: the stop went out and the driver ended the MoveAxis, but the call throws, so no route notes it in the lease
// book: a time limit that cannot start, and a check of the stop that cannot start.
TEST_CASE("SkyWatcher async - a MoveAxis that the driver ends as the call throws leaves the lease book (#3921)",
          "[skywatcher][async][moveaxis][slot][move-axis-lease]") {
    const bool limit = GENERATE(false, true);
    CAPTURE(limit);
    GotoRig rig;
    auto& book = rig.driver->move_axis_leases();
    REQUIRE(rig.jog(1, 1.0) == 0);
    book.note_move_axis("client-1", 1, 1.0, std::chrono::steady_clock::now(), book.generation());
    if (limit) {
        sw::set_move_axis_cap_spawn_for_testing(*rig.driver, no_thread);
        CHECK(rig.jog(1, 2.0) != 0);
    } else {
        sw::set_move_axis_stop_spawn_for_testing(*rig.driver, no_thread);
        CHECK(rig.jog(1, 0.0) != 0);
    }
    CHECK_FALSE(book.move_axis_running());
    rig.run_for(1s);
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

namespace {

struct ReleaseOnExit {
    alpacacore::test::Latch& latch;
    ~ReleaseOnExit() { latch.release(); }
};

}  // namespace

// #3921: both legs run on after two AbortSlews whose stops the board refused. The driver stops them itself, and Slewing
// says so until they rest. The slew took RA from the drive, so Tracking is off after it.
TEST_CASE("SkyWatcher async - a slew whose AbortSlew was refused twice is stopped by the driver (#3921)",
          "[skywatcher][async][abort][goto-safety]") {
    const std::string slew = GENERATE("GoTo", "Park", "FindHome");
    CAPTURE(slew);
    GotoRig rig(FakeMountProfile::eqm35_pro());
    if (slew == "GoTo") {
        rig.start_goto_under_way();
    } else {
        rig.mount.jump_axis_degrees(1, 60.0);
        rig.mount.jump_axis_degrees(2, 60.0);
        slew == "Park" ? rig.driver->park() : rig.driver->find_home();
        REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1) && rig.mount.axis_in_goto(2); }));
    }
    for (const int axis : {1, 2}) rig.mount.reject_instant_stop(axis, 3);  // each AbortSlew's and the body's
    for (int i = 0; i < 2; ++i) {
        CHECK(rig.call([&] { rig.driver->abort_slew(); }) != 0);
        rig.run_for(200ms);  // the cancelled body has ended
        REQUIRE(rig.mount.axis_in_goto(1));
        REQUIRE(rig.mount.axis_in_goto(2));
        CHECK(rig.driver->get_slewing());
    }
    CHECK(rig.until([&] { return !rig.mount.axis_running(1) && !rig.mount.axis_running(2); }, 3s));
    CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 3s));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// #4018: the board loses the stop of one axis (it refuses the ":L", or acknowledges it and drives on), and the client's
// next command moves the other one. Nobody but the stop check ends the slew's leg on the first axis, so that command
// takes only its own axis from the check: the stop goes out again to the first axis, and never to the other.
TEST_CASE("SkyWatcher async - a command on one axis leaves the lost stop of the other to the stop check (#4018)",
          "[skywatcher][async][abort][moveaxis][goto-safety]") {
    const bool refused = GENERATE(true, false);
    const int lost = GENERATE(0, 1);  // the axis whose stop is lost
    const auto delay = GENERATE(0ms, 300ms, 700ms);
    const bool tracking = GENERATE(true, false);  // the next command: Tracking=true, or a MoveAxis on the other axis
    CAPTURE(refused, lost, delay.count(), tracking);
    GotoRig rig;
    rig.start_goto_under_way();
    // Refused twice: the body of the goto stops the axes itself after an AbortSlew that failed.
    refused ? rig.mount.reject_instant_stop(lost + 1, 2) : rig.mount.ignore_instant_stops(lost + 1, 1);
    CHECK((rig.call([&] { rig.driver->abort_slew(); }) != 0) == refused);
    rig.run_for(delay + 50ms);
    REQUIRE(rig.mount.axis_in_goto(lost + 1));
    const int moved = tracking ? 0 : 1 - lost;
    REQUIRE(rig.call([&] { tracking ? rig.driver->set_tracking(true) : rig.driver->move_axis(moved, 0.5); }) == 0);
    const int stops = rig.mount.stop_count(moved + 1);
    if (lost != moved) {
        // After an answered stop Slewing is that of the Tracking write: true only once a poll saw the leg.
        if (refused || !tracking) CHECK(rig.driver->get_slewing());
        CHECK(rig.until([&] { return !rig.mount.axis_running(lost + 1); }, 3s));
    }
    rig.run_for(6s);
    CHECK_FALSE(rig.mount.axis_running(2 - moved));
    CHECK(rig.mount.axis_running(moved + 1));
    CHECK_FALSE(rig.mount.axis_in_goto(moved + 1));
    CHECK(rig.mount.stop_count(moved + 1) == stops);
    CHECK_FALSE(rig.slewing_raises());
    CHECK(rig.driver->get_slewing() != tracking);
    rig.driver->set_connected(false);
}

// #4018: the stop check gives up after util::kStopResendRounds stops. An axis that never stops raises through Slewing,
// also while the other one tracks. An axis that a MoveAxis takes just before that is the client's: the check runs again
// for the other axis, which rests, and nothing raises.
TEST_CASE("SkyWatcher async - the stop check fails only for an axis that no newer command took (#4018)",
          "[skywatcher][async][abort][moveaxis][goto-safety]") {
    const bool taken = GENERATE(true, false);
    CAPTURE(taken);
    GotoRig rig;
    rig.start_goto_under_way();
    rig.mount.jump_axis_degrees(2, -60.0);  // a long way to go
    rig.mount.ignore_instant_stops(2, 100);
    REQUIRE(rig.call([&] { rig.driver->abort_slew(); }) == 0);
    if (taken) {
        rig.run_for(2800ms);  // the check gives up after util::kStopVerifyBudget (3 s)
        REQUIRE(rig.mount.axis_in_goto(2));
        REQUIRE(rig.jog(1, 0.5) == 0);
        rig.run_for(6s);
        CHECK_FALSE(rig.slewing_raises());
        CHECK(rig.mount.axis_running(2));
        CHECK_FALSE(rig.mount.axis_in_goto(2));
    } else {
        REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
        CHECK(rig.until([&] { return rig.slewing_raises(); }, 10s));
        CHECK(rig.mount.axis_in_goto(2));
        CHECK(rig.ra_tracks());
    }
    rig.driver->set_connected(false);
}

// #4018: the board refuses one stop of an AbortSlew, so the cancelled body stops the axes as well. It ends late, after
// the client's next command, and sends no stop to the axis that command moves.
TEST_CASE("SkyWatcher async - the late stop of a cancelled body spares an axis that a newer command took (#4018)",
          "[skywatcher][async][abort][moveaxis][goto-safety]") {
    const bool find_home = GENERATE(false, true);
    const bool tracking = GENERATE(true, false);
    const int lost = GENERATE(0, 1);
    CAPTURE(find_home, tracking, lost);
    alpacacore::test::Latch body;  // before the driver, which joins the held body
    GotoRig rig(FakeMountProfile::eqm35_pro());
    const ReleaseOnExit release{body};
    if (find_home) {
        rig.mount.jump_axis_degrees(1, 60.0);
        rig.mount.jump_axis_degrees(2, 60.0);
        rig.driver->find_home();
        REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1) && rig.mount.axis_in_goto(2); }));
    } else {
        rig.start_goto_under_way();
    }
    rig.mount.reject_instant_stop(lost + 1, 1);
    sw::set_stopped_body_wake_hook_for_testing(*rig.driver, [&body] { body.block(); });
    CHECK(rig.call([&] { rig.driver->abort_slew(); }) != 0);
    REQUIRE(body.wait_entered());
    const int moved = tracking ? 0 : 1 - lost;
    REQUIRE(rig.call([&] { tracking ? rig.driver->set_tracking(true) : rig.driver->move_axis(moved, 0.5); }) == 0);
    const int stops = rig.mount.stop_count(moved + 1);
    body.release();
    rig.run_for(6s);
    CHECK(rig.mount.axis_running(moved + 1));
    CHECK(rig.mount.stop_count(moved + 1) == stops);
    CHECK_FALSE(rig.mount.axis_running(2 - moved));
    CHECK_FALSE(rig.slewing_raises());
    sw::set_stopped_body_wake_hook_for_testing(*rig.driver, {});
    rig.driver->set_connected(false);
}

// #4018: AbortSlew of an RA MoveAxis turns Tracking on again once RA has braked, and it waits for that with the locks
// free. A command that another client sends in that time takes its axis from AbortSlew's stop check: the check sends
// that axis no stop.
TEST_CASE("SkyWatcher async - AbortSlew leaves an axis that a command took while RA braked to that command (#4018)",
          "[skywatcher][async][abort][moveaxis][goto-safety]") {
    const std::string next = GENERATE("Tracking", "MoveAxis 0", "MoveAxis 1");
    const auto delay = GENERATE(50ms, 150ms, 300ms, 450ms);
    CAPTURE(next, delay.count());
    GotoRig rig(FakeMountProfile::rig_mc347());  // ":L" ramps down
    REQUIRE(rig.jog(0, 1.0) == 0);
    rig.run_for(2s);
    InFlight abort(rig, [&] { rig.driver->abort_slew(); });
    rig.run_for(delay);
    REQUIRE_FALSE(abort.ready());
    REQUIRE(rig.mount.axis_running(1));
    const int moved = next == "MoveAxis 1" ? 1 : 0;
    REQUIRE(rig.call(
                [&] { next == "Tracking" ? rig.driver->set_tracking(true) : rig.driver->move_axis(moved, 0.5); }) == 0);
    const int stops = rig.mount.stop_count(moved + 1);
    CHECK(abort.code() == 0);
    rig.run_for(8s);
    CHECK(rig.mount.axis_running(moved + 1));
    CHECK(rig.mount.stop_count(moved + 1) == stops);
    CHECK_FALSE(rig.slewing_raises());
    CHECK(rig.driver->get_slewing() == (next != "Tracking"));
    if (next == "MoveAxis 0") {
        CHECK_FALSE(rig.mount.axis_running(2));
    } else {
        CHECK(rig.driver->get_tracking());
        CHECK(rig.ra_tracks());
    }
    rig.driver->set_connected(false);
}

// #4018: AbortSlew's restore of Tracking claims the axes it starts. When the board refuses it, those claims are
// AbortSlew's own, so the stop check still stops an axis that runs with Tracking off.
TEST_CASE("SkyWatcher async - AbortSlew stops the axes when it cannot turn Tracking on again (#4018)",
          "[skywatcher][async][abort][goto-safety]") {
    GotoRig rig;
    REQUIRE(rig.jog(0, 1.0) == 0);
    rig.mount.ignore_instant_stops(1, 1);  // RA drives on, so the restore finds it running
    rig.mount.reject_ramped_stops(1, 1);
    REQUIRE(rig.call([&] { rig.driver->abort_slew(); }) == 0);
    REQUIRE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK(rig.driver->get_slewing());
    CHECK(rig.until([&] { return !rig.mount.axis_running(1); }, 3s));
    CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 3s));
    rig.driver->set_connected(false);
}

// #4018: a second AbortSlew arrives while the first one waits for RA to brake, and the board loses both stops of Dec.
// The stop check is the second one's from there: the first one, which ends later, does not replace it.
TEST_CASE("SkyWatcher async - an AbortSlew that a newer one overtook leaves the stop check to it (#4018)",
          "[skywatcher][async][abort][goto-safety]") {
    const bool from_goto =
        GENERATE(true, false);  // the leg of Dec: a goto's, or a MoveAxis that no poll reads as slewing
    CAPTURE(from_goto);
    GotoRig rig(FakeMountProfile::rig_mc347());
    if (from_goto) {
        rig.start_goto_under_way();
        rig.mount.jump_axis_degrees(2, -60.0);  // a long way to go
    } else {
        REQUIRE(rig.jog(1, 1.0) == 0);
    }
    REQUIRE(rig.jog(0, 1.0) == 0);  // Dec keeps its leg
    rig.run_for(2s);
    rig.mount.ignore_instant_stops(2, 2);
    InFlight abort(rig, [&] { rig.driver->abort_slew(); });
    rig.run_for(150ms);
    REQUIRE_FALSE(abort.ready());
    REQUIRE(rig.call([&] { rig.driver->abort_slew(); }) == 0);
    CHECK(abort.code() == 0);
    REQUIRE(rig.mount.axis_running(2));
    CHECK(rig.driver->get_slewing());
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 8s));
    CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    CHECK_FALSE(rig.mount.axis_running(1));
    rig.driver->set_connected(false);
}

// #4018: the stop check goes on for the axis that a command leaves alone, but on a board that brakes on ":L" Slewing is
// that command's from then on: it reads as before the check worked per axis, not true until the other axis rests.
TEST_CASE(
    "SkyWatcher async - a command after an AbortSlew ends its hold on Slewing while the other axis brakes (#4018)",
    "[skywatcher][async][abort][moveaxis][goto-safety]") {
    const bool tracking = GENERATE(true, false);  // the next command is this Tracking write
    CAPTURE(tracking);
    GotoRig rig(FakeMountProfile::rig_mc347());  // ":L" ramps down
    REQUIRE(rig.call([&] { rig.driver->set_tracking(!tracking); }) == 0);
    REQUIRE(rig.jog(1, 2.0) == 0);
    rig.run_for(2s);
    REQUIRE(rig.call([&] { rig.driver->abort_slew(); }) == 0);
    REQUIRE(rig.mount.axis_running(2));
    REQUIRE(rig.driver->get_slewing());
    REQUIRE(rig.call([&] { rig.driver->set_tracking(tracking); }) == 0);
    REQUIRE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_slewing());
    rig.run_for(6s);
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.slewing_raises());
    CHECK_FALSE(rig.driver->get_slewing());
    rig.driver->set_connected(false);
}

// #3921: the board ignores the stop of a Dec MoveAxis, so Dec is still with the stop check when Tracking=true comes.
// Slewing no longer speaks for Dec then, but an AbortSlew that the board refuses must not end the check for good.
TEST_CASE("SkyWatcher async - a failed AbortSlew keeps the axis that an earlier AbortSlew left moving (#3921)",
          "[skywatcher][async][abort][moveaxis][goto-safety]") {
    GotoRig rig;
    REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    REQUIRE(rig.jog(1, 1.0) == 0);
    rig.mount.ignore_instant_stops(2, 1);
    REQUIRE(rig.call([&] { rig.driver->abort_slew(); }) == 0);
    REQUIRE(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    REQUIRE(rig.mount.axis_running(2));
    REQUIRE_FALSE(rig.driver->get_slewing());
    rig.mount.reject_instant_stop(2, 1);
    REQUIRE(rig.call([&] { rig.driver->abort_slew(); }) != 0);
    REQUIRE(rig.mount.axis_running(2));
    CHECK(rig.driver->get_slewing());
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 3s));
    CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 3s));
    CHECK_FALSE(rig.mount.axis_running(1));
    rig.driver->set_connected(false);
}

namespace {

constexpr std::string_view kDecRanOn = "PulseGuide on axis 1 could not be stopped after 3 attempts";
constexpr std::string_view kRaRanOn = "PulseGuide on axis 0 could not be stopped after 3 attempts";

// Runs a North pulse whose three end stops the board refuses, and returns with Dec still turning (#4328). The board
// gets the refusals once Dec turns: the start of the pulse sends a stop of its own.
void fail_dec_pulse(GotoRig& rig) {
    rig.driver->pulse_guide(0, 500);
    REQUIRE(rig.until([&] { return rig.mount.axis_running(2); }, 5s));
    rig.mount.reject_ramped_stops(2, 3);
    REQUIRE(rig.until([&] { return rig.driver->get_slewing(); }, 5s));
    REQUIRE(rig.mount.axis_running(2));
}

}  // namespace

// #4328: the axis of a pulse that could not be stopped runs on, so it gets the time limit of a MoveAxis. The error
// says why until the next pulse.
TEST_CASE("SkyWatcher async - a Dec pulse whose stop is refused gets the MoveAxis time limit (#4328)",
          "[skywatcher][async][pulse][goto-safety]") {
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    SECTION("the limit stops the axis") {
        fail_dec_pulse(rig);
        CHECK(failed_pulse_error(*rig.driver).starts_with(kDecRanOn));
        CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 10s));
        CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));  // and no MoveAxis text: there was none
        CHECK(rig.ra_tracks());
    }
    SECTION("the stop of the limit is lost: Slewing raises") {
        fail_dec_pulse(rig);
        rig.mount.lose_frames("L");
        CHECK(rig.until([&] { return rig.slewing_raises(); }, 60s));
        rig.mount.lose_frames("");
    }
    SECTION("the limit cannot start: the axis is stopped at once") {
        sw::set_move_axis_cap_spawn_for_testing(*rig.driver, no_thread);
        rig.driver->pulse_guide(0, 500);
        REQUIRE(rig.until([&] { return rig.mount.axis_running(2); }, 5s));
        rig.mount.reject_ramped_stops(2, 3);
        CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 3s));
        CHECK(rig.until([&] { return !failed_pulse_error(*rig.driver).empty(); }, 1s));
        CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 1s));
        sw::set_move_axis_cap_spawn_for_testing(*rig.driver, nullptr);
    }
    CHECK(failed_pulse_error(*rig.driver).starts_with(kDecRanOn));
    rig.driver->set_connected(false);
}

// #4328: an RA pulse ends with the drive rate, not with a stop. The limit then stops RA, so Tracking must read false.
TEST_CASE("SkyWatcher async - an RA pulse whose drive restore is refused gets the MoveAxis time limit (#4328)",
          "[skywatcher][async][pulse][goto-safety]") {
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    const int starts = rig.mount.frames_seen('J');
    rig.driver->pulse_guide(2, 500);  // East
    REQUIRE(rig.until([&] { return rig.mount.frames_seen('J') > starts; }, 5s));
    rig.mount.reject_start_motion(1, 3);
    REQUIRE(rig.until([&] { return rig.driver->get_slewing(); }, 5s));
    CHECK(failed_pulse_error(*rig.driver).starts_with(kRaRanOn));
    CHECK(rig.driver->get_tracking());  // RA turns, at the drive rate or at the guide rate
    bool tracks = false;
    SECTION("the limit stops RA") {
        CHECK(rig.until([&] { return !rig.mount.axis_running(1); }, 10s));
        CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    }
    SECTION("Tracking=false stops RA first") {
        CHECK(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
        CHECK_FALSE(rig.driver->get_slewing());
        CHECK_FALSE(rig.mount.axis_running(1));
    }
    SECTION("MoveAxis(axis, 0) stops RA first and restores the drive") {
        CHECK(rig.jog(0, 0.0) == 0);
        CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
        rig.run_for(8s);
        tracks = true;
    }
    CHECK(rig.driver->get_tracking() == tracks);
    CHECK(rig.ra_tracks() == tracks);
    CHECK_FALSE(failed_pulse_error(*rig.driver).empty());
    rig.driver->set_connected(false);
}

// #4328: Tracking=true gives RA a rate of its own, so the time limit of the failed pulse must not stop it.
TEST_CASE("SkyWatcher async - Tracking=true takes RA from a pulse that could not be stopped (#4328)",
          "[skywatcher][async][pulse][goto-safety]") {
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    rig.driver->pulse_guide(3, 500);  // West
    REQUIRE(rig.until([&] { return rig.mount.axis_running(1); }, 5s));
    rig.mount.reject_ramped_stops(1, 3);
    REQUIRE(rig.until([&] { return rig.driver->get_slewing(); }, 5s));
    CHECK(failed_pulse_error(*rig.driver).starts_with(kRaRanOn));
    CHECK(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    CHECK_FALSE(rig.driver->get_slewing());
    rig.run_for(8s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK_FALSE(failed_pulse_error(*rig.driver).empty());
    rig.driver->set_connected(false);
}

// #4328: a Tracking=false lands while the pulse checks its rate, and the three stops after it are refused. RA runs on
// and has the error and the time limit. The end of the pulse stops RA again: answered, nothing is left of either.
TEST_CASE("SkyWatcher async - the end of a pulse makes good the RA stop that failed after Tracking=false (#4328)",
          "[skywatcher][async][pulse][goto-safety]") {
    const bool end_lands = GENERATE(true, false);
    CAPTURE(end_lands);
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    const int starts = rig.mount.frames_seen('J');
    rig.driver->pulse_guide(2, 2000);  // long enough for the rate check
    REQUIRE(rig.until([&] { return rig.mount.frames_seen('J') > starts; }, 5s));
    REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    rig.mount.reject_ramped_stops(1, end_lands ? 3 : 6);
    REQUIRE(rig.until([&] { return rig.driver->get_slewing(); }, 1500ms));
    CHECK(failed_pulse_error(*rig.driver).starts_with("PulseGuide could not stop RA after Tracking=false"));
    if (end_lands) {
        CHECK(rig.until([&] { return failed_pulse_error(*rig.driver).empty(); }, 5s));
        CHECK_FALSE(rig.driver->get_slewing());
        CHECK(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 2s));
    } else {
        CHECK(rig.until([&] { return failed_pulse_error(*rig.driver).starts_with(kRaRanOn); }, 5s));
        CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 15s));
    }
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// #4328: the same after the end of the pulse: Tracking=false lands inside the drive restore, whose start then turns RA
// again. The first three stops are refused, and the release of the pulse stops RA.
TEST_CASE("SkyWatcher async - the release of a pulse makes good the RA stop that failed in its restore (#4328)",
          "[skywatcher][async][pulse][goto-safety]") {
    PulseHooksReset reset;
    GotoRig rig;
    ParkedPulseHook hook(sw::detail::set_pulse_restore_hook);
    rig.driver->pulse_guide(2, 500);  // East
    REQUIRE(rig.until([&] { return hook.parked(); }, 5s));
    REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    rig.mount.reject_ramped_stops(1, 3);
    const int stops = rig.mount.frames_seen('K');
    hook.release();
    REQUIRE(rig.until([&] { return rig.mount.frames_seen('K') >= stops + 4; }, 5s));
    CHECK(rig.until([&] { return failed_pulse_error(*rig.driver).empty(); }, 1s));
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 2s));
    rig.driver->set_connected(false);
}

// #4328: the release of the pulse tries the drive once more when a new rate waits for it. That try landed, so RA
// runs at the right rate and there is nothing to report.
TEST_CASE("SkyWatcher async - a pulse release that restores the RA drive keeps no error (#4328)",
          "[skywatcher][async][pulse]") {
    PulseHooksReset reset;
    GotoRig rig;
    ParkedPulseHook hook(sw::detail::set_pulse_dispatch_failure_hook);
    rig.mount.reject_start_motion(1, 4);  // the start of the pulse and the three restores
    rig.driver->pulse_guide(2, 500);
    REQUIRE(hook.wait_parked(std::chrono::seconds(5)));
    rig.driver->set_right_ascension_rate(0.3);  // stored: the pulse has RA
    hook.release();
    REQUIRE(
        rig.until([&] { return !failed_pulse_error(*rig.driver).empty() || !rig.driver->get_is_pulse_guiding(); }, 5s));
    CHECK(failed_pulse_error(*rig.driver).empty());
    CHECK(rig.ra_tracks());
    CHECK(rig.call([&] { rig.driver->set_right_ascension_rate(0.0); }) == 0);
    rig.driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - the next PulseGuide on the axis ends the error of a failed pulse (#4328)",
          "[skywatcher][async][pulse]") {
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    fail_dec_pulse(rig);
    // Refused while the axis may still move, which leaves the error.
    CHECK(code_of([&] { rig.driver->pulse_guide(0, 100); }) == alpacacore::AlpacaError::InvalidOperation);
    CHECK_FALSE(failed_pulse_error(*rig.driver).empty());
    // Not a pulse command, so the error stays for the client that polls after it.
    CHECK(rig.jog(1, 0.0) == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    CHECK_FALSE(failed_pulse_error(*rig.driver).empty());
    rig.driver->pulse_guide(0, 500);
    CHECK(failed_pulse_error(*rig.driver).empty());
    CHECK(rig.driver->get_is_pulse_guiding());
    CHECK(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 5s));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a pulse on the other axis keeps the error of a failed pulse (#4328)",
          "[skywatcher][async][pulse]") {
    GotoRig rig;
    fail_dec_pulse(rig);
    const int starts = rig.mount.frames_seen('J');
    rig.driver->pulse_guide(2, 500);  // East: RA
    CHECK(failed_pulse_error(*rig.driver).starts_with(kDecRanOn));
    CHECK(rig.until([&] { return rig.mount.frames_seen('J') == starts + 2; }, 5s));  // its start and its restore
    rig.run_for(1s);
    CHECK(failed_pulse_error(*rig.driver).starts_with(kDecRanOn));
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - an AbortSlew ends the error of a failed pulse once both stops are answered (#4328)",
          "[skywatcher][async][pulse][abort]") {
    GotoRig rig;
    fail_dec_pulse(rig);
    rig.mount.reject_instant_stop(2, 1);
    CHECK(rig.call([&] { rig.driver->abort_slew(); }) != 0);
    CHECK(failed_pulse_error(*rig.driver).starts_with(kDecRanOn));
    CHECK(rig.call([&] { rig.driver->abort_slew(); }) == 0);
    CHECK(failed_pulse_error(*rig.driver).empty());
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    rig.driver->set_connected(false);
}

TEST_CASE("SkyWatcher async - a reconnect ends the error of a failed pulse (#4328)", "[skywatcher][async][pulse]") {
    GotoRig rig;
    fail_dec_pulse(rig);
    CHECK_FALSE(failed_pulse_error(*rig.driver).empty());
    REQUIRE(rig.call([&] { rig.driver->set_connected(false); }) == 0);
    REQUIRE(rig.call([&] { rig.driver->set_connected(true); }) == 0);
    CHECK(failed_pulse_error(*rig.driver).empty());
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    rig.driver->set_connected(false);
}

// #4328: AbortSlew cuts the pulse short between two tries of its stop, so the pulse notes that its axis runs on. The
// stop of AbortSlew is answered and ends that.
TEST_CASE("SkyWatcher async - an AbortSlew between two tries of a pulse stop leaves no error (#4328)",
          "[skywatcher][async][pulse][abort]") {
    GotoRig rig;
    rig.driver->pulse_guide(0, 500);
    REQUIRE(rig.until([&] { return rig.mount.axis_running(2); }, 5s));
    rig.mount.reject_ramped_stops(2, 1);
    const int stops = rig.mount.frames_seen('K');
    REQUIRE(rig.until([&] { return rig.mount.frames_seen('K') > stops; }, 5s));
    CHECK(rig.call([&] { rig.driver->abort_slew(); }) == 0);
    CHECK(failed_pulse_error(*rig.driver).empty());
    CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4328: the pulse turned RA against the drive, so its end stops RA and starts it again. The stop landed and the
// starts were refused: RA stands still. The next pulse is accepted, and the time limit of the failed one must not
// stop it.
TEST_CASE("SkyWatcher async - a new pulse takes an RA that the failed one left at rest (#4328)",
          "[skywatcher][async][pulse]") {
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    rig.driver->set_guide_rate(
        {0.97 * FakeSkyWatcherMount::kSiderealDegPerSec, 0.5 * FakeSkyWatcherMount::kSiderealDegPerSec});
    const int starts = rig.mount.start_count(1);
    rig.driver->pulse_guide(2, 500);  // East at nearly the sidereal rate: RA stops and starts again
    REQUIRE(rig.until([&] { return rig.mount.start_count(1) > starts; }, 5s));
    rig.mount.reject_start_motion(1, 3);
    REQUIRE(rig.until([&] { return rig.driver->get_slewing(); }, 10s));
    CHECK(failed_pulse_error(*rig.driver).starts_with(kRaRanOn));
    REQUIRE_FALSE(rig.mount.axis_running(1));
    rig.driver->pulse_guide(3, 8000);  // West
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(failed_pulse_error(*rig.driver).empty());
    REQUIRE(rig.until([&] { return rig.mount.axis_running(1); }, 2s));
    rig.run_for(6500ms);
    CHECK(rig.mount.axis_running(1));
    CHECK(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 5s));
    CHECK(rig.ra_tracks());
    CHECK(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// #4328: a pulse body that a disconnect joins can still start the time limit. The disconnect ends that body too.
TEST_CASE("SkyWatcher async - a disconnect ends the time limit that a failed pulse starts meanwhile (#4328)",
          "[skywatcher][async][pulse]") {
    PulseHooksReset reset;
    const alpacacore::test::MotionWorker limit;
    GotoRig rig;
    sw::set_move_axis_cap_spawn_for_testing(*rig.driver, limit.spawn());
    rig.driver->pulse_guide(0, 500);
    REQUIRE(rig.until([&] { return rig.mount.axis_running(2); }, 5s));
    ParkedPulseHook hook(sw::detail::set_pulse_stop_hook);  // before the first stop of the pulse
    REQUIRE(rig.until([&] { return hook.parked(); }, 5s));
    rig.mount.reject_ramped_stops(2, 1);
    sw::set_slots_cancelled_hook_for_testing(*rig.driver, [&hook] { hook.release(); });
    CHECK(rig.call([&] { rig.driver->set_connected(false); }) == 0);
    REQUIRE(limit.state->id.load() != std::thread::id{});
    CHECK(limit.state->exited.load());
    sw::set_slots_cancelled_hook_for_testing(*rig.driver, nullptr);
    sw::set_move_axis_cap_spawn_for_testing(*rig.driver, nullptr);
}

// #4328: the board answers the start of the pulse with an error and turns the axis all the same (open-astro#4009), and
// refuses the stop after it. The pulse is over, so the axis needs the error and the time limit here too.
TEST_CASE("SkyWatcher async - a pulse that starts its axis and cannot stop it gets the MoveAxis time limit (#4328)",
          "[skywatcher][async][pulse][goto-safety]") {
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    rig.mount.reject_but_start(2, 1);
    // The pulse stops Dec before it starts it, so the refusal is armed after that first stop.
    const int stops = rig.mount.frames_seen('K');
    std::atomic<bool> armed{false};
    rig.mount.set_reply_hook([&] {
        if (rig.mount.frames_seen('K') > stops && !armed.exchange(true)) rig.mount.reject_ramped_stops(2, 1);
    });
    rig.driver->pulse_guide(0, 500);  // North
    REQUIRE(rig.until([&] { return !failed_pulse_error(*rig.driver).empty(); }, 5s));
    rig.mount.set_reply_hook({});
    CHECK(failed_pulse_error(*rig.driver).starts_with("PulseGuide on axis 1 did not start and its axis took no stop"));
    CHECK(rig.driver->get_slewing());
    CHECK(rig.mount.axis_running(2));
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 10s));
    CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

namespace {

// An East pulse at nearly the sidereal rate stops RA and starts it again at its end. `refuse` arms the refusals of that
// end once the pulse runs. Returns with the pulse failed.
void fail_restarted_ra_pulse(GotoRig& rig, const std::function<void()>& refuse) {
    rig.driver->set_move_axis_time_limit(5s);
    rig.driver->set_guide_rate(
        {0.97 * FakeSkyWatcherMount::kSiderealDegPerSec, 0.5 * FakeSkyWatcherMount::kSiderealDegPerSec});
    const int starts = rig.mount.start_count(1);
    rig.driver->pulse_guide(2, 500);
    REQUIRE(rig.until([&] { return rig.mount.start_count(1) > starts; }, 5s));
    refuse();
    REQUIRE(rig.until([&] { return rig.driver->get_slewing(); }, 10s));
    REQUIRE(failed_pulse_error(*rig.driver).starts_with(kRaRanOn));
}

}  // namespace

// #4328: the next pulse on RA is accepted, takes RA from the time limit of the failed one, and then does not start.
TEST_CASE("SkyWatcher async - a new pulse that does not start leaves RA an error, and its limit if it runs (#4328)",
          "[skywatcher][async][pulse][goto-safety]") {
    GotoRig rig;
    FakeSlotGate gate;
    const auto runs_on_until_its_limit = [&] {
        REQUIRE(rig.until([&] { return !failed_pulse_error(*rig.driver).empty(); }, 5s));
        CHECK(failed_pulse_error(*rig.driver).starts_with("PulseGuide on axis 0 did not start"));
        CHECK(rig.driver->get_slewing());
        CHECK(rig.mount.axis_running(1));
        CHECK(rig.until([&] { return !rig.mount.axis_running(1); }, 10s));
        CHECK(rig.until([&] { return !rig.driver->get_slewing(); }, 5s));
        CHECK_FALSE(rig.driver->get_tracking());
    };
    SECTION("RA still turns and refuses every stop") {
        fail_restarted_ra_pulse(rig, [&] { rig.mount.reject_ramped_stops(1, 3); });
        rig.mount.reject_ramped_stops(1, 2);  // of the start, and of the drive restore after it
        rig.driver->pulse_guide(3, 500);
        runs_on_until_its_limit();
    }
    SECTION("the same with two pulses, the first one replaced before it sent anything") {
        fail_restarted_ra_pulse(rig, [&] { rig.mount.reject_ramped_stops(1, 3); });
        rig.mount.reject_ramped_stops(1, 2);
        gate.close();
        sw::set_pulse_spawn_for_testing(*rig.driver, 1, gate.spawn());
        rig.driver->pulse_guide(3, 500);
        rig.driver->pulse_guide(3, 500);
        gate.release();
        runs_on_until_its_limit();
    }
    SECTION("RA still turns and the pulse gets no thread") {
        fail_restarted_ra_pulse(rig, [&] { rig.mount.reject_ramped_stops(1, 3); });
        sw::set_pulse_spawn_for_testing(*rig.driver, 1, no_thread);
        CHECK(code_of([&] { rig.driver->pulse_guide(3, 500); }) != 0);
        sw::set_pulse_spawn_for_testing(*rig.driver, 1, nullptr);
        runs_on_until_its_limit();
    }
    SECTION("RA stands still and refuses every start") {
        fail_restarted_ra_pulse(rig, [&] { rig.mount.reject_start_motion(1, 3); });
        rig.mount.reject_start_motion(1, 2);
        rig.driver->pulse_guide(3, 500);
        REQUIRE(rig.until([&] { return !failed_pulse_error(*rig.driver).empty(); }, 5s));
        CHECK(failed_pulse_error(*rig.driver).starts_with("PulseGuide could not restore the RA drive rate"));
        CHECK_FALSE(rig.driver->get_slewing());
        CHECK_FALSE(rig.mount.axis_running(1));
    }
    rig.driver->set_connected(false);
}

// #4328: on a board that gets no ":J" for a rate change, the next pulse must start the RA that the failed one left at
// rest: a bare ":I" moves nothing.
TEST_CASE("SkyWatcher async - a new pulse starts an RA at rest on a board that applies a bare rate (#4328)",
          "[skywatcher][async][pulse]") {
    GotoRig rig(FakeMountProfile::eq_al55i());
    fail_restarted_ra_pulse(rig, [&] { rig.mount.reject_start_motion(1, 3); });
    REQUIRE_FALSE(rig.mount.axis_running(1));
    rig.driver->pulse_guide(3, 500);  // West
    CHECK(rig.until([&] { return rig.mount.axis_running(1); }, 2s));
    CHECK(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 5s));
    CHECK(rig.ra_tracks());
    CHECK(rig.driver->get_tracking());
    CHECK_FALSE(rig.driver->get_slewing());
    rig.driver->set_connected(false);
}

// #4328: a Tracking=true that waits behind the last refused stop starts the drive. RA is its axis from there, and the
// time limit of the failed pulse must not stop it.
TEST_CASE("SkyWatcher async - a Tracking write right after the last refused stop of a pulse keeps RA (#4328)",
          "[skywatcher][async][pulse][goto-safety]") {
    GotoRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    REQUIRE(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    rig.driver->pulse_guide(3, 500);  // West
    REQUIRE(rig.until([&] { return rig.mount.axis_running(1); }, 5s));
    rig.mount.reject_ramped_stops(1, 3);
    const int stops = rig.mount.frames_seen('K');
    REQUIRE(rig.until([&] { return rig.mount.frames_seen('K') >= stops + 3; }, 5s));
    CHECK(rig.call([&] { rig.driver->set_tracking(true); }) == 0);
    rig.run_for(500ms);
    CHECK_FALSE(rig.driver->get_slewing());
    rig.run_for(8s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK(failed_pulse_error(*rig.driver).starts_with(kRaRanOn));  // the three tries did fail
    rig.driver->set_connected(false);
}

// #4328: the board takes the last stop of the pulse, and a Tracking=false takes RA while RA brakes. The pulse has
// nothing left to report.
TEST_CASE("SkyWatcher async - a Tracking=false during the last stop of a pulse leaves no error (#4328)",
          "[skywatcher][async][pulse]") {
    GotoRig rig;
    rig.driver->set_guide_rate(
        {0.97 * FakeSkyWatcherMount::kSiderealDegPerSec, 0.5 * FakeSkyWatcherMount::kSiderealDegPerSec});
    const int starts = rig.mount.start_count(1);
    rig.driver->pulse_guide(2, 500);  // East: ends with a stop and a start of RA
    REQUIRE(rig.until([&] { return rig.mount.start_count(1) > starts; }, 5s));
    rig.mount.set_stop_ramp_ms(1000);
    rig.mount.reject_ramped_stops(1, 2);
    const int stops = rig.mount.frames_seen('K');
    REQUIRE(rig.until([&] { return rig.mount.frames_seen('K') >= stops + 3; }, 5s));
    CHECK(rig.call([&] { rig.driver->set_tracking(false); }) == 0);
    rig.run_for(500ms);
    CHECK(failed_pulse_error(*rig.driver).empty());
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    rig.driver->set_connected(false);
}
