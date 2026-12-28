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

// #3673: Sky-Watcher operation slots, tracking rate verification and AutoHome on a fake task clock.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_limits.h>
#include <alpacacore/vendor/skywatcher/skywatcher_telescope_driver.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_skywatcher_mount.h"
#include "fake_task_clock.h"
#include "skywatcher_fake_clock.h"

namespace {

namespace sw = alpacacore::vendor::skywatcher;
using alpacacore::test::call_stepping;
using alpacacore::test::FakeMountProfile;
using alpacacore::test::FakeSkyWatcherMount;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;

constexpr double kLatitude = 51.477833;
constexpr double kLongitude = -0.0015;
constexpr double kElevation = 42.0;
constexpr int kNorth = 0;
constexpr int kEast = 2;

using Spawn = std::function<std::thread(std::function<void()>)>;

sw::ConnectionInfo endpoint(const FakeSkyWatcherMount& mount) {
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.udp_port = mount.port();
    info.response_timeout_ms = 250;
    return info;
}

// A mount and a driver that share one fake clock: a body parked on the clock stays parked until the case steps it
// or the driver wakes it, so whatever is running at a disconnect or an AbortSlew is still running there.
struct Rig {
    explicit Rig(alpacacore::util::MotionLimits limits = {}, bool connect = true)
        : mount(FakeMountProfile::wave_100i(), clock),
          driver(sw::create_skywatcher_telescope(0, endpoint(mount), kLatitude, kLongitude, kElevation, {}, limits,
                                                 clock)) {
        REQUIRE(mount.ok());
        if (connect) {
            driver->set_connected(true);
        }
    }
    ~Rig() {
        try {
            driver->set_connected(false);
        } catch (...) {  // NOLINT(bugprone-empty-catch): teardown
        }
    }
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
};

// A body thread the case watches: `started` counts spawns, `returned` is set when the body returns, and `exited`
// once the thread has also slept `linger` after it, so a caller that joins the thread sees `exited` and one that
// does not join it does not.
struct WatchedBody {
    std::shared_ptr<std::atomic<int>> started = std::make_shared<std::atomic<int>>(0);
    std::shared_ptr<std::atomic<bool>> returned = std::make_shared<std::atomic<bool>>(false);
    std::shared_ptr<std::atomic<bool>> exited = std::make_shared<std::atomic<bool>>(false);

    Spawn spawn(std::chrono::milliseconds linger = 0ms) const {
        return [s = started, r = returned, e = exited, linger](std::function<void()> body) {
            s->fetch_add(1);
            return std::thread([body = std::move(body), r, e, linger] {
                body();
                r->store(true);
                if (linger.count() > 0) {
                    std::this_thread::sleep_for(linger);  // real time: the joiner's wait is what the case measures
                }
                e->store(true);
            });
        };
    }
};

// A Park with work to do: the axes sit off the park position, so the body dispatches and then waits on the clock.
void park_away(Rig& rig) {
    rig.mount.jump_axis_degrees(1, 30.0);
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.driver->park();
    REQUIRE(alpacacore::test::skywatcher_clock::follow_until(
        rig.clock, [&] { return rig.mount.axis_running(1) && rig.mount.axis_running(2); }, 10s));
}

std::function<void()> counting(const std::shared_ptr<std::atomic<int>>& n) {
    return [n] { n->fetch_add(1); };
}

}  // namespace

// ── Test seams ─────────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("Sky-Watcher telescope - each spawn seam runs the bodies its slot starts", "[skywatcher][mutation]") {
    SECTION("slew") {
        Rig rig;
        WatchedBody body;
        sw::seams_for_testing(*rig.driver).slew_spawn.set(body.spawn());
        rig.driver->park();
        CHECK(body.started->load() == 1);
    }
    SECTION("RA and Dec pulses") {
        Rig rig;
        WatchedBody ra;
        WatchedBody dec;
        sw::seams_for_testing(*rig.driver).pulse_ra_spawn.set(ra.spawn());
        sw::seams_for_testing(*rig.driver).pulse_dec_spawn.set(dec.spawn());
        call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
        rig.driver->pulse_guide(kEast, 5000);
        rig.driver->pulse_guide(kNorth, 5000);
        CHECK(ra.started->load() == 1);
        CHECK(dec.started->load() == 1);
    }
    SECTION("MoveAxis stop on each axis") {
        Rig rig;
        WatchedBody stops;
        sw::seams_for_testing(*rig.driver).move_axis_stop_spawn.set(stops.spawn());
        call_stepping(rig.clock, [&] { rig.driver->move_axis(0, 1.0); });
        rig.mount.hold_running(1, true);
        call_stepping(rig.clock, [&] { rig.driver->move_axis(0, 0.0); });
        CHECK(stops.started->load() == 1);
        call_stepping(rig.clock, [&] { rig.driver->move_axis(1, 1.0); });
        rig.mount.hold_running(2, true);
        call_stepping(rig.clock, [&] { rig.driver->move_axis(1, 0.0); });
        CHECK(stops.started->load() == 2);
        rig.mount.hold_running(1, false);
        rig.mount.hold_running(2, false);
    }
    SECTION("AbortSlew stop check") {
        Rig rig;
        WatchedBody verify;
        sw::seams_for_testing(*rig.driver).abort_verify_spawn.set(verify.spawn());
        rig.driver->abort_slew();
        CHECK(verify.started->load() == 1);
    }
    SECTION("limit guard") {
        alpacacore::util::MotionLimits limits;
        limits.min_altitude_deg = -80.0;
        Rig rig(limits);
        WatchedBody guard;
        sw::seams_for_testing(*rig.driver).limit_guard_spawn.set(guard.spawn());
        call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
        CHECK(guard.started->load() == 1);
    }
    SECTION("rate-applied check") {
        Rig rig;
        call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
        WatchedBody verify;
        sw::seams_for_testing(*rig.driver).rate_verify_spawn.set(verify.spawn());
        call_stepping(rig.clock, [&] {
            rig.driver->set_tracking_rate(1);
        });  // lunar: same direction, continuous, so the rate changes in place
        CHECK(verify.started->load() == 1);
    }
    SECTION("status poll and connection, installed before the connect") {
        Rig rig({}, false);
        WatchedBody poll;
        WatchedBody connection;
        sw::seams_for_testing(*rig.driver).status_poll_spawn.set(poll.spawn());
        sw::seams_for_testing(*rig.driver).connection_spawn.set(connection.spawn());
        rig.driver->connect();
        // Connected is published before the status poll starts. Wait for the connect body to finish.
        REQUIRE(wait_until([&] { return connection.returned->load(); }, 10s));
        REQUIRE(rig.driver->get_connected());
        CHECK(connection.started->load() == 1);
        CHECK(poll.started->load() == 1);
    }
}

TEST_CASE("Sky-Watcher telescope - each hook seam runs at its point", "[skywatcher][mutation]") {
    SECTION("status poll sample and disconnect before close") {
        Rig rig({}, false);
        auto sampled = std::make_shared<std::atomic<int>>(0);
        auto before_close = std::make_shared<std::atomic<int>>(0);
        auto slots_cancelled = std::make_shared<std::atomic<int>>(0);
        sw::seams_for_testing(*rig.driver).status_poll_after_sample.set(counting(sampled));
        sw::seams_for_testing(*rig.driver).disconnect_before_close.set(counting(before_close));
        sw::seams_for_testing(*rig.driver).slots_cancelled.set(counting(slots_cancelled));
        rig.driver->set_connected(true);
        CHECK(wait_until([&] { return sampled->load() > 0; }, 5s));
        rig.driver->set_connected(false);
        CHECK(before_close->load() == 1);
        CHECK(slots_cancelled->load() >= 1);
        sw::seams_for_testing(*rig.driver).status_poll_after_sample.set(nullptr);
        sw::seams_for_testing(*rig.driver).disconnect_before_close.set(nullptr);
        sw::seams_for_testing(*rig.driver).slots_cancelled.set(nullptr);
    }
    SECTION("MoveAxis cap before start") {
        Rig rig;
        auto before_start = std::make_shared<std::atomic<int>>(0);
        sw::seams_for_testing(*rig.driver).move_axis_cap_before_start.set(counting(before_start));
        call_stepping(rig.clock, [&] { rig.driver->move_axis(1, 1.0); });
        CHECK(before_start->load() >= 1);
        rig.driver->abort_slew();
        sw::seams_for_testing(*rig.driver).move_axis_cap_before_start.set(nullptr);
    }
    SECTION("rate-applied check before start") {
        Rig rig;
        call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
        auto before_start = std::make_shared<std::atomic<int>>(0);
        sw::seams_for_testing(*rig.driver).rate_verify_before_start.set(counting(before_start));
        call_stepping(rig.clock, [&] { rig.driver->set_tracking_rate(1); });
        CHECK(before_start->load() == 1);
        sw::seams_for_testing(*rig.driver).rate_verify_before_start.set(nullptr);
    }
    SECTION("stopped body wake") {
        Rig rig;
        auto woke = std::make_shared<std::atomic<int>>(0);
        sw::seams_for_testing(*rig.driver).stopped_body_wake.set(counting(woke));
        park_away(rig);
        rig.driver->abort_slew();
        CHECK(wait_until([&] { return woke->load() > 0; }, 5s));
        sw::seams_for_testing(*rig.driver).stopped_body_wake.set(nullptr);
    }
    SECTION("duty worker exit") {
        Rig rig;
        call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
        auto exiting = std::make_shared<std::atomic<int>>(0);
        sw::seams_for_testing(*rig.driver).duty_before_exit_stop.set(counting(exiting));
        call_stepping(rig.clock, [&] {
            rig.driver->set_declination_rate(0.05);
        });  // arcsec/s, under the slow-mode floor: duty-cycled
        call_stepping(rig.clock, [&] { rig.driver->set_declination_rate(0.0); });
        CHECK(alpacacore::test::advance_verify_until(rig.clock, [&] { return exiting->load() > 0; }, 5s));
        sw::seams_for_testing(*rig.driver).duty_before_exit_stop.set(nullptr);
    }
}

// ── Disconnect: cancel every slot, then join each ─────────────────────────────────────────────────────────────

// cancel_async_tasks() cancels every slot body before it joins any (so they unwind in parallel), runs the
// slots-cancelled hook there, and joins each before the disconnect returns. Each section starts one body that waits
// on the fake clock, which never moves here, so only the cancel can end it before the join.
TEST_CASE("Sky-Watcher telescope - a disconnect cancels every slot body before it joins one, and joins each",
          "[skywatcher][mutation]") {
    Rig rig;
    WatchedBody body;
    const std::string slot = GENERATE(std::string("slew"), std::string("ra pulse"), std::string("dec pulse"),
                                      std::string("ra stop"), std::string("dec stop"), std::string("cap"),
                                      std::string("rate check"), std::string("duty"), std::string("abort check"));
    INFO(slot);
    auto duty_exited = std::make_shared<std::atomic<bool>>(false);
    if (slot == "slew") {
        sw::seams_for_testing(*rig.driver).slew_spawn.set(body.spawn(1s));
        park_away(rig);
    } else if (slot == "ra pulse") {
        sw::seams_for_testing(*rig.driver).pulse_ra_spawn.set(body.spawn(1s));
        call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
        rig.driver->pulse_guide(kEast, 60000);
    } else if (slot == "dec pulse") {
        sw::seams_for_testing(*rig.driver).pulse_dec_spawn.set(body.spawn(1s));
        call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
        rig.driver->pulse_guide(kNorth, 60000);
    } else if (slot == "ra stop" || slot == "dec stop") {
        const int axis = slot == "ra stop" ? 0 : 1;
        sw::seams_for_testing(*rig.driver).move_axis_stop_spawn.set(body.spawn(1s));
        call_stepping(rig.clock, [&] { rig.driver->move_axis(axis, 1.0); });
        rig.mount.hold_running(axis + 1, true);  // the stop body keeps polling an axis that reads running
        call_stepping(rig.clock, [&] { rig.driver->move_axis(axis, 0.0); });
    } else if (slot == "cap") {
        sw::seams_for_testing(*rig.driver).move_axis_cap_spawn.set(body.spawn(1s));
        call_stepping(rig.clock, [&] { rig.driver->move_axis(1, 1.0); });
    } else if (slot == "rate check") {
        call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
        sw::seams_for_testing(*rig.driver).rate_verify_spawn.set(body.spawn(1s));
        call_stepping(rig.clock, [&] { rig.driver->set_tracking_rate(1); });
    } else if (slot == "abort check") {
        sw::seams_for_testing(*rig.driver).abort_verify_spawn.set(body.spawn(1s));
        call_stepping(rig.clock, [&] { rig.driver->move_axis(1, 1.0); });
        rig.mount.hold_running(2, true);  // the stop check keeps polling an axis that reads running
        rig.driver->abort_slew();
    } else {
        call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
        sw::seams_for_testing(*rig.driver).duty_before_exit_stop.set([duty_exited] { duty_exited->store(true); });
        call_stepping(rig.clock, [&] {
            rig.driver->set_declination_rate(0.05);
        });  // sub-floor: the duty worker runs, waiting on the clock
    }
    if (slot == "duty") {
        REQUIRE_FALSE(duty_exited->load());
    } else {
        REQUIRE(body.started->load() == 1);
        REQUIRE_FALSE(body.returned->load());
    }
    auto ended_before_join = std::make_shared<std::atomic<bool>>(false);
    auto hook_ran = std::make_shared<std::atomic<bool>>(false);
    sw::seams_for_testing(*rig.driver).slots_cancelled.set([&, ended_before_join, hook_ran] {
        hook_ran->store(true);
        ended_before_join->store(
            wait_until([&] { return slot == "duty" ? duty_exited->load() : body.returned->load(); }, 2s));
    });
    rig.driver->set_connected(false);
    sw::seams_for_testing(*rig.driver).slots_cancelled.set(nullptr);
    sw::seams_for_testing(*rig.driver).duty_before_exit_stop.set(nullptr);
    rig.mount.hold_running(1, false);
    rig.mount.hold_running(2, false);
    CHECK(hook_ran->load());
    CHECK(ended_before_join->load());
    if (slot != "duty") {
        CHECK(body.exited->load());  // joined before set_connected(false) returned
    }
}

// ── AbortSlew: cancel both pulses, then join each ─────────────────────────────────────────────────────────────

TEST_CASE("Sky-Watcher telescope - AbortSlew cancels both pulse bodies before it joins either, and joins both",
          "[skywatcher][mutation]") {
    Rig rig;
    WatchedBody dec;
    auto ra_returned = std::make_shared<std::atomic<bool>>(false);
    auto ra_exited = std::make_shared<std::atomic<bool>>(false);
    auto dec_was_done = std::make_shared<std::atomic<bool>>(false);
    // The RA body, once it returns, waits (bounded) for the Dec body: with both cancelled first, Dec returns on its
    // own; with Dec cancelled only after RA is joined, it does not.
    sw::seams_for_testing(*rig.driver).pulse_ra_spawn.set([=, dec_returned = dec.returned](std::function<void()> body) {
        return std::thread([=, body = std::move(body)] {
            body();
            ra_returned->store(true);
            dec_was_done->store(wait_until([&] { return dec_returned->load(); }, 1s));
            // Real time, longer than the Dec body's linger: only a join of RA itself waits this out.
            std::this_thread::sleep_for(2s);
            ra_exited->store(true);
        });
    });
    sw::seams_for_testing(*rig.driver).pulse_dec_spawn.set(dec.spawn(1s));
    call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
    rig.driver->pulse_guide(kEast, 60000);
    rig.driver->pulse_guide(kNorth, 60000);
    REQUIRE_FALSE(ra_returned->load());
    REQUIRE_FALSE(dec.returned->load());
    rig.driver->abort_slew();
    CHECK(ra_exited->load());
    CHECK(dec.exited->load());
    CHECK(dec_was_done->load());
}

// ── Limit guard body count and the host-discipline probe ──────────────────────────────────────────────────────

TEST_CASE("Sky-Watcher telescope - Tracking on under a motion limit starts exactly one limit guard body",
          "[skywatcher][mutation]") {
    alpacacore::util::MotionLimits limits;
    limits.min_altitude_deg = -80.0;  // far below anything the axes reach: the guard runs and never fires
    Rig rig(limits);
    const auto before = sw::detail::limit_guard_bodies_started();
    call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
    CHECK(wait_until([&] { return sw::detail::limit_guard_bodies_started() == before + 1; }, 5s));
    rig.driver->set_connected(false);  // Join the guard before reading the final count.
    CHECK(sw::detail::limit_guard_bodies_started() == before + 1);
}

TEST_CASE("Sky-Watcher telescope - an empty host-discipline probe restores the kernel read", "[skywatcher][mutation]") {
    Rig rig;
    sw::detail::set_host_synchronized_probe([] { return false; });
    sw::detail::set_host_synchronized_probe(nullptr);
    // The UTCDate write asks the probe. With the kernel read restored it either takes the write (an undisciplined
    // host) or refuses it as not implemented (a disciplined one); an empty probe would throw std::bad_function_call.
    try {
        rig.driver->set_utc_date(std::chrono::system_clock::now());
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::PropertyNotImplemented);
    }
}

// ── Slot claims: what a goto, Park or FindHome takes over ─────────────────────────────────────────────────────

Spawn refusing_spawn() {
    return [](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    };
}

TEST_CASE("Sky-Watcher telescope - a refused Park start stops the axes when it replaced an RA pulse",
          "[skywatcher][mutation]") {
    Rig rig;
    call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
    rig.driver->pulse_guide(kEast, 60000);
    REQUIRE(rig.driver->get_is_pulse_guiding());
    const int instant_stops = rig.mount.frames_seen('L');
    sw::seams_for_testing(*rig.driver).slew_spawn.set(refusing_spawn());
    alpacacore::test::require_alpaca_error([&] { rig.driver->park(); }, alpacacore::AlpacaError::DriverException);
    // The displaced pulse made the refused start stop both axes and Tracking, as a refused start after a goto does.
    CHECK(rig.mount.frames_seen('L') >= instant_stops + 2);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
}

TEST_CASE("Sky-Watcher telescope - a Park that takes the axes from a jog ends the jog's MoveAxis cap",
          "[skywatcher][mutation]") {
    Rig rig;
    WatchedBody cap;
    sw::seams_for_testing(*rig.driver).move_axis_cap_spawn.set(cap.spawn());
    call_stepping(rig.clock, [&] { rig.driver->move_axis(1, 1.0); });
    REQUIRE(cap.started->load() == 1);
    REQUIRE_FALSE(cap.returned->load());
    rig.driver->park();
    // The clock does not move: only the slot claim's cancel ends the cap's wait for its deadline.
    CHECK(wait_until([&] { return cap.returned->load(); }, 2s));
    rig.driver->abort_slew();
}

// A jog supersedes the MoveAxis stop body still polling its axis. Not superseded, the body polls the jogging axis to
// its 5 s deadline and its tail then clears the jog's Slewing, which turns the next MoveAxis(axis, 0) into the at-rest
// no-op and leaves the axis running.
TEST_CASE("Sky-Watcher telescope - a jog ends the MoveAxis stop body still polling its axis",
          "[skywatcher][mutation]") {
    Rig rig;
    WatchedBody stop;
    sw::seams_for_testing(*rig.driver).move_axis_stop_spawn.set(stop.spawn());
    call_stepping(rig.clock, [&] { rig.driver->move_axis(1, 1.0); });
    rig.mount.hold_running(2, true);  // the stop body keeps polling an axis that reads running
    call_stepping(rig.clock, [&] { rig.driver->move_axis(1, 0.0); });
    REQUIRE(stop.started->load() == 1);
    REQUIRE_FALSE(stop.returned->load());
    rig.mount.hold_running(2, false);  // from here the axis reads running only while the jog below drives it
    call_stepping(rig.clock, [&] { rig.driver->move_axis(1, 1.0); });
    // Past the stop body's deadline, a step at a time so each of its polls runs.
    for (int i = 0; i < 120; ++i) {
        rig.clock.advance(50ms);
        static_cast<void>(rig.clock.wait_for_woken_settled(100ms));
    }
    CHECK(wait_until([&] { return stop.returned->load(); }, 2s));
    CHECK(rig.mount.axis_running(2));
    CHECK(rig.driver->get_slewing());
    const int stops = rig.mount.frames_seen('K') + rig.mount.frames_seen('L');
    call_stepping(rig.clock, [&] { rig.driver->move_axis(1, 0.0); });
    CHECK(rig.mount.frames_seen('K') + rig.mount.frames_seen('L') > stops);  // a stop, not the at-rest no-op
}

TEST_CASE("Sky-Watcher telescope - a Park that supersedes a pulse clears the pulse's hold window",
          "[skywatcher][mutation]") {
    Rig rig;
    call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
    rig.driver->pulse_guide(kEast, 60000);
    REQUIRE(sw::pulse_hold_active_for_testing(*rig.driver, 1));
    park_away(rig);
    CHECK_FALSE(sw::pulse_hold_active_for_testing(*rig.driver, 1));
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    rig.driver->abort_slew();
}

TEST_CASE("Sky-Watcher telescope - a refused goto start leaves no slew that refuses a SiteLongitude write",
          "[skywatcher][mutation]") {
    Rig rig;
    call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
    sw::seams_for_testing(*rig.driver).slew_spawn.set(refusing_spawn());
    alpacacore::test::require_alpaca_error(
        [&] {
            rig.driver->slew_to_coordinates_async(std::fmod(rig.driver->get_sidereal_time() - 1.0 + 24.0, 24.0), 35.0);
        },
        alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_NOTHROW(rig.driver->set_site_longitude(kLongitude + 0.5));
}

TEST_CASE("Sky-Watcher telescope - a PulseGuide in a goto's start window is accepted after jogs took both axes",
          "[skywatcher][mutation]") {
    Rig rig;
    call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
    // The goto body is held at its spawn until the case releases it.
    auto release = std::make_shared<std::atomic<bool>>(false);
    sw::seams_for_testing(*rig.driver).slew_spawn.set([release](std::function<void()> body) {
        return std::thread([release, body = std::move(body)] {
            static_cast<void>(wait_until([&] { return release->load(); }, 20s));
            body();
        });
    });
    rig.driver->slew_to_coordinates_async(std::fmod(rig.driver->get_sidereal_time() - 1.0 + 24.0, 24.0), 35.0);
    // A jog ends the goto (#3903): its body will send nothing, so the start window's hold ends too, and once the Dec
    // jog stops Dec is free for the pulse.
    call_stepping(rig.clock, [&] { rig.driver->move_axis(0, 1.0); });
    call_stepping(rig.clock, [&] { rig.driver->move_axis(1, 1.0); });
    call_stepping(rig.clock, [&] { rig.driver->move_axis(1, 0.0); });
    std::string message;
    const int targets = rig.mount.frames_seen('S');
    const int code = alpacacore::test::error_code_of([&] { rig.driver->pulse_guide(kNorth, 100); }, &message);
    INFO(message);
    release->store(true);
    CHECK(code == 0);
    static_cast<void>(step_until(rig.clock, [] { return false; }, {.limit = 2s}));
    CHECK(rig.mount.frames_seen('S') == targets);
    rig.driver->abort_slew();
}

// ── Rate-applied check and the failure-path stop text ─────────────────────────────────────────────────────────

TEST_CASE("Sky-Watcher telescope - Tracking off ends a rate-applied check that is still sampling",
          "[skywatcher][mutation]") {
    Rig rig;
    call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
    WatchedBody check;
    sw::seams_for_testing(*rig.driver).rate_verify_spawn.set(check.spawn());
    call_stepping(rig.clock, [&] { rig.driver->set_tracking_rate(1); });
    REQUIRE(check.started->load() == 1);
    REQUIRE_FALSE(check.returned->load());
    call_stepping(rig.clock, [&] { rig.driver->set_tracking(false); });
    // Without a clock step the check's sample wait ends only by its cancel.
    CHECK(wait_until([&] { return check.returned->load(); }, 2s));
}

TEST_CASE("Sky-Watcher telescope - a failed FindHome whose stops both fail names each axis once",
          "[skywatcher][mutation]") {
    Rig rig;
    rig.mount.reject_start_motion(1, 1);
    rig.mount.reject_instant_stop(1, 1);
    rig.mount.reject_instant_stop(2, 1);
    REQUIRE_NOTHROW(rig.driver->find_home());
    std::string message;
    REQUIRE(alpacacore::test::step_until(
        rig.clock, [&] { return alpacacore::test::error_code_of([&] { rig.driver->get_slewing(); }, &message) != 0; },
        {.limit = std::chrono::seconds(10)}));
    INFO(message);
    CHECK(message.find("stopping after failure failed: axis 1: ") != std::string::npos);
    CHECK(message.find("; axis 2: ") != std::string::npos);
    CHECK(message.find("; ; ") == std::string::npos);
    rig.driver->abort_slew();
}

// ── Goto start gates ──────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("Sky-Watcher telescope - a goto with no site is refused for the site before Tracking",
          "[skywatcher][mutation]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver =
        sw::create_skywatcher_telescope(0, endpoint(mount), std::nullopt, std::nullopt, std::nullopt, {}, {}, clock);
    driver->set_connected(true);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->slew_to_coordinates_async(5.0, 30.0); }, &message) ==
          alpacacore::AlpacaError::InvalidOperation);
    INFO(message);
    CHECK(message.find("not set: this mount stores no site") != std::string::npos);
    driver->set_connected(false);
}

TEST_CASE("Sky-Watcher telescope - a goto settles a Tracking=false stop that a later poll confirmed",
          "[skywatcher][mutation]") {
    Rig rig;
    call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
    REQUIRE(rig.mount.axis_running(1));
    sw::set_status_poll_paused_for_testing(*rig.driver, true);
    // Every read fails, not one: a read whose reply came after the wrapper's timeout is sent again.
    rig.mount.fail_status_replies(1, 1000000);
    // The stop goes out, its stop-wait's status read fails: Tracking keeps reading true until a poll sees RA stopped.
    CHECK_THROWS(call_stepping(rig.clock, [&] { rig.driver->set_tracking(false); }));
    rig.mount.fail_status_replies(1, 0);
    sw::set_status_poll_paused_for_testing(*rig.driver, false);
    REQUIRE_FALSE(rig.mount.axis_running(1));
    alpacacore::test::advance_polling(rig.clock, 600ms);  // a poll after the stop
    // No Tracking read in between: the goto's own gate settles the stop and refuses for Tracking false.
    std::string message;
    CHECK(alpacacore::test::error_code_of(
              [&] {
                  rig.driver->slew_to_coordinates_async(std::fmod(rig.driver->get_sidereal_time() - 1.0 + 24.0, 24.0),
                                                        35.0);
              },
              &message) == alpacacore::AlpacaError::InvalidOperation);
    INFO(message);
    CHECK(message.find("requires Tracking to be true") != std::string::npos);
}

TEST_CASE("Sky-Watcher telescope - an async goto publishes its target before its body runs", "[skywatcher][mutation]") {
    Rig rig;
    call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
    auto release = std::make_shared<std::atomic<bool>>(false);
    sw::seams_for_testing(*rig.driver).slew_spawn.set([release](std::function<void()> body) {
        return std::thread([release, body = std::move(body)] {
            static_cast<void>(wait_until([&] { return release->load(); }, 20s));
            body();
        });
    });
    const double ra = std::fmod(rig.driver->get_sidereal_time() - 1.0 + 24.0, 24.0);
    rig.driver->slew_to_coordinates_async(ra, 35.0);
    double target_ra = -1.0;
    double target_dec = -1.0;
    const int ra_code = alpacacore::test::error_code_of([&] { target_ra = rig.driver->get_target_right_ascension(); });
    const int dec_code = alpacacore::test::error_code_of([&] { target_dec = rig.driver->get_target_declination(); });
    release->store(true);
    CHECK(ra_code == 0);
    CHECK(dec_code == 0);
    CHECK(target_ra == ra);
    CHECK(target_dec == 35.0);
    rig.driver->abort_slew();
}

TEST_CASE("Sky-Watcher telescope - a synchronous goto from home leaves AtHome false", "[skywatcher][mutation]") {
    Rig rig;
    rig.mount.set_home_index_degrees(1, 2.0);
    rig.mount.set_home_index_degrees(2, 2.0);
    rig.driver->find_home();
    REQUIRE(alpacacore::test::step_until(rig.clock, [&] { return rig.driver->get_at_home(); },
                                         {.limit = std::chrono::seconds(400)}));
    call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
    const double ra = std::fmod(rig.driver->get_sidereal_time() - 1.0 + 24.0, 24.0);
    std::atomic<bool> landed{false};
    int code = -1;
    std::thread slewing([&] {
        code = alpacacore::test::worker_code_of([&] { rig.driver->slew_to_coordinates(ra, 35.0); });
        landed = true;
    });
    CHECK(alpacacore::test::wait_for_caller(rig.clock, slewing.get_id(), [&] { return landed.load(); }));
    const bool done =
        alpacacore::test::step_until(rig.clock, [&] { return landed.load(); }, {.limit = std::chrono::seconds(120)});
    alpacacore::test::join_or_abort(slewing, [&] { return landed.load(); }, rig.clock, 250ms);
    REQUIRE(done);
    REQUIRE(code == 0);
    CHECK_FALSE(rig.driver->get_at_home());
}

// ── Rates near the slow-mode floor ────────────────────────────────────────────────────────────────────────────

namespace {
// The Wave 100i profile's slow-mode floor (":I" at 0xFFFFFF): timer 14 MHz, 4147200 counts per revolution.
constexpr double kFloorDegPerSec = 14000000.0 * 360.0 / (4147200.0 * 16777215.0);
constexpr double kSiderealDegPerSec = 360.0 / 86164.0905;
constexpr double kRaRateSecondsToDegPerSec = 15.0 / (0.9972695663 * 3600.0);
// A ":I" step period this long is the floor rate a duty burst runs at; a continuous rate 1 % above the floor is
// about 16.61 million.
constexpr std::uint32_t kFloorPeriodAtLeast = 16700000;
}  // namespace

TEST_CASE("Sky-Watcher telescope - an RA rate 1 % above the floor is duty-cycled, inside the floor's pad",
          "[skywatcher][mutation]") {
    Rig rig;
    call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
    const double effective = 1.01 * kFloorDegPerSec;
    call_stepping(rig.clock, [&] {
        rig.driver->set_right_ascension_rate((kSiderealDegPerSec - effective) / kRaRateSecondsToDegPerSec);
    });
    // step_until() also waits for the duty body the write started to reach the clock.
    CHECK(alpacacore::test::step_until(rig.clock, [&] { return rig.mount.step_period(1) >= kFloorPeriodAtLeast; },
                                       {.limit = 2s}));
}

TEST_CASE("Sky-Watcher telescope - a Dec rate 1 % above the floor is duty-cycled, inside the floor's pad",
          "[skywatcher][mutation]") {
    Rig rig;
    call_stepping(rig.clock, [&] { rig.driver->set_tracking(true); });
    call_stepping(rig.clock, [&] { rig.driver->set_declination_rate(1.01 * kFloorDegPerSec * 3600.0); });
    // step_until() also waits for the duty body the write started to reach the clock.
    CHECK(alpacacore::test::step_until(rig.clock, [&] { return rig.mount.step_period(2) >= kFloorPeriodAtLeast; },
                                       {.limit = 2s}));
}

// ── AutoHome command stream ───────────────────────────────────────────────────────────────────────────────────

namespace {
struct AutoHomeRun {
    std::vector<std::string> phases;
    std::vector<std::string> stream;
    int indexer_resets = 0;
    int reads_before_detection = 0;
    bool tracking = true;
};

// One FindHome against the index sensors at `ra_deg`/`dec_deg` of axis angle, from axis angles `start_ra` and
// `start_dec`. `below_reads` of the indexer reads after the first arming answer zero (skipping `skip` reads
// first): a read that names the wrong side makes the step-off cross and latch that axis, and AutoHome steps past it
// (phase 2).
AutoHomeRun run_autohome(double ra_deg, double dec_deg, int below_reads, int skip, double start_ra = 0.0,
                         double start_dec = 0.0) {
    AutoHomeRun run;
    std::mutex m;
    Rig rig;
    // Called directly: from rest Tracking=true never waits on the clock, and a stepping call could step it once
    // after RA starts, so every RA goto target lands two counts high (#3741). The clock stands still until FindHome.
    rig.driver->set_tracking(true);
    rig.mount.set_home_index_degrees(1, ra_deg);
    rig.mount.set_home_index_degrees(2, dec_deg);
    if (start_ra != 0.0 || start_dec != 0.0) {
        rig.mount.jump_axis_degrees(1, start_ra);
        rig.mount.jump_axis_degrees(2, start_dec);
    }
    const int reads = rig.mount.frames_seen('q');
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                       [&, reads](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.rfind("AutoHome", 0) == 0) {
                                               std::lock_guard<std::mutex> lock(m);
                                               run.phases.emplace_back(message);
                                               if (message.starts_with("AutoHome phase 4")) {
                                                   run.reads_before_detection = rig.mount.frames_seen('q') - reads;
                                               }
                                           }
                                       });
    rig.mount.clear_motion_log();
    const int resets = rig.mount.frames_seen('W');
    if (below_reads > 0) {
        rig.mount.answer_next('q', "=000000", below_reads, skip);
    }
    rig.driver->find_home();
    REQUIRE(alpacacore::test::step_until(rig.clock, [&] { return rig.driver->get_at_home(); },
                                         {.limit = std::chrono::seconds(400)}));
    run.stream = rig.mount.motion_log();
    run.indexer_resets = rig.mount.frames_seen('W') - resets;
    run.tracking = rig.driver->get_tracking();
    std::lock_guard<std::mutex> lock(m);
    return run;
}
}  // namespace

namespace {
struct AutoHomeCase {
    double ra_deg;
    double dec_deg;
    int below_reads;
    int skip;
    int indexer_resets;
    double start_ra;
    double start_dec;
    std::vector<std::string> phases;
    std::vector<std::string> stream;
};
}  // namespace

// The whole AutoHome command stream, byte for byte, for a plain hunt from home and from axes above their sensors
// (phase 3), and for a step-off that latches the RA index, the Dec index or both (phase 2), each then hunting below
// the index: every stop, step-off goto, re-arm, hunt start and the final approach from 10 degrees below the index.
TEST_CASE("Sky-Watcher telescope - AutoHome sends the same command stream for each sensor layout",
          "[skywatcher][mutation]") {
    // clang-format off: one golden stream per line group, eight frames a line
    const std::vector<AutoHomeCase> cases{
        {2.0, 2.0, 0, 0, 2, 0.0, 0.0,
         {"AutoHome phase 1: arming home indexers",
          "AutoHome phase 4: detecting the home index",
          "AutoHome: index latched at RA=8411648 Dec=8411648",
          "AutoHome: complete, count frame re-anchored to home"},
         {":K1", ":K2", ":K1", ":K2", ":G101", ":S1001F7F", ":G201", ":S2001F7F",
          ":J1", ":J2", ":K1", ":G130", ":I1D70200", ":J1", ":K2", ":G230",
          ":I2D70200", ":J2", ":K1", ":K2", ":K1", ":K2", ":G101", ":S100987E",
          ":G201", ":S200987E", ":J1", ":J2", ":K1", ":K2", ":G100", ":S1005A80",
          ":G200", ":S2005A80", ":J1", ":J2", ":E1000080", ":E2000080", ":K1"}},
        {-2.0, 2.0, 1, 0, 4, 0.0, 0.0,
         {"AutoHome phase 1: arming home indexers",
          "AutoHome phase 2: stepping past a latched index",
          "AutoHome phase 3: coarse hunt below the index",
          "AutoHome phase 4: detecting the home index",
          "AutoHome: index latched at RA=8365568 Dec=8411648",
          "AutoHome: complete, count frame re-anchored to home"},
         {":K1", ":K2", ":K1", ":K2", ":G101", ":S1001F7F", ":G201", ":S2001F7F",
          ":J1", ":J2", ":K1", ":K2", ":G101", ":S1003E7E", ":G200", ":S2001F7F",
          ":J1", ":J2", ":K1", ":G131", ":I16C0100", ":J1", ":K1", ":K1",
          ":G130", ":I1D70200", ":J1", ":K2", ":G230", ":I2D70200", ":J2", ":K2",
          ":K1", ":K1", ":K2", ":G101", ":S100E47D", ":G201", ":S200987E", ":J1",
          ":J2", ":K1", ":K2", ":G100", ":S100A67F", ":G200", ":S2005A80", ":J1",
          ":J2", ":E1000080", ":E2000080", ":K1"}},
        {2.0, -2.0, 1, 1, 4, 0.0, 0.0,
         {"AutoHome phase 1: arming home indexers",
          "AutoHome phase 2: stepping past a latched index",
          "AutoHome phase 3: coarse hunt below the index",
          "AutoHome phase 4: detecting the home index",
          "AutoHome: index latched at RA=8411648 Dec=8365568",
          "AutoHome: complete, count frame re-anchored to home"},
         {":K1", ":K2", ":K1", ":K2", ":G101", ":S1001F7F", ":G201", ":S2001F7F",
          ":J1", ":J2", ":K1", ":K2", ":G100", ":S1001F7F", ":G201", ":S2003E7E",
          ":J1", ":J2", ":K2", ":G231", ":I26C0100", ":J2", ":K2", ":K1",
          ":G130", ":I1D70200", ":J1", ":K2", ":G230", ":I2D70200", ":J2", ":K1",
          ":K2", ":K1", ":K2", ":G101", ":S100987E", ":G201", ":S200E47D", ":J1",
          ":J2", ":K1", ":K2", ":G100", ":S1005A80", ":G200", ":S200A67F", ":J1",
          ":J2", ":E1000080", ":E2000080", ":K1"}},
        {-2.0, -2.0, 2, 0, 6, 0.0, 0.0,
         {"AutoHome phase 1: arming home indexers",
          "AutoHome phase 2: stepping past a latched index",
          "AutoHome phase 3: coarse hunt below the index",
          "AutoHome phase 4: detecting the home index",
          "AutoHome: index latched at RA=8365568 Dec=8365568",
          "AutoHome: complete, count frame re-anchored to home"},
         {":K1", ":K2", ":K1", ":K2", ":G101", ":S1001F7F", ":G201", ":S2001F7F",
          ":J1", ":J2", ":K1", ":K2", ":G101", ":S1003E7E", ":G201", ":S2003E7E",
          ":J1", ":J2", ":K1", ":G131", ":I16C0100", ":J1", ":K2", ":G231",
          ":I26C0100", ":J2", ":K1", ":K2", ":K1", ":G130", ":I1D70200", ":J1",
          ":K2", ":G230", ":I2D70200", ":J2", ":K1", ":K2", ":K1", ":K2",
          ":G101", ":S100E47D", ":G201", ":S200E47D", ":J1", ":J2", ":K1", ":K2",
          ":G100", ":S100A67F", ":G200", ":S200A67F", ":J1", ":J2", ":E1000080", ":E2000080",
          ":K1"}},
        {2.0, 2.0, 0, 0, 4, 10.0, 20.0,
         {"AutoHome phase 1: arming home indexers",
          "AutoHome phase 3: coarse hunt below the index",
          "AutoHome phase 4: detecting the home index",
          "AutoHome: index latched at RA=8411648 Dec=8411648",
          "AutoHome: complete, count frame re-anchored to home"},
         {":K1", ":K2", ":K1", ":K2", ":G100", ":S100A382", ":G200", ":S2006584",
          ":J1", ":J2", ":K1", ":G131", ":I16C0100", ":J1", ":K2", ":G231",
          ":I26C0100", ":J2", ":K1", ":K2", ":K1", ":G130", ":I1D70200", ":J1",
          ":K2", ":G230", ":I2D70200", ":J2", ":K1", ":K2", ":K1", ":K2",
          ":G101", ":S100987E", ":G201", ":S200987E", ":J1", ":J2", ":K1", ":K2",
          ":G100", ":S1005A80", ":G200", ":S2005A80", ":J1", ":J2", ":E1000080", ":E2000080",
          ":K1"}},
    };
    // clang-format on
    for (const auto& expected : cases) {
        INFO("RA index " << expected.ra_deg << ", Dec index " << expected.dec_deg << ", below reads "
                         << expected.below_reads << ", from " << expected.start_ra << "/" << expected.start_dec);
        const auto run = run_autohome(expected.ra_deg, expected.dec_deg, expected.below_reads, expected.skip,
                                      expected.start_ra, expected.start_dec);
        CHECK(run.phases == expected.phases);
        CHECK(run.stream == expected.stream);
        CHECK(run.indexer_resets == expected.indexer_resets);
        // Without a coarse hunt, each axis is read once on arming and once after the step-off.
        // A skipped read can leave the motion stream unchanged when the uninitialised flag reads false.
        if (expected.indexer_resets == 2) CHECK(run.reads_before_detection == 4);
        CHECK_FALSE(run.tracking);
    }
}

TEST_CASE("Sky-Watcher telescope - a new guard keeps an in-limit RA jog running on its first poll",
          "[skywatcher][mutation]") {
    alpacacore::util::MotionLimits limits;
    limits.min_altitude_deg = -80.0;
    Rig rig(limits);
    alpacacore::test::MotionWorker guard;
    sw::seams_for_testing(*rig.driver).limit_guard_spawn.set(guard.spawn());
    rig.driver->move_axis(0, 1.0);
    REQUIRE(guard.parked(rig.clock));
    CHECK(rig.mount.axis_running(1));
    rig.driver->move_axis(0, 0.0);
}
