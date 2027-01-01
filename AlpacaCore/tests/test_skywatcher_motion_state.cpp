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

// The driver's record of its axes against the board's own (open-astro#3903): a goto that a jog interrupted, Tracking
// written during a goto, a tracking restart the board refuses, AtHome once the mount has left home, and a UDP socket
// that could not be rebuilt while the route was gone. All on the fake clock.

#include <alpacacore/util/link_health.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/vendor/skywatcher/skywatcher_telescope_driver.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_skywatcher_mount.h"
#include "fake_task_clock.h"

namespace {

namespace sw = alpacacore::vendor::skywatcher;
namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::async_on_clock;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeMountProfile;
using alpacacore::test::FakeSkyWatcherMount;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::step_until;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;

// A connected driver and its board on one clock.
struct Rig {
    explicit Rig(const FakeMountProfile& profile = FakeMountProfile::wave_100i(),
                 std::unique_ptr<sw::SkyWatcherProtocolWrapper> wrapper = {},
                 const alpacacore::util::MotionLimits& limits = {})
        : mount(profile, clock) {
        REQUIRE(mount.ok());
        start_service(std::move(wrapper), limits);
    }
    void start_service(std::unique_ptr<sw::SkyWatcherProtocolWrapper> wrapper = {},
                       const alpacacore::util::MotionLimits& limits = {}) {
        sw::ConnectionInfo info;
        info.type = sw::ConnectionType::Network;
        info.host = "127.0.0.1";
        info.udp_port = mount.port();
        info.response_timeout_ms = 250;
        driver = sw::create_skywatcher_telescope(0, info, 51.477833, -0.0015, 42.0, std::move(wrapper), limits, clock);
        driver->set_connected(true);
    }
    // The service is killed and started again: no stop of the old driver reaches the board.
    void restart_killed_service() {
        mount.lose_frames("KL");
        call([&] { driver.reset(); });
        mount.lose_frames("");
        start_service();
    }

    bool until(const std::function<bool()>& done, std::chrono::nanoseconds limit = 60s,
               std::chrono::nanoseconds step = 50ms) {
        return step_until(clock, done, {.step = step, .limit = limit});
    }
    void run_for(std::chrono::nanoseconds total, std::chrono::nanoseconds step = 50ms) {
        const auto end = clock.now() + total;
        REQUIRE(until([&] { return clock.now() >= end; }, total + 1s, step));
    }
    // Runs a driver call that may wait on the clock, to its end.
    void call(const std::function<void()>& fn) {
        auto done = async_on_clock(clock, fn);
        REQUIRE(until([&] { return done.wait_for(0s) == std::future_status::ready; }));
        done.get();
    }

    // With no status poll the frame ages past the bound, which is a lost link.
    void lose_link() {
        sw::set_status_poll_paused_for_testing(*driver, true);
        run_for(alpacacore::util::kLinkStalenessBound + 1s);
        REQUIRE_FALSE(driver->get_connected());
    }
    void reconnect() {
        call([&] { driver->set_connected(true); });
        sw::set_status_poll_paused_for_testing(*driver, false);
    }
    // The link is lost during a Dec jog, and the board refuses the stop that the next connect sends.
    void reconnect_with_refused_stop() {
        driver->move_axis(1, 1.0);
        lose_link();
        mount.reject_ramped_stops(2, 1);
        reconnect();
        REQUIRE(mount.axis_running(2));
    }
    // A short link loss while RA tracks: nothing is owed, so the connect sends RA no stop.
    void require_tracks_through_link_loss() {
        lose_link();
        const int stops = mount.stop_count(1);
        reconnect();
        CHECK(mount.stop_count(1) == stops);
        CHECK(ra_tracks());
    }

    // A goto two hours west of the meridian, both axes under way.
    void start_goto() {
        target_ra = std::fmod(driver->get_sidereal_time() - 2.0 + 24.0, 24.0);
        driver->slew_to_coordinates_async(target_ra, kTargetDec);
        REQUIRE(until([&] { return mount.axis_in_goto(1) && mount.axis_in_goto(2); }));
        run_for(500ms);
    }
    void start_tracking_goto() {
        mount.jump_axis_degrees(2, 20.0);
        call([&] { driver->set_tracking(true); });
        start_goto();
    }
    bool idle() { return !driver->get_slewing(); }
    bool on_target() {
        return std::abs(driver->get_declination() - kTargetDec) < 0.01 &&
               std::abs(driver->get_right_ascension() - target_ra) < 0.01;
    }
    bool ra_tracks() { return mount.axis_running(1) && !mount.axis_in_goto(1); }
    std::string slewing_error() {
        std::string message;
        return error_code_of([&] { (void)driver->get_slewing(); }, &message) == 0 ? std::string{} : message;
    }

    static constexpr double kTargetDec = 40.0;
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;  // last: destroyed before the board it talks to
    double target_ra = 0.0;
};

}  // namespace

// The jog takes one axis, and the goto's body has no more to send: the target is never dispatched again, before or
// after the stop. A Dec jog took RA's tracking restart away with the goto, so its end puts the drive back.
TEST_CASE("SkyWatcher state - a goto that a jog interrupted ends, and the end of the jog restores tracking (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    Rig rig;
    rig.start_tracking_goto();
    const int targets = rig.mount.frames_seen('S');
    rig.call([&] { rig.driver->move_axis(axis, 1.0); });
    rig.run_for(2s);
    REQUIRE(rig.mount.axis_running(axis + 1));
    rig.call([&] { rig.driver->move_axis(axis, 0.0); });
    REQUIRE(rig.until([&] { return rig.idle(); }, 5s));
    rig.run_for(15s);
    CHECK(rig.mount.frames_seen('S') == targets);
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK(rig.idle());
    rig.driver->set_connected(false);
}

// The time limit of a Dec jog stops RA too, which the goto still drove: nothing turns RA any more, so Tracking says so.
TEST_CASE("SkyWatcher state - the time limit of a Dec jog that interrupted a goto leaves Tracking off (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    Rig rig;
    rig.driver->set_move_axis_time_limit(3s);
    rig.start_tracking_goto();
    const int targets = rig.mount.frames_seen('S');
    rig.call([&] { rig.driver->move_axis(1, 1.0); });
    REQUIRE(rig.until([&] { return !rig.slewing_error().empty(); }, 15s));
    rig.run_for(15s);
    CHECK(rig.mount.frames_seen('S') == targets);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// A cap that cannot start stops the jog it was for. An RA jog replaced the drive, so Tracking is off after it.
TEST_CASE("SkyWatcher state - an RA jog refused for its time limit leaves Tracking off (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    Rig rig;
    rig.call([&] { rig.driver->set_tracking(true); });
    sw::seams_for_testing(*rig.driver).move_axis_cap_spawn.set([](const std::function<void()>&) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->move_axis(0, 1.0); }); }) == AlpacaError::DriverException);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// AbortSlew has stopped the axes, and the cancelled body has not ended yet: nothing drives RA any more, so
// Tracking=true starts it now, and the body's late end leaves it running.
TEST_CASE("SkyWatcher state - Tracking=true right after AbortSlew starts the drive (#3903)",
          "[skywatcher][async][abort][goto-safety]") {
    alpacacore::test::Latch body;  // before the driver, which joins the held body
    const std::string motion = GENERATE("goto", "Park", "FindHome");
    CAPTURE(motion);
    Rig rig(FakeMountProfile::eqm35_pro());
    const alpacacore::test::ReleaseLatchOnExit release{body};
    rig.mount.jump_axis_degrees(1, 40.0);
    rig.mount.jump_axis_degrees(2, 20.0);
    if (motion == "goto") {
        rig.start_tracking_goto();
        rig.driver->set_tracking(false);  // or AbortSlew would restart the drive itself
    } else {
        motion == "Park" ? rig.driver->park() : rig.driver->find_home();
        REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1); }));
        rig.run_for(500ms);
    }
    sw::seams_for_testing(*rig.driver).stopped_body_wake.set([&body] { body.block(); });
    rig.call([&] { rig.driver->abort_slew(); });
    REQUIRE(body.wait_entered());
    rig.call([&] { rig.driver->set_tracking(true); });
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    body.release();
    rig.run_for(5s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.idle());
    rig.driver->set_connected(false);
}

// #4018: client A's Unpark or AbortSlew has cancelled the Park or FindHome, and its body has not ended yet, in the slew
// or in the settle time after it. The motion client B starts then runs to its end: A's stop came before it, and the
// late body sends nothing.
TEST_CASE("SkyWatcher state - a motion started while a cancelled Park or FindHome winds down runs on (#4018)",
          "[skywatcher][async][park][moveaxis][goto-safety]") {
    struct Ending {
        std::string motion;
        std::string stop;
        bool settling;
    };
    const auto ending = GENERATE(Ending{"Park", "Unpark", false}, Ending{"Park", "Unpark", true},
                                 Ending{"Park", "AbortSlew", true}, Ending{"FindHome", "AbortSlew", true});
    const std::string next = GENERATE("Park", "MoveAxis");
    CAPTURE(ending.motion, ending.stop, ending.settling, next);
    alpacacore::test::Latch body;  // before the driver, which joins the held body
    Rig rig(FakeMountProfile::eqm35_pro());
    const alpacacore::test::ReleaseLatchOnExit release{body};
    rig.driver->set_slew_settle_time(30);
    rig.mount.jump_axis_degrees(1, 10.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    ending.motion == "Park" ? rig.driver->park() : rig.driver->find_home();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1); }));
    if (ending.settling) {
        REQUIRE(rig.until([&] { return !rig.mount.axis_running(1); }));
        rig.run_for(5s);                       // past the landing check, in the settle time
        rig.mount.jump_axis_degrees(1, 10.0);  // the next Park has a way to go
        rig.run_for(2s);                       // and a poll has read it
    }
    sw::seams_for_testing(*rig.driver).stopped_body_wake.set([&body] { body.block(); });
    auto stop = std::async(std::launch::async,
                           [&] { ending.stop == "Unpark" ? rig.driver->unpark() : rig.driver->abort_slew(); });
    REQUIRE(body.wait_entered());
    if (next == "Park") {
        rig.driver->park();
    } else {
        CHECK_NOTHROW(rig.call([&] { rig.driver->move_axis(0, 1.0); }));
    }
    body.release();
    REQUIRE(rig.until([&] { return stop.wait_for(0s) == std::future_status::ready; }));
    REQUIRE_NOTHROW(stop.get());
    if (next == "Park") {
        CHECK(rig.until([&] { return rig.driver->get_at_park(); }, 90s));
        CHECK(rig.idle());
    } else {
        rig.run_for(5s);
        CHECK(rig.ra_tracks());  // the jog, in speed mode
        CHECK_FALSE(rig.idle());
        CHECK_FALSE(rig.driver->get_at_park());
        CHECK_FALSE(rig.driver->get_tracking());  // a Park and a FindHome end without it
        rig.call([&] { rig.driver->move_axis(0, 0.0); });
        CHECK(rig.until([&] { return rig.idle(); }, 5s));
        CHECK_FALSE(rig.mount.axis_running(1));
    }
    rig.driver->set_connected(false);
}

// #4018: the Unpark's stop of RA does not stop it: the board refuses the stop, or acknowledges it and drives on. Nobody
// else ends the park's leg, so the driver sends the stop again, and Slewing reads true until the axis rests.
TEST_CASE("SkyWatcher state - an Unpark whose stop did not stop the axis sends it again (#4018)",
          "[skywatcher][async][park][goto-safety]") {
    const bool refused = GENERATE(true, false);
    CAPTURE(refused);
    Rig rig;
    rig.mount.jump_axis_degrees(1, 60.0);
    rig.driver->park();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1); }));
    refused ? rig.mount.reject_instant_stop(1, 1) : rig.mount.ignore_instant_stops(1, 1);
    rig.call([&] { rig.driver->unpark(); });
    REQUIRE(rig.mount.axis_in_goto(1));
    CHECK_FALSE(rig.idle());
    CHECK(rig.until([&] { return !rig.mount.axis_running(1); }, 3s));
    CHECK(rig.until([&] { return rig.idle(); }, 3s));
    CHECK_FALSE(rig.driver->get_at_park());
    rig.driver->set_connected(false);
}

// #4018: the board loses the stop of one axis (it refuses the ":L", or acknowledges it and drives on), and the client's
// next command moves the other one. Nobody but the stop check ends the park's leg on the first axis, so that command
// takes only its own axis from the check: the stop goes out again to the first axis, and never to the other.
TEST_CASE("SkyWatcher state - a command on one axis leaves the lost stop of the other to the stop check (#4018)",
          "[skywatcher][async][park][abort][moveaxis][goto-safety]") {
    const std::string stop = GENERATE("Unpark", "AbortSlew");
    const bool refused = GENERATE(true, false);
    const int lost = GENERATE(0, 1);  // the axis whose stop is lost
    const auto delay = GENERATE(0ms, 300ms, 700ms);
    const std::string next = GENERATE("Tracking", "MoveAxis", "Disconnect");
    CAPTURE(stop, refused, lost, delay.count(), next);
    Rig rig;
    rig.mount.jump_axis_degrees(1, 60.0);
    rig.mount.jump_axis_degrees(2, 60.0);
    rig.driver->park();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1) && rig.mount.axis_in_goto(2); }));
    refused ? rig.mount.reject_instant_stop(lost + 1, 1) : rig.mount.ignore_instant_stops(lost + 1, 1);
    if (stop == "Unpark") {
        rig.call([&] { rig.driver->unpark(); });
    } else {
        const int code = error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); });
        CHECK((code != 0) == refused);
    }
    if (delay > 0ms) rig.run_for(delay);
    // The body of the park stops the axes itself after an AbortSlew that failed.
    if (stop == "Unpark" || !refused) REQUIRE(rig.mount.axis_in_goto(lost + 1));
    if (next == "Disconnect") {
        rig.call([&] { rig.driver->set_connected(false); });
        CHECK(rig.until([&] { return !rig.mount.axis_running(1) && !rig.mount.axis_running(2); }, 3s));
        return;
    }
    const int moved = next == "Tracking" ? 0 : 1 - lost;
    const auto command = [&] {
        rig.call([&] { next == "Tracking" ? rig.driver->set_tracking(true) : rig.driver->move_axis(moved, 0.5); });
    };
    if (stop == "AbortSlew" && refused) {
        // The Park refuses the command until its cancelled body has ended, on a thread that waits for no clock.
        REQUIRE(wait_until([&] { return error_code_of(command) == 0; }));
    } else {
        command();
    }
    const int stops = rig.mount.stop_count(moved + 1);
    if (lost != moved) {
        CHECK_FALSE(rig.idle());
        CHECK(rig.until([&] { return !rig.mount.axis_running(lost + 1); }, 3s));
    }
    rig.run_for(6s);
    CHECK_FALSE(rig.mount.axis_running(2 - moved));
    CHECK(rig.mount.axis_running(moved + 1));
    CHECK_FALSE(rig.mount.axis_in_goto(moved + 1));
    CHECK(rig.mount.stop_count(moved + 1) == stops);
    CHECK(rig.slewing_error().empty());
    CHECK(rig.idle() == (next == "Tracking"));
    rig.driver->set_connected(false);
}

// #4018: AbortSlew turns Tracking on again once RA has braked, and it waits for that with the locks free. A command
// that another client sends in that time takes its axis from AbortSlew's stop check: the check sends that axis no stop.
TEST_CASE("SkyWatcher state - AbortSlew leaves an axis that a command took while RA braked to that command (#4018)",
          "[skywatcher][async][abort][moveaxis][goto-safety]") {
    struct Command {
        std::string name;
        double dec_rate;  // arcsec/s: AbortSlew restarts this offset too, and may refuse a Dec jog for it
    };
    const auto [next, dec_rate] =
        GENERATE(Command{"Tracking", 0.0}, Command{"Tracking", 10.0}, Command{"MoveAxis 0", 0.0},
                 Command{"MoveAxis 0", 10.0}, Command{"MoveAxis 1", 0.0});
    const auto delay = GENERATE(50ms, 150ms, 300ms, 450ms, 600ms);
    CAPTURE(next, dec_rate, delay.count());
    Rig rig(FakeMountProfile::rig_mc347());  // ":L" ramps down
    rig.driver->set_declination_rate(dec_rate);
    rig.start_tracking_goto();
    rig.run_for(2s);
    auto abort = async_on_clock(rig.clock, [&] { rig.driver->abort_slew(); });
    rig.run_for(delay);
    REQUIRE(abort.wait_for(0s) != std::future_status::ready);
    REQUIRE(rig.mount.axis_running(1));
    const int moved = next == "MoveAxis 1" ? 1 : 0;
    rig.call([&] { next == "Tracking" ? rig.driver->set_tracking(true) : rig.driver->move_axis(moved, 0.5); });
    const int stops = rig.mount.stop_count(moved + 1);
    REQUIRE(rig.until([&] { return abort.wait_for(0s) == std::future_status::ready; }));
    REQUIRE_NOTHROW(abort.get());
    rig.run_for(8s);
    CHECK(rig.mount.axis_running(moved + 1));
    CHECK(rig.mount.stop_count(moved + 1) == stops);
    CHECK(rig.slewing_error().empty());
    CHECK(rig.idle() == (next == "Tracking"));
    if (next == "Tracking") {
        CHECK(rig.driver->get_tracking());
        CHECK(rig.mount.axis_running(2) == (dec_rate != 0.0));
    } else if (next == "MoveAxis 0") {
        CHECK_FALSE(rig.mount.axis_running(2));
    } else {
        CHECK(rig.driver->get_tracking());
        CHECK(rig.ra_tracks());
    }
    rig.driver->set_connected(false);
}

// #4018: AbortSlew's restore of Tracking claims the axes it starts. When the board refuses it, those claims are
// AbortSlew's own, so the stop check still stops an axis that runs with Tracking off.
TEST_CASE("SkyWatcher state - AbortSlew stops the axes when it cannot turn Tracking on again (#4018)",
          "[skywatcher][async][abort][goto-safety]") {
    const std::string refused = GENERATE("RA stop", "Dec start");
    CAPTURE(refused);
    Rig rig;
    if (refused == "Dec start") rig.driver->set_declination_rate(10.0);
    rig.start_tracking_goto();
    if (refused == "RA stop") {
        rig.mount.ignore_instant_stops(1, 1);  // RA drives on, so the restore finds it running
        rig.mount.reject_ramped_stops(1, 1);
    } else {
        rig.mount.reject_start_motion(2, 1);  // after RA tracks again
    }
    rig.call([&] { rig.driver->abort_slew(); });
    REQUIRE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.idle());
    CHECK(rig.until([&] { return !rig.mount.axis_running(1) && !rig.mount.axis_running(2); }, 3s));
    CHECK(rig.until([&] { return rig.idle(); }, 3s));
    CHECK(rig.slewing_error().empty());
    rig.driver->set_connected(false);
}

// #4018: a second AbortSlew arrives while the first one waits for RA to brake, and the board loses both stops of Dec.
// The stop check is the second one's from there: the first one, which ends later, does not replace it.
TEST_CASE("SkyWatcher state - an AbortSlew that a newer one overtook leaves the stop check to it (#4018)",
          "[skywatcher][async][abort][goto-safety]") {
    Rig rig(FakeMountProfile::rig_mc347());
    rig.start_tracking_goto();
    rig.mount.jump_axis_degrees(2, -60.0);  // a long way to go
    rig.run_for(2s);
    rig.mount.ignore_instant_stops(2, 2);
    auto abort = async_on_clock(rig.clock, [&] { rig.driver->abort_slew(); });
    rig.run_for(150ms);
    REQUIRE(abort.wait_for(0s) != std::future_status::ready);
    rig.call([&] { rig.driver->abort_slew(); });
    REQUIRE(rig.until([&] { return abort.wait_for(0s) == std::future_status::ready; }));
    REQUIRE_NOTHROW(abort.get());
    REQUIRE(rig.mount.axis_in_goto(2));
    CHECK_FALSE(rig.idle());
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 8s));
    CHECK(rig.until([&] { return rig.idle(); }, 5s));
    CHECK(rig.slewing_error().empty());
    CHECK_FALSE(rig.mount.axis_running(1));
    rig.driver->set_connected(false);
}

// #4018: the stop check gives up after util::kStopResendRounds stops. An axis that never stops raises through Slewing,
// also while the other one tracks. An axis that a jog takes just before that is the client's: the check runs again for
// the other axis, which rests, and nothing raises.
TEST_CASE("SkyWatcher state - the stop check fails only for an axis that no newer command took (#4018)",
          "[skywatcher][async][park][moveaxis][goto-safety]") {
    const bool taken = GENERATE(true, false);
    CAPTURE(taken);
    Rig rig;
    rig.mount.jump_axis_degrees(1, 60.0);
    rig.mount.jump_axis_degrees(2, 60.0);
    rig.driver->park();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1) && rig.mount.axis_in_goto(2); }));
    rig.mount.ignore_instant_stops(2, 100);
    rig.call([&] { rig.driver->unpark(); });
    if (taken) {
        rig.run_for(2800ms);  // the check gives up after util::kStopVerifyBudget (3 s)
        REQUIRE(rig.mount.axis_in_goto(2));
        rig.call([&] { rig.driver->move_axis(1, 0.5); });
        rig.run_for(6s);
        CHECK(rig.slewing_error().empty());
        CHECK(rig.mount.axis_running(2));
        CHECK_FALSE(rig.mount.axis_in_goto(2));
    } else {
        rig.call([&] { rig.driver->set_tracking(true); });
        CHECK(rig.until([&] { return rig.slewing_error() == alpacacore::util::kStopNotVerifiedText; }, 10s));
        CHECK(rig.mount.axis_in_goto(2));
        CHECK(rig.ra_tracks());
    }
    rig.driver->set_connected(false);
}

// #4018: the board refuses one stop of an AbortSlew, so the cancelled body stops the axes as well. It ends late, after
// the client's next command, and sends no stop to the axis that command moves.
TEST_CASE("SkyWatcher state - the late stop of a cancelled body spares an axis that a newer command took (#4018)",
          "[skywatcher][async][abort][moveaxis][goto-safety]") {
    struct Late {
        std::string motion;
        std::string next;
    };
    // No Park: until its body has ended, both commands are refused.
    const auto late = GENERATE(Late{"goto", "Tracking"}, Late{"goto", "MoveAxis"}, Late{"FindHome", "Tracking"},
                               Late{"FindHome", "MoveAxis"});
    const int lost = GENERATE(0, 1);
    CAPTURE(late.motion, late.next, lost);
    alpacacore::test::Latch body;  // before the driver, which joins the held body
    Rig rig(FakeMountProfile::eqm35_pro());
    const alpacacore::test::ReleaseLatchOnExit release{body};
    rig.mount.jump_axis_degrees(1, 60.0);
    rig.mount.jump_axis_degrees(2, 60.0);
    if (late.motion == "goto") {
        rig.start_tracking_goto();
    } else {
        rig.driver->find_home();
        REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1) && rig.mount.axis_in_goto(2); }));
    }
    rig.mount.reject_instant_stop(lost + 1, 1);
    sw::seams_for_testing(*rig.driver).stopped_body_wake.set([&body] { body.block(); });
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) != 0);
    REQUIRE(body.wait_entered());
    const int moved = late.next == "Tracking" ? 0 : 1 - lost;
    rig.call([&] { late.next == "Tracking" ? rig.driver->set_tracking(true) : rig.driver->move_axis(moved, 0.5); });
    const int stops = rig.mount.stop_count(moved + 1);
    body.release();
    rig.run_for(6s);
    CHECK(rig.mount.axis_running(moved + 1));
    CHECK(rig.mount.stop_count(moved + 1) == stops);
    CHECK_FALSE(rig.mount.axis_running(2 - moved));
    CHECK(rig.slewing_error().empty());
    rig.driver->set_connected(false);
}

// #4048: AbortSlew turns Tracking on again once RA has braked. A Tracking=false that arrives in that wait, for RA or
// for the Dec offset after it, is the last command: RA rests and Tracking reads false.
TEST_CASE("SkyWatcher state - a Tracking=false while AbortSlew restores Tracking holds (#4048)",
          "[skywatcher][async][abort][goto-safety]") {
    const std::string motion = GENERATE("goto", "RA jog");
    const bool dec_wait = GENERATE(false, true);
    CAPTURE(motion, dec_wait);
    const alpacacore::test::CaseLog log;
    Rig rig(FakeMountProfile::rig_mc347());  // ":L" ramps down
    if (dec_wait) rig.driver->set_declination_rate(10.0);
    if (motion == "goto") {
        rig.start_tracking_goto();
    } else {
        rig.call([&] { rig.driver->set_tracking(true); });
        rig.call([&] { rig.driver->move_axis(0, 3.0); });
    }
    rig.run_for(2s);
    rig.mount.hold_running(2, dec_wait);
    auto abort = async_on_clock(rig.clock, [&] { rig.driver->abort_slew(); });
    if (dec_wait) {
        REQUIRE(rig.until([&] { return rig.ra_tracks() && rig.mount.stop_count(2) > 0; }, 3s));
    } else {
        rig.run_for(150ms);
        REQUIRE(rig.mount.axis_running(1));
    }
    REQUIRE(abort.wait_for(0s) != std::future_status::ready);
    auto off = async_on_clock(rig.clock, [&] { rig.driver->set_tracking(false); });
    rig.run_for(1s);
    rig.mount.hold_running(2, false);
    REQUIRE(rig.until([&] { return off.wait_for(0s) == std::future_status::ready; }, 5s));
    REQUIRE_NOTHROW(off.get());
    REQUIRE(rig.until([&] { return abort.wait_for(0s) == std::future_status::ready; }, 5s));
    REQUIRE_NOTHROW(abort.get());
    rig.run_for(5s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.idle());
    CHECK(log.count("failed to restore tracking", alpacacore::logging::LogLevel::Warn) == 0);  // a client's command
    rig.driver->set_connected(false);
}

// #4048: two Tracking writes, the second in the wait of the first, for RA or for the Dec offset. The second one holds.
TEST_CASE("SkyWatcher state - the last of two Tracking writes holds (#4048)", "[skywatcher][async][goto-safety]") {
    const bool last = GENERATE(false, true);
    const int held = GENERATE(1, 2);             // the axis that the first write waits for
    const double ra_rate = GENERATE(0.0, 0.99);  // 0.99: under the slow-mode floor, so RA runs in duty bursts
    CAPTURE(last, held, ra_rate);
    Rig rig;
    rig.driver->set_right_ascension_rate(ra_rate);
    rig.driver->set_declination_rate(10.0);
    if (last) {
        rig.call([&] { rig.driver->set_tracking(true); });
        REQUIRE(rig.until([&] { return rig.mount.axis_running(1); }, 5s));  // a duty burst has begun
    }
    const int stops = rig.mount.stop_count(held);
    rig.mount.hold_running(held, true);
    auto first = async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->set_tracking(!last); }); });
    REQUIRE(rig.until([&] { return rig.mount.stop_count(held) > stops; }, 2s));
    rig.run_for(200ms);
    REQUIRE(first.wait_for(0s) != std::future_status::ready);
    auto second = async_on_clock(rig.clock, [&] { rig.driver->set_tracking(last); });
    rig.run_for(ra_rate != 0.0 && held == 1 ? 3s : 300ms);  // past the end of a burst
    rig.mount.hold_running(held, false);
    REQUIRE(rig.until([&] { return second.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK_NOTHROW(second.get());
    REQUIRE(rig.until([&] { return first.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK((first.get() != 0) == (held == 1));  // it lost RA, and says so
    rig.run_for(2s);
    CHECK(rig.driver->get_tracking() == last);
    CHECK(rig.mount.axis_running(2) == last);
    if (last) {
        CHECK(rig.until([&] { return rig.mount.axis_running(1); }, 5s));
        rig.call([&] { rig.driver->set_tracking(false); });  // a duty burst would hold the Disconnect
    }
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4048: a Park and a FindHome end with Tracking off, so a Tracking=false during one changes nothing in it.
TEST_CASE("SkyWatcher state - Tracking=false during a Park or FindHome leaves the motion alone (#4048)",
          "[skywatcher][async][park][goto-safety]") {
    const std::string motion = GENERATE("Park", "count-frame FindHome", "AutoHome");
    const auto delay = GENERATE(0ms, 500ms, 3000ms);
    CAPTURE(motion, delay.count());
    Rig rig(motion == "AutoHome" ? FakeMountProfile::wave_100i() : FakeMountProfile::eqm35_pro());
    rig.driver->set_slew_settle_time(2);
    rig.driver->set_declination_rate(10.0);
    rig.mount.jump_axis_degrees(1, 10.0);
    rig.mount.jump_axis_degrees(2, 10.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    motion == "Park" ? rig.driver->park() : rig.driver->find_home();
    if (delay > 0ms) rig.run_for(delay);
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK(rig.driver->get_slewing());
    REQUIRE(rig.until([&] { return !rig.slewing_error().empty() || rig.idle(); }, 300s));
    CHECK(rig.slewing_error().empty());
    CHECK((motion == "Park" ? rig.driver->get_at_park() : rig.driver->get_at_home()));
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4048: Tracking=false stops the DeclinationRate offset, not a MoveAxis or a pulse that has Dec. That motion ends as
// its own command says, and no offset follows it.
TEST_CASE("SkyWatcher state - Tracking=false leaves a Dec MoveAxis or pulse alone with a DeclinationRate set (#4048)",
          "[skywatcher][async][moveaxis][pulse][goto-safety]") {
    const bool jog = GENERATE(true, false);
    CAPTURE(jog);
    Rig rig;
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.driver->set_declination_rate(5.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    if (jog) {
        rig.call([&] { rig.driver->move_axis(1, 1.0); });
    } else {
        rig.driver->pulse_guide(0, 5000);
        rig.run_for(1s);
    }
    REQUIRE(rig.mount.axis_running(2));
    const int stops = rig.mount.stop_count(2);
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    rig.run_for(1s);
    CHECK(rig.mount.axis_running(2));
    CHECK(rig.mount.stop_count(2) == stops);
    if (jog) {
        CHECK_FALSE(rig.idle());
        rig.call([&] { rig.driver->move_axis(1, 0.0); });
    }
    REQUIRE(rig.until([&] { return rig.idle() && !rig.driver->get_is_pulse_guiding(); }, 10s));
    rig.run_for(2s);
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4048: a Tracking write takes RA from a MoveAxis on it. The jog is over then: Slewing reads false, its time limit
// raises nothing, and the leg of a goto that the jog interrupted does not run on.
TEST_CASE("SkyWatcher state - a Tracking write that takes RA from a jog ends the jog (#4048)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    struct Write {
        bool tracking;
        bool over_goto;
    };
    const auto write = GENERATE(Write{false, false}, Write{false, true}, Write{true, false});
    CAPTURE(write.tracking, write.over_goto);
    Rig rig;
    rig.driver->set_move_axis_time_limit(5s);
    if (write.over_goto) {
        rig.start_tracking_goto();
    } else if (!write.tracking) {
        rig.call([&] { rig.driver->set_tracking(true); });
    }
    rig.call([&] { rig.driver->move_axis(0, 1.0); });
    auto& book = rig.driver->move_axis_leases();
    book.note_move_axis("client-1", 0, 1.0, std::chrono::steady_clock::now(), book.generation());
    REQUIRE(rig.mount.axis_in_goto(2) == write.over_goto);
    rig.call([&] { rig.driver->set_tracking(write.tracking); });
    CHECK(rig.until([&] { return rig.idle(); }, 2s));
    CHECK_FALSE(book.move_axis_running());  // else the client's lease stops the drive when it ends (#2856)
    rig.run_for(8s);
    CHECK(rig.slewing_error().empty());
    CHECK(rig.driver->get_tracking() == write.tracking);
    CHECK(rig.mount.axis_running(1) == write.tracking);
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4048: a MoveAxis on Dec waits for Dec to stop. The driver starts no DeclinationRate offset in that wait, which would
// end the MoveAxis: not from AbortSlew's restore of Tracking, not from a rate write and not from the duty worker.
TEST_CASE("SkyWatcher state - a DeclinationRate offset waits for a MoveAxis that waits for Dec (#4048)",
          "[skywatcher][async][abort][moveaxis][goto-safety]") {
    const std::string offset = GENERATE("AbortSlew", "rate write", "duty burst");
    CAPTURE(offset);
    Rig rig(FakeMountProfile::rig_mc347());
    rig.mount.jump_axis_degrees(2, 20.0);
    if (offset == "AbortSlew") rig.driver->set_declination_rate(10.0);
    if (offset == "duty burst") rig.driver->set_declination_rate(0.02);  // a burst that ends in the wait
    rig.call([&] { rig.driver->set_tracking(true); });
    std::future<void> abort;
    std::future<void> write;
    const int ra_starts = rig.mount.start_count(1) + 1;  // after the RA jog
    if (offset == "AbortSlew") {
        rig.call([&] { rig.driver->move_axis(0, 3.0); });
        rig.run_for(2s);
        abort = async_on_clock(rig.clock, [&] { rig.driver->abort_slew(); });
        rig.run_for(150ms);
        REQUIRE(abort.wait_for(0s) != std::future_status::ready);
    }
    if (offset == "duty burst") REQUIRE(rig.until([&] { return rig.mount.axis_running(2); }, 5s));
    const int stops = rig.mount.stop_count(2);
    rig.mount.hold_running(2, true);
    auto jog = async_on_clock(rig.clock, [&] { rig.driver->move_axis(1, 1.0); });
    REQUIRE(rig.until([&] { return rig.mount.stop_count(2) > stops; }, 2s));
    if (offset == "rate write") {
        write = async_on_clock(rig.clock, [&] { rig.driver->set_declination_rate(10.0); });
        CHECK(rig.until([&] { return write.wait_for(0s) == std::future_status::ready; }, 2s));  // it only stores
    }
    if (abort.valid()) REQUIRE(rig.until([&] { return rig.mount.start_count(1) > ra_starts; }, 4s));
    rig.run_for(300ms);  // RA has stopped, and Dec has not
    rig.mount.hold_running(2, false);
    REQUIRE(rig.until([&] { return jog.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK_NOTHROW(jog.get());
    if (abort.valid()) {
        REQUIRE(rig.until([&] { return abort.wait_for(0s) == std::future_status::ready; }, 5s));
        REQUIRE_NOTHROW(abort.get());
    }
    rig.run_for(2s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK(rig.mount.axis_running(2));
    CHECK_FALSE(rig.idle());
    rig.call([&] { rig.driver->move_axis(1, 0.0); });
    CHECK(rig.until([&] { return rig.mount.axis_running(2) && rig.idle(); }, 10s));  // the offset runs again
    rig.call([&] { rig.driver->set_tracking(false); });  // a duty burst would hold the Disconnect
    rig.driver->set_connected(false);
}

// #4048: a rate write replaces the duty worker during a MoveAxis. The old worker stops only what it drives itself as it
// ends, and the axis is the MoveAxis's.
// Falsified by: skywatcher_telescope_driver.cpp duty_loop() dropping "motion_owner_.jogging(i) ||" (the end of the
// burst takes the axis from the MoveAxis that waits for it).
TEST_CASE("SkyWatcher state - the end of the duty worker leaves the axis to a MoveAxis (#4048)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    const bool burst_ends_first = GENERATE(false, true);  // while the MoveAxis still waits for the axis (#3371)
    CAPTURE(axis, burst_ends_first);
    Rig rig(FakeMountProfile::rig_mc347());
    // Under the slow-mode floor: duty bursts.
    if (axis == 0) rig.driver->set_right_ascension_rate(0.99);
    if (axis == 1) rig.driver->set_declination_rate(0.1);
    rig.call([&] { rig.driver->set_tracking(true); });
    REQUIRE(rig.until([&] { return rig.mount.axis_running(axis + 1); }, 5s));
    rig.mount.hold_running(axis + 1, burst_ends_first);
    auto jog = async_on_clock(rig.clock, [&] { rig.driver->move_axis(axis, 1.0); });
    if (burst_ends_first) rig.run_for(3s);  // a burst is shorter
    rig.mount.hold_running(axis + 1, false);
    REQUIRE(rig.until([&] { return jog.wait_for(0s) == std::future_status::ready; }));
    CHECK_NOTHROW(jog.get());
    rig.run_for(1s);
    const int stops = rig.mount.stop_count(axis + 1);
    rig.call([&] { rig.driver->set_declination_rate(0.2); });
    rig.run_for(2s);
    CHECK(rig.mount.stop_count(axis + 1) == stops);
    CHECK(rig.mount.axis_running(axis + 1));
    CHECK_FALSE(rig.idle());
    rig.call([&] { rig.driver->move_axis(axis, 0.0); });
    CHECK(rig.until([&] { return rig.idle(); }, 10s));
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.mount.axis_running(axis + 1));
    rig.driver->set_connected(false);
}

// #4048: AbortSlew ends a Dec MoveAxis that still waits for Dec to stop. The MoveAxis has no end that would put the
// DeclinationRate offset back, so AbortSlew's restore of Tracking does.
TEST_CASE("SkyWatcher state - AbortSlew of a MoveAxis in its wait restores the DeclinationRate offset (#4048)",
          "[skywatcher][async][abort][moveaxis]") {
    Rig rig;
    rig.driver->set_declination_rate(10.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    REQUIRE(rig.mount.axis_running(2));
    const int stops = rig.mount.stop_count(2);
    rig.mount.hold_running(2, true);
    auto jog = async_on_clock(rig.clock, [&] { rig.driver->move_axis(1, 1.0); });
    REQUIRE(rig.until([&] { return rig.mount.stop_count(2) > stops; }, 2s));
    auto abort = async_on_clock(rig.clock, [&] { rig.driver->abort_slew(); });
    REQUIRE(rig.until([&] { return jog.wait_for(0s) == std::future_status::ready; }, 2s));
    CHECK_THROWS(jog.get());
    rig.mount.hold_running(2, false);
    REQUIRE(rig.until([&] { return abort.wait_for(0s) == std::future_status::ready; }, 5s));
    REQUIRE_NOTHROW(abort.get());
    rig.run_for(2s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK(rig.mount.axis_running(2));
    CHECK(rig.idle());
    rig.driver->set_connected(false);
}

// #4048: the board stops RA for an AbortSlew and refuses the stop of a Dec jog. RA stands still, so Tracking reads
// false and a goto or a pulse is refused. Tracking=true starts RA again at any time, and so does the end of the jog or
// a second AbortSlew, as after a jog that nothing interrupted.
TEST_CASE("SkyWatcher state - Tracking reads false when a failed AbortSlew has stopped RA (#4048)",
          "[skywatcher][async][abort][moveaxis][goto-safety]") {
    const std::string next =
        GENERATE("Tracking=true", "Tracking=true at once", "MoveAxis 0", "AbortSlew", "Tracking=false");
    CAPTURE(next);
    Rig rig;
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->move_axis(1, 1.0); });
    rig.mount.reject_instant_stop(2, 1);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) != 0);
    REQUIRE_FALSE(rig.mount.axis_running(1));
    REQUIRE(rig.mount.axis_running(2));
    if (next != "Tracking=true at once") {
        rig.run_for(1s);
        CHECK_FALSE(rig.driver->get_tracking());
        CHECK(error_code_of([&] { rig.driver->pulse_guide(2, 100); }) == AlpacaError::InvalidOperation);
        CHECK(error_code_of([&] { rig.driver->slew_to_coordinates_async(1.0, 40.0); }) ==
              AlpacaError::InvalidOperation);
    }
    const bool tracks = next != "Tracking=false";
    if (next == "MoveAxis 0") {
        rig.call([&] { rig.driver->move_axis(1, 0.0); });
    } else if (next == "AbortSlew") {
        rig.call([&] { rig.driver->abort_slew(); });
    } else {
        rig.call([&] { rig.driver->set_tracking(tracks); });
        rig.run_for(1s);
        CHECK(rig.ra_tracks() == tracks);
        CHECK(rig.driver->get_tracking() == tracks);
        rig.call([&] { rig.driver->move_axis(1, 0.0); });
    }
    REQUIRE(rig.until([&] { return rig.idle(); }, 5s));
    rig.run_for(1s);
    CHECK(rig.driver->get_tracking() == tracks);
    CHECK(rig.ra_tracks() == tracks);
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4048: the board refuses the RA stop of the AbortSlew and stops Dec. RA tracks on, and Tracking says so.
TEST_CASE("SkyWatcher state - Tracking stays true when a failed AbortSlew did not stop RA (#4048)",
          "[skywatcher][async][abort][moveaxis]") {
    Rig rig;
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->move_axis(1, 1.0); });
    rig.mount.reject_instant_stop(1, 1);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) != 0);
    rig.run_for(1s);
    CHECK(rig.ra_tracks());
    CHECK(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// #4048: after a Tracking write or a Sync that failed, Tracking says what RA does, and the next write is not taken for
// done.
TEST_CASE("SkyWatcher state - Tracking agrees with RA after a Tracking write that failed (#4048)",
          "[skywatcher][async][goto-safety]") {
    Rig rig;
    rig.driver->set_declination_rate(10.0);
    SECTION("on: RA runs and the board refuses the Dec offset") {
        rig.mount.reject_start_motion(2, 1);
        CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_tracking(true); }); }) != 0);
        CHECK(rig.driver->get_tracking());
        CHECK(rig.ra_tracks());
        rig.call([&] { rig.driver->set_tracking(true); });
        CHECK(rig.mount.axis_running(2));
        CHECK(rig.ra_tracks());
    }
    SECTION("off: RA rests and Dec does not stop") {
        rig.call([&] { rig.driver->set_tracking(true); });
        rig.mount.ignore_ramped_stops(2, 1);
        CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_tracking(false); }); }) != 0);
        rig.run_for(1s);
        CHECK_FALSE(rig.driver->get_tracking());
        REQUIRE(rig.mount.axis_running(2));
        const bool on = GENERATE(false, true);
        CAPTURE(on);
        rig.call([&] { rig.driver->set_tracking(on); });
        rig.run_for(1s);
        CHECK(rig.driver->get_tracking() == on);
        CHECK(rig.mount.axis_running(1) == on);
        CHECK(rig.mount.axis_running(2) == on);
    }
    SECTION("off while AbortSlew restores Tracking: RA does not stop in time") {
        rig.start_tracking_goto();
        rig.mount.hold_running(1, true);
        auto abort = async_on_clock(rig.clock, [&] { rig.driver->abort_slew(); });
        rig.run_for(300ms);
        CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_tracking(false); }); }) != 0);
        REQUIRE(rig.until([&] { return abort.wait_for(0s) == std::future_status::ready; }, 5s));
        REQUIRE_NOTHROW(abort.get());
        CHECK(rig.driver->get_tracking());  // RA still reads running
        const int stops = rig.mount.stop_count(1);
        rig.mount.hold_running(1, false);
        rig.call([&] { rig.driver->set_tracking(true); });
        CHECK(rig.mount.stop_count(1) > stops);  // the stop is on its way: this one starts RA again
        CHECK(rig.ra_tracks());
    }
    SECTION("a Sync whose restart of RA the board refuses") {
        rig.call([&] { rig.driver->set_tracking(true); });
        rig.mount.reject_start_motion(1, 1);
        CHECK(error_code_of([&] {
                  rig.call([&] { rig.driver->sync_to_coordinates(rig.driver->get_right_ascension(), 40.0); });
              }) != 0);
        rig.run_for(1s);
        CHECK_FALSE(rig.driver->get_tracking());
        CHECK_FALSE(rig.mount.axis_running(1));
    }
    SECTION("a Sync that fails with RA at rest") {
        const std::string refused = GENERATE("the stop of Dec", "the position");
        const bool on = GENERATE(false, true);
        const bool read = GENERATE(false, true);  // a client that reads Tracking first drops it to false
        CAPTURE(refused, on, read);
        rig.call([&] { rig.driver->set_tracking(true); });
        if (refused == "the stop of Dec") {
            rig.mount.reject_ramped_stops(2, 1);
        } else {
            rig.mount.answer_next('E', "!2");
        }
        CHECK(error_code_of([&] {
                  rig.call([&] { rig.driver->sync_to_coordinates(rig.driver->get_right_ascension(), 40.0); });
              }) != 0);
        rig.run_for(1s);
        REQUIRE_FALSE(rig.mount.axis_running(1));
        CHECK(rig.mount.axis_running(2) == (refused == "the stop of Dec"));
        if (read) CHECK_FALSE(rig.driver->get_tracking());
        rig.call([&] { rig.driver->set_tracking(on); });
        rig.run_for(1s);
        CHECK(rig.driver->get_tracking() == on);
        CHECK(rig.mount.axis_running(1) == on);
        CHECK(rig.mount.axis_running(2) == on);
    }
    rig.driver->set_connected(false);
}

// #4048: the board refuses the DeclinationRate offset, and RA tracks. A write with the same value says so again or
// starts the offset, and never answers success over a Dec at rest. RA tracks on through it.
TEST_CASE("SkyWatcher state - a repeated write starts a DeclinationRate offset that the board refused (#4048)",
          "[skywatcher][async][goto-safety]") {
    const std::string refused = GENERATE("stop", "motion mode", "start");
    const std::string next = GENERATE("Tracking=true", "DeclinationRate");
    CAPTURE(refused, next);
    Rig rig;
    const auto refuse = [&](int skip) {
        if (refused == "stop") rig.mount.reject_ramped_stops(2, 1);
        if (refused == "motion mode") rig.mount.answer_next('G', "!2", 1, skip);
        if (refused == "start") rig.mount.reject_start_motion(2, 1);
    };
    const auto repeat = [&] {
        rig.call([&] {
            next == "DeclinationRate" ? rig.driver->set_declination_rate(10.0) : rig.driver->set_tracking(true);
        });
    };
    rig.driver->set_declination_rate(10.0);
    refuse(1);  // RA's own motion mode goes first
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_tracking(true); }); }) != 0);
    REQUIRE(rig.ra_tracks());
    const int ra_stops = rig.mount.stop_count(1);
    refuse(0);
    CHECK(error_code_of(repeat) != 0);
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(error_code_of(repeat) == 0);
    CHECK(rig.mount.axis_running(2));
    const int dec_starts = rig.mount.start_count(2);
    CHECK(error_code_of(repeat) == 0);
    CHECK(rig.mount.start_count(2) == dec_starts);  // nothing is missing any more
    CHECK(rig.mount.stop_count(1) == ra_stops);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4048: a new DeclinationRate cannot stop the offset that runs, so Dec moves on at the old rate. The same write or a
// Tracking=true sends the new rate again, and each command that ends the offset stops Dec.
TEST_CASE("SkyWatcher state - a DeclinationRate write that failed over a running offset is sent again (#4048)",
          "[skywatcher][async][goto-safety]") {
    const double rate = GENERATE(20.0, 0.1);  // 0.1: under the slow-mode floor, so Dec runs in duty bursts
    const std::string next =
        GENERATE("DeclinationRate", "Tracking=true", "Tracking=false", "TrackingRate", "DeclinationRate 0");
    CAPTURE(rate, next);
    Rig rig;
    rig.driver->set_declination_rate(10.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.mount.ignore_ramped_stops(2, 1);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_declination_rate(rate); }); }) != 0);
    REQUIRE(rig.mount.axis_running(2));
    const int stops = rig.mount.stop_count(2);
    const int starts = rig.mount.start_count(2);
    const auto command = [&] {
        if (next == "DeclinationRate") rig.driver->set_declination_rate(rate);
        if (next == "Tracking=true") rig.driver->set_tracking(true);
        if (next == "Tracking=false") rig.driver->set_tracking(false);
        if (next == "TrackingRate") rig.driver->set_tracking_rate(0);
        if (next == "DeclinationRate 0") rig.driver->set_declination_rate(0.0);
    };
    rig.mount.ignore_ramped_stops(2, 1);
    CHECK(error_code_of([&] { rig.call(command); }) != 0);  // Dec still does not stop
    rig.call(command);
    CHECK(rig.mount.stop_count(2) > stops + 1);
    if (next == "DeclinationRate" || next == "Tracking=true") {
        CHECK(rig.until([&] { return rig.mount.start_count(2) > starts; }, 5s));
    } else {
        rig.run_for(5s);
        CHECK(rig.mount.start_count(2) == starts);
        CHECK_FALSE(rig.mount.axis_running(2));
    }
    rig.call([&] { rig.driver->set_tracking(false); });  // a duty burst would hold the Disconnect
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4048: a DeclinationRate write leaves Dec running, and the next command that takes Dec cannot stop it either. The
// stop is still owed, so each command that ends the offset stops Dec.
TEST_CASE("SkyWatcher state - a stop of Dec that two commands could not do is still owed (#4048)",
          "[skywatcher][async][goto-safety]") {
    const std::string fault = GENERATE("refused", "ignored");
    const std::string second = GENERATE("PulseGuide", "Sync");
    const std::string last = GENERATE("Tracking=false", "TrackingRate", "DeclinationRate 0");
    CAPTURE(fault, second, last);
    Rig rig(FakeMountProfile::eqm35_pro());
    rig.mount.jump_axis_degrees(2, 40.0);
    rig.driver->set_declination_rate(10.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    if (fault == "refused") {
        rig.mount.reject_ramped_stops(2, 2);
    } else {
        rig.mount.ignore_ramped_stops(2, 2);
    }
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_declination_rate(20.0); }); }) != 0);
    if (second == "Sync") {
        CHECK(error_code_of([&] {
                  rig.call([&] { rig.driver->sync_to_coordinates(rig.driver->get_right_ascension(), 40.0); });
              }) != 0);
    } else {
        rig.call([&] { rig.driver->pulse_guide(0, 500); });
        REQUIRE(rig.until(
            [&] { return error_code_of([&] { static_cast<void>(rig.driver->get_is_pulse_guiding()); }) != 0; }, 10s));
    }
    rig.run_for(1s);
    CHECK(rig.driver->get_tracking() == (second == "PulseGuide"));  // the Sync has stopped RA
    REQUIRE(rig.mount.axis_running(2));
    rig.call([&] {
        if (last == "Tracking=false") rig.driver->set_tracking(false);
        if (last == "TrackingRate") rig.driver->set_tracking_rate(0);
        if (last == "DeclinationRate 0") rig.driver->set_declination_rate(0.0);
    });
    rig.run_for(2s);
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4048: a command that stops Dec settles that stop. The next Tracking=false then sends nothing.
TEST_CASE("SkyWatcher state - a command that stops Dec settles the stop that was owed (#4048)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const std::string command = GENERATE("Sync", "MoveAxis", "FindHome");
    CAPTURE(command);
    Rig rig(FakeMountProfile::eqm35_pro());
    rig.mount.jump_axis_degrees(2, 40.0);
    rig.driver->set_declination_rate(10.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.mount.ignore_ramped_stops(2, 1);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_tracking(false); }); }) != 0);
    REQUIRE(rig.mount.axis_running(2));
    rig.call([&] {
        if (command == "Sync") rig.driver->sync_to_coordinates(rig.driver->get_right_ascension(), 40.0);
        if (command == "MoveAxis") rig.driver->move_axis(1, 1.0);
        if (command == "FindHome") rig.driver->find_home();
    });
    if (command == "MoveAxis") rig.call([&] { rig.driver->move_axis(1, 0.0); });
    REQUIRE(rig.until([&] { return rig.idle() && !rig.mount.axis_running(2); }, 120s));
    const int stops = rig.mount.stop_count(2);
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK(rig.mount.stop_count(2) == stops);
    rig.driver->set_connected(false);
}

// #4048: a keep-alive Tracking=true, or the same DeclinationRate again, while a start of the offset waits for Dec. That
// start is under way, so the repeated value sends nothing and does not end it.
TEST_CASE("SkyWatcher state - a repeated write leaves a DeclinationRate offset that waits for Dec alone (#4048)",
          "[skywatcher][async][goto-safety]") {
    const std::string first = GENERATE("Tracking=true", "DeclinationRate");
    CAPTURE(first);
    Rig rig;
    if (first == "Tracking=true") {
        rig.driver->set_declination_rate(20.0);
    } else {
        rig.driver->set_declination_rate(10.0);
        rig.call([&] { rig.driver->set_tracking(true); });
    }
    const int stops = rig.mount.stop_count(2);
    rig.mount.hold_running(2, true);
    auto start = async_on_clock(rig.clock, [&] {
        return error_code_of([&] {
            first == "Tracking=true" ? rig.driver->set_tracking(true) : rig.driver->set_declination_rate(20.0);
        });
    });
    REQUIRE(rig.until([&] { return rig.mount.stop_count(2) > stops; }, 3s));
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->set_declination_rate(20.0); });
    CHECK(rig.mount.stop_count(2) == stops + 1);
    rig.mount.hold_running(2, false);
    REQUIRE(rig.until([&] { return start.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK(start.get() == 0);
    CHECK(rig.ra_tracks());
    CHECK(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4048: AbortSlew's restore has RA running again and waits for Dec. A MoveAxis takes RA, and the board then refuses
// the Dec offset. That failure is not the jog's: the end of the jog restores Tracking.
TEST_CASE("SkyWatcher state - a failed restore of AbortSlew leaves RA to a newer MoveAxis (#4048)",
          "[skywatcher][async][abort][moveaxis][goto-safety]") {
    Rig rig;
    rig.driver->set_declination_rate(10.0);
    rig.start_tracking_goto();
    rig.mount.hold_running(2, true);
    auto abort = async_on_clock(rig.clock, [&] { rig.driver->abort_slew(); });
    REQUIRE(rig.until([&] { return rig.ra_tracks(); }, 3s));
    rig.run_for(200ms);
    REQUIRE(abort.wait_for(0s) != std::future_status::ready);
    rig.call([&] { rig.driver->move_axis(0, 1.0); });
    rig.mount.reject_start_motion(2, 1);
    rig.mount.hold_running(2, false);
    REQUIRE(rig.until([&] { return abort.wait_for(0s) == std::future_status::ready; }, 5s));
    REQUIRE_NOTHROW(abort.get());
    rig.run_for(2s);
    CHECK(rig.mount.axis_running(1));
    CHECK_FALSE(rig.idle());
    rig.call([&] { rig.driver->move_axis(0, 0.0); });
    CHECK(rig.until([&] { return rig.idle() && rig.ra_tracks(); }, 5s));
    CHECK(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// #4048: the time limit of a MoveAxis during a FindHome, and the stop it sends fails. The FindHome waits for the jog's
// end, so the jog keeps Slewing and the FindHome sends no stop under it. The client's own stop ends both.
TEST_CASE("SkyWatcher state - a FindHome waits on when the time limit of the jog on it cannot stop the axis (#4048)",
          "[skywatcher][async][moveaxis][homefailure][goto-safety]") {
    Rig rig(FakeMountProfile::eqm35_pro());
    rig.driver->set_move_axis_time_limit(5s);
    rig.mount.jump_axis_degrees(1, 40.0);
    rig.driver->find_home();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1); }));
    rig.mount.reject_instant_stop(1, 3);  // every stop of the time limit
    rig.call([&] { rig.driver->move_axis(0, 1.0); });
    REQUIRE(rig.until([&] { return !rig.slewing_error().empty(); }, 30s));
    CHECK(rig.slewing_error().ends_with(alpacacore::util::kStopNotVerifiedText));
    rig.run_for(180s);  // past the FindHome's own limit too
    CHECK(rig.mount.axis_running(1));
    CHECK(rig.slewing_error().ends_with(alpacacore::util::kStopNotVerifiedText));
    CHECK_FALSE(rig.driver->get_at_home());
    rig.call([&] { rig.driver->move_axis(0, 0.0); });
    REQUIRE(rig.until([&] { return rig.slewing_error().starts_with("FindHome failed"); }, 10s));
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4048: clients send Tracking=true again as a keep-alive. While Tracking reads true already it changes nothing in a
// FindHome, which reaches home.
TEST_CASE("SkyWatcher state - a repeated Tracking=true leaves a FindHome alone (#4048)",
          "[skywatcher][async][homefailure][goto-safety]") {
    const bool sensors = GENERATE(false, true);
    const double dec_rate = GENERATE(0.0, 10.0);
    CAPTURE(sensors, dec_rate);
    Rig rig(sensors ? FakeMountProfile::wave_100i() : FakeMountProfile::eqm35_pro());
    rig.driver->set_declination_rate(dec_rate);
    rig.mount.jump_axis_degrees(1, 10.0);
    rig.mount.jump_axis_degrees(2, 10.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    const int stops = rig.mount.stop_count(1);
    if (sensors) rig.mount.hold_running(1, true);  // AutoHome turns Tracking off once RA has stopped
    rig.driver->find_home();
    REQUIRE(rig.until([&] { return sensors ? rig.mount.stop_count(1) > stops : rig.mount.axis_in_goto(1); }));
    REQUIRE(rig.driver->get_tracking());
    const int sent = rig.mount.stop_count(1);
    rig.call([&] { rig.driver->set_tracking(true); });
    CHECK(rig.mount.stop_count(1) == sent);
    rig.mount.hold_running(1, false);
    REQUIRE(rig.until([&] { return !rig.slewing_error().empty() || rig.idle(); }, 300s));
    CHECK(rig.slewing_error().empty());
    CHECK(rig.driver->get_at_home());
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4048: Tracking=true while Tracking reads false takes the mount from a FindHome. The FindHome ends, so its body stops
// nothing under the newer command: RA tracks, a DeclinationRate offset runs, the home leg on Dec does not. A
// Tracking=false after it stops both axes.
TEST_CASE("SkyWatcher state - Tracking=true during a FindHome takes the mount from it (#4048)",
          "[skywatcher][async][homefailure][goto-safety]") {
    struct Search {
        std::string from;
        bool sensors;
    };
    const auto search = GENERATE(Search{"tracking off", false}, Search{"tracking on", false},
                                 Search{"tracking off", true}, Search{"tracking on", true});
    const auto delay = GENERATE(0ms, 50ms, 100ms, 200ms, 400ms, 3000ms);
    const double dec_rate = GENERATE(0.0, 10.0);
    CAPTURE(search.from, search.sensors, delay.count(), dec_rate);
    const alpacacore::test::CaseLog log;
    auto profile = FakeMountProfile::rig_mc347();  // ":K" and ":L" ramp down
    if (search.sensors) profile.features |= 0x04;  // home index sensors: AutoHome
    Rig rig(profile);
    rig.mount.jump_axis_degrees(1, 30.0);
    rig.mount.jump_axis_degrees(2, 60.0);
    rig.driver->set_declination_rate(dec_rate);
    if (search.from == "tracking on") rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->move_axis(1, 3.0); });  // Dec still brakes when the FindHome dispatches
    rig.run_for(3s);
    rig.driver->find_home();
    if (search.from == "tracking on") rig.call([&] { rig.driver->set_tracking(false); });
    if (delay > 0ms) rig.run_for(delay);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.run_for(10s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK(rig.mount.axis_running(2) == (dec_rate != 0.0));
    CHECK_FALSE(rig.mount.axis_in_goto(2));
    CHECK(rig.slewing_error() == "FindHome failed: another motion command took the mount");
    CHECK(log.count("FindHome failed", alpacacore::logging::LogLevel::Info) == 1);
    CHECK(log.count("FindHome failed", alpacacore::logging::LogLevel::Warn) == 0);
    rig.call([&] { rig.driver->set_tracking(false); });
    rig.run_for(1s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4048: that Tracking=true ends the home leg on Dec in each case, since the FindHome that owned it is gone.
TEST_CASE("SkyWatcher state - Tracking=true during a FindHome does not leave Dec running (#4048)",
          "[skywatcher][async][homefailure][goto-safety]") {
    Rig rig(FakeMountProfile::eqm35_pro());
    rig.mount.jump_axis_degrees(1, 40.0);
    rig.mount.jump_axis_degrees(2, 60.0);
    rig.driver->find_home();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1) && rig.mount.axis_in_goto(2); }));
    SECTION("the board acknowledges the stop of Dec and drives on") {
        rig.mount.ignore_instant_stops(2, 1);
        rig.call([&] { rig.driver->set_tracking(true); });
        CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 6s));  // the stop check sends it again
    }
    SECTION("a MoveAxis on RA still waits for the axis") {
        rig.mount.hold_running(1, true);
        const int stops = rig.mount.stop_count(1);
        auto jog = async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->move_axis(0, 1.0); }); });
        REQUIRE(rig.until([&] { return rig.mount.stop_count(1) > stops; }, 2s));
        auto on = async_on_clock(rig.clock, [&] { rig.driver->set_tracking(true); });
        rig.run_for(200ms);
        rig.mount.hold_running(1, false);
        REQUIRE(rig.until([&] { return on.wait_for(0s) == std::future_status::ready; }, 5s));
        REQUIRE_NOTHROW(on.get());
        REQUIRE(rig.until([&] { return jog.wait_for(0s) == std::future_status::ready; }, 5s));
        CHECK(jog.get() != 0);
        CHECK_FALSE(rig.mount.axis_running(2));
    }
    rig.run_for(1s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK_FALSE(rig.driver->get_at_home());
    rig.driver->set_connected(false);
}

// #4048: a Sync that fails takes the axes from a FindHome and can leave the home leg on Dec running. A Tracking=true
// before the FindHome wakes ends that leg too, so no axis moves with nobody to stop it.
TEST_CASE("SkyWatcher state - Tracking=true after a Sync that failed in a FindHome stops Dec (#4048)",
          "[skywatcher][async][homefailure][goto-safety]") {
    const bool refused = GENERATE(false, true);
    const bool lands = GENERATE(false, true);  // the board obeys the stop that ends the leg, or drives on
    CAPTURE(refused, lands);
    Rig rig(FakeMountProfile::rig_mc347());
    rig.mount.jump_axis_degrees(1, 40.0);
    rig.mount.jump_axis_degrees(2, 60.0);
    rig.driver->find_home();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1) && rig.mount.axis_in_goto(2); }));
    // The Sync stops RA first, and never comes to Dec.
    if (refused) {
        rig.mount.reject_ramped_stops(1, 1);
    } else {
        rig.mount.ignore_ramped_stops(1, 1);
    }
    CHECK(error_code_of([&] {
              rig.call([&] { rig.driver->sync_to_coordinates(rig.driver->get_right_ascension(), 40.0); });
          }) != 0);
    if (!lands) rig.mount.ignore_instant_stops(2, 1);
    rig.call([&] { rig.driver->set_tracking(true); });
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 6s));
    rig.run_for(2s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK(rig.slewing_error() == "FindHome failed: another motion command took the mount");
    rig.driver->set_connected(false);
}

// #4048: that Tracking=true releases the locks while it starts the stop check of Dec. A Tracking=false that lands there
// is the last command, although Tracking reads false already.
TEST_CASE("SkyWatcher state - a Tracking=false while Tracking=true ends a FindHome holds (#4048)",
          "[skywatcher][async][homefailure][goto-safety]") {
    Rig rig(FakeMountProfile::eqm35_pro());
    rig.mount.jump_axis_degrees(1, 40.0);
    rig.mount.jump_axis_degrees(2, 60.0);
    rig.driver->find_home();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1) && rig.mount.axis_in_goto(2); }));
    std::atomic<int> off{-1};
    sw::seams_for_testing(*rig.driver).abort_verify_spawn.set([&](std::function<void()> body) {
        std::thread([&] { off = error_code_of([&] { rig.driver->set_tracking(false); }); }).join();
        return std::thread(std::move(body));
    });
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_tracking(true); }); }) != 0);
    CHECK(off == 0);
    rig.run_for(5s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4048: the same for a FindHome that a MoveAxis interrupted, during the MoveAxis or right after its end.
TEST_CASE("SkyWatcher state - Tracking=true after a MoveAxis over a FindHome holds (#4048)",
          "[skywatcher][async][moveaxis][homefailure][goto-safety]") {
    const int axis = GENERATE(0, 1);
    const bool ended = GENERATE(false, true);
    CAPTURE(axis, ended);
    Rig rig(FakeMountProfile::eqm35_pro());
    rig.mount.jump_axis_degrees(1, 40.0);
    rig.mount.jump_axis_degrees(2, 40.0);
    rig.driver->set_declination_rate(10.0);
    if (ended) rig.call([&] { rig.driver->set_tracking(true); });
    rig.driver->find_home();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1) && rig.mount.axis_in_goto(2); }));
    rig.call([&] { rig.driver->move_axis(axis, 1.0); });
    rig.run_for(1s);
    if (ended) {
        rig.call([&] { rig.driver->move_axis(axis, 0.0); });
        REQUIRE(rig.until([&] { return !rig.driver->get_tracking(); }, 5s));  // the end of the MoveAxis
    }
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.run_for(5s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK(rig.slewing_error() == "FindHome failed: another motion command took the mount");
    CHECK(rig.mount.axis_running(2));  // the offset, or the client's jog
    CHECK_FALSE(rig.mount.axis_in_goto(2));
    if (!ended && axis == 1) rig.call([&] { rig.driver->move_axis(1, 0.0); });
    rig.run_for(2s);
    CHECK(rig.driver->get_tracking());
    rig.call([&] { rig.driver->move_axis(0, 0.0); });  // moves nothing, and clears the error
    CHECK(rig.idle());
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4048: a FindHome ends with Tracking off, also when a MoveAxis interrupted it. The end of the MoveAxis starts neither
// RA nor the DeclinationRate offset, which would run on after the failure of the FindHome turned Tracking off.
TEST_CASE("SkyWatcher state - the end of a MoveAxis over a FindHome leaves both axes at rest (#4048)",
          "[skywatcher][async][moveaxis][homefailure][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    Rig rig(FakeMountProfile::rig_mc347());
    rig.mount.jump_axis_degrees(1, 40.0);
    rig.mount.jump_axis_degrees(2, 40.0);
    rig.driver->set_declination_rate(10.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.driver->find_home();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1) && rig.mount.axis_in_goto(2); }));
    rig.call([&] { rig.driver->move_axis(axis, 1.0); });
    rig.run_for(1s);
    const int ra_starts = rig.mount.start_count(1);
    const int dec_starts = rig.mount.start_count(2);
    rig.call([&] { rig.driver->move_axis(axis, 0.0); });
    REQUIRE(rig.until([&] { return !rig.slewing_error().empty(); }, 10s));
    rig.run_for(5s);
    CHECK(rig.slewing_error().starts_with("FindHome failed"));
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.mount.start_count(1) == ra_starts);
    CHECK(rig.mount.start_count(2) == dec_starts);
    rig.driver->set_connected(false);
}

// #4048: the time limit of an RA jog turns Tracking off, and the DeclinationRate offset runs on or still waits for Dec.
// Tracking=false is no no-op then: it stops Dec.
TEST_CASE("SkyWatcher state - Tracking=false stops a DeclinationRate offset that outlived Tracking (#4048)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const bool waits = GENERATE(false, true);
    CAPTURE(waits);
    Rig rig;
    rig.driver->set_move_axis_time_limit(1s);
    rig.driver->set_declination_rate(10.0);
    std::future<int> on;
    if (waits) {
        rig.mount.hold_running(2, true);
        on = async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->set_tracking(true); }); });
        REQUIRE(rig.until([&] { return rig.ra_tracks() && rig.mount.stop_count(2) > 0; }, 3s));
    } else {
        rig.call([&] { rig.driver->set_tracking(true); });
        REQUIRE(rig.mount.axis_running(2));
    }
    rig.call([&] { rig.driver->move_axis(0, 1.0); });
    REQUIRE(rig.until([&] { return !rig.driver->get_tracking(); }, 4s));
    auto off = async_on_clock(rig.clock, [&] { rig.driver->set_tracking(false); });
    rig.run_for(200ms);
    rig.mount.hold_running(2, false);
    REQUIRE(rig.until([&] { return off.wait_for(0s) == std::future_status::ready; }, 5s));
    REQUIRE_NOTHROW(off.get());
    if (waits) {
        REQUIRE(rig.until([&] { return on.wait_for(0s) == std::future_status::ready; }, 5s));
        CHECK(on.get() == 0);
    }
    rig.run_for(5s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// A DeclinationRate offset runs on Dec with Tracking off: the time limit of an RA MoveAxis has turned Tracking off.
void outlive_tracking(Rig& rig) {
    rig.driver->set_move_axis_time_limit(1s);
    rig.driver->set_declination_rate(10.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->move_axis(0, 1.0); });
    REQUIRE(rig.until([&] { return !rig.driver->get_tracking() && !rig.mount.axis_running(1); }, 5s));
    REQUIRE(rig.mount.axis_running(2));
    rig.driver->set_move_axis_time_limit(60s);
}

// #4048: Tracking=false has RA at rest and fails on Dec. No later command but Tracking=true starts RA, whether Tracking
// was on before or not, and a second Tracking=false stops Dec.
TEST_CASE("SkyWatcher state - no command starts RA after a Tracking=false that failed on Dec (#4048)",
          "[skywatcher][async][abort][moveaxis][goto-safety]") {
    const bool was_on = GENERATE(true, false);
    const std::string next =
        GENERATE("AbortSlew", "MoveAxis", "RightAscensionRate", "TrackingRate", "Sync", "Tracking=false");
    CAPTURE(was_on, next);
    Rig rig;
    if (was_on) {
        rig.driver->set_declination_rate(10.0);
        rig.call([&] { rig.driver->set_tracking(true); });
    } else {
        outlive_tracking(rig);
    }
    rig.mount.ignore_ramped_stops(2, 1);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_tracking(false); }); }) != 0);
    CHECK_FALSE(rig.driver->get_tracking());
    REQUIRE(rig.mount.axis_running(2));
    const int starts = rig.mount.start_count(1);
    if (next == "AbortSlew") {
        rig.call([&] { rig.driver->abort_slew(); });
    } else if (next == "MoveAxis") {
        rig.call([&] { rig.driver->move_axis(1, 1.0); });
        rig.call([&] { rig.driver->move_axis(1, 0.0); });
    } else if (next == "RightAscensionRate") {
        rig.call([&] { rig.driver->set_right_ascension_rate(0.5); });
    } else if (next == "TrackingRate") {
        rig.call([&] { rig.driver->set_tracking_rate(1); });
    } else if (next == "Sync") {
        rig.call([&] { rig.driver->sync_to_coordinates(rig.driver->get_right_ascension(), 40.0); });
    }
    rig.run_for(3s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK(rig.mount.start_count(1) == starts);
    rig.call([&] { rig.driver->set_tracking(false); });
    rig.run_for(1s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4048: a stop of the DeclinationRate offset that failed stays owed. The next command that asks for the stop sends it,
// also after an AbortSlew that failed too: none answers success over a Dec that moves.
TEST_CASE("SkyWatcher state - a failed stop of the DeclinationRate offset is sent again (#4048)",
          "[skywatcher][async][abort][goto-safety]") {
    const std::string next =
        GENERATE("DeclinationRate", "DeclinationRate, Tracking on", "TrackingRate", "failed AbortSlew");
    CAPTURE(next);
    Rig rig;
    if (next == "DeclinationRate, Tracking on") {
        rig.driver->set_declination_rate(10.0);
        rig.call([&] { rig.driver->set_tracking(true); });
    } else {
        outlive_tracking(rig);
    }
    const auto command = [&] {
        if (next == "TrackingRate") {
            rig.driver->set_tracking_rate(0);
        } else if (next == "failed AbortSlew") {
            rig.driver->set_tracking(false);
        } else {
            rig.driver->set_declination_rate(0.0);
        }
    };
    rig.mount.ignore_ramped_stops(2, 1);
    CHECK(error_code_of([&] { rig.call(command); }) != 0);
    REQUIRE(rig.mount.axis_running(2));
    if (next == "failed AbortSlew") {
        rig.mount.reject_instant_stop(2, 1);
        CHECK(error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) != 0);
        REQUIRE(rig.mount.axis_running(2));
    }
    rig.call(command);
    CHECK_FALSE(rig.mount.axis_running(2));
    const int stops = rig.mount.stop_count(2);
    rig.call([&] { rig.driver->set_declination_rate(0.0); });
    CHECK(rig.mount.stop_count(2) == stops);  // nothing is owed any more
    rig.driver->set_connected(false);
}

// #4048: a second Tracking=false or an AbortSlew takes Dec from a Tracking=false that waits for the DeclinationRate
// offset to stop. It sends its own stop, and the first cannot say that Dec rests: the newer stop may still fail.
TEST_CASE("SkyWatcher state - a Tracking=false that lost Dec to another one does not report success (#4048)",
          "[skywatcher][async][goto-safety]") {
    const bool abort = GENERATE(false, true);
    CAPTURE(abort);
    Rig rig;
    outlive_tracking(rig);
    rig.mount.ignore_ramped_stops(2, abort ? 1 : 2);
    if (abort) rig.mount.reject_instant_stop(2, 1);
    auto first = async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->set_tracking(false); }); });
    rig.run_for(200ms);
    CHECK(error_code_of(
              [&] { rig.call([&] { abort ? rig.driver->abort_slew() : rig.driver->set_tracking(false); }); }) != 0);
    REQUIRE(rig.until([&] { return first.wait_for(0s) == std::future_status::ready; }, 10s));
    CHECK(first.get() != 0);
    REQUIRE(rig.mount.axis_running(2));
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4048: a stop of the DeclinationRate offset waits for Dec, a newer command starts the offset again, and a third one
// stops it before Dec rests. The late end of the first does not hide the start from the third.
TEST_CASE(
    "SkyWatcher state - an older stop of the DeclinationRate offset leaves a newer start to the next stop (#4048)",
    "[skywatcher][async][goto-safety]") {
    const bool by_rate = GENERATE(false, true);
    CAPTURE(by_rate);
    Rig rig;
    rig.driver->set_declination_rate(10.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.mount.hold_running(2, true);
    const auto send = [&](bool run) {
        const int stops = rig.mount.stop_count(2);
        auto sent = async_on_clock(rig.clock, [&rig, by_rate, run] {
            return error_code_of(
                [&] { by_rate ? rig.driver->set_declination_rate(run ? 20.0 : 0.0) : rig.driver->set_tracking(run); });
        });
        CHECK(rig.until([&] { return rig.mount.stop_count(2) > stops; }, 3s));
        return sent;
    };
    auto older = send(false);
    auto newer = send(true);
    REQUIRE(rig.until([&] { return older.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK(older.get() == 0);
    auto last = send(false);
    rig.mount.hold_running(2, false);
    REQUIRE(rig.until([&] { return last.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK(last.get() == 0);
    REQUIRE(rig.until([&] { return newer.wait_for(0s) == std::future_status::ready; }, 5s));
    rig.run_for(2s);
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.ra_tracks() == by_rate);
    CHECK(rig.driver->get_tracking() == by_rate);
    rig.driver->set_connected(false);
}

// #4048: the limit guard cannot stop a DeclinationRate offset past the limit. An RA MoveAxis that starts then is no
// start from rest: the crossing stays, and the guard stops both axes.
TEST_CASE("SkyWatcher state - a MoveAxis beside a DeclinationRate offset keeps the limit crossing (#4048)",
          "[skywatcher][async][limits][moveaxis][goto-safety]") {
    alpacacore::util::MotionLimits limits;
    limits.min_altitude_deg = 0.0;
    Rig rig(FakeMountProfile::wave_100i(), {}, limits);
    outlive_tracking(rig);
    rig.run_for(3s);
    rig.mount.ignore_ramped_stops(2, 1000);
    rig.mount.jump_axis_degrees(2, 170.0);
    const int stops = rig.mount.stop_count(2);
    REQUIRE(rig.until([&] { return rig.mount.stop_count(2) > stops; }, 10s));
    REQUIRE(rig.driver->get_altitude() < 0.0);
    rig.call([&] { rig.driver->move_axis(0, 0.01); });
    rig.mount.ignore_ramped_stops(2, 0);
    CHECK(rig.until([&] { return !rig.mount.axis_running(1) && !rig.mount.axis_running(2); }, 30s));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.run_for(1s);  // the guard's stop ends: a disconnect would wait for it off the clock
    rig.driver->set_connected(false);
}

// #4048: with Tracking off, Tracking=false stops the DeclinationRate offset and leaves RA alone, so a board that
// refuses a stop of RA cannot turn Tracking on.
TEST_CASE("SkyWatcher state - Tracking=false with Tracking off sends RA nothing (#4048)",
          "[skywatcher][async][moveaxis][abort][goto-safety]") {
    const bool jog = GENERATE(false, true);
    CAPTURE(jog);
    Rig rig;
    outlive_tracking(rig);
    if (jog) rig.call([&] { rig.driver->move_axis(0, 1.0); });
    rig.mount.reject_ramped_stops(1, 1);
    const int stops = rig.mount.stop_count(1);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_tracking(false); }); }) == 0);
    CHECK(rig.mount.stop_count(1) == stops);
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.mount.axis_running(1) == jog);
    CHECK_FALSE(rig.driver->get_tracking());
    rig.call([&] { rig.driver->abort_slew(); });
    rig.run_for(1s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    rig.driver->set_connected(false);
}

// #4048: Tracking=true waits for Dec, and the time limit of a jog has left RA at rest. A Tracking=false whose stop of
// RA is refused does not turn Tracking on over it, so the next AbortSlew starts nothing.
TEST_CASE("SkyWatcher state - a refused stop of an RA axis at rest does not turn Tracking on (#4048)",
          "[skywatcher][async][moveaxis][abort][goto-safety]") {
    Rig rig;
    rig.driver->set_move_axis_time_limit(1s);
    rig.driver->set_declination_rate(10.0);
    rig.mount.hold_running(2, true);
    auto on = async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->set_tracking(true); }); });
    REQUIRE(rig.until([&] { return rig.ra_tracks() && rig.mount.stop_count(2) > 0; }, 3s));
    rig.call([&] { rig.driver->move_axis(0, 1.0); });
    REQUIRE(rig.until([&] { return !rig.driver->get_tracking() && !rig.mount.axis_running(1); }, 4s));
    REQUIRE(on.wait_for(0s) != std::future_status::ready);
    const int starts = rig.mount.start_count(1);
    rig.mount.reject_ramped_stops(1, 1);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_tracking(false); }); }) != 0);
    CHECK_FALSE(rig.driver->get_tracking());
    rig.mount.hold_running(2, false);
    rig.call([&] { rig.driver->abort_slew(); });
    REQUIRE(rig.until([&] { return on.wait_for(0s) == std::future_status::ready; }, 5s));
    rig.run_for(2s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK(rig.mount.start_count(1) == starts);
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4048: the limit guard watches a DeclinationRate offset that runs with Tracking off, and sends a stop of it that
// failed again on every poll.
TEST_CASE("SkyWatcher state - the limit guard stops a DeclinationRate offset with Tracking off (#4048)",
          "[skywatcher][async][limits][goto-safety]") {
    const std::string from = GENERATE("the time limit of a jog", "a Tracking=false that failed");
    CAPTURE(from);
    alpacacore::util::MotionLimits limits;
    limits.min_altitude_deg = 0.0;
    Rig rig(FakeMountProfile::wave_100i(), {}, limits);
    if (from == "the time limit of a jog") {
        outlive_tracking(rig);
    } else {
        rig.driver->set_declination_rate(10.0);
        rig.call([&] { rig.driver->set_tracking(true); });
        rig.mount.ignore_ramped_stops(2, 1);
        CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_tracking(false); }); }) != 0);
    }
    rig.mount.ignore_ramped_stops(2, 1);  // the guard's first stop
    rig.run_for(5s);
    REQUIRE(rig.driver->get_altitude() > 0.0);
    REQUIRE(rig.mount.axis_running(2));
    rig.mount.jump_axis_degrees(2, 170.0);
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 30s));
    CHECK(rig.driver->get_altitude() < 0.0);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.run_for(1s);  // the guard's stop ends: a disconnect would wait for it off the clock
    rig.driver->set_connected(false);
}

// #4048: the board refuses a stop that a Tracking=true sends to end a FindHome. The write fails, the FindHome still has
// the mount, and its own end stops both axes.
TEST_CASE("SkyWatcher state - a FindHome keeps the mount when Tracking=true cannot stop it (#4048)",
          "[skywatcher][async][homefailure][goto-safety]") {
    const int refused = GENERATE(1, 2);
    CAPTURE(refused);
    Rig rig(FakeMountProfile::eqm35_pro());
    rig.mount.jump_axis_degrees(1, 40.0);
    rig.mount.jump_axis_degrees(2, 40.0);
    rig.driver->find_home();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1) && rig.mount.axis_in_goto(2); }));
    rig.mount.reject_instant_stop(refused, 1);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_tracking(true); }); }) != 0);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.idle());
    REQUIRE(rig.until([&] { return !rig.slewing_error().empty(); }, 120s));
    CHECK(rig.slewing_error().starts_with("FindHome failed"));
    CHECK_FALSE(rig.driver->get_at_home());
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4018, decision 0007 rule 9: a client can send AbortSlew as often as it likes, so the end of its goto is no warning.
TEST_CASE("SkyWatcher state - an aborted goto is not logged as a failure (#4018)", "[skywatcher][async][abort]") {
    const alpacacore::test::CaseLog log;
    using alpacacore::logging::LogLevel;
    Rig rig;
    SECTION("AbortSlew") {
        rig.start_tracking_goto();
        rig.call([&] { rig.driver->abort_slew(); });
        REQUIRE(rig.until([&] { return log.count("Slew wait cancelled") > 0; }, 5s));
        CHECK(log.count("Async slew ended", LogLevel::Debug) == 1);
        CHECK(log.count("Async slew", LogLevel::Warn) == 0);
    }
    SECTION("a goto that fails by itself is") {
        rig.mount.jump_axis_degrees(2, 20.0);
        rig.call([&] { rig.driver->set_tracking(true); });
        rig.mount.reject_start_motion(2, 10);
        rig.driver->slew_to_coordinates_async(rig.driver->get_sidereal_time(), 40.0);
        REQUIRE(rig.until([&] { return !rig.slewing_error().empty(); }, 10s));
        CHECK(log.count("Async slew failed", LogLevel::Warn) == 1);
    }
    rig.driver->set_connected(false);
}

// The jog arrives after the goto's start and before its body runs: the body finds its axes taken and sends nothing.
TEST_CASE("SkyWatcher state - a goto whose axis a jog took before its body ran is never sent (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    alpacacore::test::Latch body;  // before the driver, which joins the held body
    Rig rig;
    const alpacacore::test::ReleaseLatchOnExit release{body};
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    sw::seams_for_testing(*rig.driver).slew_spawn.set(alpacacore::test::spawn_held_by(body));
    rig.driver->slew_to_coordinates_async(std::fmod(rig.driver->get_sidereal_time() - 2.0 + 24.0, 24.0), 40.0);
    rig.mount.set_stop_ramp_ms(0);
    rig.driver->move_axis(0, 1.0);
    const int targets = rig.mount.frames_seen('S');
    body.release();
    rig.run_for(3s);
    CHECK(rig.mount.frames_seen('S') == targets);
    CHECK(rig.mount.axis_running(1));  // the jog runs on
    rig.call([&] { rig.driver->move_axis(0, 0.0); });
    REQUIRE(rig.until([&] { return rig.idle(); }, 5s));
    CHECK(rig.until([&] { return rig.ra_tracks(); }, 5s));  // the restore follows the end of Slewing
    rig.driver->set_connected(false);
}

// The home search goes on by phases, each with its own gotos. After a jog none follows, and FindHome says it failed.
TEST_CASE("SkyWatcher state - an AutoHome that a jog interrupted sends no further phase (#3903)",
          "[skywatcher][async][moveaxis][homefailure][goto-safety]") {
    const alpacacore::test::CaseLog log;
    Rig rig;
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.driver->find_home();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1) && rig.mount.axis_in_goto(2); }));
    const int targets = rig.mount.frames_seen('S');
    const int dec_starts = rig.mount.start_count(2);
    rig.call([&] { rig.driver->move_axis(0, 1.0); });
    rig.run_for(10s);
    CHECK(rig.mount.axis_running(1));  // the jog is the client's to end
    rig.call([&] { rig.driver->move_axis(0, 0.0); });
    REQUIRE(rig.until([&] { return !rig.slewing_error().empty(); }, 10s));
    rig.run_for(15s);
    CHECK(rig.slewing_error().find("FindHome failed") != std::string::npos);
    CHECK(log.count("FindHome failed", alpacacore::logging::LogLevel::Info) == 1);  // a client's jog is no fault
    CHECK(log.count("FindHome failed", alpacacore::logging::LogLevel::Warn) == 0);
    CHECK(rig.mount.frames_seen('S') == targets);
    CHECK(rig.mount.start_count(2) == dec_starts);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.driver->get_at_home());
    rig.driver->set_connected(false);
}

// Without home sensors FindHome is one goto. The jog leaves the mount away from home: FindHome fails, at INFO.
TEST_CASE("SkyWatcher state - a FindHome goto that a jog interrupted fails without a warning (#3903)",
          "[skywatcher][async][moveaxis][homefailure][goto-safety]") {
    const alpacacore::test::CaseLog log;
    Rig rig(FakeMountProfile::eqm35_pro());
    rig.mount.jump_axis_degrees(1, 40.0);
    rig.driver->find_home();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1); }));
    rig.call([&] { rig.driver->move_axis(0, 1.0); });
    rig.run_for(2s);
    rig.call([&] { rig.driver->move_axis(0, 0.0); });
    REQUIRE(rig.until([&] { return !rig.slewing_error().empty(); }, 60s));
    CHECK(rig.slewing_error().find("FindHome failed") != std::string::npos);
    CHECK_FALSE(rig.driver->get_at_home());
    CHECK(log.count("FindHome failed", alpacacore::logging::LogLevel::Info) == 1);
    CHECK(log.count("FindHome failed", alpacacore::logging::LogLevel::Warn) == 0);
    rig.driver->set_connected(false);
}

// #4018: without home sensors FindHome is a goto and its settle time. A jog that starts in the settle time is the
// client's to end; FindHome then says that another command took the mount, at INFO.
TEST_CASE("SkyWatcher state - a FindHome leaves a jog in its settle time to the client (#4018)",
          "[skywatcher][async][moveaxis][homefailure][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    const alpacacore::test::CaseLog log;
    Rig rig(FakeMountProfile::eqm35_pro());
    rig.driver->set_slew_settle_time(10);
    rig.mount.jump_axis_degrees(1, 10.0);
    rig.driver->find_home();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1); }));
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(1); }));
    rig.run_for(5s);
    REQUIRE_FALSE(rig.idle());
    rig.call([&] { rig.driver->move_axis(axis, 1.0); });
    rig.run_for(20s);  // past the settle time
    CHECK(rig.mount.axis_running(axis + 1));
    CHECK(rig.slewing_error().empty());
    rig.call([&] { rig.driver->move_axis(axis, 0.0); });
    REQUIRE(rig.until([&] { return !rig.slewing_error().empty(); }, 10s));
    CHECK(rig.slewing_error() == "FindHome failed: another motion command took the mount");
    CHECK_FALSE(rig.driver->get_at_home());
    CHECK_FALSE(rig.mount.axis_running(axis + 1));
    CHECK(log.count("FindHome failed", alpacacore::logging::LogLevel::Info) == 1);
    CHECK(log.count("FindHome failed", alpacacore::logging::LogLevel::Warn) == 0);
    rig.driver->set_connected(false);
}

// #4018: the same for a jog that took an axis during the goto, or while the goto waited for the axis to stop. The
// goto's 180 s limit, its refused dispatch and an unknown exception leave the jog running.
TEST_CASE("SkyWatcher state - a FindHome that ends under a jog leaves the jog to the client (#4018)",
          "[skywatcher][async][moveaxis][homefailure][goto-safety]") {
    std::atomic<std::thread::id> body{};
    std::atomic<bool> landing{false};  // the body reads the axes again once its goto has ended
    std::atomic<bool> fail_body{false};
    // Before the driver, whose threads log to it.
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                             [&](alpacacore::logging::LogLevel, std::string_view line) {
                                                 const auto self = std::this_thread::get_id();
                                                 if (line.starts_with("MC :S")) body = self;  // a goto
                                                 if (!line.starts_with("MC :j") || body.load() != self) return;
                                                 landing = true;
                                                 if (fail_body.exchange(false)) throw 7;
                                             });
    Rig rig(FakeMountProfile::eqm35_pro());
    rig.driver->set_move_axis_time_limit(300s);
    rig.mount.jump_axis_degrees(1, 40.0);
    std::chrono::seconds run{};
    SECTION("the goto's time limit") {
        rig.driver->find_home();
        REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1); }));
        rig.call([&] { rig.driver->move_axis(0, 1.0); });
        run = 200s;
    }
    SECTION("an unknown exception") {
        rig.driver->find_home();
        REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1); }));
        rig.run_for(1s);  // past the reads of the dispatch
        landing = false;
        REQUIRE(rig.until([&] { return landing.load(); }));
        rig.mount.hold_running(2, true);  // the landing check of Dec goes on reading
        rig.call([&] { rig.driver->move_axis(0, 1.0); });
        fail_body = true;
        REQUIRE(rig.until([&] { return !fail_body; }, 5s));
        rig.mount.hold_running(2, false);
        run = 5s;
    }
    SECTION("the goto's dispatch") {
        rig.call([&] { rig.driver->set_tracking(true); });
        const int targets = rig.mount.frames_seen('S');
        const int stops = rig.mount.stop_count(1);
        rig.mount.hold_running(1, true);
        rig.driver->find_home();
        REQUIRE(rig.until([&] { return rig.mount.stop_count(1) > stops; }, 2s));
        rig.driver->move_axis(1, 1.0);
        rig.mount.hold_running(1, false);
        rig.run_for(1s);
        REQUIRE(rig.mount.frames_seen('S') == targets);  // the dispatch lost its axes
        run = 5s;
    }
    const int channel = rig.mount.axis_running(1) ? 1 : 2;
    rig.run_for(run);
    CHECK(rig.mount.axis_running(channel));
    CHECK(rig.slewing_error().empty());
    rig.call([&] { rig.driver->move_axis(channel - 1, 0.0); });
    REQUIRE(rig.until([&] { return !rig.slewing_error().empty(); }, 15s));
    CHECK(rig.slewing_error().starts_with("FindHome failed"));
    CHECK_FALSE(rig.mount.axis_running(channel));
    CHECK_FALSE(rig.driver->get_at_home());
    rig.driver->set_connected(false);
}

// #4018: past its time limit a FindHome stops both axes and checks that they rest, with the locks free. A MoveAxis that
// is accepted during that check is the client's to end, and the check runs again after it.
TEST_CASE("SkyWatcher state - a MoveAxis during the stop of a FindHome past its time limit runs on (#4018)",
          "[skywatcher][async][moveaxis][homefailure][deadline][goto-safety]") {
    struct Search {
        std::string name;
        bool sensors;
        bool earlier_jog;  // held past the limit, so the stop goes out at its end
    };
    const auto search = GENERATE(Search{"goto", false, false}, Search{"goto after a jog", false, true},
                                 Search{"AutoHome", true, false});
    const int axis = GENERATE(0, 1);
    struct Jog {
        std::chrono::milliseconds length;  // the check gives up after 3 s and up to three polls
        bool slow_brake;                   // the axis brakes for longer than that before the jog can start
    };
    const auto jog = GENERATE(Jog{20s, false}, Jog{3500ms, false}, Jog{20s, true});
    CAPTURE(search.name, axis, jog.length.count(), jog.slow_brake);
    Rig rig(search.sensors ? FakeMountProfile::wave_100i() : FakeMountProfile::eqm35_pro());
    rig.driver->set_move_axis_time_limit(300s);
    rig.mount.jump_axis_degrees(2, 40.0);
    rig.driver->find_home();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(2); }));
    rig.mount.set_axis_running(2, true, /*speed_mode=*/false);  // Dec stalls in goto mode
    // The way to the limit takes coarse steps: at 50 ms the 18 runs took the ctest limit of 900 s under ASan.
    if (search.earlier_jog) {
        rig.call([&] { rig.driver->move_axis(axis, -1.0); });
        rig.run_for(190s, 1s);
        rig.call([&] { rig.driver->move_axis(axis, 0.0); });
    }
    const int stops = rig.mount.frames_seen('L');
    REQUIRE(rig.until([&] { return rig.mount.frames_seen('L') >= stops + 2; }, 310s, 1s));
    rig.mount.hold_running(axis + 1, jog.slow_brake);
    auto started = async_on_clock(rig.clock, [&] { rig.driver->move_axis(axis, 1.0); });
    if (jog.slow_brake) rig.run_for(4500ms);
    rig.mount.hold_running(axis + 1, false);
    REQUIRE(rig.until([&] { return started.wait_for(0s) == std::future_status::ready; }));
    REQUIRE_NOTHROW(started.get());
    rig.run_for(jog.length);
    CHECK(rig.mount.axis_running(axis + 1));
    CHECK(rig.slewing_error().empty());
    rig.call([&] { rig.driver->move_axis(axis, 0.0); });
    REQUIRE(rig.until([&] { return !rig.slewing_error().empty(); }, 15s));
    CHECK(rig.slewing_error() == (search.sensors
                                      ? "FindHome failed: AutoHome: axes did not stop after 300 s; the driver stopped "
                                        "the mount"
                                      : "FindHome failed: Slew timed out; the driver stopped the mount"));
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_at_home());
    rig.driver->set_connected(false);
}

// The board reports RA running past the stop's 5 s, so the restore of tracking waits in its own stop when a new jog
// takes RA. The jog owns Tracking from there: the restore's failure is not the client's, and the jog's end restores.
TEST_CASE("SkyWatcher state - a jog that overtakes the tracking restore keeps Tracking on (#3903)",
          "[skywatcher][async][moveaxis]") {
    Rig rig;
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->move_axis(0, 1.0); });
    rig.mount.hold_running(1, true);
    rig.driver->move_axis(0, 0.0);
    const int stops = rig.mount.stop_count(1);
    REQUIRE(rig.until([&] { return rig.mount.stop_count(1) > stops; }, 10s));  // the restore's own stop
    auto jog = async_on_clock(rig.clock, [&] { rig.driver->move_axis(0, 1.0); });
    REQUIRE(rig.until([&] { return rig.mount.stop_count(1) > stops + 1; }, 2s));
    rig.run_for(500ms);  // the restore's wait finds RA taken
    rig.mount.hold_running(1, false);
    REQUIRE(rig.until([&] { return jog.wait_for(0s) == std::future_status::ready; }, 10s));
    REQUIRE_NOTHROW(jog.get());
    CHECK(rig.driver->get_tracking());
    CHECK(rig.slewing_error().empty());
    CHECK(rig.mount.axis_running(1));
    rig.call([&] { rig.driver->move_axis(0, 0.0); });
    REQUIRE(rig.until([&] { return rig.idle() && rig.ra_tracks(); }, 10s));
    CHECK(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// A short goto lands ahead of the sky and is held at rest until the sky is there. A Disconnect does not wait for that,
// and no goto and no tracking restart follow it.
TEST_CASE("SkyWatcher state - a Disconnect ends the hold after a landing at once (#3903)",
          "[skywatcher][async][goto-safety]") {
    Rig rig{FakeMountProfile::eqm35_pro()};
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.driver->slew_to_coordinates_async(rig.driver->get_right_ascension(), rig.driver->get_declination() - 1.0);
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(2); }));
    REQUIRE(rig.until([&] { return !rig.mount.axis_in_goto(1) && !rig.mount.axis_in_goto(2); }));
    const int targets = rig.mount.frames_seen('S');
    const int ra_starts = rig.mount.start_count(1);
    rig.run_for(500ms);  // past the landing settle
    REQUIRE(rig.driver->get_slewing());
    REQUIRE(rig.mount.start_count(1) == ra_starts);  // in the hold: tracking not restarted yet
    auto disconnect = async_on_clock(rig.clock, [&] { rig.driver->set_connected(false); });
    CHECK(disconnect.wait_for(0s) == std::future_status::ready);  // the clock stood still
    REQUIRE(rig.until([&] { return disconnect.wait_for(0s) == std::future_status::ready; }));
    disconnect.get();
    rig.clock.advance(10s);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.mount.frames_seen('S') == targets);
    CHECK(rig.mount.start_count(1) == ra_starts);
}

// The first goto waits for RA to stop when a second one replaces it. Its dispatch then fails, and that failure is not
// the second goto's: Slewing stays true and the second goto runs to its target.
TEST_CASE("SkyWatcher state - a goto replaced before its dispatch leaves Slewing to the new goto (#3903)",
          "[skywatcher][async][goto-safety]") {
    Rig rig;
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    const int targets = rig.mount.frames_seen('S');
    const int stops = rig.mount.stop_count(1);
    rig.mount.hold_running(1, true);
    rig.target_ra = std::fmod(rig.driver->get_sidereal_time() - 2.0 + 24.0, 24.0);
    rig.driver->slew_to_coordinates_async(rig.target_ra, 30.0);
    REQUIRE(rig.until([&] { return rig.mount.stop_count(1) > stops; }, 2s));
    rig.run_for(200ms);  // the dispatch waits for RA
    REQUIRE(rig.mount.frames_seen('S') == targets);
    rig.driver->slew_to_coordinates_async(rig.target_ra, Rig::kTargetDec);
    rig.run_for(500ms);  // the first body finds its axes taken
    CHECK(rig.driver->get_slewing());
    rig.mount.hold_running(1, false);
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1) && rig.mount.axis_in_goto(2); }));
    CHECK(rig.driver->get_slewing());
    REQUIRE(rig.until([&] { return rig.idle(); }));
    CHECK(rig.on_target());
    CHECK(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// The home search waits for the end of the jog that took its axis. A Disconnect ends that wait too.
TEST_CASE("SkyWatcher state - a Disconnect ends an AutoHome that waits for a jog (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    Rig rig;
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.mount.set_stop_ramp_ms(0);
    rig.driver->find_home();
    REQUIRE(rig.until([&] { return rig.mount.axis_in_goto(1) && rig.mount.axis_in_goto(2); }));
    rig.call([&] { rig.driver->move_axis(0, 1.0); });
    rig.run_for(2s);
    REQUIRE(rig.mount.axis_running(1));
    const int targets = rig.mount.frames_seen('S');
    auto disconnect = async_on_clock(rig.clock, [&] { rig.driver->set_connected(false); });
    CHECK(disconnect.wait_for(0s) == std::future_status::ready);  // the clock stood still
    REQUIRE(rig.until([&] { return disconnect.wait_for(0s) == std::future_status::ready; }));
    disconnect.get();
    rig.clock.advance(10s);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.mount.frames_seen('S') == targets);
}

// Tracking belongs to the goto's end while the goto drives RA: the write is kept for the landing, and the goto reaches
// its target either way.
TEST_CASE("SkyWatcher state - Tracking written during a goto holds after the landing (#3903)",
          "[skywatcher][async][goto-safety]") {
    Rig rig;
    rig.start_tracking_goto();
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK(rig.driver->get_slewing());
    SECTION("off: RA is stopped at the target") {
        REQUIRE(rig.until([&] { return rig.idle(); }));
        CHECK(rig.on_target());
        rig.run_for(5s);
        CHECK_FALSE(rig.driver->get_tracking());
        CHECK_FALSE(rig.mount.axis_running(1));
    }
    SECTION("off and on again: RA tracks at the target") {
        rig.call([&] { rig.driver->set_tracking(true); });
        CHECK(rig.mount.axis_in_goto(1));  // the write did not take RA from the goto
        REQUIRE(rig.until([&] { return rig.idle(); }));
        CHECK(rig.on_target());
        CHECK(rig.driver->get_tracking());
        CHECK(rig.ra_tracks());
    }
    rig.driver->set_connected(false);
}

// A TrackingRate write used to start the RA drive over the goto. It waits for the landing, as the rate offsets do.
TEST_CASE("SkyWatcher state - a TrackingRate written during a goto applies after the landing (#3903)",
          "[skywatcher][async][goto-safety]") {
    Rig rig;
    rig.start_tracking_goto();
    rig.call([&] { rig.driver->set_tracking_rate(1); });
    CHECK(rig.mount.axis_in_goto(1));
    CHECK(rig.mount.axis_in_goto(2));
    REQUIRE(rig.until([&] { return rig.idle(); }));
    CHECK(rig.on_target());
    CHECK(rig.ra_tracks());
    const double rate = static_cast<double>(rig.mount.kTimerFreq) / rig.mount.step_period(1) * 360.0 / rig.mount.kCpr;
    CHECK(std::abs(rate * 3600.0 - 14.511) < 0.01);  // Lunar, arcsec per second
    rig.driver->set_connected(false);
}

// #3921: a jog or a pulse owns RA as a goto does. The write leaves its rate alone, and its end drives the new one.
TEST_CASE("SkyWatcher state - a TrackingRate written during an RA jog or pulse applies when it ends (#3921)",
          "[skywatcher][async][moveaxis][pulse]") {
    const bool jog = GENERATE(true, false);
    CAPTURE(jog);
    Rig rig;
    rig.call([&] { rig.driver->set_tracking(true); });
    const auto sidereal = rig.mount.step_period(1);
    if (jog) {
        rig.call([&] { rig.driver->move_axis(0, 1.0); });
    } else {
        rig.driver->pulse_guide(2, 5000);
    }
    REQUIRE(rig.until([&] { return rig.mount.step_period(1) != sidereal; }, 5s));
    const auto period = rig.mount.step_period(1);
    const int rate_writes = rig.mount.frames_seen('I');
    rig.call([&] { rig.driver->set_tracking_rate(1); });
    CHECK(rig.mount.frames_seen('I') == rate_writes);
    CHECK(rig.mount.step_period(1) == period);
    CHECK(rig.mount.axis_running(1));
    if (jog) rig.call([&] { rig.driver->move_axis(0, 0.0); });
    const auto rate = [&] {
        return static_cast<double>(rig.mount.kTimerFreq) / rig.mount.step_period(1) * 360.0 / rig.mount.kCpr * 3600.0;
    };
    CHECK(rig.until([&] { return rig.ra_tracks() && std::abs(rate() - 14.511) < 0.01; }, 10s));  // Lunar, arcsec/s
    rig.driver->set_connected(false);
}

// The body start is refused after a Tracking=false that was kept for the landing: no landing comes, so RA stops here.
TEST_CASE("SkyWatcher state - a refused goto start stops the drive a Tracking=false left to it (#3903)",
          "[skywatcher][async][goto-safety]") {
    Rig rig;
    rig.call([&] { rig.driver->set_tracking(true); });
    sw::seams_for_testing(*rig.driver).slew_spawn.set([&](const std::function<void()>&) -> std::thread {
        rig.driver->set_tracking(false);
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK(error_code_of([&] {
              rig.driver->slew_to_coordinates_async(std::fmod(rig.driver->get_sidereal_time() - 2.0 + 24.0, 24.0),
                                                    40.0);
          }) != 0);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    rig.driver->set_connected(false);
}

// RA stands still after the restore the board refused, so Tracking reads false and Slewing raises why, until the next
// command.
TEST_CASE("SkyWatcher state - a tracking restart the board refuses turns Tracking off and is raised (#3903)",
          "[skywatcher][async][moveaxis]") {
    const std::string after = GENERATE(as<std::string>{}, "jog", "goto");
    CAPTURE(after);
    Rig rig;
    if (after == "jog") {
        rig.call([&] { rig.driver->set_tracking(true); });
        rig.call([&] { rig.driver->move_axis(0, 1.0); });
        rig.mount.reject_start_motion(1, 1000);
        rig.call([&] { rig.driver->move_axis(0, 0.0); });
    } else {
        // Inside the landing deadband, so the first goto is the last and the next start is the drive's.
        rig.start_tracking_goto();
        rig.mount.reject_start_motion(1, 1000);
    }
    REQUIRE(rig.until([&] { return !rig.slewing_error().empty(); }));
    INFO(rig.slewing_error());
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    if (after == "jog") CHECK(rig.slewing_error().find("failed to restore tracking") != std::string::npos);
    rig.mount.reject_start_motion(1, 0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->abort_slew(); });
    REQUIRE(rig.until([&] { return rig.slewing_error().empty(); }, 5s));
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

// RA is back on its rate and only the DeclinationRate restart failed: Tracking stays true, and the error is raised.
TEST_CASE("SkyWatcher state - a refused DeclinationRate restart is raised with Tracking still on (#3903)",
          "[skywatcher][async][moveaxis]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    Rig rig;
    rig.mount.jump_axis_degrees(2, 45.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->set_declination_rate(10.0); });
    rig.call([&] { rig.driver->move_axis(axis, 1.0); });
    rig.mount.reject_start_motion(2, 1000);
    rig.call([&] { rig.driver->move_axis(axis, 0.0); });
    REQUIRE(rig.until([&] { return !rig.slewing_error().empty(); }, 10s));
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

// The jog's start is refused after it took the goto's axis. No jog runs whose end would stop the other axis, so the
// refusal stops both, and the goto does not go on.
TEST_CASE("SkyWatcher state - a refused jog that interrupted a goto leaves the mount stopped (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    Rig rig;
    rig.start_tracking_goto();
    const int targets = rig.mount.frames_seen('S');
    rig.mount.reject_start_motion(2, 1000);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->move_axis(1, 1.0); }); }) != 0);
    rig.mount.reject_start_motion(2, 0);
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(1) && !rig.mount.axis_running(2); }, 5s));
    rig.run_for(15s);
    CHECK(rig.mount.frames_seen('S') == targets);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK(rig.idle());
    rig.driver->set_connected(false);
}

// The start of an RA jog stops the drive first. When the board then refuses the jog, nothing turns RA.
TEST_CASE("SkyWatcher state - a refused RA jog over a tracking mount turns Tracking off (#3903)",
          "[skywatcher][async][moveaxis]") {
    Rig rig;
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.mount.reject_start_motion(1, 1);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->move_axis(0, 1.0); }); }) != 0);
    rig.run_for(1s);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.call([&] { rig.driver->set_tracking(true); });
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

// The stop of the refused start is for Dec only: RA tracks on, so Tracking still reads true.
TEST_CASE("SkyWatcher state - a refused Dec jog over a tracking mount leaves RA tracking (#3921)",
          "[skywatcher][async][moveaxis]") {
    Rig rig;
    rig.call([&] { rig.driver->set_tracking(true); });
    REQUIRE(rig.ra_tracks());
    rig.mount.reject_start_motion(2, 1);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->move_axis(1, 1.0); }); }) != 0);
    rig.run_for(1s);
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

// The value outlives the session (decision 0019), so only the connection check keeps the getter from answering it.
TEST_CASE("SkyWatcher state - SiteElevation is NotConnected after a disconnect, also when it was set",
          "[skywatcher][async]") {
    Rig rig;
    rig.driver->set_site_elevation(250.0);
    CHECK(rig.driver->get_site_elevation() == 250.0);
    rig.driver->set_connected(false);
    CHECK(error_code_of([&] { (void)rig.driver->get_site_elevation(); }) == alpacacore::AlpacaError::NotConnected);
}

// #3921: the renewal stopped the old jog and the board refused the new one, so no jog is left and Slewing says so.
TEST_CASE("SkyWatcher state - a renewal the board refuses ends the jog (#3921)", "[skywatcher][async][moveaxis]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    Rig rig;
    rig.driver->move_axis(axis, 1.0);
    rig.mount.reject_start_motion(axis + 1, 1);
    CHECK(error_code_of([&] { rig.driver->move_axis(axis, 2.0); }) != 0);
    rig.run_for(1s);
    CHECK_FALSE(rig.mount.axis_running(axis + 1));
    CHECK(rig.idle());
    rig.driver->set_connected(false);
}

// #3921: no stop gets through, so the old jog runs on. It keeps Slewing, its hold on the axis and a time limit.
TEST_CASE("SkyWatcher state - a renewal whose stop is lost leaves the jog its time limit (#3921)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    Rig rig;
    rig.driver->set_move_axis_time_limit(5s);
    rig.driver->move_axis(1, 1.0);
    rig.mount.lose_frames("KL");
    CHECK(error_code_of([&] { rig.driver->move_axis(1, 2.0); }) != 0);
    rig.mount.lose_frames("");
    rig.run_for(1s);
    REQUIRE(rig.mount.axis_running(2));
    CHECK(rig.driver->get_slewing());
    std::string refusal;
    CHECK(error_code_of([&] { rig.driver->pulse_guide(0, 100); }, &refusal) == AlpacaError::InvalidOperation);
    CHECK(refusal.find("an axis MoveAxis is moving") != std::string::npos);
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 10s));
    CHECK(rig.until([&] { return rig.slewing_error().find("longest allowed") != std::string::npos; }, 5s));
    rig.driver->set_connected(false);
}

// #3921: an AbortSlew takes the axis from a renewal that waits for the old jog to stop, and its own stop is refused.
// The renewal then stops the axis itself: answered, the jog is over; refused too, it keeps its time limit.
TEST_CASE("SkyWatcher state - a renewal a failed AbortSlew overtook leaves the jog its time limit (#3921)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int refusals = GENERATE(1, 2);
    CAPTURE(refusals);
    Rig rig;
    rig.driver->set_move_axis_time_limit(5s);
    rig.driver->move_axis(1, 1.0);
    rig.mount.ignore_ramped_stops(2, 1);  // the renewal's stop is answered and the axis runs on
    const int stops = rig.mount.stop_count(2);
    auto renewal = async_on_clock(rig.clock, [&] { rig.driver->move_axis(1, 2.0); });
    REQUIRE(alpacacore::test::wait_until([&] { return rig.mount.stop_count(2) > stops; }));
    rig.mount.reject_instant_stop(2, refusals);
    CHECK(error_code_of([&] { rig.driver->abort_slew(); }) != 0);
    REQUIRE(rig.until([&] { return renewal.wait_for(0s) == std::future_status::ready; }, 2s));
    CHECK(error_code_of([&] { renewal.get(); }) != 0);
    if (refusals == 1) {
        CHECK_FALSE(rig.mount.axis_running(2));
        CHECK(rig.idle());
        rig.run_for(8s);
        CHECK(rig.slewing_error().empty());
    } else {
        REQUIRE(rig.mount.axis_running(2));
        CHECK(rig.driver->get_slewing());
        CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 10s));
    }
    rig.driver->set_connected(false);
}

// #3921: the start of an RA jog has stopped the drive when an AbortSlew that fails on Dec ends it. Nothing turns RA.
TEST_CASE("SkyWatcher state - an RA jog a failed AbortSlew overtook turns Tracking off (#3921)",
          "[skywatcher][async][moveaxis]") {
    Rig rig;
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.mount.set_stop_ramp_ms(1000);
    const int stops = rig.mount.stop_count(1);
    auto jog = async_on_clock(rig.clock, [&] { rig.driver->move_axis(0, 1.0); });
    REQUIRE(alpacacore::test::wait_until([&] { return rig.mount.stop_count(1) > stops; }));
    rig.mount.reject_instant_stop(2, 1);
    CHECK(error_code_of([&] { rig.driver->abort_slew(); }) != 0);
    REQUIRE(rig.until([&] { return jog.wait_for(0s) == std::future_status::ready; }, 2s));
    CHECK(error_code_of([&] { jog.get(); }) != 0);
    rig.run_for(2s);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK(rig.idle());
    rig.call([&] { rig.driver->set_tracking(true); });
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

// #3921: the wait for the old jog to stop reaches its deadline in a sleep, and a goto takes the axes in that sleep. The
// MoveAxis has lost the axis: it must not stop the goto's.
TEST_CASE("SkyWatcher state - a MoveAxis that times out after a goto took its axis leaves the goto alone (#3921)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    Rig rig;
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.driver->move_axis(1, 1.0);
    rig.mount.ignore_ramped_stops(2, 1);  // answered, and the axis runs on
    std::string error;
    auto renewal =
        async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->move_axis(1, 2.0); }, &error); });
    rig.run_for(4950ms);  // the stop-wait's 5 s end in the next sleep
    REQUIRE(renewal.wait_for(0s) == std::future_status::timeout);
    rig.start_goto();
    REQUIRE(renewal.wait_for(0s) == std::future_status::ready);
    CHECK(renewal.get() != 0);
    CHECK(error == "Motion superseded before dispatch");
    CHECK(rig.until([&] { return !rig.mount.axis_in_goto(2) && rig.slewing_error().empty() && rig.idle(); }, 120s));
    CHECK(rig.on_target());
    rig.driver->set_connected(false);
}

// #3921: Tracking=false takes RA from a renewal whose own stop the board has answered. The jog is over: no Slewing, and
// no time limit that would raise an error later.
TEST_CASE("SkyWatcher state - a renewal that a Tracking write overtook ends the jog (#3921)",
          "[skywatcher][async][moveaxis]") {
    Rig rig;
    rig.driver->set_move_axis_time_limit(5s);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->move_axis(0, 1.0); });
    rig.mount.set_stop_ramp_ms(1000);
    const int stops = rig.mount.stop_count(1);
    auto renewal = async_on_clock(rig.clock, [&] { rig.driver->move_axis(0, 2.0); });
    REQUIRE(alpacacore::test::wait_until([&] { return rig.mount.stop_count(1) > stops; }));
    rig.call([&] { rig.driver->set_tracking(false); });
    REQUIRE(rig.until([&] { return renewal.wait_for(0s) == std::future_status::ready; }, 2s));
    CHECK(error_code_of([&] { renewal.get(); }) != 0);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK(rig.idle());
    rig.run_for(8s);
    CHECK(rig.slewing_error().empty());
    rig.driver->set_connected(false);
}

// #3921: the Dec leg of the goto that an RA jog interrupted runs on when AbortSlew's stop is refused. It stays with the
// jog, whose end stops it.
TEST_CASE("SkyWatcher state - a failed AbortSlew leaves the interrupted goto's other axis to the jog's end (#3921)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    Rig rig;
    rig.start_tracking_goto();
    rig.call([&] { rig.driver->move_axis(0, 1.0); });
    REQUIRE(rig.mount.axis_in_goto(2));
    rig.mount.reject_instant_stop(2, 1);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) != 0);
    rig.run_for(200ms);
    REQUIRE(rig.mount.axis_in_goto(2));
    std::string refusal;
    CHECK(error_code_of([&] { rig.driver->pulse_guide(0, 100); }, &refusal) == AlpacaError::InvalidOperation);
    CHECK(refusal.find("while a slew") != std::string::npos);
    rig.call([&] { rig.driver->move_axis(0, 0.0); });
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #3921: AbortSlew ended the pulse and its stop of Dec was refused. No flag says that Dec still moves, so the stop is
// owed to the next connect.
TEST_CASE("SkyWatcher state - a stop a failed AbortSlew could not send is owed to the next connect (#3921)",
          "[skywatcher][async][pulse][goto-safety]") {
    Rig rig;
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.driver->pulse_guide(0, 5000);
    REQUIRE(rig.until([&] { return rig.mount.axis_running(2); }, 5s));
    rig.mount.reject_instant_stop(2, 1);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) != 0);
    REQUIRE(rig.mount.axis_running(2));
    rig.mount.reject_ramped_stops(2, 10);
    rig.driver->set_connected(false);
    REQUIRE(rig.mount.axis_running(2));  // the disconnect's own stop was refused too
    rig.mount.reject_ramped_stops(2, 0);
    rig.call([&] { rig.driver->set_connected(true); });
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #3921: a stop is owed, from an AbortSlew that failed or from a relink whose stop was refused. The AbortSlew after it
// was answered on both axes, so nothing is owed any more and a short link loss leaves the tracking axis running. With a
// DeclinationRate it leaves no axis at rest and starts no stop check: its two answered stops settle the debt (#4048).
TEST_CASE("SkyWatcher state - an answered AbortSlew settles the stop an earlier failure owed (#3921)",
          "[skywatcher][async][linkloss][goto-safety]") {
    const bool relink = GENERATE(false, true);
    const double dec_rate = GENERATE(0.0, 10.0);
    CAPTURE(relink, dec_rate);
    Rig rig;
    if (relink) rig.reconnect_with_refused_stop();
    rig.driver->set_declination_rate(dec_rate);
    rig.call([&] { rig.driver->set_tracking(true); });  // takes RA from the relink's stop check
    if (!relink) {
        rig.mount.reject_instant_stop(2, 1);
        CHECK(error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) != 0);
    }
    rig.call([&] { rig.driver->abort_slew(); });
    REQUIRE(rig.until([&] { return rig.idle() && rig.ra_tracks(); }, 5s));
    rig.run_for(5s);  // the stop check has ended
    rig.require_tracks_through_link_loss();
    rig.driver->set_connected(false);
}

// #3921: the stop check sent the refused stop again and saw both axes at rest, so nothing is owed any more.
TEST_CASE("SkyWatcher state - a stop that the stop check verified is no longer owed (#3921)",
          "[skywatcher][async][linkloss][goto-safety]") {
    const bool relink = GENERATE(false, true);
    CAPTURE(relink);
    Rig rig;
    if (relink) {
        rig.reconnect_with_refused_stop();
    } else {
        rig.start_tracking_goto();
        for (const int axis : {1, 2}) rig.mount.reject_instant_stop(axis, 2);  // the AbortSlew's and the body's
        CHECK(error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) != 0);
    }
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(1) && !rig.mount.axis_running(2) && rig.idle(); }, 5s));
    rig.call([&] { rig.driver->set_tracking(true); });
    REQUIRE(rig.until([&] { return rig.ra_tracks(); }, 5s));
    rig.require_tracks_through_link_loss();
    rig.driver->set_connected(false);
}

namespace {

// A DeclinationRate offset that outlived its session: both axes turn, and the new session knows neither. The connect
// sends no stop.
struct LeftoverRig : Rig {
    explicit LeftoverRig(bool killed = false) {
        mount.jump_axis_degrees(2, 20.0);
        call([&] { driver->set_tracking(true); });
        call([&] { driver->set_declination_rate(10.0); });
        REQUIRE(mount.axis_running(2));
        const int stops = mount.stop_count(1) + mount.stop_count(2);
        if (killed) {
            restart_killed_service();
        } else {
            lose_link();
            reconnect();
        }
        run_for(1s);
        REQUIRE(mount.stop_count(1) + mount.stop_count(2) == stops);
        REQUIRE(ra_tracks());
        REQUIRE(mount.axis_running(2));
        REQUIRE_FALSE(driver->get_tracking());
        REQUIRE(driver->get_declination_rate() == 0.0);
    }
    // Tracking=true stops that Dec, but the board only answers the stop: Tracking is on and Dec still turns.
    void track_over_dec_that_turns() {
        const int stops = mount.stop_count(2);
        mount.ignore_ramped_stops(2, 1);
        call([&] { driver->set_tracking(true); });
        REQUIRE(mount.stop_count(2) == stops + 1);
        REQUIRE(driver->get_tracking());
        REQUIRE(mount.axis_running(2));
    }
    // RA turns at the drive rate, over 10 s.
    bool ra_turns_at_the_drive_rate() {
        const double before = mount.physical_degrees(1);
        run_for(10s);
        return std::abs((mount.physical_degrees(1) - before) / 10.0 - FakeSkyWatcherMount::kSiderealDegPerSec) < 0.0004;
    }
};

}  // namespace

// #4394: only AbortSlew stopped that Dec. Tracking=false stopped RA alone (#4009), also with Tracking on.
TEST_CASE("SkyWatcher async - Tracking=false stops a Dec offset that outlived its session (#4394)",
          "[skywatcher][async][relink][goto-safety]") {
    const bool killed = GENERATE(false, true);
    const bool tracking_on_first = GENERATE(false, true);
    CAPTURE(killed, tracking_on_first);
    LeftoverRig rig(killed);
    if (tracking_on_first) rig.track_over_dec_that_turns();
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.run_for(1s);
    const int stops = rig.mount.stop_count(2);
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK(rig.mount.stop_count(2) == stops);  // at rest: a no-op again
    rig.driver->set_connected(false);
}

// #4394: Tracking read true and DeclinationRate 0 while Dec drifted on.
TEST_CASE("SkyWatcher async - Tracking=true stops a Dec offset that outlived its session (#4394)",
          "[skywatcher][async][relink][goto-safety]") {
    const bool killed = GENERATE(false, true);
    const bool tracking_already_on = GENERATE(false, true);
    CAPTURE(killed, tracking_already_on);
    LeftoverRig rig(killed);
    if (tracking_already_on) rig.track_over_dec_that_turns();
    rig.mount.clear_motion_log();
    rig.call([&] { rig.driver->set_tracking(true); });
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
    rig.call([&] { rig.driver->set_tracking(true); });
    CHECK(rig.mount.frames_seen() == frames);
    sw::set_status_poll_paused_for_testing(*rig.driver, false);
    rig.driver->set_connected(false);
}

// #4394: DeclinationRate already reads 0, so that write was a no-op over a Dec that turned.
TEST_CASE("SkyWatcher async - DeclinationRate=0 stops a Dec offset that outlived its session (#4394)",
          "[skywatcher][async][relink][goto-safety]") {
    const bool tracking_on_first = GENERATE(false, true);
    CAPTURE(tracking_on_first);
    LeftoverRig rig;
    if (tracking_on_first) rig.track_over_dec_that_turns();
    rig.call([&] { rig.driver->set_declination_rate(0.0); });
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.ra_tracks());
    CHECK(rig.driver->get_tracking() == tracking_on_first);
    rig.driver->set_connected(false);
}

// #4394: RA came to rest in the gap, so the offset on Dec is all that is left of the old session.
TEST_CASE("SkyWatcher async - a Dec offset that outlived its session alone is stopped (#4394)",
          "[skywatcher][async][relink][goto-safety]") {
    const bool by_rate = GENERATE(false, true);
    CAPTURE(by_rate);
    Rig rig;
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->set_declination_rate(10.0); });
    rig.mount.set_axis_running(1, false);
    rig.lose_link();
    rig.reconnect();
    rig.run_for(1s);
    REQUIRE_FALSE(rig.mount.axis_running(1));
    REQUIRE(rig.mount.axis_running(2));
    rig.call([&] { by_rate ? rig.driver->set_declination_rate(0.0) : rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// #4394: a client ends its session with both writes, faster than the next status poll. Tracking=false finds the RA that
// outlived its session in the last poll (#4009), so the stop of Dec must leave that poll valid.
TEST_CASE("SkyWatcher async - Tracking=false right after DeclinationRate=0 stops both leftover axes (#4394)",
          "[skywatcher][async][relink][goto-safety]") {
    LeftoverRig rig;
    sw::set_status_poll_paused_for_testing(*rig.driver, true);
    rig.run_for(500ms);
    rig.call([&] { rig.driver->set_declination_rate(0.0); });
    CHECK_FALSE(rig.mount.axis_running(2));
    REQUIRE(rig.ra_tracks());
    rig.call([&] { rig.driver->set_tracking(false); });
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
    LeftoverRig rig;
    sw::set_status_poll_paused_for_testing(*rig.driver, true);  // the poll reads the status too
    rig.run_for(500ms);
    const auto send = [&] {
        return error_code_of([&] {
            rig.call([&] {
                if (write == Write::RateZero) {
                    rig.driver->set_declination_rate(0.0);
                } else {
                    rig.driver->set_tracking(write == Write::TrackingOn);
                }
            });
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
    LeftoverRig rig;
    if (owner == Owner::PulseGuide) rig.track_over_dec_that_turns();  // a pulse needs Tracking (#3909)
    const int stops = rig.mount.stop_count(2);
    const int starts = rig.mount.start_count(2);
    // A Park refuses Tracking=true.
    const int tracking_code = tracking_on && owner == Owner::Park ? AlpacaError::InvalidWhileParked : 0;
    const auto write_tracking = [&] {
        return error_code_of([&] { rig.call([&] { rig.driver->set_tracking(tracking_on); }); });
    };
    rig.mount.set_stop_ramp_ms(1500);
    auto command = async_on_clock(rig.clock, [&] {
        return error_code_of([&] {
            if (owner == Owner::MoveAxis) rig.driver->move_axis(1, 1.0);
            if (owner == Owner::PulseGuide) rig.driver->pulse_guide(0, 5000);
            if (owner == Owner::Park) rig.driver->park();
        });
    });
    REQUIRE(rig.until([&] { return rig.mount.stop_count(2) == stops + 1; }, 5s));
    REQUIRE(rig.mount.start_count(2) == starts);
    rig.call([&] { rig.driver->set_declination_rate(0.0); });
    CHECK(write_tracking() == tracking_code);
    CHECK(rig.mount.stop_count(2) == stops + 1);  // the command's own stop
    REQUIRE(rig.until([&] { return rig.mount.start_count(2) == starts + 1; }, 5s));
    REQUIRE(rig.until([&] { return command.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK(command.get() == 0);
    CHECK(write_tracking() == tracking_code);
    CHECK(rig.mount.stop_count(2) == stops + 1);
    CHECK(rig.mount.axis_running(2));
    rig.call([&] { rig.driver->abort_slew(); });
    rig.driver->set_connected(false);
}

// #4394: only a Dec that has turned since the connect counts, and the board says whether it still does.
TEST_CASE("SkyWatcher async - a Tracking write leaves a Dec that came to rest after the connect alone (#4394)",
          "[skywatcher][async][relink][goto-safety]") {
    LeftoverRig rig;
    const int stops = rig.mount.stop_count(2);
    const bool tracking_on = GENERATE(false, true);
    CAPTURE(tracking_on);
    SECTION("the last poll is older than the rest") {
        sw::set_status_poll_paused_for_testing(*rig.driver, true);
        rig.run_for(500ms);
        rig.mount.set_axis_running(2, false);
        rig.call([&] { rig.driver->set_tracking(tracking_on); });
        CHECK(rig.mount.stop_count(2) == stops);
        sw::set_status_poll_paused_for_testing(*rig.driver, false);
    }
    SECTION("a new DeclinationRate has Dec") {
        rig.track_over_dec_that_turns();
        rig.call([&] { rig.driver->set_declination_rate(5.0); });
        REQUIRE(rig.mount.stop_count(2) == stops + 2);
        rig.call([&] { rig.driver->set_tracking(tracking_on); });
        CHECK(rig.mount.axis_running(2) == tracking_on);
        rig.call([&] { rig.driver->set_declination_rate(0.0); });
        CHECK(rig.mount.stop_count(2) == stops + 3);  // the new offset's own stop, none for the old one
        CHECK_FALSE(rig.mount.axis_running(2));
    }
    SECTION("Dec turns again, from another controller") {
        rig.mount.set_axis_running(2, false);
        rig.run_for(500ms);
        rig.mount.set_axis_running(2, true);
        rig.run_for(500ms);
        rig.call([&] { rig.driver->set_tracking(tracking_on); });
        CHECK(rig.mount.stop_count(2) == stops);
        CHECK(rig.mount.axis_running(2));
    }
    rig.driver->set_connected(false);
}

// #4394: a Dec in GOTO mode is no DeclinationRate offset: a goto runs there that this session did not start.
TEST_CASE("SkyWatcher async - Tracking and DeclinationRate writes leave a Dec in GOTO mode alone (#4394)",
          "[skywatcher][async][relink][goto-safety]") {
    const auto write_all = [](Rig& rig) {
        for (const bool tracking : {false, true, true, false}) {
            CAPTURE(tracking);
            rig.call([&] { rig.driver->set_tracking(tracking); });
            rig.call([&] { rig.driver->set_declination_rate(0.0); });
        }
    };
    SECTION("found by the first connect") {
        Rig rig;
        rig.start_tracking_goto();
        rig.restart_killed_service();
        const int stops = rig.mount.stop_count(2);
        REQUIRE(rig.mount.axis_in_goto(2));
        write_all(rig);
        CHECK(rig.mount.axis_in_goto(2));
        // Another controller turns Dec at a speed before a poll reads it at rest: not what the connect left either.
        rig.mount.set_axis_running(2, true);
        write_all(rig);
        CHECK(rig.mount.axis_running(2));
        CHECK(rig.mount.stop_count(2) == stops);
        rig.driver->set_connected(false);
    }
    SECTION("started by another controller over the old offset") {
        LeftoverRig rig;
        const int stops = rig.mount.stop_count(2);
        rig.mount.set_axis_running(2, true, /*speed_mode=*/false);
        write_all(rig);
        CHECK(rig.mount.axis_running(2));
        CHECK(rig.mount.stop_count(2) == stops);
        rig.driver->set_connected(false);
    }
}

// #3921: the board starts the axis and nothing it answers arrives, the stop's answer included. That counts as a start.
TEST_CASE("SkyWatcher state - a MoveAxis whose start and stop go unanswered keeps Slewing and a time limit (#3921)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    Rig rig;
    rig.driver->set_move_axis_time_limit(5s);
    const int starts = rig.mount.start_count(2);
    rig.mount.ignore_instant_stops(2, 3);
    rig.mount.set_reply_hook([&] {
        if (rig.mount.start_count(2) > starts) rig.mount.set_silent(true);
    });
    CHECK(error_code_of([&] { rig.driver->move_axis(1, 1.0); }) != 0);
    rig.mount.set_reply_hook({});
    rig.mount.ignore_instant_stops(2, 0);
    rig.mount.set_silent(false);
    REQUIRE(rig.until([&] { return rig.driver->get_link_fault().empty(); }, 2s));
    REQUIRE(rig.mount.axis_running(2));
    CHECK(rig.driver->get_slewing());
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 10s));
    rig.driver->set_connected(false);
}

// #3921: both legs run on after two AbortSlews whose stops the board refused. The driver stops them itself, and Slewing
// says so until they rest. The goto took RA from the drive, so Tracking is off after it.
TEST_CASE("SkyWatcher state - a goto whose AbortSlew was refused twice is stopped by the driver (#3921)",
          "[skywatcher][async][abort][goto-safety]") {
    Rig rig;
    rig.start_tracking_goto();
    for (const int axis : {1, 2}) rig.mount.reject_instant_stop(axis, 3);  // each AbortSlew's and the body's
    for (int i = 0; i < 2; ++i) {
        CHECK(error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) != 0);
        rig.run_for(200ms);  // the cancelled body has ended
        REQUIRE(rig.mount.axis_in_goto(1));
        REQUIRE(rig.mount.axis_in_goto(2));
        CHECK_FALSE(rig.idle());
    }
    CHECK(rig.until([&] { return !rig.mount.axis_running(1) && !rig.mount.axis_running(2); }, 3s));
    CHECK(rig.until([&] { return rig.idle(); }, 3s));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// #3921: the first stop's completion body ends the jog. An AbortSlew that failed has not taken that over.
TEST_CASE("SkyWatcher state - a failed AbortSlew leaves the end of a stopped jog to its stop (#3921)",
          "[skywatcher][async][moveaxis]") {
    Rig rig;
    rig.driver->move_axis(1, 1.0);
    rig.mount.set_stop_ramp_ms(1000);
    rig.driver->move_axis(1, 0.0);
    rig.mount.reject_instant_stop(2, 1);
    CHECK(error_code_of([&] { rig.driver->abort_slew(); }) != 0);
    CHECK(rig.driver->get_slewing());
    CHECK(rig.until([&] { return !rig.mount.axis_running(2) && rig.idle(); }, 5s));
    rig.driver->set_connected(false);
}

// #3921: the limit guard cannot start, and the stop that follows is refused. The jog still has its own time limit.
TEST_CASE("SkyWatcher state - a jog with no limit guard whose stop is refused keeps its time limit (#3921)",
          "[skywatcher][async][moveaxis][limits][goto-safety]") {
    alpacacore::util::MotionLimits limits;
    limits.min_altitude_deg = 0.0;
    Rig rig(FakeMountProfile::wave_100i(), {}, limits);
    rig.driver->set_move_axis_time_limit(5s);
    sw::seams_for_testing(*rig.driver).limit_guard_spawn.set([&](const std::function<void()>&) -> std::thread {
        rig.mount.reject_ramped_stops(2, 1);
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK(error_code_of([&] { rig.driver->move_axis(1, 1.0); }) == AlpacaError::DriverException);
    REQUIRE(rig.mount.axis_running(2));
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 10s));
    rig.driver->set_connected(false);
}

// The end of an RA jog restores RA's drive. The DeclinationRate offset waits for the Dec jog still running.
TEST_CASE("SkyWatcher state - the end of an RA jog leaves a Dec jog alone with a DeclinationRate set (#3903)",
          "[skywatcher][async][moveaxis]") {
    Rig rig;
    rig.mount.jump_axis_degrees(2, 45.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->set_declination_rate(10.0); });
    rig.call([&] { rig.driver->move_axis(0, 1.0); });
    rig.call([&] { rig.driver->move_axis(1, 1.0); });
    const auto jog_period = rig.mount.step_period(2);
    rig.call([&] { rig.driver->move_axis(0, 0.0); });
    REQUIRE(rig.until([&] { return rig.ra_tracks() && rig.mount.step_period(1) != jog_period; }, 5s));
    rig.run_for(1s);
    CHECK(rig.mount.step_period(2) == jog_period);
    rig.call([&] { rig.driver->move_axis(1, 0.0); });
    // Slewing reads false once the jog has stopped. The offset starts again after that.
    CHECK(rig.until([&] { return rig.mount.axis_running(2) && rig.mount.step_period(2) != jog_period; }, 5s));
    CHECK(rig.idle());
    rig.driver->set_connected(false);
}

// RA stands still beside the Dec jog once the interrupted goto has landed it. A rate write starts it from rest.
TEST_CASE("SkyWatcher state - a rate write after an interrupted goto landed RA starts the drive (#3903)",
          "[skywatcher][async][moveaxis]") {
    Rig rig;
    rig.start_tracking_goto();
    rig.call([&] { rig.driver->move_axis(1, 0.1); });
    rig.call([&] { rig.driver->set_right_ascension_rate(0.5); });
    CHECK(rig.mount.axis_in_goto(1));  // stored: the goto still drives RA
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(1); }, 40s));
    rig.run_for(1s);
    const int modes = rig.mount.frames_seen('G');
    rig.call([&] { rig.driver->set_right_ascension_rate(-0.5); });
    CHECK(rig.ra_tracks());
    CHECK(rig.mount.frames_seen('G') > modes);  // RA was last in GOTO mode: a bare ":I" + ":J" would keep that
    rig.driver->set_connected(false);
}

TEST_CASE("SkyWatcher state - AtHome ends when tracking or a pulse moves the mount, and FindHome goes back (#3903)",
          "[skywatcher][async]") {
    Rig rig{FakeMountProfile::eqm35_pro()};
    rig.driver->find_home();
    REQUIRE(rig.until([&] { return rig.driver->get_at_home(); }));
    const int targets = rig.mount.frames_seen('S');
    SECTION("nothing moved: FindHome sends nothing") {
        rig.driver->find_home();
        CHECK(rig.driver->get_at_home());
        CHECK(rig.mount.frames_seen('S') == targets);
    }
    SECTION("tracking") {
        rig.call([&] { rig.driver->set_tracking(true); });
        CHECK_FALSE(rig.driver->get_at_home());
        rig.run_for(120s);  // half a degree
        REQUIRE(std::abs(rig.mount.physical_degrees(1)) > 0.4);
        rig.driver->find_home();
        REQUIRE(rig.until([&] { return rig.driver->get_at_home(); }));
        CHECK(std::abs(rig.mount.physical_degrees(1)) < 0.01);
        CHECK_FALSE(rig.driver->get_tracking());
    }
    SECTION("a Dec pulse") {
        rig.call([&] { rig.driver->set_tracking(true); });  // a pulse needs it (#3909)
        rig.driver->pulse_guide(0, 1000);
        REQUIRE(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }));
        CHECK_FALSE(rig.driver->get_at_home());
        rig.driver->find_home();
        REQUIRE(rig.until([&] { return rig.driver->get_at_home(); }));
        CHECK(rig.mount.frames_seen('S') > targets);
        CHECK(std::abs(rig.mount.physical_degrees(2)) < 0.0001);
    }
    SECTION("Park at home, Unpark, Tracking on") {
        rig.driver->park();
        REQUIRE(rig.until([&] { return rig.driver->get_at_park(); }));
        CHECK(rig.driver->get_at_home());
        rig.driver->unpark();
        CHECK(rig.driver->get_at_home());
        rig.call([&] { rig.driver->set_tracking(true); });
        CHECK_FALSE(rig.driver->get_at_home());
    }
    SECTION("the axes were moved behind the driver: AtHome alone does not end FindHome") {
        rig.mount.jump_axis_degrees(2, 5.0);
        rig.driver->find_home();
        CHECK(rig.driver->get_slewing());
        REQUIRE(rig.until([&] { return !rig.driver->get_slewing() && rig.driver->get_at_home(); }));
        CHECK(rig.mount.frames_seen('S') > targets);
    }
    rig.driver->set_connected(false);
}

// The route goes: every send fails, and the rebuild leaves no socket. The route comes back: the next stop is sent on a
// new socket, with no Connect in between. The socket() fails through the wrapper's seam: with RLIMIT_NOFILE at 0 UBSan
// cannot read a vtable and reports a false "invalid vptr" (#3625, #3996).
TEST_CASE("SkyWatcher state - AbortSlew reaches the mount after the network route was gone (#3903)",
          "[skywatcher][async][udp][abort][goto-safety]") {
    std::atomic<bool> route{true};
    auto send = [&](int fd, const char* data, std::size_t n) -> std::ptrdiff_t {
        if (!route.load()) {
            errno = ENETUNREACH;
            return -1;
        }
        return ::send(fd, data, n, MSG_NOSIGNAL);
    };
    std::atomic<int> refused_sockets{0};
    sw::SkyWatcherOsCalls os;
    os.socket = [&](int domain, int type, int protocol) {
        if (!route.load()) {
            refused_sockets.fetch_add(1);
            errno = EMFILE;
            return -1;
        }
        return ::socket(domain, type, protocol);
    };
    Rig rig{FakeMountProfile::wave_100i(),
            std::make_unique<sw::SkyWatcherProtocolWrapper>(sw::SkyWatcherProtocolWrapper::SerialRead{},
                                                            sw::SkyWatcherProtocolWrapper::SerialWrite{}, send, os)};
    sw::set_status_poll_paused_for_testing(*rig.driver, true);  // one exchange at a time, on this thread
    rig.mount.set_stop_ramp_ms(0);
    rig.driver->move_axis(1, 1.0);
    REQUIRE(rig.mount.axis_running(2));
    route = false;
    CHECK(error_code_of([&] { rig.driver->abort_slew(); }) == AlpacaError::DriverException);
    CHECK(refused_sockets.load() > 0);  // the rebuild ran and left no socket
    REQUIRE(rig.mount.axis_running(2));
    route = true;
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) == 0);
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.driver->get_connected());
    rig.driver->set_connected(false);
}

namespace {

// The local port of a socket: the rebuilt one may get the old descriptor number.
int local_port(int fd) {
    sockaddr_in addr{};
    socklen_t len = sizeof(addr);
    return ::getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &len) == 0 ? ntohs(addr.sin_port) : -1;
}

}  // namespace

// The interface got a new address while the link was dirty, so the resync probe is the first frame to meet the socket
// that no longer sends. Without the rebuild every attempt ends at its probe and the command never goes out.
TEST_CASE("SkyWatcher UDP - a resync probe on a stale socket rebuilds it (#3903)", "[skywatcher][async][udp]") {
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
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.udp_port = mount.port();
    info.response_timeout_ms = 100;
    REQUIRE(proto.connect(info));
    mount.set_silent(true);
    REQUIRE(error_code_of([&] { (void)proto.inquire_position(1); }) == AlpacaError::DriverException);
    mount.set_silent(false);
    mount.set_counts(1, 0x812345);
    const int probes = mount.frames_seen('e');
    stale_port = last_port;
    std::string message;
    CHECK(error_code_of([&] { CHECK(proto.inquire_position(1) == 0x812345); }, &message) == 0);
    CAPTURE(message);
    CHECK(last_port != stale_port);
    CHECK(mount.frames_seen('e') == probes + 1);  // the same attempt's probe, on the new socket
    proto.disconnect();
}

// #3371: the cases below make the driver take, on every run, a branch that two of its threads reached by chance.

// The pulse takes Dec while the end of the MoveAxis still waits for the axis to stop. That end leaves Dec to the pulse,
// and does not put the DeclinationRate offset back over it.
// Falsified by: skywatcher_telescope_driver.cpp move_axis() dropping "|| pulse_axis_active_[channel - 1]" from
// same_axis_owner (the end of the MoveAxis sends Dec another stop, to start the offset again).
TEST_CASE("SkyWatcher state - a Dec pulse during the stop of a Dec MoveAxis keeps the axis (#3371)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    Rig rig;
    rig.driver->set_declination_rate(10.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->move_axis(1, 1.0); });
    rig.run_for(500ms);
    rig.mount.hold_running(2, true);
    rig.call([&] { rig.driver->move_axis(1, 0.0); });
    auto pulse = async_on_clock(rig.clock, [&] { rig.driver->pulse_guide(0, 8000); });
    rig.run_for(300ms);
    const int stops = rig.mount.stop_count(2);
    rig.mount.hold_running(2, false);
    REQUIRE(rig.until([&] { return pulse.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK_NOTHROW(pulse.get());
    // The end of the MoveAxis may look at Dec only once the pulse drives it: it then waits out its 5 s for the stop.
    CHECK(rig.until([&] { return rig.idle(); }, 6s));
    rig.run_for(1s);
    CHECK(rig.driver->get_is_pulse_guiding());
    CHECK(rig.mount.axis_running(2));
    CHECK(rig.mount.stop_count(2) == stops);
    REQUIRE(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 15s));
    rig.run_for(2s);
    CHECK(rig.mount.axis_running(2));  // the end of the pulse puts the offset back
    CHECK(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// Both jogs were stopped, and RA is still slowing down when Dec has stopped. The end of the Dec jog leaves the tracking
// drive to the end of the RA jog.
// Falsified by: skywatcher_telescope_driver.cpp ra_drive_missing_locked() dropping "!axis_busy_locked(kAxisRa) &&" (the
// end of the Dec jog sends RA a second stop to start the drive).
TEST_CASE("SkyWatcher state - the end of a Dec jog leaves RA to the end of an RA jog that still stops (#3371)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    Rig rig;
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->move_axis(0, 1.0); });
    rig.call([&] { rig.driver->move_axis(1, 1.0); });
    rig.run_for(500ms);
    rig.mount.hold_running(1, true);
    rig.call([&] { rig.driver->move_axis(0, 0.0); });
    const int stops = rig.mount.stop_count(1);
    rig.call([&] { rig.driver->move_axis(1, 0.0); });
    rig.run_for(1s);
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.mount.stop_count(1) == stops);
    CHECK_FALSE(rig.idle());
    rig.mount.hold_running(1, false);
    REQUIRE(rig.until([&] { return rig.idle(); }, 5s));
    rig.run_for(1s);
    CHECK(rig.mount.stop_count(1) <= stops + 1);  // the restart of the drive
    CHECK(rig.ra_tracks());
    CHECK(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// A Tracking=false waits for Dec to stop, and a MoveAxis that finds Dec at rest starts before that wait looks again.
// Dec has stopped for the MoveAxis, so no stop is owed and the write reports success.
// Falsified by: skywatcher_telescope_driver.cpp stop_dec_offset_locked() throwing whenever it lost Dec.
TEST_CASE("SkyWatcher state - a Tracking=false whose Dec a MoveAxis took at rest reports success (#3371)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    Rig rig;
    rig.driver->set_declination_rate(10.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.mount.hold_running(2, true);
    const int stops = rig.mount.stop_count(2);
    auto off = async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->set_tracking(false); }); });
    REQUIRE(rig.until([&] { return rig.mount.stop_count(2) > stops; }, 3s));
    REQUIRE(rig.clock.wait_for_quiescent(5s));  // it sleeps between two looks
    rig.mount.hold_running(2, false);
    rig.driver->move_axis(1, 1.0);
    REQUIRE(rig.until([&] { return off.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK(off.get() == 0);
    CHECK(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.call([&] { rig.driver->move_axis(1, 0.0); });
    CHECK(rig.until([&] { return rig.idle(); }, 5s));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// The slew has the axes from its request on, also while its body has not run yet. The limit guard, which watches the
// tracking drive, stops nothing then: the slew takes the mount away from there.
// Falsified by: skywatcher_telescope_driver.cpp run_limit_guard() dropping "|| slewing_cached_" (the guard stops
// tracking).
TEST_CASE("SkyWatcher state - the limit guard leaves a mount to a slew whose body has not run yet (#3371)",
          "[skywatcher][async][limits][goto-safety]") {
    alpacacore::util::MotionLimits limits;
    limits.min_altitude_deg = 0.0;
    alpacacore::test::Latch body;  // before the driver, which joins the held body
    alpacacore::test::MotionWorker guard;
    Rig rig(FakeMountProfile::wave_100i(), {}, limits);
    const alpacacore::test::ReleaseLatchOnExit release{body};
    sw::seams_for_testing(*rig.driver).limit_guard_spawn.set(guard.spawn());
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.run_for(3s);  // the guard has its baseline
    REQUIRE(rig.driver->get_altitude() > 0.0);
    sw::seams_for_testing(*rig.driver).slew_spawn.set(alpacacore::test::spawn_held_by(body));
    rig.driver->slew_to_coordinates_async(rig.driver->get_right_ascension(), rig.driver->get_declination());
    REQUIRE(body.wait_entered());
    const int stops = rig.mount.stop_count(1);
    rig.mount.jump_axis_degrees(2, 170.0);
    const auto end = rig.clock.now() + 5s;  // two looks of the guard; the held body never waits on the clock
    REQUIRE(step_until(rig.clock, [&] { return rig.clock.now() >= end; },
                       {.step = 50ms, .limit = 6s, .on_thread = guard.state->id.load()}));
    CHECK(rig.mount.stop_count(1) == stops);
    CHECK(rig.ra_tracks());
    CHECK(rig.driver->get_tracking());
    rig.driver->abort_slew();
    body.release();
    // The mount was below the limit. Not read above: Altitude is the status poll's frame, and the steps above wait for
    // the guard only, so that poll may still be on the wire.
    CHECK(rig.until([&] { return rig.driver->get_altitude() < 0.0; }, 5s));
    rig.driver->set_connected(false);
}

namespace {

const auto no_thread = [](const std::function<void()>&) -> std::thread {
    throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
};

constexpr std::string_view kDecRanOn = "PulseGuide on axis 1 could not be stopped after 3 attempts";
constexpr std::string_view kRaRanOn = "PulseGuide on axis 0 could not be stopped after 3 attempts";

// Why IsPulseGuiding raises, or empty.
std::string pulse_error(const alpacacore::TelescopeDriver& driver) {
    std::string message;
    return error_code_of([&] { (void)driver.get_is_pulse_guiding(); }, &message) == 0 ? std::string{} : message;
}

// Takes the pulse hooks down when a case ends, also by a failed REQUIRE.
struct PulseHooksReset {
    ~PulseHooksReset() {
        sw::detail::set_pulse_restore_hook(nullptr);
        sw::detail::set_pulse_dispatch_failure_hook(nullptr);
        sw::detail::set_pulse_stop_hook(nullptr);
    }
};

// A mount that tracks, with a short MoveAxis time limit: a pulse that cannot be stopped gets that limit (#4328).
struct PulseRig : Rig {
    explicit PulseRig(const FakeMountProfile& profile = FakeMountProfile::wave_100i()) : Rig(profile) {
        driver->set_move_axis_time_limit(5s);
        mount.jump_axis_degrees(2, 20.0);
        call([&] { driver->set_tracking(true); });
    }
    // Starts a North pulse and returns once Dec turns: the start of the pulse sends a stop of its own.
    void start_dec_pulse() {
        driver->pulse_guide(0, 500);
        REQUIRE(until([&] { return mount.axis_running(2); }, 5s));
    }
    // The board refuses the three stops at the end of a North pulse. Returns with Dec still turning.
    void fail_dec_pulse() {
        start_dec_pulse();
        mount.reject_ramped_stops(2, 3);
        REQUIRE(until([&] { return driver->get_slewing(); }, 5s));
        REQUIRE(mount.axis_running(2));
    }
    // An East pulse at nearly the sidereal rate stops RA and starts it again at its end.
    void start_restarted_ra_pulse() {
        driver->set_guide_rate(
            {0.97 * FakeSkyWatcherMount::kSiderealDegPerSec, 0.5 * FakeSkyWatcherMount::kSiderealDegPerSec});
        const int starts = mount.start_count(1);
        driver->pulse_guide(2, 500);
        REQUIRE(until([&] { return mount.start_count(1) > starts; }, 5s));
    }
    // The same with that end refused, by a stop that is not taken or by a start: RA then turns on or stands still.
    void fail_restarted_ra_pulse(bool ra_turns) {
        start_restarted_ra_pulse();
        ra_turns ? mount.reject_ramped_stops(1, 3) : mount.reject_start_motion(1, 3);
        REQUIRE(until([&] { return driver->get_slewing(); }, 10s));
        REQUIRE(pulse_error(*driver).starts_with(kRaRanOn));
        REQUIRE(mount.axis_running(1) == ra_turns);
    }
    // An East pulse whose Tracking=false stops RA. The rate check of the pulse then starts RA again, and the board
    // refuses `stops` stops from there.
    void fail_ra_stop_after_tracking_off(int stops) {
        const int starts = mount.frames_seen('J');
        driver->pulse_guide(2, 2000);  // long enough for the rate check
        REQUIRE(until([&] { return mount.frames_seen('J') > starts; }, 5s));
        call([&] { driver->set_tracking(false); });
        mount.reject_ramped_stops(1, stops);
        REQUIRE(until([&] { return driver->get_slewing(); }, 1500ms));
        REQUIRE(pulse_error(*driver).starts_with("PulseGuide could not stop RA after Tracking=false"));
    }
    // RA turns forward at about the sidereal rate (0.00418 deg/s).
    bool ra_turns_at_the_drive_rate() {
        const double before = mount.physical_degrees(1);
        run_for(10s);
        return std::abs((mount.physical_degrees(1) - before) / 10.0 - FakeSkyWatcherMount::kSiderealDegPerSec) < 0.0004;
    }
};

}  // namespace

// The axis of a pulse that could not be stopped runs on, so it gets the time limit of a MoveAxis. IsPulseGuiding says
// why until the next pulse, also once the axis rests.
TEST_CASE("SkyWatcher state - a Dec pulse that cannot be stopped raises why and gets the MoveAxis time limit (#4328)",
          "[skywatcher][async][pulse][goto-safety]") {
    PulseRig rig;
    SECTION("the limit stops the axis") {
        rig.fail_dec_pulse();
        CHECK(pulse_error(*rig.driver).starts_with(kDecRanOn));
        CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 10s));
        CHECK(rig.until([&] { return rig.idle(); }, 5s));  // and no MoveAxis text: there was none
        CHECK(rig.ra_tracks());
    }
    SECTION("the stop of the limit is lost: Slewing raises") {
        rig.fail_dec_pulse();
        rig.mount.lose_frames("L");
        CHECK(rig.until([&] { return !rig.slewing_error().empty(); }, 60s));
        rig.mount.lose_frames("");
    }
    SECTION("the limit cannot start: the axis is stopped at once") {
        sw::seams_for_testing(*rig.driver).move_axis_cap_spawn.set(no_thread);
        rig.start_dec_pulse();
        rig.mount.reject_ramped_stops(2, 3);
        CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 3s));
        CHECK(rig.until([&] { return !pulse_error(*rig.driver).empty(); }, 1s));
        CHECK(rig.until([&] { return rig.idle(); }, 1s));
    }
    CHECK(pulse_error(*rig.driver).starts_with(kDecRanOn));
    rig.driver->set_connected(false);
}

// An RA pulse ends with the drive rate, not with a stop. The limit then stops RA, so Tracking must read false.
TEST_CASE("SkyWatcher state - an RA pulse whose drive restore is refused gets the MoveAxis time limit (#4328)",
          "[skywatcher][async][pulse][goto-safety]") {
    PulseRig rig;
    const int starts = rig.mount.frames_seen('J');
    rig.driver->pulse_guide(2, 500);  // East
    REQUIRE(rig.until([&] { return rig.mount.frames_seen('J') > starts; }, 5s));
    rig.mount.reject_start_motion(1, 3);
    REQUIRE(rig.until([&] { return rig.driver->get_slewing(); }, 5s));
    CHECK(pulse_error(*rig.driver).starts_with(kRaRanOn));
    CHECK(rig.driver->get_tracking());  // RA turns, at the drive rate or at the guide rate
    bool tracks = false;
    SECTION("the limit stops RA") {
        CHECK(rig.until([&] { return !rig.mount.axis_running(1); }, 10s));
        CHECK(rig.until([&] { return rig.idle(); }, 5s));
    }
    SECTION("Tracking=false stops RA first") {
        rig.call([&] { rig.driver->set_tracking(false); });
        CHECK(rig.idle());
        CHECK_FALSE(rig.mount.axis_running(1));
    }
    SECTION("MoveAxis(axis, 0) stops RA first and restores the drive") {
        rig.call([&] { rig.driver->move_axis(0, 0.0); });
        CHECK(rig.until([&] { return rig.idle(); }, 5s));
        rig.run_for(8s);
        tracks = true;
    }
    CHECK(rig.driver->get_tracking() == tracks);
    CHECK(rig.ra_tracks() == tracks);
    CHECK_FALSE(pulse_error(*rig.driver).empty());
    rig.driver->set_connected(false);
}

// A Tracking=false lands while the pulse checks its rate, and the three stops after it are refused. RA runs on and has
// the error and the time limit. The end of the pulse stops RA again: answered, nothing is left of either.
TEST_CASE("SkyWatcher state - the end of a pulse makes good the RA stop that failed after Tracking=false (#4328)",
          "[skywatcher][async][pulse][goto-safety]") {
    const bool end_lands = GENERATE(true, false);
    CAPTURE(end_lands);
    PulseRig rig;
    rig.fail_ra_stop_after_tracking_off(end_lands ? 3 : 6);
    if (end_lands) {
        CHECK(rig.until([&] { return pulse_error(*rig.driver).empty(); }, 5s));
        CHECK(rig.idle());
        CHECK(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 2s));
    } else {
        CHECK(rig.until([&] { return pulse_error(*rig.driver).starts_with(kRaRanOn); }, 5s));
        CHECK(rig.until([&] { return rig.idle(); }, 15s));
    }
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// Tracking=true gives RA a rate of its own, so the time limit of the failed pulse must not stop it.
TEST_CASE("SkyWatcher state - Tracking=true takes RA from a pulse that could not be stopped (#4328)",
          "[skywatcher][async][pulse][goto-safety]") {
    PulseRig rig;
    rig.fail_ra_stop_after_tracking_off(6);
    REQUIRE(rig.until([&] { return pulse_error(*rig.driver).starts_with(kRaRanOn); }, 5s));
    rig.call([&] { rig.driver->set_tracking(true); });
    CHECK(rig.idle());
    rig.run_for(8s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK_FALSE(pulse_error(*rig.driver).empty());
    rig.driver->set_connected(false);
}

// Tracking=false lands inside the drive restore at the end of the pulse, whose start then turns RA again. The first
// three stops are refused, and the release of the pulse stops RA.
TEST_CASE("SkyWatcher state - the release of a pulse makes good the RA stop that failed in its restore (#4328)",
          "[skywatcher][async][pulse][goto-safety]") {
    alpacacore::test::Latch restore;  // before the driver, which joins the held body
    const PulseHooksReset reset;
    PulseRig rig;
    const alpacacore::test::ReleaseLatchOnExit release{restore};
    sw::detail::set_pulse_restore_hook([&restore] { restore.block(); });
    rig.driver->pulse_guide(2, 500);  // East
    REQUIRE(rig.until([&] { return restore.wait_entered(0ms); }, 5s));
    rig.mount.set_stop_ramp_ms(0);  // the held body is off the clock, so the write must not wait on it
    rig.driver->set_tracking(false);
    rig.mount.reject_ramped_stops(1, 3);
    const int stops = rig.mount.frames_seen('K');
    restore.release();
    REQUIRE(rig.until([&] { return rig.mount.frames_seen('K') >= stops + 4; }, 5s));
    CHECK(rig.until([&] { return pulse_error(*rig.driver).empty(); }, 1s));
    CHECK(rig.idle());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 2s));
    rig.driver->set_connected(false);
}

// The board refused the pulse, and then the three restores of the drive rate. The release tries the drive once more
// when a new rate waits for it. That try landed, so IsPulseGuiding raises only why the pulse did not start (#3907).
TEST_CASE("SkyWatcher state - a pulse release that restores the RA drive reports the refused start alone (#4328)",
          "[skywatcher][async][pulse]") {
    alpacacore::test::Latch failed;  // before the driver, which joins the held body
    const PulseHooksReset reset;
    PulseRig rig;
    const alpacacore::test::ReleaseLatchOnExit release{failed};
    sw::detail::set_pulse_dispatch_failure_hook([&failed] { failed.block(); });
    const bool rate_waits = GENERATE(true, false);
    CAPTURE(rate_waits);
    rig.mount.reject_start_motion(1, 4);  // the start of the pulse and the three restores
    rig.driver->pulse_guide(2, 500);
    REQUIRE(failed.wait_entered());
    if (rate_waits) rig.driver->set_right_ascension_rate(0.3);  // stored: the pulse has RA
    failed.release();
    REQUIRE(rig.until([&] { return !pulse_error(*rig.driver).empty(); }, 5s));
    rig.run_for(1s);
    const std::string error = pulse_error(*rig.driver);
    INFO(error);
    CHECK((error.find("could not restore the RA drive rate") != std::string::npos) != rate_waits);
    CHECK_FALSE(error.starts_with("; "));  // only what an earlier step kept is joined with the next one
    CHECK_FALSE(error.ends_with("; "));
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

TEST_CASE("SkyWatcher state - what ends the error of a pulse that could not be stopped (#4328)",
          "[skywatcher][async][pulse][abort]") {
    PulseRig rig;
    rig.fail_dec_pulse();
    REQUIRE(pulse_error(*rig.driver).starts_with(kDecRanOn));
    SECTION("the next PulseGuide on the axis, once it is accepted") {
        // Refused while the axis may still move, which leaves the error.
        CHECK(error_code_of([&] { rig.driver->pulse_guide(0, 100); }) == AlpacaError::InvalidOperation);
        CHECK(pulse_error(*rig.driver).starts_with(kDecRanOn));
        // Not a pulse command, so the error stays for the client that polls after it.
        rig.call([&] { rig.driver->move_axis(1, 0.0); });
        REQUIRE(rig.until([&] { return rig.idle(); }, 5s));
        CHECK(pulse_error(*rig.driver).starts_with(kDecRanOn));
        rig.driver->pulse_guide(0, 500);
        CHECK(pulse_error(*rig.driver).empty());
        CHECK(rig.driver->get_is_pulse_guiding());
        CHECK(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 5s));
        CHECK_FALSE(rig.mount.axis_running(2));
    }
    SECTION("not a pulse on the other axis") {
        const int starts = rig.mount.frames_seen('J');
        rig.driver->pulse_guide(2, 500);  // East: RA
        CHECK(pulse_error(*rig.driver).starts_with(kDecRanOn));
        CHECK(rig.until([&] { return rig.mount.frames_seen('J') == starts + 2; }, 5s));  // its start and its restore
        rig.run_for(1s);
        CHECK(pulse_error(*rig.driver).starts_with(kDecRanOn));
        CHECK(rig.ra_tracks());
    }
    SECTION("an AbortSlew once both stops are answered") {
        rig.mount.reject_instant_stop(2, 1);
        CHECK(error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) != 0);
        CHECK(pulse_error(*rig.driver).starts_with(kDecRanOn));
        rig.call([&] { rig.driver->abort_slew(); });
        CHECK(pulse_error(*rig.driver).empty());
        CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    }
    SECTION("a reconnect") {
        rig.call([&] { rig.driver->set_connected(false); });
        rig.call([&] { rig.driver->set_connected(true); });
        CHECK(pulse_error(*rig.driver).empty());
        CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    }
    rig.driver->set_connected(false);
}

// The board takes the last stop of the pulse, and a Tracking=false takes RA while RA brakes. The pulse has nothing left
// to report.
TEST_CASE("SkyWatcher state - a Tracking=false during the last stop of a pulse leaves no error (#4328)",
          "[skywatcher][async][pulse]") {
    PulseRig rig;
    rig.start_restarted_ra_pulse();
    rig.mount.set_stop_ramp_ms(1000);
    rig.mount.reject_ramped_stops(1, 2);
    const int stops = rig.mount.frames_seen('K');
    REQUIRE(rig.until([&] { return rig.mount.frames_seen('K') >= stops + 3; }, 5s));
    rig.call([&] { rig.driver->set_tracking(false); });
    rig.run_for(500ms);
    CHECK(pulse_error(*rig.driver).empty());
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    CHECK(rig.idle());
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    rig.driver->set_connected(false);
}

// The pulse turned RA against the drive, so its end stops RA and starts it again. The stop landed and the starts were
// refused: RA stands still. The next pulse starts RA, also on a board that gets no ":J" for a rate change (EQ-AL55i),
// and the time limit of the failed one does not stop it.
TEST_CASE("SkyWatcher state - a new pulse takes an RA that the failed one left at rest (#4328)",
          "[skywatcher][async][pulse][goto-safety]") {
    const bool al55i = GENERATE(false, true);
    CAPTURE(al55i);
    PulseRig rig(al55i ? FakeMountProfile::eq_al55i() : FakeMountProfile::wave_100i());
    rig.fail_restarted_ra_pulse(/*ra_turns=*/false);
    rig.driver->pulse_guide(3, 8000);  // West
    CHECK(rig.idle());
    CHECK(pulse_error(*rig.driver).empty());
    REQUIRE(rig.until([&] { return rig.mount.axis_running(1); }, 2s));
    rig.run_for(6500ms);
    CHECK(rig.mount.axis_running(1));
    CHECK(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 5s));
    CHECK(rig.ra_tracks());
    CHECK(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// The next pulse on RA is accepted, takes RA from the time limit of the failed one, and then does not start.
TEST_CASE("SkyWatcher state - a new pulse that does not start leaves RA an error, and its limit if it runs (#4328)",
          "[skywatcher][async][pulse][goto-safety]") {
    alpacacore::test::Latch bodies;  // before the driver, which joins the held bodies
    PulseRig rig;
    const alpacacore::test::ReleaseLatchOnExit release{bodies};
    auto& pulse_spawn = sw::seams_for_testing(*rig.driver).pulse_ra_spawn;
    bool ra_turns = true;
    SECTION("RA still turns and refuses every stop") {
        rig.fail_restarted_ra_pulse(ra_turns);
        rig.mount.reject_ramped_stops(1, 2);  // of the start, and of the drive restore after it
        rig.driver->pulse_guide(3, 500);
    }
    SECTION("the same with two pulses, the first one replaced before it sent anything") {
        rig.fail_restarted_ra_pulse(ra_turns);
        rig.mount.reject_ramped_stops(1, 2);
        pulse_spawn.set(alpacacore::test::spawn_held_by(bodies));
        rig.driver->pulse_guide(3, 500);
        rig.driver->pulse_guide(3, 500);
        bodies.release();
    }
    SECTION("RA still turns and the pulse gets no thread") {
        rig.fail_restarted_ra_pulse(ra_turns);
        pulse_spawn.set(no_thread);
        CHECK(error_code_of([&] { rig.driver->pulse_guide(3, 500); }) != 0);
    }
    SECTION("RA stands still and refuses every start") {
        ra_turns = false;
        rig.fail_restarted_ra_pulse(ra_turns);
        rig.mount.reject_start_motion(1, 2);
        rig.driver->pulse_guide(3, 500);
    }
    // The error that stays: the pulse raises why it did not start first, while it still gives RA back.
    const bool told = rig.until(
        [&] {
            const std::string error = pulse_error(*rig.driver);
            return ra_turns ? error.starts_with("PulseGuide on axis 0 did not start and its axis took no stop")
                            : error.find("; PulseGuide could not restore the RA drive rate") != std::string::npos;
        },
        5s);
    INFO(pulse_error(*rig.driver));
    REQUIRE(told);
    CHECK(rig.driver->get_slewing() == ra_turns);
    CHECK(rig.mount.axis_running(1) == ra_turns);
    if (ra_turns) {
        CHECK(rig.until([&] { return !rig.mount.axis_running(1); }, 10s));
        CHECK(rig.until([&] { return rig.idle(); }, 5s));
        CHECK_FALSE(rig.driver->get_tracking());
    }
    rig.driver->set_connected(false);
}

// The board answers the start of the pulse with an error and turns the axis all the same (#4009), and refuses the stop
// after it. The pulse is over, so the axis needs the error and the time limit here too.
TEST_CASE("SkyWatcher state - a pulse that starts its axis and cannot stop it gets the MoveAxis time limit (#4328)",
          "[skywatcher][async][pulse][goto-safety]") {
    PulseRig rig;
    rig.mount.reject_but_start(2, 1);
    // The pulse stops Dec before it starts it, so the refusal is armed after that first stop.
    const int stops = rig.mount.frames_seen('K');
    std::atomic<bool> armed{false};
    rig.mount.set_reply_hook([&] {
        if (rig.mount.frames_seen('K') > stops && !armed.exchange(true)) rig.mount.reject_ramped_stops(2, 1);
    });
    rig.driver->pulse_guide(0, 500);  // North
    REQUIRE(rig.until([&] { return !pulse_error(*rig.driver).empty(); }, 5s));
    CHECK(rig.until([&] { return rig.driver->get_slewing(); }, 1s));
    rig.mount.set_reply_hook({});
    CHECK(pulse_error(*rig.driver).starts_with("PulseGuide on axis 1 did not start and its axis took no stop"));
    CHECK(rig.mount.axis_running(2));
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 10s));
    CHECK(rig.until([&] { return rig.idle(); }, 5s));
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

// A pulse body that a disconnect joins can still start the time limit. The disconnect ends that body too.
TEST_CASE("SkyWatcher state - a disconnect ends the time limit that a failed pulse starts meanwhile (#4328)",
          "[skywatcher][async][pulse]") {
    alpacacore::test::Latch stop;  // before the driver, which joins the held body
    const PulseHooksReset reset;
    const alpacacore::test::MotionWorker limit;
    PulseRig rig;
    const alpacacore::test::ReleaseLatchOnExit release{stop};
    sw::seams_for_testing(*rig.driver).move_axis_cap_spawn.set(limit.spawn());
    rig.start_dec_pulse();
    sw::detail::set_pulse_stop_hook([&stop] { stop.block(); });  // before the first stop of the pulse
    REQUIRE(rig.until([&] { return stop.wait_entered(0ms); }, 5s));
    rig.mount.reject_ramped_stops(2, 1);
    sw::seams_for_testing(*rig.driver).slots_cancelled.set([&stop] { stop.release(); });
    rig.call([&] { rig.driver->set_connected(false); });
    REQUIRE(limit.state->id.load() != std::thread::id{});
    CHECK(limit.state->exited.load());
    sw::seams_for_testing(*rig.driver).slots_cancelled.set({});
}

// Under a Dec jog that ended a goto, and in the stop after it, RA has no drive that a guide pulse can change in place.
// The ":J" of the pulse drove RA on to the target of the goto that the client had stopped.
TEST_CASE("SkyWatcher state - a guide pulse after a jog ended a goto does not drive RA to the old target (#3903)",
          "[skywatcher][async][moveaxis][pulse][goto-safety]") {
    const std::string mount = GENERATE("Wave 100i", "EQM-35 Pro", "EQ-AL55i");
    const int direction = GENERATE(2, 3);
    CAPTURE(mount, direction);
    PulseRig rig(mount == "Wave 100i"    ? FakeMountProfile::wave_100i()
                 : mount == "EQM-35 Pro" ? FakeMountProfile::eqm35_pro()
                                         : FakeMountProfile::eq_al55i());
    rig.start_goto();
    const int targets = rig.mount.frames_seen('S');
    rig.call([&] { rig.driver->move_axis(1, 0.5); });
    rig.run_for(1s);
    rig.mount.set_stop_ramp_ms(1000);
    rig.call([&] { rig.driver->move_axis(1, 0.0); });
    REQUIRE(rig.mount.axis_in_goto(1));  // still ramps down
    rig.call([&] { rig.driver->pulse_guide(direction, 300); });
    REQUIRE(rig.until([&] { return !rig.mount.axis_in_goto(1); }, 2s));
    const double stopped_at = rig.mount.physical_degrees(1);
    REQUIRE(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 5s));
    rig.run_for(20s);
    CHECK(std::abs(rig.mount.physical_degrees(1) - stopped_at) < 0.5);
    CHECK(rig.mount.frames_seen('S') == targets);
    CHECK(rig.idle());
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_turns_at_the_drive_rate());
    rig.driver->set_connected(false);
}

// The same pulse once the RA leg has landed under the Dec jog. RA turned the way of the last goto leg, or not at all.
TEST_CASE("SkyWatcher state - a guide pulse under a jog that ended a goto leaves RA tracking (#3903)",
          "[skywatcher][async][moveaxis][pulse][goto-safety]") {
    const bool al55i = GENERATE(false, true);
    const int direction = GENERATE(2, 3);
    CAPTURE(al55i, direction);
    PulseRig rig(al55i ? FakeMountProfile::eq_al55i() : FakeMountProfile::wave_100i());
    rig.driver->set_move_axis_time_limit(60s);
    rig.start_goto();
    rig.call([&] { rig.driver->move_axis(1, 0.1); });
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(1); }));
    rig.run_for(1s);  // a poll sampled after the landing
    REQUIRE(rig.mount.axis_running(2));
    rig.call([&] { rig.driver->pulse_guide(direction, 300); });
    REQUIRE(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 5s));
    rig.call([&] { rig.driver->move_axis(1, 0.0); });
    REQUIRE(rig.until([&] { return rig.idle(); }, 5s));
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_turns_at_the_drive_rate());
    rig.driver->set_connected(false);
}

// Tracking=false takes RA from the ended goto and waits for it to stop. A guide pulse in that wait sent the ":J" that
// drives RA on to the target of that goto.
TEST_CASE("SkyWatcher state - a guide pulse sends RA nothing while Tracking=false stops it (#3903)",
          "[skywatcher][async][moveaxis][pulse][goto-safety]") {
    PulseRig rig;
    rig.driver->set_move_axis_time_limit(60s);
    rig.start_goto();
    rig.call([&] { rig.driver->move_axis(1, 0.5); });
    rig.run_for(1s);
    REQUIRE(rig.mount.axis_in_goto(1));
    rig.mount.set_stop_ramp_ms(1500);
    auto off = async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->set_tracking(false); }); });
    rig.run_for(200ms);
    REQUIRE(off.wait_for(0s) != std::future_status::ready);
    const int starts = rig.mount.start_count(1);
    rig.driver->pulse_guide(2, 3000);
    CHECK(rig.until([&] { return !rig.mount.axis_running(1); }, 2s));
    REQUIRE(rig.until([&] { return off.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK(off.get() == 0);
    REQUIRE(rig.until([&] { return !rig.driver->get_is_pulse_guiding(); }, 10s));
    rig.run_for(1s);
    CHECK(rig.mount.start_count(1) == starts);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    rig.call([&] { rig.driver->move_axis(1, 0.0); });
    rig.driver->set_connected(false);
}

// The jog came before the goto's body, so the goto had not stopped the drive yet. The end of a Dec jog stops RA as the
// other axis of that goto, and has to start the drive again.
TEST_CASE("SkyWatcher state - the end of a Dec jog restores the drive of a goto that never ran (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    alpacacore::test::Latch body;  // before the driver, which joins the held body
    Rig rig;
    const alpacacore::test::ReleaseLatchOnExit release{body};
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    sw::seams_for_testing(*rig.driver).slew_spawn.set(alpacacore::test::spawn_held_by(body));
    rig.driver->slew_to_coordinates_async(std::fmod(rig.driver->get_sidereal_time() - 2.0 + 24.0, 24.0), 40.0);
    rig.driver->move_axis(1, 1.0);
    body.release();
    rig.run_for(3s);
    REQUIRE(rig.mount.axis_running(2));
    rig.call([&] { rig.driver->move_axis(1, 0.0); });
    REQUIRE(rig.until([&] { return rig.idle(); }, 5s));
    CHECK(rig.until([&] { return rig.ra_tracks(); }, 5s));
    CHECK(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// The new goto ended the jog and its time limit when its body could not start, and no body was there to stop the axis:
// it ran on, with Slewing false.
TEST_CASE("SkyWatcher state - a goto that cannot start stops the jog it replaced (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    Rig rig;
    rig.start_tracking_goto();
    rig.call([&] { rig.driver->move_axis(axis, 1.0); });
    rig.run_for(1s);
    sw::seams_for_testing(*rig.driver).slew_spawn.set(no_thread);
    CHECK(error_code_of([&] { rig.driver->slew_to_coordinates_async(rig.target_ra, Rig::kTargetDec); }) != 0);
    rig.run_for(3s);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.idle());
    CHECK_FALSE(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// A slew, Park or FindHome takes the axis of a jog and ends its time limit. When the board refuses the stop, and the
// one after the failure too, the jog drove on with no limit. The driver now stops it.
TEST_CASE("SkyWatcher state - a slew that fails over a jog it could not stop stops it later (#3921)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const std::string command = GENERATE("goto", "Park", "FindHome", "refused goto");
    CAPTURE(command);
    Rig rig(FakeMountProfile::eqm35_pro());
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->move_axis(1, 1.0); });
    rig.mount.reject_ramped_stops(2, 1);
    rig.mount.reject_instant_stop(2, 1);
    const auto start_goto = [&] {
        rig.driver->slew_to_coordinates_async(std::fmod(rig.driver->get_sidereal_time() - 2.0 + 24.0, 24.0), 40.0);
    };
    if (command == "refused goto") {
        sw::seams_for_testing(*rig.driver).slew_spawn.set(no_thread);
        CHECK(error_code_of(start_goto) != 0);
    } else if (command == "goto") {
        start_goto();
    } else {
        command == "Park" ? rig.driver->park() : rig.driver->find_home();
    }
    rig.run_for(500ms);
    REQUIRE(rig.mount.axis_running(2));
    if (command == "refused goto") {
        CHECK(rig.driver->get_slewing());  // the call itself reported the failure
    } else {
        CHECK_FALSE(rig.slewing_error().empty());
    }
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 3s));  // the time limit was 60 s
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.driver->get_tracking());
    if (command == "refused goto") {
        CHECK(rig.until([&] { return rig.idle(); }, 3s));
    }
    rig.driver->set_connected(false);
}

// Neither the time limit nor its stop is answered, so the axis may run on: the motion limits watch it, also when
// nothing moved before.
TEST_CASE("SkyWatcher state - a jog that the driver could not stop is watched by the motion limits (#3921)",
          "[skywatcher][async][moveaxis][limits][goto-safety]") {
    alpacacore::util::MotionLimits limits;
    limits.min_altitude_deg = 45.0;
    Rig rig(FakeMountProfile::wave_100i(), {}, limits);
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.run_for(1s);
    REQUIRE(rig.driver->get_altitude() > 45.0);
    sw::seams_for_testing(*rig.driver).move_axis_cap_spawn.set([&](const std::function<void()>& body) -> std::thread {
        rig.mount.reject_instant_stop(2, 1);
        return no_thread(body);
    });
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->move_axis(1, -1.0); }); }) != 0);
    REQUIRE(rig.mount.axis_running(2));
    CHECK(rig.until([&] { return !rig.mount.axis_running(2); }, 20s));  // the time limit is 60 s
    CHECK(rig.until([&] { return rig.idle(); }, 5s));
    rig.driver->set_connected(false);
}

// The stop went out and the driver ended the jog, but the call throws, so no route notes it in the lease book: a time
// limit that cannot start, a check of the stop that cannot start, and a renewal that a Tracking=false overtook.
TEST_CASE("SkyWatcher state - a jog that the driver ends as the call throws leaves the lease book (#3921)",
          "[skywatcher][async][moveaxis][move-axis-lease]") {
    const std::string cause = GENERATE("limit", "stop check", "Tracking write");
    CAPTURE(cause);
    const int axis = cause == "Tracking write" ? 0 : 1;
    Rig rig;
    rig.call([&] { rig.driver->set_tracking(true); });
    auto& book = rig.driver->move_axis_leases();
    rig.call([&] { rig.driver->move_axis(axis, 1.0); });
    book.note_move_axis("client-1", axis, 1.0, std::chrono::steady_clock::now(), book.generation());
    if (cause == "limit") {
        sw::seams_for_testing(*rig.driver).move_axis_cap_spawn.set(no_thread);
        CHECK(error_code_of([&] { rig.call([&] { rig.driver->move_axis(axis, 2.0); }); }) != 0);
    } else if (cause == "stop check") {
        sw::seams_for_testing(*rig.driver).move_axis_stop_spawn.set(no_thread);
        CHECK(error_code_of([&] { rig.call([&] { rig.driver->move_axis(axis, 0.0); }); }) != 0);
    } else {
        rig.mount.set_stop_ramp_ms(1000);
        auto renewal =
            async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->move_axis(axis, 2.0); }); });
        rig.call([&] { rig.driver->set_tracking(false); });
        REQUIRE(rig.until([&] { return renewal.wait_for(0s) == std::future_status::ready; }, 2s));
        CHECK(renewal.get() != 0);
    }
    CHECK_FALSE(book.move_axis_running());
    rig.run_for(1s);
    CHECK_FALSE(rig.mount.axis_running(axis + 1));
    CHECK(rig.idle());
    CHECK(rig.driver->get_tracking() == (cause != "Tracking write"));
    rig.driver->set_connected(false);
}

// A rate write that reverses RA waits for RA to stop, with the commanded rate at zero. The time limit of a Dec jog in
// that wait read RA as the lost drive of an earlier goto: Tracking read false, and the write then started RA.
TEST_CASE("SkyWatcher state - the time limit of a Dec jog leaves Tracking on under a rate write (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    PulseRig rig;
    rig.call([&] { rig.driver->move_axis(1, 0.1); });
    rig.run_for(4500ms);  // the limit is 5 s
    rig.mount.set_stop_ramp_ms(2500);
    auto write =
        async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->set_right_ascension_rate(2.0); }); });
    REQUIRE(write.wait_for(0s) != std::future_status::ready);
    rig.mount.set_stop_ramp_ms(0);
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(2); }, 1s));
    REQUIRE(write.wait_for(0s) != std::future_status::ready);  // the limit ended Dec inside the wait for RA
    REQUIRE(rig.until([&] { return write.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK(write.get() == 0);
    rig.run_for(1s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.mount.axis_running(1));
    rig.driver->set_connected(false);
}

// The stop of the Dec jog went out, but nothing can wait for its end and start the RA drive of the interrupted goto.
TEST_CASE("SkyWatcher state - Tracking reads false when the stop of a Dec jog cannot restore RA (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    Rig rig;
    rig.start_tracking_goto();
    rig.call([&] { rig.driver->move_axis(1, 0.5); });
    rig.run_for(1s);
    sw::seams_for_testing(*rig.driver).move_axis_stop_spawn.set(no_thread);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->move_axis(1, 0.0); }); }) != 0);
    sw::seams_for_testing(*rig.driver).move_axis_stop_spawn.set({});
    REQUIRE(rig.until([&] { return rig.idle(); }, 5s));
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.call([&] { rig.driver->set_tracking(true); });
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

namespace {

// A FindHome in its search for the home sensors: both axes turn at the search speed, with no target of their own.
struct SearchRig : Rig {
    SearchRig() {
        mount.set_home_index_degrees(1, 8.0);
        mount.set_home_index_degrees(2, 8.0);
        call([&] { driver->set_tracking(true); });
        driver->find_home();
        REQUIRE(until([&] { return ra_tracks() && mount.axis_running(2) && !mount.axis_in_goto(2); }));
        run_for(300ms);
    }
    bool at_rest() { return !mount.axis_running(1) && !mount.axis_running(2); }
    // A MoveAxis whose start and stop no answer reaches.
    void fail_jog(int axis) {
        mount.set_silent(true);
        CHECK(error_code_of([&] { driver->move_axis(axis, 0.5); }) != 0);
        REQUIRE_FALSE(at_rest());
    }
};

// The number of steps on which Slewing reads false before `done` holds.
int steps_not_slewing(Rig& rig, const std::function<bool()>& done, std::chrono::nanoseconds limit = 10s) {
    int unseen = 0;
    CHECK(rig.until(
        [&] {
            if (done()) return true;
            bool slewing = true;  // a Slewing that raises says that the mount may move
            static_cast<void>(error_code_of([&] { slewing = rig.driver->get_slewing(); }));
            if (!slewing) ++unseen;
            return false;
        },
        limit));
    return unseen;
}

// A tracking mount whose DeclinationRate offset runs.
struct OffsetRig : Rig {
    OffsetRig() {
        mount.jump_axis_degrees(2, 20.0);
        call([&] { driver->set_tracking(true); });
        call([&] { driver->set_declination_rate(10.0); });
        REQUIRE(offset_runs());
    }
    bool offset_runs() { return mount.axis_running(2) && !mount.axis_in_goto(2); }
};

}  // namespace

// The link is silent while a MoveAxis takes an axis from the search, so no stop reaches the board, and the other axis
// has no target that ends it. The driver sends the stop to both axes again. When the board does not act on those
// either, the time limit of the MoveAxis stops them.
TEST_CASE(
    "SkyWatcher state - a MoveAxis that fails on a silent link in a FindHome search leaves no axis running "
    "(#3903)",
    "[skywatcher][async][moveaxis][homefailure][goto-safety]") {
    const int axis = GENERATE(0, 1);
    const bool stops_ignored = GENERATE(false, true);
    CAPTURE(axis, stops_ignored);
    SearchRig rig;
    if (stops_ignored) {
        rig.driver->set_move_axis_time_limit(10s);
        rig.mount.ignore_instant_stops(1, 2);
        rig.mount.ignore_instant_stops(2, 2);
    }
    rig.fail_jog(axis);
    rig.mount.set_silent(false);
    CHECK(steps_not_slewing(rig, [&] { return rig.at_rest(); }, 12s) == 0);
    CHECK(rig.until([&] { return rig.slewing_error().find("FindHome failed") != std::string::npos; }, 5s));
    rig.run_for(15s);
    CHECK(rig.at_rest());
    CHECK_FALSE(rig.driver->get_tracking());
    // No MoveAxis is left on the axis: a pulse is not refused for one.
    rig.call([&] { rig.driver->set_tracking(true); });
    CHECK(rig.until([&] { return error_code_of([&] { rig.driver->pulse_guide(axis == 0 ? 2 : 0, 100); }) == 0; }, 5s));
    rig.run_for(2s);
    rig.driver->set_connected(false);
}

// The same over a goto of a tracking mount: RA is one of the axes that the driver stops, so Tracking goes off at once.
TEST_CASE("SkyWatcher state - a MoveAxis that fails on a silent link over a goto turns Tracking off (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    Rig rig;
    rig.start_tracking_goto();
    rig.run_for(300ms);
    REQUIRE(rig.driver->get_tracking());
    rig.mount.set_silent(true);
    CHECK(error_code_of([&] { rig.driver->move_axis(axis, 0.5); }) != 0);
    rig.mount.set_silent(false);
    const auto at_rest = [&] { return !rig.mount.axis_running(1) && !rig.mount.axis_running(2); };
    REQUIRE_FALSE(at_rest());
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK(rig.until(at_rest, 12s));
    rig.run_for(2s);
    CHECK(at_rest());
    CHECK_FALSE(rig.driver->get_tracking());
    // No MoveAxis is left on the axis: RA starts again, and a pulse is not refused.
    rig.call([&] { rig.driver->set_tracking(true); });
    CHECK(rig.ra_tracks());
    CHECK_NOTHROW(rig.driver->pulse_guide(axis == 0 ? 2 : 0, 100));
    rig.run_for(2s);
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    rig.driver->set_connected(false);
}

// The MoveAxis that the client renews over a FindHome is in the lease book. The renewal fails, and the check of its
// stop ends the jog, so the lease must not stop a later motion.
TEST_CASE("SkyWatcher state - a jog that the stop check ends leaves the lease book (#3903)",
          "[skywatcher][async][moveaxis][move-axis-lease]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    SearchRig rig;
    auto& book = rig.driver->move_axis_leases();
    rig.call([&] { rig.driver->move_axis(axis, 0.5); });
    book.note_move_axis("client-1", axis, 0.5, std::chrono::steady_clock::now(), book.generation());
    rig.fail_jog(axis);
    rig.mount.set_silent(false);
    REQUIRE(book.move_axis_running());
    CHECK(rig.until([&] { return rig.at_rest(); }, 12s));
    CHECK(rig.until([&] { return rig.slewing_error().find("FindHome failed") != std::string::npos; }, 5s));
    CHECK_FALSE(book.move_axis_running());
    rig.driver->set_connected(false);
}

// The board refuses the start of the MoveAxis and every stop after it, those of the client's AbortSlew and of the body
// that it cancels too. The AbortSlew takes both axes from the check of the stop, so it starts one of its own.
TEST_CASE("SkyWatcher state - an AbortSlew that fails after a failed MoveAxis in a FindHome still stops it (#3903)",
          "[skywatcher][async][abort][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    SearchRig rig;
    rig.mount.reject_start_motion(axis + 1, 1);
    rig.mount.reject_instant_stop(1, 3);
    rig.mount.reject_instant_stop(2, 3);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->move_axis(axis, 0.5); }); }) != 0);
    REQUIRE_FALSE(rig.at_rest());
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) != 0);
    REQUIRE_FALSE(rig.at_rest());
    CHECK(steps_not_slewing(rig, [&] { return rig.at_rest(); }, 5s) == 0);
    CHECK(rig.until([&] { return rig.idle(); }, 5s));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// Two jogs take one axis each from a FindHome. Each is the client's to end: the end of one leaves the other alone.
TEST_CASE("SkyWatcher state - the end of a jog in a FindHome leaves the jog on the other axis alone (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const int second = GENERATE(0, 1);
    CAPTURE(second);
    SearchRig rig;
    rig.call([&] { rig.driver->move_axis(1 - second, 0.5); });
    rig.call([&] { rig.driver->move_axis(second, 0.5); });
    rig.run_for(1s);
    rig.call([&] { rig.driver->move_axis(second, 0.0); });
    rig.run_for(2s);
    CHECK_FALSE(rig.mount.axis_running(second + 1));
    CHECK(rig.mount.axis_running(2 - second));
    CHECK_FALSE(rig.idle());
    rig.call([&] { rig.driver->move_axis(1 - second, 0.0); });
    CHECK(rig.until([&] { return rig.slewing_error().find("FindHome failed") != std::string::npos; }, 5s));
    CHECK(rig.at_rest());
    rig.driver->set_connected(false);
}

// A rate write in the wait of a Tracking=false for RA is stored and sends nothing: sent, it took RA from that wait, the
// Tracking=false failed, and RA tracked on.
TEST_CASE("SkyWatcher state - a rate write while a Tracking=false waits for RA leaves Tracking off (#4048)",
          "[skywatcher][async][goto-safety]") {
    const std::string write = GENERATE("RightAscensionRate", "TrackingRate", "DeclinationRate", "SiteLatitude");
    CAPTURE(write);
    OffsetRig rig;
    rig.mount.set_stop_ramp_ms(600);
    const int starts[2] = {rig.mount.start_count(1), rig.mount.start_count(2)};
    auto off = async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->set_tracking(false); }); });
    REQUIRE(off.wait_for(0s) != std::future_status::ready);
    rig.run_for(200ms);
    CHECK(error_code_of([&] {
              rig.call([&] {
                  if (write == "RightAscensionRate") {
                      rig.driver->set_right_ascension_rate(0.5);
                  } else if (write == "TrackingRate") {
                      rig.driver->set_tracking_rate(1);
                  } else if (write == "DeclinationRate") {
                      rig.driver->set_declination_rate(20.0);
                  } else {
                      rig.driver->set_site_latitude(-33.0);
                  }
              });
          }) == 0);
    REQUIRE(rig.until([&] { return off.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK(off.get() == 0);
    rig.run_for(2s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.mount.start_count(1) == starts[0]);
    CHECK(rig.mount.start_count(2) == starts[1]);
    if (write == "RightAscensionRate") CHECK(rig.driver->get_right_ascension_rate() == 0.5);
    if (write == "TrackingRate") CHECK(rig.driver->get_tracking_rate() == 1);
    if (write == "DeclinationRate") CHECK(rig.driver->get_declination_rate() == 20.0);
    rig.driver->set_connected(false);
}

// RA stands still after an RA jog and nothing starts it, so Tracking reads false. The DeclinationRate offset ends too:
// Dec ran on, with no end of its own, over a Tracking that reads false.
TEST_CASE("SkyWatcher state - a DeclinationRate offset ends when RA cannot be started after a jog (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const std::string cause = GENERATE("refused restart", "refused jog", "refused renewal", "no thread for the stop",
                                       "no thread for the time limit");
    const double rate = GENERATE(30.0, 0.1);  // 0.1 arcsec/s runs in bursts
    CAPTURE(cause, rate);
    Rig rig;
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->set_declination_rate(rate); });
    auto& seams = sw::seams_for_testing(*rig.driver);
    const auto jog = [&](double speed) {
        return error_code_of([&] { rig.call([&] { rig.driver->move_axis(0, speed); }); });
    };
    if (cause == "no thread for the time limit") seams.move_axis_cap_spawn.set(no_thread);
    if (cause == "refused jog") rig.mount.reject_start_motion(1, 1);
    CHECK((jog(0.5) != 0) == (cause == "refused jog" || cause == "no thread for the time limit"));
    if (cause == "refused restart") {
        rig.mount.reject_start_motion(1, 1);
        CHECK(jog(0.0) == 0);
    } else if (cause == "refused renewal") {
        rig.mount.reject_start_motion(1, 1);
        CHECK(jog(1.0) != 0);
    } else if (cause == "no thread for the stop") {
        seams.move_axis_stop_spawn.set(no_thread);
        CHECK(jog(0.0) != 0);
        seams.move_axis_stop_spawn.set({});
    }
    rig.run_for(2s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    const int starts = rig.mount.start_count(2);
    rig.run_for(10s);
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.mount.start_count(2) == starts);
    CHECK(rig.driver->get_declination_rate() == rate);
    rig.call([&] { rig.driver->set_tracking(true); });
    CHECK(rig.ra_tracks());
    CHECK(rig.until([&] { return rig.mount.axis_running(2); }, 5s));
    rig.driver->set_connected(false);
}

// The board refuses that stop of Dec too. It stays owed: Tracking=false sends it again and is no no-op.
TEST_CASE("SkyWatcher state - a DeclinationRate offset that the lost drive could not stop is still owed (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    OffsetRig rig;
    rig.call([&] { rig.driver->move_axis(0, 0.5); });
    rig.mount.reject_start_motion(1, 1);
    rig.mount.reject_ramped_stops(2, 1);
    rig.call([&] { rig.driver->move_axis(0, 0.0); });
    REQUIRE(rig.until([&] { return rig.slewing_error().find("DeclinationRate") != std::string::npos; }, 5s));
    CHECK(rig.slewing_error().find("failed to restore tracking") != std::string::npos);
    CHECK_FALSE(rig.driver->get_tracking());
    REQUIRE(rig.mount.axis_running(2));
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// The end of the Dec jog that interrupted a goto starts RA, and then the DeclinationRate offset. A newer command takes
// RA alone in that wait. The offset is still the restore's to start: a guide pulse left Dec at rest for good, a
// MoveAxis until its own end, both with Tracking true.
TEST_CASE(
    "SkyWatcher state - a DeclinationRate offset comes back when a newer command takes RA from the restore "
    "(#3903)",
    "[skywatcher][async][moveaxis][pulseguide][goto-safety]") {
    const std::string newer = GENERATE("East", "West", "MoveAxis", "RightAscensionRate");
    CAPTURE(newer);
    Rig rig;
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->set_declination_rate(10.0); });
    rig.start_goto();
    rig.call([&] { rig.driver->move_axis(1, 0.05); });
    rig.run_for(1s);
    REQUIRE(rig.mount.axis_in_goto(1));
    rig.mount.set_axis_running(2, false);  // the slow jog rests at once
    rig.mount.set_stop_ramp_ms(2000);
    const int stops = rig.mount.stop_count(1);
    rig.driver->move_axis(1, 0.0);
    // The stop of the goto's RA leg, then the restore's own, with the clock at rest: the restore waits for RA now.
    REQUIRE(wait_until([&] { return rig.mount.stop_count(1) >= stops + 2; }));
    auto command = async_on_clock(rig.clock, [&] {
        return error_code_of([&] {
            if (newer == "MoveAxis") {
                rig.driver->move_axis(0, 0.5);
            } else if (newer == "RightAscensionRate") {
                rig.driver->set_right_ascension_rate(0.5);
            } else {
                rig.driver->pulse_guide(newer == "East" ? 2 : 3, 300);
            }
        });
    });
    rig.run_for(500ms);
    CHECK(rig.mount.axis_in_goto(1));  // RA still brakes
    CHECK(rig.mount.axis_running(2));  // and Dec runs at the offset
    REQUIRE(rig.until([&] { return command.wait_for(0s) == std::future_status::ready; }, 10s));
    CHECK(command.get() == 0);
    rig.run_for(8s);
    CHECK(rig.mount.axis_running(2));
    CHECK(rig.mount.axis_running(1));
    CHECK(rig.driver->get_tracking());
    CHECK(rig.slewing_error().empty());
    const double before = rig.mount.physical_degrees(2);
    rig.run_for(10s);
    CHECK(std::abs(std::abs(rig.mount.physical_degrees(2) - before) - 100.0 / 3600.0) < 0.002);
    rig.driver->set_connected(false);
}

// The same at the landing of a goto: an RA jog takes RA from the tracking restart.
TEST_CASE("SkyWatcher state - a DeclinationRate offset comes back when a jog takes RA at a landing (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    Rig rig;
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->set_declination_rate(10.0); });
    rig.start_goto();
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(2); }));
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(1); }));
    rig.run_for(700ms);  // landed: the goto waits for the sky to reach the target, then restarts tracking
    const int targets = rig.mount.frames_seen('S');
    const int goto_modes = rig.mount.frames_seen('G');
    rig.mount.set_axis_running(1, true);  // RA reads running, at no rate, so the restart stops it and waits
    rig.mount.set_stop_ramp_ms(1500);
    const int stops = rig.mount.stop_count(1);
    REQUIRE(rig.until([&] { return rig.mount.stop_count(1) > stops; }, 10s));
    auto jog = async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->move_axis(0, 0.5); }); });
    REQUIRE(rig.until([&] { return rig.mount.stop_count(1) > stops + 1; }, 2s));
    REQUIRE(rig.until([&] { return jog.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK(jog.get() == 0);
    CHECK(rig.until([&] { return rig.mount.axis_running(2); }, 2s));
    rig.run_for(2s);
    CHECK(rig.mount.frames_seen('S') == targets);
    CHECK(rig.mount.frames_seen('G') == goto_modes + 2);  // the jog and the offset
    CHECK(rig.ra_tracks());                               // the jog, in speed mode
    CHECK_FALSE(rig.idle());
    rig.call([&] { rig.driver->move_axis(0, 0.0); });
    REQUIRE(rig.until([&] { return rig.idle() && rig.ra_tracks(); }, 5s));
    rig.run_for(3s);
    CHECK(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// Another motion took Dec from the DeclinationRate offset, and its end does not put it back. The offset is lost, and
// the same write again starts it: it was a no-op with Dec at rest.
TEST_CASE("SkyWatcher state - a repeated write starts a DeclinationRate offset that another motion ended (#3903)",
          "[skywatcher][async][moveaxis][pulseguide][goto-safety]") {
    const std::string motion = GENERATE("refused jog", "jog past its time limit", "pulse past its time limit");
    const std::string repeat = GENERATE("DeclinationRate", "Tracking");
    CAPTURE(motion, repeat);
    OffsetRig rig;
    rig.driver->set_move_axis_time_limit(5s);
    if (motion == "refused jog") {
        rig.mount.reject_start_motion(2, 1);
        CHECK(error_code_of([&] { rig.call([&] { rig.driver->move_axis(1, 0.5); }); }) != 0);
    } else if (motion == "jog past its time limit") {
        rig.call([&] { rig.driver->move_axis(1, 0.5); });
    } else {
        rig.driver->pulse_guide(0, 500);
        rig.run_for(300ms);
        rig.mount.reject_ramped_stops(2, 3);
    }
    rig.run_for(10s);
    REQUIRE_FALSE(rig.mount.axis_running(2));
    REQUIRE(rig.driver->get_tracking());
    const int ra_starts = rig.mount.start_count(1);
    rig.call([&] { repeat == "Tracking" ? rig.driver->set_tracking(true) : rig.driver->set_declination_rate(10.0); });
    rig.run_for(1s);
    CHECK(rig.offset_runs());
    CHECK(rig.mount.start_count(1) == ra_starts);  // RA tracks on
    rig.driver->set_connected(false);
}

// The jog that ended a goto is stopped, once or twice, or a Tracking=false takes RA from it before it starts. The other
// axis still brakes from the goto, or runs on to its target. Slewing read false until the next poll saw that axis.
TEST_CASE("SkyWatcher state - Slewing stays true until the axes of an interrupted goto rest (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const std::string end = GENERATE("stop", "two stops", "Tracking=false");
    const int axis = GENERATE(0, 1);
    if (end == "Tracking=false" && axis == 1) return;  // it takes RA alone
    CAPTURE(end, axis);
    Rig rig;
    rig.start_tracking_goto();
    if (end == "Tracking=false") {
        rig.mount.set_stop_ramp_ms(1000);
        auto jog = async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->move_axis(0, 1.0); }); });
        REQUIRE(jog.wait_for(0s) != std::future_status::ready);
        auto off = async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->set_tracking(false); }); });
        CHECK(steps_not_slewing(rig, [&] { return !rig.mount.axis_in_goto(2); }, 60s) == 0);
        REQUIRE(jog.wait_for(0s) == std::future_status::ready);
        REQUIRE(off.wait_for(0s) == std::future_status::ready);
        CHECK(jog.get() != 0);
        CHECK(off.get() == 0);
        CHECK(rig.until([&] { return rig.idle(); }, 1s));
        CHECK_FALSE(rig.driver->get_tracking());
        CHECK_FALSE(rig.mount.axis_running(1));
    } else {
        rig.call([&] { rig.driver->move_axis(axis, 0.05); });
        rig.run_for(1s);
        REQUIRE(rig.mount.axis_in_goto(2 - axis));
        rig.mount.set_axis_running(axis + 1, false);  // the slow jog rests at once
        rig.mount.set_stop_ramp_ms(1500);
        rig.driver->move_axis(axis, 0.0);
        if (end == "two stops") {
            rig.run_for(200ms);
            rig.driver->move_axis(axis, 0.0);
        }
        CHECK(steps_not_slewing(rig, [&] { return !rig.mount.axis_in_goto(2 - axis); }) == 0);
        CHECK(rig.until([&] { return rig.idle() && rig.ra_tracks(); }, 5s));
        CHECK(rig.driver->get_tracking());
    }
    rig.driver->set_connected(false);
}

// A MoveAxis and its stop come before the thread of the FindHome does. The FindHome sends nothing, and it fails as one
// that a MoveAxis overtakes later does: the client was told that it started.
TEST_CASE("SkyWatcher state - a FindHome that a jog and its stop overtake before it starts fails (#3903)",
          "[skywatcher][async][moveaxis][homefailure][goto-safety]") {
    const int axis = GENERATE(0, 1);
    const bool sensors = GENERATE(true, false);
    const std::string body_comes = GENERATE("in the stop", "after the stop", "in a second jog");
    CAPTURE(axis, sensors, body_comes);
    const alpacacore::test::CaseLog log;
    alpacacore::test::Latch body;  // before the driver, which joins the held body
    Rig rig(sensors ? FakeMountProfile::wave_100i() : FakeMountProfile::eqm35_pro());
    const alpacacore::test::ReleaseLatchOnExit release{body};
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    sw::seams_for_testing(*rig.driver).slew_spawn.set(alpacacore::test::spawn_held_by(body));
    rig.driver->find_home();
    REQUIRE(body.wait_entered());
    rig.mount.set_stop_ramp_ms(0);
    rig.driver->move_axis(axis, 1.0);
    if (body_comes == "in the stop") rig.mount.set_stop_ramp_ms(1000);
    rig.driver->move_axis(axis, 0.0);
    if (body_comes == "after the stop") REQUIRE(wait_until([&] { return !rig.driver->get_tracking(); }));
    if (body_comes == "in a second jog") rig.driver->move_axis(axis, 1.0);
    const int gotos = rig.mount.frames_seen('S');
    body.release();
    if (body_comes == "in a second jog") {
        rig.run_for(3s);
        CHECK(rig.mount.axis_running(axis + 1));  // the jog is the client's to end
        CHECK_FALSE(rig.idle());
        rig.driver->move_axis(axis, 0.0);
    }
    CHECK(
        rig.until([&] { return rig.slewing_error() == "FindHome failed: another motion command took the mount"; }, 5s));
    rig.run_for(10s);
    CHECK(rig.mount.frames_seen('S') == gotos);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_tracking());  // a FindHome ends without it
    CHECK_FALSE(rig.driver->get_at_home());
    CHECK(log.count("FindHome failed", alpacacore::logging::LogLevel::Warn) == 0);  // a client's jog is no fault
    rig.driver->set_connected(false);
}

// The FindHome of the case above waits for the end of the second jog, and AbortSlew or a Park ends it there: it does
// not fail. An AbortSlew that the jog's axis refuses leaves the jog to the client, and Slewing reads false once that
// ends.
TEST_CASE("SkyWatcher state - a FindHome that waits for a jog that overtook it ends with AbortSlew or Park (#3903)",
          "[skywatcher][async][moveaxis][abort][goto-safety]") {
    const int axis = GENERATE(0, 1);
    const std::string ends = GENERATE("AbortSlew", "refused AbortSlew", "Park");
    CAPTURE(axis, ends);
    const alpacacore::test::CaseLog log;
    alpacacore::test::Latch body;  // before the driver, which joins the held body
    Rig rig;
    const alpacacore::test::ReleaseLatchOnExit release{body};
    rig.mount.jump_axis_degrees(2, 20.0);
    sw::seams_for_testing(*rig.driver).slew_spawn.set(alpacacore::test::spawn_held_by(body));
    rig.driver->find_home();
    REQUIRE(body.wait_entered());
    rig.mount.set_stop_ramp_ms(0);
    rig.driver->move_axis(axis, 1.0);
    rig.driver->move_axis(axis, 0.0);
    rig.driver->move_axis(axis, 1.0);
    body.release();
    rig.run_for(1s);  // the clock moves only once the body waits
    REQUIRE(rig.mount.axis_running(axis + 1));
    REQUIRE_FALSE(rig.idle());
    if (ends == "Park") {
        rig.driver->park();
        CHECK(rig.until([&] { return rig.driver->get_at_park(); }));
    } else {
        const bool refused = ends == "refused AbortSlew";
        const int gotos = rig.mount.frames_seen('S');
        if (refused) rig.mount.reject_instant_stop(axis + 1, 1);
        CHECK((error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) != 0) == refused);
        rig.run_for(2s);
        CHECK(rig.mount.axis_running(axis + 1) == refused);
        CHECK(rig.idle() == !refused);
        if (refused) rig.driver->move_axis(axis, 0.0);
        CHECK(rig.until([&] { return rig.idle(); }, 5s));
        rig.run_for(5s);
        CHECK(rig.mount.frames_seen('S') == gotos);
    }
    CHECK(rig.idle());
    CHECK(rig.slewing_error().empty());
    CHECK(log.count("FindHome failed") == 0);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

namespace {

enum class RateWrite : std::uint8_t { RightAscensionRate, TrackingRate, SiteLatitude };

// A new start of RA: each of these writes turns RA round.
void turn_ra(Rig& rig, RateWrite write) {
    if (write == RateWrite::RightAscensionRate) rig.driver->set_right_ascension_rate(3.0);
    if (write == RateWrite::TrackingRate) rig.driver->set_tracking_rate(1);
    if (write == RateWrite::SiteLatitude) rig.driver->set_site_latitude(-33.856784);
}

}  // namespace

// A rate write that needs a stop and a new start of RA left Tracking true when the board refused that start, and the
// next Tracking=true did nothing over RA at rest.
TEST_CASE("SkyWatcher state - Tracking reads false when the RA restart of a rate write is refused (#4388)",
          "[skywatcher][async][goto-safety]") {
    const auto write = GENERATE(RateWrite::RightAscensionRate, RateWrite::TrackingRate, RateWrite::SiteLatitude);
    CAPTURE(static_cast<int>(write));
    Rig rig;
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    // TrackingRate zeroes the offset, so it turns a drive that the offset had reversed.
    if (write == RateWrite::TrackingRate) {
        rig.call([&] { rig.driver->set_right_ascension_rate(3.0); });
    } else {
        rig.call([&] { rig.driver->set_declination_rate(30.0); });
        REQUIRE(rig.mount.axis_running(2));
    }
    REQUIRE(rig.ra_tracks());
    rig.mount.reject_start_motion(1, 1);
    CHECK(error_code_of([&] { rig.call([&] { turn_ra(rig, write); }); }) != 0);
    CHECK_FALSE(rig.driver->get_tracking());
    rig.run_for(1s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.driver->get_slewing());  // the write has reported the error
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));  // no DeclinationRate offset over Tracking false
    rig.call([&] { rig.driver->set_tracking(true); });
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK(rig.mount.axis_running(2) == (write != RateWrite::TrackingRate));
    rig.driver->set_connected(false);
}

// A stop that fails says nothing about RA. Tracking reads true while RA turns, and false once a poll sees it at rest.
TEST_CASE("SkyWatcher state - a rate write whose RA stop fails keeps Tracking true while RA turns (#4388)",
          "[skywatcher][async][goto-safety]") {
    Rig rig;
    rig.call([&] { rig.driver->set_tracking(true); });
    SECTION("the stop is refused: RA tracks on") {
        rig.mount.reject_ramped_stops(1, 1);
        CHECK(error_code_of([&] { rig.call([&] { turn_ra(rig, RateWrite::RightAscensionRate); }); }) != 0);
        rig.run_for(2s);
        CHECK(rig.mount.axis_running(1));
        CHECK(rig.driver->get_tracking());
        rig.call([&] { rig.driver->set_tracking(false); });
        CHECK_FALSE(rig.mount.axis_running(1));
        CHECK_FALSE(rig.driver->get_tracking());
    }
    SECTION("the wait for the stop runs out: RA stops later") {
        const bool read = GENERATE(false, true);  // a client that reads Tracking first drops it to false
        CAPTURE(read);
        rig.mount.hold_running(1, true);
        CHECK(error_code_of([&] { rig.call([&] { turn_ra(rig, RateWrite::RightAscensionRate); }); }) != 0);
        rig.run_for(2s);
        CHECK(rig.driver->get_tracking());
        rig.mount.hold_running(1, false);
        rig.run_for(2s);
        if (read) CHECK_FALSE(rig.driver->get_tracking());
        rig.call([&] { rig.driver->set_tracking(true); });
        CHECK(rig.driver->get_tracking());
        CHECK(rig.ra_tracks());
    }
    SECTION("one refused stop of a duty-cycled RA") {
        rig.call([&] { rig.driver->set_right_ascension_rate(0.99); });
        REQUIRE(rig.until([&] { return rig.mount.axis_running(1); }, 8s));
        REQUIRE(rig.until([&] { return !rig.mount.axis_running(1); }, 8s));
        rig.run_for(200ms);
        rig.mount.reject_ramped_stops(1, 1);
        const int starts = rig.mount.start_count(1);
        SECTION("to another duty rate: the bursts go on") {
            CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_right_ascension_rate(0.991); }); }) != 0);
            for (int i = 0; i < 40; ++i) {
                rig.run_for(250ms);
                CHECK(rig.driver->get_tracking());
            }
            CHECK(rig.mount.start_count(1) > starts);
        }
        SECTION("to a continuous rate: nothing drives RA any more") {
            CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_right_ascension_rate(0.5); }); }) != 0);
            rig.run_for(8s);
            CHECK(rig.mount.start_count(1) == starts);
            CHECK_FALSE(rig.driver->get_tracking());
            rig.call([&] { rig.driver->set_tracking(true); });
            CHECK(rig.ra_tracks());
        }
    }
    rig.driver->set_connected(false);
}

// Only Tracking=false stops a DeclinationRate offset. So a poll that sees RA at rest after a failed stop does not turn
// Tracking off while the offset runs.
TEST_CASE("SkyWatcher state - Tracking=false stops the Dec offset after an RA stop that failed (#4388)",
          "[skywatcher][async][goto-safety]") {
    enum class Offset : std::uint8_t { BeforeRateWrite, AfterRateWrite, BeforeTrackingOff };
    const auto offset = GENERATE(Offset::BeforeRateWrite, Offset::AfterRateWrite, Offset::BeforeTrackingOff);
    CAPTURE(static_cast<int>(offset));
    Rig rig;
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    const auto start_offset = [&] { rig.call([&] { rig.driver->set_declination_rate(30.0); }); };
    if (offset != Offset::AfterRateWrite) start_offset();
    rig.mount.hold_running(1, true);
    CHECK(error_code_of([&] {
              rig.call([&] {
                  offset == Offset::BeforeTrackingOff ? rig.driver->set_tracking(false)
                                                      : turn_ra(rig, RateWrite::RightAscensionRate);
              });
          }) != 0);
    if (offset == Offset::AfterRateWrite) start_offset();
    rig.mount.hold_running(1, false);
    rig.run_for(2s);
    REQUIRE(rig.mount.axis_running(2));
    CHECK(rig.driver->get_tracking());
    SECTION("Tracking=false") {
        rig.call([&] { rig.driver->set_tracking(false); });
        CHECK_FALSE(rig.mount.axis_running(2));
        CHECK_FALSE(rig.driver->get_tracking());
    }
    SECTION("DeclinationRate = 0: nothing turns, so Tracking reads false") {
        rig.call([&] { rig.driver->set_declination_rate(0.0); });
        rig.run_for(1s);
        CHECK_FALSE(rig.driver->get_tracking());
        rig.call([&] { rig.driver->set_tracking(true); });
        CHECK(rig.ra_tracks());
    }
    rig.driver->set_connected(false);
}

// The write changes the DeclinationRate offset too: TrackingRate zeroes it, and a new hemisphere turns it round. RA
// does not stop, Tracking stays on, and Dec must not run on at the old rate, which no later write would change.
TEST_CASE("SkyWatcher state - a rate write whose RA stop fails still changes the DeclinationRate offset (#4388)",
          "[skywatcher][async][goto-safety]") {
    const auto write = GENERATE(RateWrite::TrackingRate, RateWrite::SiteLatitude);
    CAPTURE(static_cast<int>(write));
    OffsetRig rig;
    // TrackingRate turns RA round when it zeroes this offset.
    if (write == RateWrite::TrackingRate) rig.call([&] { rig.driver->set_right_ascension_rate(3.0); });
    const auto dec_moves = [&] {  // arcsec/s
        const double before = rig.mount.physical_degrees(2);
        rig.run_for(10s);
        return (rig.mount.physical_degrees(2) - before) * 360.0;
    };
    const double old_speed = dec_moves();
    REQUIRE(std::abs(old_speed) > 9.0);
    rig.mount.reject_ramped_stops(1, 1);
    CHECK(error_code_of([&] { rig.call([&] { turn_ra(rig, write); }); }) != 0);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.mount.axis_running(1));
    CHECK(std::abs(dec_moves() - (write == RateWrite::TrackingRate ? 0.0 : -old_speed)) < 0.1);
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// A newer command takes RA while a rate write waits to turn it round. The older write raises and leaves RA to that
// command. Read as a stop of its own that failed, its end made the next Tracking=true stop and start a tracking RA.
TEST_CASE("SkyWatcher state - a rate write that loses RA to a newer command leaves RA to it (#4388)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const auto write = GENERATE(RateWrite::RightAscensionRate, RateWrite::TrackingRate, RateWrite::SiteLatitude);
    const bool jog = GENERATE(false, true);  // else a TrackingRate write
    CAPTURE(static_cast<int>(write), jog);
    Rig rig;
    rig.call([&] { rig.driver->set_tracking(true); });
    if (write == RateWrite::TrackingRate) rig.call([&] { rig.driver->set_right_ascension_rate(3.0); });
    rig.mount.set_stop_ramp_ms(1000);
    std::string error;
    auto older = async_on_clock(rig.clock, [&] { return error_code_of([&] { turn_ra(rig, write); }, &error); });
    rig.run_for(200ms);
    REQUIRE(older.wait_for(0s) != std::future_status::ready);
    rig.call([&] { jog ? rig.driver->move_axis(0, 0.5) : rig.driver->set_tracking_rate(2); });
    REQUIRE(rig.until([&] { return older.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK(older.get() == AlpacaError::DriverException);
    CHECK(error == "Motion superseded before dispatch");
    CHECK(rig.driver->get_tracking());
    CHECK(rig.driver->get_slewing() == jog);
    if (jog) {
        rig.driver->move_axis(0, 0.0);
        REQUIRE(rig.until([&] { return rig.idle(); }, 5s));
    }
    REQUIRE(rig.until([&] { return rig.ra_tracks(); }, 5s));
    const int stops = rig.mount.stop_count(1);
    const int starts = rig.mount.start_count(1);
    rig.call([&] { rig.driver->set_tracking(true); });  // a keep-alive
    CHECK(rig.mount.stop_count(1) == stops);
    CHECK(rig.mount.start_count(1) == starts);
    double expected = 15.0;  // arcsec/s, the solar rate of the newer write
    if (jog && write == RateWrite::RightAscensionRate) expected = 15.041 - 3.0 * 15.041;
    if (jog && write == RateWrite::TrackingRate) expected = 14.511;
    if (jog && write == RateWrite::SiteLatitude) expected = 15.041;
    if (write == RateWrite::SiteLatitude) expected = -expected;
    const double before = rig.mount.physical_degrees(1);
    rig.run_for(20s);
    CHECK(std::abs((rig.mount.physical_degrees(1) - before) * 180.0 - expected) < 0.05);
    CHECK(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// RA is lost, so the DeclinationRate offset ends too. A client ends it as well in that stop-wait, and its stop of Dec
// takes over. That is no failure: each command reports the refused start of RA alone.
TEST_CASE("SkyWatcher state - a client may stop the DeclinationRate offset that a lost drive already stops (#3903)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const bool after_jog = GENERATE(false, true);  // else a rate write lost RA
    const bool tracking_off = GENERATE(false, true);
    CAPTURE(after_jog, tracking_off);
    const alpacacore::test::CaseLog log;
    OffsetRig rig;
    if (after_jog) rig.call([&] { rig.driver->move_axis(0, 0.5); });
    rig.mount.set_stop_ramp_ms(1000);
    rig.mount.reject_start_motion(1, 1);
    const int stops = rig.mount.stop_count(2);
    std::string error;
    auto lost = async_on_clock(rig.clock, [&] {
        return error_code_of(
            [&] { after_jog ? rig.driver->move_axis(0, 0.0) : turn_ra(rig, RateWrite::RightAscensionRate); }, &error);
    });
    REQUIRE(rig.until([&] { return rig.mount.stop_count(2) > stops; }, 5s));
    REQUIRE(rig.mount.axis_running(2));  // the stop-wait of the lost drive
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK(error_code_of([&] {
              rig.call([&] { tracking_off ? rig.driver->set_tracking(false) : rig.driver->set_declination_rate(0.0); });
          }) == 0);
    REQUIRE(rig.until([&] { return lost.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK((lost.get() != 0) == !after_jog);
    rig.run_for(2s);
    if (after_jog) error = rig.slewing_error();  // the end of a jog restores Tracking in the background
    CHECK(error.find("J1") != std::string::npos);
    CHECK(error.find("DeclinationRate") == std::string::npos);
    CHECK(rig.slewing_error().empty() == !after_jog);
    CHECK(log.count("failed to stop the DeclinationRate offset") == 0);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.call([&] { rig.driver->set_tracking(true); });
    CHECK(rig.ra_tracks());
    CHECK(rig.offset_runs() == tracking_off);
    rig.driver->set_connected(false);
}

// The new hemisphere turns the DeclinationRate offset round although RA refused its stop, and that fails too. The write
// raises the refusal of RA all the same, and the offset runs the new way after the next command that starts it.
TEST_CASE("SkyWatcher state - a rate write raises its RA error when the DeclinationRate offset fails too (#4388)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const bool jog = GENERATE(false, true);  // a MoveAxis takes Dec in the stop-wait, else the board refuses the start
    CAPTURE(jog);
    const alpacacore::test::CaseLog log;
    OffsetRig rig;
    const auto dec_speed = [&] {  // arcsec/s
        const double before = rig.mount.physical_degrees(2);
        rig.run_for(10s);
        return (rig.mount.physical_degrees(2) - before) * 360.0;
    };
    const double old_speed = dec_speed();
    REQUIRE(std::abs(old_speed) > 9.0);
    rig.mount.reject_ramped_stops(1, 1);
    rig.mount.set_stop_ramp_ms(1000);
    if (!jog) rig.mount.reject_start_motion(2, 1);
    const int stops = rig.mount.stop_count(2);
    std::string error;
    auto write = async_on_clock(rig.clock,
                                [&] { return error_code_of([&] { turn_ra(rig, RateWrite::SiteLatitude); }, &error); });
    REQUIRE(rig.until([&] { return rig.mount.stop_count(2) > stops; }, 5s));
    if (jog) rig.call([&] { rig.driver->move_axis(1, 0.5); });
    REQUIRE(rig.until([&] { return write.wait_for(0s) == std::future_status::ready; }, 5s));
    CHECK(write.get() != 0);
    CHECK(error.find("K1") != std::string::npos);
    CHECK(log.count("Dec rate offset not applied", alpacacore::logging::LogLevel::Warn) == (jog ? 0 : 1));
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK(rig.driver->get_slewing() == jog);
    CHECK(rig.mount.axis_running(2) == jog);
    if (jog) {
        rig.driver->move_axis(1, 0.0);  // its end starts the offset
    } else {
        rig.call([&] { rig.driver->set_declination_rate(10.0); });  // the offset is missing, so this starts it
    }
    REQUIRE(rig.until([&] { return rig.idle() && rig.offset_runs(); }, 5s));
    CHECK(std::abs(dec_speed() + old_speed) < 0.1);
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// The end of a Dec MoveAxis that ended a goto still owes the start of RA, so Tracking stays on. RA that ran before the
// write is not owed by that MoveAxis.
TEST_CASE("SkyWatcher state - a refused rate write leaves the RA start to the end of a Dec MoveAxis (#4388)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const bool over_goto = GENERATE(true, false);
    CAPTURE(over_goto);
    Rig rig;
    if (over_goto) {
        rig.start_tracking_goto();
    } else {
        rig.call([&] { rig.driver->set_tracking(true); });
    }
    rig.call([&] { rig.driver->move_axis(1, 0.5); });
    if (over_goto) REQUIRE(rig.until([&] { return !rig.mount.axis_running(1); }, 40s));
    rig.run_for(1s);
    rig.mount.reject_start_motion(1, 1);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_right_ascension_rate(3.0); }); }) != 0);
    rig.run_for(1s);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK(rig.driver->get_tracking() == over_goto);
    CHECK_FALSE(rig.idle());  // the MoveAxis runs on
    rig.driver->move_axis(1, 0.0);
    REQUIRE(rig.until([&] { return rig.idle(); }, 5s));
    rig.run_for(1s);
    CHECK(rig.driver->get_tracking() == over_goto);
    CHECK(rig.ra_tracks() == over_goto);
    rig.driver->set_connected(false);
}

// A rate write takes RA from the restore at the end of a Dec jog, and the board refuses the DeclinationRate offset that
// the restore starts then. RA is the write's all the same: Tracking read false over a turning RA, and Tracking=false
// did nothing.
TEST_CASE("SkyWatcher state - a refused offset leaves RA to the command that took it from the restore (#3903)",
          "[skywatcher][async][moveaxis][pulseguide][goto-safety]") {
    const std::string newer = GENERATE("RightAscensionRate", "East", "MoveAxis");
    CAPTURE(newer);
    const alpacacore::test::CaseLog log;
    Rig rig;
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->set_declination_rate(10.0); });
    rig.start_goto();
    rig.call([&] { rig.driver->move_axis(1, 0.05); });
    rig.run_for(1s);
    REQUIRE(rig.mount.axis_in_goto(1));
    rig.mount.set_axis_running(2, false);  // the slow jog rests at once
    rig.mount.set_stop_ramp_ms(2000);
    const int stops = rig.mount.stop_count(1);
    rig.driver->move_axis(1, 0.0);
    // The stop of the goto's RA leg, then the restore's own, with the clock at rest: the restore waits for RA now.
    REQUIRE(wait_until([&] { return rig.mount.stop_count(1) >= stops + 2; }));
    rig.mount.reject_start_motion(2, 1);
    auto command = async_on_clock(rig.clock, [&] {
        return error_code_of([&] {
            if (newer == "MoveAxis") {
                rig.driver->move_axis(0, 0.5);
            } else if (newer == "RightAscensionRate") {
                rig.driver->set_right_ascension_rate(0.5);
            } else {
                rig.driver->pulse_guide(2, 300);
            }
        });
    });
    REQUIRE(rig.until([&] { return command.wait_for(0s) == std::future_status::ready; }, 10s));
    CHECK(command.get() == 0);
    rig.run_for(8s);
    CHECK(rig.slewing_error().empty());
    CHECK(rig.driver->get_tracking());
    REQUIRE(rig.ra_tracks());
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(log.count("Dec rate offset not started", alpacacore::logging::LogLevel::Warn) == 1);
    rig.call([&] { rig.driver->set_declination_rate(10.0); });  // the offset is missing, so this starts it
    CHECK(rig.mount.axis_running(2));
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// A goto stops Dec first, and the board refuses that stop and those after the failure. The DeclinationRate offset
// runs on, so the commands that end it must stop Dec.
TEST_CASE("SkyWatcher state - a goto that cannot stop Dec leaves the DeclinationRate offset to be stopped (#3903)",
          "[skywatcher][async][goto-safety]") {
    const bool sync = GENERATE(false, true);
    const bool answered = GENERATE(false, true);  // the stop after the failure reaches Dec, but not RA
    const std::string next = GENERATE("Tracking=false", "DeclinationRate 0", "DeclinationRate again", "Tracking=true");
    CAPTURE(sync, answered, next);
    OffsetRig rig;
    rig.mount.reject_ramped_stops(2, 1);
    rig.mount.reject_instant_stop(answered ? 1 : 2, answered ? 1 : 100);  // the stop check repeats it (#4395)
    const double ra = std::fmod(rig.driver->get_sidereal_time() - 2.0 + 24.0, 24.0);
    const int code = error_code_of([&] {
        rig.call([&] {
            sync ? rig.driver->slew_to_coordinates(ra, 40.0) : rig.driver->slew_to_coordinates_async(ra, 40.0);
        });
    });
    CHECK((code != 0) == sync);
    rig.run_for(3s);
    if (!sync) CHECK_FALSE(rig.slewing_error().empty());
    REQUIRE_FALSE(rig.mount.axis_running(1));
    REQUIRE(rig.mount.axis_running(2) == !answered);
    const bool restarts = next == "Tracking=true";  // Tracking is off after the failure, so a rate is only stored
    rig.call([&] {
        if (next == "Tracking=false") rig.driver->set_tracking(false);
        if (next == "DeclinationRate 0") rig.driver->set_declination_rate(0.0);
        if (next == "DeclinationRate again") rig.driver->set_declination_rate(10.0);
        if (next == "Tracking=true") rig.driver->set_tracking(true);
    });
    rig.run_for(2s);
    CHECK(rig.mount.axis_running(2) == (restarts || (next == "DeclinationRate again" && !answered)));
    CHECK(rig.driver->get_tracking() == restarts);
    if (next == "Tracking=true") CHECK(rig.ra_tracks());
    if (restarts) {
        const double before = rig.mount.physical_degrees(2);
        rig.run_for(10s);
        CHECK(std::abs(std::abs(rig.mount.physical_degrees(2) - before) - 100.0 / 3600.0) < 0.002);
    }
    rig.driver->set_connected(false);
}

// A write while a Tracking=false waits for RA is only stored. That Tracking=false then fails and Tracking stays true,
// so the new rate goes to Dec: Dec ran on at the old one, and the same write again was a no-op.
TEST_CASE("SkyWatcher state - a Dec rate written during a Tracking=false that fails is applied (#4048)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const std::string write = GENERATE("20", "0", "0.1", "TrackingRate", "SiteLatitude");  // 0.1 runs in bursts
    const std::string failure = GENERATE("RA does not stop", "MoveAxis", "two Tracking=false");
    CAPTURE(write, failure);
    OffsetRig rig;
    const auto dec_speed = [&](std::chrono::seconds window) {  // arcsec/s
        const double before = rig.mount.physical_degrees(2);
        rig.run_for(window);
        return (rig.mount.physical_degrees(2) - before) * 3600.0 / static_cast<double>(window.count());
    };
    const double old_speed = dec_speed(10s);
    if (failure == "MoveAxis") {
        rig.mount.set_stop_ramp_ms(1500);
    } else {
        rig.mount.hold_running(1, true);
    }
    const auto tracking_off = [&] {
        return async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->set_tracking(false); }); });
    };
    auto off = tracking_off();
    REQUIRE(off.wait_for(0s) != std::future_status::ready);
    rig.run_for(200ms);
    rig.call([&] {
        if (write == "TrackingRate") {
            rig.driver->set_tracking_rate(1);
        } else if (write == "SiteLatitude") {
            rig.driver->set_site_latitude(-33.856784);
        } else {
            rig.driver->set_declination_rate(std::stod(write));
        }
    });
    if (failure == "two Tracking=false") {
        auto second = tracking_off();
        REQUIRE(rig.until([&] { return second.wait_for(0s) == std::future_status::ready; }, 15s));
        CHECK(second.get() != 0);
    }
    if (failure == "MoveAxis") {
        auto jog = async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->move_axis(0, 0.5); }); });
        REQUIRE(rig.until([&] { return jog.wait_for(0s) == std::future_status::ready; }, 10s));
        CHECK(jog.get() == 0);
    }
    REQUIRE(rig.until([&] { return off.wait_for(0s) == std::future_status::ready; }, 15s));
    CHECK(off.get() != 0);
    rig.run_for(3s);
    CHECK(rig.driver->get_tracking());
    double expected = 0.0;
    if (write == "20") expected = 2.0 * old_speed;
    if (write == "SiteLatitude") expected = -old_speed;
    CHECK(std::abs(dec_speed(20s) - expected) < 0.06);  // the board counts 0.3 arcsec, so a burst of 0.1 reads 0
    if (failure == "MoveAxis") rig.call([&] { rig.driver->move_axis(0, 0.0); });
    const int starts = rig.mount.start_count(2);
    rig.run_for(10s);
    CHECK((rig.mount.start_count(2) >= starts + 3) == (write == "0.1"));
    rig.mount.hold_running(1, false);
    rig.call([&] { rig.driver->set_tracking(false); });
    rig.run_for(2s);
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// The same for a mount that the write takes from the south to the north: the offset turns round there too.
TEST_CASE("SkyWatcher state - a latitude written north during a Tracking=false that fails turns the Dec offset (#4048)",
          "[skywatcher][async][goto-safety]") {
    OffsetRig rig;
    rig.call([&] { rig.driver->set_site_latitude(-33.856784); });
    REQUIRE(rig.offset_runs());
    const auto dec_moved = [&] {  // degrees in 20 s
        const double before = rig.mount.physical_degrees(2);
        rig.run_for(20s);
        return rig.mount.physical_degrees(2) - before;
    };
    const double south = dec_moved();
    REQUIRE(std::abs(south) > 0.03);
    rig.mount.hold_running(1, true);
    auto off = async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->set_tracking(false); }); });
    REQUIRE(off.wait_for(0s) != std::future_status::ready);
    rig.run_for(200ms);
    rig.call([&] { rig.driver->set_site_latitude(33.856784); });
    REQUIRE(rig.until([&] { return off.wait_for(0s) == std::future_status::ready; }, 15s));
    CHECK(off.get() != 0);
    rig.run_for(3s);
    CHECK(std::abs(dec_moved() + south) < 0.002);
    rig.mount.hold_running(1, false);
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// A Sync lands while a Tracking=false waits for RA and takes both axes from it. The Sync is no Tracking write: it must
// not start tracking again after the client turned it off.
TEST_CASE("SkyWatcher state - a Sync while a Tracking=false waits for RA leaves Tracking off (#4048)",
          "[skywatcher][async][goto-safety]") {
    OffsetRig rig;
    rig.mount.set_stop_ramp_ms(1000);
    auto off = async_on_clock(rig.clock, [&] { return error_code_of([&] { rig.driver->set_tracking(false); }); });
    REQUIRE(off.wait_for(0s) != std::future_status::ready);
    rig.run_for(200ms);
    const int starts = rig.mount.start_count(1);
    rig.call([&] { rig.driver->sync_to_coordinates(rig.driver->get_right_ascension(), 40.0); });
    REQUIRE(rig.until([&] { return off.wait_for(0s) == std::future_status::ready; }, 5s));
    static_cast<void>(off.get());
    rig.run_for(3s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.mount.start_count(1) == starts);
    CHECK(std::abs(rig.driver->get_declination() - 40.0) < 0.01);
    rig.call([&] { rig.driver->set_tracking(true); });
    CHECK(rig.ra_tracks());
    CHECK(rig.offset_runs());
    rig.driver->set_connected(false);
}

// As above, but the Dec MoveAxis ends while the write waits for RA. Its end leaves RA to the write, so nobody starts RA
// after the refusal.
TEST_CASE("SkyWatcher state - a refused rate write after the end of a Dec MoveAxis turns Tracking off (#4388)",
          "[skywatcher][async][moveaxis][goto-safety]") {
    const auto write = GENERATE(RateWrite::RightAscensionRate, RateWrite::TrackingRate, RateWrite::SiteLatitude);
    const bool offset = GENERATE(false, true);
    CAPTURE(static_cast<int>(write), offset);
    Rig rig;
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    if (offset) rig.call([&] { rig.driver->set_declination_rate(10.0); });
    rig.start_goto();
    rig.call([&] { rig.driver->move_axis(1, 0.5); });
    rig.run_for(1s);
    REQUIRE(rig.mount.axis_in_goto(1));
    rig.mount.set_stop_ramp_ms(1500);
    rig.driver->move_axis(1, 0.0);
    const int stops = rig.mount.stop_count(1);
    auto call = async_on_clock(rig.clock, [&] { return error_code_of([&] { turn_ra(rig, write); }); });
    REQUIRE(rig.mount.stop_count(1) > stops);  // the write waits for RA
    rig.mount.reject_start_motion(1, 1);
    rig.mount.set_axis_running(2, false);  // Dec rests before RA
    REQUIRE(rig.until([&] { return call.wait_for(0s) == std::future_status::ready; }, 10s));
    CHECK(call.get() != 0);
    rig.run_for(2s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.call([&] { rig.driver->set_tracking(true); });
    CHECK(rig.ra_tracks());
    rig.driver->set_connected(false);
}

// The board refuses both stops, and RA comes to rest by itself. Only Tracking=false stops the offset that runs on, so
// Tracking still reads true.
TEST_CASE("SkyWatcher state - Tracking stays true after a failed AbortSlew while the Dec offset runs (#4388)",
          "[skywatcher][async][abort][goto-safety]") {
    OffsetRig rig;
    rig.mount.reject_instant_stop(1, 1);
    rig.mount.reject_instant_stop(2, 1);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) != 0);
    REQUIRE(rig.offset_runs());
    rig.mount.set_axis_running(1, false);
    rig.run_for(1s);
    CHECK(rig.driver->get_tracking());
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// The board refuses the stop of RA, which comes to rest later, and stops Dec. The flag of the DeclinationRate offset
// stayed set, so no poll turned Tracking false over a mount at rest.
TEST_CASE("SkyWatcher state - Tracking reads false after a failed AbortSlew has stopped the Dec offset (#4388)",
          "[skywatcher][async][abort][goto-safety]") {
    OffsetRig rig;
    rig.mount.reject_instant_stop(1, 1);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) != 0);
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.run_for(1s);
    CHECK(rig.ra_tracks());
    CHECK(rig.driver->get_tracking());
    const double dec = rig.driver->get_declination();
    SECTION("RA comes to rest") {
        rig.mount.set_axis_running(1, false);
        rig.run_for(1s);
        CHECK_FALSE(rig.driver->get_tracking());
        rig.call([&] { rig.driver->set_tracking(true); });
        CHECK(rig.driver->get_tracking());
        CHECK(rig.ra_tracks());
    }
    SECTION("RA tracks on: the same DeclinationRate starts the offset again") {
        rig.call([&] { rig.driver->set_declination_rate(10.0); });
        CHECK(rig.ra_tracks());
    }
    CHECK(rig.offset_runs());
    CHECK(std::abs(rig.driver->get_declination() - dec) < 0.01);
    rig.call([&] { rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// The same after a goto that could not stop RA, and whose stop after the failure reaches Dec alone.
TEST_CASE("SkyWatcher state - Tracking reads false after a failed goto has stopped the Dec offset (#4388)",
          "[skywatcher][async][goto-safety]") {
    const bool sync = GENERATE(false, true);
    CAPTURE(sync);
    OffsetRig rig;
    rig.mount.hold_running(1, true);
    rig.mount.reject_instant_stop(1, 1);
    const double ra = std::fmod(rig.driver->get_sidereal_time() - 2.0 + 24.0, 24.0);
    const int code = error_code_of([&] {
        rig.call([&] {
            sync ? rig.driver->slew_to_coordinates(ra, 40.0) : rig.driver->slew_to_coordinates_async(ra, 40.0);
        });
    });
    CHECK((code != 0) == sync);
    REQUIRE(rig.until([&] { return !rig.mount.axis_running(2); }, 10s));
    rig.run_for(1s);
    CHECK_FALSE(rig.driver->get_tracking());  // also while RA still reads running (#4395)
    rig.mount.hold_running(1, false);
    rig.run_for(1s);
    CHECK_FALSE(rig.driver->get_tracking());
    rig.call([&] { rig.driver->set_tracking(true); });
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK(rig.offset_runs());
    rig.driver->set_connected(false);
}

// An offset under the slow-mode floor runs in bursts, which go on after that AbortSlew. So it still runs, and
// Tracking=false in a burst has to stop Dec.
TEST_CASE("SkyWatcher state - Tracking=false stops a Dec burst after a failed AbortSlew (#4388)",
          "[skywatcher][async][abort][goto-safety]") {
    Rig rig;
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.call([&] { rig.driver->set_tracking(true); });
    rig.call([&] { rig.driver->set_declination_rate(0.1); });
    REQUIRE(rig.until([&] { return rig.mount.axis_running(2); }, 8s));
    rig.mount.reject_instant_stop(1, 1);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) != 0);
    CHECK_FALSE(rig.mount.axis_running(2));
    REQUIRE(rig.until([&] { return rig.mount.axis_running(2); }, 8s));
    CHECK(rig.driver->get_tracking());
    rig.call([&] { rig.driver->set_tracking(false); });
    rig.run_for(8s);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// RightAscensionRate leaves RA a drive rate under the slow-mode floor, so the duty worker drives it. Tracking=true
// raised the refused start of the DeclinationRate offset and started no worker: Tracking read true over RA at rest.
TEST_CASE("SkyWatcher state - RA runs in bursts after a Tracking=true whose Dec offset is refused (#4048)",
          "[skywatcher][async][goto-safety]") {
    const int refused = GENERATE(1, 2);
    CAPTURE(refused);
    Rig rig;
    rig.mount.jump_axis_degrees(2, 20.0);
    rig.call([&] { rig.driver->set_right_ascension_rate(0.99); });
    rig.call([&] { rig.driver->set_declination_rate(30.0); });
    rig.mount.reject_start_motion(2, refused);
    for (int i = 0; i < refused; ++i) {
        CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_tracking(true); }); }) != 0);
        CHECK(rig.driver->get_tracking());
        const int starts = rig.mount.start_count(1);
        rig.run_for(12s);
        CHECK(rig.mount.start_count(1) >= starts + 3);
    }
    rig.call([&] { rig.driver->set_tracking(true); });
    CHECK(rig.mount.axis_running(2));
    rig.call([&] { rig.driver->set_tracking(false); });
    rig.run_for(4s);
    CHECK_FALSE(rig.mount.axis_running(1));
    CHECK_FALSE(rig.mount.axis_running(2));
    rig.driver->set_connected(false);
}

// Dec answers the stop of a failed AbortSlew or goto and runs on (#2407). The next stop that a client can send must
// reach it, whatever Tracking reads.
TEST_CASE("SkyWatcher state - Dec takes a stop after one that it answered and ran on from (#4388)",
          "[skywatcher][async][abort][goto-safety]") {
    const bool aborted = GENERATE(false, true);
    const bool rate_write = GENERATE(false, true);
    CAPTURE(aborted, rate_write);
    OffsetRig rig;
    rig.mount.reject_instant_stop(1, 1);
    rig.mount.ignore_instant_stops(2, aborted ? 1 : 100);  // the stop check of a failed goto repeats it (#4395)
    if (aborted) {
        CHECK(error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) != 0);
        rig.mount.set_axis_running(1, false);
    } else {
        rig.mount.hold_running(1, true);
        const double ra = std::fmod(rig.driver->get_sidereal_time() - 2.0 + 24.0, 24.0);
        rig.driver->slew_to_coordinates_async(ra, 40.0);
        REQUIRE(rig.until([&] { return !rig.slewing_error().empty(); }));
        rig.mount.hold_running(1, false);
    }
    rig.run_for(1s);
    CHECK_FALSE(rig.driver->get_tracking());  // RA rests
    REQUIRE(rig.mount.axis_running(2));
    rig.call([&] { rate_write ? rig.driver->set_declination_rate(0.0) : rig.driver->set_tracking(false); });
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK_FALSE(rig.mount.axis_running(1));
    rig.driver->set_connected(false);
}

// A MoveAxis keeps Dec after an AbortSlew that failed on RA: its flag and its time limit stay until the client ends it.
// So a guide pulse on Dec is refused as before, although Dec took the stop.
TEST_CASE("SkyWatcher state - a Dec MoveAxis keeps its axis after a failed AbortSlew has stopped it (#4388)",
          "[skywatcher][async][abort][moveaxis][pulse][goto-safety]") {
    OffsetRig rig;
    rig.call([&] { rig.driver->move_axis(1, 0.5); });
    rig.run_for(1s);
    rig.mount.reject_instant_stop(1, 1);
    CHECK(error_code_of([&] { rig.call([&] { rig.driver->abort_slew(); }); }) != 0);
    CHECK_FALSE(rig.mount.axis_running(2));
    CHECK(rig.driver->get_slewing());
    CHECK(error_code_of([&] { rig.driver->pulse_guide(0, 300); }) == AlpacaError::InvalidOperation);
    rig.call([&] { rig.driver->move_axis(1, 0.0); });
    REQUIRE(rig.until([&] { return rig.idle(); }, 5s));
    CHECK(rig.driver->get_tracking());
    CHECK(rig.ra_tracks());
    CHECK(rig.until([&] { return rig.offset_runs(); }, 5s));  // Slewing goes off just before Dec starts again
    rig.driver->set_connected(false);
}

// The board restarted, so the driver refuses each start. RA runs in bursts, and clients send Tracking=true as a
// keep-alive. A new duty worker for each refusal would send the board a stop each time.
TEST_CASE("SkyWatcher state - a Tracking=true that the driver refuses sends a restarted board nothing (#4048)",
          "[skywatcher][async][goto-safety]") {
    Rig rig;
    rig.call([&] { rig.driver->set_right_ascension_rate(0.99); });
    rig.call([&] { rig.driver->set_tracking(true); });
    REQUIRE(rig.until([&] { return rig.mount.axis_running(1); }, 8s));
    rig.mount.set_init_done(false);
    REQUIRE(rig.until([&] { return !rig.driver->get_link_fault().empty(); }, 10s));
    rig.run_for(4s);
    REQUIRE_FALSE(rig.mount.axis_running(1));
    const int stops = rig.mount.frames_seen('K');
    const int starts = rig.mount.frames_seen('J');
    for (int i = 0; i < 3; ++i) {
        CHECK(error_code_of([&] { rig.call([&] { rig.driver->set_tracking(true); }); }) != 0);
        rig.run_for(1s);
    }
    CHECK(rig.mount.frames_seen('K') == stops);
    CHECK(rig.mount.frames_seen('J') == starts);
    rig.driver->set_connected(false);
}
