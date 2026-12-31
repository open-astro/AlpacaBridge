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

// #3673: Sky-Watcher pointing, pulse guide and session transitions on a fake task clock.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/motion_limits.h>
#include <alpacacore/vendor/skywatcher/skywatcher_telescope_driver.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_skywatcher_mount.h"
#include "fake_skywatcher_serial_board.h"
#include "fake_task_clock.h"
#include "skywatcher_fake_clock.h"

namespace {

namespace sw = alpacacore::vendor::skywatcher;
namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::FakeMountProfile;
using alpacacore::test::FakeSkyWatcherMount;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::MotionWorker;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::step_until;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;

sw::ConnectionInfo endpoint(const FakeSkyWatcherMount& mount) {
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.udp_port = mount.port();
    info.response_timeout_ms = 250;
    return info;
}

// A mount and a driver on one fake task clock, connected at a northern site unless told otherwise.
struct Rig {
    explicit Rig(double latitude = 51.5, double longitude = -0.1,
                 FakeMountProfile profile = FakeMountProfile::wave_100i())
        : mount(std::move(profile), clock) {
        REQUIRE(mount.ok());
        driver = sw::create_skywatcher_telescope(0, endpoint(mount), latitude, longitude, 42.0, {}, {}, clock);
    }
    void connect() {
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
    }
    ~Rig() {
        try {
            if (driver && driver->get_connected()) driver->set_connected(false);
        } catch (...) {  // NOLINT(bugprone-empty-catch): teardown
        }
    }
    bool settle(const std::function<bool()>& pred, std::chrono::seconds limit = 120s) {
        return step_until(clock, pred, {.limit = limit});
    }
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
};

}  // namespace

TEST_CASE("Sky-Watcher telescope - a connect to an uninitialised board stamps both axes initialised",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.mount.set_init_done(false);
    r.connect();
    CHECK(r.mount.frames_seen('F') == 2);
}

TEST_CASE("Sky-Watcher telescope - can_action refuses an action it does not support while connected",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.connect();
    CHECK_FALSE(r.driver->can_action("nosuchaction"));
    CHECK(r.driver->can_action("motionsafety"));
}

TEST_CASE("Sky-Watcher telescope - with raw motion commands allowed CommandBool and CommandString reach the board",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.connect();
    r.driver->set_allow_raw_motion_commands(true);
    const int starts = r.mount.frames_seen('K');
    CHECK(r.driver->command_bool(":K1", true));
    CHECK(r.driver->command_string(":K2", true).rfind('=', 0) == 0);
    CHECK(r.mount.frames_seen('K') == starts + 2);
}

TEST_CASE("Sky-Watcher telescope - the setters take their boundary values", "[skywatcher][telescope][mutation]") {
    Rig r;
    REQUIRE_NOTHROW(r.driver->set_focal_length(0.0));
    REQUIRE_NOTHROW(r.driver->set_site_elevation(-300.0));
    REQUIRE_NOTHROW(r.driver->set_site_elevation(10000.0));
    // Disconnected, a valid value is refused for the connection only.
    require_alpaca_error([&] { r.driver->set_slew_settle_time(0); }, AlpacaError::NotConnected);
    r.connect();
    REQUIRE_NOTHROW(r.driver->set_slew_settle_time(0));
    CHECK(r.driver->get_slew_settle_time() == 0);
}

TEST_CASE("Sky-Watcher telescope - a latitude write across the equator turns the tracking RA axis around",
          "[skywatcher][telescope][mutation]") {
    // South: tracking counts down ('1'); north (latitude 0 included): up ('0').
    const double north = GENERATE(0.0, 30.0);
    Rig r(-35.0, 150.0);
    r.connect();
    r.driver->set_tracking(true);
    REQUIRE(wait_until([&] { return r.mount.axis_running(1); }, 3s));
    REQUIRE(r.mount.axis_dir(1) == '1');
    r.driver->set_site_latitude(north);
    CHECK(wait_until([&] { return r.mount.axis_running(1) && r.mount.axis_dir(1) == '0'; }, 3s));
    r.driver->set_tracking(false);
}

TEST_CASE("Sky-Watcher telescope - the default Park lands at the home axis angles and reports AtHome",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.mount.jump_axis_degrees(1, 4.0);
    r.mount.jump_axis_degrees(2, -3.0);
    r.connect();
    r.driver->park();
    REQUIRE(r.settle([&] { return r.driver->get_at_park(); }));
    CHECK(std::abs(r.mount.axis_degrees(1)) < 0.05);
    CHECK(std::abs(r.mount.axis_degrees(2)) < 0.05);
    CHECK(r.driver->get_at_home());
}

TEST_CASE("Sky-Watcher telescope - Park returns to the off-home position SetPark stored",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.mount.jump_axis_degrees(1, 4.0);
    r.mount.jump_axis_degrees(2, -3.0);
    r.connect();
    r.driver->set_park();
    r.mount.jump_axis_degrees(1, 0.0);
    r.mount.jump_axis_degrees(2, 0.0);
    r.driver->park();
    REQUIRE(r.settle([&] { return r.driver->get_at_park(); }));
    CHECK(std::abs(r.mount.axis_degrees(1) - 4.0) < 0.05);
    CHECK(std::abs(r.mount.axis_degrees(2) + 3.0) < 0.05);
    CHECK_FALSE(r.driver->get_at_home());
}

namespace {

// step_until() in 10 ms steps, which keep a rate-applied check's two position reads the window apart that it waits
// for: 250 ms steps overshoot a short window and read as a different rate.
bool fine_step_until(Rig& r, const std::function<bool()>& pred, std::chrono::milliseconds limit) {
    return alpacacore::test::step_until(r.clock, pred, {.step = 10ms, .limit = limit, .rendezvous = 20s});
}

// Motion frames the board saw that start with `prefix` (":I1": RA step-period writes).
int frames_with(Rig& r, const std::string& prefix) {
    int n = 0;
    for (const auto& frame : r.mount.motion_log()) n += frame.rfind(prefix, 0) == 0 ? 1 : 0;
    return n;
}

// Starts a pulse and waits until its body has dispatched and parked on the clock for the hold.
MotionWorker pulse_and_park(Rig& r, int direction, int duration_ms) {
    MotionWorker pulse;
    auto& seams = sw::seams_for_testing(*r.driver);
    (direction < 2 ? seams.pulse_dec_spawn : seams.pulse_ra_spawn).set(pulse.spawn());
    r.driver->pulse_guide(direction, duration_ms);
    REQUIRE(r.driver->get_is_pulse_guiding());
    REQUIRE(pulse.parked(r.clock));
    return pulse;
}

void start_tracking(Rig& r) {
    r.driver->set_tracking(true);
    REQUIRE(wait_until([&] { return r.mount.axis_running(1); }, 3s));
    alpacacore::test::advance_polling(r.clock, 500ms);
}

}  // namespace

TEST_CASE("Sky-Watcher telescope - a North pulse that Tracking off ends leaves the stored DeclinationRate unapplied",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.connect();
    r.driver->set_declination_rate(30.0);
    start_tracking(r);
    pulse_and_park(r, 0, 300);
    r.driver->set_tracking(false);
    REQUIRE(r.settle([&] { return !r.driver->get_is_pulse_guiding(); }, 10s));
    alpacacore::test::advance_polling(r.clock, 1s);
    CHECK_FALSE(r.mount.axis_running(2));
}

TEST_CASE("Sky-Watcher telescope - North and South pulses move Dec opposite ways on both pier sides",
          "[skywatcher][telescope][mutation]") {
    const double a2 = GENERATE(30.0, -30.0);
    Rig r;
    r.mount.jump_axis_degrees(2, a2);
    r.connect();
    start_tracking(r);
    auto moved = [&](int direction) {
        const double before = r.mount.axis_degrees(2);
        pulse_and_park(r, direction, 500);
        REQUIRE(r.settle([&] { return !r.driver->get_is_pulse_guiding(); }, 10s));
        return r.mount.axis_degrees(2) - before;
    };
    const double north = moved(0);
    const double south = moved(1);
    // North raises Dec: dec = 90 - |a2|, so the axis runs toward zero on either branch.
    CHECK(north * (a2 > 0 ? 1.0 : -1.0) < 0.0);
    CHECK(south * (a2 > 0 ? 1.0 : -1.0) > 0.0);
    CHECK(std::abs(north) > 0.001);
}

TEST_CASE("Sky-Watcher telescope - East and West pulses with no live drive rate nudge RA by the guide rate",
          "[skywatcher][telescope][mutation]") {
    const int direction = GENERATE(2, 3);
    Rig r;
    r.connect();
    start_tracking(r);
    r.driver->set_right_ascension_rate(0.99);  // below the slow-mode floor: the drive runs in bursts
    const double before = r.mount.axis_degrees(1);
    pulse_and_park(r, direction, 1000);
    REQUIRE(r.settle([&] { return !r.driver->get_is_pulse_guiding(); }, 10s));
    const double moved = r.mount.axis_degrees(1) - before;
    // North: East is RA increasing, the axis running down; 0.5x sidereal for 1 s.
    const double expected = (direction == 2 ? -1.0 : 1.0) * 0.5 * 360.0 / 86164.0905;
    CHECK(std::abs(moved - expected) < 0.3 * std::abs(expected));
}

namespace {

// A goto whose RA start the board refuses: the body fails and Slewing raises the failure from then on.
void fail_a_goto(Rig& r) {
    r.driver->set_tracking(true);
    r.mount.reject_start_motion(1, 1);
    const double target_ra = std::fmod(r.driver->get_sidereal_time() - 2.0 + 24.0, 24.0);
    r.driver->slew_to_coordinates_async(target_ra, 40.0);
    REQUIRE(r.settle(
        [&] {
            return alpacacore::test::error_code_of([&] { r.driver->get_slewing(); }) ==
                   alpacacore::AlpacaError::DriverException;
        },
        30s));
}

}  // namespace

TEST_CASE("Sky-Watcher telescope - a new operation clears a stored slew failure", "[skywatcher][telescope][mutation]") {
    const std::string op = GENERATE(as<std::string>(), "park", "findhome", "slew", "moveaxis0", "reconnect");
    CAPTURE(op);
    Rig r;
    r.connect();
    fail_a_goto(r);
    if (op == "park") {
        r.driver->park();
        CHECK_NOTHROW(r.driver->get_slewing());
        REQUIRE(r.settle([&] { return r.driver->get_at_park(); }));
    } else if (op == "findhome") {
        r.driver->find_home();
        CHECK_NOTHROW(r.driver->get_slewing());
        REQUIRE(r.settle([&] { return r.driver->get_at_home(); }));
    } else if (op == "slew") {
        r.driver->set_tracking(true);
        int code = -1;
        std::atomic<bool> done{false};
        const double ra = r.driver->get_right_ascension();
        const double dec = r.driver->get_declination();
        std::thread caller([&] {
            code = alpacacore::test::worker_code_of([&] { r.driver->slew_to_coordinates(ra, dec); });
            done = true;
        });
        CHECK(alpacacore::test::wait_for_caller(r.clock, caller.get_id(), [&] { return done.load(); }));
        const bool returned = r.settle([&] { return done.load(); }, 60s);
        alpacacore::test::join_or_abort(caller, [&] { return done.load(); }, r.clock, 250ms);
        REQUIRE(returned);
        REQUIRE(code == 0);
    } else if (op == "moveaxis0") {
        r.driver->move_axis(0, 0.0);
    } else {
        r.driver->set_connected(false);
        r.connect();
    }
    CHECK_NOTHROW(r.driver->get_slewing());
}

TEST_CASE("Sky-Watcher telescope - Unpark from a finished Park sends no stop", "[skywatcher][telescope][mutation]") {
    Rig r;
    r.connect();
    r.driver->park();
    REQUIRE(r.settle([&] { return r.driver->get_at_park(); }));
    const int stops = r.mount.frames_seen('K') + r.mount.frames_seen('L');
    r.driver->unpark();
    CHECK_FALSE(r.driver->get_at_park());
    CHECK(r.mount.frames_seen('K') + r.mount.frames_seen('L') == stops);
}

TEST_CASE("Sky-Watcher telescope - a MoveAxis away from home clears AtHome", "[skywatcher][telescope][mutation]") {
    Rig r;
    r.mount.jump_axis_degrees(1, 2.0);
    r.connect();
    r.driver->find_home();
    REQUIRE(r.settle([&] { return r.driver->get_at_home(); }));
    r.driver->move_axis(0, 1.0);
    CHECK_FALSE(r.driver->get_at_home());
    r.driver->move_axis(0, 0.0);
    CHECK_FALSE(r.driver->get_at_home());
}

TEST_CASE("Sky-Watcher telescope - a Dec MoveAxis stop with Tracking off leaves the stored DeclinationRate unapplied",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.connect();
    r.driver->set_declination_rate(30.0);
    r.driver->move_axis(1, 0.5);
    REQUIRE(wait_until([&] { return r.mount.axis_running(2); }, 3s));
    r.driver->move_axis(1, 0.0);
    REQUIRE(r.settle([&] { return !r.driver->get_slewing(); }, 20s));
    alpacacore::test::advance_polling(r.clock, 2s);
    CHECK_FALSE(r.mount.axis_running(2));
}

TEST_CASE("Sky-Watcher telescope - a Park or FindHome whose body thread is refused leaves tracking running",
          "[skywatcher][telescope][mutation]") {
    const bool park = GENERATE(true, false);
    Rig r;
    r.mount.jump_axis_degrees(1, 5.0);
    r.connect();
    start_tracking(r);
    sw::seams_for_testing(*r.driver).slew_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK_THROWS(park ? r.driver->park() : r.driver->find_home());
    sw::seams_for_testing(*r.driver).slew_spawn.set(nullptr);
    CHECK_FALSE(r.driver->get_slewing());
    CHECK(r.driver->get_tracking());
    CHECK(r.mount.axis_running(1));
}

TEST_CASE("Sky-Watcher telescope - a connect whose axis read fails leaves no link fault and keeps the error code",
          "[skywatcher][telescope][mutation]") {
    alpacacore::test::FakeSkyWatcherSerialBoard board;
    board.answer_only_at_baud(115200);
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Serial;
    info.port_path = board.slave_path();
    info.baud_rate = 115200;
    info.response_timeout_ms = 250;
    auto driver = sw::create_skywatcher_telescope(0, info, 51.5, -0.1, 42.0);
    board.answer_next('a', "!3");  // the first axis-parameter read is refused
    std::string message;
    const int code = alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message);
    CHECK(code == alpacacore::AlpacaException("x").error_code());  // the refusal's own code, kept
    CHECK(message.find("did not reply") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
}

TEST_CASE("Sky-Watcher telescope - a connect whose status poll is refused leaves no link fault",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    sw::seams_for_testing(*r.driver).status_poll_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK_THROWS(r.driver->set_connected(true));
    CHECK_FALSE(r.driver->get_connected());
    CHECK(r.driver->get_link_fault().empty());
}

TEST_CASE("Sky-Watcher telescope - a reconnect whose identify fails forgets the previous board's name and firmware",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.connect();
    REQUIRE(r.driver->get_name() == "Sky-Watcher Wave 100i");
    REQUIRE(r.driver->get_device_firmware().has_value());
    r.driver->set_connected(false);
    r.mount.set_garbled_version_replies(true);
    r.connect();
    CHECK(r.driver->get_name() == "Sky-Watcher Telescope");
    CHECK_FALSE(r.driver->get_device_firmware().has_value());
}

TEST_CASE("Sky-Watcher telescope - FindHome searches for the index only when both axes report the sensor",
          "[skywatcher][telescope][mutation]") {
    const int skip = GENERATE(0, 1);  // 0: RA lacks the sensor bit, 1: Dec lacks it
    Rig r;
    r.mount.answer_next('q', "=000000", 1, skip);
    r.connect();
    CHECK(r.driver->action("findhomeissensorsearch", "").find("goto_stored_home") != std::string::npos);
}

TEST_CASE("Sky-Watcher telescope - Tracking on with a sub-floor RightAscensionRate duty-cycles RA",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.connect();
    r.driver->set_right_ascension_rate(0.997);  // a drive under the slow-mode floor, Tracking off
    r.driver->set_tracking(true);
    REQUIRE(wait_until([&] { return r.mount.axis_running(1); }, 3s));
    // Bursts: the burst ends and the next one starts.
    const int starts = r.mount.start_count(1);
    CHECK(r.settle([&] { return r.mount.start_count(1) > starts && r.mount.stop_count(1) >= 1; }, 10s));
}

TEST_CASE("Sky-Watcher telescope - a RightAscensionRate at the slow-mode floor written during a pulse duty-cycles RA",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.connect();
    start_tracking(r);
    const FakeMountProfile p = FakeMountProfile::wave_100i();
    const double floor = p.timer_freq * 360.0 / (static_cast<double>(p.cpr) * 16777215.0);
    const double sidereal = 360.0 / 86164.0905;
    const double per_second = 15.0 / (0.9972695663 * 3600.0);
    pulse_and_park(r, 2, 1000);
    r.driver->set_right_ascension_rate((sidereal - floor) / per_second);  // the unpadded floor is inside the 2% pad
    REQUIRE(r.settle([&] { return !r.driver->get_is_pulse_guiding(); }, 10s));
    const int stops = r.mount.stop_count(1);
    CHECK(r.settle([&] { return r.mount.stop_count(1) > stops; }, 10s));
}

TEST_CASE("Sky-Watcher telescope - AbortSlew reports the first axis whose stop the board refused",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.connect();
    r.mount.reject_instant_stop(1, 1);
    r.mount.reject_instant_stop(2, 1);
    std::string message;
    alpacacore::test::error_code_of([&] { r.driver->abort_slew(); }, &message);
    CHECK(message.find("L1") != std::string::npos);
    r.mount.reject_instant_stop(2, 1);
    CHECK_THROWS(r.driver->abort_slew());
}

TEST_CASE(
    "Sky-Watcher telescope - AbortSlew of a Dec jog while tracking keeps tracking and reads Slewing false at once",
    "[skywatcher][telescope][mutation]") {
    Rig r;
    r.connect();
    start_tracking(r);
    r.driver->move_axis(1, 0.5);
    REQUIRE(wait_until([&] { return r.mount.axis_running(2); }, 3s));
    r.driver->abort_slew();
    CHECK_FALSE(r.driver->get_slewing());
    CHECK(r.driver->get_tracking());
}

TEST_CASE("Sky-Watcher telescope - a plain East pulse while tracking writes the guide rate and the drive rate only",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.connect();
    start_tracking(r);
    const uint32_t sidereal = r.mount.step_period(1);
    const int writes = frames_with(r, ":I1");
    pulse_and_park(r, 2, 500);
    REQUIRE(r.settle([&] { return !r.driver->get_is_pulse_guiding(); }, 10s));
    alpacacore::test::advance_polling(r.clock, 1s);
    CHECK(frames_with(r, ":I1") == writes + 2);
    CHECK(r.mount.step_period(1) == sidereal);
}

namespace {

// #3907: a pulse the board refused raises that from IsPulseGuiding once it has given the axis back.
bool pulse_failure_raised(alpacacore::TelescopeDriver& driver) {
    return alpacacore::test::error_code_of([&] { static_cast<void>(driver.get_is_pulse_guiding()); }) ==
           alpacacore::AlpacaError::DriverException;
}

}  // namespace

TEST_CASE("Sky-Watcher telescope - a refused Dec pulse dispatch leaves the RA drive untouched",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.connect();
    start_tracking(r);
    const int writes = frames_with(r, ":I1");
    r.mount.reject_start_motion(2, 1);
    r.driver->pulse_guide(0, 500);
    REQUIRE(r.settle([&] { return pulse_failure_raised(*r.driver); }, 10s));
    CHECK(frames_with(r, ":I1") == writes);
}

TEST_CASE("Sky-Watcher telescope - on the EQ-AL55i a refused live pulse rate is put back without a re-latch",
          "[skywatcher][telescope][mutation]") {
    Rig r(51.5, -0.1, FakeMountProfile::eq_al55i());
    r.connect();
    start_tracking(r);
    const int starts = r.mount.start_count(1);
    r.mount.answer_next('I', "!3");  // the pulse's live :I1 is refused
    r.driver->pulse_guide(2, 500);
    REQUIRE(r.settle([&] { return pulse_failure_raised(*r.driver); }, 10s));
    CHECK(r.mount.start_count(1) == starts);
    CHECK(r.mount.axis_running(1));
}

TEST_CASE("Sky-Watcher telescope - the live pulse rate is checked from 1.5 s and re-kicked when the board stalls",
          "[skywatcher][telescope][mutation]") {
    const int duration = GENERATE(1500, 1000);
    CAPTURE(duration);
    Rig r;
    r.connect();
    start_tracking(r);
    const int writes = frames_with(r, ":I1");
    r.mount.stall_live_rate_writes(1, 1);  // the pulse's :I is stored, not applied ...
    r.mount.ignore_start_relatches(1, 1);  // ... and its re-latch is swallowed
    const auto pulse = pulse_and_park(r, 2, duration);
    REQUIRE(fine_step_until(r, [&] { return !r.driver->get_is_pulse_guiding(); }, 5000ms));
    // 1.5 s and over: the check resends the stalled rate once; shorter pulses rely on the kick alone.
    CHECK(frames_with(r, ":I1") == writes + (duration >= 1500 ? 3 : 2));
    if (duration >= 1500) {
        std::vector<std::string> writes_seen;
        for (const auto& frame : r.mount.motion_log())
            if (frame.rfind(":I1", 0) == 0) writes_seen.push_back(frame);
        REQUIRE(writes_seen.size() >= 3);
        CHECK(writes_seen[writes_seen.size() - 2] == writes_seen[writes_seen.size() - 3]);  // the same rate, resent
    }
}

TEST_CASE("Sky-Watcher telescope - the restored drive rate is checked after a 1.5 s pulse and re-kicked on a stall",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.connect();
    start_tracking(r);
    const int writes = frames_with(r, ":I1");
    const auto pulse = pulse_and_park(r, 2, 1500);
    REQUIRE(frames_with(r, ":I1") == writes + 1);  // the pulse rate went out before the body parked
    r.mount.stall_live_rate_writes(1, 1);          // the restore's :I is stored, not applied ...
    r.mount.ignore_start_relatches(1, 1);          // ... and its re-latch is swallowed
    REQUIRE(fine_step_until(r, [&] { return !r.driver->get_is_pulse_guiding(); }, 5000ms));
    CHECK(frames_with(r, ":I1") == writes + 3);  // the pulse rate, the drive rate, and the drive rate resent
}

TEST_CASE("Sky-Watcher telescope - a pulse whose stops all fail leaves its axis held as a jog",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.connect();
    start_tracking(r);
    pulse_and_park(r, 0, 300);  // Dec: a speed-mode nudge the end must stop
    r.mount.reject_ramped_stops(2, 3);
    REQUIRE(r.settle([&] { return pulse_failure_raised(*r.driver); }, 10s));  // #4328
    CHECK(r.driver->get_slewing());
    require_alpaca_error([&] { r.driver->pulse_guide(1, 300); }, AlpacaError::InvalidOperation);
}

TEST_CASE("Sky-Watcher telescope - a RightAscensionRate write right after a pulse or a refused one applies",
          "[skywatcher][telescope][mutation]") {
    const bool refused = GENERATE(false, true);
    CAPTURE(refused);
    Rig r;
    r.connect();
    start_tracking(r);
    const uint32_t sidereal = r.mount.step_period(1);
    if (refused) {
        sw::seams_for_testing(*r.driver).pulse_ra_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
        CHECK_THROWS(r.driver->pulse_guide(2, 500));
        sw::seams_for_testing(*r.driver).pulse_ra_spawn.set(nullptr);
    } else {
        // Waits for the pulse's restore write, not on IsPulseGuiding: that getter's backstop also ends the axis's
        // pulse state once the hold has been cleared.
        const int writes = frames_with(r, ":I1");
        const auto pulse = pulse_and_park(r, 2, 500);
        REQUIRE(r.settle([&] { return frames_with(r, ":I1") >= writes + 2; }, 10s));
        REQUIRE(wait_until([&] { return pulse.state->exited.load(); }));
    }
    r.driver->set_right_ascension_rate(0.5);
    CHECK(r.mount.step_period(1) != sidereal);
}

TEST_CASE("Sky-Watcher telescope - a connect whose poll and stop are both refused owes no stop to the next one",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    sw::seams_for_testing(*r.driver).status_poll_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    r.mount.reject_ramped_stops(1, 1);
    CHECK_THROWS(r.driver->set_connected(true));
    sw::seams_for_testing(*r.driver).status_poll_spawn.set(
        [](std::function<void()> body) { return std::thread(std::move(body)); });
    // Someone else's tracking drive on RA, which a first connect with nothing owed preserves (#521).
    r.mount.set_axis_running(1, true, true);
    const int stops = r.mount.stop_count(1);
    r.connect();
    CHECK(r.mount.stop_count(1) == stops);
}

TEST_CASE("Sky-Watcher telescope - Park and FindHome never restart tracking on landing",
          "[skywatcher][telescope][mutation]") {
    const bool park = GENERATE(true, false);
    Rig r;
    r.mount.jump_axis_degrees(1, 5.0);
    r.connect();
    start_tracking(r);
    r.mount.clear_motion_log();
    if (park) {
        r.driver->park();
        REQUIRE(r.settle([&] { return r.driver->get_at_park(); }));
    } else {
        r.driver->find_home();
        REQUIRE(r.settle([&] { return r.driver->get_at_home() && !r.driver->get_slewing(); }));
    }
    CHECK(frames_with(r, ":G11") == 0);  // no slow speed-mode start on RA: tracking was not restarted
    CHECK_FALSE(r.mount.axis_running(1));
}

TEST_CASE("Sky-Watcher telescope - a site member names the coordinates that are missing",
          "[skywatcher][telescope][mutation]") {
    struct Site {
        std::optional<double> latitude, longitude;
        const char* missing;
    };
    const Site site =
        GENERATE(Site{std::nullopt, std::nullopt, "SiteLatitude and SiteLongitude are"},
                 Site{51.5, std::nullopt, "SiteLongitude is"}, Site{std::nullopt, -0.1, "SiteLatitude is"});
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver =
        sw::create_skywatcher_telescope(0, endpoint(mount), site.latitude, site.longitude, 42.0, {}, {}, clock);
    driver->set_connected(true);
    std::string message;
    alpacacore::test::error_code_of([&] { (void)driver->get_side_of_pier(); }, &message);
    CHECK(message.rfind(site.missing, 0) == 0);
    driver->set_connected(false);
}

TEST_CASE("Sky-Watcher telescope - a reconnect after the status frame aged out stops a goto it finds running",
          "[skywatcher][telescope][mutation]") {
    // The aged frame stamps the loss; a GOTO-mode axis found running after a loss is stopped (#2407).
    Rig r;
    r.connect();
    REQUIRE(r.clock.wait_for_waiters(1, 2s));
    sw::set_status_poll_paused_for_testing(*r.driver, true);
    r.clock.advance(alpacacore::util::kLinkStalenessBound + 1s);
    // The step wakes the poll. Unpaused before it has parked again, it publishes a fresh frame and the Connect below
    // finds a live session: no reconnect, no stop (1 run in 600 under load).
    REQUIRE(r.clock.wait_for_woken_settled(5s));
    REQUIRE_FALSE(r.driver->get_connected());
    sw::set_status_poll_paused_for_testing(*r.driver, false);
    r.mount.set_axis_running(1, true, /*speed_mode=*/false);
    const bool refused = GENERATE(false, true);
    if (refused) r.mount.reject_ramped_stops(1, 1);
    const int stops = r.mount.stop_count(1);
    r.driver->set_connected(true);
    if (refused) {
        CHECK(r.driver->get_slewing());  // the unconfirmed stop is handed to the stop check
    } else {
        CHECK(r.mount.stop_count(1) > stops);
    }
}

TEST_CASE("Sky-Watcher telescope - the altitude floor judges a goto target at the site's sidereal time",
          "[skywatcher][telescope][mutation]") {
    // A longitude that puts the local sidereal time near 9 h, far from any constant a broken LST could take.
    double longitude = 0.0;
    {
        Rig probe(51.5, 0.0);
        probe.connect();
        longitude = std::fmod((9.0 - probe.driver->get_sidereal_time()) * 15.0 + 720.0, 360.0);
        if (longitude > 180.0) longitude -= 360.0;
    }
    alpacacore::util::MotionLimits limits;
    limits.min_altitude_deg = 10.0;
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 51.5, longitude, 42.0, {}, limits, clock);
    driver->set_connected(true);
    driver->set_tracking(true);
    // On the meridian at Dec -20: 18.5 deg up at latitude 51.5, above the 10 deg floor.
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(driver->get_sidereal_time(), -20.0));
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("Sky-Watcher telescope - an East pulse of 1.5 s that took is checked and not re-kicked in either hemisphere",
          "[skywatcher][telescope][mutation]") {
    const double latitude = GENERATE(-35.0, 35.0);  // south: the RA counts run down
    CAPTURE(latitude);
    Rig r(latitude, 150.0);
    r.connect();
    start_tracking(r);
    const int writes = frames_with(r, ":I1");
    const auto pulse = pulse_and_park(r, 2, 1500);
    REQUIRE(fine_step_until(r, [&] { return !r.driver->get_is_pulse_guiding(); }, 5000ms));
    CHECK(frames_with(r, ":I1") == writes + 2);  // the pulse rate and the drive rate, no resend
}

TEST_CASE("Sky-Watcher telescope - clearing the last rate offset refreshes a stale position",
          "[skywatcher][telescope][mutation]") {
    const bool clear = GENERATE(false, true);
    CAPTURE(clear);
    Rig r;
    r.mount.jump_axis_degrees(2, 30.0);
    r.connect();
    r.driver->set_right_ascension_rate(0.25);
    start_tracking(r);
    REQUIRE(r.clock.wait_for_waiters(1, 5s));
    sw::set_status_poll_paused_for_testing(*r.driver, true);
    REQUIRE(r.clock.wait_for_woken_settled(5s));
    REQUIRE(std::abs(r.driver->get_declination() - 60.0) < 0.01);
    // Separate the board from the model for longer than the ordinary two-second cache lifetime.
    r.mount.jump_axis_degrees(2, 20.0);
    r.clock.advance(3s);
    REQUIRE(r.clock.wait_for_woken_settled(5s));
    r.driver->set_right_ascension_rate(clear ? 0.0 : 0.5);
    CHECK(std::abs(r.driver->get_declination() - (clear ? 70.0 : 60.0)) < 0.01);
    sw::set_status_poll_paused_for_testing(*r.driver, false);
}

TEST_CASE("Sky-Watcher telescope - reads dead-reckon a jog only 5 s past the last sample unless rate offsets run",
          "[skywatcher][telescope][mutation]") {
    const bool offsets = GENERATE(false, true);
    CAPTURE(offsets);
    Rig r;
    r.mount.jump_axis_degrees(2, 30.0);
    r.connect();
    start_tracking(r);
    double rate_deg_s = 0.0;
    if (offsets) {
        r.driver->set_declination_rate(36.0);  // 0.01 deg/s
        rate_deg_s = 0.01;
    } else {
        r.driver->move_axis(1, 0.01);
        rate_deg_s = 0.01;
    }
    REQUIRE(wait_until([&] { return r.mount.axis_running(2); }, 3s));
    alpacacore::test::advance_polling(r.clock, 1s);
    sw::set_status_poll_paused_for_testing(*r.driver, true);
    REQUIRE(r.clock.wait_for_woken_settled(5s));
    const double before = r.driver->get_declination();
    r.clock.advance(10s);
    const double moved = std::abs(r.driver->get_declination() - before);
    // Offsets: the model runs the whole 10 s. A jog: it stops 5 s past the last sample.
    CHECK(std::abs(moved - rate_deg_s * (offsets ? 10.0 : 5.0)) < 0.02);
    sw::set_status_poll_paused_for_testing(*r.driver, false);
    if (!offsets) r.driver->move_axis(1, 0.0);
}

TEST_CASE("Sky-Watcher telescope - a Sync ends a pulse in flight", "[skywatcher][telescope][mutation]") {
    Rig r;
    r.mount.jump_axis_degrees(2, 30.0);
    r.connect();
    start_tracking(r);
    pulse_and_park(r, 0, 3000);
    int code = -1;
    std::atomic<bool> done{false};
    const double ra = r.driver->get_right_ascension();
    const double dec = r.driver->get_declination();
    std::thread caller([&] {
        code = alpacacore::test::worker_code_of([&] { r.driver->sync_to_coordinates(ra, dec); });
        done = true;
    });
    CHECK(alpacacore::test::wait_for_caller(r.clock, caller.get_id(), [&] { return done.load(); }));
    const bool returned = r.settle([&] { return done.load(); }, 60s);
    alpacacore::test::join_or_abort(caller, [&] { return done.load(); }, r.clock, 250ms);
    REQUIRE(returned);
    REQUIRE(code == 0);
    CHECK_FALSE(r.driver->get_is_pulse_guiding());
}

TEST_CASE("Sky-Watcher telescope - tracking starts RA in slow speed mode and a jog at the fast threshold stays slow",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.connect();
    start_tracking(r);
    CHECK(frames_with(r, ":G11") == 1);  // slow speed mode, RA increasing
    r.driver->set_tracking(false);
    REQUIRE(r.settle([&] { return !r.mount.axis_running(1); }, 10s));
    r.mount.clear_motion_log();
    r.driver->move_axis(1, 128.0 * (360.0 / 86164.0905));  // exactly the fast-mode threshold: not above it
    CHECK(frames_with(r, ":G21") == 1);
    r.driver->move_axis(1, 0.0);
}

TEST_CASE("Sky-Watcher telescope - a fast jog on a board with a high-speed ratio writes the period times the ratio",
          "[skywatcher][telescope][mutation]") {
    FakeMountProfile profile = FakeMountProfile::wave_100i();
    profile.high_speed_ratio_reply = "10";  // 16
    Rig r(51.5, -0.1, profile);
    r.connect();
    r.mount.clear_motion_log();
    r.driver->move_axis(1, 2.0);
    // T1 = timer * ratio / (counts per second) = 14e6 * 16 / (2 * 4147200 / 360) = 9722 = 0x0025FA.
    CHECK(frames_with(r, ":I2FA2500") == 1);
    r.driver->move_axis(1, 0.0);
}

TEST_CASE("Sky-Watcher telescope - a DeclinationRate raises the reported Dec on either pier side",
          "[skywatcher][telescope][mutation]") {
    const double a2 = GENERATE(30.0, -30.0);
    Rig r;
    r.mount.jump_axis_degrees(2, a2);
    r.connect();
    start_tracking(r);
    const double before = r.driver->get_declination();
    r.driver->set_declination_rate(36.0);  // 0.01 deg/s north
    alpacacore::test::advance_polling(r.clock, 3s);
    CHECK(r.driver->get_declination() > before + 0.01);
}

TEST_CASE("Sky-Watcher telescope - a first connect leaves alone a goto it finds running",
          "[skywatcher][telescope][mutation]") {
    const int axis = GENERATE(1, 2);
    CAPTURE(axis);
    Rig r;
    r.mount.set_axis_running(axis, true, /*speed_mode=*/false);
    r.connect();
    CHECK(r.mount.stop_count(axis) == 0);
    CHECK(r.driver->get_slewing());
}

TEST_CASE("Sky-Watcher telescope - SetPark keeps the last good position when one position read fails",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.connect();
    alpacacore::test::advance_polling(r.clock, 300ms);
    REQUIRE(r.clock.wait_for_waiters(1, 2s));
    sw::set_status_poll_paused_for_testing(*r.driver, true);
    REQUIRE(r.clock.wait_for_woken_settled(5s));
    r.mount.answer_next('j', "!0");
    CHECK_NOTHROW(r.driver->set_park());
    sw::set_status_poll_paused_for_testing(*r.driver, false);
}

TEST_CASE("Sky-Watcher telescope - a reconnect after a jog dead-reckons nothing from the old session's rates",
          "[skywatcher][telescope][mutation]") {
    Rig r;
    r.mount.jump_axis_degrees(2, 30.0);
    r.connect();
    r.driver->move_axis(0, 1.0);
    r.driver->move_axis(1, 1.0);
    REQUIRE(wait_until([&] { return r.mount.axis_running(1) && r.mount.axis_running(2); }, 3s));
    r.driver->set_connected(false);
    r.connect();
    alpacacore::test::advance_polling(r.clock, 300ms);
    REQUIRE(r.clock.wait_for_waiters(1, 2s));
    sw::set_status_poll_paused_for_testing(*r.driver, true);
    REQUIRE(r.clock.wait_for_woken_settled(5s));
    const double ra = r.driver->get_right_ascension();
    const double dec = r.driver->get_declination();
    r.clock.advance(5s);
    // Pointing time is host time, so RA moves only by the wall time between the reads.
    CHECK(std::abs(r.driver->get_right_ascension() - ra) < 0.01);
    CHECK(std::abs(r.driver->get_declination() - dec) < 0.01);
    sw::set_status_poll_paused_for_testing(*r.driver, false);
}

TEST_CASE("Sky-Watcher telescope - a count-frame FindHome rejects exactly 0.1 degree of error on either axis",
          "[skywatcher][telescope][mutation]") {
    const int axis = GENERATE(1, 2);
    CAPTURE(axis);
    Rig r(51.5, -0.1, FakeMountProfile::eqm35_pro());
    r.connect();
    r.mount.jump_axis_degrees(axis, 5.0);
    // 2560 EQM-35 counts are exactly 0.1 degree. Creep less than half a count over the entire test.
    r.mount.land_short_by(axis, 1, 0.1, std::numeric_limits<int>::max());
    r.driver->find_home();
    REQUIRE(r.settle([&] { return alpacacore::test::error_code_of([&] { r.driver->get_slewing(); }) != 0; }, 10s));
    CHECK(r.mount.axis_degrees(axis) == 0.1);
    CHECK(alpacacore::test::error_code_of([&] { r.driver->get_slewing(); }) ==
          alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(r.driver->get_at_home());
}
