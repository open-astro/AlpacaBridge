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
//
// MoveAxis on the native CGX driver (#4316).

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/vendor/celestron/celestron_cgx_telescope_driver.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "cgx_clock_cleanup.h"
#include "driver_rig.h"
#include "fake_celestron_cgx_mount.h"
#include "fake_task_clock.h"
#include "mount_scenarios.h"

namespace {
using namespace std::chrono_literals;
namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeCelestronCgxMount;
using alpacacore::test::wait_until;
using Payload = std::vector<std::uint8_t>;

alpacacore::vendor::celestron::CelestronCgxConnectionInfo jog_info(const FakeCelestronCgxMount& mount) {
    alpacacore::vendor::celestron::CelestronCgxConnectionInfo info;
    info.port_path = mount.slave_path();
    info.site_latitude_degrees = 51.477833;
    info.site_longitude_degrees = -0.0015;
    return info;
}

void connect_and_home(FakeCelestronCgxMount& mount, alpacacore::TelescopeDriver& driver) {
    mount.set_auto_complete_motions(true);
    driver.set_connected(true);
    driver.find_home();
    REQUIRE(wait_until([&] { return driver.get_at_home() && !driver.get_slewing(); }));
}

const Payload kSidereal{0x06, 0xff, 0xff};
const Payload kStopped{0x06, 0, 0, 0};
}  // namespace

TEST_CASE("Celestron CGX MoveAxis - Polar Align's 3 deg/s turn moves RA, stops, and tracking comes back (#4316)",
          "[celestron][cgx][telescope][moveaxis]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount));
    connect_and_home(mount, *driver);
    driver->set_tracking(true);

    CHECK(driver->get_can_move_axis(0));
    CHECK(driver->get_can_move_axis(1));
    CHECK_FALSE(driver->get_can_move_axis(2));
    CHECK(driver->get_axis_rate_ranges(0) == std::vector<std::pair<double, double>>{{0.0, 4.0}});
    CHECK(driver->get_axis_rate_ranges(2).empty());

    driver->move_axis(0, 3.0);
    CHECK(mount.last_rate_command(0x10) == Payload{0x07, 0xa8, 0xc0});  // 43200 quarter arcseconds per second
    CHECK(driver->get_slewing());
    CHECK(driver->get_tracking());
    CHECK_FALSE(driver->get_at_home());
    CHECK(error_code_of([&] { driver->set_site_latitude(-30.0); }) == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { driver->sync_to_coordinates(1.0, 45.0); }) == AlpacaError::InvalidOperation);
    driver->move_axis(0, -3.0);
    CHECK(mount.last_rate_command(0x10) == Payload{0x06, 0xa8, 0xc0});

    driver->move_axis(0, 0.0);
    CHECK(wait_until([&] { return !driver->get_slewing(); }));
    CHECK(mount.last_rate_command(0x10) == kSidereal);
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("Celestron CGX MoveAxis - an acknowledged stop with continued encoder travel gets another zero rate (#4316)",
          "[celestron][cgx][telescope][moveaxis]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    // The number of encoder reads in a round follows the driver's waits, not the speed of the host.
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount), clock);
    alpacacore::test::CgxClockCleanup cleanup{driver, clock};
    connect_and_home(mount, *driver);
    driver->move_axis(0, -4.0);
    const auto sent = mount.count_command(0x10, 0x06);
    // The status reads done, but the encoder keeps moving through the first verification round.
    mount.set_post_stop_motion_reads(0x10, 60, 1000);
    driver->move_axis(0, 0.0);
    REQUIRE(alpacacore::test::step_until(clock, [&] { return !driver->get_slewing(); },
                                         {.step = 20ms, .limit = 10s, .rendezvous = 5s}));
    CHECK(mount.count_command(0x10, 0x06) > sent + 1);
    mount.set_post_stop_motion_reads(0x10, 0, 0);
    CHECK(mount.last_rate_command(0x10) == kStopped);
}

TEST_CASE("Celestron CGX MoveAxis - refused unless homed, unparked and in range (#4316)",
          "[celestron][cgx][telescope][moveaxis]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount));
    CHECK(error_code_of([&] { driver->move_axis(0, 4.1); }) == AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { driver->move_axis(2, 1.0); }) == AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { driver->move_axis(0, std::numeric_limits<double>::quiet_NaN()); }) ==
          AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { driver->move_axis(0, 1.0); }) == AlpacaError::NotConnected);

    mount.set_auto_complete_motions(true);
    driver->set_connected(true);
    const auto sent = mount.last_rate_command(0x10);
    CHECK(error_code_of([&] { driver->move_axis(0, 1.0); }) == AlpacaError::InvalidOperation);
    CHECK(mount.last_rate_command(0x10) == sent);
    CHECK_FALSE(driver->get_slewing());

    driver->park();
    REQUIRE(wait_until([&] { return driver->get_at_park() && !driver->get_slewing(); }));
    CHECK(error_code_of([&] { driver->move_axis(0, 1.0); }) == AlpacaError::InvalidWhileParked);
    CHECK(error_code_of([&] { driver->move_axis(0, 0.0); }) == AlpacaError::InvalidWhileParked);
    driver->set_connected(false);
}

TEST_CASE("Celestron CGX MoveAxis - a Tracking write during a move wins and leaves the moving motor alone (#4316)",
          "[celestron][cgx][telescope][moveaxis]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount));
    connect_and_home(mount, *driver);
    driver->set_tracking(true);

    driver->move_axis(0, 1.0);
    const auto moving = mount.last_rate_command(0x10);
    driver->set_tracking(false);
    CHECK(mount.last_rate_command(0x10) == moving);
    driver->move_axis(0, 0.0);
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }));
    CHECK_FALSE(driver->get_tracking());
    CHECK(mount.last_rate_command(0x10) == kStopped);

    driver->move_axis(1, 1.0);
    const auto dec_moving = mount.last_rate_command(0x11);
    CHECK(error_code_of([&] { driver->set_site_longitude(120.0); }) == AlpacaError::InvalidOperation);
    driver->set_tracking(true);
    CHECK(mount.last_rate_command(0x11) == dec_moving);
    CHECK(mount.last_rate_command(0x10) == kSidereal);
    const auto ra_pulses = mount.count_command(0x10, 0x26);
    alpacacore::test::require_alpaca_error([&] { driver->pulse_guide(2, 100); }, AlpacaError::InvalidOperation);
    CHECK(mount.count_command(0x10, 0x26) == ra_pulses);
    driver->move_axis(1, 0.0);
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }));
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("Celestron CGX MoveAxis - stopping one of two axes leaves the other moving (#4316)",
          "[celestron][cgx][telescope][moveaxis]") {
    alpacacore::test::Latch latch;
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount));
    alpacacore::test::ReleaseLatchOnExit release{latch};
    connect_and_home(mount, *driver);
    driver->set_tracking(true);
    driver->move_axis(0, 2.0);
    driver->move_axis(1, 2.0);
    const auto dec_moving = mount.last_rate_command(0x11);

    SECTION("while both axes jog") { driver->move_axis(0, 0.0); }
    SECTION("during a tracking write") {
        auto& drain = alpacacore::vendor::celestron::cgx_seams_for_testing(*driver).drain;
        drain.set([&] { driver->move_axis(0, 0.0); });
        driver->set_tracking(true);
        drain.set(nullptr);
    }
    CHECK(mount.last_rate_command(0x10) == kSidereal);
    CHECK(mount.last_rate_command(0x11) == dec_moving);
    CHECK(driver->get_slewing());
    CHECK(error_code_of([&] { driver->pulse_guide(0, 100); }) == AlpacaError::InvalidOperation);

    // A jog on RA stays refused until the stop of the remaining Dec jog finishes.
    alpacacore::vendor::celestron::cgx_seams_for_testing(*driver).stop_spawn.set(
        alpacacore::test::spawn_held_by(latch));
    driver->abort_slew();
    REQUIRE(latch.wait_entered());
    CHECK(error_code_of([&] { driver->move_axis(0, 1.0); }) == AlpacaError::InvalidOperation);
    latch.release();
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }));
    CHECK(mount.last_rate_command(0x11) == kStopped);
    driver->set_connected(false);
}

TEST_CASE("Celestron CGX MoveAxis - Park, a slew and a Disconnect stop a running move first (#4316)",
          "[celestron][cgx][telescope][moveaxis]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount));
    connect_and_home(mount, *driver);
    driver->move_axis(1, 2.0);
    SECTION("Park") {
        driver->park();
        CHECK(mount.last_rate_command(0x11) == kStopped);
        CHECK(wait_until([&] { return driver->get_at_park() && !driver->get_slewing(); }));
        driver->set_connected(false);
    }
    SECTION("Slew") {
        driver->set_tracking(true);
        mount.set_auto_complete_motions(false);
        driver->slew_to_coordinates_async(std::fmod(driver->get_sidereal_time() + 23.0, 24.0), 25.0);
        CHECK(mount.last_rate_command(0x11) == kStopped);
        REQUIRE(wait_until([&] { return mount.count_command(0x11, 0x02) > 0; }));
        driver->abort_slew();
        REQUIRE(wait_until([&] { return !driver->get_slewing(); }));
        driver->set_connected(false);
    }
    SECTION("a clock change during the post-stop position read puts the target below the horizon") {
        alpacacore::test::HostClockTrustGuard host(false);
        driver->set_tracking(true);
        const double ra = std::fmod(driver->get_sidereal_time() + 23.0, 24.0);
        const auto gotos = mount.count_command(0x11, 0x02);
        const auto later = driver->get_utc_date() + 10h;
        auto& read = alpacacore::vendor::celestron::cgx_seams_for_testing(*driver).coordinate_read;
        read.set([&] { driver->set_utc_date(later); });
        const int code = error_code_of([&] { driver->slew_to_coordinates_async(ra, 0.0); });
        read.set(nullptr);
        CHECK(code == AlpacaError::InvalidOperation);
        CHECK(mount.count_command(0x11, 0x02) == gotos);
        driver->set_connected(false);
    }
    SECTION("Disconnect") {
        driver->set_connected(false);
        CHECK(mount.last_rate_command(0x11) == kStopped);
        driver->set_connected(true);
        CHECK_FALSE(driver->get_slewing());
        driver->set_connected(false);
    }
    SECTION("the driver is destroyed") {
        driver.reset();
        CHECK(mount.last_rate_command(0x11) == kStopped);
    }
}

TEST_CASE("Celestron CGX MoveAxis - refused while a slew or home runs, which goes on (#4316)",
          "[celestron][cgx][telescope][moveaxis]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount));
    connect_and_home(mount, *driver);
    mount.set_auto_complete_motions(false);
    SECTION("home") { driver->find_home(); }
    SECTION("slew") {
        driver->set_tracking(true);
        driver->slew_to_coordinates_async(std::fmod(driver->get_sidereal_time() + 23.0, 24.0), 25.0);
    }
    const auto before = mount.last_rate_command(0x10);
    CHECK(error_code_of([&] { driver->move_axis(0, 1.0); }) == AlpacaError::InvalidOperation);
    CHECK(mount.last_rate_command(0x10) == before);
    CHECK(driver->get_slewing());
    driver->abort_slew();
    CHECK(wait_until([&] { return !driver->get_slewing(); }));
    driver->set_connected(false);
}

TEST_CASE("Celestron CGX MoveAxis - a refused timer stops the motor and preserves the start error (#4316)",
          "[celestron][cgx][telescope][moveaxis]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount));
    connect_and_home(mount, *driver);
    alpacacore::vendor::celestron::cgx_seams_for_testing(*driver).move_axis_cap_spawn.set(
        [](const std::function<void()>&) -> std::thread { throw std::runtime_error("timer unavailable"); });

    std::string expected;
    SECTION("the motor acknowledged the start") { expected = "the axis was stopped"; }
    SECTION("the motor applied the start but returned a malformed acknowledgement") {
        mount.ack_next_with_payload(0x10, 0x07, {1});
        expected = "MoveAxis returned an unexpected payload";
    }
    const auto stops = mount.count_command(0x10, 0x06);
    try {
        driver->move_axis(0, 3.0);
        FAIL("MoveAxis succeeded without a timer");
    } catch (const alpacacore::AlpacaException& error) {
        CHECK(error.error_code() == AlpacaError::DriverException);
        CHECK(std::string(error.what()).find(expected) != std::string::npos);
    }
    CHECK(mount.count_command(0x10, 0x06) == stops + 1);
    CHECK(mount.last_rate_command(0x10) == kStopped);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("Celestron CGX MoveAxis - the time limit stops a forgotten move and Slewing says so (#4316)",
          "[celestron][cgx][telescope][moveaxis]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount), clock);
    alpacacore::test::CgxClockCleanup cleanup{driver, clock};
    connect_and_home(mount, *driver);
    driver->set_tracking(true);
    driver->move_axis(0, 3.0);
    CHECK(driver->get_slewing());
    clock.advance(59s);
    CHECK(driver->get_slewing());
    const auto wait_for_cap_error = [&] {
        // Small steps: the stop check needs its two encoder reads inside its 3 s budget.
        REQUIRE(wait_until(
            [&] {
                clock.advance(10ms);
                return error_code_of([&] { static_cast<void>(driver->get_slewing()); }) == AlpacaError::DriverException;
            },
            20s));
    };
    SECTION("the stop never receives a valid acknowledgement") {
        const auto stops = mount.count_command(0x10, 0x06);
        for (int i = 0; i < alpacacore::util::kStopResendRounds; ++i) mount.ack_next_with_payload(0x10, 0x06, {1});
        wait_for_cap_error();
        CHECK(mount.count_command(0x10, 0x06) == stops + alpacacore::util::kStopResendRounds);
        CHECK(mount.last_rate_command(0x10) == kStopped);
        driver->move_axis(0, 0.0);
        REQUIRE(alpacacore::test::step_until(clock, [&] { return !driver->get_slewing(); },
                                             {.step = 20ms, .limit = 10s, .rendezvous = 5s}));
    }
    SECTION("the stop verifies but restoring tracking fails and rolls back") {
        mount.ack_next_with_payload(0x11, 0x06, {1});
        wait_for_cap_error();
        driver->move_axis(0, 0.0);  // serializes behind the tracking rollback
        CHECK_FALSE(driver->get_tracking());
        CHECK_FALSE(driver->get_slewing());
        CHECK(mount.last_rate_command(0x10) == kStopped);
    }
    SECTION("the stop verifies and restores tracking") {
        // A Dec pulse started now would overlap the tracking restore when the RA cap expires.
        const auto dec_pulses = mount.count_command(0x11, 0x26);
        alpacacore::test::require_alpaca_error([&] { driver->pulse_guide(0, 2000); }, AlpacaError::InvalidOperation);
        CHECK(mount.count_command(0x11, 0x26) == dec_pulses);
        CHECK_FALSE(driver->get_is_pulse_guiding());
        CHECK(driver->get_slewing());
        wait_for_cap_error();
        // Slewing can already report the cap while the stop worker sends the tracking restore with mutex_ free.
        REQUIRE(wait_until([&] { return mount.last_rate_command(0x10) == kSidereal; }));
        driver->move_axis(0, 0.0);  // the client's own late stop clears the error
        CHECK_FALSE(driver->get_slewing());
    }
}

TEST_CASE("Celestron CGX MoveAxis - a start whose answer is lost still counts as moving (#4316)",
          "[celestron][cgx][telescope][moveaxis]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount));
    connect_and_home(mount, *driver);
    mount.drop_next_reply(0x11, 0x07, true);
    REQUIRE(error_code_of([&] { driver->move_axis(1, 1.0); }) == AlpacaError::DriverException);
    // Let the held poll resynchronize the link before reading the motion flag.
    alpacacore::vendor::celestron::poll_state_now_for_testing(*driver);
    CHECK(driver->get_slewing());
    driver->abort_slew();
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }));
    CHECK(mount.last_rate_command(0x11) == kStopped);
    driver->set_connected(false);
}

TEST_CASE("Celestron CGX MoveAxis - an unknown motor model or a faulted link refuses before any other check",
          "[celestron][cgx][telescope][moveaxis][mutation]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    mount.set_auto_complete_motions(true);
    std::string expected;
    int code = 0;
    SECTION("unknown motor model") {
        mount.set_motor_identity(0x10, {7, 17, 0, 25}, {0x17, 0x89});
        mount.set_motor_identity(0x11, {7, 17, 0, 25}, {0x17, 0x88});
        expected = "unknown model";
        code = AlpacaError::InvalidOperation;
    }
    SECTION("faulted link") {
        expected = "communications compromised";
        code = AlpacaError::DriverException;
    }
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount));
    driver->set_connected(true);  // Not homed: a later check would ask for FindHome instead.
    if (code == AlpacaError::DriverException) {
        mount.set_muted(true);
        REQUIRE(error_code_of([&] { driver->set_tracking(false); }) == AlpacaError::DriverException);
        mount.set_muted(false);
    }
    const auto sent = mount.count_command(0x10, 0x07);
    std::string message;
    CHECK(error_code_of([&] { driver->move_axis(0, 1.0); }, &message) == code);
    CAPTURE(message);
    CHECK(message.find(expected) != std::string::npos);
    CHECK(mount.count_command(0x10, 0x07) == sent);
}

TEST_CASE("Celestron CGX MoveAxis - during AbortSlew neither a stop of one axis nor the time limit sends anything",
          "[celestron][cgx][telescope][moveaxis][mutation]") {
    alpacacore::test::Latch latch;
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::CountedBodies caps;
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount), clock);
    alpacacore::test::CgxClockCleanup cleanup{driver, clock};
    alpacacore::test::ReleaseLatchOnExit release{latch};
    connect_and_home(mount, *driver);
    driver->set_tracking(true);  // a limit that ended its move here would restore it, which is a send
    alpacacore::vendor::celestron::cgx_seams_for_testing(*driver).move_axis_cap_spawn.set(caps.factory());
    driver->move_axis(0, 2.0);
    driver->move_axis(1, 2.0);
    REQUIRE(clock.wait_for_waiters(2, 5s));  // both limits' bodies wait out their windows
    alpacacore::vendor::celestron::cgx_seams_for_testing(*driver).stop_spawn.set(
        alpacacore::test::spawn_held_by(latch));
    driver->abort_slew();
    REQUIRE(latch.wait_entered());
    const auto stops = mount.count_command(0x10, 0x06);
    const auto dec_stops = mount.count_command(0x11, 0x06);
    SECTION("a stop of one axis") { driver->move_axis(0, 0.0); }
    SECTION("the time limit") {
        clock.advance(61s);
        REQUIRE(clock.drain_until([&] { return caps.live() == 0; }, 50ms, 10s));
    }
    CHECK(driver->get_slewing());  // the AbortSlew is still pending
    CHECK(mount.count_command(0x10, 0x06) == stops);
    CHECK(mount.count_command(0x11, 0x06) == dec_stops);
    latch.release();
    REQUIRE(alpacacore::test::step_until(clock, [&] { return !driver->get_slewing(); },
                                         {.step = 20ms, .limit = 10s, .rendezvous = 5s}));
    CHECK(mount.last_rate_command(0x10) == kSidereal);
    CHECK(mount.last_rate_command(0x11) == kStopped);
}

TEST_CASE("Celestron CGX MoveAxis - the time limit of an ended or replaced move touches nothing",
          "[celestron][cgx][telescope][moveaxis][mutation]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount), clock);
    alpacacore::test::CgxClockCleanup cleanup{driver, clock};
    connect_and_home(mount, *driver);
    const auto slewing_fails = [&] {
        return error_code_of([&] { static_cast<void>(driver->get_slewing()); }) == AlpacaError::DriverException;
    };
    const auto run_out = [&] {
        clock.advance(59s);
        REQUIRE(wait_until(
            [&] {
                clock.advance(10ms);
                return slewing_fails();
            },
            20s));
    };
    SECTION("a move on the other axis stopped by the client") {
        driver->move_axis(0, 2.0);
        driver->move_axis(1, 2.0);
        driver->move_axis(0, 0.0);
        const auto reads = mount.count_command(0x10, 0x01);
        run_out();  // the Dec move's own limit
        CHECK(mount.count_command(0x10, 0x01) == reads);
        CHECK(mount.last_rate_command(0x11) == kStopped);
    }
    SECTION("the only move, stopped by the client") {
        driver->move_axis(0, 2.0);
        driver->move_axis(0, 0.0);
        REQUIRE(alpacacore::test::step_until(clock, [&] { return !driver->get_slewing(); },
                                             {.step = 20ms, .limit = 10s, .rendezvous = 5s}));
        const auto reads = mount.count_command(0x10, 0x01);
        clock.advance(61s);
        for (int i = 0; i < 20; ++i) {
            CHECK(clock.wait_for_woken_settled(5s));
            clock.advance(100ms);
        }
        CHECK(mount.count_command(0x10, 0x01) == reads);
        CHECK_FALSE(driver->get_slewing());
    }
    SECTION("a FindHome after the limit stopped the last move clears its error") {
        driver->move_axis(0, 2.0);
        run_out();
        driver->find_home();
        CHECK_NOTHROW(driver->get_slewing());
    }
    SECTION("a renewal that takes the axis as the old limit runs out") {
        driver->move_axis(0, 2.0);
        REQUIRE(clock.wait_for_waiters(1, 5s));  // the limit's body waits out its window
        auto& read = alpacacore::vendor::celestron::cgx_seams_for_testing(*driver).coordinate_read;
        read.set([&] {
            clock.advance(61s);
            // The old limit's body now waits for the start lock that this move holds.
            CHECK_FALSE(clock.wait_for_woken_settled(200ms));
        });
        driver->move_axis(0, -3.0);
        read.set(nullptr);
        const Payload renewed{0x06, 0xa8, 0xc0};
        CHECK(mount.last_rate_command(0x10) == renewed);
        CHECK(driver->get_slewing());
    }
    SECTION("a new move after the limit stopped the last one clears its error") {
        driver->move_axis(0, 2.0);
        run_out();
        driver->move_axis(1, 1.0);
        CHECK(driver->get_slewing());
    }
    SECTION("a guide pulse after the limit stopped the move is accepted") {
        driver->set_tracking(true);
        driver->move_axis(0, 2.0);
        run_out();
        REQUIRE(wait_until([&] { return mount.last_rate_command(0x10) == kSidereal; }));
        driver->move_axis(0, 0.0);
        const auto pulses = mount.count_command(0x10, 0x26);
        CHECK_NOTHROW(driver->pulse_guide(2, 100));
        CHECK(mount.count_command(0x10, 0x26) == pulses + 1);
    }
}

TEST_CASE("Celestron CGX MoveAxis - an expired time limit never stops the move that replaced its own",
          "[celestron][cgx][telescope][moveaxis][mutation]") {
    alpacacore::test::Latch latch;
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::CountedBodies caps;
    int reads = 0;  // the clock hook uses these two until the cleanup ends
    std::atomic<int> after_fourth_read{0};
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount), clock);
    alpacacore::test::CgxClockCleanup cleanup{driver, clock};
    alpacacore::test::ReleaseLatchOnExit release{latch};
    connect_and_home(mount, *driver);
    alpacacore::vendor::celestron::cgx_seams_for_testing(*driver).move_axis_cap_spawn.set(caps.factory());
    const auto starts = clock.task_start_count();
    driver->move_axis(0, 1.0);
    REQUIRE(clock.wait_for_started_tasks(starts, 1, 5s));  // the limit's body waits out its window
    // The encoder moves on after the first stop, so the fourth read asks for a second one. The body reads the clock
    // for that reading, sees that no newer move has replaced its own, and reads the clock again to judge the reading.
    // It is held there, past its last look at the supersede and before its stop.
    reads = mount.count_command(0x10, 0x01);
    clock.set_before_now([&, test_thread = std::this_thread::get_id()] {
        if (std::this_thread::get_id() == test_thread || mount.count_command(0x10, 0x01) < reads + 4) return;
        if (++after_fourth_read == 2) latch.block();
    });
    clock.advance(60s);
    for (std::uint32_t step = 0; step < 4; ++step) {
        REQUIRE(clock.wait_for_quiescent(5s));
        mount.set_encoder_position(0x10, 0x100000 + step * 1000);  // 77 arcsec a read
        clock.advance(250ms);
    }
    REQUIRE(latch.wait_entered());
    driver->move_axis(0, 2.0);
    const auto moving = mount.last_rate_command(0x10);
    REQUIRE(moving != kStopped);
    latch.release();
    REQUIRE(caps.live_is(1));  // the replaced body has ended
    clock.set_before_now(nullptr);
    CHECK(mount.last_rate_command(0x10) == moving);
    CHECK(driver->get_slewing());
}

TEST_CASE("Celestron CGX MoveAxis - the time limit's stop is verified on the encoder of the axis that moved",
          "[celestron][cgx][telescope][moveaxis][mutation]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount), clock);
    alpacacore::test::CgxClockCleanup cleanup{driver, clock};
    connect_and_home(mount, *driver);
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    const auto address = static_cast<std::uint8_t>(axis == 0 ? 0x10 : 0x11);
    int stops_wanted = 0;
    std::uint32_t step = 0;
    std::string expected;
    SECTION("an axis that runs on fails the stop") {
        step = 1000;  // 77 arcsec a request
        stops_wanted = alpacacore::util::kStopResendRounds;
        expected = "the stop failed";
    }
    SECTION("an encoder that moves by ten counts a request counts as still") {
        step = 10;  // 0.8 arcsec a request
        stops_wanted = 1;
        expected = "the driver stopped it";
    }
    driver->move_axis(axis, 2.0);
    const auto stops = mount.count_command(address, 0x06);
    mount.set_before_request([&mount, address, step, position = std::uint32_t{0x100000}]() mutable {
        position += step;
        mount.set_physical_position(address, position);
    });
    clock.advance(59s);
    std::string message;
    REQUIRE(wait_until(
        [&] {
            clock.advance(10ms);
            return error_code_of([&] { static_cast<void>(driver->get_slewing()); }, &message) ==
                   AlpacaError::DriverException;
        },
        20s));
    mount.set_before_request(nullptr);  // the axis stands still for the cleanup's stop
    CAPTURE(message);
    CHECK(message.find(expected) != std::string::npos);
    CHECK(mount.count_command(address, 0x06) == stops + stops_wanted);
}

// The native driver needs a home reference before a jog. Its AUX bridge models encoder angles, not the
// equatorial targets of the NexStar sequence, so run the motor-rate scenarios on that bridge directly.
namespace alpacacore::test {
namespace {
class CgxJogSequence final : public SteppedSequence {
public:
    CgxJogSequence() {
        REQUIRE(mount_.ok());
        const auto info = jog_info(mount_);
        FakeMountMotionModel::Config config;
        config.latitude_degrees = *info.site_latitude_degrees;
        config.longitude_degrees = *info.site_longitude_degrees;
        mount_.use_motion_model(sequence_motion(config, clock_));
        driver_ = create_cgx_telescope_poll_held(0, info, clock_);
    }

    void check_jog_during_guide() {
        MountScenarios::refused_jog_keeps_pulse(*this, {}, [&](int axis) {
            require_alpaca_error([&] { call([&] { driver().move_axis(axis, jog_rate()); }); },
                                 AlpacaError::InvalidOperation);
        });
    }

    void check_unsafe_target_during_jogs() {
        const bool stored_target = GENERATE(false, true);
        CAPTURE(stored_target);
        MountScenarios::refused_slew_keeps_jogs(*this, [&] {
            // Dec -70 stays below this site's horizon at every RA.
            const auto before = state();
            if (stored_target) {
                driver().set_target_right_ascension(1.0);
                driver().set_target_declination(-70.0);
                require_alpaca_error([&] { driver().slew_to_target_async(); }, AlpacaError::InvalidOperation);
            } else {
                require_alpaca_error([&] { driver().slew_to_coordinates_async(1.0, -70.0); },
                                     AlpacaError::InvalidOperation);
            }
            const auto after = state();
            for (int axis : {0, 1}) {
                REQUIRE(before.axis_rate[axis] != 0.0);
                REQUIRE(after.axis_rate[axis] == before.axis_rate[axis]);
            }
            REQUIRE(driver().get_tracking());
        });
    }

private:
    TelescopeDriver& driver() override { return *driver_; }
    State state() override { return mount_.motion()->state(); }
    double lst_hours() override { return driver().get_sidereal_time(); }
    void connect() override {
        SteppedSequence::connect();
        REQUIRE_FALSE(driver().get_slewing());  // Check reconnect before FindHome takes the axes.
        driver().set_slew_settle_time(0);
        call([&] { driver().find_home(); });
        REQUIRE(until([&] { return !driver().get_slewing() && driver().get_at_home(); }));
    }
    void go_to(const State&) override {
        // Keep successive targets above this northern site's horizon and on the same pier side.
        const double ra = std::fmod(lst_hours() + 23.0, 24.0);
        const double dec = next_dec_;
        next_dec_ = dec == 25.0 ? 45.0 : 25.0;
        call([&] { driver().slew_to_coordinates_async(ra, dec); });
        REQUIRE(driver().get_slewing());
        REQUIRE(until([&] { return state().slewing; }));
    }
    void lose_link() override { mount_.sever_link(); }
    void go_silent(bool on) override { mount_.set_muted(on); }
    std::unique_ptr<TelescopeDriver> release_driver() override { return std::move(driver_); }
    void miss_stops(bool on) override { REQUIRE_FALSE(on); }
    void spoil_reply(Fault) override { FAIL("AUX faults need a command and motor address"); }

    double next_dec_ = 25.0;
    FakeCelestronCgxMount mount_;
    std::unique_ptr<TelescopeDriver> driver_;
    CgxClockCleanup cleanup_{driver_, clock_};
};
}  // namespace

TEST_CASE("Celestron CGX - refused motion preserves guide pulses and jog rates (#4316)",
          "[celestron][cgx][telescope][moveaxis]") {
    CgxJogSequence mount;
    SECTION("a nonzero jog refuses on both axes during a guide pulse") { mount.check_jog_during_guide(); }
    SECTION("an unsafe target leaves both rates alone") { mount.check_unsafe_target_during_jogs(); }
}

TEST_CASE("Celestron CGX - shared motion scenarios for MoveAxis (#4316)",
          "[celestron][cgx][telescope][mount-scenarios]") {
    MountScenarios::run([] { return std::make_unique<CgxJogSequence>(); },
                        {.jog_blocks_both_guide_axes = true,
                         .only = {Scenario::AxisRatesAreMoveAxisRates, Scenario::DisconnectStopsJog,
                                  Scenario::RemovalStopsJog, Scenario::ShutdownStopsJog, Scenario::StopOneOfTwoJogs,
                                  Scenario::TrackingDuringJog, Scenario::JogDuringPulse, Scenario::RefusedSlewKeepsJog,
                                  Scenario::PulseDuringJog, Scenario::SettleEnds}});
}
}  // namespace alpacacore::test
