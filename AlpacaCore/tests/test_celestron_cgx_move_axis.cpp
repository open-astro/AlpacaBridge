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
#include <alpacacore/vendor/celestron/celestron_cgx_telescope_driver.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "catch2_compat.h"
#include "cgx_clock_cleanup.h"
#include "driver_rig.h"
#include "fake_celestron_cgx_mount.h"
#include "fake_task_clock.h"

namespace {
using namespace std::chrono_literals;
namespace AlpacaError = alpacacore::AlpacaError;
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

int code_of(const std::function<void()>& call) {
    try {
        call();
    } catch (const alpacacore::AlpacaException& error) {
        return error.error_code();
    }
    return 0;
}

void connect_and_home(FakeCelestronCgxMount& mount, alpacacore::TelescopeDriver& driver) {
    mount.set_auto_complete_motions(true);
    driver.set_connected(true);
    driver.find_home();
    REQUIRE(wait_until([&] { return driver.get_at_home() && !driver.get_slewing(); }));
}

Payload last_rate(const FakeCelestronCgxMount& mount, std::uint8_t axis) { return mount.last_rate_command(axis); }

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
    CHECK(last_rate(mount, 0x10) == Payload{0x07, 0xa8, 0xc0});  // 43200 quarter arcseconds per second
    CHECK(driver->get_slewing());
    CHECK(driver->get_tracking());
    CHECK_FALSE(driver->get_at_home());
    driver->move_axis(0, -3.0);
    CHECK(last_rate(mount, 0x10) == Payload{0x06, 0xa8, 0xc0});

    driver->move_axis(0, 0.0);
    CHECK(wait_until([&] { return !driver->get_slewing(); }));
    CHECK(last_rate(mount, 0x10) == kSidereal);
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("Celestron CGX MoveAxis - refused unless homed, unparked and in range (#4316)",
          "[celestron][cgx][telescope][moveaxis]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount));
    CHECK(code_of([&] { driver->move_axis(0, 4.1); }) == AlpacaError::InvalidValue);
    CHECK(code_of([&] { driver->move_axis(2, 1.0); }) == AlpacaError::InvalidValue);
    CHECK(code_of([&] { driver->move_axis(0, std::numeric_limits<double>::quiet_NaN()); }) ==
          AlpacaError::InvalidValue);
    CHECK(code_of([&] { driver->move_axis(0, 1.0); }) == AlpacaError::NotConnected);

    mount.set_auto_complete_motions(true);
    driver->set_connected(true);
    const auto sent = last_rate(mount, 0x10);
    CHECK(code_of([&] { driver->move_axis(0, 1.0); }) == AlpacaError::InvalidOperation);
    CHECK(last_rate(mount, 0x10) == sent);
    CHECK_FALSE(driver->get_slewing());

    driver->park();
    REQUIRE(wait_until([&] { return driver->get_at_park() && !driver->get_slewing(); }));
    CHECK(code_of([&] { driver->move_axis(0, 1.0); }) == AlpacaError::InvalidWhileParked);
    CHECK(code_of([&] { driver->move_axis(0, 0.0); }) == AlpacaError::InvalidWhileParked);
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
    const auto moving = last_rate(mount, 0x10);
    driver->set_tracking(false);
    CHECK(last_rate(mount, 0x10) == moving);
    driver->move_axis(0, 0.0);
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }));
    CHECK_FALSE(driver->get_tracking());
    CHECK(last_rate(mount, 0x10) == kStopped);

    driver->move_axis(1, 1.0);
    const auto dec_moving = last_rate(mount, 0x11);
    driver->set_tracking(true);
    CHECK(last_rate(mount, 0x11) == dec_moving);
    CHECK(last_rate(mount, 0x10) == kSidereal);
    driver->move_axis(1, 0.0);
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }));
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("Celestron CGX MoveAxis - stopping one of two axes leaves the other moving (#4316)",
          "[celestron][cgx][telescope][moveaxis]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount));
    connect_and_home(mount, *driver);
    driver->set_tracking(true);
    driver->move_axis(0, 2.0);
    driver->move_axis(1, 2.0);
    const auto dec_moving = last_rate(mount, 0x11);

    driver->move_axis(0, 0.0);
    CHECK(last_rate(mount, 0x10) == kSidereal);
    CHECK(last_rate(mount, 0x11) == dec_moving);
    CHECK(driver->get_slewing());
    CHECK(code_of([&] { driver->pulse_guide(0, 100); }) == AlpacaError::InvalidOperation);

    driver->abort_slew();
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }));
    CHECK(last_rate(mount, 0x11) == kStopped);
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
        CHECK(last_rate(mount, 0x11) == kStopped);
        CHECK(wait_until([&] { return driver->get_at_park() && !driver->get_slewing(); }));
        driver->set_connected(false);
    }
    SECTION("Disconnect") {
        driver->set_connected(false);
        CHECK(last_rate(mount, 0x11) == kStopped);
        driver->set_connected(true);
        CHECK_FALSE(driver->get_slewing());
        driver->set_connected(false);
    }
    SECTION("the driver is destroyed") {
        driver.reset();
        CHECK(last_rate(mount, 0x11) == kStopped);
    }
}

TEST_CASE("Celestron CGX MoveAxis - refused while a slew or home runs, which goes on (#4316)",
          "[celestron][cgx][telescope][moveaxis]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount));
    connect_and_home(mount, *driver);
    mount.set_auto_complete_motions(false);
    driver->find_home();
    const auto before = last_rate(mount, 0x10);
    CHECK(code_of([&] { driver->move_axis(0, 1.0); }) == AlpacaError::InvalidOperation);
    CHECK(last_rate(mount, 0x10) == before);
    CHECK(driver->get_slewing());
    driver->abort_slew();
    CHECK(wait_until([&] { return !driver->get_slewing(); }));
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
    // Small steps: the stop check needs its two encoder reads inside its 3 s budget.
    REQUIRE(wait_until(
        [&] {
            clock.advance(10ms);
            return code_of([&] { static_cast<void>(driver->get_slewing()); }) == AlpacaError::DriverException;
        },
        20s));
    CHECK(last_rate(mount, 0x10) == kSidereal);
    driver->move_axis(0, 0.0);  // the client's own late stop clears the error
    CHECK_FALSE(driver->get_slewing());
}

TEST_CASE("Celestron CGX MoveAxis - a start whose answer is lost still counts as moving (#4316)",
          "[celestron][cgx][telescope][moveaxis]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, jog_info(mount));
    connect_and_home(mount, *driver);
    mount.drop_next_reply(0x11, 0x06, true);
    mount.drop_next_reply(0x11, 0x07, true);
    CHECK(code_of([&] { driver->move_axis(1, 1.0); }) != 0);
    driver->abort_slew();
    static_cast<void>(wait_until([&] { return code_of([&] { static_cast<void>(driver->get_slewing()); }) == 0; }));
    CHECK(last_rate(mount, 0x11) == kStopped);
    driver->set_connected(false);
}
