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

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/client_utc_warning.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/lock_gate.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_BISQUE
#include <alpacacore/vendor/bisque/bisque_telescope_driver.h>
#endif
#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <typeinfo>
#include <vector>

#include "catch2_compat.h"
#include "clock_read_hold.h"
#include "concurrency_stress.h"
#include "connect_hold_gate.h"
#include "device_location_test_dir.h"
#include "driver_rig.h"
#include "fake_ioptron_mount.h"
#include "fake_mount_server.h"
#include "fake_pty_write.h"
#include "fake_task_clock.h"
#include "gps_status_check.h"
#include "send_fault_guard.h"
#include "sidereal_time_check.h"

using alpacacore::DeviceType;

namespace {

using alpacacore::test::advance_polling;
using alpacacore::test::age_past_connect_grace;
using alpacacore::test::require_alpaca_error;

}  // namespace

#ifdef ALPACACORE_ENABLE_BISQUE
TEST_CASE("iOptron mount settings and active-operation queries ignore a telescope from a different vendor",
          "[ioptron][telescope][unit]") {
    namespace ioptron = alpacacore::vendor::ioptron;
    auto other = alpacacore::vendor::bisque::create_bisque_telescope(0, {});
    ioptron::set_accept_low_altitude_limit(*other, true);
    CHECK_FALSE(ioptron::accept_low_altitude_limit(*other));
    CHECK_FALSE(ioptron::motion_bound_watchdog_running_for_testing(*other));
    CHECK_FALSE(ioptron::clock_sync_running_for_testing(*other));
    CHECK_FALSE(ioptron::clock_sync_failure_for_testing(*other).has_value());
    CHECK_FALSE(other->get_connected());
}

TEST_CASE("iOptron Telescope Driver - the test seams refuse another vendor's driver",
          "[ioptron][telescope][unit][test-seams]") {
    auto other = alpacacore::vendor::bisque::create_bisque_telescope(0, {});
    CHECK_THROWS_AS(alpacacore::vendor::ioptron::seams_for_testing(*other), std::bad_cast);
}
#endif

TEST_CASE("iOptron Telescope Driver - Defaults", "[ioptron][telescope][unit]") {
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, conn);

    REQUIRE(driver != nullptr);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_device_type() == DeviceType::Telescope);
    REQUIRE_FALSE(driver->get_connected());

    REQUIRE(driver->get_can_slew());
    REQUIRE(driver->get_can_slew_async());
    REQUIRE(driver->get_can_slew_alt_az());
    REQUIRE(driver->get_can_slew_alt_az_async());
    REQUIRE(driver->get_can_sync());
    REQUIRE_FALSE(driver->get_can_sync_alt_az());
    REQUIRE(driver->get_can_find_home());
    REQUIRE(driver->get_can_park());
    REQUIRE(driver->get_can_unpark());
    REQUIRE(driver->get_can_set_park());
    REQUIRE(driver->get_can_pulse_guide());
    REQUIRE(driver->get_can_set_guide_rates());
    REQUIRE(driver->get_can_set_tracking());
}

// Falsified by: AlpacaCore/include/alpacacore/util/pointing.h validate_ra, validate_latitude: changing either message
// text fails this case.
TEST_CASE("iOptron Telescope Driver - out of range arguments report the shared message before the connection",
          "[ioptron][telescope][unit]") {
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, conn);
    const auto message_of = [](const std::function<void()>& call) {
        try {
            call();
        } catch (const alpacacore::AlpacaException& ex) {
            return std::string(ex.what());
        }
        return std::string("no exception");
    };
    CHECK(message_of([&] {
              driver->sync_to_coordinates(24.0, 0.0);
          }).find("SyncToCoordinates: RightAscension must be in range") != std::string::npos);
    CHECK(message_of([&] { driver->set_site_latitude(90.1); }).find("SiteLatitude must be in range") !=
          std::string::npos);
    CHECK(message_of([&] { driver->set_site_longitude(180.1); }).find("SiteLongitude must be in range") !=
          std::string::npos);
}

TEST_CASE("iOptron Telescope Driver - Target Range Validation", "[ioptron][telescope][unit]") {
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, conn);

    // When disconnected, get and set target throw (connection required)
    REQUIRE_THROWS(driver->get_target_right_ascension());
    REQUIRE_THROWS(driver->get_target_declination());

    // Parameter validation precedes the connection check (ASCOM precedence).
    require_alpaca_error([&]() { driver->set_target_right_ascension(-0.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_right_ascension(24.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_right_ascension(25.0); }, alpacacore::AlpacaError::InvalidValue);

    require_alpaca_error([&]() { driver->set_target_declination(-90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_declination(90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_declination(100.0); }, alpacacore::AlpacaError::InvalidValue);

    // An in-range value on a disconnected driver is the connection's error.
    require_alpaca_error([&]() { driver->set_target_right_ascension(12.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_target_declination(45.0); }, alpacacore::AlpacaError::NotConnected);

    // Other static ranges: tracking rate, MoveAxis axis and rate, coordinates.
    require_alpaca_error([&]() { driver->set_tracking_rate(5); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_tracking_rate(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->move_axis(2, 0.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->move_axis(0, 99.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->sync_to_coordinates(25.0, 0.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { (void)driver->get_destination_side_of_pier(25.0, 0.0); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_site_latitude(90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_site_longitude(180.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->slew_to_alt_az(90.1, 0.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->slew_to_alt_az_async(0.0, 360.0); }, alpacacore::AlpacaError::InvalidValue);

    // PulseGuide: direction 0-3 and duration 0-99999 ms (the protocol's 5-digit field).
    require_alpaca_error([&]() { driver->pulse_guide(4, 100); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->pulse_guide(-1, 100); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->pulse_guide(0, -1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->pulse_guide(0, 100000); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->pulse_guide(0, 100); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("iOptron Telescope Driver - Axis Rate Ranges", "[ioptron][telescope][unit]") {
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, conn);

    auto primary = driver->get_axis_rate_range(0);
    REQUIRE(primary.second >= primary.first);

    auto secondary = driver->get_axis_rate_range(1);
    REQUIRE(secondary.second >= secondary.first);

    // Tertiary axis not supported; driver returns empty ranges (ConformU expects no 0..0 range).
    auto tertiary_ranges = driver->get_axis_rate_ranges(2);
    REQUIRE(tertiary_ranges.empty());

    // iOptron returns (0,0) for invalid axis rather than throwing
    auto invalid_axis_range = driver->get_axis_rate_range(2);
    REQUIRE(invalid_axis_range.first == 0.0);
    REQUIRE(invalid_axis_range.second == 0.0);

    // Out-of-range axis raises InvalidValue from AxisRates, not an empty list (#516).
    require_alpaca_error([&]() { (void)driver->get_axis_rate_ranges(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { (void)driver->get_axis_rate_ranges(3); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("iOptron Telescope Driver - Disconnected Behavior", "[ioptron][telescope][unit]") {
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, conn);

    REQUIRE_FALSE(driver->get_connected());
    REQUIRE_THROWS(driver->get_right_ascension());
    REQUIRE_THROWS(driver->get_declination());
    REQUIRE_THROWS(driver->get_altitude());
    REQUIRE_THROWS(driver->get_azimuth());
}

TEST_CASE("iOptron Telescope Driver - Device metadata", "[ioptron][telescope][unit]") {
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(3, conn);

    CHECK(driver->get_description() == "iOptron CEM, GEM, HEM, HAE, HAZ and SkyHunter mount");
    CHECK(driver->get_driver_info() == "AlpacaCore iOptron Driver v1.0");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "iOptron_3");
}

TEST_CASE("iOptron Telescope Driver - Telescope Properties", "[ioptron][telescope][unit]") {
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, conn);

    CHECK(driver->get_interface_version() >= 3);

    // Pinned, not an OR of every value (#1858): the driver reports Topocentric (equinox of date) and German polar.
    CHECK(driver->get_equatorial_system() == alpacacore::EquatorialSystem::Topocentric);
    CHECK(driver->get_alignment_mode() == alpacacore::AlignmentMode::GermanPolar);
}

TEST_CASE("iOptron Telescope Driver - ASCOM Error Codes", "[ioptron][telescope][unit]") {
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, conn);

    require_alpaca_error([&]() { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_declination(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_altitude(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_azimuth(); }, alpacacore::AlpacaError::NotConnected);
}

// ---------------------------------------------------------------------------
// GOTO final-approach RA trim over a scripted loopback mount (see
// fake_ioptron_mount.h). The fake lands every GOTO 12 arcsec east of the
// target, the HAE29C/HAE16 firmware signature; goto_refine_active() must
// close it with a :ZQ pulse on the gated models and leave other models alone.
// ---------------------------------------------------------------------------

namespace {

alpacacore::vendor::ioptron::ConnectionInfo loopback_endpoint(int port) {
    alpacacore::vendor::ioptron::ConnectionInfo info;
    info.type = alpacacore::vendor::ioptron::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    return info;
}

// The async GOTO is dispatched on the driver's worker thread over real I/O. Wait for it to reach the mount
// before stepping the virtual clock: a dispatch that lands after the step re-stamps the 2 s Slewing override
// from the later virtual time, so the case would pass (or fail) on the race and not on the guard it pins.
bool wait_for_goto_dispatch(alpacacore::test::FakeIoptronMount& mount) {
    const auto dispatch_by = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (mount.count(":MS1#") < 1) {
        if (std::chrono::steady_clock::now() >= dispatch_by) {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return true;
}

// Slew, then poll Slewing until the driver reports the GOTO complete. The
// driver holds Slewing true for its 2 s post-dispatch override before the poll
// consults the mount, so allow comfortably more than that.
bool slew_and_settle(alpacacore::TelescopeDriver& driver, alpacacore::test::FakeTaskClock& clock,
                     alpacacore::test::FakeIoptronMount& mount) {
    driver.slew_to_coordinates_async(12.0, 20.0);
    if (!wait_for_goto_dispatch(mount)) {
        return false;
    }
    const auto deadline = clock.now() + std::chrono::seconds(20);
    while (clock.now() < deadline) {
        if (!driver.get_slewing()) {
            return true;
        }
        advance_polling(clock, std::chrono::milliseconds(100));  // the poll trims and lands the GOTO, not the getter
    }
    return false;
}

}  // namespace

// Connected, so a deleted validate_ra()/validate_dec() cannot hide behind the
// NotConnected the disconnected case above would throw anyway.
TEST_CASE("iOptron Telescope Driver - Target Range Validation over the fake mount",
          "[ioptron][telescope][unit][fake]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    require_alpaca_error([&]() { driver->set_target_right_ascension(-0.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_right_ascension(24.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_declination(-90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_declination(90.1); }, alpacacore::AlpacaError::InvalidValue);

    // A rejected write must not mark the target as set.
    require_alpaca_error([&]() { (void)driver->get_target_right_ascension(); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::InvalidOperation);

    REQUIRE_NOTHROW(driver->set_target_right_ascension(12.0));
    REQUIRE_NOTHROW(driver->set_target_declination(45.0));
    CHECK(driver->get_target_right_ascension() == Catch::Approx(12.0));
    CHECK(driver->get_target_declination() == Catch::Approx(45.0));
    driver->set_connected(false);
}

TEST_CASE("iOptron Telescope Driver - all four equatorial slews are refused while Tracking is false",
          "[ioptron][telescope][unit][fake][tracking-guard]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(0);  // stopped: the firmware reports no tracking
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE_FALSE(driver->get_tracking());

    // Argument validation comes first: a bad Dec is InvalidValue even with Tracking off.
    require_alpaca_error([&]() { driver->slew_to_coordinates(12.0, 95.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->slew_to_coordinates_async(12.0, 95.0); },
                         alpacacore::AlpacaError::InvalidValue);

    require_alpaca_error([&]() { driver->slew_to_coordinates(12.0, 20.0); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { driver->slew_to_coordinates_async(12.0, 20.0); },
                         alpacacore::AlpacaError::InvalidOperation);
    driver->set_target_right_ascension(12.0);
    driver->set_target_declination(20.0);
    require_alpaca_error([&]() { driver->slew_to_target(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { driver->slew_to_target_async(); }, alpacacore::AlpacaError::InvalidOperation);

    // Nothing reached the mount, and the driver is not slewing.
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    CHECK(mount.count(":MS1#") == 0);
    CHECK(mount.count(":MS2#") == 0);
    CHECK_FALSE(driver->get_slewing());

    // With the mount tracking the same call goes through.
    mount.set_system_status(1);
    driver->set_tracking(true);
    REQUIRE(driver->get_tracking());
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    CHECK(wait_for_goto_dispatch(mount));
    driver->set_connected(false);
}

// :GLS reports a GOTO (2) in place of tracking, and the Tracking getter reads it as off: a slew then is still a
// slew with Tracking on, so the guard must accept it. Guiding (3) and a meridian flip (4) read as on since #2186
// and are not refused either. A commanded Tracking=false and a stopped mount at home (7) are refused.
TEST_CASE("iOptron Telescope Driver - a slew while the mount reports motion is not refused for Tracking",
          "[ioptron][telescope][unit][fake][tracking-guard]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    REQUIRE(driver->get_tracking());

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);
    age_past_connect_grace(clock);          // the poll samples the slewing status
    REQUIRE_FALSE(driver->get_tracking());  // the getter reads the slewing status as Tracking off
    CHECK(driver->get_slewing());

    const auto wait_for_gotos = [&](int n) {
        const auto dispatch_by = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (mount.count(":MS1#") < n && std::chrono::steady_clock::now() < dispatch_by) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return mount.count(":MS1#");
    };
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(13.0, 25.0));  // retarget of the GOTO in flight
    CHECK(wait_for_gotos(2) == 2);

    // Guiding (3) and a meridian flip (4) read as Tracking on (issue #2186), and are not refused either.
    int gotos = 2;
    for (const int status : {3, 4}) {
        INFO("system status " << status);
        mount.set_system_status(status);
        advance_polling(clock, std::chrono::seconds(2));  // the poll samples it
        REQUIRE(driver->get_tracking());
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(13.0, 25.0));
        ++gotos;
        CHECK(wait_for_gotos(gotos) == gotos);
    }

    // A commanded Tracking=false is off while the status still reads slewing.
    driver->set_tracking(false);
    require_alpaca_error([&]() { driver->slew_to_coordinates_async(14.0, 25.0); },
                         alpacacore::AlpacaError::InvalidOperation);

    // Stopped at home is off: refused, with nothing more sent.
    mount.set_system_status(7);
    advance_polling(clock, std::chrono::seconds(3));  // past the 2 s Tracking read-back window, the poll samples 7
    require_alpaca_error([&]() { driver->slew_to_coordinates_async(14.0, 25.0); },
                         alpacacore::AlpacaError::InvalidOperation);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    CHECK(mount.count(":MS1#") == gotos);
    driver->set_connected(false);
}

// Issue #2186: the HAE29C reports system status 3 (auto-guiding) for the whole of a pulse, and 4 while it flips the
// meridian. Both are tracking with a correction on top (ASCOM: a pulse guide is a correction to sidereal tracking,
// and IsPulseGuiding reports the pulse itself), so Tracking must not read off during them; a client watching
// Tracking saw eleven false "tracking lost" faults in 50 minutes of guiding. A GOTO (2) and a stopped mount (0, 7)
// still read as off.
TEST_CASE("iOptron Telescope Driver - Tracking stays true while the mount reports guiding or a meridian flip",
          "[ioptron][telescope][unit][fake][pulseguide][tracking-guard]") {
    alpacacore::test::FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_pulse_reports_guiding(true);
    alpacacore::test::FakeTaskClock clock;
    // With a site, so the Alt/Az refusal below is the Tracking one, not the missing-site one (decision 0019).
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(
        0, loopback_endpoint(mount.port()), -33.856784, 151.215297, std::nullopt, false, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    wait_for_ioptron_connect_parked(clock);
    age_past_connect_grace(clock);
    REQUIRE(driver->get_tracking());

    // A 3 s pulse: the firmware reports guiding from the ":Z" command on, and the next status read sees it.
    driver->pulse_guide(0, 3000);
    REQUIRE(driver->get_is_pulse_guiding());
    advance_polling(clock, std::chrono::seconds(2));  // inside the pulse: the poll samples guiding
    CHECK(mount.count(":Z") == 1);  // the one pulse command, whichever axis letter the direction maps to
    CHECK(driver->get_tracking());
    CHECK(driver->get_is_pulse_guiding());
    CHECK_FALSE(driver->get_slewing());

    // The Alt/Az guard (#1377) reads the same value, so an Alt/Az slew is refused for Tracking while the mount
    // reports guiding, under its own name, with nothing sent.
    try {
        driver->slew_to_alt_az_async(30.0, 90.0);
        FAIL("the Alt/Az slew was not refused while the mount reports guiding");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::InvalidOperation);
        CHECK(std::string(e.what()) == "SlewToAltAzAsync is not allowed while Tracking is true");
    }
    CHECK(mount.count(":MS1#") == 0);

    // Each status digit on its own, through the poll's next ":GLS" read.
    const auto tracking_with_status = [&](int status) {
        INFO("system status " << status);
        mount.set_system_status(status);
        advance_polling(clock, std::chrono::seconds(2));  // the poll samples it
        return driver->get_tracking();
    };
    CHECK(tracking_with_status(4));
    CHECK(tracking_with_status(3));
    CHECK(tracking_with_status(5));
    CHECK(tracking_with_status(1));
    CHECK_FALSE(tracking_with_status(2));
    CHECK_FALSE(tracking_with_status(0));
    CHECK_FALSE(tracking_with_status(7));
    driver->set_connected(false);
}

TEST_CASE("iOptron Telescope Driver - HAE16 EQ (0012) GOTO settle is closed by the pulse-guide trim",
          "[ioptron][telescope][unit][fake]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/12.0);
    REQUIRE(mount.ok());
    // At 75% of sidereal the 12 arcsec trim takes 1063 ms; a missing or unusably low rate falls back to 50%.
    const auto rate = GENERATE(std::string("7570#"), std::string("0#"), std::string("0570#"));
    CAPTURE(rate);
    mount.set_guide_rate_reply(rate);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(3, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_name() == "iOptron HAE16 EQ");
    CHECK(driver->get_unique_id() == "iOptron_0012_3");

    REQUIRE(slew_and_settle(*driver, clock, mount));

    // One westward (RA-) trim pulse closed the 12 arcsec east residual;
    // the fake then reports the target exactly, so no further trims.
    CHECK(mount.count(":ZQ") == 1);
    CHECK(mount.count(rate == "7570#" ? ":ZQ01063#" : ":ZQ01595#") == 1);
    CHECK(mount.count(":ZS") == 0);
    CHECK(std::abs(driver->get_right_ascension() - 12.0) * 15.0 * 3600.0 < 1.0);

    // A disconnect right after a fresh GOTO must not leak the 2 s Slewing
    // override into the next connection (PR #228 review).
    driver->slew_to_coordinates_async(13.0, 20.0);
    driver->set_connected(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(driver->get_slewing());

    driver->set_connected(false);
}

TEST_CASE("iOptron lands an on-target GOTO when its optional settle trim cannot be sent on a healthy link",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/12.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    alpacacore::test::SendFaultGuard<alpacacore::vendor::ioptron::iOptronProtocolWrapper> fault(
        EHOSTUNREACH, [](const std::string& command) { return command.starts_with(":ZQ"); });
    fault.arm();
    REQUIRE(slew_and_settle(*driver, clock, mount));
    CHECK(fault.failed() == 1);
    CHECK(mount.count(":ZQ") == 0);
    CHECK(mount.count(":MS1#") == 1);
    CHECK(driver->get_connected());
    CHECK(std::abs(driver->get_right_ascension() - 12.0) * 15.0 * 3600.0 == Catch::Approx(12.0).margin(0.02));
    driver->set_connected(false);
}

TEST_CASE("iOptron Park reads the current parked status before sending a park", "[ioptron][telescope][park][fake]") {
    alpacacore::test::FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    mount.set_system_status(6);
    const auto parks = mount.count(":MP1#");
    CHECK_NOTHROW(driver->park());
    CHECK(mount.count(":MP1#") == parks);
    mount.set_system_status(0);
    CHECK_NOTHROW(driver->park());
    CHECK(mount.count(":MP1#") == parks + 1);
    driver->set_connected(false);
}

TEST_CASE("iOptron GOTO trims across zero right ascension in both directions", "[ioptron][telescope][goto][fake]") {
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(
        0, loopback_endpoint(mount.port()), std::nullopt, std::nullopt, std::nullopt, false, clock);
    driver->set_connected(true);
    const bool west = GENERATE(false, true);
    const double target = west ? 23.9999 : 0.0001;
    driver->slew_to_coordinates_async(target, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    // A 10.8 arcsec residual on the opposite side of zero is a small trim on the sky.
    mount.set_position(west ? 0.0001 : 23.9999, 20.0);
    advance_polling(clock, std::chrono::seconds(6));
    CHECK(mount.count(west ? ":ZQ" : ":ZS") == 1);
    CHECK(mount.count(west ? ":ZS" : ":ZQ") == 0);
    driver->set_connected(false);
}

TEST_CASE("iOptron Telescope Driver - HEM27 (0025) GOTO settle is left to the firmware (no trim)",
          "[ioptron][telescope][unit][fake]") {
    alpacacore::test::FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/12.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_name() == "iOptron HEM27");

    REQUIRE(slew_and_settle(*driver, clock, mount));

    // Not a gated model: the residual is reported as-is and no pulse is sent.
    CHECK(mount.count(":ZQ") == 0);
    CHECK(mount.count(":ZS") == 0);
    CHECK(std::abs(driver->get_right_ascension() - 12.0) * 15.0 * 3600.0 > 10.0);

    driver->set_connected(false);
}
// open-astro#346, the shape #304 fixed on the Sky-Watcher driver: ASCOM treats
// TargetRightAscension and TargetDeclination as independent properties, each
// throwing InvalidOperation until that property itself has been written. One shared
// flag let a write to either unlock both, so a client reading the target it
// did not set got a default 0 rather than an error -- which ConformU reports as
// "Read before write should generate an error and didn't".
TEST_CASE("iOptron Telescope Driver - the two target properties are independent", "[ioptron][telescope][unit][fake]") {
    // Over the fake mount rather than disconnected: this driver's target
    // setters write the value to the mount (:SRA / :Sd), so they need a live
    // connection -- the four sibling drivers only store it.
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // Neither written yet: both refuse.
    require_alpaca_error([&]() { (void)driver->get_target_right_ascension(); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::InvalidOperation);

    // RA alone unlocks RA alone. This is the assertion that fails on one
    // shared flag: Dec used to read back 0.0 here.
    driver->set_target_right_ascension(7.25);
    CHECK(driver->get_target_right_ascension() == 7.25);
    require_alpaca_error([&]() { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::InvalidOperation);

    // SlewToTarget, SlewToTargetAsync and SyncToTarget still need BOTH halves:
    // a half-set pair must refuse rather than slew to a default Dec.
    require_alpaca_error([&]() { driver->slew_to_target(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { driver->slew_to_target_async(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { driver->sync_to_target(); }, alpacacore::AlpacaError::InvalidOperation);

    // Once Dec is written too, both read back.
    driver->set_target_declination(-30.25);
    CHECK(driver->get_target_right_ascension() == 7.25);
    CHECK(driver->get_target_declination() == -30.25);

    // A reconnect clears both, so the next session starts from "unset" the
    // same way -- the connect/disconnect resets write the pair, not one half.
    driver->set_connected(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    require_alpaca_error([&]() { (void)driver->get_target_right_ascension(); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::InvalidOperation);

    driver->set_connected(false);
}

// open-astro#728: the fault latch counted every failed read over the whole
// session, so three transient failures spread over a night latched it, and the
// latch then refused AbortSlew too. Since #2491 the latch is the poll's: three failed polls in a row latch it, a good
// poll clears it, and a command's failed read counts for nothing (SyncToCoordinates is the probe of that: it forces a
// fresh :GEP position read on every call). The cases tick the poll on a FakeTaskClock, one period at a time.
namespace {

constexpr const char* kReadFailure = "Failed to refresh mount position";
constexpr const char* kLatched = "communications compromised";

// The DriverException message of one forced position read, or "" on success. It syncs to the fake's power-up
// position (RA 0, Dec 0), so the Sync bound (#2764) never refuses it.
std::string sync_failure(alpacacore::TelescopeDriver& driver) {
    try {
        driver.sync_to_coordinates(0.0, 0.0);
        return "";
    } catch (const alpacacore::AlpacaException& ex) {
        REQUIRE(ex.error_code() == alpacacore::AlpacaError::DriverException);
        return ex.what();
    }
}

bool contains(const std::string& text, std::string_view part) { return text.find(part) != std::string::npos; }

// `n` poll periods on the task clock: exactly `n` poll cycles run and finish.
void poll_ticks(alpacacore::test::FakeTaskClock& clock, int n) {
    for (int i = 0; i < n; ++i) advance_polling(clock, std::chrono::milliseconds(250));
}

// One poll period on the task clock, repeated until the poll's :GLS# read reaches the fake: the observable proof that
// a poll cycle ran. wait_for_ioptron_connect_parked() counts waiters, not the poll, so a case that has another body
// parked on the clock (an async GOTO's) can step before the poll has parked, and that tick is lost to it.
void poll_tick_until_read(alpacacore::test::FakeTaskClock& clock, alpacacore::test::FakeIoptronMount& mount) {
    const int before = mount.count(":GLS#");
    for (int attempt = 0; attempt < 100; ++attempt) {
        poll_ticks(clock, 1);
        if (mount.count(":GLS#") > before) return;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));  // real time: the poll thread has yet to park
    }
    FAIL("no poll cycle read :GLS# in 100 poll periods");
}

// Latches the fault (#728, decision 0009 rule 1) the way the poll does: three polls whose reads fail in a row. The one
// place a case latches, so a driver that latches on something else changes it here.
void latch_by_polls(alpacacore::TelescopeDriver& driver, alpacacore::test::FakeTaskClock& clock,
                    alpacacore::test::FakeIoptronMount& mount) {
    // Most callers latch right after the connect: a tick taken before the poll parks is lost, and two failed reads
    // do not latch.
    alpacacore::test::wait_for_ioptron_connect_parked(clock);
    mount.set_fail_reads(true);
    for (int i = 0; i < 3; ++i) poll_tick_until_read(clock, mount);
    REQUIRE_FALSE(driver.get_link_fault().empty());
    REQUIRE(contains(sync_failure(driver), kLatched));
}

}  // namespace

TEST_CASE("iOptron Telescope Driver - failures separated by a successful poll never latch (#728)",
          "[ioptron][telescope][unit][fake][fault]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    mount.set_fail_reads(true);
    poll_ticks(clock, 2);
    mount.set_fail_reads(false);
    poll_ticks(clock, 1);
    CHECK(driver->get_link_fault().empty());

    // Two more failures: four in the session, never three in a row.
    mount.set_fail_reads(true);
    poll_ticks(clock, 2);
    mount.set_fail_reads(false);
    poll_ticks(clock, 1);
    CHECK(driver->get_link_fault().empty());
    CHECK(sync_failure(*driver).empty());
    CHECK_NOTHROW(driver->get_right_ascension());

    driver->set_connected(false);
}

// A command's own read is not the poll's: a failed SyncToCoordinates is a DriverException for that call and nothing
// more, however many fail in a row (the latch is the poll's alone, #2491 rule 6).
TEST_CASE("iOptron Telescope Driver - failed command reads never latch the fault (#2491)",
          "[ioptron][telescope][unit][fake][fault]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    mount.set_fail_reads(true);
    for (int i = 0; i < 5; ++i) {
        CHECK(contains(sync_failure(*driver), kReadFailure));
    }
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_connected());
    mount.set_fail_reads(false);
    CHECK(sync_failure(*driver).empty());
    CHECK_NOTHROW(driver->get_right_ascension());

    driver->set_connected(false);
}

TEST_CASE("iOptron Telescope Driver - three consecutive failed polls latch the fault (#728)",
          "[ioptron][telescope][unit][fake][fault]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // An earlier failure followed by a success does not count toward the run.
    mount.set_fail_reads(true);
    poll_ticks(clock, 1);
    mount.set_fail_reads(false);
    poll_ticks(clock, 1);
    CHECK(sync_failure(*driver).empty());

    mount.set_fail_reads(true);
    poll_ticks(clock, 2);
    CHECK(driver->get_link_fault().empty());
    poll_ticks(clock, 1);  // the third in a row latches

    // Latched: members that run the connection check refuse with the same message. The mount answers again here, but
    // a write never probes: the latch holds until the poll's next good read.
    mount.set_fail_reads(false);
    CHECK(contains(sync_failure(*driver), kLatched));
    CHECK_FALSE(driver->get_link_fault().empty());  // surfaced to the management listing
    require_alpaca_error([&]() { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&]() { (void)driver->get_tracking(); }, alpacacore::AlpacaError::DriverException);

    poll_ticks(clock, 1);  // the poll alone clears it
    CHECK(driver->get_link_fault().empty());
    CHECK(sync_failure(*driver).empty());

    driver->set_connected(false);
}

TEST_CASE(
    "iOptron Telescope Driver - AbortSlew sends the stop on a latched fault and the next good poll clears it (#728)",
    "[ioptron][telescope][unit][fake][fault]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    latch_by_polls(*driver, clock, mount);
    CHECK_FALSE(driver->get_link_fault().empty());

    // Reads still fail and the frame says "not slewing": the stop must go out anyway, with no status read in front
    // of it.
    const auto before = mount.commands().size();
    REQUIRE_NOTHROW(driver->abort_slew());
    const auto commands = mount.commands();
    int stops = 0;
    int status_reads = 0;
    for (auto i = before; i < commands.size(); ++i) {
        stops += commands[i] == ":Q#" ? 1 : 0;
        status_reads += commands[i] == ":GLS#" ? 1 : 0;
    }
    CHECK(stops == 1);
    CHECK(status_reads == 0);

    // The sent stop is not a poll: the latch and the management listing's report of it stay until the poll reads again.
    CHECK_FALSE(driver->get_link_fault().empty());
    require_alpaca_error([&]() { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::DriverException);
    mount.set_fail_reads(false);
    poll_ticks(clock, 1);
    CHECK_NOTHROW(driver->get_right_ascension());
    CHECK(sync_failure(*driver).empty());
    CHECK(driver->get_link_fault().empty());

    driver->set_connected(false);
}

TEST_CASE("iOptron Telescope Driver - target getters refuse on a latched fault (#2075)",
          "[ioptron][telescope][unit][fake][fault]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_target_right_ascension(7.25);
    driver->set_target_declination(-30.25);

    latch_by_polls(*driver, clock, mount);

    // Latched: the stored target is not served, the same refusal as the other commanded-state reads.
    for (const auto& read : {std::function<void()>([&] { (void)driver->get_target_right_ascension(); }),
                             std::function<void()>([&] { (void)driver->get_target_declination(); })}) {
        try {
            read();
            FAIL("answered during the fault");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(contains(ex.what(), kLatched));
        }
    }

    // The poll's next good read clears the latch; the stored target is served again. The latched SyncToCoordinates(12,
    // 20) was refused before it stored its coordinates, so the target is the one written before.
    mount.set_fail_reads(false);
    poll_ticks(clock, 1);
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_target_right_ascension() == 7.25);
    CHECK(driver->get_target_declination() == -30.25);

    driver->set_connected(false);
}

TEST_CASE(
    "iOptron Telescope Driver - AbortSlew on a reset connection after a latched fault answers NotConnected (#728)",
    "[ioptron][telescope][unit][fake][fault]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    latch_by_polls(*driver, clock, mount);

    // The link is gone, so the blind :Q# cannot be written: the stop was not sent and AbortSlew must say so. Over TCP
    // the reset is a lost link at once (decision 0009 rule 2a, #2718), so it says NotConnected rather than the
    // latch's DriverException, and every later call answers NotConnected until a reconnect: the latch's refusal of
    // the reads can no longer be told apart from the lost link's, so only the lost-link outcome is asserted.
    mount.reset_link();
    require_alpaca_error([&]() { driver->abort_slew(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&]() { driver->sync_to_coordinates(12.0, 20.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);

    driver->set_connected(false);
}

// ── Decision 0009: a pulled cable loses the link at once (issue #1723) ───────
//
// The serial cases run on the pty fake (PtyIoptronMount) with a FakeTaskClock and no site or time sync on connect,
// so the clock-sync body sends nothing and every driver wait is stepped by advance(). The fault cases run on the TCP
// fake, where a hangup is a lost link at once too (decision 0009 rule 2a, #2718).
namespace {

namespace io = alpacacore::vendor::ioptron;
namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::PtyIoptronMount;

io::ConnectionInfo serial_endpoint(const std::string& path) {
    io::ConnectionInfo info;
    info.type = io::ConnectionType::Serial;
    info.port_path = path;
    return info;
}

std::unique_ptr<alpacacore::TelescopeDriver> link_driver(const io::ConnectionInfo& info,
                                                         alpacacore::util::TaskClock& clock) {
    return io::create_ioptron_telescope_with_site(0, info, std::nullopt, std::nullopt, std::nullopt,
                                                  /*sync_time_on_connect=*/false, clock);
}

std::function<bool(const std::string&)> on_command(std::string prefix) {
    return [prefix = std::move(prefix)](const std::string& cmd) { return cmd.rfind(prefix, 0) == 0; };
}

using alpacacore::test::wait_until;

// Decision 0009 rule 3, and rule 5 while the reason is kept.
void require_lost(alpacacore::TelescopeDriver& driver, std::string_view reason) {
    CHECK_FALSE(driver.get_connected());
    // The loss reads as Connected false before the port is closed, so a caller that saw it from outside waits here.
    CHECK(wait_until([] { return io::iOptronProtocolWrapper::link_holder_for_testing() == nullptr; }));
    CHECK(driver.get_device_state().empty());
    require_alpaca_error([&] { (void)driver.get_right_ascension(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver.get_slewing(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver.get_at_park(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver.get_tracking(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver.get_is_pulse_guiding(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver.abort_slew(); }, AlpacaError::NotConnected);
    CHECK(driver.get_supported_actions().empty());
    CHECK_FALSE(driver.can_action("gps_status"));
    for (const auto action : {"findhomeissensorsearch", "motionsafety"}) {
        CAPTURE(action);
        CHECK_FALSE(driver.can_action(action));
        require_alpaca_error([&] { (void)driver.action(action, ""); }, AlpacaError::NotConnected);
    }
    CHECK(contains(driver.get_link_fault(), reason));
}

}  // namespace

TEST_CASE("iOptron Link - a hangup on a command's reply read loses the link at once",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    mount.unplug_on(on_command(":GEP#"));
    require_alpaca_error([&] { driver->sync_to_coordinates(12.0, 20.0); }, AlpacaError::NotConnected);
    REQUIRE(mount.unplugged());
    require_lost(*driver, "serial link lost (hangup)");
}

TEST_CASE("iOptron Link - EIO on a command write loses the link at once",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    mount.unplug();
    require_alpaca_error([&] { driver->set_tracking(false); }, AlpacaError::NotConnected);
    require_lost(*driver, "serial link lost (write)");
}

TEST_CASE("iOptron Link - EIO on a command write that waits for a reply loses the link at once",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    age_past_connect_grace(clock);
    mount.unplug();
    poll_ticks(clock, 1);  // the poll's next read, a write that waits for its reply, meets the pull
    require_alpaca_error([&] { (void)driver->get_right_ascension(); }, AlpacaError::NotConnected);
    require_lost(*driver, "serial link lost (write)");
}

// Issue #2262: EBADF on the mount's own serial fd is a lost link, as on every serial vendor (the shared
// util::SerialLink verdict). Before #2262 the wrapper said "EBADF is not one": the write failed with DriverException
// and Connected kept reading true over a dead fd.
TEST_CASE("iOptron Link - EBADF on a command write loses the link at once",
          "[ioptron][telescope][unit][fake][link-lost][issue2262]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    const auto before = alpacacore::test::fds_open_on(mount.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(mount.slave_path()));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::make_fd_unwritable(fd));

    require_alpaca_error([&] { driver->set_tracking(false); }, AlpacaError::NotConnected);
    require_lost(*driver, "serial link lost (write): " + alpacacore::util::errno_string(EBADF));
}

TEST_CASE("iOptron Link - a hangup in a Park's ack drain loses the link at once",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // :MP1# is a blind command: its ack is optional, but a hangup while waiting for it is not silence.
    mount.unplug_on(on_command(":MP1#"));
    require_alpaca_error([&] { driver->park(); }, AlpacaError::NotConnected);
    REQUIRE(mount.unplugged());
    require_lost(*driver, "serial link lost (hangup)");
}

TEST_CASE("iOptron Link - a hangup on the park position read after :MP1# loses the link in that Park",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    PtyIoptronMount mount("0036");  // HAE29C: Park reads the park position for its finalizer
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    mount.unplug_on(on_command(":GPC#"));
    require_alpaca_error([&] { driver->park(); }, AlpacaError::NotConnected);
    CHECK(mount.model().count(":MP1#") == 1);
    require_lost(*driver, "serial link lost (hangup)");
}

TEST_CASE("iOptron Link - a hangup in the wedged-park finalizer loses the link instead of serving AtPark",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    PtyIoptronMount mount("0036");  // HAE29C: Park arms the finalizer for a mount that stays "slewing"
    mount.model().set_park_position_reply("00000000000000000#");
    mount.model().set_alt_az(0.0, 0.0);
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);  // a tick taken before the poll parks is lost to it
    REQUIRE_NOTHROW(driver->park());

    mount.model().set_system_status(2);
    mount.model().set_alt_az(4.0, 0.0);
    const int stops_before = mount.model().count(":ST0#");
    poll_ticks(clock, 1);
    CHECK(mount.model().count(":ST0#") == stops_before);
    CHECK(driver->get_slewing());

    // The park slew is over but the firmware still says slewing; the poll's next tick runs the finalizer, whose
    // tracking-off meets the pull. The status the tick read just before it must not be served as AtPark false.
    mount.model().set_alt_az(0.0, 0.0);
    mount.unplug_on(on_command(":ST0#"));
    poll_ticks(clock, 1);
    REQUIRE(mount.unplugged());
    require_alpaca_error([&] { (void)driver->get_at_park(); }, AlpacaError::NotConnected);
    require_lost(*driver, "serial link lost (hangup)");
}

TEST_CASE("iOptron Link - a hangup on the poll's status read loses the link at once",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    age_past_connect_grace(clock);
    mount.unplug_on(on_command(":GLS#"));
    poll_ticks(clock, 1);  // the poll's status read meets the pull, with no client call
    require_alpaca_error([&] { (void)driver->get_slewing(); }, AlpacaError::NotConnected);
    REQUIRE(mount.unplugged());
    require_lost(*driver, "serial link lost (hangup)");
}

TEST_CASE("iOptron Link - a hangup on a site read with a cached site loses the link at once",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    REQUIRE_NOTHROW(driver->get_site_latitude());

    // Past the site cache's 60 s: a failed read would serve the cached site, but not after a pulled cable.
    advance_polling(clock, std::chrono::seconds(61));
    mount.unplug_on(on_command(":GUT#"));
    require_alpaca_error([&] { (void)driver->get_site_latitude(); }, AlpacaError::NotConnected);
    REQUIRE(mount.unplugged());
    require_lost(*driver, "serial link lost (hangup)");
}

TEST_CASE("iOptron Link - a hangup in AbortSlew, Unpark or the poll's Alt/Az read loses the link at once",
          "[ioptron][telescope][unit][fake][link-lost]") {
    struct Pull {
        const char* command;
        std::function<void(alpacacore::TelescopeDriver&)> call;
        bool by_poll;  // the pull is met by the poll's own read, which a tick runs before the call
    };
    const std::vector<Pull> pulls = {
        {":Q#", [](alpacacore::TelescopeDriver& d) { d.abort_slew(); }, false},
        {":MP0#", [](alpacacore::TelescopeDriver& d) { d.unpark(); }, false},
        {":GAC#", [](alpacacore::TelescopeDriver& d) { (void)d.get_altitude(); }, true},
    };
    for (const auto& pull : pulls) {
        INFO(pull.command);
        FakeTaskClock clock;
        PtyIoptronMount mount;
        auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        wait_for_ioptron_connect_parked(clock);
        age_past_connect_grace(clock);
        mount.unplug_on(on_command(pull.command));
        if (pull.by_poll) poll_ticks(clock, 1);
        require_alpaca_error([&] { pull.call(*driver); }, AlpacaError::NotConnected);
        REQUIRE(mount.unplugged());
        require_lost(*driver, "serial link lost (hangup)");
    }
}

TEST_CASE("iOptron Link - a pull mid-slew ends the slew body and loses the link",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    mount.unplug_on(on_command(":MS1#"));
    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_until([&] { return !driver->get_connected(); }));
    // Connected drops before the slew body's thread has closed the port.
    REQUIRE(wait_until([] { return io::iOptronProtocolWrapper::link_holder_for_testing() == nullptr; }));
    require_lost(*driver, "serial link lost (hangup)");
    // The body ended on its own (no hang); Disconnect reaps it and the session ends cleanly.
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("iOptron Link - a pull during the GOTO settle read loses the link, not Slewing false",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;  // HAE16 (0012): Slewing re-measures the RA after a GOTO lands
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_until([&] { return mount.model().count(":MS1#") == 1; }));
    mount.unplug_on(on_command(":GEP#"));
    // Poll Slewing through the 2 s post-dispatch override, as a client does, until the poll's position read meets the
    // pull: the loss is NotConnected, never a Slewing that reads false.
    require_alpaca_error(
        [&] {
            const auto deadline = clock.now() + std::chrono::seconds(20);
            while (driver->get_slewing() && clock.now() < deadline) {
                advance_polling(clock, std::chrono::milliseconds(100));
            }
        },
        AlpacaError::NotConnected);
    REQUIRE(mount.unplugged());
    require_lost(*driver, "serial link lost (hangup)");
}

TEST_CASE("iOptron Link - a pull during a synchronous slew's settle reads fails the slew with NotConnected",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    PtyIoptronMount mount("0025");  // HEM27: no settle trim, so the wait goes on to its position reads
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    mount.unplug_on(on_command(":GEP#"));
    auto slew = std::async(std::launch::async, [&] { driver->slew_to_coordinates(12.0, 20.0); });
    // The wait sleeps on the fake clock on the slew's own thread: step it until the slew returns.
    const auto real_bound = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (slew.wait_for(std::chrono::milliseconds(2)) != std::future_status::ready &&
           std::chrono::steady_clock::now() < real_bound) {
        advance_polling(clock, std::chrono::milliseconds(100));
    }
    REQUIRE(slew.wait_for(std::chrono::seconds(0)) == std::future_status::ready);
    require_alpaca_error([&] { slew.get(); }, AlpacaError::NotConnected);
    require_lost(*driver, "serial link lost (hangup)");
}

TEST_CASE("iOptron Link - a hangup on a pulse-guide's ack drain loses the link at once",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    mount.unplug_on(on_command(":ZS"));
    require_alpaca_error([&] { driver->pulse_guide(2, 500); }, AlpacaError::NotConnected);
    REQUIRE(mount.unplugged());
    require_lost(*driver, "serial link lost (hangup)");
}

TEST_CASE("iOptron Link - a loss during Connect fails it with NotConnected and keeps no reason",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);

    // The connect's position read logs and carries on when it fails; a hangup there must still fail the Connect.
    mount.unplug_on(on_command(":GEP#"));
    require_alpaca_error([&] { driver->set_connected(true); }, AlpacaError::NotConnected);
    REQUIRE(mount.unplugged());
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK_FALSE(io::consume_mount_link_lost_at_for_testing(*driver).has_value());
    CHECK(io::iOptronProtocolWrapper::link_holder_for_testing() == nullptr);
}

TEST_CASE("iOptron Link - the loss reason stays until Disconnect", "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    mount.unplug_on(on_command(":GEP#"));
    require_alpaca_error([&] { driver->sync_to_coordinates(12.0, 20.0); }, AlpacaError::NotConnected);
    advance_polling(clock, std::chrono::seconds(60));
    CHECK(contains(driver->get_link_fault(), "serial link lost (hangup)"));
    driver->set_connected(false);  // the raw flag is still set: the teardown runs (#1289)
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
}

TEST_CASE("iOptron Link - Connect over a lost link reopens without a Disconnect, and nothing relinks on its own",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    auto first = std::make_unique<PtyIoptronMount>();
    alpacacore::test::ReplugPort port(*first);
    auto driver = link_driver(serial_endpoint(port.path.string()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    first->unplug_on(on_command(":GEP#"));
    require_alpaca_error([&] { driver->sync_to_coordinates(12.0, 20.0); }, AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_connected());

    // The mount comes back on the same by-id name. Nothing reopens it until the client connects.
    PtyIoptronMount second;
    port.replug(second);
    advance_polling(clock, std::chrono::seconds(120));
    CHECK_FALSE(driver->get_connected());
    CHECK(second.model().commands().empty());
    CHECK(contains(driver->get_link_fault(), "serial link lost (hangup)"));

    // Connect, with no Disconnect first: Connected stays false until the connect is complete (#910).
    second.model().hold_next_reply(std::chrono::milliseconds(300));
    driver->connect();
    REQUIRE(second.model().wait_until_holding(std::chrono::seconds(5)));
    CHECK_FALSE(driver->get_connected());
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }));
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(second.model().count(":GUT#") >= 1);             // the connect re-ran its reads on the new port
    CHECK_NOTHROW(driver->sync_to_coordinates(0.0, 0.0));  // the fake's power-up position, inside the Sync bound
    driver->set_connected(false);
}

// Decision 0009 rule 3 (#3251): the stamp is set at the loss, a second failure while lost does not move it, and
// the next Connect clears it. Each Connect here gets a fresh mount behind the same path.
// Falsified by: ioptron_telescope_driver.cpp Wire::call LossStamp::~LossStamp delete the
// driver.link_lost_at_.note(driver.clock_.now()) call (no stamp at the loss); the (void)link_lost_at_.consume() call
// in set_connected() (the stamp survives the Connect).
TEST_CASE("iOptron Link - a lost link is stamped once on the task clock and the next Connect clears it",
          "[ioptron][telescope][unit][fake][link-lost]") {
    const auto one = std::chrono::seconds(1);
    FakeTaskClock clock;
    PtyIoptronMount second;
    PtyIoptronMount third;
    auto first = std::make_unique<PtyIoptronMount>();
    alpacacore::test::ReplugPort port(*first);
    auto driver = link_driver(serial_endpoint(port.path.string()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    driver->set_tracking(false);
    CHECK_FALSE(io::consume_mount_link_lost_at_for_testing(*driver).has_value());  // a live link has no stamp

    advance_polling(clock, one);
    const auto lost_at = clock.now();
    first->unplug_on(on_command(":GEP#"));
    require_alpaca_error([&] { driver->sync_to_coordinates(12.0, 20.0); }, AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_connected());
    advance_polling(clock, 10 * one);
    require_alpaca_error([&] { driver->abort_slew(); }, AlpacaError::NotConnected);  // fails again, lost
    CHECK(io::consume_mount_link_lost_at_for_testing(*driver) == lost_at);

    port.replug(second);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    advance_polling(clock, one);
    second.unplug_on(on_command(":GEP#"));
    require_alpaca_error([&] { driver->sync_to_coordinates(12.0, 20.0); }, AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_connected());
    port.replug(third);
    driver->set_connected(true);  // the stamp of the second loss is still held: this Connect consumes it
    REQUIRE(driver->get_connected());
    CHECK_FALSE(io::consume_mount_link_lost_at_for_testing(*driver).has_value());
    driver->set_connected(false);
}

TEST_CASE("iOptron Link - an exchange that starts after link loss does not stamp it",
          "[ioptron][telescope][unit][fake][link-lost]") {
    alpacacore::test::TaskClockWithReadHook clock;
    PtyIoptronMount mount;
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock.inner);

    // After the driver's initial connection check, close the shared wire before Sync can use it.
    bool lost_before_exchange = false;
    clock.on_now = [&] {
        clock.on_now = {};
        io::iOptronProtocolWrapper::link_holder_for_testing()->lose_link("Link went away before the Sync exchange");
        lost_before_exchange = true;
    };
    require_alpaca_error([&] { driver->sync_to_coordinates(0.0, 0.0); }, AlpacaError::NotConnected);
    REQUIRE(lost_before_exchange);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(io::consume_mount_link_lost_at_for_testing(*driver).has_value());
    driver->set_connected(false);
}

TEST_CASE("iOptron Link - a latched fault refuses reads and writes with Connected true",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = link_driver(loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    latch_by_polls(*driver, clock, mount);

    const auto sent = mount.commands().size();
    const auto refused = [&](const std::function<void()>& call) {
        require_alpaca_error(call, AlpacaError::DriverException);
    };
    // Reads.
    refused([&] { (void)driver->get_right_ascension(); });
    refused([&] { (void)driver->get_declination(); });
    refused([&] { (void)driver->get_altitude(); });
    refused([&] { (void)driver->get_azimuth(); });
    refused([&] { (void)driver->get_at_park(); });
    refused([&] { (void)driver->get_at_home(); });
    refused([&] { (void)driver->get_slewing(); });
    refused([&] { (void)driver->get_tracking(); });
    refused([&] { (void)driver->get_tracking_rate(); });
    refused([&] { (void)driver->get_side_of_pier(); });
    refused([&] { (void)driver->get_sidereal_time(); });
    refused([&] { (void)driver->get_site_latitude(); });
    refused([&] { (void)driver->get_utc_date(); });
    refused([&] { (void)driver->get_guide_rate(); });
    refused([&] { (void)driver->get_is_pulse_guiding(); });
    // Writes: slews, park, pulse, sync and the setters.
    refused([&] { driver->slew_to_coordinates(12.0, 20.0); });
    refused([&] { driver->slew_to_coordinates_async(12.0, 20.0); });
    refused([&] { driver->slew_to_alt_az(45.0, 90.0); });
    refused([&] { driver->slew_to_alt_az_async(45.0, 90.0); });
    refused([&] { driver->slew_to_target_async(); });
    refused([&] { driver->sync_to_coordinates(12.0, 20.0); });
    refused([&] { driver->sync_to_target(); });
    refused([&] { driver->park(); });
    refused([&] { driver->unpark(); });
    refused([&] { driver->set_park(); });
    refused([&] { driver->find_home(); });
    refused([&] { driver->pulse_guide(2, 500); });
    refused([&] { driver->move_axis(0, 15.0 / 3600.0); });
    refused([&] { driver->set_tracking(true); });
    refused([&] { driver->set_tracking_rate(0); });
    refused([&] { driver->set_guide_rate({0.002, 0.002}); });
    refused([&] { driver->set_target_right_ascension(12.0); });
    refused([&] { driver->set_target_declination(20.0); });
    refused([&] { driver->set_site_latitude(40.0); });
    refused([&] { driver->set_site_longitude(-75.0); });
    refused([&] { driver->set_utc_date(std::chrono::system_clock::now()); });
    CHECK(driver->get_connected());
    CHECK(contains(driver->get_link_fault(), "state poll"));
    CHECK(mount.commands().size() == sent);  // nothing went to the mount
}

TEST_CASE("iOptron Link - a fault standing past the staleness bound loses the link",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = link_driver(loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    latch_by_polls(*driver, clock, mount);

    // Found by the poll, with no client call: one second short of the bound it is still a fault.
    advance_polling(clock, alpacacore::util::kLinkStalenessBound - std::chrono::seconds(1));
    require_alpaca_error([&] { (void)driver->get_tracking(); }, AlpacaError::DriverException);
    CHECK(driver->get_connected());
    advance_polling(clock, std::chrono::seconds(1));
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_tracking(); }, AlpacaError::NotConnected);
    require_lost(*driver, "stood for 30 s");

    // Connect over the lost link relinks over TCP too. A new fault that stands as long is lost by the poll again,
    // lock-free IsPulseGuiding included: it reads NotConnected once the poll has set the loss.
    mount.set_fail_reads(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    CHECK(driver->get_link_fault().empty());
    latch_by_polls(*driver, clock, mount);
    advance_polling(clock, alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)driver->get_is_pulse_guiding(); }, AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    driver->set_connected(false);
}

// Decision 0009 rule 1: the next good reply clears a latched fault. While latched the poll keeps reading every tick and
// the getters refuse with nothing sent; the poll's first good read clears it, with no client call.
TEST_CASE("iOptron Link - a latched fault clears on the poll's next good read",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = link_driver(loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    latch_by_polls(*driver, clock, mount);
    mount.set_fail_reads(false);  // the mount answers again

    // Until the poll's next tick: refused, nothing sent by the getters.
    const auto sent = mount.commands().size();
    require_alpaca_error([&] { (void)driver->get_right_ascension(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)driver->get_slewing(); }, AlpacaError::DriverException);
    CHECK(mount.commands().size() == sent);

    // The tick reads and the good reply clears the latch.
    const int status_reads = mount.count(":GLS#");
    poll_ticks(clock, 1);
    CHECK(mount.count(":GLS#") == status_reads + 1);  // the one poll read
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK_NOTHROW(driver->get_right_ascension());
    CHECK_NOTHROW(driver->get_is_pulse_guiding());
    CHECK(sync_failure(*driver).empty());  // writes go out again
    driver->set_connected(false);
}

TEST_CASE("iOptron Link - a failed poll keeps the latch and failing polls lose the link at the bound",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = link_driver(loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    latch_by_polls(*driver, clock, mount);  // reads keep failing

    // Each tick reads again (and fails); the getters send nothing of their own.
    for (int step = 1; step <= 5; ++step) {  // at 5, 10, 15, 20 and 25 s
        const int status_reads = mount.count(":GLS#");
        advance_polling(clock, std::chrono::seconds(5));
        CHECK(mount.count(":GLS#") == status_reads + 1);  // one poll read per tick, and the tick skips no more
        require_alpaca_error([&] { (void)driver->get_right_ascension(); }, AlpacaError::DriverException);
        CHECK(driver->get_connected());
        CHECK_FALSE(driver->get_link_fault().empty());
        const auto sent = mount.commands().size();
        require_alpaca_error([&] { (void)driver->get_altitude(); }, AlpacaError::DriverException);
        CHECK(mount.commands().size() == sent);  // a faulted getter refuses; it does not probe
    }
    advance_polling(clock, std::chrono::seconds(4));  // 29 s: still a fault
    require_alpaca_error([&] { (void)driver->get_tracking(); }, AlpacaError::DriverException);
    CHECK(driver->get_connected());
    advance_polling(clock, std::chrono::seconds(1));  // 30 s with no good reply: lost
    require_alpaca_error([&] { (void)driver->get_tracking(); }, AlpacaError::NotConnected);
    require_lost(*driver, "stood for 30 s");
    driver->set_connected(false);
}

TEST_CASE("iOptron Link - writes refuse a latched fault with nothing sent until the poll reads again",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = link_driver(loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    latch_by_polls(*driver, clock, mount);
    mount.set_fail_reads(false);  // the mount answers again, but no write may move it on a faulted link

    const auto sent = mount.commands().size();
    const auto refused = [&](const std::function<void()>& call) {
        require_alpaca_error(call, AlpacaError::DriverException);
    };
    refused([&] { driver->slew_to_coordinates_async(12.0, 20.0); });
    refused([&] { driver->slew_to_alt_az_async(45.0, 90.0); });
    refused([&] { driver->sync_to_coordinates(12.0, 20.0); });
    refused([&] { driver->park(); });
    refused([&] { driver->unpark(); });
    refused([&] { driver->find_home(); });
    refused([&] { driver->pulse_guide(2, 500); });
    refused([&] { driver->move_axis(0, 15.0 / 3600.0); });
    refused([&] { driver->set_tracking(true); });
    refused([&] { driver->set_tracking_rate(0); });
    refused([&] { driver->set_site_latitude(40.0); });
    CHECK(mount.commands().size() == sent);
    CHECK(driver->get_connected());

    poll_ticks(clock, 1);  // the poll's good read clears it
    CHECK_NOTHROW(driver->get_tracking());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

TEST_CASE("iOptron Link - a hangup during a poll read while latched loses the link at once",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    latch_by_polls(*driver, clock, mount.model());

    mount.unplug_on(on_command(":GLS#"));
    poll_ticks(clock, 1);  // the poll's read meets the pull while the fault is latched
    require_alpaca_error([&] { (void)driver->get_at_park(); }, AlpacaError::NotConnected);
    REQUIRE(mount.unplugged());
    require_lost(*driver, "serial link lost (hangup)");
}

// ── The client-clock disagreement warning (#409) ─────────────────────────────

TEST_CASE("iOptron Telescope Driver - a far-off client UTCDate is logged once per connection on a disciplined host",
          "[ioptron][telescope][unit]") {
    // Same contract as the OnStep case: the mount keeps its own clock and
    // UTCDate writes it, so the driver keeps aiming by the client's instant;
    // what it adds is the shared once-per-connection WARN on an
    // NTP-disciplined host. Without this case, deleting this driver's
    // warn_once() call left the suite green (review finding on #471).
    struct ProbeGuard {
        ProbeGuard() {
            alpacacore::util::ClientUtcWarning::set_host_synchronized_probe([] { return true; });
        }
        ~ProbeGuard() { alpacacore::util::ClientUtcWarning::set_host_synchronized_probe(nullptr); }
    } probe_guard;
    std::atomic<int> warns{0};
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn && component == "iOptron" &&
                message.find("Client UTCDate disagrees") != std::string::npos) {
                ++warns;
            }
        });

    // :SUT is sent blind (some mounts never answer it), so the default
    // canned responder is enough.
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, conn);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    const auto far = std::chrono::system_clock::now() + std::chrono::minutes(30);
    driver->set_utc_date(std::chrono::system_clock::now());  // agrees: no line, budget untouched
    CHECK(warns.load() == 0);
    driver->set_utc_date(far);
    CHECK(warns.load() == 1);
    driver->set_utc_date(far + std::chrono::seconds(1));
    CHECK(warns.load() == 1);

    // A reconnect re-arms it.
    driver->set_connected(false);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    driver->set_utc_date(far);
    CHECK(warns.load() == 2);
    driver->set_connected(false);
}

TEST_CASE("iOptron Telescope Driver - UTCDate stays unset until time is established",
          "[ioptron][telescope][unit][utcdate]") {
    alpacacore::test::FakeIoptronMount server("0025", 0.0);
    const auto invalid = GENERATE("+0000xxxxxxxxxxxxx#", "+00009999999999999#", "+00020000000000000#");
    server.set_utc_reply(invalid);  // Site metadata remains readable; UTC payload is invalid.
    REQUIRE(server.ok());
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    // Every query is answered, so the limit is never waited out. A short one makes a busy host send a query again.
    conn.response_timeout_ms = 5000;
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(0, conn, std::nullopt, std::nullopt,
                                                                                  std::nullopt, false, clock);
    for (int session = 0; session < 2; ++session) {
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        REQUIRE_NOTHROW(driver->get_sidereal_time());
        require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
        // One :GUT# per connect: the clock sample and the site metadata share its reply (#1784).
        CHECK(server.count(":GUT") == session + 1);
        driver->set_utc_date(std::chrono::system_clock::time_point{std::chrono::seconds(1800000000)});
        CHECK(driver->get_utc_date() == std::chrono::system_clock::time_point{std::chrono::seconds(1800000000)});
        driver->set_connected(false);
        require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::NotConnected);
    }
}

// Falsified by: treating the reply's digit check as true when the UTC digits are valid but the timezone is malformed.
TEST_CASE("iOptron mount UTC parser rejects a nonnumeric timezone field", "[ioptron][telescope][unit][utcdate]") {
    using alpacacore::vendor::ioptron::iOptronProtocolWrapper;
    const auto j2000 = std::chrono::system_clock::time_point{std::chrono::seconds(946728000)};
    CHECK(iOptronProtocolWrapper::parse_utc_time("+00000000000000000") == j2000);
    CHECK(iOptronProtocolWrapper::parse_utc_time("-18010000000000999") == j2000 + std::chrono::milliseconds(999));
    CHECK_THROWS_WITH(iOptronProtocolWrapper::parse_utc_time("+0x000000000000000"),
                      "Invalid UTC time response from mount");
}

TEST_CASE("iOptron Telescope Driver - connect samples mount UTC before background sync",
          "[ioptron][telescope][unit][utcdate]") {
    const bool sync_time = GENERATE(false, true);
    alpacacore::test::FakeIoptronMount mount("0025", 0.0);
    mount.set_utc_reply("-18010000000000000#");  // UTC J2000, even with nonzero timezone and DST metadata.
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(0, loopback_endpoint(mount.port()),
                                                                                  {}, {}, {}, sync_time, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const auto mount_utc = std::chrono::system_clock::time_point{std::chrono::seconds(946728000)};
    CHECK(driver->get_utc_date() == mount_utc);
    // One :GUT# at connect: the clock sample and the site metadata share its reply (#1784).
    CHECK(mount.count(":GUT") == 1);
    CHECK(mount.count(":SUT") == 0);
    CHECK(driver->get_utc_date() == mount_utc);
    CHECK(mount.count(":GUT") == 1);
    driver->set_connected(false);
}

// #1784: the connect reads :GUT# once and the site cache it primes is the same one two reads gave: the :GLS#
// coordinates, served with no further exchange, and a UTC field the clock sample rejects leaves them usable.
TEST_CASE("iOptron Telescope Driver - the connect's one :GUT# reply also primes the site",
          "[ioptron][telescope][unit][utcdate]") {
    alpacacore::test::FakeIoptronMount mount("0025", 0.0);
    mount.set_gps(0, -33.856784, 151.215297);  // digit 0: the mount's stored site
    const std::string utc_reply = GENERATE(std::string("-18010000000000000#"), std::string("+0000xxxxxxxxxxxxx#"));
    mount.set_utc_reply(utc_reply);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(0, loopback_endpoint(mount.port()),
                                                                                  {}, {}, {}, false, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(mount.count(":GUT") == 1);
    const int gls = mount.count(":GLS");
    CHECK(driver->get_site_latitude() == Catch::Approx(-33.856784).margin(1e-5));
    CHECK(driver->get_site_longitude() == Catch::Approx(151.215297).margin(1e-5));
    CHECK(mount.count(":GLS") == gls);  // served from the cache the connect primed
    CHECK(mount.count(":GUT") == 1);
    driver->set_connected(false);
}

TEST_CASE("iOptron Telescope Driver - connect time sample does not block UTC getters or drop disconnect",
          "[ioptron][telescope][unit][utcdate][getter-stall]") {
    std::atomic<bool> entered{false};
    std::promise<void> release;
    auto released = release.get_future().share();
    alpacacore::test::FakeMountServer server([&](const std::string& command) {
        if (command == ":GUT#" && !entered.exchange(true)) released.wait();
        if (command == ":GUT#") return std::string("+00000000000000000#");
        return alpacacore::test::FakeMountServer::default_responder()(command);
    });
    REQUIRE(server.ok());
    auto conn = loopback_endpoint(server.port());
    conn.response_timeout_ms = 2000;
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(0, conn, {}, {}, {}, false, clock);
    auto connecting = std::async(std::launch::async, [&] { driver->set_connected(true); });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!entered.load() && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
    const bool held = entered.load();
    const bool published = driver->get_connected();
    auto reader = std::async(std::launch::async,
                             [&] { return alpacacore::test::error_code_of([&] { (void)driver->get_utc_date(); }); });
    const auto ready = reader.wait_for(std::chrono::milliseconds(100));
    auto disconnecting = std::async(std::launch::async, [&] { driver->set_connected(false); });
    release.set_value();  // Release every worker before any assertion can abort the case.
    connecting.get();
    disconnecting.get();
    CHECK(held);
    CHECK_FALSE(published);
    CHECK(ready == std::future_status::ready);
    CHECK(reader.get() == alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("iOptron Telescope Driver - configured UTC sync publishes only a successful time write",
          "[ioptron][telescope][unit][utcdate]") {
    const bool fail_write = GENERATE(false, true);
    alpacacore::test::HostClockTrustGuard trusted(true);  // the connect writes the mount clock (#2419)
    alpacacore::test::FakeIoptronMount mount("0025", 0.0);
    mount.set_utc_reply("bad#");
    REQUIRE(mount.ok());
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = mount.port();
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(0, conn, {}, {}, {}, true, clock);
    // The clock-sync body is the case's only reader: the failed write closes the transport on purpose, which a poll
    // that kept reading would latch as a fault.
    alpacacore::vendor::ioptron::set_state_poll_paused_for_testing(*driver, true);
    if (fail_write) {
        alpacacore::vendor::ioptron::seams_for_testing(*driver).clock_sync_body.set([] {
            // A closed transport makes the blind write throw; silence alone is permitted by this protocol.
            alpacacore::vendor::ioptron::iOptronProtocolWrapper::link_holder_for_testing()->disconnect();
        });
    }
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    const auto before = std::chrono::system_clock::now();
    REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(5)));  // the paused poll and the clock-sync body
    clock.advance(std::chrono::milliseconds(250));
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    if (fail_write) {
        // Three commands, each with two cancellable 750 ms retry waits.
        for (int retry = 0; retry < 6; ++retry) {
            REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(5)));
            clock.advance(std::chrono::milliseconds(750));
            REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
        }
        CHECK(mount.count(":SUT") == 0);
        require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
    } else {
        CHECK(mount.count(":SUT") == 1);
        CHECK(driver->get_utc_date() >= before);
        CHECK(driver->get_utc_date() <= std::chrono::system_clock::now());
        const auto commands = mount.commands();
        const auto write = std::find_if(commands.begin(), commands.end(),
                                        [](const auto& command) { return command.rfind(":SUT", 0) == 0; });
        REQUIRE(write != commands.end());
        const auto sent = std::chrono::system_clock::time_point{std::chrono::seconds(946728000)} +
                          std::chrono::milliseconds(std::stoll(write->substr(4)));
        CHECK(driver->get_utc_date() >= sent);
        CHECK(driver->get_utc_date() < sent + std::chrono::milliseconds(1));
    }
    driver->set_connected(false);
}

TEST_CASE("iOptron - UTCDate refuses instants before J2000 without sending SUT",
          "[ioptron][telescope][unit][utcdate][4171]") {
    using namespace std::chrono;
    const auto j2000 = sys_days{year{2000} / January / 1} + hours{12};
    alpacacore::test::FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(0, loopback_endpoint(mount.port()),
                                                                                  {}, {}, {}, false, clock);
    const auto too_early = [&] { driver->set_utc_date(j2000 - milliseconds{1}); };
    require_alpaca_error(too_early, alpacacore::AlpacaError::InvalidValue);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    require_alpaca_error(too_early, alpacacore::AlpacaError::InvalidValue);
    CHECK(mount.count(":SUT") == 0);
    driver->set_utc_date(j2000);
    REQUIRE(wait_until([&] { return mount.count(":SUT0000000000000#") == 1; }));
    CHECK(mount.count(":SUT") == 1);
    driver->set_connected(false);
}

// #1590: the UTCDate readback ages by the driver's TaskClock, not the host's steady clock.
TEST_CASE("iOptron Telescope Driver - the UTCDate readback after a write moves by the advanced TaskClock time",
          "[ioptron][telescope][unit][taskclock]") {
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    alpacacore::test::FakeTaskClock clock;
    // Clock sync off: its body waits on the same clock, so advance() would wake it and it would
    // overwrite the written UTC with the host's.
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(0, conn, std::nullopt, std::nullopt,
                                                                                  std::nullopt, false, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    wait_for_ioptron_connect_parked(clock);
    // This fake answers no poll read, so the 90 s advance would let the poll's tick lose the link (no frame for
    // util::kLinkStalenessBound) in a race with the UTCDate read below. The case is about the readback, not the poll.
    alpacacore::vendor::ioptron::set_state_poll_paused_for_testing(*driver, true);

    const auto written = std::chrono::sys_days{std::chrono::year{2001} / 1 / 1};
    driver->set_utc_date(written);
    CHECK(driver->get_utc_date() == written);
    clock.advance(std::chrono::seconds(90));
    CHECK(driver->get_utc_date() == written + std::chrono::seconds(90));
    clock.advance(std::chrono::milliseconds(250));
    CHECK(driver->get_utc_date() == written + std::chrono::seconds(90) + std::chrono::milliseconds(250));
    driver->set_connected(false);
}

// #627: `x < min || x > max` is false for NaN. The elevation setter is the one
// iOptron setter that validates without a connection, so it is the one that
// stored NaN on a disconnected driver; the others are covered while connected.
TEST_CASE("iOptron Telescope Driver - non-finite site elevation is rejected", "[ioptron][telescope][unit][nonfinite]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()));
    driver->set_connected(true);

    driver->set_site_elevation(120.0);
    require_alpaca_error([&]() { driver->set_site_elevation(std::numeric_limits<double>::quiet_NaN()); },
                         alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_site_elevation() == 120.0);
}

// #627: the guide-rate range check is `fraction < 0 || fraction > 1`, which NaN
// passes, so a NaN rate was stored (and, for iOptron, clamped to NaN and
// written to the mount). The finite check runs before the connection check,
// like every other parameter validation, so a disconnected driver proves it.
TEST_CASE("iOptron Telescope Driver - non-finite guide rate is rejected", "[ioptron][telescope][unit][nonfinite]") {
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, conn);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    require_alpaca_error([&]() { driver->set_guide_rate({nan, 0.004}); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_guide_rate({0.004, nan}); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_guide_rate({inf, 0.004}); }, alpacacore::AlpacaError::InvalidValue);
}

// #2257: an out-of-range guide rate is refused with InvalidValue, never clamped, and nothing reaches the mount.
TEST_CASE("iOptron Telescope Driver - an out-of-range guide rate is refused, not clamped",
          "[ioptron][telescope][unit][fake][guide-rate]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    constexpr double kSidereal = 360.0 / 86164.0905;
    const auto before = driver->get_guide_rate();
    const int writes = mount.count(":RG");
    require_alpaca_error([&]() { driver->set_guide_rate({2.0 * kSidereal, 0.5 * kSidereal}); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_guide_rate({0.5 * kSidereal, 0.05 * kSidereal}); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_guide_rate_right_ascension(0.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(mount.count(":RG") == writes);
    CHECK(driver->get_guide_rate().ra == before.ra);
    CHECK(driver->get_guide_rate().dec == before.dec);

    // Rounding just past a bound is accepted and sent inside it (the wrapper refuses past the bound).
    REQUIRE_NOTHROW(driver->set_guide_rate_right_ascension((0.90 + 5e-10) * kSidereal));
    CHECK(mount.count(":RG") == writes + 1);
    driver->set_connected(false);
}

// Issue #2434: GuideRate is the mount's own rate, read with :AG# once on the connect path, never in the getter
// (decision 0016), and not the 0.5x the driver used to assume.
TEST_CASE("iOptron Telescope Driver - GuideRate reads the mount's rate once at connect",
          "[ioptron][telescope][unit][fake][guide-rate]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_guide_rate_reply("8040#");  // 0.80x RA, 0.40x Dec, set on the hand controller
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    constexpr double kSidereal = 360.0 / 86164.0905;
    CHECK(driver->get_guide_rate().ra == Catch::Approx(0.80 * kSidereal));
    CHECK(driver->get_guide_rate().dec == Catch::Approx(0.40 * kSidereal));
    CHECK(mount.count(":AG#") == 1);  // the reads above sent nothing
    driver->set_connected(false);
}

// Issue #2434: a failed :AG# read at connect leaves the rate unknown; GuideRate raises rather than invent 0.5x, and
// the connect still succeeds.
TEST_CASE("iOptron Telescope Driver - a failed guide rate read at connect leaves GuideRate unknown",
          "[ioptron][telescope][unit][fake][guide-rate]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_guide_rate_reply("");  // the unparseable "0#"
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    require_alpaca_error([&]() { (void)driver->get_guide_rate(); }, alpacacore::AlpacaError::DriverException);
    // A per-axis setter keeps the other axis's rate, so it reads :AG# again; a read that fails again raises, and
    // nothing is sent.
    require_alpaca_error([&]() { driver->set_guide_rate_declination(0.5 * 360.0 / 86164.0905); },
                         alpacacore::AlpacaError::DriverException);
    CHECK(mount.count(":AG#") == 2);
    CHECK(mount.count(":RG") == 0);
    driver->set_connected(false);
}

// Issue #2434: Alpaca reaches the guide rate only through the per-axis setters, so a :AG# read lost at connect must
// not leave GuideRate unwritable for the session: the setter, a command, reads :AG# again and keeps the other axis.
TEST_CASE("iOptron Telescope Driver - a per-axis guide rate write re-reads the rate a failed connect read lost",
          "[ioptron][telescope][unit][fake][guide-rate]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_guide_rate_reply("");  // the connect read fails
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    mount.set_guide_rate_reply("8040#");  // the next read answers

    constexpr double kSidereal = 360.0 / 86164.0905;
    REQUIRE_NOTHROW(driver->set_guide_rate_declination(0.30 * kSidereal));
    CHECK(mount.count(":AG#") == 2);
    CHECK(mount.count(":RG8030#") == 1);  // RA kept at the mount's 0.80x
    CHECK(driver->get_guide_rate().ra == Catch::Approx(0.80 * kSidereal));
    CHECK(driver->get_guide_rate().dec == Catch::Approx(0.30 * kSidereal));
    driver->set_connected(false);
}

// Issue #2434: :RG# carries hundredths of the sidereal rate, so a write reads back the rounded rate that was sent.
TEST_CASE("iOptron Telescope Driver - a guide rate write reads back the rate that was sent",
          "[ioptron][telescope][unit][fake][guide-rate]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    constexpr double kSidereal = 360.0 / 86164.0905;
    driver->set_guide_rate({0.444 * kSidereal, 0.666 * kSidereal});
    CHECK(mount.count(":RG4467#") == 1);
    CHECK(driver->get_guide_rate().ra == Catch::Approx(0.44 * kSidereal));
    CHECK(driver->get_guide_rate().dec == Catch::Approx(0.67 * kSidereal));
    driver->set_connected(false);
}

// Issue #2396 (AB-9): a MoveAxis left running when the link was lost is stopped by the reconnect, whose first
// command is :Q#, never forgotten. The TCP fake loses the link through a fault that stands past the staleness bound.
TEST_CASE("iOptron Link - a reconnect over a lost link stops the motion that was running",
          "[ioptron][telescope][unit][fake][link-lost][goto-safety]") {
    FakeTaskClock clock;
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = link_driver(loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    driver->move_axis(0, driver->get_axis_rate_range(0).first);
    REQUIRE(mount.count(":mw#") + mount.count(":me#") == 1);
    // Three failed polls latch the fault (#728).
    latch_by_polls(*driver, clock, mount);
    advance_polling(clock, alpacacore::util::kLinkStalenessBound);  // the poll finds the fault stale and loses the link
    require_alpaca_error([&] { (void)driver->get_tracking(); }, AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_connected());

    mount.set_fail_reads(false);
    const auto sent = mount.commands().size();
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const auto log = mount.commands();
    REQUIRE(log.size() > sent);
    CHECK(log[sent] == ":Q#");
    driver->set_connected(false);
}

// Issue #2396 (AB-9): the GOTO branch of the relink stop. An async GOTO still slewing when the link was lost is
// stopped by the reconnect's first command, :Q#, as a MoveAxis is.
TEST_CASE("iOptron Link - a reconnect over a lost link stops the GOTO that was running",
          "[ioptron][telescope][unit][fake][link-lost][goto-safety]") {
    FakeTaskClock clock;
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);  // the accepted GOTO reads status 2 (slewing) until it is stopped
    auto driver = link_driver(loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return mount.count(":MS1#") == 1; }));
    REQUIRE(driver->get_slewing());
    latch_by_polls(*driver, clock, mount);
    advance_polling(clock, alpacacore::util::kLinkStalenessBound);  // the poll finds the fault stale and loses the link
    require_alpaca_error([&] { (void)driver->get_tracking(); }, AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_connected());
    REQUIRE(mount.count(":Q#") == 0);

    mount.set_fail_reads(false);
    const auto sent = mount.commands().size();
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const auto log = mount.commands();
    REQUIRE(log.size() > sent);
    CHECK(log[sent] == ":Q#");
    for (int n = 0; n < 12; ++n) advance_polling(clock, std::chrono::milliseconds(250));  // the check verifies it
    driver->set_connected(false);
    // An ordinary later Connect must not replay a stop that the previous session already verified.
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(mount.count(":Q#") == 1);
    driver->set_connected(false);
}

// Issue #2396 (AB-9): when the reconnect's :Q# for a GOTO left running cannot be sent, the Connect fails with that
// reason and the port is closed, never a session that forgot the motion. Serial: the fault stands past the staleness
// bound, then the cable is pulled on the :Q#.
TEST_CASE("iOptron Link - a reconnect whose stop for the running GOTO cannot be sent fails",
          "[ioptron][telescope][unit][fake][link-lost][goto-safety]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;
    mount.model().set_goto_tracks_off(true);  // the accepted GOTO reads status 2 (slewing) until it is stopped
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return mount.model().count(":MS1#") == 1; }));
    REQUIRE(driver->get_slewing());
    latch_by_polls(*driver, clock, mount.model());
    advance_polling(clock, alpacacore::util::kLinkStalenessBound);  // the poll finds the fault stale and loses the link
    require_alpaca_error([&] { (void)driver->get_tracking(); }, AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_connected());
    REQUIRE(mount.model().count(":Q#") == 0);

    mount.model().set_fail_reads(false);
    mount.unplug_on(on_command(":Q#"));
    std::string message;
    try {
        driver->set_connected(true);
    } catch (const alpacacore::AlpacaException& ex) {
        message = ex.what();
    }
    CHECK(contains(message, "the stop for the motion running when the last session ended could not be sent"));
    CHECK(mount.unplugged());
    CHECK(mount.model().count(":Q#") == 1);
    CHECK_FALSE(driver->get_connected());
    CHECK(io::iOptronProtocolWrapper::link_holder_for_testing() == nullptr);  // the port is closed
    driver->set_connected(false);
}

namespace {

// A serial port path the test can re-point: a symlink to one PtyIoptronMount's slave, then to another (a mount
// plugged back in), or to nothing (a node that is gone, so the open fails).
class MovablePort {
public:
    MovablePort() {
        static std::atomic<int> serial{0};
        path_ = std::filesystem::temp_directory_path() /
                ("ioptron-relink-" + std::to_string(::getpid()) + "-" + std::to_string(serial.fetch_add(1)));
        std::filesystem::remove(path_);
    }
    ~MovablePort() {
        std::error_code ec;
        std::filesystem::remove(path_, ec);
    }
    MovablePort(const MovablePort&) = delete;
    MovablePort& operator=(const MovablePort&) = delete;
    void point_at(const std::string& target) {
        std::filesystem::remove(path_);
        std::filesystem::create_symlink(target, path_);
    }
    void point_nowhere() {
        std::filesystem::remove(path_);
        std::filesystem::create_symlink(path_.string() + "-gone", path_);
    }
    std::string path() const { return path_.string(); }

private:
    std::filesystem::path path_;
};

// An async GOTO left slewing (status 2) on `mount`, then a fault that stands past the staleness bound loses the link.
void lose_link_with_goto_running(alpacacore::TelescopeDriver& driver, PtyIoptronMount& mount, FakeTaskClock& clock) {
    driver.slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return mount.model().count(":MS1#") == 1; }));
    REQUIRE(driver.get_slewing());
    latch_by_polls(driver, clock, mount.model());
    advance_polling(clock, alpacacore::util::kLinkStalenessBound);  // the poll finds the fault stale and loses the link
    require_alpaca_error([&] { (void)driver.get_tracking(); }, AlpacaError::NotConnected);
    REQUIRE_FALSE(driver.get_connected());
}

// The first command a fresh mount received after the driver's open (the open itself sends none).
std::string first_command(PtyIoptronMount& mount) {
    const auto log = mount.model().commands();
    return log.empty() ? std::string() : log.front();
}

}  // namespace

// Falsified by: treating a connected mount as down when recording a synchronous Disconnect, or consuming the
// pending Disconnect from a Connect that would otherwise be a no-op.
TEST_CASE("iOptron honors a Disconnect while an asynchronous Connect is held",
          "[ioptron][telescope][unit][fake][connect]") {
    enum class Request { SyncWhileDown, SyncWhileConnected, AsyncWhileConnected };
    const auto request = GENERATE(Request::SyncWhileDown, Request::SyncWhileConnected, Request::AsyncWhileConnected);
    const bool initially_connected = request != Request::SyncWhileDown;
    const bool asynchronous = request == Request::AsyncWhileConnected;
    CAPTURE(initially_connected, asynchronous);
    FakeTaskClock clock;
    PtyIoptronMount mount;
    alpacacore::test::Latch held;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace, [&](auto, std::string_view message) {
        if (message == "run_connection_task: entry connect=true") held.block();
    });
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    if (initially_connected) {
        driver->set_connected(true);
        wait_for_ioptron_connect_parked(clock);
    }
    const auto identity_reads = mount.model().count(":MountInfo#");
    driver->connect();
    REQUIRE(held.wait_entered());
    REQUIRE(driver->get_connecting());
    if (asynchronous) {
        driver->disconnect();
        CHECK(driver->get_connected());
    } else {
        driver->set_connected(false);
        CHECK_FALSE(driver->get_connected());
        CHECK_FALSE(alpacacore::util::is_serial_port_in_use(mount.slave_path()));
    }
    held.release();
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(mount.slave_path()));
    CHECK(mount.model().count(":MountInfo#") == identity_reads);
    if (!initially_connected) {
        CHECK(mount.model().commands().empty());
    }
}

// Falsified by: either connection branch treating a disconnected instance as the current owner of the mount.
TEST_CASE("iOptron - another instance cannot release the connected mount and its seed is available",
          "[ioptron][telescope][unit][fake][connect]") {
    FakeTaskClock clock;
    PtyIoptronMount mount("0012");
    mount.model().set_alt_az(45.0, 180.0);
    const auto endpoint = serial_endpoint(mount.slave_path());
    auto owner = link_driver(endpoint, clock);
    auto other = link_driver(endpoint, clock);
    CHECK(owner->get_unique_id() == "iOptron_0");
    owner->set_connected(true);
    REQUIRE(owner->get_connected());
    wait_for_ioptron_connect_parked(clock);
    CHECK(owner->get_unique_id() == "iOptron_0012_0");
    CHECK(owner->get_altitude() == Catch::Approx(45.0));
    CHECK(owner->get_azimuth() == Catch::Approx(180.0));
    CHECK(mount.model().count(":GAC#") == 1);

    other->set_connected(false);
    CHECK_FALSE(other->get_connected());
    REQUIRE(alpacacore::util::is_serial_port_in_use(mount.slave_path()));
    std::string failure;
    CHECK(alpacacore::test::error_code_of([&] { other->set_connected(true); }, &failure) ==
          AlpacaError::DriverException);
    CHECK(failure.find("Only one iOptron mount") != std::string::npos);
    CHECK_FALSE(other->get_connected());
    CHECK(owner->get_connected());
    CHECK(alpacacore::util::is_serial_port_in_use(mount.slave_path()));
    owner->set_connected(false);
}

TEST_CASE("iOptron refuses a status exchange without the operation lock before writing to the mount",
          "[ioptron][telescope][unit][fake][lock-gate]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    io::set_state_poll_paused_for_testing(*driver, true);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const auto status_reads = mount.model().count(":GLS#");
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { io::read_status_on_calling_thread_for_testing(*driver); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message.find("without the operation lock") != std::string::npos);
    CHECK(mount.model().count(":GLS#") == status_reads);
    // The redundant connect holds the operation lock when it reports the current state. The very same
    // exchange is legal on that thread, so a guard that rejects every call also fails the case.
    {
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info, [&](auto, std::string_view message) {
            if (message == "Already in requested state, returning") {
                io::read_status_on_calling_thread_for_testing(*driver);
            }
        });
        REQUIRE_NOTHROW(driver->set_connected(true));
    }
    CHECK(mount.model().count(":GLS#") == status_reads + 1);
    driver->set_connected(false);
}

TEST_CASE("iOptron teardown releases the mount and warns when its disconnect notification throws",
          "[ioptron][telescope][unit][fake][disconnect]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    int warnings = 0;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info, [&](auto level, std::string_view message) {
        if (message == "Disconnected from mount") {
            throw std::runtime_error("the sink refused the disconnect notification");
        }
        if (level == alpacacore::logging::LogLevel::Warn && message == "Error disconnecting mount during destruction") {
            ++warnings;
        }
    });
    driver.reset();
    CHECK(warnings == 1);
    CHECK(io::iOptronProtocolWrapper::link_holder_for_testing() == nullptr);
}

TEST_CASE("iOptron reconnect stops a GOTO that may have been accepted before the cable was pulled",
          "[ioptron][telescope][unit][fake][goto-reply-relink]") {
    // A GOTO taken as accepted runs the synchronous slew, which waits on a clock this case never steps (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    enum class Pull { Target, Goto, Confirmation };
    Pull pull{};
    SECTION("only the target register was written") { pull = Pull::Target; }
    SECTION("the GOTO reached the mount and its reply was lost") { pull = Pull::Goto; }
    SECTION("the GOTO answered ambiguously and its confirming status was lost") { pull = Pull::Confirmation; }
    for (const bool asynchronous : {false, true}) {
        CAPTURE(asynchronous);
        std::atomic<bool> dispatch_ended{false};
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view message) {
            if (message.find("SlewToCoordinatesAsync dispatch failed") != std::string_view::npos) dispatch_ended = true;
        });
        FakeTaskClock clock;
        MovablePort port;
        PtyIoptronMount first;
        port.point_at(first.slave_path());
        auto driver = link_driver(serial_endpoint(port.path()), clock);
        io::set_state_poll_paused_for_testing(*driver, true);
        driver->set_connected(true);
        first.model().set_goto_reply("x", true);
        first.unplug_on([&](const std::string& command) {
            if (pull == Pull::Target) return command.starts_with(":SRA");
            if (pull == Pull::Goto) return command == ":MS1#";
            return command == ":GLS#" && first.model().count(":MS1#") == 1;
        });
        if (asynchronous) {
            driver->slew_to_coordinates_async(5.5, 20.0);
            REQUIRE(wait_until([&] { return dispatch_ended.load(); }));
        } else {
            REQUIRE_THROWS_AS(driver->slew_to_coordinates(5.5, 20.0), alpacacore::AlpacaException);
        }
        REQUIRE(first.unplugged());
        REQUIRE_FALSE(driver->get_connected());
        CHECK(first.model().count(":MS1#") == (pull == Pull::Target ? 0 : 1));
        PtyIoptronMount replacement;
        port.point_at(replacement.slave_path());
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        if (pull == Pull::Target) {
            CHECK(replacement.model().count(":Q#") == 0);
        } else {
            CHECK(first_command(replacement) == ":Q#");
            CHECK(replacement.model().count(":Q#") == 1);
        }
        driver->set_connected(false);
    }
}

TEST_CASE("iOptron keeps its resolved serial port after the present node refuses terminal configuration",
          "[ioptron][telescope][unit][fake][serial]") {
    alpacacore::test::TempLocationDir store;
    FakeTaskClock clock;
    PtyIoptronMount mount;
    MovablePort port;
    port.point_at(mount.slave_path());
    int scans = 0;
    auto driver = io::create_ioptron_telescope_deferred(
        0,
        [&] {
            ++scans;
            return serial_endpoint(port.path());
        },
        std::nullopt, std::nullopt, std::nullopt, false, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_connected(false);
    port.point_at("/dev/null");
    std::string failure;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &failure) ==
          AlpacaError::DriverException);
    CHECK(contains(failure, port.path()));
    CHECK_FALSE(driver->get_connected());
    CHECK(scans == 1);
    port.point_at(mount.slave_path());
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(scans == 1);
    driver->set_connected(false);
}

// Issue #2396 (AB-9): the relink stop survives a Connect that failed on the :Q# itself. The cable is pulled on the
// first reconnect's :Q#; once the mount is back, the next Connect still sends :Q# first.
TEST_CASE("iOptron Link - a relink stop that could not be sent is sent by the next Connect",
          "[ioptron][telescope][unit][fake][link-lost][goto-safety]") {
    FakeTaskClock clock;
    MovablePort port;
    PtyIoptronMount first;
    first.model().set_goto_tracks_off(true);  // the accepted GOTO reads status 2 (slewing) until it is stopped
    port.point_at(first.slave_path());
    auto driver = link_driver(serial_endpoint(port.path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    lose_link_with_goto_running(*driver, first, clock);

    first.model().set_fail_reads(false);
    first.unplug_on(on_command(":Q#"));
    CHECK_THROWS_AS(driver->set_connected(true), alpacacore::AlpacaException);
    REQUIRE(first.unplugged());
    CHECK_FALSE(driver->get_connected());

    PtyIoptronMount second;  // the mount, plugged back in
    port.point_at(second.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(first_command(second) == ":Q#");
    CHECK(second.model().count(":Q#") == 1);
    driver->set_connected(false);
}

// Decision 0009 rule 4: a Connect over a lost link ends the dead session's bodies before it opens the new one, as a
// Disconnect does. The async GOTO's motion bound watchdog, still waiting for the old GOTO's deadline, is joined and
// does not carry over into the new session.
// Falsified by: ioptron_telescope_driver.cpp:565 set_connected() ending the bodies only on a Disconnect (`connected_`
// read as false in its condition: the old watchdog keeps running after the reconnect).
TEST_CASE("iOptron Link - a Connect over a lost link ends the old GOTO's motion bound watchdog",
          "[ioptron][telescope][unit][fake][link-lost][goto-safety]") {
    FakeTaskClock clock;
    MovablePort port;
    PtyIoptronMount first;
    first.model().set_goto_tracks_off(true);  // the accepted GOTO reads status 2 (slewing) until it is stopped
    port.point_at(first.slave_path());
    auto driver = link_driver(serial_endpoint(port.path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    lose_link_with_goto_running(*driver, first, clock);
    REQUIRE(io::motion_bound_watchdog_running_for_testing(*driver));  // still waiting for the GOTO's deadline

    PtyIoptronMount second;  // the mount, plugged back in
    port.point_at(second.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(io::motion_bound_watchdog_running_for_testing(*driver));
    CHECK(first_command(second) == ":Q#");  // the relink stop
    driver->set_connected(false);
}

// The cable is pulled after the :Q# went out but before the Connect ends, so nothing verified the stop.
TEST_CASE("iOptron Link - a relink stop survives a reconnect that fails after the :Q#",
          "[ioptron][telescope][unit][fake][link-lost][goto-safety]") {
    FakeTaskClock clock;
    MovablePort port;
    PtyIoptronMount first;
    first.model().set_goto_tracks_off(true);
    port.point_at(first.slave_path());
    auto driver = link_driver(serial_endpoint(port.path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    lose_link_with_goto_running(*driver, first, clock);

    first.model().set_fail_reads(false);
    first.unplug_on(on_command(":GUT#"));
    CHECK_THROWS_AS(driver->set_connected(true), alpacacore::AlpacaException);
    REQUIRE(first.unplugged());
    REQUIRE(first.model().count(":Q#") == 1);

    PtyIoptronMount second;
    port.point_at(second.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(first_command(second) == ":Q#");
    driver->set_connected(false);
}

// Issue #2396 (AB-9): the relink stop survives a Connect that failed at the open (the node is gone). The next Connect
// that opens the port sends :Q# first.
TEST_CASE("iOptron Link - a relink stop survives a reconnect that fails at the open",
          "[ioptron][telescope][unit][fake][link-lost][goto-safety]") {
    FakeTaskClock clock;
    MovablePort port;
    PtyIoptronMount first;
    first.model().set_goto_tracks_off(true);
    port.point_at(first.slave_path());
    auto driver = link_driver(serial_endpoint(port.path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    lose_link_with_goto_running(*driver, first, clock);

    port.point_nowhere();
    CHECK_THROWS_AS(driver->set_connected(true), alpacacore::AlpacaException);
    CHECK_FALSE(driver->get_connected());
    CHECK(first.model().count(":Q#") == 0);

    PtyIoptronMount second;
    port.point_at(second.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(first_command(second) == ":Q#");
    CHECK(second.model().count(":Q#") == 1);
    driver->set_connected(false);
}

// Issue #2396 (AB-9), the Disconnect rule: a client Disconnect over a live link leaves no pending stop, so a GOTO the
// client left running is not stopped by a later, unrelated Connect.
TEST_CASE("iOptron Link - a Disconnect over a live link leaves no relink stop for the next Connect",
          "[ioptron][telescope][unit][fake][link-lost][goto-safety]") {
    FakeTaskClock clock;
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);
    auto driver = link_driver(loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return mount.count(":MS1#") == 1; }));
    REQUIRE(driver->get_slewing());

    driver->set_connected(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(mount.count(":Q#") == 0);
    driver->set_connected(false);
}

// A serial hangup during a per-axis setter's :AG# re-read (the connect read failed) is a lost link: NotConnected,
// not "GuideRate is unknown".
TEST_CASE("iOptron Link - a hangup on a guide rate setter's re-read loses the link",
          "[ioptron][telescope][unit][fake][link-lost][guide-rate]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;
    mount.model().set_guide_rate_reply("");  // the connect read fails
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    mount.unplug_on(on_command(":AG#"));
    require_alpaca_error([&] { driver->set_guide_rate_declination(0.5 * 360.0 / 86164.0905); },
                         AlpacaError::NotConnected);
    REQUIRE(mount.unplugged());
    CHECK(mount.model().count(":RG") == 0);
}

// #2257, AGENTS.md: InvalidValue precedes the connection check, so a disconnected driver refuses an out-of-range
// guide rate on every setter path with InvalidValue, not NotConnected.
TEST_CASE("iOptron Telescope Driver - a disconnected driver refuses an out-of-range guide rate with InvalidValue",
          "[ioptron][telescope][unit][guide-rate]") {
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(1));
    REQUIRE_FALSE(driver->get_connected());
    constexpr double kSidereal = 360.0 / 86164.0905;
    require_alpaca_error([&]() { driver->set_guide_rate({0.95 * kSidereal, 0.5 * kSidereal}); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_guide_rate({0.5 * kSidereal, 0.05 * kSidereal}); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_guide_rate_right_ascension(0.95 * kSidereal); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_guide_rate_declination(0.05 * kSidereal); },
                         alpacacore::AlpacaError::InvalidValue);
    // In range, the connection check answers.
    require_alpaca_error([&]() { driver->set_guide_rate_right_ascension(0.5 * kSidereal); },
                         alpacacore::AlpacaError::NotConnected);
}

// #627: the NaN path of iOptron's site latitude and longitude setters, over a
// connected driver. The disconnected range case is in Target Range Validation.
TEST_CASE("iOptron Telescope Driver - non-finite site latitude and longitude are rejected",
          "[ioptron][telescope][unit][nonfinite]") {
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, conn);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    const double nan = std::numeric_limits<double>::quiet_NaN();

    SECTION("SiteLatitude") {
        require_alpaca_error([&]() { driver->set_site_latitude(nan); }, alpacacore::AlpacaError::InvalidValue);
    }
    SECTION("SiteLongitude") {
        require_alpaca_error([&]() { driver->set_site_longitude(nan); }, alpacacore::AlpacaError::InvalidValue);
    }
    driver->set_connected(false);
}

// Issue #995: the mount's serial link is held exclusively while connected and
// released on disconnect. connect() over serial only opens and configures the
// port, so a bare pty stands in for the adapter.
TEST_CASE("iOptron mount serial - the connected port is claimed exclusively and released on disconnect",
          "[ioptron][telescope][unit]") {
    if (geteuid() == 0) {
        SUCCEED("root bypasses TIOCEXCL");
        return;
    }
    alpacacore::test::PtyPair pty("iOptron mount exclusive test");
    alpacacore::vendor::ioptron::iOptronProtocolWrapper protocol;
    alpacacore::vendor::ioptron::ConnectionInfo info;
    info.type = alpacacore::vendor::ioptron::ConnectionType::Serial;
    info.port_path = pty.slave_path();
    REQUIRE(protocol.connect(info));

    errno = 0;
    int fd = open(pty.slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    const int err = errno;
    if (fd >= 0) close(fd);
    CHECK(fd < 0);
    CHECK(err == EBUSY);

    protocol.disconnect();
    fd = open(pty.slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    CHECK(fd >= 0);
    if (fd >= 0) close(fd);
}

// Issue #843: a HAE29C reports system status 2 (slewing) while a long PulseGuide runs, and the guider
// stopped on Slewing == true. Slewing stays false for the pulse window (duration plus the driver's
// settle delay); IsPulseGuiding reports the pulse.
TEST_CASE("iOptron Telescope Driver - Slewing stays false while a PulseGuide runs",
          "[ioptron][telescope][unit][fake][pulseguide]") {
    alpacacore::test::FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    // The firmware already reports "slewing" when the driver first reads the status (the read is cached).
    mount.set_system_status(2);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    driver->pulse_guide(3, 2704);
    CHECK(driver->get_is_pulse_guiding());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("iOptron Telescope Driver - firmware motion with no PulseGuide still reports Slewing",
          "[ioptron][telescope][unit][fake][pulseguide]") {
    alpacacore::test::FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    // The firmware already reports "slewing" when the driver first reads the status (the read is cached).
    mount.set_system_status(2);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    // A slew started from the handset: firmware moving, no driver-initiated motion, no pulse.
    CHECK(driver->get_slewing());

    // A short pulse that has ended (duration plus settle delay) no longer masks the firmware status.
    driver->pulse_guide(3, 50);
    advance_polling(clock, std::chrono::milliseconds(1300));
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(driver->get_slewing());

    // A driver-initiated GOTO started during a pulse keeps Slewing true.
    driver->pulse_guide(3, 9000);
    driver->slew_to_coordinates_async(13.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    CHECK(driver->get_slewing());

    // Past the 2 s Slewing override only the firmware status (still 2) holds Slewing true; the open pulse
    // window must not mask it while the GOTO is in flight.
    advance_polling(clock, std::chrono::milliseconds(7000));
    CHECK(driver->get_is_pulse_guiding());
    CHECK(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("iOptron Telescope Driver - Slewing stays false in the settle window after a PulseGuide",
          "[ioptron][telescope][unit][fake][pulseguide]") {
    alpacacore::test::FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(2);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    // The pulse duration has passed but the driver's 500 ms completion delay has not: the firmware is still
    // reporting the pulse, as a guider reading Slewing right after its pulse sees it.
    driver->pulse_guide(3, 50);
    advance_polling(clock, std::chrono::milliseconds(300));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// Review of #843: Park and FindHome set no slew_in_progress_, so once their 2 s Slewing override ended only
// the firmware status held Slewing true, and a PulseGuide accepted mid-motion masked it.
TEST_CASE("iOptron Telescope Driver - Slewing stays true when a PulseGuide arrives during a park",
          "[ioptron][telescope][unit][fake][pulseguide]") {
    for (const char* model : {"0036", "0040"}) {
        CAPTURE(model);
        alpacacore::test::FakeIoptronMount mount(model, /*landing_ra_error_arcsec=*/0.0);
        REQUIRE(mount.ok());
        mount.set_system_status(2);
        alpacacore::test::FakeTaskClock clock;
        auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        wait_for_ioptron_connect_parked(clock);

        driver->park();
        advance_polling(clock, std::chrono::milliseconds(5500));
        CHECK(driver->get_slewing());
        // Issue #2504: refused while the motion runs, and Slewing still reports it.
        require_alpaca_error([&] { driver->pulse_guide(3, 3000); }, alpacacore::AlpacaError::InvalidOperation);
        CHECK_FALSE(driver->get_is_pulse_guiding());
        CHECK(driver->get_slewing());
        driver->set_connected(false);
    }
}

TEST_CASE("iOptron Telescope Driver - Slewing stays true when a PulseGuide arrives during a FindHome",
          "[ioptron][telescope][unit][fake][pulseguide]") {
    // 0036 runs the :MSH# zero search (issue #2420), 0040 the :MH# go-to-zero.
    for (const char* model : {"0036", "0040"}) {
        CAPTURE(model);
        alpacacore::test::FakeIoptronMount mount(model, /*landing_ra_error_arcsec=*/0.0);
        REQUIRE(mount.ok());
        mount.set_system_status(2);
        alpacacore::test::FakeTaskClock clock;
        auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        wait_for_ioptron_connect_parked(clock);

        driver->find_home();
        advance_polling(clock, std::chrono::milliseconds(5500));
        CHECK(driver->get_slewing());
        // Issue #2504: refused while the motion runs, and Slewing still reports it.
        require_alpaca_error([&] { driver->pulse_guide(3, 3000); }, alpacacore::AlpacaError::InvalidOperation);
        CHECK(driver->get_slewing());
        driver->set_connected(false);
    }
}

// Review of #843: MoveAxis(axis, 0) sends :qR#/:qD#, which stop arrow motion only; the iOptron RS-232 command
// language says other slewing is not affected, so the park keeps moving and must not be masked by a PulseGuide.
// A jog before the stop does not end it either.
TEST_CASE("iOptron Telescope Driver - Slewing stays true for a PulseGuide after MoveAxis during a park",
          "[ioptron][telescope][unit][fake][pulseguide]") {
    alpacacore::test::FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(2);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    driver->park();
    driver->move_axis(0, driver->get_axis_rate_range(0).first);
    driver->move_axis(0, 0.0);
    driver->move_axis(1, 0.0);
    // Issue #2504: refused while the motion runs, and Slewing still reports it.
    require_alpaca_error([&] { driver->pulse_guide(3, 3000); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(driver->get_slewing());
    driver->set_connected(false);
}

// Same for a GOTO: MoveAxis supersedes the dispatch (slew_in_progress_ cleared), but the mount keeps slewing.
TEST_CASE("iOptron Telescope Driver - Slewing stays true for a PulseGuide after MoveAxis rate 0 during a GOTO",
          "[ioptron][telescope][unit][fake][pulseguide]") {
    alpacacore::test::FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(2);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    driver->slew_to_coordinates_async(13.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    driver->move_axis(0, 0.0);
    // Issue #2504: refused while the motion runs, and Slewing still reports it.
    require_alpaca_error([&] { driver->pulse_guide(3, 3000); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(driver->get_slewing());
    driver->set_connected(false);
}

// Review of #843: a client that waits for FindHome through AtHome never reads Slewing until guiding starts.
// The end of the home motion must still be seen, or the next PulseGuide is not masked.
TEST_CASE("iOptron Telescope Driver - Slewing stays false for a PulseGuide after a FindHome seen through AtHome",
          "[ioptron][telescope][unit][fake][pulseguide]") {
    for (const char* model : {"0036", "0040"}) {
        CAPTURE(model);
        alpacacore::test::FakeIoptronMount mount(model, /*landing_ra_error_arcsec=*/0.0);
        REQUIRE(mount.ok());
        mount.set_system_status(2);
        alpacacore::test::FakeTaskClock clock;
        auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
        alpacacore::vendor::ioptron::set_state_poll_paused_for_testing(*driver, false);  // the case reads it itself
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        wait_for_ioptron_connect_parked(clock);
        const auto connected_at = clock.now();

        driver->find_home();
        // A zero search (0036) lands only once a status 2 showed it moving: the poll's next tick sees the search's 2.
        CHECK_FALSE(driver->get_at_home());
        // Past the 2 s Slewing override, with the poll sampling the search's 2 all the way.
        age_past_connect_grace(clock, connected_at);
        mount.set_system_status(7);
        advance_polling(clock, std::chrono::milliseconds(250));  // the poll samples the landing
        CHECK(driver->get_at_home());

        driver->set_tracking(true);
        mount.set_system_status(2);
        driver->pulse_guide(3, 3000);
        advance_polling(clock, std::chrono::milliseconds(1100));
        CHECK(driver->get_is_pulse_guiding());
        CHECK_FALSE(driver->get_slewing());
        driver->set_connected(false);
    }
}

// The firmware can still report its old status for a moment after the home command, so a status read
// inside the 2 s Slewing override must not end the FindHome motion window.
TEST_CASE("iOptron Telescope Driver - Slewing stays true for a PulseGuide during a FindHome read early through AtHome",
          "[ioptron][telescope][unit][fake][pulseguide]") {
    for (const char* model : {"0036", "0040"}) {
        CAPTURE(model);
        alpacacore::test::FakeIoptronMount mount(model, /*landing_ra_error_arcsec=*/0.0);
        REQUIRE(mount.ok());
        mount.set_system_status(1);
        alpacacore::test::FakeTaskClock clock;
        auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        wait_for_ioptron_connect_parked(clock);
        const auto connected_at = clock.now();
        // Past the driver's 30 s post-connect status cache, so the reads below reach the mount.
        age_past_connect_grace(clock, connected_at);

        driver->find_home();
        CHECK_FALSE(driver->get_at_home());  // still the old tracking status
        mount.set_system_status(2);
        advance_polling(clock, std::chrono::milliseconds(5500));
        // Issue #2504: refused while the motion runs, and Slewing still reports it.
        require_alpaca_error([&] { driver->pulse_guide(3, 3000); }, alpacacore::AlpacaError::InvalidOperation);
        CHECK_FALSE(driver->get_is_pulse_guiding());
        CHECK(driver->get_slewing());
        driver->set_connected(false);
    }
}

// A FindHome that lands inside its 2 s Slewing override: the at-home status read then ends the motion window,
// so a PulseGuide sent right after is masked once the override has passed. A :MH# model (CEM40): the HAE29C zero
// search does not end on a status 7 inside its hold (issue #2420, the case after this one).
TEST_CASE("iOptron Telescope Driver - Slewing stays false for a PulseGuide after a quick FindHome",
          "[ioptron][telescope][unit][fake][pulseguide]") {
    alpacacore::test::FakeIoptronMount mount("0040", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    const auto connected_at = clock.now();
    age_past_connect_grace(clock, connected_at);

    driver->find_home();
    const auto home_at = clock.now();
    mount.set_system_status(7);
    advance_polling(clock, std::chrono::milliseconds(250));  // the poll samples the landing, inside the 2 s window
    CHECK(driver->get_at_home());

    driver->set_tracking(true);
    mount.set_system_status(2);
    advance_polling(clock, home_at + std::chrono::seconds(2) - clock.now());
    driver->pulse_guide(3, 3000);
    advance_polling(clock, home_at + std::chrono::milliseconds(5400) - clock.now());  // inside 3 s + the 500 ms delay
    CHECK(driver->get_is_pulse_guiding());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// Issue #2420: the HAE29C zero search starts from a false zero that reads 7, so a status 7 inside its hold is not
// the landing: the motion window stays open and a PulseGuide sent then does not mask Slewing.
TEST_CASE("iOptron Telescope Driver - Slewing stays true for a PulseGuide after a status 7 inside a zero search hold",
          "[ioptron][telescope][unit][fake][pulseguide]") {
    alpacacore::test::FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    const auto connected_at = clock.now();
    // Past the driver's 30 s post-connect status cache, so the reads below reach the mount.
    age_past_connect_grace(clock, connected_at);

    driver->find_home();
    REQUIRE(mount.count(":MSH#") == 1);
    const auto home_at = clock.now();
    mount.set_system_status(7);
    CHECK_FALSE(driver->get_at_home());  // the search has not landed

    mount.set_system_status(2);
    advance_polling(clock, home_at + std::chrono::seconds(2) - clock.now());
    // Issue #2504: refused while the motion runs, and Slewing still reports it.
    require_alpaca_error([&] { driver->pulse_guide(3, 3000); }, alpacacore::AlpacaError::InvalidOperation);
    advance_polling(clock, home_at + std::chrono::milliseconds(5400) - clock.now());  // inside 3 s + the 500 ms delay
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(driver->get_slewing());
    driver->set_connected(false);
}

// ── Decision 0022: the slew and pulse windows are util::HoldWindows on the task clock (issue #1831) ─────────
//
// HEM27 (0025): no GOTO trim, so Slewing past the window is the mount's status alone (1, tracking, unless set).
namespace {

namespace io = alpacacore::vendor::ioptron;
using alpacacore::test::FakeIoptronMount;
using alpacacore::test::FakeTaskClock;

std::unique_ptr<alpacacore::TelescopeDriver> hold_driver(FakeIoptronMount& mount, FakeTaskClock& clock) {
    auto driver = io::create_ioptron_telescope_with_site(0, loopback_endpoint(mount.port()), std::nullopt, std::nullopt,
                                                         std::nullopt,
                                                         /*sync_time_on_connect=*/false, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    return driver;
}

// Holds the async slew body before it takes mutex_ until release() (or destruction), so a case can act in the
// gap between SlewToCoordinatesAsync returning and its :MS1# going out.
struct HeldSlewBody {
    std::promise<void> released;
    std::shared_future<void> gate = released.get_future().share();
    bool done = false;
    std::function<void()> hook() {
        return [gate = gate] { gate.wait(); };
    }
    void release() {
        if (!done) released.set_value();
        done = true;
    }
    ~HeldSlewBody() { release(); }
};

constexpr double kGuideRateDegPerSec = 0.5 * 360.0 / 86164.0905;  // the driver's default guide rate

}  // namespace

// Rule 2: armed before the command goes out. The body has not taken mutex_ yet, so nothing has been sent; Slewing
// is true from the moment the call returns.
TEST_CASE("iOptron hold window - Slewing is true as soon as SlewToCoordinatesAsync returns",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    HeldSlewBody body;  // released before the driver joins its slot
    driver = io::create_ioptron_telescope_with_slew_worker_hook(0, loopback_endpoint(mount.port()), body.hook(),
                                                                std::nullopt, std::nullopt, {}, {}, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    driver->slew_to_coordinates_async(12.0, 20.0);
    CHECK(mount.count(":MS1#") == 0);
    CHECK(driver->get_slewing());
    body.release();
    REQUIRE(wait_for_goto_dispatch(mount));
    CHECK(driver->get_slewing());
    driver->abort_slew();
    driver->set_connected(false);
}

// The Alt/Az form arms the same window in its initiator (the mount is stopped: an Alt/Az slew needs Tracking off).
TEST_CASE("iOptron hold window - Slewing is true as soon as SlewToAltAzAsync returns",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(0);
    FakeTaskClock clock;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    HeldSlewBody body;  // released before the driver joins its slot
    driver = io::create_ioptron_telescope_with_slew_worker_hook(0, loopback_endpoint(mount.port()), body.hook(),
                                                                std::nullopt, std::nullopt, {}, {}, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    driver->slew_to_alt_az_async(45.0, 180.0);
    CHECK(mount.count(":MS1#") == 0);
    CHECK(driver->get_slewing());
    body.release();
    REQUIRE(wait_for_goto_dispatch(mount));
    driver->abort_slew();
    driver->set_connected(false);
}

// Rule 2: the dispatch arms the window again before its :MS1#, so it runs 2 s (kSlewStartGrace) from the GOTO, not from
// an initiator whose body waited for mutex_. The mount, not the window, says when the slew ended (decision 0022): a
// frame the poll sampled inside the window never ends it, so Slewing falls at the first poll after the window closes.
TEST_CASE("iOptron hold window - the GOTO's window runs 2 s from its :MS1#",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    HeldSlewBody body;  // released before the driver joins its slot
    driver = io::create_ioptron_telescope_with_slew_worker_hook(0, loopback_endpoint(mount.port()), body.hook(),
                                                                std::nullopt, std::nullopt, {}, {}, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    driver->slew_to_coordinates_async(12.0, 20.0);
    advance_polling(clock, std::chrono::seconds(4));
    body.release();
    REQUIRE(wait_for_goto_dispatch(mount));
    advance_polling(clock, std::chrono::milliseconds(1900));
    CHECK(driver->get_slewing());
    advance_polling(clock, std::chrono::milliseconds(100));
    CHECK(driver->get_slewing());  // the window has closed, but the frame on hand was sampled inside it
    advance_polling(clock, std::chrono::milliseconds(250));
    CHECK_FALSE(driver->get_slewing());  // the poll after it reads the mount: tracking
    driver->set_connected(false);
}

TEST_CASE("iOptron hold window - AbortSlew inside the hold closes the window",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    REQUIRE(driver->get_slewing());
    const auto stopped = clock.now();
    driver->abort_slew();
    CHECK(alpacacore::test::slewing_ends_verified(*driver, clock));
    CHECK(clock.now() - stopped < std::chrono::seconds(2));  // before the window would have ended
    driver->set_connected(false);
}

TEST_CASE("iOptron hold window - a reconnect inside the hold leaves Slewing false",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    REQUIRE(driver->get_slewing());
    driver->set_connected(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// MoveAxis starts no GOTO: it ends the window of the GOTO it supersedes, and Slewing then follows the axis flags
// and the mount.
TEST_CASE("iOptron hold window - MoveAxis inside a GOTO's hold ends the window",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    REQUIRE(driver->get_slewing());
    driver->move_axis(0, 15.0 / 3600.0);
    CHECK(driver->get_slewing());
    driver->move_axis(0, 0.0);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// Rule 3 (#3898): the window and the pre-motion guard end apart. MoveAxis closes the GOTO's window, but the stopped
// status that follows can still be the firmware's old one: it must not end the GOTO the mount is about to run, or a
// PulseGuide would go out into it and Slewing would read the GOTO's status 2 as the pulse's (#843).
TEST_CASE("iOptron pre-motion guard - an old stopped status after a MoveAxis does not end the GOTO under it (#3898)",
          "[ioptron][telescope][unit][fake][hold-window][pulseguide][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    driver->move_axis(0, 15.0 / 3600.0);
    driver->move_axis(0, 0.0);
    poll_ticks(clock, 2);                // the firmware's old status (1), 500 ms after the GOTO
    CHECK_FALSE(driver->get_slewing());  // a GOTO under a jog follows the status until the mount shows motion
    mount.set_system_status(2);          // now the GOTO shows
    const int pulses = mount.count(":Z");
    require_alpaca_error([&] { driver->pulse_guide(0, 3000); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(mount.count(":Z") == pulses);
    CHECK(driver->get_slewing());

    mount.set_system_status(1);
    poll_ticks(clock, 1);  // it moved, so this stopped status is the landing, 750 ms after the GOTO
    CHECK_FALSE(driver->get_slewing());
    REQUIRE_NOTHROW(driver->pulse_guide(0, 500));
    driver->set_connected(false);
}

// The same for Slewing: a Park or FindHome under a jog runs on, so once the jog has stopped Slewing stays true over the
// old stopped status although MoveAxis closed the window, and falls at the first poll 2 s after the command when the
// mount never moves.
TEST_CASE("iOptron pre-motion guard - Slewing stays true for a Park or FindHome after a MoveAxis (#3898)",
          "[ioptron][telescope][unit][fake][hold-window]") {
    for (const bool park : {true, false}) {
        CAPTURE(park);
        FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
        REQUIRE(mount.ok());
        FakeTaskClock clock;
        auto driver = hold_driver(mount, clock);
        age_past_connect_grace(clock);

        park ? driver->park() : driver->find_home();
        driver->move_axis(0, 15.0 / 3600.0);
        driver->move_axis(0, 0.0);
        CHECK(driver->get_slewing());
        poll_ticks(clock, 7);  // 1.75 s of the old status
        CHECK(driver->get_slewing());
        poll_ticks(clock, 2);
        CHECK_FALSE(driver->get_slewing());
        driver->set_connected(false);
    }
}

// Rule 2 (#3898): every landing closes the window, a :MH# FindHome's too when no status showed it moving. find_home()
// sends nothing to a mount that already reads 7, so a 7 after it is the landing.
TEST_CASE("iOptron pre-motion guard - a FindHome that lands before a poll saw it move ends Slewing at once (#3898)",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->find_home();
    REQUIRE(mount.count(":MH#") == 1);
    mount.set_system_status(7);
    poll_ticks(clock, 1);
    CHECK(driver->get_at_home());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// Rule 2: a failed dispatch clears the window. The link is reset, so the synchronous slew's :SRA# write fails; over
// TCP that is a lost link at once (decision 0009 rule 2a, #2718), so Slewing answers NotConnected: the 2 s window is
// not served over it.
TEST_CASE("iOptron hold window - a synchronous SlewToCoordinates on a reset connection leaves Slewing NotConnected",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    mount.reset_link();
    CHECK_THROWS(driver->slew_to_coordinates(12.0, 20.0));
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_slewing(); }, alpacacore::AlpacaError::NotConnected);
    driver->set_connected(false);
}

// A synchronous slew whose dispatch throws also ends slew_in_progress_. Left true, it would stop the #843 mask: the
// mount's system status 2 during a guide pulse would read as Slewing. The link is reset after the pulse; over TCP that
// is a lost link at once (decision 0009 rule 2a, #2718), so both getters answer NotConnected and neither serves the
// cached status 2 or the pulse window.
TEST_CASE("iOptron hold window - a synchronous slew on a reset connection does not serve a guide pulse",
          "[ioptron][telescope][unit][fake][hold-window][pulseguide]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(2);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    driver->pulse_guide(0, 2000);
    REQUIRE(driver->get_is_pulse_guiding());
    mount.reset_link();
    CHECK_THROWS(driver->slew_to_coordinates(12.0, 20.0));
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_slewing(); }, alpacacore::AlpacaError::NotConnected);
    driver->set_connected(false);
}

// Rule 2: a Park whose :MP1# cannot be written takes its window back. Over TCP the failed write is a lost link at once
// (decision 0009 rule 2a, #2718): Park and Slewing answer NotConnected.
TEST_CASE("iOptron hold window - a Park on a reset connection leaves Slewing NotConnected",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    mount.reset_link();
    require_alpaca_error([&] { driver->park(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_slewing(); }, alpacacore::AlpacaError::NotConnected);
    driver->set_connected(false);
}

// Hold lengths: FindHome and Park kSlewStartGrace (2 s, #3386), Unpark 2 s, each from its command. The mount reports
// tracking and never moves: a FindHome and a Park fail util::kArrivalStatusGrace (3 s) after the first poll past that
// (#3907), an Unpark, which has no motion to land, ends as its window closes.
TEST_CASE("iOptron hold window - FindHome, Park and Unpark hold Slewing for 2 s each",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->find_home();
    REQUIRE(mount.count(":MH#") == 1);
    advance_polling(clock, std::chrono::milliseconds(1900));
    CHECK(driver->get_slewing());
    advance_polling(clock, std::chrono::milliseconds(100));
    CHECK(driver->get_slewing());  // closed, but the frame on hand was sampled inside the window
    advance_polling(clock, std::chrono::milliseconds(250));
    advance_polling(clock, std::chrono::milliseconds(2750));
    CHECK(driver->get_slewing());  // #3907: it stopped, and may still report that it is at home
    advance_polling(clock, std::chrono::milliseconds(250));
    require_alpaca_error([&] { (void)driver->get_slewing(); }, alpacacore::AlpacaError::DriverException);

    driver->park();
    REQUIRE(mount.count(":MP1#") == 1);
    advance_polling(clock, std::chrono::milliseconds(1900));
    CHECK(driver->get_slewing());
    advance_polling(clock, std::chrono::milliseconds(100));
    CHECK(driver->get_slewing());
    advance_polling(clock, std::chrono::milliseconds(250));
    advance_polling(clock, std::chrono::milliseconds(2750));
    CHECK(driver->get_slewing());
    advance_polling(clock, std::chrono::milliseconds(250));
    require_alpaca_error([&] { (void)driver->get_slewing(); }, alpacacore::AlpacaError::DriverException);

    driver->unpark();
    REQUIRE(mount.count(":MP0#") == 1);
    advance_polling(clock, std::chrono::milliseconds(1900));
    CHECK(driver->get_slewing());
    advance_polling(clock, std::chrono::milliseconds(100));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("iOptron PulseGuide and Tracking renew the unpark window while firmware still reports parked",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    mount.set_system_status(6);
    driver->unpark();
    advance_polling(clock, std::chrono::seconds(110));
    REQUIRE_FALSE(driver->get_at_park());
    REQUIRE_NOTHROW(driver->abort_slew());  // The delayed parked flag must not mask a real safety stop.
    REQUIRE(mount.count(":Q#") >= 1);
    REQUIRE(alpacacore::test::slewing_ends_verified(*driver, clock));  // a pulse is refused until then (#4017)
    if (GENERATE(false, true)) {
        REQUIRE_NOTHROW(driver->set_tracking(true));
    } else {
        REQUIRE_NOTHROW(driver->pulse_guide(2, 100));
    }
    mount.set_system_status(6);  // The firmware still echoes its old state after either command.
    advance_polling(clock, std::chrono::seconds(11));
    CHECK_FALSE(driver->get_at_park());
    advance_polling(clock, std::chrono::seconds(110));
    CHECK(driver->get_at_park());
    driver->set_connected(false);
}

// Issue #2562, with the poll (#2491): a Park, FindHome or GOTO right after Connect is followed by the mount's status
// through the poll's next tick, not by the status the driver wrote or read at its start. These cases do not pass the
// 30 s grace the site cache keeps first.
TEST_CASE("iOptron fast cache - a Park right after Connect reads AtPark once the mount reports parked",
          "[ioptron][telescope][unit][fake][fast-cache]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    driver->park();
    REQUIRE(mount.count(":MP1#") == 1);
    mount.set_system_status(6);  // parked
    advance_polling(clock, std::chrono::seconds(1));
    CHECK(driver->get_at_park());
    advance_polling(clock, std::chrono::seconds(5));  // past the Park's 2 s window
    CHECK_FALSE(driver->get_slewing());
    CHECK(driver->get_at_park());
    driver->set_connected(false);
}

TEST_CASE("iOptron fast cache - a FindHome right after Connect reads AtHome once the mount reports home",
          "[ioptron][telescope][unit][fake][fast-cache]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    driver->find_home();
    REQUIRE(mount.count(":MH#") == 1);
    mount.set_system_status(2);  // on its way to zero
    advance_polling(clock, std::chrono::seconds(1));
    CHECK_FALSE(driver->get_at_home());
    mount.set_system_status(7);                       // at zero
    advance_polling(clock, std::chrono::seconds(5));  // past the FindHome's 2 s window
    CHECK(driver->get_at_home());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("iOptron fast cache - a GOTO right after Connect reads Slewing false once the mount lands",
          "[ioptron][telescope][unit][fake][fast-cache]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);  // the accepted GOTO reads status 2 until the case lands it
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    advance_polling(clock, std::chrono::seconds(6));  // past the GOTO's 2 s window
    CHECK(driver->get_slewing());
    mount.set_system_status(1);  // landed, tracking
    advance_polling(clock, std::chrono::seconds(1));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// AbortSlew stops a motion the driver did not start (a handset slew running at Connect): the stop is written through
// the frame at once (a read after it sends nothing), and the poll follows the mount from there.
TEST_CASE("iOptron fast cache - an AbortSlew right after Connect reads Slewing false once the mount stops",
          "[ioptron][telescope][unit][fake][fast-cache]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(2);  // a handset slew
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    driver->abort_slew();
    REQUIRE(mount.count(":Q#") == 1);
    mount.set_system_status(0);  // stopped
    CHECK(alpacacore::test::slewing_ends_verified(*driver, clock));
    advance_polling(clock, std::chrono::seconds(1));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// ── Issue #2420: FindHome on the HAE29C EQ (0036) is the :MSH# zero sensor search ─────────────────────────────
//
// After a power loss the HAE29C reports status 7 (at zero) wherever it points, so FindHome always searches there,
// sends :MSH# blind (the ack is a bare '1' with no '#'), keeps Slewing true and AtHome false until a status 7 past
// its 2 s hold, and stops the mount with a stored error once kZeroSearchTimeout (120 s) passes with no status 7.

TEST_CASE("iOptron zero search - a HAE29C FindHome at a false zero sends :MSH# and returns at once",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);  // the false zero a power loss leaves
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    REQUIRE(driver->get_at_home());

    // The fake acks :MSH# with '1' and no '#', as the firmware does: a reply read would wait out its 5 s timeout
    // and throw (the 1280 of the issue).
    const auto started = std::chrono::steady_clock::now();
    REQUIRE_NOTHROW(driver->find_home());
    CHECK(std::chrono::steady_clock::now() - started < std::chrono::seconds(2));
    CHECK(mount.count(":MSH#") == 1);
    CHECK(mount.count(":MH#") == 0);
    CHECK(driver->get_slewing());
    CHECK_FALSE(driver->get_at_home());
    driver->set_connected(false);
}

TEST_CASE("iOptron zero search - Slewing and AtHome follow the search until a status 7 past its hold",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->find_home();
    advance_polling(clock, std::chrono::milliseconds(1100));  // past the 1 s status cache, inside the 2 s hold
    CHECK_FALSE(driver->get_at_home());                       // the false zero, read before the search moves
    CHECK(driver->get_slewing());

    mount.set_system_status(2);
    advance_polling(clock, std::chrono::milliseconds(4400));  // past the hold
    CHECK(driver->get_slewing());
    CHECK_FALSE(driver->get_at_home());

    mount.set_system_status(0);  // a no-motion status other than 7 does not end the search
    advance_polling(clock, std::chrono::milliseconds(1100));
    CHECK(driver->get_slewing());
    CHECK_FALSE(driver->get_at_home());
    CHECK(mount.count(":MSH#") == 1);  // it moved, so the stop reads as a pause, not as a search that never started

    mount.set_system_status(7);
    advance_polling(clock, std::chrono::milliseconds(1100));
    CHECK_FALSE(driver->get_slewing());
    CHECK(driver->get_at_home());

    // Landed: a later pulse's status 2 is masked again, as after any FindHome.
    driver->set_tracking(true);
    mount.set_system_status(2);
    driver->pulse_guide(3, 3000);
    advance_polling(clock, std::chrono::milliseconds(1100));
    CHECK(driver->get_is_pulse_guiding());
    CHECK_FALSE(driver->get_slewing());
    CHECK(mount.count(":Q#") == 0);
    driver->set_connected(false);
}

TEST_CASE("iOptron zero search - a search with no status 7 in 120 s is stopped and Slewing raises it",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->find_home();
    mount.set_system_status(2);
    advance_polling(clock, std::chrono::seconds(119));
    CHECK(driver->get_slewing());
    CHECK(mount.count(":Q#") == 0);

    advance_polling(clock, std::chrono::milliseconds(1500));
    try {
        (void)driver->get_slewing();
        FAIL("Slewing did not raise the zero search timeout");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(e.what()).find("zero sensor search") != std::string::npos);
    }
    // This read or the bound's own watchdog (issue #2432), whichever came first, sent the one stop.
    CHECK(wait_until([&] { return mount.count(":Q#") == 1; }));
    CHECK_FALSE(driver->get_at_home());
    // Kept until the client acts on it (ASCOM async FAQ): AbortSlew clears it.
    CHECK_THROWS_AS(driver->get_slewing(), alpacacore::AlpacaException);
    driver->abort_slew();
    CHECK_NOTHROW(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("iOptron zero search - a search the mount never starts is sent once more, then stopped",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->find_home();
    REQUIRE(mount.count(":MSH#") == 1);
    // The mount ignored :MSH#: stopped, not at the zero, no motion.
    mount.set_system_status(0);
    advance_polling(clock, std::chrono::milliseconds(5100));  // past the hold and the status cache
    CHECK(driver->get_slewing());                             // this read sends :MSH# once more
    CHECK(mount.count(":MSH#") == 2);
    CHECK(mount.count(":Q#") == 0);
    advance_polling(clock, std::chrono::milliseconds(1100));  // a status read inside the second :MSH#'s own grace
    CHECK_FALSE(driver->get_at_home());
    CHECK(mount.count(":Q#") == 0);
    CHECK(mount.count(":MSH#") == 2);

    advance_polling(clock, std::chrono::milliseconds(4000));  // past the second grace, still status 0
    try {
        (void)driver->get_slewing();
        FAIL("Slewing did not raise a zero search that never started");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(e.what()).find("did not start") != std::string::npos);
    }
    CHECK(wait_until([&] { return mount.count(":Q#") == 1; }));
    CHECK(mount.count(":MSH#") == 2);
    CHECK_FALSE(driver->get_at_home());
    driver->abort_slew();
    CHECK_NOTHROW(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("iOptron zero search - a second :MSH# that starts the search runs it to the zero",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->find_home();
    mount.set_system_status(0);
    advance_polling(clock, std::chrono::milliseconds(5100));
    CHECK(driver->get_slewing());
    REQUIRE(mount.count(":MSH#") == 2);

    mount.set_system_status(2);  // the second :MSH# started the search
    advance_polling(clock, std::chrono::milliseconds(5100));
    CHECK(driver->get_slewing());
    mount.set_system_status(0);  // a pause after motion is not a search that never started
    advance_polling(clock, std::chrono::milliseconds(1100));
    CHECK(driver->get_slewing());
    CHECK(mount.count(":MSH#") == 2);

    mount.set_system_status(7);
    advance_polling(clock, std::chrono::milliseconds(1100));
    CHECK_FALSE(driver->get_slewing());
    CHECK(driver->get_at_home());
    CHECK(mount.count(":Q#") == 0);
    driver->set_connected(false);
}

TEST_CASE("iOptron zero search - a status 0 inside the start grace is a search still starting",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->find_home();
    driver->move_axis(0, 0.0);  // keeps the search but closes the slew hold; the start grace is its own
    mount.set_system_status(0);
    advance_polling(clock, std::chrono::milliseconds(1100));
    CHECK(driver->get_slewing());  // a real read inside the grace: not a search that never started
    CHECK_FALSE(driver->get_at_home());
    CHECK(mount.count(":MSH#") == 1);

    mount.set_system_status(2);  // it started late
    advance_polling(clock, std::chrono::milliseconds(5000));
    CHECK(driver->get_slewing());
    mount.set_system_status(0);
    advance_polling(clock, std::chrono::milliseconds(1100));
    CHECK(driver->get_slewing());
    CHECK(mount.count(":MSH#") == 1);
    CHECK(mount.count(":Q#") == 0);
    driver->set_connected(false);
}

TEST_CASE("iOptron zero search - the start check runs when another getter refreshed the status first",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->find_home();
    mount.set_system_status(0);  // the mount ignored :MSH#
    advance_polling(clock, std::chrono::milliseconds(5100));
    (void)driver->get_tracking();  // a client that reads Tracking first refreshes the shared status
    CHECK(driver->get_slewing());  // the start check still runs: :MSH# once more
    CHECK(mount.count(":MSH#") == 2);

    advance_polling(clock, std::chrono::milliseconds(5100));
    CHECK_FALSE(driver->get_at_park());  // AtPark refreshes it this time
    CHECK_FALSE(driver->get_at_home());  // AtHome runs the check too: the second search never started
    CHECK(wait_until([&] { return mount.count(":Q#") == 1; }));
    CHECK_THROWS_AS(driver->get_slewing(), alpacacore::AlpacaException);
    CHECK(mount.count(":MSH#") == 2);
    driver->set_connected(false);
}

TEST_CASE("iOptron zero search - an initiator's status read does not send :MSH# again",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    // The poll runs the start check, so it is paused: the case is about the commands' own status reads.
    io::set_state_poll_paused_for_testing(*driver, true);
    age_past_connect_grace(clock);

    driver->find_home();
    // The mount ignored :MSH# and tracks; then past the grace, with no poll.
    mount.set_system_status(1);
    advance_polling(clock, std::chrono::seconds(6));

    driver->find_home();  // a second FindHome reads the status (a search is running) and sends one :MSH#
    CHECK(mount.count(":MSH#") == 2);
    CHECK(mount.count(":Q#") == 0);

    mount.set_system_status(1);
    advance_polling(clock, std::chrono::seconds(6));
    REQUIRE_NOTHROW(driver->park());  // its status read must not put a :MSH# ahead of :MP1#
    CHECK(mount.count(":MSH#") == 2);
    CHECK(mount.count(":MP1#") == 1);
    CHECK(mount.count(":Q#") == 0);
    driver->set_connected(false);
}

// The zero search watchdog's thread, recorded through the slot's spawn seam, so a case can step it deterministically.
struct WatchdogThread {
    std::shared_ptr<std::atomic<std::thread::id>> id = std::make_shared<std::atomic<std::thread::id>>();
    void install(alpacacore::TelescopeDriver& driver) {
        io::seams_for_testing(driver).zero_search_watchdog_spawn.set([id = id](std::function<void()> body) {
            std::thread thread(std::move(body));
            id->store(thread.get_id());
            return thread;
        });
    }
};

TEST_CASE("iOptron zero search - a :MSH# ignored at a false zero is not home",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);  // the false zero after a power loss, and the mount never moves
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->find_home();
    for (int i = 0; i < 4; ++i) {
        advance_polling(clock, std::chrono::milliseconds(1000));  // inside the 5 s start grace
    }
    // The poll at the grace sends :MSH# again, with no client read.
    advance_polling(clock, std::chrono::milliseconds(1000));
    CHECK(mount.count(":MSH#") == 2);
    CHECK(mount.count(":Q#") == 0);
    CHECK_FALSE(driver->get_at_home());  // a 7 the mount never left is not a landing
    CHECK(driver->get_slewing());

    for (int i = 0; i < 5; ++i) {
        advance_polling(clock, std::chrono::milliseconds(1000));  // the second search does not start either
    }
    CHECK(mount.count(":Q#") == 1);
    CHECK(mount.count(":MSH#") == 2);
    const std::string message = alpacacore::test::alpaca_error_message([&] { (void)driver->get_slewing(); },
                                                                       alpacacore::AlpacaError::DriverException);
    CHECK(message.find("did not start") != std::string::npos);
    CHECK(message.find("status 7") != std::string::npos);
    CHECK_FALSE(driver->get_at_home());
    driver->abort_slew();

    // The mount still reads the false zero's 7: a reconnect does not move it, so AtHome stays false.
    driver->set_connected(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    // This Connect repeats the stop that no check has verified (#4029), and the check of that stop waits too.
    REQUIRE(clock.wait_for_waiters(alpacacore::test::kIoptronConnectWaiters + 1, std::chrono::seconds(20)));
    age_past_connect_grace(clock);
    CHECK_FALSE(driver->get_at_home());
    // Once the mount leaves the 7 the flag is gone, and a later 7 is the mount's own answer again.
    mount.set_system_status(1);
    advance_polling(clock, std::chrono::milliseconds(1100));
    CHECK_FALSE(driver->get_at_home());
    mount.set_system_status(7);
    advance_polling(clock, std::chrono::milliseconds(1100));
    CHECK(driver->get_at_home());
    driver->set_connected(false);
}

TEST_CASE("iOptron zero search - an AbortSlew before the search moved leaves a false zero not home",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);  // a false zero, and the mount ignores :MSH#
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->find_home();
    driver->abort_slew();  // the client gives up before any status 2
    advance_polling(clock, std::chrono::milliseconds(1100));
    CHECK(alpacacore::test::slewing_ends_verified(*driver, clock));
    CHECK_FALSE(driver->get_at_home());  // the 7 is the false zero the search never left
    driver->set_connected(false);
}

TEST_CASE("iOptron zero search - a command that supersedes an unmoved search leaves a false zero not home",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);  // a false zero, and the mount ignores :MSH#
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->find_home();
    driver->unpark();  // supersedes the search before any status 2
    advance_polling(clock, std::chrono::seconds(3));
    CHECK_FALSE(driver->get_at_home());
    driver->set_connected(false);
}

TEST_CASE("iOptron zero search - a disconnect during an unmoved search leaves a false zero not home",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->find_home();
    driver->set_connected(false);  // before any status 2
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    age_past_connect_grace(clock);
    CHECK_FALSE(driver->get_at_home());
    driver->set_connected(false);
}

TEST_CASE("iOptron zero search - a connect over a link lost during an unmoved search leaves a false zero not home",
          "[ioptron][telescope][unit][fake][hold-window][link-lost]") {
    FakeTaskClock clock;
    auto first = std::make_unique<PtyIoptronMount>("0036");
    first->model().set_system_status(7);
    alpacacore::test::ReplugPort port(*first);
    auto driver = link_driver(serial_endpoint(port.path.string()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    driver->find_home();
    first->unplug_on(on_command(":GEP#"));
    poll_ticks(clock, 1);  // the poll's position read meets the pull
    require_alpaca_error([&] { (void)driver->get_declination(); }, AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_connected());

    PtyIoptronMount second("0036");
    second.model().set_system_status(7);  // still the false zero
    port.replug(second);
    driver->connect();  // no Disconnect first: the connect ends the dead session, search included
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }));
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);  // else the steps below pass before the poll parks and the frame ages out
    age_past_connect_grace(clock);
    CHECK_FALSE(driver->get_at_home());
    driver->set_connected(false);
}

TEST_CASE("iOptron zero search - a motionless 7 is stopped at the bound by the watchdog, not home",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);  // :MSH# ignored at a false zero, and no client reads
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    // The poll's start check would resend :MSH# and stop the search at about 10 s: paused, the watchdog's bound is the
    // only thing that ends it.
    io::set_state_poll_paused_for_testing(*driver, true);
    age_past_connect_grace(clock);
    WatchdogThread watchdog;
    watchdog.install(*driver);

    driver->find_home();
    REQUIRE(clock.wait_for_waiter_thread(watchdog.id->load(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(121));  // the bound's read sees a 7 that never followed motion
    CHECK(wait_until([&] { return mount.count(":Q#") == 1; }));
    io::poll_state_now_for_testing(*driver);  // the paused poll's frame is 121 s old: one tick refreshes it
    CHECK_THROWS_AS(driver->get_slewing(), alpacacore::AlpacaException);
    CHECK_FALSE(driver->get_at_home());
    CHECK(mount.count(":MSH#") == 1);
    driver->set_connected(false);
}

TEST_CASE("iOptron zero search - the poll sees a short search that no client polls, and it lands",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->find_home();
    mount.set_system_status(2);  // a search from the true zero: about a second of motion (HAE29C trace)
    advance_polling(clock, std::chrono::milliseconds(1000));
    mount.set_system_status(7);
    for (int i = 0; i < 5; ++i) {
        advance_polling(clock, std::chrono::milliseconds(1000));
    }
    CHECK(driver->get_at_home());  // the first client read, past the hold: the poll has landed it
    CHECK_FALSE(driver->get_slewing());
    CHECK(mount.count(":MSH#") == 1);
    CHECK(mount.count(":Q#") == 0);
    driver->set_connected(false);
}

TEST_CASE("iOptron zero search - FindHome with no search running sends :MSH# with no status read first",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    CHECK_FALSE(driver->get_at_park());  // the cached status says not parked

    const auto before = mount.commands().size();
    driver->find_home();
    const auto commands = mount.commands();
    const std::vector<std::string> sent(commands.begin() + static_cast<std::ptrdiff_t>(before), commands.end());
    CHECK(sent == std::vector<std::string>{":MSH#"});
    CHECK(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("iOptron zero search - AbortSlew and a reconnect end the search before its bound",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    std::thread::id verifier_thread;
    std::atomic<bool> verified{false};
    auto driver = hold_driver(mount, clock);
    io::seams_for_testing(*driver).stop_verify_spawn.set([&](std::function<void()> body) {
        std::thread thread([&, body = std::move(body)] {
            body();
            verified.store(true);
        });
        verifier_thread = thread.get_id();
        return thread;
    });
    age_past_connect_grace(clock);

    driver->find_home();
    mount.set_system_status(2);  // a running search reads status 2 (HAE29C traces, 2026-11-20)
    advance_polling(clock, std::chrono::seconds(10));
    REQUIRE(driver->get_slewing());
    mount.set_status_on_command(":Q#", 0);
    driver->abort_slew();
    CHECK(mount.count(":Q#") == 1);
    // The 130 s watchdog jump below belongs after the independent stop verifier has finished its actual reads.
    REQUIRE(clock.wait_for_waiter_thread(verifier_thread, std::chrono::seconds(5)));
    REQUIRE(advance_verify_until(clock, [&] { return verified.load(); }, std::chrono::seconds(3)));
    CHECK(mount.count(":Q#") == 1);
    CHECK_FALSE(driver->get_slewing());  // status 0 is the mount's own answer again
    advance_polling(clock, std::chrono::seconds(130));
    CHECK_NOTHROW(driver->get_slewing());
    CHECK(mount.count(":Q#") == 1);

    mount.set_system_status(7);
    driver->find_home();
    REQUIRE(mount.count(":MSH#") == 2);
    mount.set_system_status(0);
    driver->set_connected(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    advance_polling(clock, std::chrono::seconds(130));
    CHECK_NOTHROW(driver->get_slewing());
    CHECK_FALSE(driver->get_slewing());
    CHECK(mount.count(":Q#") == 1);
    driver->set_connected(false);
}

// :qR#/:qD# stop arrow motion only (RS-232 v3.10), so a MoveAxis stop does not end the search or its bound.
TEST_CASE("iOptron zero search - MoveAxis rate 0 keeps the search and its bound",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->find_home();
    mount.set_system_status(2);
    driver->move_axis(0, 0.0);
    mount.set_system_status(0);
    advance_polling(clock, std::chrono::seconds(6));
    CHECK(driver->get_slewing());
    CHECK_FALSE(driver->get_at_home());
    advance_polling(clock, std::chrono::seconds(115));
    CHECK_THROWS_AS(driver->get_slewing(), alpacacore::AlpacaException);
    CHECK(wait_until([&] { return mount.count(":Q#") == 1; }));  // this read or the watchdog (#2432) stopped it
    driver->set_connected(false);
    CHECK(mount.count(":Q#") == 1);
}

TEST_CASE("iOptron zero search - other models keep :MH# and the at-home return",
          "[ioptron][telescope][unit][fake][hold-window]") {
    for (const char* model : {"0025", "0037", "0040"}) {
        CAPTURE(model);
        FakeIoptronMount mount(model, /*landing_ra_error_arcsec=*/0.0);
        REQUIRE(mount.ok());
        mount.set_system_status(7);
        FakeTaskClock clock;
        auto driver = hold_driver(mount, clock);
        age_past_connect_grace(clock);

        driver->find_home();  // already at home: nothing is sent
        CHECK(mount.count(":MH#") == 0);
        CHECK(mount.count(":MSH#") == 0);
        CHECK_FALSE(driver->get_slewing());

        mount.set_system_status(1);
        driver->find_home();
        CHECK(mount.count(":MH#") == 1);
        CHECK(mount.count(":MSH#") == 0);
        driver->set_connected(false);
    }
}

TEST_CASE("iOptron zero search - a parked HAE29C refuses FindHome and sends no search",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(6);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    require_alpaca_error([&] { driver->find_home(); }, alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(mount.count(":MSH#") == 0);
    driver->set_connected(false);
}

// Issue #2432: the bound does not wait for a client to read the status. A client that sends FindHome and never
// polls (or a client that has gone away) still gets the :Q# at 120 s, and Slewing keeps the failure.
TEST_CASE("iOptron zero search - the bound stops a search that no client polls",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    // The watchdog's thread, from the slot's spawn seam: start() spawns it on this thread, inside find_home().
    std::thread::id watchdog_thread;
    io::seams_for_testing(*driver).zero_search_watchdog_spawn.set([&watchdog_thread](std::function<void()> body) {
        std::thread thread(std::move(body));
        watchdog_thread = thread.get_id();
        return thread;
    });

    driver->find_home();
    REQUIRE(mount.count(":MSH#") == 1);
    mount.set_system_status(2);  // still searching, and nobody reads it
    // The body reads the clock, then registers its wait: an advance before that would move its wake past the bound.
    REQUIRE(clock.wait_for_waiter_thread(watchdog_thread, std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(119));
    CHECK(mount.count(":Q#") == 0);

    advance_polling(clock, std::chrono::seconds(2));
    // The stop goes out on the driver's own thread, so the case waits for the fake to record it.
    CHECK(wait_until([&] { return mount.count(":Q#") == 1; }));
    try {
        (void)driver->get_slewing();
        FAIL("Slewing did not raise the zero search timeout");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(e.what()).find("zero sensor search") != std::string::npos);
    }
    CHECK(mount.count(":Q#") == 1);
    driver->set_connected(false);
}

// Issue #2432: a FindHome while an earlier search is past its bound. The bound's stop (the poll's tick or the
// watchdog, whichever got there first) has stopped the old search, then the new :MSH# goes out, and the old failure
// does not outlive the new command.
TEST_CASE("iOptron zero search - a FindHome during an overdue search stops it and starts a new one",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->find_home();
    REQUIRE(mount.count(":MSH#") == 1);
    mount.set_system_status(2);
    advance_polling(clock, std::chrono::seconds(121));  // past the bound, with no client read

    REQUIRE_NOTHROW(driver->find_home());
    CHECK(mount.count(":Q#") == 1);
    REQUIRE(mount.count(":MSH#") == 2);
    const auto commands = mount.commands();
    const auto stop = std::find(commands.begin(), commands.end(), ":Q#");
    const auto second_search =
        std::find(std::next(std::find(commands.begin(), commands.end(), ":MSH#")), commands.end(), ":MSH#");
    CHECK(stop < second_search);

    // The new search runs, with no failure kept from the old one, and has a bound of its own.
    CHECK(driver->get_slewing());
    CHECK_FALSE(driver->get_at_home());
    advance_polling(clock, std::chrono::seconds(119));
    CHECK(driver->get_slewing());
    CHECK(mount.count(":Q#") == 1);
    driver->set_connected(false);
}

// Issue #2432: the slot that holds the bound cannot start (no thread). A zero search with no bound must not run, so
// FindHome stops the mount it has just sent searching and throws, and Slewing keeps the failure.
TEST_CASE("iOptron zero search - a FindHome whose bound cannot start stops the search and throws",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    io::seams_for_testing(*driver).zero_search_watchdog_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });

    const std::string message =
        alpacacore::test::alpaca_error_message([&] { driver->find_home(); }, alpacacore::AlpacaError::DriverException);
    CHECK(message.find("watchdog could not start") != std::string::npos);
    CHECK(message.find("the mount was stopped") != std::string::npos);
    CHECK(mount.count(":MSH#") == 1);
    CHECK(mount.count(":Q#") == 1);
    CHECK_THROWS_AS(driver->get_slewing(), alpacacore::AlpacaException);
    driver->set_connected(false);
}

// Issue #2432: the bound's watchdog is the first to stop an overdue search, and the poll's status read past the bound
// is the backstop. Here the watchdog's thread is held, so the poll's tick is the one that stops the search; the
// watchdog, once released, finds no search left and sends nothing.
TEST_CASE("iOptron zero search - the poll's status read past the bound stops the search while the watchdog is held",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    const bool refuse_worker_lock = GENERATE(false, true);
    std::atomic<bool> reported_refusal{};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view message) {
        if (message.starts_with("Zero search watchdog failed:") && message.find("lock table full") != message.npos) {
            reported_refusal = true;
        }
    });
    auto driver = hold_driver(mount, clock);
    HeldSlewBody watchdog;  // released before the driver joins its slot
    io::seams_for_testing(*driver).zero_search_watchdog_spawn.set(
        [gate = watchdog.gate, refuse_worker_lock](auto body) {
            return std::thread([body = std::move(body), gate, refuse_worker_lock] {
                if (refuse_worker_lock) {
                    // Decision 0016 rule 6 refuses the ninth gate on this thread. The state poll on its own thread
                    // still owns the search bound when its watchdog reports this worker failure.
                    struct HeldGate {
                        std::mutex io;
                        std::mutex state;
                        alpacacore::util::LockGate gate{io, state, "filler"};
                        alpacacore::util::StateLock lock{gate};
                    };
                    std::array<HeldGate, alpacacore::util::kLockGateTableSize> held;
                    body();
                } else {
                    gate.wait();
                    body();
                }
            });
        });
    age_past_connect_grace(clock);

    driver->find_home();
    if (refuse_worker_lock) REQUIRE(wait_until([&] { return reported_refusal.load(); }));
    mount.set_system_status(2);
    advance_polling(clock, std::chrono::seconds(121));
    CHECK(mount.count(":Q#") == 1);  // the poll's tick past the 120 s bound, with no client read
    const std::string message = alpacacore::test::alpaca_error_message([&] { (void)driver->get_slewing(); },
                                                                       alpacacore::AlpacaError::DriverException);
    CHECK(message.find("zero sensor search") != std::string::npos);
    CHECK(mount.count(":Q#") == 1);

    watchdog.release();
    driver->set_connected(false);  // joins the watchdog
    CHECK(mount.count(":Q#") == 1);
}

// The GOTO trim (HAE16 EQ, a 12 arcsec settle) holds Slewing for its pulse plus 500 ms: about 2.1 s at the
// default guide rate, so true at 2.0 s (a frame sampled inside the hold never ends it, and the polls inside it take no
// settle sample). The first poll after it starts the settle pair again (#3449), and the GOTO lands 500 ms later.
// Falsified by: ioptron_telescope_driver.cpp:1737 the trim's hold set to `duration_ms - 500` (the polls after 1.1 s
// settle and land the GOTO before 2.0 s).
TEST_CASE("iOptron hold window - the GOTO trim holds Slewing for its pulse",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/12.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    advance_polling(clock, std::chrono::seconds(5));
    CHECK(driver->get_slewing());  // the first settle sample
    poll_ticks(clock, 2);          // 500 ms on, the second agrees: the trim goes out
    CHECK(driver->get_slewing());
    REQUIRE(mount.count(":ZQ") == 1);
    poll_ticks(clock, 8);  // 2.0 s, one poll at a time
    CHECK(driver->get_slewing());
    advance_polling(clock, std::chrono::milliseconds(450));
    CHECK(driver->get_slewing());  // past the hold: the first sample of the settle after the trim
    poll_ticks(clock, 2);
    CHECK_FALSE(driver->get_slewing());
    CHECK(mount.count(":ZQ") == 1);
    driver->set_connected(false);
}

// Rule 4: a North pulse of 2 s. IsPulseGuiding is true until 2 s plus the 500 ms completion delay of virtual time
// (#2001); RA is held at its last read until 2 s + 0.5 s + 2 s; the first Dec read serves the predicted position.
TEST_CASE("iOptron hold window - a pulse keeps its axis while virtual time has not reached its end",
          "[ioptron][telescope][unit][fake][hold-window][pulseguide]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_position(10.0, 20.0);
    // An unavailable :AG# leaves the public rate unknown but the pulse prediction still uses half sidereal.
    if (GENERATE(false, true)) mount.set_guide_rate_reply("0#");
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    REQUIRE(driver->get_right_ascension() == Catch::Approx(10.0));
    REQUIRE(driver->get_declination() == Catch::Approx(20.0));
    mount.set_position(11.0, 21.0);

    const auto sent = clock.now();
    driver->pulse_guide(0, 2000);
    advance_polling(clock, std::chrono::milliseconds(1100));
    CHECK(driver->get_right_ascension() == Catch::Approx(10.0));                          // held
    CHECK(driver->get_declination() == Catch::Approx(20.0 + 2.0 * kGuideRateDegPerSec));  // predicted, once
    CHECK(driver->get_declination() == Catch::Approx(21.0));                              // then live
    advance_polling(clock, sent + std::chrono::milliseconds(2499) - clock.now());
    CHECK(driver->get_is_pulse_guiding());
    advance_polling(clock, std::chrono::milliseconds(1));
    CHECK_FALSE(driver->get_is_pulse_guiding());
    advance_polling(clock, sent + std::chrono::milliseconds(4499) - clock.now());
    CHECK(driver->get_right_ascension() == Catch::Approx(10.0));
    advance_polling(clock, std::chrono::milliseconds(1));
    CHECK(driver->get_right_ascension() == Catch::Approx(11.0));
    driver->set_connected(false);
}

// Issue #2001: the HAE29C ends its guiding status 70 to 380 ms after a pulse's duration, so IsPulseGuiding falls
// 500 ms after it, not 1 s: a guider waiting on it loses half a second less per correction. Falsified by:
// ioptron_telescope_driver.cpp kPulseGuideCompletionDelay set back to 1000 ms.
TEST_CASE("iOptron Telescope Driver - IsPulseGuiding falls 500 ms after the pulse duration",
          "[ioptron][telescope][unit][fake][pulseguide]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    for (const int duration : {300, 1000, 3000}) {
        INFO("pulse " << duration << " ms");
        const auto sent = clock.now();
        driver->pulse_guide(2, duration);
        advance_polling(clock, sent + std::chrono::milliseconds(duration + 450) - clock.now());
        CHECK(driver->get_is_pulse_guiding());
        advance_polling(clock, sent + std::chrono::milliseconds(duration + 550) - clock.now());
        CHECK_FALSE(driver->get_is_pulse_guiding());
    }
    driver->set_connected(false);
}

// ── Issue #2421: the :Z pulse commands never ack, so PulseGuide waits only a short ack drain ─────────────────
namespace {

// The fastest of three West pulses, in real time: wire time is not on the task clock. Three calls keep one
// scheduler pause on a loaded runner from failing the bound; every pulse through the 300 ms blind drain is slow.
std::chrono::microseconds fastest_pulse(alpacacore::TelescopeDriver& driver) {
    auto fastest = std::chrono::microseconds::max();
    for (int i = 0; i < 3; ++i) {
        fastest = std::min(fastest, alpacacore::test::timed([&] { driver.pulse_guide(3, 56); }));
    }
    return fastest;
}

}  // namespace

// Falsified by: pulse_guide() in ioptron_protocol_wrapper.cpp sending through the public send_command_blind(), whose
// serial ack drain waits 300 ms on a silent line (the HAE29C's :Z), so each pulse takes about 300 ms.
TEST_CASE("iOptron Telescope Driver - PulseGuide returns within 50 ms on a serial mount that sends no ack",
          "[ioptron][telescope][unit][fake][pulseguide][issue2421]") {
    FakeTaskClock clock;
    PtyIoptronMount mount;
    mount.model().set_pulse_acks(false);
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    CHECK(fastest_pulse(*driver) < std::chrono::milliseconds(50));
    CHECK(driver->get_is_pulse_guiding());
    CHECK(wait_until([&] { return mount.model().count(":ZQ00056#") == 3; }));
    driver->set_connected(false);
}

// Falsified by: pulse_guide() sending through the public send_command_blind(), whose network ack drain waits 50 ms
// on a silent socket.
TEST_CASE("iOptron Telescope Driver - PulseGuide returns within 50 ms on a TCP mount that sends no ack",
          "[ioptron][telescope][unit][fake][pulseguide][issue2421]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_pulse_acks(false);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    CHECK(fastest_pulse(*driver) < std::chrono::milliseconds(50));
    CHECK(driver->get_is_pulse_guiding());
    CHECK(wait_until([&] { return mount.count(":ZQ00056#") == 3; }));
    driver->set_connected(false);
}

// Firmware that does ack a pulse: the short drain still reads the '1', so it does not prefix the next reply (TCP has
// no flush before a write). The raw CommandString reply is compared, because the position getters strip a leading
// '1' (strip_status_prefix) and would hide it. A North pulse moves nothing in the fake.
// Falsified by: pulse_guide() skipping the ack drain (a zero wait), which leaves the '1' in front of the :GEP# reply.
TEST_CASE("iOptron Telescope Driver - a pulse ack from firmware that sends one does not shift the next reply",
          "[ioptron][telescope][unit][fake][pulseguide][issue2421]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_position(10.0, 20.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    const std::string before = driver->command_string(":GEP#", true);
    REQUIRE(before.rfind("+", 0) == 0);

    driver->pulse_guide(0, 100);
    REQUIRE(wait_until([&] { return mount.count(":Z") == 1; }));  // the fake sent its ack (:ZE or :ZC by pier side)
    CHECK(driver->command_string(":GEP#", true) == before);
    driver->set_connected(false);
}

// Each pulse holds the axis it does not move and ends the hold a pulse on the other axis set; a zero-length pulse
// ends both holds and IsPulseGuiding.
TEST_CASE("iOptron hold window - each pulse holds the other axis and ends the earlier hold",
          "[ioptron][telescope][unit][fake][hold-window][pulseguide]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_position(10.0, 20.0);
    if (GENERATE(false, true)) mount.set_guide_rate_reply("0#");
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    REQUIRE(driver->get_right_ascension() == Catch::Approx(10.0));
    REQUIRE(driver->get_declination() == Catch::Approx(20.0));
    mount.set_position(11.0, 21.0);

    SECTION("an East pulse holds Dec, predicts RA and ends a North pulse's RA hold") {
        driver->pulse_guide(0, 2000);    // North: holds RA
        driver->pulse_guide(2, 2000);    // East: holds Dec, ends the RA hold
        mount.set_position(11.0, 21.0);  // the fake's :ZS models a GOTO trim and moved RA; the ack came after it
        advance_polling(clock, std::chrono::milliseconds(1100));
        CHECK(driver->get_right_ascension() == Catch::Approx(10.0 + 2.0 * kGuideRateDegPerSec / 15.0));
        CHECK(driver->get_right_ascension() == Catch::Approx(11.0));
        (void)driver->get_declination();  // the North pulse's prediction, once
        CHECK(driver->get_declination() == Catch::Approx(20.0));
    }
    SECTION("a North pulse ends an East pulse's Dec hold") {
        driver->pulse_guide(2, 2000);
        driver->pulse_guide(0, 2000);
        advance_polling(clock, std::chrono::milliseconds(1100));
        (void)driver->get_declination();      // the North pulse's prediction, once
        (void)driver->get_right_ascension();  // the East pulse's prediction, once
        CHECK(driver->get_declination() == Catch::Approx(21.0));
        CHECK(driver->get_right_ascension() == Catch::Approx(10.0));
    }
    SECTION("a zero-length pulse ends both holds and IsPulseGuiding") {
        driver->pulse_guide(0, 2000);
        driver->pulse_guide(0, 0);
        CHECK_FALSE(driver->get_is_pulse_guiding());
        (void)driver->get_declination();  // the North pulse's prediction, once
        advance_polling(clock, std::chrono::milliseconds(1100));
        CHECK(driver->get_right_ascension() == Catch::Approx(11.0));
        driver->pulse_guide(2, 2000);
        driver->pulse_guide(2, 0);
        (void)driver->get_right_ascension();  // the East pulse's prediction, once
        advance_polling(clock, std::chrono::milliseconds(1100));
        CHECK(driver->get_declination() == Catch::Approx(21.0));
    }
    driver->set_connected(false);
}

// Rule 2: a PulseGuide whose command cannot be written leaves no pulse window. Over TCP the failed write is a lost
// link at once (decision 0009 rule 2a, #2718), so IsPulseGuiding and the Dec read answer NotConnected: neither the
// window nor a predicted position is served over it.
TEST_CASE("iOptron hold window - a PulseGuide on a reset connection serves no pulse window",
          "[ioptron][telescope][unit][fake][hold-window][pulseguide]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_position(10.0, 20.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    REQUIRE(driver->get_declination() == Catch::Approx(20.0));

    driver->pulse_guide(2, 3000);
    REQUIRE(driver->get_is_pulse_guiding());
    mount.reset_link();
    CHECK_THROWS(driver->pulse_guide(0, 2000));
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_declination(); }, alpacacore::AlpacaError::NotConnected);
    driver->set_connected(false);
}

// Rule 2: a reconnect starts with no pulse window: IsPulseGuiding is false and RA and Dec are the mount's.
TEST_CASE("iOptron hold window - a reconnect inside a pulse leaves no pulse window",
          "[ioptron][telescope][unit][fake][hold-window][pulseguide]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_position(10.0, 20.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    driver->pulse_guide(0, 2000);
    REQUIRE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(driver->get_right_ascension() == Catch::Approx(10.0));
    CHECK(driver->get_declination() == Catch::Approx(20.0));
    driver->set_connected(false);
}

// Falsified by: marking RA or Dec as already read during Connect, before a pulse has an actual last read.
TEST_CASE("iOptron PulseGuide holds the seeded position on the axis the client has not read",
          "[ioptron][telescope][unit][fake][hold-window][pulseguide]") {
    const bool declination_pulse = GENERATE(false, true);
    CAPTURE(declination_pulse);
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_position(10.0, 20.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    const auto check_unpulsed_axis = [&](double ra, double dec) {
        driver->pulse_guide(declination_pulse ? 0 : 2, 2000);
        REQUIRE(driver->get_is_pulse_guiding());
        if (declination_pulse) {
            CHECK(driver->get_right_ascension() == Catch::Approx(ra));
        } else {
            CHECK(driver->get_declination() == Catch::Approx(dec));
        }
    };
    check_unpulsed_axis(10.0, 20.0);
    driver->set_connected(false);

    mount.set_position(11.0, 21.0);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    check_unpulsed_axis(11.0, 21.0);
    driver->set_connected(false);
}

// Rule 2, the connect itself: a Connect over a lost link runs no Disconnect first (decision 0009 rule 4), and the
// new session still starts with no window.
TEST_CASE("iOptron hold window - a Connect over a lost link inside the holds leaves no window",
          "[ioptron][telescope][unit][fake][hold-window][link-lost]") {
    FakeTaskClock clock;
    auto first = std::make_unique<alpacacore::test::PtyIoptronMount>();
    first->model().set_position(10.0, 20.0);
    alpacacore::test::ReplugPort port(*first);
    auto driver = link_driver(serial_endpoint(port.path.string()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // The pulse first: a PulseGuide during the GOTO is refused (issue #2504).
    driver->pulse_guide(0, 2000);
    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_until([&] { return first->model().count(":MS1#") == 1; }));
    first->unplug_on(on_command(":GEP#"));
    require_alpaca_error([&] { driver->sync_to_coordinates(12.0, 20.0); }, AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_connected());

    alpacacore::test::PtyIoptronMount second;
    second.model().set_position(11.0, 21.0);
    port.replug(second);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(alpacacore::test::slewing_ends_verified(*driver, clock));
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(driver->get_declination() == Catch::Approx(21.0));
    driver->set_connected(false);
}

// open-astro#1223: the clock-sync body's 250 ms start delay is a cancellable wait on the driver's clock, so
// a disconnect that lands inside it joins at once. On a FakeTaskClock nobody advances, an uncancellable sleep
// would park the join forever.
TEST_CASE("iOptron Telescope Driver - a disconnect inside the clock-sync start delay does not wait it out",
          "[ioptron][telescope][unit][fake][taskclock]") {
    alpacacore::test::FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    // The clock-sync body is parked in its 250 ms start delay on the fake clock, next to the state poll.
    REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(5)));

    std::promise<void> disconnected;
    auto done = disconnected.get_future();
    std::thread disconnecter([&] {
        driver->set_connected(false);
        disconnected.set_value();
    });
    const bool joined_without_advance = done.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    if (!joined_without_advance) {
        clock.advance(std::chrono::seconds(1));  // release the parked body so the test can end
    }
    disconnecter.join();
    CHECK(joined_without_advance);
    CHECK_FALSE(driver->get_connected());
}

// Over TCP a site command on a reset connection is a hangup, a lost link at once (decision 0009 rule 2a, #2718): the
// first :SLA fails, Connected reads false, and a disconnect over the lost link joins at once without the clock moving.
// The send-fault case below covers cancellation during a retry on a link that remains up.
TEST_CASE(
    "iOptron Telescope Driver - a site command on a reset connection loses the link and a disconnect joins at once",
    "[ioptron][telescope][unit][fake][taskclock]") {
    alpacacore::test::FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(
        0, loopback_endpoint(mount.port()), -33.856784, 151.215297, std::nullopt, false, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    // The clock-sync body is parked in its 250 ms start delay, next to the state poll.
    REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(5)));
    // Drop the link, so the first set_latitude send fails.
    mount.reset_link();
    clock.advance(std::chrono::milliseconds(250));
    // The failed send is a lost link at once (decision 0009 rule 2a, #2718): the body does not retry, and Connected
    // reads false.
    REQUIRE(wait_until([&] { return !driver->get_connected(); }));

    std::promise<void> disconnected;
    auto done = disconnected.get_future();
    std::thread disconnecter([&] {
        driver->set_connected(false);
        disconnected.set_value();
    });
    const bool joined_without_advance = done.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    // Release the parked body (one retry delay per attempt) so the test can end.
    while (!joined_without_advance && done.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready) {
        clock.advance(std::chrono::seconds(10));
    }
    disconnecter.join();
    CHECK(joined_without_advance);
    CHECK_FALSE(driver->get_connected());
}

namespace {

// Real time: the fake mount answers on the host clock, so the dispatch that runs on the slew slot's thread
// lands in real milliseconds, not on the driver's FakeTaskClock.
bool wait_for_slewing_error(alpacacore::TelescopeDriver& driver, std::string& message) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < deadline) {
        try {
            (void)driver.get_slewing();
        } catch (const alpacacore::AlpacaException& ex) {
            message = ex.what();
            return ex.error_code() == alpacacore::AlpacaError::DriverException;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
}

}  // namespace

TEST_CASE("iOptron slot - a GOTO the mount rejects after SlewToCoordinatesAsync returned surfaces on Slewing",
          "[ioptron][telescope][async][slot]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    mount.set_reject_goto(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    std::string message;
    REQUIRE(wait_for_slewing_error(*driver, message));
    CHECK(message == "SlewToCoordinatesAsync failed: mount rejected the target");
    driver->set_connected(false);
}

TEST_CASE("iOptron slot - a GOTO the mount rejects after SlewToAltAzAsync returned surfaces on Slewing",
          "[ioptron][telescope][async][slot]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(
        0, loopback_endpoint(mount.port()), -33.856784, 151.215297, std::nullopt, false, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    wait_for_ioptron_connect_parked(clock);

    mount.set_system_status(0);     // an Alt/Az slew needs Tracking off (#1377), as ConformU does
    age_past_connect_grace(clock);  // past the connect fast-cache grace and the status TTL
    mount.set_reject_goto(true);
    REQUIRE_NOTHROW(driver->slew_to_alt_az_async(30.0, 90.0));
    std::string message;
    REQUIRE(wait_for_slewing_error(*driver, message));
    CHECK(message == "SlewToAltAzAsync failed: mount rejected the target");
    driver->set_connected(false);
}

TEST_CASE("iOptron slot - a refused slew thread throws and Slewing still reports the earlier failure",
          "[ioptron][telescope][async][slot]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(
        0, loopback_endpoint(mount.port()), -33.856784, 151.215297, std::nullopt, false, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    wait_for_ioptron_connect_parked(clock);

    mount.set_reject_goto(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    std::string earlier;
    REQUIRE(wait_for_slewing_error(*driver, earlier));
    const int gotos_before = mount.count(":MS1#");

    alpacacore::vendor::ioptron::seams_for_testing(*driver).slew_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    require_alpaca_error([&] { driver->slew_to_coordinates_async(6.5, 25.0); },
                         alpacacore::AlpacaError::DriverException);
    mount.set_system_status(0);     // an Alt/Az slew needs Tracking off (#1377)
    age_past_connect_grace(clock);  // past the connect fast-cache grace and the status TTL
    require_alpaca_error([&] { driver->slew_to_alt_az_async(30.0, 90.0); }, alpacacore::AlpacaError::DriverException);

    // The refused starts rolled back: the earlier failure is still the one Slewing reports, and no GOTO was sent.
    std::string after;
    REQUIRE(wait_for_slewing_error(*driver, after));
    CHECK(after == earlier);
    CHECK(mount.count(":MS1#") == gotos_before);
    driver->set_connected(false);
}

// Issue #1377 (ITelescopeV4): SlewToAltAz and SlewToAltAzAsync throw InvalidOperation while Tracking is true, before
// anything is sent. Tracking off, the slew goes out as before.
TEST_CASE("iOptron Telescope Driver - an Alt/Az slew is refused while Tracking is true",
          "[ioptron][telescope][unit][fake]") {
    for (const bool async : {false, true}) {
        CAPTURE(async);
        const char* name = async ? "SlewToAltAzAsync" : "SlewToAltAz";
        alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
        REQUIRE(mount.ok());
        alpacacore::test::FakeTaskClock clock;
        auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(
            0, loopback_endpoint(mount.port()), -33.856784, 151.215297, std::nullopt, false, clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        wait_for_ioptron_connect_parked(clock);

        // Runs the slew on another thread and advances the fake clock until it returns (a synchronous slew waits
        // on it), so a regression that lets the slew through fails instead of hanging. Returns the call's future.
        auto run_slew = [&] {
            auto call = std::async(std::launch::async, [&] {
                if (async) {
                    driver->slew_to_alt_az_async(30.0, 90.0);
                } else {
                    driver->slew_to_alt_az(30.0, 90.0);
                }
            });
            for (int i = 0; i < 400; ++i) {
                if (call.wait_for(std::chrono::milliseconds(5)) == std::future_status::ready) break;
                advance_polling(clock, std::chrono::seconds(1));
            }
            return call;
        };

        // Tracking on (the fake's default status 1): refused under its own name, and no GOTO is sent.
        REQUIRE(driver->get_tracking());
        auto refused = run_slew();
        REQUIRE(refused.wait_for(std::chrono::seconds(0)) == std::future_status::ready);
        try {
            refused.get();
            FAIL("the Alt/Az slew was not refused");
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(e.error_code() == alpacacore::AlpacaError::InvalidOperation);
            CHECK(std::string(e.what()) == std::string(name) + " is not allowed while Tracking is true");
        }
        CHECK(mount.count(":MS1#") == 0);
        CHECK(mount.count(":MS2#") == 0);

        // Tracking off: the slew goes out.
        mount.set_system_status(0);
        age_past_connect_grace(clock);  // past the connect fast-cache grace and the status TTL
        REQUIRE_FALSE(driver->get_tracking());
        auto accepted = run_slew();
        REQUIRE(accepted.wait_for(std::chrono::seconds(0)) == std::future_status::ready);
        CHECK_NOTHROW(accepted.get());
        CHECK(wait_until([&] { return mount.count(":MS") >= 1; }));  // the async GOTO goes out from the slot's thread
        // The slew has ended, so no correcting GOTO (#4016) can follow.
        REQUIRE(alpacacore::test::step_until(clock, [&] { return !driver->get_slewing(); },
                                             {.limit = std::chrono::seconds(30)}));

        // Parked (status 6): refused under its own name with InvalidWhileParked, and nothing more is sent (the
        // synchronous form used to report this as SlewToCoordinates).
        const auto gotos_before_park = mount.count(":MS");
        mount.set_system_status(6);
        age_past_connect_grace(clock);   // past the status TTL
        REQUIRE(driver->get_at_park());  // a client's AtPark poll refreshes the cache, as it would in use
        auto parked = run_slew();
        REQUIRE(parked.wait_for(std::chrono::seconds(0)) == std::future_status::ready);
        try {
            parked.get();
            FAIL("the Alt/Az slew of a parked mount was not refused");
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(e.error_code() == alpacacore::AlpacaError::InvalidWhileParked);
            CHECK(std::string(e.what()) == std::string(name) + " is not allowed while parked");
        }
        CHECK(mount.count(":MS") == gotos_before_park);
        driver->set_connected(false);
    }
}

// #4029: AbortSlew sends its :Q# before the refusal. With no status read yet, only that read shows a mount at rest.
TEST_CASE("iOptron AbortSlew - the stop of a parked mount is not sent again by the next Connect",
          "[ioptron][telescope][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(6);
    mount.set_fail_reads(true);  // the Connect gets no status
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    mount.set_fail_reads(false);
    require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(mount.count(":Q#") == 1);
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(mount.count(":Q#") == 1);
    driver->set_connected(false);
}

// #4029: the mount took the Park or FindHome before the link was lost, and the stop from before is not for that one.
TEST_CASE("iOptron Link - a Park or FindHome whose link is lost after the command gets no older stop (#4029)",
          "[ioptron][telescope][unit][fake][link-lost]") {
    const bool park = GENERATE(true, false);
    const bool taken = GENERATE(true, false);  // or the link is lost before the command, and the stop is still owed
    CAPTURE(park, taken);
    FakeTaskClock clock;
    MovablePort port;
    PtyIoptronMount mount("0012");
    port.point_at(mount.slave_path());
    auto driver = link_driver(serial_endpoint(port.path()), clock);
    mount.model().set_system_status(2);  // it slews at the Connect
    driver->set_connected(true);
    REQUIRE(driver->get_slewing());
    REQUIRE_NOTHROW(driver->abort_slew());  // no check verifies it: the clock stands
    REQUIRE(mount.model().count(":Q#") == 1);
    mount.unplug_on(on_command(!taken ? ":GLS#" : park ? ":MP1#" : ":MH#"));
    require_alpaca_error([&] { park ? driver->park() : driver->find_home(); }, AlpacaError::NotConnected);
    REQUIRE(mount.unplugged());
    PtyIoptronMount replacement("0012");
    port.point_at(replacement.slave_path());
    driver->set_connected(true);
    CHECK(replacement.model().count(":Q#") == (taken ? 0 : 1));
    driver->set_connected(false);
}

// #4029: the poll sends nothing here, so only the stop check can end the record of the stop.
TEST_CASE("iOptron AbortSlew - a stop that its check verified is not sent again by the next Connect (#4029)",
          "[ioptron][telescope][unit][fake]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    mount.set_system_status(2);  // it slews at the Connect
    auto driver = hold_driver(mount, clock);
    alpacacore::test::MotionWorker check;
    io::seams_for_testing(*driver).stop_verify_spawn.set(check.spawn());
    io::set_state_poll_paused_for_testing(*driver, true);
    REQUIRE(driver->get_slewing());
    mount.set_system_status(1);
    driver->abort_slew();
    REQUIRE(check.parked(clock));
    advance_verify_for(clock, std::chrono::seconds(4));
    REQUIRE(mount.count(":Q#") == 1);
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(mount.count(":Q#") == 1);
    driver->set_connected(false);
}

// #1298: the LST helper cut UTC to whole seconds.
TEST_CASE("iOptron Telescope Driver - SiderealTime follows the clock to under a second",
          "[ioptron][telescope][unit][fake]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    // Do not step from the sampled mount epoch to host time during the sub-second measurement.
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(0, loopback_endpoint(mount.port()),
                                                                                  {}, {}, {}, false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    alpacacore::test::check_sidereal_time_follows_the_clock(*driver);
    driver->set_connected(false);
}

// Issue #1864: the members a connected driver reads from the mount, value-checked against a fake state that gives a
// non-default answer. The site is the mount's stored one (":GLS", GPS digit 1: no fix); SiderealTime is the LST of
// the mount's UTC at that longitude; SideOfPier follows the hour angle, not the raw ":GEP" pier digit (always 0
// here); TrackingRate is the ":GLS" rate digit, and a TrackingRate write is the ":RTn#" command. The fake task
// clock holds the mount's UTC still, so the values are exact.
TEST_CASE("iOptron Telescope Driver - connected site and pointing getters read the mount",
          "[ioptron][telescope][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_gps(1, 40.5, -75.25);
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(0, loopback_endpoint(mount.port()),
                                                                                  {}, {}, {}, false, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    CHECK(std::abs(driver->get_site_latitude() - 40.5) < 1e-6);
    CHECK(std::abs(driver->get_site_longitude() - -75.25) < 1e-6);
    const double lst = alpacacore::util::local_sidereal_hours(driver->get_utc_date(), -75.25);
    CHECK(std::abs(driver->get_sidereal_time() - lst) < 1e-6);

    // Past the 30 s post-connect grace and the 5 s pier-side position window, the next read asks the mount again.
    const auto past_the_position_window = [&] { age_past_connect_grace(clock); };
    // Hour angle -3 h: pierWest (1).
    mount.set_position(alpacacore::util::wrap_hours(lst + 3.0), 20.0);
    past_the_position_window();
    CHECK(driver->get_side_of_pier() == 1);
    // Hour angle +3 h: pierEast (0).
    mount.set_position(alpacacore::util::wrap_hours(lst - 3.0), 20.0);
    past_the_position_window();
    CHECK(driver->get_side_of_pier() == 0);

    CHECK(driver->get_tracking_rate() == 0);
    mount.set_tracking_rate_digit(2);  // the mount tracks at the solar rate (set from the hand controller)
    advance_polling(clock, std::chrono::seconds(2));
    CHECK(driver->get_tracking_rate() == 2);
    driver->set_tracking_rate(1);
    CHECK(driver->get_tracking_rate() == 1);
    const int status_reads = mount.count(":GLS#");
    advance_polling(clock, std::chrono::seconds(3));  // past the write's read-back window: the mount answers again
    CHECK(driver->get_tracking_rate() == 1);
    CHECK(mount.count(":GLS#") > status_reads);
    // ":RTn#" is sent blind (its ack is drained for at most 50 ms), so the count is read only after the ":GLS"
    // refill above: the fake answers in wire order, so the write was recorded before that reply went out.
    CHECK(mount.count(":RT1#") == 1);
    CHECK(mount.count(":RR") == 0);  // the lunar rate sends no custom multiplier
    driver->set_tracking_rate(4);
    CHECK(driver->get_tracking_rate() == 4);
    advance_polling(clock, std::chrono::seconds(3));
    CHECK(driver->get_tracking_rate() == 4);
    CHECK(mount.count(":RT4#") == 1);
    CHECK(mount.count(":RR10000#") == 1);  // 1.0000 times sidereal for the custom rate
    driver->set_connected(false);
}

// Issue #1864: the members the iOptron mount does not have, on a connected driver. Each keeps its ITelescopeV4
// NotImplemented answer and sends nothing; the two rate getters read 0.0 (no rate offset is applied).
TEST_CASE("iOptron Telescope Driver - connected unsupported pier-side and rate members are NotImplemented",
          "[ioptron][telescope][unit][fake]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(0, loopback_endpoint(mount.port()),
                                                                                  {}, {}, {}, false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const auto sent = mount.commands().size();

    CHECK_FALSE(driver->get_can_set_pier_side());
    CHECK_FALSE(driver->get_can_set_declination_rate());
    CHECK_FALSE(driver->get_can_set_right_ascension_rate());
    CHECK_FALSE(driver->get_can_sync_alt_az());
    CHECK(driver->get_declination_rate() == 0.0);
    CHECK(driver->get_right_ascension_rate() == 0.0);
    require_alpaca_error([&] { driver->set_declination_rate(0.1); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_right_ascension_rate(0.1); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_side_of_pier(0); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_side_of_pier(1); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->sync_to_alt_az(45.0, 180.0); }, alpacacore::AlpacaError::MethodNotImplemented);
    CHECK(mount.commands().size() == sent);

    driver->set_connected(false);
    // Disconnected, the connection check comes first (#1919).
    require_alpaca_error([&] { (void)driver->get_declination_rate(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_right_ascension_rate(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_side_of_pier(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->sync_to_alt_az(45.0, 180.0); }, alpacacore::AlpacaError::NotConnected);
}

// Issue #1864: SlewSettleTime, ApertureDiameter, ApertureArea and FocalLength on a connected driver. Each reads back
// what was written; a negative settle time is InvalidValue and leaves the value as it was.
TEST_CASE("iOptron Telescope Driver - connected settle time and optics read back what was written",
          "[ioptron][telescope][unit][fake]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(0, loopback_endpoint(mount.port()),
                                                                                  {}, {}, {}, false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    driver->set_slew_settle_time(4);
    CHECK(driver->get_slew_settle_time() == 4);
    require_alpaca_error([&] { driver->set_slew_settle_time(-1); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_slew_settle_time() == 4);
    driver->set_slew_settle_time(0);
    CHECK(driver->get_slew_settle_time() == 0);

    driver->set_aperture_diameter(0.2);
    driver->set_focal_length(1.2);
    CHECK(driver->get_aperture_diameter() == 0.2);
    CHECK(driver->get_aperture_area() == Catch::Approx(0.0314159265).epsilon(1e-6));
    CHECK(driver->get_focal_length() == 1.2);
    driver->set_connected(false);
}

// Issue #1864: SetPark on a connected driver stores where the mount points now as its park position: the ":GAC"
// altitude goes out as ":SPH" (8 digits) and the azimuth as ":SPA" (9 digits), both in 0.01 arcsec. It does not
// park the mount.
TEST_CASE("iOptron Telescope Driver - connected SetPark stores the current Alt/Az as the park position",
          "[ioptron][telescope][unit][fake]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_alt_az(30.0, 120.0);
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(0, loopback_endpoint(mount.port()),
                                                                                  {}, {}, {}, false);
    require_alpaca_error([&] { driver->set_park(); }, alpacacore::AlpacaError::NotConnected);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    REQUIRE_NOTHROW(driver->set_park());
    CHECK(mount.count(":SPH10800000#") == 1);   // 30 degrees
    CHECK(mount.count(":SPA043200000#") == 1);  // 120 degrees
    CHECK(mount.count(":MP1#") == 0);
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

// ── #1478 spec-audit items ───────────────────────────────────────────────────

TEST_CASE("iOptron Telescope Driver spec audit - DoesRefraction is not implemented",
          "[ioptron][telescope][unit][spec-audit]") {
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, conn);
    // The driver applies no refraction correction: ITelescopeV4 has it raise on read and on write. While
    // disconnected the connection check comes first (#1919).
    require_alpaca_error([&] { (void)driver->get_does_refraction(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_does_refraction(true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_does_refraction(false); }, alpacacore::AlpacaError::NotConnected);
}

// Connected, DoesRefraction raises PropertyNotImplemented on read and write (disconnected: NotConnected, above).
TEST_CASE("iOptron Telescope Driver spec audit - connected DoesRefraction is not implemented",
          "[ioptron][telescope][unit][spec-audit][fake]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_does_refraction(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_does_refraction(true); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_does_refraction(false); }, alpacacore::AlpacaError::PropertyNotImplemented);
    driver->set_connected(false);
}

TEST_CASE("iOptron Telescope Driver spec audit - SiteElevation never set throws InvalidOperation",
          "[ioptron][telescope][unit][spec-audit]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()));
    driver->set_connected(true);
    // ASCOM time-and-place FAQ (decision 0019): a site value never set reads as InvalidOperation, not 0 m.
    require_alpaca_error([&] { (void)driver->get_site_elevation(); }, alpacacore::AlpacaError::InvalidOperation);
    driver->set_site_elevation(42.0);
    CHECK(driver->get_site_elevation() == 42.0);
}

// Issue #1277: Action("gps_status") reports whether the mount's GPS receiver holds a fix (:GLS# digit 2), with the
// receiver's own latitude and longitude from the same reply. Without a fix the stored site in that reply is not
// GPS data and is never reported.
TEST_CASE("iOptron Telescope Driver - gps_status reports the GPS fix from :GLS#", "[ioptron][telescope][unit][fake]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()));

    // Not connected: not listed, not supported, and the call is NotConnected.
    CHECK(driver->get_supported_actions().empty());
    CHECK_FALSE(driver->can_action("gps_status"));
    require_alpaca_error([&]() { (void)driver->action("gps_status", ""); }, alpacacore::AlpacaError::NotConnected);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_supported_actions() ==
          std::vector<std::string>{"gps_status", "findhomeissensorsearch", "motionsafety"});
    CHECK(driver->can_action("gps_status"));
    CHECK(driver->can_action("GPS_Status"));  // action names are case-insensitive
    CHECK_FALSE(driver->can_action("other_action"));
    CHECK(driver->action("GPS_STATUS", "") == driver->action("gps_status", ""));
    require_alpaca_error([&]() { (void)driver->action("other_action", ""); },
                         alpacacore::AlpacaError::ActionNotImplemented);

    SECTION("valid GPS data is a fix with the receiver's site") {
        mount.set_gps(2, -33.856784, 151.215297);
        const std::string reply = driver->action("gps_status", "");
        CHECK(reply.rfind("{\"fix\":true,", 0) == 0);
        REQUIRE(alpacacore::test::gps_status_number(reply, "latitude").has_value());
        CHECK(*alpacacore::test::gps_status_number(reply, "latitude") == Catch::Approx(-33.856784).margin(1e-6));
        CHECK(*alpacacore::test::gps_status_number(reply, "longitude") == Catch::Approx(151.215297).margin(1e-6));
        CHECK_FALSE(alpacacore::test::gps_status_number(reply, "elevation").has_value());
        CHECK(reply.find("\"elevation\":null") != std::string::npos);
    }
    SECTION("a working receiver without valid data is no fix, and the stored site is withheld") {
        mount.set_gps(1, 51.477833, -0.001500);
        CHECK(driver->action("gps_status", "") ==
              "{\"fix\":false,\"latitude\":null,\"longitude\":null,\"elevation\":null}");
    }
    SECTION("no or failed GPS module is no fix") {
        mount.set_gps(0, 51.477833, -0.001500);
        CHECK(driver->action("gps_status", "") ==
              "{\"fix\":false,\"latitude\":null,\"longitude\":null,\"elevation\":null}");
    }
    driver->set_connected(false);
}

// Falsified by: refusing the antimeridian itself or accepting a latitude or longitude beyond the device contract.
TEST_CASE("iOptron GPS accepts site boundary coordinates and rejects out-of-range fixes",
          "[ioptron][telescope][unit][fake]") {
    const double sign = GENERATE(-1.0, 1.0);
    CAPTURE(sign);
    FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = link_driver(loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    mount.set_gps(2, sign * 90.0, sign * 180.0);
    const std::string payload = driver->action("gps_status", "");
    REQUIRE(alpacacore::test::gps_status_number(payload, "latitude") == sign * 90.0);
    REQUIRE(alpacacore::test::gps_status_number(payload, "longitude") == sign * 180.0);

    mount.set_gps(2, 90.001, sign * 180.0);
    require_alpaca_error([&] { (void)driver->action("gps_status", ""); }, AlpacaError::DriverException);
    mount.set_gps(2, sign * 90.0, sign * 180.001);
    require_alpaca_error([&] { (void)driver->action("gps_status", ""); }, AlpacaError::DriverException);
    driver->set_connected(false);
}

// Issue #1277, decision 0016: the gps_status action reads the wire without holding mutex_, so a mutex_ getter
// answers at once while the :GLS# reply is held, and the action sends :GLS# only (no :GUT#).
TEST_CASE("iOptron Telescope Driver - gps_status does not hold mutex_ across the :GLS# exchange",
          "[ioptron][telescope][unit][fake]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    mount.set_gps(2, -33.856784, 151.215297);
    const int gut_before = mount.count(":GUT");

    mount.hold_next_reply(std::chrono::milliseconds(1000));
    auto reply = std::async(std::launch::async, [&] { return driver->action("gps_status", ""); });
    REQUIRE(mount.wait_until_holding(std::chrono::seconds(5)));

    const auto start = std::chrono::steady_clock::now();
    CHECK(driver->get_connected());  // lock-free (#910)
    CHECK(driver->can_action("gps_status"));
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::milliseconds(250));

    CHECK(reply.get().rfind("{\"fix\":true,", 0) == 0);
    CHECK(mount.count(":GUT") == gut_before);
    driver->set_connected(false);
}

// Issue #1277, decision 0016: SupportedActions and CanAction read the atomic connected_ without mutex_, so
// a CommandString exchange (which holds mutex_ across the wire) does not stall them.
TEST_CASE("iOptron Telescope Driver - SupportedActions and CanAction do not wait on a held command exchange",
          "[ioptron][telescope][unit][fake]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    mount.hold_next_reply(std::chrono::milliseconds(1000));
    auto reply = std::async(std::launch::async, [&] { return driver->command_string(":GLS#", true); });
    REQUIRE(mount.wait_until_holding(std::chrono::seconds(5)));

    const auto start = std::chrono::steady_clock::now();
    CHECK(driver->get_supported_actions() ==
          std::vector<std::string>{"gps_status", "findhomeissensorsearch", "motionsafety"});
    CHECK(driver->can_action("gps_status"));
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::milliseconds(250));

    (void)reply.get();
    driver->set_connected(false);
}

// Issue #2063: an async GOTO that nobody polls leaves slew_in_progress_ set after the mount stopped.
TEST_CASE("iOptron Telescope Driver - Slewing stays false for a PulseGuide after an unpolled async GOTO finished",
          "[ioptron][telescope][unit][fake][pulseguide][repro2063]") {
    alpacacore::test::FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    driver->slew_to_coordinates_async(13.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    // The fake lands at once and reports status 0. The client never reads Slewing; time passes past the
    // dispatch override, and PulseGuide's own status refresh sees the mount stopped before the pulse starts.
    advance_polling(clock, std::chrono::seconds(10));
    (void)driver->get_right_ascension();
    driver->pulse_guide(3, 2704);
    // The pulse makes the firmware report slewing (status 2) on the firmware that showed open-astro#843.
    mount.set_system_status(2);
    CHECK(driver->get_is_pulse_guiding());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// Issue #2063: MoveAxis after a GOTO that finished unpolled must not keep it as driver motion.
TEST_CASE("iOptron Telescope Driver - MoveAxis after an unpolled finished GOTO leaves no driver motion",
          "[ioptron][telescope][unit][fake][pulseguide][repro2063]") {
    alpacacore::test::FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    driver->slew_to_coordinates_async(13.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    advance_polling(clock, std::chrono::seconds(10));
    (void)driver->get_right_ascension();
    driver->move_axis(0, 0.0);
    driver->pulse_guide(3, 2704);
    mount.set_system_status(2);
    CHECK(driver->get_is_pulse_guiding());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// Issue #2063: the settle trim must not fire in the middle of the client's pulse after an unpolled GOTO.
TEST_CASE("iOptron Telescope Driver - no settle trim during a PulseGuide after an unpolled async GOTO",
          "[ioptron][telescope][unit][fake][pulseguide][repro2063]") {
    alpacacore::test::FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/12.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    driver->slew_to_coordinates_async(13.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    // The settle pair (5 s, 10 s: the trim), the hold of the trim, then the settle pair again (15 s, 20 s: landed).
    advance_polling(clock, std::chrono::seconds(20));
    (void)driver->get_right_ascension();
    const auto zq_before = mount.count(":ZQ");
    driver->pulse_guide(0, 2704);
    mount.set_system_status(2);
    CHECK_FALSE(driver->get_slewing());
    CHECK(mount.count(":ZQ") == zq_before);
    driver->set_connected(false);
}

// Issue #2063: past the 30 s connect fast cache, Slewing reads the pulse's status 2 and the mask must hold.
TEST_CASE("iOptron Telescope Driver - Slewing stays false for a PulseGuide after an unpolled GOTO and a fresh status",
          "[ioptron][telescope][unit][fake][pulseguide][repro2063]") {
    alpacacore::test::FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    age_past_connect_grace(clock);

    driver->slew_to_coordinates_async(13.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    advance_polling(clock, std::chrono::seconds(10));
    (void)driver->get_right_ascension();
    driver->pulse_guide(3, 2704);
    mount.set_system_status(2);
    advance_polling(clock, std::chrono::milliseconds(1500));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("iOptron Telescope Driver - a PulseGuide that sees the GOTO land first is refused in the settle time (#4113)",
          "[ioptron][telescope][unit][fake][pulseguide]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = io::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    age_past_connect_grace(clock);
    driver->set_slew_settle_time(60);

    driver->slew_to_coordinates_async(13.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);
    advance_polling(clock, std::chrono::seconds(6));
    mount.set_system_status(1);  // no poll has seen it stop: the PulseGuide reads the status itself
    const auto pulses = mount.count(":ZQ");
    std::string text;
    CHECK(alpacacore::test::error_code_of([&] { driver->pulse_guide(3, 500); }, &text) ==
          alpacacore::AlpacaError::InvalidOperation);
    CHECK(text.find("settle time") != std::string::npos);
    CHECK(mount.count(":ZQ") == pulses);
    CHECK(driver->get_slewing());
    driver->set_connected(false);
}

// #4115: until the poll has found that the GOTO missed its target, the driver cannot tell it from one that landed.
TEST_CASE("iOptron Telescope Driver - a PulseGuide after a GOTO that missed is refused until a poll ends it (#4115)",
          "[ioptron][telescope][unit][fake][pulseguide]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/9000.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = io::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    age_past_connect_grace(clock);
    driver->set_slew_settle_time(60);

    driver->slew_to_coordinates_async(13.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);
    advance_polling(clock, std::chrono::seconds(6));
    mount.set_system_status(1);
    const auto pulses = mount.count(":ZQ");
    std::string text;
    CHECK(alpacacore::test::error_code_of([&] { driver->pulse_guide(3, 500); }, &text) ==
          alpacacore::AlpacaError::InvalidOperation);
    CHECK(text.find("settle time") != std::string::npos);
    CHECK(mount.count(":ZQ") == pulses);

    advance_polling(clock, std::chrono::seconds(6));
    CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_slewing(); }, &text) != 0);
    CHECK(text.find("the mount stopped") != std::string::npos);
    CHECK_NOTHROW(driver->pulse_guide(3, 500));  // no settle time started
    driver->set_connected(false);
}

// Issue #2063: a status read while the async body waits for mutex_ sees the mount still stopped; the GOTO that goes
// out after it must clear that stop, or a PulseGuide masks the running slew.
TEST_CASE("iOptron Telescope Driver - Slewing stays true for a PulseGuide during a GOTO sent after a held body",
          "[ioptron][telescope][unit][fake][pulseguide][repro2063]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    HeldSlewBody body;  // released before the driver joins its slot
    driver = io::create_ioptron_telescope_with_slew_worker_hook(0, loopback_endpoint(mount.port()), body.hook(),
                                                                std::nullopt, std::nullopt, {}, {}, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    age_past_connect_grace(clock);

    driver->slew_to_coordinates_async(13.0, 20.0);
    advance_polling(clock, std::chrono::milliseconds(5250));  // the first poll past the initiator's window
    (void)driver->get_tracking();                             // that status: the mount has not moved yet
    body.release();
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);
    advance_polling(clock, std::chrono::seconds(6));
    CHECK(driver->get_slewing());
    // Issue #2504: refused while the motion runs, and Slewing still reports it.
    require_alpaca_error([&] { driver->pulse_guide(3, 2704); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(driver->get_slewing());
    driver->abort_slew();
    driver->set_connected(false);
}

// Issue #2063: the settle trim is part of the GOTO. The stop seen before the trim must not outlive it, or a client
// pulse during the trimmed GOTO masks Slewing.
TEST_CASE("iOptron Telescope Driver - Slewing stays true for a PulseGuide after a settle trim",
          "[ioptron][telescope][unit][fake][pulseguide][repro2063]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/12.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = io::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    age_past_connect_grace(clock);

    driver->slew_to_coordinates_async(13.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    advance_polling(clock, std::chrono::seconds(6));
    // Fresh status past the dispatch window: the mount stopped 12" off, so the trim pulse goes out.
    CHECK(driver->get_slewing());
    REQUIRE(mount.count(":ZQ") == 1);
    // Issue #2504: refused while the motion runs, and Slewing still reports it.
    require_alpaca_error([&] { driver->pulse_guide(3, 3000); }, alpacacore::AlpacaError::InvalidOperation);
    mount.set_system_status(2);
    advance_polling(clock, std::chrono::milliseconds(2100));  // past the trim hold, inside the client's pulse window
    CHECK(driver->get_slewing());
    driver->set_connected(false);
}

// Rig night 2026-11-22 (HAE29C over Wi-Fi, 6.0.0-beta.2): a reply that missed its timeout came in afterwards and
// was read as the next command's reply, so the link stayed one reply behind. Status reads failed in a run
// ("Invalid status response from mount", 226 in ten minutes) and a :GLS# reply parsed as :GEP# made the
// declination jump with the mount still. The next command now drains the late reply first.
TEST_CASE("iOptron mount wrapper - a reply that arrives after its timeout is not read as the next command's reply",
          "[ioptron][telescope][unit][fake][late-reply]") {
    io::iOptronProtocolWrapper protocol;
    const auto check_exchange = [&](FakeIoptronMount& mount, io::ConnectionInfo info) {
        info.response_timeout_ms = 1000;
        REQUIRE(protocol.connect(info));
        mount.set_position(5.0, -23.0);
        // Past the first timeout and its late-byte grace (100 ms serial, 200 ms TCP), within the next 1 s drain.
        mount.hold_next_reply(std::chrono::milliseconds(1600));
        CHECK_THROWS_AS((void)protocol.get_status(), alpacacore::AlpacaException);
        const auto position = protocol.get_position();
        CHECK(std::abs(position.dec_degrees + 23.0) < 1e-5);
        CHECK(std::abs(position.ra_hours - 5.0) < 1e-5);
        CHECK_NOTHROW((void)protocol.get_status());
        protocol.disconnect();
        CHECK_NOTHROW(protocol.flush_input());
    };
    SECTION("TCP") {
        FakeIoptronMount mount("0036", 0.0);
        REQUIRE(mount.ok());
        check_exchange(mount, loopback_endpoint(mount.port()));
    }
    SECTION("serial") {
        PtyIoptronMount mount("0036");
        check_exchange(mount.model(), serial_endpoint(mount.slave_path()));
    }
}

TEST_CASE("iOptron mount wrapper - a position reply of the wrong shape is refused, not parsed",
          "[ioptron][telescope][unit][fake][late-reply]") {
    alpacacore::test::FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::vendor::ioptron::iOptronProtocolWrapper protocol;
    REQUIRE(protocol.connect(loopback_endpoint(mount.port())));
    // A :GLS# reply (23 characters, site longitude first; its latitude field is low enough that the nine digits
    // read as RA are in range), a bad pier digit, a non-digit, an RA of 360 degrees and one digit too many. Each fails
    // one check only.
    const auto reply = GENERATE(std::string("+1740000003600000000000#"), std::string("+0846720000000000091#"),
                                std::string("+084672000000x000001#"), std::string("+0846720012960000001#"),
                                std::string("+08467200000000000011#"));
    mount.set_position_reply(reply);
    CHECK_THROWS_AS((void)protocol.get_position(), alpacacore::AlpacaException);
    mount.set_position_reply("");
    CHECK_NOTHROW((void)protocol.get_position());
    protocol.disconnect();
}

TEST_CASE("iOptron mount wrapper only removes acknowledgment bytes before a signed position",
          "[ioptron][telescope][unit][fake]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    io::iOptronProtocolWrapper protocol;
    REQUIRE(protocol.connect(loopback_endpoint(mount.port())));

    const std::string payload = "+0846720000000000001#";
    mount.set_position_reply("101" + payload);
    const auto pos = protocol.get_position();
    CHECK(pos.dec_degrees == Catch::Approx(23.52));
    CHECK(pos.ra_hours == Catch::Approx(0.0));
    CHECK(pos.pointing_state == 1);
    mount.set_position_reply("10x" + payload);
    CHECK_THROWS_AS((void)protocol.get_position(), alpacacore::AlpacaException);
    protocol.disconnect();
}

// Falsified by: disconnect leaving the lost-link reason in the protocol wrapper.
TEST_CASE("iOptron mount wrapper clears its transport fault on explicit disconnect",
          "[ioptron][telescope][unit][fake][link-loss]") {
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    io::iOptronProtocolWrapper protocol;
    const auto endpoint = loopback_endpoint(mount.port());
    REQUIRE(protocol.connect(endpoint));

    protocol.lose_link("status remained stale");
    CHECK_FALSE(protocol.is_connected());
    CHECK_FALSE(protocol.link_alive());
    CHECK(protocol.link_fault() == "status remained stale");
    protocol.lose_link("later status check");
    CHECK(protocol.link_fault() == "status remained stale");

    protocol.disconnect();
    CHECK(protocol.link_fault().empty());
    CHECK_FALSE(protocol.link_alive());
    REQUIRE(protocol.connect(endpoint));
    CHECK(protocol.link_alive());
    CHECK(protocol.link_fault().empty());
    protocol.disconnect();
}

TEST_CASE("iOptron mount wrapper refuses missing endpoints and preserves the first connected mount",
          "[ioptron][telescope][unit][fake]") {
    io::iOptronProtocolWrapper protocol;
    io::ConnectionInfo missing;
    CHECK_FALSE(protocol.connect(missing));
    missing.type = io::ConnectionType::Network;
    CHECK_FALSE(protocol.connect(missing));

    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    const auto endpoint = loopback_endpoint(mount.port());
    REQUIRE(protocol.connect(endpoint));
    std::string failure;
    CHECK(alpacacore::test::error_code_of([&] { (void)protocol.connect(endpoint); }, &failure) ==
          static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(failure.find("Only one iOptron mount") != std::string::npos);
    CHECK(protocol.get_mount_info().model_code == "0036");
    protocol.disconnect();
}

TEST_CASE("iOptron mount wrapper rejects a partial numeric field in either park coordinate",
          "[ioptron][telescope][unit][fake]") {
    FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    io::iOptronProtocolWrapper protocol;
    REQUIRE(protocol.connect(loopback_endpoint(mount.port())));

    mount.set_park_position_reply("0360000x072000000#");
    require_alpaca_error([&] { (void)protocol.get_park_position(); }, alpacacore::AlpacaError::DriverException);
    mount.set_park_position_reply("0360000007200000x#");
    require_alpaca_error([&] { (void)protocol.get_park_position(); }, alpacacore::AlpacaError::DriverException);
    mount.set_park_position_reply("03600000072000000#");
    const auto park = protocol.get_park_position();
    CHECK(park.altitude_degrees == Catch::Approx(10.0));
    CHECK(park.azimuth_degrees == Catch::Approx(200.0));
    protocol.disconnect();
}

TEST_CASE("iOptron mount wrapper rejects a guide-rate field containing trailing junk",
          "[ioptron][telescope][unit][fake]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    io::iOptronProtocolWrapper protocol;
    REQUIRE(protocol.connect(loopback_endpoint(mount.port())));

    for (const char* reply : {"5x70#", "507x#", "5070x#", "+570#", "50-7#", " 570#"}) {
        CAPTURE(reply);
        mount.set_guide_rate_reply(reply);
        require_alpaca_error([&] { (void)protocol.get_guide_rates(); }, alpacacore::AlpacaError::DriverException);
    }
    mount.set_guide_rate_reply("5070#");
    const auto rates = protocol.get_guide_rates();
    CHECK(rates.first == Catch::Approx(0.50));
    CHECK(rates.second == Catch::Approx(0.70));
    protocol.disconnect();
}

// Rig night 2026-11-22: a plate-solve Sync left a +0.71 degree Dec offset, and at home (Dec 90) the driver then
// reported Dec 90.71. The reported Declination is clamped to -90..90 (the :Sd write already was).
TEST_CASE("iOptron Telescope Driver - a Sync offset never reports a Dec past the pole",
          "[ioptron][telescope][unit][fake][late-reply]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    mount.set_position(6.0, 89.29);
    driver->sync_to_coordinates(6.0, 90.0);  // offset +0.71
    mount.set_position(6.0, 90.0);
    age_past_connect_grace(clock);  // past the connect fast-cache grace and the position TTL
    CHECK(driver->get_declination() == Catch::Approx(90.0));
    mount.set_position(6.0, -89.5);
    driver->sync_to_coordinates(6.0, -90.0);  // offset -0.5
    mount.set_position(6.0, -90.0);
    advance_polling(clock, std::chrono::seconds(2));
    CHECK(driver->get_declination() == Catch::Approx(-90.0));
    driver->set_connected(false);
}

// The same rig night: the last Sync was taken while the link was one reply behind. A position read of the wrong
// shape now fails the Sync instead of storing an offset from it.
TEST_CASE("iOptron Telescope Driver - a Sync whose position read is not a position reply is refused",
          "[ioptron][telescope][unit][fake][late-reply]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    mount.set_position_reply("+1740000003600000000000#");  // a :GLS#-shaped reply
    CHECK(contains(sync_failure(*driver), kReadFailure));
    mount.set_position_reply("");
    CHECK(sync_failure(*driver).empty());
    driver->set_connected(false);
}

// An extra reply already queued on the socket (a stray ack, or a late reply that came after the drain window) is
// discarded before the next command is written, so that command still reads its own reply.
TEST_CASE("iOptron mount wrapper - bytes already queued before a command are discarded over TCP",
          "[ioptron][telescope][unit][fake][late-reply]") {
    alpacacore::test::FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::vendor::ioptron::iOptronProtocolWrapper protocol;
    REQUIRE(protocol.connect(loopback_endpoint(mount.port())));
    // One :GEP# answered with two position replies: the second stays queued.
    mount.set_position_reply("+0000000000000000001#+0000000000000000001#");
    CHECK_NOTHROW((void)protocol.get_position());
    mount.set_position_reply("");
    std::this_thread::sleep_for(std::chrono::milliseconds(100));  // the second reply is on the socket
    CHECK_NOTHROW((void)protocol.get_status());                   // reads its own :GLS# reply, not the queued :GEP# one
    protocol.disconnect();
}

// Issue #2396 (AB-9, AB-8, AB-7): the motion bound watchdog and the async landing gate.
namespace {

// The newest thread of the motion bound watchdog (the async GOTO bound) or of a MoveAxis cap, from the slots' spawn
// seams (every start supersedes the last body of its slot).
struct MotionBoundThread {
    std::mutex mutex;
    std::thread::id id;
    void attach(alpacacore::TelescopeDriver& driver) {
        const auto spawn = [this](std::function<void()> body) {
            std::thread thread(std::move(body));
            std::lock_guard<std::mutex> lock(mutex);
            id = thread.get_id();
            return thread;
        };
        io::seams_for_testing(driver).motion_bound_watchdog_spawn.set(spawn);
        io::seams_for_testing(driver).move_axis_cap_spawn.set(spawn);
    }
    std::thread::id current() {
        std::lock_guard<std::mutex> lock(mutex);
        return id;
    }
};

std::string slewing_failure(alpacacore::TelescopeDriver& driver) {
    try {
        (void)driver.get_slewing();
        return "";
    } catch (const alpacacore::AlpacaException& e) {
        return e.what();
    }
}

}  // namespace

TEST_CASE("iOptron reports a failed Unpark or post-abort tracking write while keeping a healthy link",
          "[ioptron][telescope][unit][fake][command-write-error]") {
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = io::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    std::string message;
    SECTION("an Unpark write reaches no mount") {
        alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> fault(
            EHOSTUNREACH, [](const std::string& cmd) { return cmd == ":MP0#"; });
        fault.arm();
        CHECK(alpacacore::test::error_code_of([&] { driver->unpark(); }, &message) == AlpacaError::DriverException);
        CHECK(message.find("Failed to unpark mount") != std::string::npos);
        CHECK(fault.failed() == 1);
        CHECK(mount.count(":MP0#") == 0);
    }
    SECTION("AbortSlew stops a jog then fails to restore the tracking state written during it") {
        driver->move_axis(0, driver->get_axis_rate_range(0).first);
        driver->set_tracking(false);
        const int writes = mount.count(":ST0#");
        alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> fault(
            EHOSTUNREACH, [](const std::string& cmd) { return cmd == ":ST0#"; });
        fault.arm();
        CHECK(alpacacore::test::error_code_of([&] { driver->abort_slew(); }, &message) == AlpacaError::DriverException);
        CHECK(message.find("stopped the mount but could not restore Tracking") != std::string::npos);
        CHECK(fault.failed() == 1);
        CHECK(mount.count(":Q#") == 1);
        CHECK(mount.count(":ST0#") == writes);
    }
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("iOptron Slewing keeps an unknown asynchronous dispatch failure until a replacement GOTO succeeds",
          "[ioptron][telescope][unit][fake][async-motion]") {
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> fault(0, [](const std::string& command) {
        if (command.starts_with(":SRA")) throw 7;
        return false;
    });
    fault.arm();
    driver->slew_to_coordinates_async(12.0, 20.0);
    const std::string expected = "SlewToCoordinatesAsync failed with an unknown error";
    REQUIRE(wait_until([&] { return contains(slewing_failure(*driver), expected); }));
    CHECK(contains(slewing_failure(*driver), expected));
    CHECK(mount.count(":MS1#") == 0);
    CHECK(driver->get_connected());
    fault.disarm();
    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    CHECK(slewing_failure(*driver).empty());
    driver->set_connected(false);
}

TEST_CASE("iOptron AbortSlew keeps a refused stop verifier visible to Slewing until reconnect",
          "[ioptron][telescope][unit][fake][stop-verify-spawn]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = io::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    std::string reason;
    SECTION("the OS refuses a worker") {
        reason = "could not start a background thread";
        io::seams_for_testing(*driver).stop_verify_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    }
    SECTION("the worker factory reports an unknown failure") {
        reason = "unknown exception";
        io::seams_for_testing(*driver).stop_verify_spawn.set([](std::function<void()>) -> std::thread { throw 7; });
    }
    driver->abort_slew();
    CHECK(mount.count(":Q#") == 1);
    const auto failure = slewing_failure(*driver);
    CHECK(failure.find("The stop could not be verified") != std::string::npos);
    CHECK(failure.find(reason) != std::string::npos);
    CHECK(slewing_failure(*driver) == failure);
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(slewing_failure(*driver).empty());
}

TEST_CASE("iOptron motion bound - a MoveAxis left running past its dead-man is stopped",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    // Decision 0007 rule 9: the stop is a client-visible failure, logged at INFO, never WARN or ERROR.
    std::atomic<int> info_lines{0};
    std::atomic<int> warn_lines{0};
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
            if (component != "iOptron" || message.find("the longest allowed") == std::string_view::npos) return;
            if (level == alpacacore::logging::LogLevel::Info) ++info_lines;
            if (level == alpacacore::logging::LogLevel::Warn || level == alpacacore::logging::LogLevel::Error) {
                ++warn_lines;
            }
        });
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);

    driver->move_axis(0, driver->get_axis_rate_range(0).second);
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(59));
    CHECK(mount.count(":qR#") == 0);
    CHECK(driver->get_slewing());

    advance_polling(clock, std::chrono::seconds(2));
    CHECK(wait_until([&] { return mount.count(":qR#") == 1; }));
    CHECK(mount.count(":Q#") == 0);  // the cap stops its own axis only
    poll_ticks(clock, 4);            // the stop verifies after two still reads 500 ms apart
    CHECK(contains(slewing_failure(*driver), "ran 60 s, the longest allowed"));
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));  // the body has logged and ended
    CHECK(info_lines.load() == 1);
    CHECK(warn_lines.load() == 0);
    driver->abort_slew();  // clears the stored failure
    CHECK(alpacacore::test::slewing_ends_verified(*driver, clock));
    driver->set_connected(false);
}

// #2642: a configured cap stops a MoveAxis at its own time, not at the 60 s default.
TEST_CASE("iOptron motion bound - a configured 20 s cap stops a MoveAxis at 20 s, not 60 s",
          "[ioptron][telescope][unit][fake][goto-safety][motion-limits]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    driver->set_move_axis_time_limit(std::chrono::seconds(20));
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);

    driver->move_axis(0, driver->get_axis_rate_range(0).second);
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(19));
    CHECK(mount.count(":qR#") == 0);
    CHECK(driver->get_slewing());
    advance_polling(clock, std::chrono::seconds(2));
    CHECK(wait_until([&] { return mount.count(":qR#") == 1; }));
    poll_ticks(clock, 4);
    CHECK(contains(slewing_failure(*driver), "ran 20 s, the longest allowed"));
    driver->abort_slew();
    driver->set_connected(false);
}

// #3905: a stop that is not sent, or is sent over a faulted link, says nothing about the axis: the jog keeps Slewing
// and its cap, and the cap stops it.
TEST_CASE("iOptron motion bound - a stop that fails leaves the MoveAxis its cap (#3905)",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);
    driver->move_axis(0, driver->get_axis_rate_range(0).second);
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    int stops = 0;
    SECTION("AbortSlew whose :Q# is not sent") {
        alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> fault(
            EHOSTUNREACH, [](const std::string& command) { return command == ":Q#"; });
        fault.arm();
        CHECK(alpacacore::test::error_code_of([&] { driver->abort_slew(); }) != 0);
        CHECK(fault.failed() == 1);
    }
    SECTION("MoveAxis at rate 0 over a faulted link") {
        mount.set_fail_reads(true);
        for (int i = 0; i < 40 && driver->get_link_fault().empty(); ++i) poll_ticks(clock, 1);
        REQUIRE_FALSE(driver->get_link_fault().empty());
        CHECK(alpacacore::test::error_code_of([&] { driver->move_axis(0, 0.0); }) != 0);
        CHECK(wait_until([&] { return mount.count(":qR#") == 1; }));
        stops = 1;
        mount.set_fail_reads(false);
        for (int i = 0; i < 40 && !driver->get_link_fault().empty(); ++i) poll_ticks(clock, 1);
        REQUIRE(driver->get_link_fault().empty());
    }
    CHECK(driver->get_slewing());
    CHECK(mount.count(":qR#") == stops);
    advance_polling(clock, std::chrono::seconds(61));
    CHECK(wait_until([&] { return mount.count(":qR#") > stops; }));
    poll_ticks(clock, 4);  // the stop verifies after two still reads 500 ms apart
    CHECK(contains(slewing_failure(*driver), "ran 60 s, the longest allowed"));
    driver->abort_slew();
    driver->set_connected(false);
}

// #2856: the cap's stop ends the MoveAxis in the lease book, so a later slew no route started gets the configured
// silence interval.
TEST_CASE("iOptron motion bound - a dead-man stop ends that MoveAxis in the lease book",
          "[ioptron][telescope][unit][fake][goto-safety][move-axis-lease]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);
    auto& book = driver->move_axis_leases();

    const double rate = driver->get_axis_rate_range(0).second;
    driver->move_axis(0, rate);
    book.note_move_axis("client-1", 0, rate, std::chrono::steady_clock::now(), book.generation());
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(59));
    CHECK(book.move_axis_running());
    advance_polling(clock, std::chrono::seconds(2));
    REQUIRE(wait_until([&] { return mount.count(":qR#") == 1; }));
    poll_ticks(clock, 4);
    REQUIRE(contains(slewing_failure(*driver), "ran 60 s, the longest allowed"));  // the cap's verified stop was kept
    CHECK_FALSE(book.move_axis_running());
    driver->set_connected(false);
}

// #2856, #3905: the axis is stopped by the driver, so its MoveAxis ends in the lease book too.
TEST_CASE("iOptron motion bound - a renewal whose cap cannot start ends that MoveAxis in the lease book (#3905)",
          "[ioptron][telescope][unit][fake][goto-safety][move-axis-lease]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    auto& book = driver->move_axis_leases();
    const double rate = driver->get_axis_rate_range(0).second;
    driver->move_axis(0, rate);
    book.note_move_axis("client-1", 0, rate, std::chrono::steady_clock::now(), book.generation());
    io::seams_for_testing(*driver).move_axis_cap_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    require_alpaca_error([&] { driver->move_axis(0, rate); }, alpacacore::AlpacaError::DriverException);
    CHECK(mount.count(":qR#") == 1);
    CHECK_FALSE(book.move_axis_running());
    driver->set_connected(false);
}

TEST_CASE("iOptron motion bound - a MoveAxis renewed before its dead-man keeps running",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);
    const double rate = driver->get_axis_rate_range(0).second;

    driver->move_axis(0, rate);
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(40));
    driver->move_axis(0, rate);  // the client renews its move
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(40));  // 80 s after the first, 40 s after the renewal
    // The first move's body was superseded at its renewal: wait until nothing is left to wake, so the check follows it.
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(mount.count(":qR#") == 0);
    CHECK(driver->get_slewing());

    advance_polling(clock, std::chrono::seconds(20));  // the renewal's own 60 s: the first stop, not yet a resend
    CHECK(wait_until([&] { return mount.count(":qR#") == 1; }));
    driver->set_connected(false);
}

// #2651 (decision 0006 rules 3 and 6): a MoveAxis renewal claims its axis before its rate command, so the dead-man of
// the move it renews sends no stop while the renewal is on the wire, even when the first move's 60 s passes then. A
// Dec renewal reads the pier side (:GEP#) inside its exchange; the fake holds that reply on a gate while virtual time
// passes the first move's 60 s, then releases it.
TEST_CASE("iOptron motion bound - a renewal that lands as the dead-man fires is not stopped by the old one",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    const double rate = driver->get_axis_rate_range(1).second;
    const auto stops = [&] { return mount.count(":Q#") + mount.count(":qR#") + mount.count(":qD#"); };

    driver->move_axis(1, rate);
    advance_polling(clock, std::chrono::seconds(59));
    REQUIRE(stops() == 0);
    std::optional<std::string> renewal_error;
    {
        alpacacore::test::ConnectHoldGate gate;
        mount.hold_next_reply(std::chrono::seconds(1));  // waits on the gate, not the second
        std::thread renewal([&] {
            try {
                driver->move_axis(1, rate);
            } catch (const std::exception& ex) {
                renewal_error = ex.what();
            }
        });
        const bool held = gate.wait_entered(std::chrono::seconds(5));
        clock.advance(std::chrono::seconds(2));  // 61 s: the first move's dead-man is due mid-renewal
        gate.release();
        renewal.join();
        REQUIRE(held);
    }
    REQUIRE_FALSE(renewal_error.has_value());
    advance_polling(clock, std::chrono::seconds(5));
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(stops() == 0);
    CHECK(driver->get_slewing());
    driver->set_connected(false);
}

// #2651 (DIFFERENCE 1): the cap is per axis. A jog on the other axis no longer renews this axis's cap, so a client
// cannot keep axis 0 running by jogging axis 1 every 50 s. Each cap stops its own axis with :qR# or :qD#; the first
// stop leaves Tracking alone while the other axis jogs, and the second, with both idle, restores it.
// Falsified by: ioptron_telescope_driver.cpp move_axis_under_lock() arming one window for both axes again (the :qR#
// check fails: nothing goes out at 61 s), or the cap stopping with :Q# (the :Q# and :qD# checks fail).
TEST_CASE("iOptron motion bound - a jog on the other axis does not renew this axis's cap",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);

    driver->move_axis(0, driver->get_axis_rate_range(0).second);
    REQUIRE(clock.wait_for_waiter_thread(cap.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(40));
    driver->move_axis(1, driver->get_axis_rate_range(1).second);  // 40 s in: renews its own axis only
    REQUIRE(clock.wait_for_waiter_thread(cap.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(19));  // 59 s
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(mount.count(":qR#") + mount.count(":qD#") + mount.count(":Q#") == 0);

    advance_polling(clock, std::chrono::seconds(2));  // 61 s: axis 0's 60 s has passed, axis 1's has 39 s to go
    CHECK(wait_until([&] { return mount.count(":qR#") == 1; }));
    poll_ticks(clock, 4);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(mount.count(":qD#") == 0);
    CHECK(mount.count(":Q#") == 0);
    CHECK(mount.count(":ST1#") == 0);  // axis 1 still jogs: Tracking stays as the jog left it
    CHECK(contains(slewing_failure(*driver), "ran 60 s, the longest allowed"));

    advance_polling(clock, std::chrono::seconds(40));  // 101 s: axis 1's own 60 s
    CHECK(wait_until([&] { return mount.count(":qD#") == 1; }));
    poll_ticks(clock, 4);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(mount.count(":qR#") == 1);  // no second stop on axis 0
    CHECK(mount.count(":Q#") == 0);
    CHECK(mount.count(":ST1#") == 1);  // both idle: the tracking state from before the first move comes back
    driver->abort_slew();              // clears the stored failure
    CHECK(alpacacore::test::slewing_ends_verified(*driver, clock));
    driver->set_connected(false);
}

// #2651 (DIFFERENCE 3 and 4): the cap's stop is verified, resent up to 3 times in 3 s, and a mount that still reports
// motion then leaves kStopNotVerifiedText for Slewing, with no further retry; the flag stays set.
// Falsified by: ioptron_telescope_driver.cpp keeping the single blind :Q# (the :qR# counts fail), resending until the
// mount stops (the count after 30 s more fails), or clearing the axis flag on an unverified stop (Slewing then reads
// false after AbortSlew's frame is stale).
TEST_CASE("iOptron MoveAxis - a cap stop the mount ignores is sent 3 times and Slewing raises it",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    for (const int motion : {2, 4}) {  // slewing, and a meridian flip (#3898)
        CAPTURE(motion);
        FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
        REQUIRE(mount.ok());
        mount.set_system_status(1);
        FakeTaskClock clock;
        auto driver = hold_driver(mount, clock);
        age_past_connect_grace(clock);
        MotionBoundThread cap;
        cap.attach(*driver);

        driver->move_axis(0, driver->get_axis_rate_range(0).second);
        REQUIRE(clock.wait_for_waiter_thread(cap.current(), std::chrono::seconds(5)));
        advance_polling(clock, std::chrono::seconds(59));
        mount.set_system_status(motion);  // the mount keeps reporting motion whatever it is sent
        advance_polling(clock, std::chrono::seconds(2));
        CHECK(wait_until([&] { return mount.count(":qR#") == 1; }));
        poll_ticks(clock, 5);
        CHECK(mount.count(":qR#") == 2);  // a round is 1 s
        poll_ticks(clock, 8);
        REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
        CHECK(mount.count(":qR#") == 3);
        const std::string failure = slewing_failure(*driver);
        CHECK(contains(failure, "ran 60 s, the longest allowed"));
        CHECK(contains(failure, alpacacore::util::kStopNotVerifiedText));

        advance_polling(clock, std::chrono::seconds(30));
        CHECK(mount.count(":qR#") == 3);  // no retry without end
        CHECK(mount.count(":Q#") == 0);
        CHECK(
            contains(slewing_failure(*driver), alpacacore::util::kStopNotVerifiedText));  // kept until the next command

        mount.set_system_status(1);
        driver->abort_slew();
        CHECK(slewing_failure(*driver).empty());
        CHECK(alpacacore::test::slewing_ends_verified(*driver, clock));
        driver->set_connected(false);
    }
}

// #2651 (decision 0006 rule 2 fail closed): a MoveAxis whose cap the slot refuses is not left running with no
// dead-man: the axis is stopped and the call fails.
// Falsified by: ioptron_telescope_driver.cpp move_axis_cap_body()'s emergency stop sending nothing (the move then
// runs on with no cap: the :qR# fails).
TEST_CASE("iOptron motion bound - a MoveAxis whose cap cannot start is stopped and fails",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    io::seams_for_testing(*driver).move_axis_cap_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });

    require_alpaca_error([&] { driver->move_axis(0, driver->get_axis_rate_range(0).second); },
                         alpacacore::AlpacaError::DriverException);
    CHECK(mount.count(":qR#") == 1);
    CHECK(slewing_failure(*driver).empty());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("iOptron refuses to confirm an emergency MoveAxis stop that never reached the mount",
          "[ioptron][telescope][unit][fake][cap-fallback-refused]") {
    FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    io::seams_for_testing(*driver).move_axis_cap_spawn.set(
        [](std::function<void()>) -> std::thread { throw std::runtime_error("cap worker unavailable"); });
    alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> fault(
        EHOSTUNREACH, [](const std::string& command) { return command == ":qR#"; });
    fault.arm();
    std::string message;
    const auto result =
        alpacacore::test::error_code_of([&] { driver->move_axis(0, driver->get_axis_rate_range(0).second); }, &message);
    CHECK(result == alpacacore::AlpacaError::DriverException);
    CHECK(fault.failed() == 1);
    CHECK(mount.count(":mw#") == 1);
    CHECK(mount.count(":qR#") == 0);
    CHECK(contains(message, "cap worker unavailable"));
    CHECK_FALSE(contains(message, "the axis was stopped"));
    CHECK(contains(message, "stop failed"));
    fault.disarm();
    driver->move_axis(0, 0.0);
    CHECK(mount.count(":qR#") == 1);
    driver->set_connected(false);
}

// Issue #2769: the GOTO from RA 0 h, Dec 0 to RA 12 h, Dec 20 under the fake's south pole site gets 2 x 200 degrees
// (the Dec axis over the pole) / 6 degree/s + 10 s = 76.7 s, not the flat 300 s.
TEST_CASE("iOptron motion bound - an async GOTO still slewing at its deadline is stopped with no client polling",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);  // the mount never reports the GOTO done
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(75));
    CHECK(mount.count(":Q#") == 0);

    advance_polling(clock, std::chrono::seconds(2));
    CHECK(wait_until([&] { return mount.count(":Q#") == 1; }));
    CHECK(contains(slewing_failure(*driver), "did not end within 77 s"));
    driver->set_connected(false);
}

TEST_CASE("iOptron motion bound - an async GOTO that landed is left alone past its deadline",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    const int status_reads = mount.count(":GLS#");
    advance_polling(clock, std::chrono::seconds(301));  // nobody polled; the mount reads tracking (1)
    // The body's status read at the bound comes before its decision: wait for it, then for the body to end, so the
    // negative check below follows the decision.
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(mount.count(":GLS#") > status_reads);
    REQUIRE(wait_until([&] { return !io::motion_bound_watchdog_running_for_testing(*driver); }));
    CHECK(mount.count(":Q#") == 0);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// Issue #2769: a GOTO gets its own deadline, 2 x its longest axis turn / the top axis rate (6 degree/s) + 10 s, not
// the flat 300 s. From RA 0 h to RA 6 h at Dec -80 under the fake's south pole site, the longest turn is the RA
// axis's 90 degrees (either route; over the pole the Dec axis turns only 20), so the deadline is 40 s.
TEST_CASE("iOptron GOTO deadline - a short async GOTO that never arrives is stopped at its own deadline",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    mount.set_position(0.0, -80.0);
    mount.ignore_stops(0);  // modelled motion: the GOTO runs (status 2, the RA moves) until a :Q# stops it
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(6.0, -80.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(39));
    CHECK(mount.count(":Q#") == 0);
    CHECK(mount.moving());

    advance_polling(clock, std::chrono::seconds(2));
    CHECK(wait_until([&] { return mount.count(":Q#") == 1; }));
    // The fake logs the :Q# before it stops its motion (#3149): wait for the stop, as for the count.
    CHECK(wait_until([&] { return !mount.moving(); }));
    const double stopped_ra = mount.ra_hours();
    CHECK(contains(slewing_failure(*driver), "did not end within 40 s"));
    advance_polling(clock, std::chrono::seconds(5));
    // The position stays where the stop left it.
    CHECK(mount.ra_hours() == stopped_ra);
    CHECK(contains(slewing_failure(*driver), "did not end within 40 s"));  // kept until the next command
    driver->set_connected(false);
}

// Issue #2769: the deadline covers the meridian-flip route. The same GOTO is about 15 degrees on the sky, so a
// great-circle deadline (2 x 15 / 6 + 10 = 15 s) would stop a mount that flips; the axis-turn deadline is 40 s. A
// GOTO that lands at 30 s is not stopped.
TEST_CASE("iOptron GOTO deadline - an async GOTO that arrives within its deadline is not stopped",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    mount.set_position(0.0, -80.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(6.0, -80.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);  // slewing for 30 s
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(30));
    mount.set_system_status(1);  // landed on the target, tracking
    // Past the 40 s deadline.
    advance_polling(clock, std::chrono::seconds(15));
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(wait_until([&] { return !io::motion_bound_watchdog_running_for_testing(*driver); }));
    CHECK(mount.count(":Q#") == 0);
    CHECK(slewing_failure(*driver).empty());
    CHECK_FALSE(driver->get_slewing());
    CHECK(std::abs(mount.ra_hours() - 6.0) < 1e-6);
    CHECK(std::abs(mount.dec_degrees() + 80.0) < 1e-6);
    driver->set_connected(false);
}

// Issue #2769: the hand controller can lower the maximum slewing speed (:GSR# reads 7, 256x sidereal, 1.07
// degree/s). The same 90 degree GOTO then takes about 84 s, so the deadline comes from the speed the mount reports
// (2 x 90 / 1.07 + 10 = 179 s), not the 6 degree/s top rate (40 s). A :GSR# that cannot be read gives the 300 s cap.
TEST_CASE("iOptron GOTO deadline - a mount set to a lower maximum slewing speed is not stopped before it arrives",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    int speed_reads = 2;  // at connect and for the GOTO
    SECTION("256x maximum") { mount.set_max_slew_speed_reply("7#"); }
    SECTION(":GSR# unanswered") {
        mount.set_max_slew_speed_reply("");
        speed_reads = 1;  // not asked again: every GOTO would wait out the reply timeout
    }
    mount.set_system_status(1);
    mount.set_position(0.0, -80.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(6.0, -80.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    CHECK(mount.count(":GSR#") == speed_reads);
    mount.set_system_status(2);  // slewing for 90 s at the lower speed
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(90));
    CHECK(mount.count(":Q#") == 0);
    mount.set_system_status(1);                       // landed on the target, tracking
    advance_polling(clock, std::chrono::seconds(6));  // two polls: the HAE16 settle pair (#3449)
    CHECK(mount.count(":Q#") == 0);
    CHECK(slewing_failure(*driver).empty());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// The speed can be lowered on the hand controller while the driver is connected. Every GOTO reads :GSR# again, so its
// deadline follows the speed the mount slews at now (256x: 179 s or more), not the one read at connect (40 s, at most
// 70 s for the Alt/Az target). A read that fails or is not understood gives that GOTO the 300 s cap.
TEST_CASE("iOptron GOTO deadline - a maximum slewing speed lowered after the connect lengthens the next deadline",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    mount.set_position(0.0, -80.0);
    std::string speed_reply = "7#";
    bool alt_az = false;
    SECTION("256x, equatorial") {}
    SECTION("256x, Alt/Az") {
        alt_az = true;
        mount.set_system_status(0);  // an Alt/Az slew needs Tracking off
    }
    SECTION("a reply the driver does not know") { speed_reply = "5#"; }
    SECTION(":GSR# unanswered") { speed_reply = ""; }
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);

    mount.set_max_slew_speed_reply(speed_reply);  // changed on the hand controller
    if (alt_az) {
        REQUIRE_NOTHROW(driver->slew_to_alt_az_async(80.0, 120.0));
    } else {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(6.0, -80.0));
    }
    REQUIRE(wait_until([&] { return mount.count(":MS1#") == 1; }));
    mount.set_system_status(2);  // slewing for 90 s at the lower speed
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(90));
    CHECK(mount.count(":Q#") == 0);
    CHECK(slewing_failure(*driver).empty());
    mount.set_system_status(alt_az ? 0 : 1);          // landed on the target
    advance_polling(clock, std::chrono::seconds(6));  // two polls: the HAE16 settle pair (#3449)
    if (alt_az) advance_polling(clock, std::chrono::seconds(6));  // the correcting GOTO lands too (#4016)
    CHECK(mount.count(":Q#") == 0);
    CHECK(slewing_failure(*driver).empty());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// The longer deadline is still a deadline: a GOTO that never arrives is stopped at it, and the error names it.
TEST_CASE("iOptron GOTO deadline - a GOTO that never arrives at a lowered speed is stopped at the longer deadline",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    mount.set_position(0.0, -80.0);
    mount.ignore_stops(0);  // modelled motion: the GOTO runs (status 2, the RA moves) until a :Q# stops it
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);

    mount.set_max_slew_speed_reply("7#");
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(6.0, -80.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(177));
    CHECK(mount.count(":Q#") == 0);
    CHECK(mount.moving());

    advance_polling(clock, std::chrono::seconds(3));
    CHECK(wait_until([&] { return mount.count(":Q#") == 1; }));
    CHECK_FALSE(mount.moving());
    CHECK(contains(slewing_failure(*driver), "did not end within 179 s"));
    driver->set_connected(false);
}

// A speed raised on the hand controller never shortens the deadline already armed for the GOTO that finds it out (the
// watchdog may be waiting for it); the next GOTO gets the shorter one.
TEST_CASE("iOptron GOTO deadline - a maximum slewing speed raised after the connect shortens the next GOTO's deadline",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    mount.set_position(0.0, -80.0);
    mount.set_max_slew_speed_reply("7#");
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);

    mount.set_max_slew_speed_reply("9#");
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(6.0, -80.0));
    REQUIRE(wait_until([&] { return mount.count(":MS1#") == 1; }));
    mount.set_system_status(2);
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(60));
    CHECK(mount.count(":Q#") == 0);
    mount.set_system_status(1);                       // landed on the target, tracking
    advance_polling(clock, std::chrono::seconds(6));  // two polls: the HAE16 settle pair (#3449)
    REQUIRE_FALSE(driver->get_slewing());

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(0.0, -80.0));
    REQUIRE(wait_until([&] { return mount.count(":MS1#") == 2; }));
    mount.set_system_status(2);  // never arrives
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(42));
    CHECK(wait_until([&] { return mount.count(":Q#") >= 1; }));
    CHECK(contains(slewing_failure(*driver), "did not end within 40 s"));
    driver->set_connected(false);
}

TEST_CASE("iOptron async landing gate - Slewing stays true until two position reads agree",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);  // HEM27: no GOTO trim reads
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_position(11.9, 19.0);  // the status lies: the mount still moves, 1.6 degrees out
    // The poll samples every 250 ms, and the gate takes a position sample from each tick past the 2 s dispatch hold
    // (the status reads tracking, not slewing).
    advance_polling(clock, std::chrono::seconds(5));
    CHECK(driver->get_slewing());     // first sample
    mount.set_position(11.99, 20.0);  // about 500 arcsec out: not on target, not a far miss
    poll_ticks(clock, 1);
    CHECK(driver->get_slewing());  // 250 ms after the first sample: under the 500 ms gap, no new sample
    poll_ticks(clock, 1);
    CHECK(driver->get_slewing());  // moved since the first sample
    poll_ticks(clock, 1);
    CHECK(driver->get_slewing());  // agrees, but under the 500 ms gap
    poll_ticks(clock, 1);
    CHECK_FALSE(driver->get_slewing());  // two samples 500 ms apart agree: landed
    CHECK_FALSE(driver->get_slewing());
    CHECK(mount.count(":Q#") == 0);
    driver->set_connected(false);
}

TEST_CASE("iOptron async landing gate - a GOTO that came to rest far from the target raises",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/3600.0);  // lands 1 degree of RA east
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    advance_polling(clock, std::chrono::seconds(5));
    CHECK(driver->get_slewing());
    poll_ticks(clock, 2);  // the second sample, 500 ms after the first: it agrees, and it is far off
    const std::string failure = slewing_failure(*driver);
    CHECK(contains(failure, "from the target"));
    CHECK(contains(slewing_failure(*driver), "from the target"));  // kept until AbortSlew or a new initiator
    CHECK(mount.count(":Q#") == 0);                                // at rest: no stop
    driver->abort_slew();
    CHECK(slewing_failure(*driver).empty());
    driver->set_connected(false);
}

// Decision 0022 rules 2 and 3 (#3328): the mount, not the 2 s window, ends the GOTO. Once a status showed the mount
// moving, the first stopped status lands it and clears the window, so a PulseGuide right after is not refused. A
// stopped status before any motion still waits for the window ("the GOTO's window runs 2 s from its :MS1#").
TEST_CASE("iOptron hold window - a GOTO lands on the mount's stopped status before the 2 s hold ends",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);  // HEM27: no GOTO trim
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);
    poll_ticks(clock, 4);
    CHECK(driver->get_slewing());
    mount.set_system_status(1);  // landed on the target, tracking: 1.25 s after the GOTO
    poll_ticks(clock, 1);
    CHECK_FALSE(driver->get_slewing());
    REQUIRE_NOTHROW(driver->pulse_guide(0, 500));  // no window left to refuse it
    CHECK(driver->get_is_pulse_guiding());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// The same for a Park: it lands on the parked status (6) after a status showed it moving, not when the window ends.
TEST_CASE("iOptron hold window - a Park lands on the mount's parked status before the 2 s hold ends",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->park();
    REQUIRE(mount.count(":MP1#") == 1);
    mount.set_system_status(2);
    poll_ticks(clock, 4);
    CHECK(driver->get_slewing());
    mount.set_system_status(6);
    poll_ticks(clock, 1);
    CHECK_FALSE(driver->get_slewing());
    CHECK(driver->get_at_park());
    driver->set_connected(false);
}

// A GOTO that landed after the last poll: the PulseGuide gate reads the mount inside the window too, and a status
// already showed motion, so the pulse sees the stopped status and is accepted instead of being refused until the window
// ends.
TEST_CASE("iOptron hold window - a PulseGuide after an unpolled landing inside the hold reads the mount",
          "[ioptron][telescope][unit][fake][hold-window]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);  // HEM27: no GOTO trim
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);
    poll_ticks(clock, 1);
    mount.set_system_status(1);  // landed after the last poll, 250 ms after the GOTO
    REQUIRE_NOTHROW(driver->pulse_guide(0, 500));
    CHECK(driver->get_is_pulse_guiding());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// An early landing still goes through the landing gate: a mount that stopped far from its target is a failure, not a
// landing, and it is raised before the 2 s window would have ended.
TEST_CASE("iOptron hold window - a GOTO that stops far from its target inside the hold is a failure",
          "[ioptron][telescope][unit][fake][hold-window][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/3600.0);  // lands 1 degree of RA east
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);
    poll_ticks(clock, 2);
    mount.set_system_status(1);
    poll_ticks(clock, 3);  // two position samples 500 ms apart: they agree, far off, 1.25 s after the GOTO
    CHECK(contains(slewing_failure(*driver), "from the target"));
    CHECK(mount.count(":Q#") == 0);  // at rest: no stop
    driver->abort_slew();
    driver->set_connected(false);
}

// A meridian flip (status 4) is motion, so it lands nothing however long after the command it reads (#3898), and a
// flip still reported at the Park's 300 s bound is stopped like a slew: a still position does not verify that stop
// while the status reads 4, so it is sent 3 times and Slewing raises kStopNotVerifiedText.
TEST_CASE("iOptron pre-motion guard - a Park in a meridian flip runs until it lands or its bound stops it (#3898)",
          "[ioptron][telescope][unit][fake][hold-window][goto-safety]") {
    for (const bool lands : {true, false}) {
        CAPTURE(lands);
        FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
        REQUIRE(mount.ok());
        FakeTaskClock clock;
        auto driver = hold_driver(mount, clock);
        alpacacore::test::MotionWorker check;
        io::seams_for_testing(*driver).stop_verify_spawn.set(check.spawn());
        age_past_connect_grace(clock);
        MotionBoundThread watchdog;
        watchdog.attach(*driver);

        driver->park();
        REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
        mount.set_system_status(4);
        poll_ticks(clock, 12);  // 3 s, past the guard
        CHECK(driver->get_slewing());
        if (lands) {
            mount.set_system_status(6);
            poll_ticks(clock, 1);
            CHECK_FALSE(driver->get_slewing());
            CHECK(driver->get_at_park());
        } else {
            advance_polling(clock, alpacacore::util::park_time_budget());
            CHECK(wait_until([&] { return mount.count(":Q#") == 1; }));
            CHECK(contains(slewing_failure(*driver), "The park did not end within"));
            REQUIRE(check.parked(clock));
            advance_verify_for(clock, std::chrono::seconds(4));  // the check's 3 s budget
            CHECK(mount.count(":Q#") == 3);
            // Slewing reports both failures, the first cause first (#4146).
            const std::string failure = slewing_failure(*driver);
            CHECK(failure.find("The park did not end within") == 0);
            CHECK(failure.ends_with(std::string("; ") + alpacacore::util::kStopNotVerifiedText));
        }
        driver->set_connected(false);
    }
}

// A flip that starts while the landing gate samples a stopped GOTO holds the gate: no far miss is stored in the flip.
TEST_CASE("iOptron landing gate - a meridian flip after the first stopped status holds the landing (#3898)",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/3600.0);  // lands 1 degree of RA east
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);
    poll_ticks(clock, 2);
    mount.set_system_status(1);
    poll_ticks(clock, 1);  // the gate's first sample
    mount.set_system_status(4);
    poll_ticks(clock, 4);
    CHECK(slewing_failure(*driver).empty());
    CHECK(driver->get_slewing());
    mount.set_system_status(1);
    poll_ticks(clock, 1);
    CHECK(contains(slewing_failure(*driver), "from the target"));
    driver->abort_slew();
    driver->set_connected(false);
}

// #3898: a meridian flip (status 4) is Slewing while it carries the driver's GOTO, one under a stopped jog too. A flip
// the firmware starts by itself is not: Slewing arms the client-silence watchdog, whose stop would end it half way.
TEST_CASE("iOptron Slewing - a meridian flip reads as Slewing only under the driver's own GOTO (#3898)",
          "[ioptron][telescope][unit][fake][goto-safety][watchdog]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    REQUIRE_FALSE(driver->get_slewing());

    SECTION("a GOTO under a stopped jog, then AbortSlew") {
        driver->slew_to_coordinates_async(12.0, 20.0);
        REQUIRE(wait_for_goto_dispatch(mount));
        driver->move_axis(0, 15.0 / 3600.0);
        driver->move_axis(0, 0.0);
        mount.set_system_status(4);
        poll_ticks(clock, 1);
        CHECK(driver->get_slewing());
        require_alpaca_error([&] { driver->pulse_guide(0, 500); }, alpacacore::AlpacaError::InvalidOperation);
        driver->abort_slew();
        mount.set_system_status(1);  // stopped
        CHECK(alpacacore::test::slewing_ends_verified(*driver, clock));
    }
    SECTION("a flip the firmware started, with no client") {
        const auto start = clock.now();
        driver->note_client_activity(start);
        const int stops = mount.count(":Q#") + mount.count(":qR#") + mount.count(":qD#");
        mount.set_system_status(4);
        poll_ticks(clock, 1);
        CHECK_FALSE(driver->get_slewing());
        CHECK(driver->get_tracking());
        CHECK_FALSE(driver->stop_motion_if_client_silent(start + std::chrono::seconds(31), std::chrono::seconds(30)));
        CHECK(mount.count(":Q#") + mount.count(":qR#") + mount.count(":qD#") == stops);
    }
    driver->set_connected(false);
}

namespace {

// Runs @p call (a slew initiator) and returns the error_code() it throws, or 0 when it is accepted. A synchronous slew
// that is accepted blocks on the fake clock: the clock is stepped, and the slew aborted, until it returns.
int slew_refusal_code(FakeIoptronMount& mount, FakeTaskClock& clock, alpacacore::TelescopeDriver& driver,
                      const std::function<void()>& call) {
    auto done = std::async(std::launch::async, [&]() -> int {
        try {
            call();
        } catch (const alpacacore::AlpacaException& e) {
            return e.error_code();
        } catch (const std::exception&) {
            return -1;
        }
        return 0;
    });
    const auto real_bound = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    bool aborted = false;
    while (done.wait_for(std::chrono::milliseconds(2)) != std::future_status::ready &&
           std::chrono::steady_clock::now() < real_bound) {
        if (!aborted && mount.count(":MS1#") > 0) {
            driver.abort_slew();
            aborted = true;
        }
        advance_polling(clock, std::chrono::milliseconds(100));
    }
    REQUIRE(done.wait_for(std::chrono::seconds(0)) == std::future_status::ready);
    const int code = done.get();
    return aborted && code != 0 ? 0 : code;  // an aborted slew was accepted: what ended it does not count
}

}  // namespace

// A Sync near one pole leaves a 2 degree Dec offset; a GOTO near the other pole then asks the mount for a physical Dec
// past +-90. The wrapper clamps the :Sd write to the pole, the mount moves there, and the landing gate fails the GOTO
// 1.5 degrees short. A target the offset model cannot reach is refused with InvalidOperation from the call, before
// the mount moves, on SlewToCoordinates and SlewToCoordinatesAsync alike.
// Falsified by: ioptron_telescope_driver.cpp slew_to_coordinates_async() or slew_to_coordinates() dispatching
// phys_dec = dec - offset with no range check (the InvalidOperation and :MS1# checks fail).
TEST_CASE(
    "iOptron Telescope Driver - a GOTO whose Sync-corrected Dec is past the pole is refused before the mount moves",
    "[ioptron][telescope][unit][fake][goto-safety]") {
    struct Pole {
        double mount_dec, sync_dec, goto_dec;
    };
    const auto pole = GENERATE(Pole{86.0, 88.0, -89.5}, Pole{-86.0, -88.0, 89.5});
    const bool synchronous = GENERATE(false, true);
    CAPTURE(pole.mount_dec, pole.sync_dec, pole.goto_dec, synchronous);
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    mount.set_position(12.0, pole.mount_dec);
    driver->sync_to_coordinates(12.0, pole.sync_dec);
    const int code = slew_refusal_code(mount, clock, *driver, [&] {
        if (synchronous) {
            driver->slew_to_coordinates(12.0, pole.goto_dec);
        } else {
            driver->slew_to_coordinates_async(12.0, pole.goto_dec);
        }
    });
    CHECK(code == static_cast<int>(alpacacore::AlpacaError::InvalidOperation));
    CHECK(mount.count(":MS1#") == 0);
    driver->abort_slew();
    driver->set_connected(false);
}

// The same refusal for an Alt/Az GOTO: on a made-up site at 40 S, Alt 39.5 Az 180 is Dec -89.5, and a +2 degree Sync
// offset puts the GOTO at -91.5. Both Alt/Az initiators refuse it with InvalidOperation from the call, as the
// equatorial ones do; the async one used to accept it and raise the refusal only through Slewing.
//
// Falsified by: ioptron_telescope_driver.cpp slew_to_alt_az_async() checking the pole only in its slew body, or
// slew_to_alt_az() dispatching with no physical_goto_dec_locked() check (the InvalidOperation and :MS1# checks fail).
TEST_CASE("iOptron Telescope Driver - an Alt/Az GOTO whose Sync-corrected Dec is past the pole is refused by the call",
          "[ioptron][telescope][unit][fake][goto-safety][altaz-sync-offset]") {
    const bool synchronous = GENERATE(false, true);
    CAPTURE(synchronous);
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_gps(0, -40.0, 170.0);
    mount.set_system_status(0);  // stopped, Tracking off: an Alt/Az slew needs it
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    driver->set_utc_date(std::chrono::system_clock::from_time_t(1700000000));  // Az 180 is the meridian at any time
    age_past_connect_grace(clock);

    mount.set_position(12.0, 86.0);
    driver->sync_to_coordinates(12.0, 88.0);
    const int code = slew_refusal_code(mount, clock, *driver, [&] {
        if (synchronous) {
            driver->slew_to_alt_az(39.5, 180.0);
        } else {
            driver->slew_to_alt_az_async(39.5, 180.0);
        }
    });
    CHECK(code == static_cast<int>(alpacacore::AlpacaError::InvalidOperation));
    CHECK(mount.count(":MS1#") == 0);
    driver->abort_slew();
    driver->set_connected(false);
}

// The pole check needs the session's Sync offset, so it is a state-dependent value check and runs after the state
// gate, like the Sync bound: a parked mount with an offset that would put the target past the pole still answers
// InvalidWhileParked, not InvalidOperation.
// Falsified by: ioptron_telescope_driver.cpp slew_to_coordinates_async() or slew_to_coordinates() calling
// physical_goto_dec_locked() before util::check_equatorial_slew_state() (the code is InvalidOperation).
TEST_CASE("iOptron Telescope Driver - a parked mount refuses a past-the-pole GOTO as parked, not as a bad target",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const bool synchronous = GENERATE(false, true);
    CAPTURE(synchronous);
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    mount.set_position(12.0, 86.0);
    driver->sync_to_coordinates(12.0, 88.0);
    mount.set_system_status(6);  // parked
    age_past_connect_grace(clock);
    REQUIRE(driver->get_at_park());
    const int code = slew_refusal_code(mount, clock, *driver, [&] {
        if (synchronous) {
            driver->slew_to_coordinates(12.0, -89.5);
        } else {
            driver->slew_to_coordinates_async(12.0, -89.5);
        }
    });
    CHECK(code == static_cast<int>(alpacacore::AlpacaError::InvalidWhileParked));
    CHECK(mount.count(":MS1#") == 0);
    driver->set_connected(false);
}

TEST_CASE("iOptron async landing gate - a failed position read keeps Slewing true",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/300.0);  // off the target, inside the far miss
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    advance_polling(clock, std::chrono::seconds(5));
    CHECK(driver->get_slewing());       // first sample
    mount.fail_next_position_reads(1);  // the next :GEP# read fails, status reads still answer
    poll_ticks(clock, 1);
    CHECK(driver->get_slewing());  // a failed poll is no sample: the frame on hand says the GOTO is still unsettled
    CHECK(driver->get_link_fault().empty());  // one failed poll is no latch
    poll_ticks(clock, 1);
    CHECK_FALSE(driver->get_slewing());  // the next good sample, 500 ms after the first, agrees with it
    driver->set_connected(false);
}

TEST_CASE("iOptron async landing gate - a mount that never settles is stopped at its deadline",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/300.0);  // off the target, inside the far miss
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    // Refused: the case is about the gate's own bound, read by a client poll, not the watchdog's status read.
    io::seams_for_testing(*driver).motion_bound_watchdog_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_position_drift_per_read(100.0);  // reads stopped, but the position never settles
    advance_polling(clock, std::chrono::seconds(5));
    CHECK(driver->get_slewing());
    poll_ticks(clock, 2);
    CHECK(driver->get_slewing());
    advance_polling(clock, std::chrono::seconds(300));
    // The bound's text, or, once the stop check (#2760) has resent its stops to a position that never reads still,
    // the check's own failure.
    const std::string failure = slewing_failure(*driver);
    CHECK((contains(failure, "did not settle within 77 s") || contains(failure, "still reports motion")));
    CHECK(mount.count(":Q#") >= 1);
    CHECK(mount.count(":Q#") <= 3);  // the bound's stop and at most two resends
    driver->set_connected(false);
}

// Issue #2760: the landing gate's own deadline stop (sent by the state poll, not the watchdog) is verified too.
// Issue #2769: the GOTO from RA 0 h, Dec 0 to RA 12 h, Dec 20 under the fake's south pole site gets 2 x 200 degrees
// (the Dec axis over the pole) / 6 degree/s + 10 s = 76.7 s, not the flat 300 s.
TEST_CASE("iOptron async landing gate - a deadline stop the mount ignored once is sent again",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/300.0);
    REQUIRE(mount.ok());
    mount.status_lies_until_stable();  // reads stopped while the position runs: the landing gate holds it
    mount.ignore_stops(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    alpacacore::test::MotionWorker check;
    io::seams_for_testing(*driver).stop_verify_spawn.set(check.spawn());
    age_past_connect_grace(clock);
    io::seams_for_testing(*driver).motion_bound_watchdog_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });

    const int restores_before = mount.count(":ST1#");
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    advance_polling(clock, std::chrono::seconds(6));
    CHECK(driver->get_slewing());
    poll_ticks(clock, 3);
    CHECK(driver->get_slewing());
    advance_polling(clock, std::chrono::seconds(70));  // the state poll runs the landing gate to its bound
    CHECK(contains(slewing_failure(*driver), "did not settle within 77 s"));
    REQUIRE(mount.count(":Q#") >= 1);  // the stop check may already have sent its resend while the clock ran on
    REQUIRE(check.parked(clock));
    CHECK(advance_verify_until(clock, [&] { return mount.count(":Q#") >= 2; }));
    // Issue #2762: the equatorial GOTO's verified stop ends with Tracking on.
    CHECK(advance_verify_until(clock, [&] { return mount.count(":ST1#") == restores_before + 1; }));
    driver->set_connected(false);
}

// Issue #3449 (HAE29C EQ, 7.0.0~beta2, ConformU 4.6.0-rc.1 SyncToCoordinates): the status reads stopped about 0.3 s
// before the final RA creep of a GOTO ends. The first stopped sample was 1.2 arcsec from the target (under the 5 arcsec
// trim floor), the next 13.65 arcsec east, and the mount then stayed there. Landing on the first stopped status left
// the GOTO 14 arcsec east with no trim; the settle gate waits for two samples 500 ms apart that agree, then trims the
// settled residual once and lands on the target.
TEST_CASE("iOptron settle gate - a HAE29C GOTO that reads stopped while RA still creeps trims the settled residual",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/1.2);  // the first stopped sample of the trace
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    const auto east_of_target = [](double arcsec) { return 12.0 + arcsec / (15.0 * 3600.0); };

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);  // slewing
    poll_ticks(clock, 2);
    CHECK(driver->get_slewing());
    mount.set_system_status(1);  // reads stopped (tracking) at +1.2 arcsec; the RA has yet to creep
    poll_ticks(clock, 1);
    CHECK(driver->get_slewing());                     // first sample: not settled
    mount.set_position(east_of_target(13.65), 20.0);  // the creep, one poll after the first stopped read
    poll_ticks(clock, 1);
    CHECK(driver->get_slewing());  // under the 500 ms gap
    poll_ticks(clock, 1);
    CHECK(driver->get_slewing());                    // 500 ms on, 12.45 arcsec from the first sample: still moving
    mount.set_position(east_of_target(14.0), 20.0);  // tracking jitter
    poll_ticks(clock, 1);
    CHECK(driver->get_slewing());
    CHECK(mount.count(":ZQ") == 0);  // nothing measured on a moving mount
    CHECK(mount.count(":ZS") == 0);
    poll_ticks(clock, 1);          // 500 ms on, 0.35 arcsec apart: settled at +14 arcsec
    CHECK(driver->get_slewing());  // the trim pulse is part of the GOTO
    // One westward (RA-) trim sized for the settled 14 arcsec at the default 0.50x guide rate: 14 / 7.52 = 1861 ms.
    CHECK(mount.count(":ZQ") == 1);
    CHECK(mount.count(":ZQ01861#") == 1);
    CHECK(mount.count(":ZS") == 0);

    // The fake's trim closes the residual; the mount settles again before the GOTO lands.
    const auto land_by = clock.now() + std::chrono::seconds(10);
    while (driver->get_slewing() && clock.now() < land_by) poll_ticks(clock, 1);
    CHECK_FALSE(driver->get_slewing());
    CHECK(slewing_failure(*driver).empty());
    CHECK(mount.count(":ZQ") == 1);
    CHECK(mount.count(":ZS") == 0);
    CHECK(mount.count(":Q#") == 0);
    CHECK(std::abs(driver->get_right_ascension() - 12.0) * 15.0 * 3600.0 < 1.0);
    driver->set_connected(false);
}

// Issue #3449: the settle gate is bounded by the GOTO's deadline, as the landing gate is (#2769): a HAE29C whose
// position never settles after its status reads stopped gets no trim, keeps Slewing true, and is stopped at the
// deadline with an error that Slewing raises.
TEST_CASE("iOptron settle gate - a HAE29C GOTO whose position never settles is stopped at its deadline",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/1.2);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    // Refused: the case is about the gate's own bound, run by the state poll, not the watchdog's status read.
    io::seams_for_testing(*driver).motion_bound_watchdog_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);
    poll_ticks(clock, 2);
    mount.set_position_drift_per_read(10.0);  // reads stopped, but RA creeps 10 arcsec per poll and never settles
    mount.set_system_status(1);
    poll_ticks(clock, 4);
    CHECK(driver->get_slewing());
    advance_polling(clock, std::chrono::seconds(60));
    CHECK(driver->get_slewing());
    CHECK(mount.count(":ZQ") == 0);  // never measured, so never trimmed
    CHECK(mount.count(":ZS") == 0);
    CHECK(mount.count(":Q#") == 0);
    advance_polling(clock, std::chrono::seconds(20));  // past the GOTO's 77 s deadline
    // The bound's text, or, once the stop check (#2760) has resent its stops to a position that never reads still,
    // the check's own failure.
    const std::string failure = slewing_failure(*driver);
    CHECK((contains(failure, "did not settle within 77 s") || contains(failure, "still reports motion")));
    CHECK(mount.count(":Q#") >= 1);
    CHECK(mount.count(":ZQ") == 0);
    driver->set_connected(false);
}

// Issue #3449: an Alt/Az GOTO runs with Tracking off (#1377), so once it lands untracked its RA reading gains the
// sidereal rate (about 15 arcsec/s) while the mount is at rest. The settle gate and the trim need a frame that reads
// tracking, so an untracked landing ends on its first stopped status (as since #3328): no stop, no stored error and no
// trim pulse. Gated as RA, no two samples 500 ms apart would ever agree (7.5 arcsec), and the GOTO would be stopped at
// its deadline; a trim would pulse against sky rotation.
TEST_CASE("iOptron settle gate - a HAE29C Alt/Az GOTO that lands untracked lands at once with no trim",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(0);  // an Alt/Az slew needs Tracking off
    mount.set_position(0.0, -80.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    REQUIRE_NOTHROW(driver->slew_to_alt_az_async(80.0, 120.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);  // slewing
    poll_ticks(clock, 2);
    CHECK(driver->get_slewing());
    // Landed and untracked: each 250 ms poll reads the RA 3.76 arcsec higher, the sidereal rate.
    mount.set_position_drift_per_read(3.76);
    mount.set_system_status(0);
    poll_ticks(clock, 1);
    CHECK_FALSE(driver->get_slewing());
    poll_ticks(clock, 4);
    CHECK_FALSE(driver->get_slewing());
    CHECK(slewing_failure(*driver).empty());
    CHECK(mount.count(":Q#") == 0);
    CHECK(mount.count(":ZQ") == 0);
    CHECK(mount.count(":ZS") == 0);
    driver->set_connected(false);
}

// The :MS1# of an Alt/Az slew turns tracking on when the GOTO lands, whatever it was before (RS-232 v3.10). The mount
// must stay on the Alt/Az (#1377), so the driver sends one :ST0# before Slewing reads false. ConformU's Alpaca protocol
// check found it: every Alt/Az slew after the first one was refused "while Tracking is true".
TEST_CASE("iOptron Alt/Az slew - Tracking the firmware turns on at the landing is turned off again",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const std::string model = GENERATE("0025", "0036");  // without and with the settle gate and trim
    CAPTURE(model);
    FakeIoptronMount mount(model, /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_status_on_command(":MS1#", 2);
    mount.set_status_on_command(":ST0#", 0);
    mount.set_status_on_command(":ST1#", 1);
    mount.set_position(0.0, -80.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    driver->set_tracking(false);
    advance_polling(clock, std::chrono::seconds(3));  // past the read-back window of the client's write
    const int stops = mount.count(":ST0#");

    REQUIRE_NOTHROW(driver->slew_to_alt_az_async(80.0, 120.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    poll_ticks(clock, 12);
    CHECK(driver->get_slewing());
    CHECK(mount.count(":ST0#") == stops);  // not while the GOTO runs
    mount.set_system_status(1);            // landed, and the firmware tracks
    REQUIRE(alpacacore::test::step_until(clock, [&] { return !driver->get_slewing(); },
                                         {.limit = std::chrono::seconds(5)}));
    CHECK(mount.count(":ST0#") == stops + 1);
    CHECK_FALSE(driver->get_tracking());
    advance_polling(clock, std::chrono::seconds(3));  // the mount's own status, past the read-back window
    CHECK_FALSE(driver->get_tracking());
    CHECK(mount.count(":ST0#") == stops + 1);
    CHECK_NOTHROW(driver->slew_to_alt_az_async(80.0, 120.0));  // so the next Alt/Az slew is accepted
    driver->set_connected(false);
}

// The same for the synchronous form.
TEST_CASE("iOptron Alt/Az slew - a synchronous slew ends with Tracking off",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_status_on_command(":MS1#", 1);  // lands at once and tracks
    mount.set_status_on_command(":ST0#", 0);
    mount.set_position(0.0, -80.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    driver->set_tracking(false);
    const int stops = mount.count(":ST0#");

    auto slew = std::async(std::launch::async, [&] { driver->slew_to_alt_az(80.0, 120.0); });
    REQUIRE(alpacacore::test::step_until(
        clock, [&] { return slew.wait_for(std::chrono::seconds(0)) == std::future_status::ready; },
        {.limit = std::chrono::seconds(60)}));
    REQUIRE_NOTHROW(slew.get());
    CHECK(mount.count(":ST0#") == stops + 1);
    advance_polling(clock, std::chrono::seconds(3));
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("iOptron Alt/Az slew - a client's Tracking=true during the slew is kept at the landing",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_status_on_command(":MS1#", 2);
    mount.set_status_on_command(":ST0#", 0);
    mount.set_position(0.0, -80.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    driver->set_tracking(false);
    REQUIRE_NOTHROW(driver->slew_to_alt_az_async(80.0, 120.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    poll_ticks(clock, 2);
    const int stops = mount.count(":ST0#");
    driver->set_tracking(true);
    mount.set_system_status(1);
    REQUIRE(alpacacore::test::step_until(clock, [&] { return !driver->get_slewing(); },
                                         {.limit = std::chrono::seconds(5)}));
    CHECK(mount.count(":ST0#") == stops);
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

// Between the GOTO's end and the :ST0# the mount tracks, but no client asked for it: Tracking stays false, and a new
// Alt/Az slew sent there is accepted (ConformU's protocol check sends several with no wait between them).
TEST_CASE("iOptron Alt/Az slew - a new Alt/Az slew in the settle wait after the landing is accepted",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_status_on_command(":MS1#", 2);
    mount.set_status_on_command(":ST0#", 0);
    mount.set_position(0.0, -80.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    driver->set_tracking(false);
    advance_polling(clock, std::chrono::seconds(3));  // past the read-back window of the client's write
    const int gotos = mount.count(":MS1#");
    REQUIRE_NOTHROW(driver->slew_to_alt_az_async(80.0, 120.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    poll_ticks(clock, 2);
    mount.set_system_status(1);  // landed and tracking; the first settle sample
    poll_ticks(clock, 1);
    REQUIRE(driver->get_slewing());
    CHECK_FALSE(driver->get_tracking());
    CHECK_NOTHROW(driver->slew_to_alt_az_async(80.0, 121.0));
    CHECK(alpacacore::test::wait_until([&] { return mount.count(":MS1#") == gotos + 2; }));
    driver->set_connected(false);
}

// A HAE29C GOTO that landed still settles with Slewing true (#3449), and it tracks already: an AbortSlew there gives
// back the Tracking from before the slew (ITelescopeV4 AbortSlew).
TEST_CASE("iOptron Alt/Az slew - AbortSlew in the settle wait after the landing turns Tracking off",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_status_on_command(":MS1#", 2);
    mount.set_status_on_command(":ST0#", 0);
    mount.set_position(0.0, -80.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    driver->set_tracking(false);
    REQUIRE_NOTHROW(driver->slew_to_alt_az_async(80.0, 120.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    poll_ticks(clock, 2);
    mount.set_system_status(1);  // landed and tracking; the first settle sample
    poll_ticks(clock, 1);
    REQUIRE(driver->get_slewing());
    const int stops = mount.count(":ST0#");
    driver->abort_slew();
    CHECK(mount.count(":ST0#") == stops + 1);
    CHECK(alpacacore::test::slewing_ends_verified(*driver, clock));
    advance_polling(clock, std::chrono::seconds(3));
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

namespace {

// An async Alt/Az slew the mount runs (status 2), started with Tracking off and past the read-back window of that
// write. The fake's :ST0#/:ST1# set the status as the firmware does; a landing is set_system_status(1).
struct AltAzSlewRig {
    explicit AltAzSlewRig(const std::string& model) : mount(model, /*landing_ra_error_arcsec=*/0.0) {
        REQUIRE(mount.ok());
        mount.set_status_on_command(":MS1#", 2);
        mount.set_status_on_command(":ST0#", 0);
        mount.set_status_on_command(":ST1#", 1);
        mount.set_position(0.0, -80.0);
        driver = hold_driver(mount, clock);
        age_past_connect_grace(clock);
        driver->set_tracking(false);
        advance_polling(clock, std::chrono::seconds(3));
        REQUIRE_NOTHROW(driver->slew_to_alt_az_async(80.0, 120.0));
        REQUIRE(wait_for_goto_dispatch(mount));
        poll_ticks(clock, 12);  // past the dispatch window: the poll has seen the GOTO run
        REQUIRE(driver->get_slewing());
    }

    bool slewing_ends() {
        return alpacacore::test::step_until(clock, [&] { return !driver->get_slewing(); },
                                            {.limit = std::chrono::seconds(5)});
    }

    // The mount's own Tracking, past the read-back window of any write; the next Alt/Az slew is accepted. Single poll
    // ticks: the driver compares position samples.
    void check_ends_untracked() {
        poll_ticks(clock, 20);
        CHECK(mount.count(":ST0#") > stops_before_landing);
        CHECK_FALSE(driver->get_tracking());
        mount.set_reject_goto(false);
        CHECK_NOTHROW(driver->slew_to_alt_az_async(80.0, 120.0));
        driver->set_connected(false);
    }

    void land() {
        stops_before_landing = mount.count(":ST0#");
        mount.set_system_status(1);
    }

    FakeIoptronMount mount;
    FakeTaskClock clock;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    int stops_before_landing = 0;
};

}  // namespace

// The last client write wins: Tracking=true drops the :ST0#, Tracking=false after it owes it again.
TEST_CASE("iOptron Alt/Az slew - Tracking set to true and back to false during the slew ends with Tracking off",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    AltAzSlewRig rig("0025");
    rig.driver->set_tracking(true);
    rig.driver->set_tracking(false);
    rig.mount.set_system_status(2);  // the GOTO runs on
    poll_ticks(rig.clock, 12);
    rig.land();
    REQUIRE(rig.slewing_ends());
    rig.check_ends_untracked();
}

// A :ST0# the live link could not send (the driver sends it blind, so a silent mount is no failure): Slewing raises it
// until the next command, and Tracking reads what the mount does.
TEST_CASE("iOptron Alt/Az slew - a landing :ST0# that cannot be sent is raised by Slewing",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    AltAzSlewRig rig("0025");
    alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> fault(
        EHOSTUNREACH, [](const std::string& command) { return command == ":ST0#"; });
    fault.arm();
    rig.land();
    poll_ticks(rig.clock, 2);
    CHECK(fault.failed() == 1);
    CHECK(contains(slewing_failure(*rig.driver), "The slew landed, but Tracking could not be turned off"));
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_tracking());
    fault.disarm();
    rig.driver->set_tracking(false);
    rig.driver->abort_slew();
    CHECK(slewing_failure(*rig.driver).empty());
    rig.driver->set_connected(false);
}

// The GOTO landed and tracks, but no poll has read it: the held frame still says slewing and untracked.
TEST_CASE("iOptron Alt/Az slew - AbortSlew before a poll saw the landing turns Tracking off",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const std::string model = GENERATE("0025", "0036");
    CAPTURE(model);
    AltAzSlewRig rig(model);
    rig.land();
    rig.driver->abort_slew();
    CHECK(rig.mount.count(":ST0#") == rig.stops_before_landing + 1);
    CHECK(alpacacore::test::slewing_ends_verified(*rig.driver, rig.clock));
    rig.check_ends_untracked();
}

// A slew the mount refuses leaves the first GOTO's tracking where it was: the first GOTO landed (the settle wait of a
// HAE29C) or still runs, and nothing of the driver follows it any more.
TEST_CASE("iOptron Alt/Az slew - a second slew the mount refuses still ends with Tracking off",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const std::string second = GENERATE("SlewToAltAz", "SlewToAltAzAsync", "SlewToCoordinatesAsync");
    const bool landed = GENERATE(true, false);
    if (landed && second == "SlewToCoordinatesAsync") return;  // refused by the driver: the case after this one
    CAPTURE(second, landed);
    AltAzSlewRig rig("0036");
    const int gotos = rig.mount.count(":MS1#");
    if (landed) {
        rig.land();
        poll_ticks(rig.clock, 1);  // the first settle sample
        REQUIRE(rig.driver->get_slewing());
        rig.mount.set_status_on_command(":MS1#", 1);  // refused: the status stays
    }
    rig.mount.set_reject_goto(true);
    if (second == "SlewToAltAz") {
        CHECK_THROWS_AS(rig.driver->slew_to_alt_az(80.0, 121.0), alpacacore::AlpacaException);
    } else if (second == "SlewToAltAzAsync") {
        REQUIRE_NOTHROW(rig.driver->slew_to_alt_az_async(80.0, 121.0));
    } else {
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, -80.0));
    }
    REQUIRE(alpacacore::test::wait_until([&] { return rig.mount.count(":MS1#") == gotos + 1; }));
    if (second != "SlewToAltAz") {
        REQUIRE(alpacacore::test::wait_until([&] { return !slewing_failure(*rig.driver).empty(); }));
    }
    CHECK_FALSE(rig.driver->get_tracking());
    if (!landed) {
        poll_ticks(rig.clock, 12);
        rig.land();
    }
    rig.check_ends_untracked();
}

// :qR#/:qD# do not end a GOTO (RS-232 v3.10), so it lands after the jog and tracks then.
TEST_CASE("iOptron Alt/Az slew - a MoveAxis during the slew still ends with Tracking off",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    AltAzSlewRig rig("0025");
    REQUIRE_NOTHROW(rig.driver->move_axis(0, rig.driver->get_axis_rate_range(0).second));
    poll_ticks(rig.clock, 1);
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
    rig.mount.set_system_status(2);  // the GOTO runs on
    poll_ticks(rig.clock, 12);
    rig.land();
    rig.check_ends_untracked();
}

// A HAE29C that reads stopped and tracks but never settles is stopped at the GOTO's deadline (#2769).
TEST_CASE("iOptron Alt/Az slew - a slew stopped at its deadline ends with Tracking off",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    AltAzSlewRig rig("0036");
    rig.mount.set_position_drift_per_read(100.0);
    rig.land();
    REQUIRE(alpacacore::test::step_until(rig.clock, [&] { return !slewing_failure(*rig.driver).empty(); },
                                         {.limit = std::chrono::seconds(310)}));
    CHECK(rig.mount.count(":Q#") >= 1);
    rig.mount.set_position_drift_per_read(0.0);
    rig.check_ends_untracked();
}

// An equatorial GOTO ends with Tracking on, also when it replaces an Alt/Az slew.
TEST_CASE("iOptron Alt/Az slew - an equatorial slew that replaces it ends with Tracking on",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    AltAzSlewRig rig("0025");
    const int gotos = rig.mount.count(":MS1#");
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, -80.0));
    REQUIRE(alpacacore::test::wait_until([&] { return rig.mount.count(":MS1#") == gotos + 1; }));
    poll_ticks(rig.clock, 12);
    rig.land();
    REQUIRE(rig.slewing_ends());
    advance_polling(rig.clock, std::chrono::seconds(3));
    CHECK(rig.driver->get_tracking());
    CHECK(rig.mount.count(":ST0#") == rig.stops_before_landing);
    rig.driver->set_connected(false);
}

// A new session reports the mount as it is and owes nothing for a slew of the last one.
TEST_CASE("iOptron Alt/Az slew - a reconnect during the slew reports the mount's own Tracking",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    AltAzSlewRig rig("0025");
    rig.driver->set_connected(false);
    rig.land();
    rig.driver->set_connected(true);
    wait_for_ioptron_connect_parked(rig.clock);
    age_past_connect_grace(rig.clock);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.mount.count(":ST0#") == rig.stops_before_landing);
    rig.driver->set_connected(false);
}

// Tracking reads false in the settle wait, so the slew that needs Tracking on is refused there and the Alt/Az slew
// lands as it would have.
TEST_CASE("iOptron Alt/Az slew - an equatorial slew in the settle wait after the landing is refused",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    AltAzSlewRig rig("0036");
    rig.land();
    poll_ticks(rig.clock, 1);  // the first settle sample
    REQUIRE_FALSE(rig.driver->get_tracking());
    const int gotos = rig.mount.count(":MS1#");
    require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(6.0, -80.0); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.mount.count(":MS1#") == gotos);
    REQUIRE(rig.slewing_ends());
    rig.check_ends_untracked();
}

// A stop leaves the mount untracked (#2000), so the client's last write is sent again after it, as for an equatorial
// GOTO.
TEST_CASE("iOptron Alt/Az slew - a stop keeps the client's Tracking=true",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const std::string model = GENERATE("0025", "0036");
    const bool deadline = GENERATE(false, true);
    CAPTURE(model, deadline);
    AltAzSlewRig rig(model);
    rig.mount.set_status_on_command(":ST1#", 2);  // the GOTO runs on
    rig.driver->set_tracking(true);
    rig.mount.set_status_on_command(":ST1#", 1);
    rig.mount.set_status_on_command(":Q#", 0);
    poll_ticks(rig.clock, 12);
    const int on = rig.mount.count(":ST1#");
    const int off = rig.mount.count(":ST0#");
    alpacacore::test::MotionWorker check;
    io::seams_for_testing(*rig.driver).stop_verify_spawn.set(check.spawn());
    if (deadline) {
        REQUIRE(alpacacore::test::step_until(rig.clock, [&] { return !slewing_failure(*rig.driver).empty(); },
                                             {.limit = std::chrono::seconds(310)}));
    } else {
        rig.driver->abort_slew();
    }
    REQUIRE(check.parked(rig.clock));
    CHECK(advance_verify_until(rig.clock, [&] { return rig.mount.count(":ST1#") == on + 1; }));
    poll_ticks(rig.clock, 20);  // past the read-back window
    CHECK(rig.mount.count(":ST1#") == on + 1);
    CHECK(rig.mount.count(":ST0#") == off);
    CHECK(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// The status can also read stopped and tracking while the GOTO still moves
// (FakeIoptronMount::status_lies_until_stable(), the HAE29C over Wi-Fi). A :ST0# sent then comes before the landing,
// which turns tracking on.
TEST_CASE("iOptron Alt/Az slew - a status that reads tracking before the landing still ends with Tracking off",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const std::string model = GENERATE("0025", "0036");
    const bool followed = GENERATE(true, false);
    CAPTURE(model, followed);
    AltAzSlewRig rig(model);
    if (!followed) {
        rig.mount.set_reject_goto(true);
        CHECK_THROWS_AS(rig.driver->slew_to_alt_az(80.0, 121.0), alpacacore::AlpacaException);
        rig.mount.set_system_status(2);  // the first GOTO runs on
        poll_ticks(rig.clock, 12);
    }
    rig.mount.set_status_on_command(":ST0#", 1);  // no effect: the landing decides
    rig.mount.set_system_status(1);
    for (int i = 0; i < 8; ++i) {
        rig.mount.set_position(0.0, -80.0 + 0.5 * i);  // still moving
        poll_ticks(rig.clock, 1);
        CHECK_FALSE(rig.driver->get_tracking());
    }
    rig.mount.set_status_on_command(":ST0#", 0);
    rig.land();
    rig.check_ends_untracked();
}

// The mount tracks while the :ST0# waits for its ack, and a getter does not wait for that exchange (decision 0016).
TEST_CASE("iOptron Alt/Az slew - Tracking stays false while the :ST0# is on the wire",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const bool abort = GENERATE(false, true);
    CAPTURE(abort);
    AltAzSlewRig rig("0036");
    rig.land();
    poll_ticks(rig.clock, 1);  // the held frame reads tracking; the settle wait runs
    REQUIRE(rig.driver->get_slewing());
    std::atomic<int> seen{-1};
    rig.mount.set_on_command([&](const std::string& command) {
        if (command == ":ST0#") seen = rig.driver->get_tracking() ? 1 : 0;
    });
    if (abort) {
        rig.driver->abort_slew();
    } else {
        REQUIRE(rig.slewing_ends());
    }
    rig.mount.set_on_command({});
    CHECK(seen == 0);
    rig.driver->set_connected(false);
}

// The status can read stopped while the GOTO still moves (seen over Wi-Fi, wait_for_slew_completion()). Near the
// request the slew ends, and the landing, with the tracking it turns on, comes after Slewing has read false. Away from
// it Slewing stays true until the mount rests (#4016).
TEST_CASE("iOptron Alt/Az slew - a status that reads stopped before the landing still ends with Tracking off",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const std::string model = GENERATE("0025", "0036");
    const bool near_request = GENERATE(true, false);
    CAPTURE(model, near_request);
    AltAzSlewRig rig(model);
    const double ra = rig.driver->get_right_ascension() + 4.0 / 3600.0;  // the sky since the start of the slew
    const double dec = rig.driver->get_declination();
    for (int i = 0; i < 8; ++i) {  // still moving
        if (near_request) {
            rig.mount.set_position(ra, dec + (i % 4 < 2 ? 0.0 : 0.012));  // each pair of samples differs
        } else {
            rig.mount.set_position(0.0, -80.0 + 0.5 * i);
        }
        rig.mount.set_system_status(0);
        poll_ticks(rig.clock, 1);
    }
    CHECK(rig.driver->get_slewing() == !near_request);
    rig.land();
    rig.check_ends_untracked();
}

// A mount at rest and untracked has ended the GOTO: tracking that is turned on after that (the hand controller) is not
// the landing's, and stays.
TEST_CASE("iOptron Alt/Az slew - Tracking turned on after an untracked landing has settled stays on",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    AltAzSlewRig rig("0025");
    rig.mount.set_system_status(0);
    poll_ticks(rig.clock, 6);
    CHECK_FALSE(rig.driver->get_slewing());
    rig.land();
    advance_polling(rig.clock, std::chrono::seconds(5));
    CHECK(rig.driver->get_tracking());
    CHECK(rig.mount.count(":ST0#") == rig.stops_before_landing);
    rig.driver->set_connected(false);
}

// AbortSlew's :Q# can be missed (#2760): the :ST0# then goes out before the landing, which turns tracking on.
TEST_CASE("iOptron Alt/Az slew - a landing after an AbortSlew the mount missed ends with Tracking off",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    AltAzSlewRig rig("0025");
    rig.mount.set_status_on_command(":ST0#", 2);  // the GOTO runs on
    rig.driver->abort_slew();
    rig.mount.set_status_on_command(":ST0#", 0);
    rig.land();
    CHECK(alpacacore::test::slewing_ends_verified(*rig.driver, rig.clock));
    rig.check_ends_untracked();
}

// The driver no longer follows the first GOTO, but the mount still runs it, so its landing comes after the last write.
TEST_CASE("iOptron Alt/Az slew - Tracking set to false while an unfollowed GOTO still moves ends with Tracking off",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const bool refused = GENERATE(false, true);
    CAPTURE(refused);
    AltAzSlewRig rig("0025");
    if (refused) {
        rig.mount.set_reject_goto(true);
        CHECK_THROWS_AS(rig.driver->slew_to_alt_az(80.0, 121.0), alpacacore::AlpacaException);
    } else {
        REQUIRE_NOTHROW(rig.driver->move_axis(0, rig.driver->get_axis_rate_range(0).second));
        poll_ticks(rig.clock, 1);
        REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
    }
    rig.mount.set_status_on_command(":ST1#", 2);  // the GOTO runs on
    rig.mount.set_status_on_command(":ST0#", 2);
    rig.mount.set_system_status(2);
    poll_ticks(rig.clock, 1);
    rig.driver->set_tracking(true);
    rig.driver->set_tracking(false);
    poll_ticks(rig.clock, 12);
    rig.mount.set_status_on_command(":ST0#", 0);
    rig.land();
    rig.check_ends_untracked();
}

// No reply, and the status after it does not confirm the slew (#2396): the driver sends a stop, but the GOTO may have
// arrived and landed, and the mount tracks then.
TEST_CASE("iOptron Alt/Az slew - one with no reply that landed all the same ends with Tracking off",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_status_on_command(":MS1#", 1);
    mount.set_status_on_command(":ST0#", 0);
    mount.set_position(0.0, -80.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    driver->set_tracking(false);
    advance_polling(clock, std::chrono::seconds(3));
    const int stops = mount.count(":ST0#");
    mount.set_goto_reply("", /*moves=*/false);
    CHECK_THROWS_AS(driver->slew_to_alt_az(80.0, 120.0), alpacacore::AlpacaException);
    CHECK(mount.count(":Q#") >= 1);
    CHECK_FALSE(driver->get_tracking());
    poll_ticks(clock, 20);
    CHECK(mount.count(":ST0#") == stops + 1);
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

// The client's Tracking=true dropped the first slew's :ST0#, and a slew the mount refused starts no GOTO that owes one.
TEST_CASE("iOptron Alt/Az slew - a refused second slew keeps the client's Tracking=true",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    AltAzSlewRig rig("0025");
    rig.driver->set_tracking(true);
    rig.mount.set_system_status(2);  // the GOTO runs on
    poll_ticks(rig.clock, 12);
    rig.mount.set_reject_goto(true);
    CHECK_THROWS_AS(rig.driver->slew_to_alt_az(80.0, 121.0), alpacacore::AlpacaException);
    poll_ticks(rig.clock, 12);
    rig.land();
    advance_polling(rig.clock, std::chrono::seconds(5));
    CHECK(rig.mount.count(":ST0#") == rig.stops_before_landing);
    CHECK(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

namespace {

// An async equatorial GOTO the mount runs (status 2), started with Tracking on. hold_next_body() stops the next async
// slew's body before its :MS1#; fail_start makes the next one get no thread.
struct EquatorialSlewRig {
    explicit EquatorialSlewRig(const std::string& model) : mount(model, /*landing_ra_error_arcsec=*/0.0) {
        REQUIRE(mount.ok());
        mount.set_status_on_command(":MS1#", 2);
        mount.set_status_on_command(":ST0#", 0);
        mount.set_status_on_command(":ST1#", 1);
        mount.set_position(0.0, -80.0);
        driver = io::create_ioptron_telescope_with_slew_worker_hook(
            0, loopback_endpoint(mount.port()),
            [this] {
                if (hold_body.exchange(false)) body.block();
            },
            std::nullopt, std::nullopt,
            [this] {
                if (fail_start) throw std::runtime_error("no thread");
            },
            {}, clock);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        wait_for_ioptron_connect_parked(clock);
        age_past_connect_grace(clock);
        driver->set_tracking(true);
        advance_polling(clock, std::chrono::seconds(3));  // past the read-back window of the write
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(6.0, -80.0));
        REQUIRE(wait_for_goto_dispatch(mount));
        poll_ticks(clock, 12);  // past the dispatch window: the poll has seen the GOTO run
        REQUIRE(driver->get_slewing());
    }
    ~EquatorialSlewRig() { body.release(); }  // before the driver joins its slot
    EquatorialSlewRig(const EquatorialSlewRig&) = delete;
    EquatorialSlewRig& operator=(const EquatorialSlewRig&) = delete;

    // The client's write while the GOTO moves: the status stays 2.
    void set_tracking_in_motion(bool tracking) {
        const std::string command = tracking ? ":ST1#" : ":ST0#";
        mount.set_status_on_command(command, 2);
        driver->set_tracking(tracking);
        mount.set_status_on_command(command, tracking ? 1 : 0);
    }

    void land() {
        stops_before_landing = mount.count(":ST0#");
        mount.set_system_status(1);
        advance_polling(clock, std::chrono::seconds(8));
    }

    FakeIoptronMount mount;
    FakeTaskClock clock;
    alpacacore::test::Latch body;
    std::atomic<bool> hold_body{false};
    std::atomic<bool> fail_start{false};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    int stops_before_landing = 0;
};

}  // namespace

// An Alt/Az slew that starts no GOTO leaves the equatorial GOTO in flight, which ends with Tracking on.
TEST_CASE("iOptron Alt/Az slew - one the mount did not take leaves an equatorial GOTO tracking",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const std::string model = GENERATE("0025", "0036");
    const std::string how = GENERATE("refused", "refused async", "no thread", "superseded");
    CAPTURE(model, how);
    EquatorialSlewRig rig(model);
    rig.mount.set_reject_goto(true);
    if (how == "refused") {
        CHECK_THROWS_AS(rig.driver->slew_to_alt_az(80.0, 121.0), alpacacore::AlpacaException);
    } else if (how == "refused async") {
        REQUIRE_NOTHROW(rig.driver->slew_to_alt_az_async(80.0, 121.0));
        REQUIRE(alpacacore::test::wait_until([&] { return !slewing_failure(*rig.driver).empty(); }));
    } else if (how == "no thread") {
        rig.fail_start = true;
        CHECK_THROWS_AS(rig.driver->slew_to_alt_az_async(80.0, 121.0), alpacacore::AlpacaException);
    } else {
        rig.hold_body = true;
        REQUIRE_NOTHROW(rig.driver->slew_to_alt_az_async(80.0, 121.0));
        REQUIRE(rig.body.wait_entered());
        REQUIRE_NOTHROW(rig.driver->move_axis(0, rig.driver->get_axis_rate_range(0).second));
        REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
        rig.body.release();
        rig.mount.set_system_status(2);  // the GOTO runs on
    }
    poll_ticks(rig.clock, 12);
    rig.land();
    CHECK(rig.mount.count(":ST0#") == rig.stops_before_landing);
    CHECK(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// The write reaches the mount before the :MS1#, whose landing turns tracking on whatever it was.
TEST_CASE("iOptron Alt/Az slew - a Tracking write before the mount took the GOTO is kept at the landing",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const bool tracking = GENERATE(true, false);
    CAPTURE(tracking);
    EquatorialSlewRig rig("0025");
    const int gotos = rig.mount.count(":MS1#");
    rig.hold_body = true;
    if (tracking) {
        REQUIRE_NOTHROW(rig.driver->slew_to_alt_az_async(80.0, 121.0));
    } else {
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.5, -80.0));
    }
    REQUIRE(rig.body.wait_entered());
    rig.set_tracking_in_motion(tracking);
    rig.body.release();
    REQUIRE(alpacacore::test::wait_until([&] { return rig.mount.count(":MS1#") == gotos + 1; }));
    poll_ticks(rig.clock, 12);
    rig.land();
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.driver->get_tracking() == tracking);
    CHECK(rig.mount.count(":ST0#") == rig.stops_before_landing + (tracking ? 0 : 1));
    rig.driver->set_connected(false);
}

TEST_CASE("iOptron slew - Tracking set to false during an equatorial GOTO is kept at the landing",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const std::string model = GENERATE("0025", "0036");
    const bool polled = GENERATE(true, false);
    CAPTURE(model, polled);
    EquatorialSlewRig rig(model);
    if (!polled) {  // written before a poll has seen the GOTO move: the held frame still reads tracking
        rig.land();
        REQUIRE_FALSE(rig.driver->get_slewing());
        const int gotos = rig.mount.count(":MS1#");
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.5, -80.0));
        REQUIRE(alpacacore::test::wait_until([&] { return rig.mount.count(":MS1#") == gotos + 1; }));
    }
    rig.set_tracking_in_motion(false);
    poll_ticks(rig.clock, 12);
    rig.land();
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK(rig.mount.count(":ST0#") == rig.stops_before_landing + 1);
    rig.driver->set_connected(false);
}

// A stopped equatorial GOTO gets Tracking back (#2000, #2762), but not against the client's last write.
TEST_CASE("iOptron slew - a stop of an equatorial GOTO keeps the client's Tracking=false",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const bool deadline = GENERATE(false, true);
    CAPTURE(deadline);
    EquatorialSlewRig rig("0025");
    rig.set_tracking_in_motion(false);
    const int on = rig.mount.count(":ST1#");
    rig.mount.set_status_on_command(":Q#", 0);
    if (deadline) {
        REQUIRE(alpacacore::test::step_until(rig.clock, [&] { return !slewing_failure(*rig.driver).empty(); },
                                             {.limit = std::chrono::seconds(310)}));
    } else {
        rig.driver->abort_slew();
    }
    advance_polling(rig.clock, std::chrono::seconds(8));  // past the stop check
    CHECK(rig.mount.count(":Q#") >= 1);
    CHECK(rig.mount.count(":ST1#") == on);
    CHECK_FALSE(rig.driver->get_tracking());
    rig.driver->set_connected(false);
}

// Issue #3449, #2504: on a goto_refine_active() mount the settle wait is part of the GOTO. The status already reads
// stopped (goto_seen_stopped_) while Slewing stays true, so a client pulse there is refused: accepted, the #843 pulse
// mask would read Slewing false for it and true again after, and the trim measured after it would undo the pulse.
TEST_CASE("iOptron settle gate - PulseGuide is refused during a HAE29C GOTO's settle wait and accepted once it lands",
          "[ioptron][telescope][unit][fake][pulseguide][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/12.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);  // slewing
    poll_ticks(clock, 2);
    mount.set_system_status(1);  // reads stopped (tracking), 12 arcsec east
    poll_ticks(clock, 1);        // the first settle sample
    const int pulses = mount.count(":Z");
    require_alpaca_error([&] { driver->pulse_guide(2, 1000); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(mount.count(":Z") == pulses);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(driver->get_slewing());

    // Through the settle pair, the trim and the settle after it, Slewing stays true and every pulse is refused.
    bool landed = false;
    for (int tick = 0; tick < 40 && !landed; ++tick) {
        poll_ticks(clock, 1);
        landed = !driver->get_slewing();
        if (!landed) {
            require_alpaca_error([&] { driver->pulse_guide(2, 1000); }, alpacacore::AlpacaError::InvalidOperation);
        }
    }
    REQUIRE(landed);
    CHECK(slewing_failure(*driver).empty());
    CHECK(mount.count(":Z") == pulses + 1);  // the trim alone
    CHECK(mount.count(":ZQ") == 1);
    CHECK(mount.count(":ZS") == 0);

    // Landed: the client's pulse is accepted, and Slewing stays false.
    driver->pulse_guide(2, 1000);
    CHECK(mount.count(":ZS") == 1);
    CHECK(driver->get_is_pulse_guiding());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// Issue #3449, #2765: driver_motion_active_locked() counts a goto_refine_active() mount's settle wait as GOTO motion,
// so a site write there is refused (it would change the limit maths of a GOTO that has not landed) and goes through
// once the GOTO lands. The status reads stopped (tracking) for the whole wait, so the status check alone lets it by.
TEST_CASE("iOptron settle gate - a site write is refused during a HAE29C GOTO's settle wait and accepted once it lands",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/12.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    const double latitude = driver->get_site_latitude();
    const double nearby = latitude + (latitude >= 0.0 ? -0.5 : 0.5);  // toward the equator, same hemisphere
    REQUIRE(std::abs(latitude) > 1.0);
    const int sla = mount.count(":SLA");

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);  // slewing
    poll_ticks(clock, 2);
    mount.set_system_status(1);  // reads stopped (tracking), 12 arcsec east
    poll_ticks(clock, 1);        // the first settle sample
    require_alpaca_error([&] { driver->set_site_latitude(nearby); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(mount.count(":SLA") == sla);
    CHECK(driver->get_slewing());

    // Through the settle pair, the trim and the settle after it, every site write is refused.
    bool landed = false;
    for (int tick = 0; tick < 40 && !landed; ++tick) {
        poll_ticks(clock, 1);
        landed = !driver->get_slewing();
        if (!landed) {
            require_alpaca_error([&] { driver->set_site_latitude(nearby); }, alpacacore::AlpacaError::InvalidOperation);
        }
    }
    REQUIRE(landed);
    CHECK(slewing_failure(*driver).empty());
    CHECK(mount.count(":SLA") == sla);

    // Landed: the same write is accepted and goes to the mount.
    REQUIRE_NOTHROW(driver->set_site_latitude(nearby));
    CHECK(mount.count(":SLA") == sla + 1);
    CHECK(driver->get_site_latitude() == Catch::Approx(nearby).margin(1e-4));
    driver->set_connected(false);
}

// Issue #3449: on a HAE29C the settle gate's agreeing pair settles the landing gate on the same tick, so a GOTO that
// settled away from its target (here 200 arcsec in Dec, which the RA-only trim leaves alone) lands on that tick and
// does not wait for another pair.
// Falsified by: ioptron_telescope_driver.cpp:1690 `settled = false` in advance_motion_locked() (the landing gate takes
// the settle pair's second sample as its own first and lands 500 ms later).
TEST_CASE("iOptron settle gate - a HAE29C GOTO that settles off its target lands on the settling tick",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/1.2);  // under the 5 arcsec trim floor
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);  // slewing
    poll_ticks(clock, 2);
    mount.set_position(12.0 + 1.2 / (15.0 * 3600.0), 20.0 + 200.0 / 3600.0);
    mount.set_system_status(1);  // reads stopped (tracking), 200 arcsec north of the target
    poll_ticks(clock, 1);        // the first settle sample
    CHECK(driver->get_slewing());
    poll_ticks(clock, 1);  // under the 500 ms gap
    CHECK(driver->get_slewing());
    poll_ticks(clock, 1);  // 500 ms on, the pair agrees: settled, no trim, landed inside the far-miss bound
    CHECK_FALSE(driver->get_slewing());
    CHECK(slewing_failure(*driver).empty());
    CHECK(mount.count(":ZQ") == 0);
    CHECK(mount.count(":ZS") == 0);
    driver->set_connected(false);
}

// Issue #3449: the measurement after a GOTO trim waits for the mount to settle again. The first sample after the
// trim's hold starts a new pair and never pairs with the sample the trim was measured on, even when the mount reads
// the same place again (here the trim left it where it was).
// Falsified by: ioptron_telescope_driver.cpp:1740 delete the reset_landing_sample_locked() call after the trim pulse
// in send_settle_trim_locked() (the second trim goes out on the first sample after the hold).
TEST_CASE("iOptron settle gate - the measurement after a trim starts a new settle pair",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/12.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    const double ra_12_east = 12.0 + 12.0 / (15.0 * 3600.0);

    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    advance_polling(clock, std::chrono::seconds(5));  // the first settle sample
    poll_ticks(clock, 2);                             // 500 ms on, the second agrees: the first trim
    REQUIRE(mount.count(":ZQ") == 1);
    mount.set_position(ra_12_east, 20.0);                     // the trim did not move the mount
    advance_polling(clock, std::chrono::milliseconds(2450));  // past the trim's hold (about 2.1 s): the first sample
    CHECK(driver->get_slewing());
    CHECK(mount.count(":ZQ") == 1);
    poll_ticks(clock, 2);  // 500 ms on, the new pair agrees: the second trim
    CHECK(mount.count(":ZQ") == 2);
    driver->set_connected(false);
}

// Issue #3449: an async GOTO's body can wait for mutex_ past the initiator's 5 s window, and the poll then samples the
// mount for the landing gate before the :MS1# goes out. The dispatch drops that sample, so the gate pairs only samples
// taken after the GOTO: a mount that reads stopped off its target after the GOTO's own window is not landed on the
// first of them.
// Falsified by: ioptron_telescope_driver.cpp:3181 delete the reset_landing_sample_locked() call before the :MS1# in
// dispatch_slew_command_locked() (the sample from before the GOTO pairs with the first one after it).
TEST_CASE("iOptron landing gate - a sample taken while the GOTO body waited never pairs with one after the GOTO",
          "[ioptron][telescope][unit][fake][hold-window][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_position(12.0, 20.0 + 200.0 / 3600.0);  // stopped (tracking), 200 arcsec north of the target
    mount.set_goto_reply("1", /*moves=*/false);       // accepted, and the mount stays there
    FakeTaskClock clock;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    HeldSlewBody body;  // released before the driver joins its slot
    driver = io::create_ioptron_telescope_with_slew_worker_hook(0, loopback_endpoint(mount.port()), body.hook(),
                                                                std::nullopt, std::nullopt, {}, {}, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    driver->slew_to_coordinates_async(12.0, 20.0);
    advance_polling(clock, std::chrono::milliseconds(5250));  // past the initiator's window: a landing sample
    CHECK(mount.count(":MS1#") == 0);
    CHECK(driver->get_slewing());
    body.release();
    REQUIRE(wait_for_goto_dispatch(mount));
    advance_polling(clock, std::chrono::milliseconds(5250));  // past the GOTO's own window: the first sample after it
    CHECK(driver->get_slewing());
    poll_ticks(clock, 2);  // 500 ms on, the pair agrees: landed inside the far-miss bound
    CHECK_FALSE(driver->get_slewing());
    CHECK(slewing_failure(*driver).empty());
    driver->set_connected(false);
}

// Issue #2063: a client pulse after the GOTO's status read stopped takes over from it: Slewing reads false while the
// pulse runs, and the landing gate takes no samples then, so the async GOTO has not landed when the pulse ends and
// Slewing reads true again until the gate lands it.
// Falsified by: ioptron_telescope_driver.cpp:2954 run_poll_effects_locked() running the gates during a pulse
// (`pulse_masks_slewing_locked()` read as false: the GOTO lands while the pulse runs).
TEST_CASE("iOptron landing gate - an async GOTO does not land while a client pulse runs",
          "[ioptron][telescope][unit][fake][pulseguide][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_position(12.0, 20.0 + 200.0 / 3600.0);  // stopped (tracking), 200 arcsec north of the target
    mount.set_goto_reply("1", /*moves=*/false);       // accepted, and the mount stays there
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    advance_polling(clock, std::chrono::seconds(5));  // the GOTO's window
    poll_ticks(clock, 1);                             // a landing sample; the status reads stopped
    REQUIRE(driver->get_slewing());
    driver->pulse_guide(0, 1150);  // the window runs 1.65 s: the pulse and its 500 ms completion delay
    CHECK_FALSE(driver->get_slewing());
    poll_ticks(clock, 6);  // every poll of the window: the gate takes no sample
    CHECK_FALSE(driver->get_slewing());
    advance_polling(clock, std::chrono::milliseconds(150));  // the window closes, before the next poll
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(driver->get_slewing());  // the GOTO has not landed
    poll_ticks(clock, 1);          // the gate runs again: its kept sample and this one agree
    CHECK_FALSE(driver->get_slewing());
    CHECK(slewing_failure(*driver).empty());
    driver->set_connected(false);
}

// Decision 0022, #2504: a poll inside the GOTO's 5 s window that reads the status stopped does not mark the GOTO seen
// stopped (the firmware can still report its old status just after :MS1#), so a client pulse there is refused.
// Falsified by: ioptron_telescope_driver.cpp ingest_status_locked() setting goto_seen_stopped_ before
// stopped_counts_from_ (`now >= stopped_counts_from_` read as true: the pulse is accepted).
TEST_CASE("iOptron hold window - a pulse inside the GOTO's window is refused although the status reads stopped",
          "[ioptron][telescope][unit][fake][hold-window][pulseguide]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    poll_ticks(clock, 2);  // inside the window, the status reads 1 (tracking, stopped)
    CHECK(driver->get_slewing());
    const int pulses = mount.count(":Z");
    require_alpaca_error([&] { driver->pulse_guide(2, 500); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(mount.count(":Z") == pulses);
    CHECK_FALSE(driver->get_is_pulse_guiding());

    advance_polling(clock, std::chrono::seconds(5));  // past the window: the poll lands the GOTO
    CHECK_FALSE(driver->get_slewing());
    driver->pulse_guide(2, 500);
    CHECK(mount.count(":Z") == pulses + 1);
    driver->set_connected(false);
}

// Issue #843, #3449: the settle trim's pulse is part of the GOTO. A MoveAxis during it keeps the GOTO as driver motion
// (:qR#/:qD# stop arrow motion only), so a site write after the MoveAxis has stopped is still refused until a fresh
// no-motion status past the trim ends it.
// Falsified by: ioptron_telescope_driver.cpp:1739 send_settle_trim_locked() setting goto_seen_stopped_ to true (the
// MoveAxis takes the GOTO for finished and the site write goes through).
TEST_CASE("iOptron settle gate - a MoveAxis during the GOTO trim keeps the GOTO as driver motion",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/12.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    const double latitude = driver->get_site_latitude();
    const double nearby = latitude + (latitude >= 0.0 ? -0.5 : 0.5);  // toward the equator, same hemisphere
    const int sla = mount.count(":SLA");

    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    advance_polling(clock, std::chrono::seconds(5));  // the first settle sample
    poll_ticks(clock, 2);                             // 500 ms on, the second agrees: the trim goes out
    REQUIRE(mount.count(":ZQ") == 1);
    const double rate = driver->get_axis_rate_ranges(0).front().first;
    driver->move_axis(0, rate);
    driver->move_axis(0, 0.0);
    require_alpaca_error([&] { driver->set_site_latitude(nearby); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(mount.count(":SLA") == sla);
    driver->set_connected(false);
}

TEST_CASE("iOptron replays the relink stop after the RA deadline verifier loses the serial mount",
          "[ioptron][telescope][unit][fake][cap-relink]") {
    FakeTaskClock clock;
    MovablePort port;
    PtyIoptronMount first("0025");
    port.point_at(first.slave_path());
    std::atomic<bool> finished{};
    std::thread::id cap_thread;
    auto driver = link_driver(serial_endpoint(port.path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    io::seams_for_testing(*driver).move_axis_cap_spawn.set([&](std::function<void()> body) {
        std::thread worker([&finished, body = std::move(body)] {
            body();
            finished = true;
        });
        cap_thread = worker.get_id();
        return worker;
    });
    driver->move_axis(0, driver->get_axis_rate_range(0).first);
    REQUIRE(clock.wait_for_waiter_thread(cap_thread, std::chrono::seconds(5)));
    first.unplug_on(on_command(":qR#"));
    for (int i = 0; i < 12; ++i) advance_polling(clock, std::chrono::seconds(5));
    REQUIRE(wait_until([&] { return first.unplugged(); }));
    REQUIRE(advance_verify_until(clock, [&] { return finished.load(); }, std::chrono::seconds(20)));
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_slewing(); }, AlpacaError::NotConnected);

    PtyIoptronMount replacement("0025");
    port.point_at(replacement.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(first_command(replacement) == ":Q#");
    CHECK(alpacacore::test::slewing_ends_verified(*driver, clock));
    driver->set_connected(false);
}

TEST_CASE("iOptron landing deadline replays a stop lost on the serial cable before the next handshake",
          "[ioptron][telescope][unit][fake][landing-stop-relink]") {
    FakeTaskClock clock;
    MovablePort port;
    PtyIoptronMount first("0025");
    first.model().status_lies_until_stable();
    port.point_at(first.slave_path());
    auto driver = link_driver(serial_endpoint(port.path()), clock);
    io::set_state_poll_paused_for_testing(*driver, true);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    io::seams_for_testing(*driver).motion_bound_watchdog_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(first.model()));
    first.unplug_on(on_command(":Q#"));
    clock.advance(std::chrono::seconds(6));
    io::poll_state_now_for_testing(*driver);
    REQUIRE(driver->get_slewing());
    REQUIRE(first.model().count(":Q#") == 0);

    clock.advance(std::chrono::seconds(301));
    io::poll_state_now_for_testing(*driver);
    REQUIRE(first.unplugged());
    REQUIRE_FALSE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_slewing(); }, AlpacaError::NotConnected);

    PtyIoptronMount replacement("0025");
    port.point_at(replacement.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(first_command(replacement) == ":Q#");
    driver->set_connected(false);
}

// Issue #2769: Alt 45, Az 90 at this site is Dec -23.2, so the Dec axis over the south pole turns 156.8 degrees from
// Dec 0, the longest turn: 2 x 156.8 / 6 degree/s + 10 s = 62.3 s.
TEST_CASE("iOptron motion bound - an async Alt/Az GOTO still slewing at its deadline is stopped with no client polling",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(0);  // Tracking off: an Alt/Az slew is refused while it is on (#1377)
    FakeTaskClock clock;
    auto driver = io::create_ioptron_telescope_with_site(0, loopback_endpoint(mount.port()), -33.856784, 151.215297,
                                                         std::nullopt, /*sync_time_on_connect=*/false, clock);
    io::set_state_poll_paused_for_testing(*driver, false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);

    REQUIRE_NOTHROW(driver->slew_to_alt_az_async(45.0, 90.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);  // the mount never reports the GOTO done
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(61));
    CHECK(mount.count(":Q#") == 0);

    advance_polling(clock, std::chrono::seconds(2));
    CHECK(wait_until([&] { return mount.count(":Q#") == 1; }));
    CHECK(contains(slewing_failure(*driver), "The slew did not end within 63 s"));
    CHECK(mount.count(":Q#") == 1);
    driver->set_connected(false);
}

// #2824: a Park gets the shared slew budget (util::park_time_budget(), 300 s) on the motion bound watchdog, and the
// watchdog's stop is verified.
TEST_CASE("iOptron motion bound - a Park still moving at the 300 s slew budget is stopped, and the stop is verified",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    alpacacore::test::MotionWorker check;
    io::seams_for_testing(*driver).stop_verify_spawn.set(check.spawn());
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);

    mount.set_status_on_command(":Q#", 0);  // the stop ends the park motion
    REQUIRE_NOTHROW(driver->park());
    mount.set_system_status(2);  // the park never lands
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(299));
    CHECK(mount.count(":Q#") == 0);

    advance_polling(clock, std::chrono::seconds(2));
    CHECK(wait_until([&] { return mount.count(":Q#") == 1; }));
    REQUIRE(check.parked(clock));
    advance_verify_for(clock, std::chrono::seconds(4));
    CHECK(mount.count(":Q#") == 1);  // the stop verified: no resend
    CHECK(contains(slewing_failure(*driver), "The park did not end within 300 s"));
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

TEST_CASE("iOptron Park watchdog leaves a mount that arrived while the status poll was paused alone",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    io::set_state_poll_paused_for_testing(*driver, true);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);
    driver->park();
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    mount.set_system_status(6);
    const int status_reads = mount.count(":GLS#");
    clock.advance(std::chrono::seconds(300));
    REQUIRE(wait_until([&] { return !io::motion_bound_watchdog_running_for_testing(*driver); }));
    CHECK(mount.count(":GLS#") > status_reads);
    CHECK(mount.count(":Q#") == 0);
    io::poll_state_now_for_testing(*driver);
    CHECK(driver->get_at_park());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("iOptron Park deadline distinguishes a refused stop from a cable pulled on the stop",
          "[ioptron][telescope][unit][fake][park-deadline-write]") {
    FakeTaskClock clock;
    MotionBoundThread watchdog;
    SECTION("the mount is reachable but the stop write fails") {
        FakeIoptronMount mount("0012", 0.0);
        auto driver = hold_driver(mount, clock);
        HeldSlewBody verifier;
        io::seams_for_testing(*driver).stop_verify_spawn.set([gate = verifier.gate](std::function<void()> body) {
            return std::thread([gate, body = std::move(body)] {
                gate.wait();
                body();
            });
        });
        watchdog.attach(*driver);
        driver->park();
        mount.set_system_status(2);
        alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> fault(
            EHOSTUNREACH, [](const std::string& command) { return command == ":Q#"; });
        fault.arm();
        REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
        advance_polling(clock, std::chrono::seconds(301));
        REQUIRE(wait_until([&] { return fault.failed() == 1; }));
        REQUIRE(wait_until([&] { return contains(slewing_failure(*driver), "stopping the mount failed"); }));
        CHECK(mount.count(":Q#") == 0);
        CHECK(driver->get_connected());
        fault.disarm();
        verifier.release();  // the verifier may now retry the stop the watchdog failed to send
        driver->set_connected(false);
    }
    SECTION("a cable pull reports the unconfirmed stop and leaves it to the next Connect") {
        std::atomic<bool> unconfirmed{false};
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view text) {
            if (text.find("the link was lost before the stop could be confirmed") != std::string_view::npos) {
                unconfirmed.store(true);
            }
        });
        MovablePort port;
        PtyIoptronMount mount("0012");
        mount.model().set_system_status(1);
        port.point_at(mount.slave_path());
        auto driver = link_driver(serial_endpoint(port.path()), clock);
        io::set_state_poll_paused_for_testing(*driver, false);
        driver->set_connected(true);
        wait_for_ioptron_connect_parked(clock);
        watchdog.attach(*driver);
        driver->park();
        mount.model().set_system_status(2);
        mount.unplug_on(on_command(":Q#"));
        REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
        advance_polling(clock, std::chrono::seconds(301));
        REQUIRE(wait_until([&] { return mount.unplugged() && !driver->get_connected(); }));
        REQUIRE(wait_until([&] { return unconfirmed.load(); }));
        require_alpaca_error([&] { (void)driver->get_slewing(); }, AlpacaError::NotConnected);
        PtyIoptronMount replacement("0012");
        port.point_at(replacement.slave_path());
        driver->set_connected(true);
        // A lost link alone lets a Park run on, but the driver had sent the stop of this one (#4029).
        CHECK(replacement.model().count(":Q#") == 1);
        driver->set_connected(false);
    }
}

// #2823: a :MH# go-to-home gets the shared home-search bound (util::kMaxHomeSearchDuration, 300 s) on the motion
// bound watchdog, and the watchdog's stop is verified.
TEST_CASE("iOptron motion bound - a :MH# FindHome still moving at the 300 s home-search bound is stopped and verified",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    alpacacore::test::MotionWorker check;
    io::seams_for_testing(*driver).stop_verify_spawn.set(check.spawn());
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);

    mount.set_status_on_command(":Q#", 0);  // the stop ends the home motion
    REQUIRE_NOTHROW(driver->find_home());
    REQUIRE(mount.count(":MH#") == 1);
    mount.set_system_status(2);  // the home never lands
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(299));
    CHECK(mount.count(":Q#") == 0);

    advance_polling(clock, std::chrono::seconds(2));
    CHECK(wait_until([&] { return mount.count(":Q#") == 1; }));
    REQUIRE(check.parked(clock));
    advance_verify_for(clock, std::chrono::seconds(4));
    CHECK(mount.count(":Q#") == 1);  // the stop verified: no resend
    CHECK(contains(slewing_failure(*driver), "The FindHome did not end within 300 s"));
    CHECK_FALSE(driver->get_at_home());
    driver->set_connected(false);
}

// Review of #2523: the dead-man's :Q# over a link that drops on it. The motion flags stay set, so the reconnect records
// the relink stop from them and sends :Q# first to the mount plugged back in.
TEST_CASE("iOptron motion bound - a dead-man stop that the link loss refused is sent by the next Connect",
          "[ioptron][telescope][unit][fake][link-lost][goto-safety]") {
    FakeTaskClock clock;
    MovablePort port;
    PtyIoptronMount first;
    // Reserve a distinct PTY before the first mount drops its master. The
    // reconnect must open the replacement while the old slave is released.
    PtyIoptronMount second;
    REQUIRE(second.slave_path() != first.slave_path());
    first.model().set_system_status(1);
    port.point_at(first.slave_path());
    auto driver = link_driver(serial_endpoint(port.path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);

    driver->move_axis(0, driver->get_axis_rate_range(0).second);
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    first.unplug_on(on_command(":qR#"));
    advance_polling(clock, std::chrono::seconds(61));
    REQUIRE(wait_until([&] { return first.unplugged(); }));
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    require_alpaca_error([&] { (void)driver->get_slewing(); }, AlpacaError::NotConnected);

    port.point_at(second.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(first_command(second) == ":Q#");
    driver->set_connected(false);
}

// Issue #2769: the GOTO from RA 0 h, Dec 0 to RA 12 h, Dec 20 under the fake's south pole site gets 2 x 200 degrees
// (the Dec axis over the pole) / 6 degree/s + 10 s = 76.7 s, not the flat 300 s.
TEST_CASE("iOptron motion bound - an async GOTO whose status cannot be read at its deadline is stopped",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    // The poll reads the status too, and would take the one failure meant for the bound's read: paused, the watchdog's
    // read is the only one.
    io::set_state_poll_paused_for_testing(*driver, true);
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(75));
    mount.fail_next_reads(1);  // the bound's status read fails
    advance_polling(clock, std::chrono::seconds(2));
    CHECK(wait_until([&] { return mount.count(":Q#") == 1; }));
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    io::poll_state_now_for_testing(*driver);  // the paused poll's frame is 77 s old: one tick refreshes it
    CHECK(contains(slewing_failure(*driver), "status could not be read at its 77 s bound"));
    CHECK(mount.count(":Q#") == 1);
    driver->set_connected(false);
}

// Issue #2769: the GOTO from RA 0 h, Dec 0 to RA 12 h, Dec 20 under the fake's south pole site gets 2 x 200 degrees
// (the Dec axis over the pole) / 6 degree/s + 10 s = 76.7 s, not the flat 300 s.
TEST_CASE("iOptron motion bound - a deadline stop the mount ignored once is sent again and verified",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.ignore_stops(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    alpacacore::test::MotionWorker check;
    io::seams_for_testing(*driver).stop_verify_spawn.set(check.spawn());
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    REQUIRE(wait_until([&] { return mount.moving(); }, std::chrono::seconds(5)));
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    clock.advance(std::chrono::seconds(77));
    REQUIRE(wait_until([&] { return mount.count(":Q#") == 1; }));
    REQUIRE(check.parked(clock));
    CHECK(advance_verify_until(clock, [&] { return !mount.moving(); }));
    advance_verify_for(clock, std::chrono::seconds(4));
    CHECK(mount.count(":Q#") == 2);
    CHECK_FALSE(mount.moving());
    CHECK(contains(slewing_failure(*driver), "did not end within 77 s"));
    driver->set_connected(false);
}

// #3905: the mount reads stopped and still here, which proves nothing while no stop went out: a slow motion reads the
// same. The stop check sends the stop that the bound could not send.
TEST_CASE("iOptron motion bound - a deadline stop that could not be sent is sent again although the mount reads still",
          "[ioptron][telescope][unit][fake][goto-safety][send-fault]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    alpacacore::test::MotionWorker check;
    io::seams_for_testing(*driver).stop_verify_spawn.set(check.spawn());
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);
    alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> fault(
        EHOSTUNREACH, [](const std::string& command) { return command == ":Q#"; });

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    mount.set_system_status(2);
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    fault.arm();
    clock.advance(std::chrono::seconds(77));
    REQUIRE(wait_until([&] { return fault.failed() == 1; }));
    REQUIRE(check.parked(clock));
    fault.disarm();
    mount.set_system_status(1);
    advance_verify_for(clock, std::chrono::seconds(4));
    CHECK(mount.count(":Q#") == 1);
    CHECK(contains(slewing_failure(*driver), "stopping the mount failed"));
    driver->set_connected(false);
}

// Issue #2762: the async GOTO's deadline stop restores Tracking the way AbortSlew does (#2000), once the stop check
// has verified the stop. FakeIoptronMount::set_goto_tracks_off models the HAE29C: :Q# leaves tracking off. (The
// MoveAxis cap restores Tracking itself, #2651.)
namespace {

int last_command_index(const FakeIoptronMount& mount, const std::string& prefix) {
    const auto commands = mount.commands();
    for (int i = static_cast<int>(commands.size()) - 1; i >= 0; --i) {
        if (commands[static_cast<std::size_t>(i)].rfind(prefix, 0) == 0) return i;
    }
    return -1;
}

}  // namespace

// Review of #2821: a client's Tracking write while the stop check runs wins over the pending restore.
// Falsified by: ioptron_telescope_driver.cpp set_tracking() not writing tracking_after_motion_.
TEST_CASE("iOptron motion bound - a Tracking write before the deadline stop verifies cancels the restore",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);
    mount.ignore_stops(1);  // the first round does not verify, so the write lands inside the check
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    alpacacore::test::MotionWorker check;
    io::seams_for_testing(*driver).stop_verify_spawn.set(check.spawn());
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);
    driver->set_tracking(true);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    clock.advance(std::chrono::seconds(301));
    REQUIRE(wait_until([&] { return mount.count(":Q#") == 1; }));
    driver->set_tracking(false);  // another client turns Tracking off before the stop is verified
    const int restores_before = mount.count(":ST1#");
    REQUIRE(check.parked(clock));
    CHECK(advance_verify_until(clock, [&] { return !mount.moving(); }));
    advance_verify_for(clock, std::chrono::seconds(4));
    CHECK(mount.count(":Q#") == 2);
    CHECK(mount.count(":ST1#") == restores_before);
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

// Falsified by: ioptron_telescope_driver.cpp stop_bounded_motion_locked() not calling
// owe_tracking_after_stop_locked().
TEST_CASE("iOptron motion bound - a slew-bound stop of an equatorial GOTO leaves Tracking on",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    alpacacore::test::MotionWorker check;
    io::seams_for_testing(*driver).stop_verify_spawn.set(check.spawn());
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);
    driver->set_tracking(true);
    const int restores_before = mount.count(":ST1#");

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));  // the fake reports status 2 (slewing, not tracking) until :Q#
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    clock.advance(std::chrono::seconds(77));
    REQUIRE(wait_until([&] { return mount.count(":Q#") == 1; }));
    REQUIRE(check.parked(clock));
    CHECK(advance_verify_until(clock, [&] { return mount.count(":ST1#") == restores_before + 1; }));
    CHECK(last_command_index(mount, ":ST1#") > last_command_index(mount, ":Q#"));
    CHECK(contains(slewing_failure(*driver), "did not end within 77 s"));
    driver->abort_slew();
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("iOptron keeps a verified deadline stop and its failed Tracking restore visible to the client",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    mount.set_goto_tracks_off(true);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    alpacacore::test::MotionWorker check;
    io::seams_for_testing(*driver).stop_verify_spawn.set(check.spawn());
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);
    driver->set_tracking(true);
    std::string expected_bound;
    std::string stop_command;
    std::chrono::seconds budget{};
    SECTION("the equatorial GOTO bound") {
        driver->slew_to_coordinates_async(12.0, 20.0);
        REQUIRE(wait_for_goto_dispatch(mount));
        expected_bound = "did not end within 77 s";
        stop_command = ":Q#";
        budget = std::chrono::seconds(77);
    }
    SECTION("the primary axis manual motion cap") {
        driver->move_axis(0, driver->get_axis_rate_range(0).second);
        expected_bound = "ran 60 s, the longest allowed";
        stop_command = ":qR#";
        budget = std::chrono::seconds(60);
    }
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    const int tracking_writes = mount.count(":ST1#");
    alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> fault(
        EHOSTUNREACH, [](const std::string& command) { return command == ":ST1#"; });
    fault.arm();
    advance_polling(clock, budget);
    REQUIRE(wait_until([&] { return mount.count(stop_command) == 1; }));
    if (stop_command == ":Q#") REQUIRE(check.parked(clock));  // the MoveAxis cap verifies on its own thread
    REQUIRE(advance_verify_until(clock,
                                 [&] { return contains(slewing_failure(*driver), "Tracking could not be restored"); }));
    CHECK(contains(slewing_failure(*driver), expected_bound));
    CHECK(fault.failed() == 1);
    CHECK(mount.count(":ST1#") == tracking_writes);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// Ara trusts AtHome after a FindHome it sent only when FindHome is a real sensor search. On the HAE29C EQ (0036) it
// is the :MSH# zero sensor search (#2420); every other iOptron model's :MH# slews to the stored home.
TEST_CASE("iOptron Telescope Driver - findhomeissensorsearch is true only on the HAE29C",
          "[ioptron][telescope][unit][fake][findhome-sensor]") {
    const auto [code, expected] = GENERATE(
        std::make_pair(std::string("0036"),
                       std::string("{\"sensor_search\":true,\"method\":\"zero_sensor_search\",\"model\":\"0036\"}")),
        std::make_pair(std::string("0012"),
                       std::string("{\"sensor_search\":false,\"method\":\"goto_stored_home\",\"model\":\"0012\"}")),
        std::make_pair(std::string("0025"),
                       std::string("{\"sensor_search\":false,\"method\":\"goto_stored_home\",\"model\":\"0025\"}")));
    alpacacore::test::FakeIoptronMount mount(code, /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()));

    CHECK_FALSE(driver->can_action("findhomeissensorsearch"));
    require_alpaca_error([&]() { (void)driver->action("findhomeissensorsearch", ""); },
                         alpacacore::AlpacaError::NotConnected);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const auto actions = driver->get_supported_actions();
    CHECK(std::find(actions.begin(), actions.end(), "findhomeissensorsearch") != actions.end());
    CHECK(driver->can_action("FindHomeIsSensorSearch"));  // action names are case-insensitive
    CHECK(driver->action("FindHomeIsSensorSearch", "") == expected);
    driver->set_connected(false);
}

// ── Issue #2424: the MoveAxis sign on both axes ──────────────────────────────────────────────────────────────
//
// AlpacaBridge's convention (ascom-contract.instructions.md, "iOptron MoveAxis signs"): a positive primary rate
// turns the tube east, so the reported RightAscension rises; a positive secondary rate turns it north, so the
// reported Declination rises, on both pier sides. The fake steps its position on each arrow command in iOptron's
// own labels (fake_ioptron_mount.h); the HAE29C rig check of #2424 (2026-11-20, USB) confirmed that model on both
// pier sides.
namespace {

// The first arrow command (:mw#, :me#, :mn#, :ms#) the mount received at or after index `from`.
std::string arrow_command_since(const FakeIoptronMount& mount, std::size_t from) {
    const auto sent = mount.commands();
    for (std::size_t i = from; i < sent.size(); ++i) {
        if (sent[i] == ":mw#" || sent[i] == ":me#" || sent[i] == ":mn#" || sent[i] == ":ms#") {
            return sent[i];
        }
    }
    return "";
}

}  // namespace

TEST_CASE("iOptron MoveAxis - a positive primary rate sends :mw# and RightAscension rises, on both pier sides",
          "[ioptron][telescope][unit][fake][moveaxis]") {
    for (const int pier : {0, 1}) {
        for (const double sign : {1.0, -1.0}) {
            INFO("pier side digit " << pier << ", primary rate sign " << sign);
            FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
            REQUIRE(mount.ok());
            mount.set_position(10.0, 20.0);
            mount.set_pier_side(pier);
            FakeTaskClock clock;
            auto driver = hold_driver(mount, clock);
            const double ra0 = driver->get_right_ascension();

            const std::size_t before = mount.commands().size();
            driver->move_axis(0, sign * driver->get_axis_rate_range(0).first);
            CHECK(arrow_command_since(mount, before) == (sign > 0.0 ? ":mw#" : ":me#"));
            driver->move_axis(0, 0.0);

            age_past_connect_grace(clock);  // the next read reaches the mount
            const double ra_moved_arcsec = (driver->get_right_ascension() - ra0) * 15.0 * 3600.0;
            INFO("reported RA moved " << ra_moved_arcsec << " arcsec");
            if (sign > 0.0) {
                CHECK(ra_moved_arcsec > 30.0);  // east: RA rises
            } else {
                CHECK(ra_moved_arcsec < -30.0);  // west: RA falls
            }
            driver->set_connected(false);
        }
    }
}

TEST_CASE("iOptron MoveAxis - a positive secondary rate raises Declination on both pier sides",
          "[ioptron][telescope][unit][fake][moveaxis]") {
    for (const int pier : {0, 1}) {
        for (const double sign : {1.0, -1.0}) {
            INFO("pier side digit " << pier << ", secondary rate sign " << sign);
            FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
            REQUIRE(mount.ok());
            mount.set_position(10.0, 20.0);
            mount.set_pier_side(pier);
            FakeTaskClock clock;
            auto driver = hold_driver(mount, clock);
            const double dec0 = driver->get_declination();

            // Dec+ (:ms#) is north on pier side 1 and south on side 0, the pulse-guide Dec polarity.
            const bool north = sign > 0.0;
            const std::string expected = (north == (pier == 1)) ? ":ms#" : ":mn#";
            const std::size_t before = mount.commands().size();
            driver->move_axis(1, sign * driver->get_axis_rate_range(1).first);
            CHECK(arrow_command_since(mount, before) == expected);
            driver->move_axis(1, 0.0);

            age_past_connect_grace(clock);  // the next read reaches the mount
            const double dec_moved_arcsec = (driver->get_declination() - dec0) * 3600.0;
            INFO("reported Dec moved " << dec_moved_arcsec << " arcsec");
            if (north) {
                CHECK(dec_moved_arcsec > 30.0);  // north: Dec rises
            } else {
                CHECK(dec_moved_arcsec < -30.0);  // south: Dec falls
            }
            driver->set_connected(false);
        }
    }
}

// ── Issue #2504: PulseGuide is refused while the driver's own GOTO, Park or FindHome runs ─────────────────────
//
// A guide pulse sent into a GOTO, a Park or a home search changes the motion the mount runs. It is refused with
// InvalidOperation before anything is sent, inside the initiator's 2 s window and past it while the mount still
// moves. 0036 runs the :MSH# zero search for FindHome, 0040 the :MH# go-to-zero.
// Falsified by: ioptron_telescope_driver.cpp pulse_guide() deleting the slew, park or home refusal.
TEST_CASE("iOptron goto-safety - PulseGuide during a GOTO, Park or FindHome is refused and sends nothing (#2504)",
          "[ioptron][telescope][unit][fake][pulseguide][goto-safety]") {
    enum class Motion { Goto, Park, FindHome };
    for (const char* model : {"0036", "0040"}) {
        for (const Motion motion : {Motion::Goto, Motion::Park, Motion::FindHome}) {
            CAPTURE(model, static_cast<int>(motion));
            FakeIoptronMount mount(model, /*landing_ra_error_arcsec=*/0.0);
            REQUIRE(mount.ok());
            FakeTaskClock clock;
            auto driver = hold_driver(mount, clock);
            age_past_connect_grace(clock);
            mount.set_system_status(2);  // the mount runs the motion for the whole case
            if (motion == Motion::Goto) {
                driver->slew_to_coordinates_async(13.0, 20.0);
                REQUIRE(wait_for_goto_dispatch(mount));
            } else if (motion == Motion::Park) {
                driver->park();
            } else {
                driver->find_home();
            }
            const int pulses = mount.count(":Z");
            for (const auto step : {std::chrono::seconds(0), std::chrono::seconds(6)}) {
                CAPTURE(step.count());
                advance_polling(clock, step);
                require_alpaca_error([&] { driver->pulse_guide(3, 3000); }, alpacacore::AlpacaError::InvalidOperation);
                CHECK(mount.count(":Z") == pulses);
                CHECK_FALSE(driver->get_is_pulse_guiding());
                CHECK(driver->get_slewing());
            }
            driver->set_connected(false);
        }
    }
}

// Issue #2504: the refusal ends with the motion, even when no client polled Slewing. PulseGuide asks the mount
// itself: a GOTO or FindHome that ended lets the pulse go out, and a Park that landed keeps InvalidWhileParked.
// Falsified by: ioptron_telescope_driver.cpp pulse_guide() refreshing the status for a GOTO only (the FindHome and
// Park legs fail), or not checking the parked flag again after that refresh (the Park leg fails).
TEST_CASE("iOptron goto-safety - PulseGuide after an unpolled GOTO, Park or FindHome ended is not refused (#2504)",
          "[ioptron][telescope][unit][fake][pulseguide][goto-safety]") {
    enum class Motion { Goto, Park, FindHome };
    for (const char* model : {"0036", "0040"}) {
        for (const Motion motion : {Motion::Goto, Motion::Park, Motion::FindHome}) {
            CAPTURE(model, static_cast<int>(motion));
            FakeIoptronMount mount(model, /*landing_ra_error_arcsec=*/0.0);
            REQUIRE(mount.ok());
            FakeTaskClock clock;
            auto driver = hold_driver(mount, clock);
            age_past_connect_grace(clock);
            mount.set_system_status(2);
            if (motion == Motion::Goto) {
                driver->slew_to_coordinates_async(13.0, 20.0);
                REQUIRE(wait_for_goto_dispatch(mount));
            } else if (motion == Motion::Park) {
                driver->park();
            } else {
                driver->find_home();
                // A zero search (0036) lands only once a status 2 past its 2 s hold showed it moving.
                advance_polling(clock, std::chrono::seconds(6));
                CHECK(driver->get_slewing());
            }
            // The motion ends while nobody polls: tracking after a GOTO, parked, at home.
            mount.set_system_status(motion == Motion::Goto ? 1 : motion == Motion::Park ? 6 : 7);
            advance_polling(clock, std::chrono::seconds(6));
            const int pulses = mount.count(":Z");
            if (motion == Motion::Park) {
                require_alpaca_error([&] { driver->pulse_guide(3, 3000); },
                                     alpacacore::AlpacaError::InvalidWhileParked);
                CHECK(mount.count(":Z") == pulses);
            } else {
                if (motion == Motion::FindHome) {
                    // At home the mount does not track: that refuses the pulse now, not the ended motion (#3909).
                    std::string refusal;
                    CHECK(alpacacore::test::error_code_of([&] { driver->pulse_guide(3, 3000); }, &refusal) ==
                          alpacacore::AlpacaError::InvalidOperation);
                    CHECK(refusal.find("Tracking") != std::string::npos);
                    CHECK(mount.count(":Z") == pulses);
                    mount.set_system_status(1);
                    advance_polling(clock, std::chrono::seconds(6));
                }
                driver->pulse_guide(3, 3000);
                CHECK(mount.count(":Z") == pulses + 1);
                CHECK(driver->get_is_pulse_guiding());
            }
            driver->set_connected(false);
        }
    }
}

// ── Issue #2503: PulseGuide is refused on the axis a MoveAxis is driving ─────────────────────────────────────
//
// The pulse and the jog would drive the same motor at once. A pulse on the jogging axis is refused with
// InvalidOperation, nothing is sent and the jog keeps running (no stop goes out). A pulse on the other axis is
// accepted and leaves the jog running. ASCOM directions 0 (North) and 1 (South) move Dec (axis 1), 2 (East) and
// 3 (West) move RA (axis 0).
// Falsified by removing check_pulse_axis() or passing it the opposite axis in pulse_guide().
TEST_CASE("iOptron goto-safety - PulseGuide on the jogging axis is refused and the jog keeps running (#2503)",
          "[ioptron][telescope][unit][fake][pulseguide][moveaxis][goto-safety]") {
    struct Leg {
        int axis;
        int direction;        // on the jogging axis
        int other_direction;  // on the other axis
    };
    for (const Leg leg : {Leg{0, 2, 0}, Leg{0, 3, 1}, Leg{1, 0, 2}, Leg{1, 1, 3}}) {
        CAPTURE(leg.axis, leg.direction);
        FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
        REQUIRE(mount.ok());
        FakeTaskClock clock;
        auto driver = hold_driver(mount, clock);
        driver->move_axis(leg.axis, driver->get_axis_rate_range(leg.axis).first);
        const auto stops = [&] { return mount.count(":q") + mount.count(":Q#"); };
        const int pulses = mount.count(":Z");
        const int stops_before = stops();

        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { driver->pulse_guide(leg.direction, 1000); }, &message) ==
              alpacacore::AlpacaError::InvalidOperation);
        CHECK(message == "PulseGuide is not allowed on an axis MoveAxis is moving");
        CHECK(mount.count(":Z") == pulses);
        CHECK(stops() == stops_before);
        CHECK_FALSE(driver->get_is_pulse_guiding());
        CHECK(driver->get_slewing());

        driver->pulse_guide(leg.other_direction, 1000);
        CHECK(mount.count(":Z") == pulses + 1);
        CHECK(stops() == stops_before);
        CHECK(driver->get_is_pulse_guiding());
        CHECK(driver->get_slewing());

        driver->move_axis(leg.axis, 0.0);
        REQUIRE_NOTHROW(driver->pulse_guide(leg.direction, 1000));
        CHECK(mount.count(":Z") == pulses + 2);
        driver->set_connected(false);
    }
}

// Issue #2504, the settle trim boundary (HAE16, 0012, lands 12" off so a trim is due): a pulse is refused while the
// GOTO dispatches, through its settle wait (#3449) and while its trim runs, and accepted once the poll has landed it.
TEST_CASE(
    "iOptron goto-safety - PulseGuide refused until the poll has trimmed and landed the GOTO, accepted after (#2504)",
    "[ioptron][telescope][unit][fake][pulseguide][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/12.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->slew_to_coordinates_async(13.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    const int pulses = mount.count(":Z");
    require_alpaca_error([&] { driver->pulse_guide(3, 3000); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(mount.count(":Z") == pulses);

    // The fake landed 12" off and reads stopped: the poll's first tick past the dispatch window takes the first settle
    // sample (#3449); 500 ms on the second agrees and the trim goes out, which is part of the GOTO, so a pulse is
    // still refused while it runs.
    advance_polling(clock, std::chrono::seconds(5));
    CHECK(mount.count(":ZQ") == 0);
    require_alpaca_error([&] { driver->pulse_guide(3, 3000); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(mount.count(":Z") == pulses);
    poll_ticks(clock, 2);
    CHECK(mount.count(":ZQ") == 1);
    require_alpaca_error([&] { driver->pulse_guide(3, 3000); }, alpacacore::AlpacaError::InvalidOperation);
    // Past the trim's hold the poll's settle pair finds the mount stopped on its target and ends the GOTO: the pulse
    // is accepted.
    advance_polling(clock, std::chrono::seconds(3));
    poll_ticks(clock, 2);
    driver->pulse_guide(3, 3000);
    CHECK(mount.count(":Z") == pulses + 2);
    CHECK(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// Issue #2761: after a Sync the mount's physical frame is what decides the pier side it uses. SideOfPier names the
// side of the mount's own position, and DestinationSideOfPier the side of the RA the GOTO sends (the client RA less
// the Sync offset). Both used to mix the two frames, so a +1 h Sync near the meridian named the wrong side. The cases
// sync +0.3 h (4.2 degrees at Dec 20), inside the Sync bound (#2764).
namespace {

constexpr double kPierSiteLatitude = -33.856784;
constexpr double kPierSiteLongitude = 151.215297;
// The driver's pointing clock: SetUTCDate pins it, so the hour angles below do not depend on the host clock.
const auto kPierUtc = std::chrono::system_clock::from_time_t(1700000000);

// The RA, in hours, of the last ":SRA" the mount received (the RA the GOTO sent).
double last_sent_ra_hours(const FakeIoptronMount& mount) {
    const auto sent = mount.commands();
    for (auto it = sent.rbegin(); it != sent.rend(); ++it) {
        if (it->rfind(":SRA", 0) == 0) return std::atoll(it->substr(4, 9).c_str()) / (15.0 * 3600.0 * 100.0);
    }
    return -1.0;
}

int physical_side_for_ra(double ra_hours) {
    const double lst = alpacacore::util::local_sidereal_hours(kPierUtc, kPierSiteLongitude);
    return alpacacore::util::pier_side_for_hour_angle(alpacacore::util::shortest_ra_delta_hours(lst, ra_hours));
}

}  // namespace

TEST_CASE("iOptron SideOfPier - after a +0.3 h Sync it names the side of the mount's own position",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_gps(0, kPierSiteLatitude, kPierSiteLongitude);
    const double lst = alpacacore::util::local_sidereal_hours(kPierUtc, kPierSiteLongitude);
    const double physical_ra = alpacacore::util::wrap_hours(lst - 0.15);  // hour angle +0.15 h: pier east (0)
    mount.set_position(physical_ra, 20.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    driver->set_utc_date(kPierUtc);

    driver->sync_to_coordinates(alpacacore::util::wrap_hours(physical_ra + 0.3), 20.0);  // synced frame: HA -0.15
    age_past_connect_grace(clock);
    poll_ticks(clock, 2);

    REQUIRE(physical_side_for_ra(physical_ra) == 0);
    CHECK(driver->get_side_of_pier() == 0);
    CHECK(mount.count(":MS1#") == 0);  // nothing moved: the answer is the mount's position as it stands
    driver->set_connected(false);
}

TEST_CASE("iOptron DestinationSideOfPier - after a +0.3 h Sync it names the side the GOTO lands on",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_gps(0, kPierSiteLatitude, kPierSiteLongitude);
    const double lst = alpacacore::util::local_sidereal_hours(kPierUtc, kPierSiteLongitude);
    const double start_ra = alpacacore::util::wrap_hours(lst - 3.0);
    mount.set_position(start_ra, 20.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    driver->set_utc_date(kPierUtc);
    driver->sync_to_coordinates(alpacacore::util::wrap_hours(start_ra + 0.3), 20.0);  // offset +0.3 h

    // Client RA at hour angle -0.15 h (west, 1) in the synced frame; the mount's frame is 0.3 h earlier: HA +0.15 (0).
    const double client_ra = alpacacore::util::wrap_hours(lst + 0.15);
    const int destination = driver->get_destination_side_of_pier(client_ra, 20.0);

    driver->slew_to_coordinates_async(client_ra, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    const double sent_ra = last_sent_ra_hours(mount);  // the ledger: the RA the GOTO sent
    CHECK(sent_ra == Catch::Approx(alpacacore::util::wrap_hours(client_ra - 0.3)).margin(1e-4));
    advance_polling(clock, std::chrono::seconds(31));
    REQUIRE_FALSE(driver->get_slewing());
    advance_polling(clock, std::chrono::seconds(31));

    CHECK(mount.ra_hours() == Catch::Approx(sent_ra).margin(1e-4));  // the fake's position: it landed there
    const int landed = physical_side_for_ra(mount.ra_hours());
    CHECK(landed == 0);
    CHECK(destination == landed);
    CHECK(driver->get_side_of_pier() == landed);
    driver->set_connected(false);
}

// Issue #2764: the driver keeps a Sync as an RA/Dec offset, and nothing bounded it, so a 6 h Sync (a wrong plate solve
// or a client typo) was accepted and every later GOTO went to the wrong sky. A Sync that would move the reported
// pointing by more than util::kMaxSyncOffsetDegrees is refused with InvalidValue before anything changes: the mount
// gets no command but the position read, stays where it is, the offset and the target stay as they were.
namespace {

// Every command the mount received after the first `from`, less the position reads.
std::vector<std::string> sent_after(const FakeIoptronMount& mount, std::size_t from) {
    std::vector<std::string> out;
    const auto all = mount.commands();
    for (std::size_t i = from; i < all.size(); ++i) {
        if (all[i] != ":GEP#") out.push_back(all[i]);
    }
    return out;
}

}  // namespace

TEST_CASE("iOptron SyncToCoordinates - a 6 h Sync is refused with InvalidValue and changes nothing",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_position(3.0, 20.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    const std::size_t before = mount.commands().size();
    require_alpaca_error([&] { driver->sync_to_coordinates(9.0, 20.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(sent_after(mount, before).empty());
    CHECK(mount.ra_hours() == Catch::Approx(3.0).margin(1e-6));
    CHECK(mount.dec_degrees() == Catch::Approx(20.0).margin(1e-6));
    require_alpaca_error([&] { (void)driver->get_target_right_ascension(); },
                         alpacacore::AlpacaError::InvalidOperation);
    age_past_connect_grace(clock);
    poll_ticks(clock, 2);
    CHECK(driver->get_right_ascension() == Catch::Approx(3.0).margin(1e-4));  // no offset was stored

    // Within the bound (0.25 h at Dec 20 is 3.5 degrees on the sky) the Sync is accepted and served.
    driver->sync_to_coordinates(3.25, 20.0);
    CHECK(driver->get_right_ascension() == Catch::Approx(3.25).margin(1e-4));
    CHECK(mount.ra_hours() == Catch::Approx(3.0).margin(1e-6));
    driver->set_connected(false);
}

// #2642: a configured sync bound refuses a Sync just past it and takes one just inside it.
TEST_CASE("iOptron SyncToCoordinates - a configured 2 degree bound refuses 2.1 degrees and takes 1.9",
          "[ioptron][telescope][unit][fake][goto-safety][motion-limits]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_position(3.0, 20.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    driver->set_max_sync_offset_degrees(2.0);
    const std::size_t before = mount.commands().size();
    require_alpaca_error([&] { driver->sync_to_coordinates(3.0, 22.1); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(sent_after(mount, before).empty());
    REQUIRE_NOTHROW(driver->sync_to_coordinates(3.0, 21.9));
    driver->set_connected(false);
}

TEST_CASE("iOptron SyncToTarget - a 6 h Sync is refused with InvalidValue and changes nothing",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_position(3.0, 20.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    driver->set_target_right_ascension(9.0);
    driver->set_target_declination(20.0);
    const std::size_t before = mount.commands().size();
    require_alpaca_error([&] { driver->sync_to_target(); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(sent_after(mount, before).empty());
    CHECK(mount.ra_hours() == Catch::Approx(3.0).margin(1e-6));
    age_past_connect_grace(clock);
    poll_ticks(clock, 2);
    CHECK(driver->get_right_ascension() == Catch::Approx(3.0).margin(1e-4));

    driver->set_target_right_ascension(3.25);
    driver->sync_to_target();
    CHECK(driver->get_right_ascension() == Catch::Approx(3.25).margin(1e-4));
    driver->set_connected(false);
}

// A send that fails on a link that stays up (#2753). The cases that call mount.reset_link() meet a hangup, which loses
// the link at once (decision 0009 rule 2a, #2718); a send timeout, EHOSTUNREACH or ENETUNREACH does not, and these
// cases run the failed-send paths for it through the wrapper's send-fault seam: the command is not written, the socket
// stays up, and the mount answers every other command.
namespace {

using IoptronSendFault = alpacacore::test::SendFaultGuard<alpacacore::vendor::ioptron::iOptronProtocolWrapper>;

std::function<bool(const std::string&)> starts_with(std::string prefix) {
    return [prefix = std::move(prefix)](const std::string& command) { return command.rfind(prefix, 0) == 0; };
}

}  // namespace

TEST_CASE("iOptron clock sync - disconnect cancels the retry of a site write on a healthy link",
          "[ioptron][telescope][unit][fake][taskclock][send-fault]") {
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    IoptronSendFault fault(EHOSTUNREACH, starts_with(":SLA"));
    auto driver = io::create_ioptron_telescope_with_site(0, loopback_endpoint(mount.port()), -33.856784, 151.215297,
                                                         std::nullopt, false, clock);
    io::set_state_poll_paused_for_testing(*driver, true);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(5)));
    fault.arm();
    clock.advance(std::chrono::milliseconds(250));
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(fault.failed() == 1);
    REQUIRE(driver->get_connected());
    REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(5)));  // paused poll and the 750 ms site retry

    auto disconnected = std::async(std::launch::async, [&] { driver->set_connected(false); });
    const bool joined_without_advancing = disconnected.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    if (!joined_without_advancing) {
        clock.advance(std::chrono::milliseconds(750));  // release an uncancellable retry before reporting the failure
    }
    disconnected.get();
    CHECK(joined_without_advancing);
    CHECK(fault.failed() == 1);
    CHECK(mount.count(":SLO") == 0);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("iOptron zero search stops when the second start cannot reach a healthy mount",
          "[ioptron][telescope][unit][fake][send-fault]") {
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    io::set_state_poll_paused_for_testing(*driver, true);
    age_past_connect_grace(clock);
    driver->find_home();
    REQUIRE(mount.count(":MSH#") == 1);
    mount.set_system_status(0);
    advance_polling(clock, std::chrono::milliseconds(5100));
    IoptronSendFault fault(EHOSTUNREACH, starts_with(":MSH#"));
    fault.arm();
    io::poll_state_now_for_testing(*driver);
    fault.disarm();
    REQUIRE(fault.failed() == 1);
    CHECK(mount.count(":MSH#") == 1);
    CHECK(mount.count(":Q#") == 1);
    const std::string failure = slewing_failure(*driver);
    CHECK(contains(failure, "sending :MSH# again failed"));
    CHECK(contains(failure, "the mount was stopped"));
    CHECK_FALSE(driver->get_at_home());
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("iOptron zero search reports a failed status read at its bound and the outcome of its stop",
          "[ioptron][telescope][unit][fake][send-fault]") {
    const bool refuse_stop = GENERATE(false, true);
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    io::set_state_poll_paused_for_testing(*driver, true);
    age_past_connect_grace(clock);
    WatchdogThread watchdog;
    watchdog.install(*driver);

    driver->find_home();
    REQUIRE(clock.wait_for_waiter_thread(watchdog.id->load(), std::chrono::seconds(5)));
    IoptronSendFault fault(EHOSTUNREACH, [refuse_stop](const std::string& command) {
        return command == ":GLS#" || (refuse_stop && command == ":Q#");
    });
    fault.arm();
    advance_polling(clock, std::chrono::seconds(121));
    REQUIRE(wait_until([&] { return refuse_stop ? fault.failed() == 2 : mount.count(":Q#") == 1; }));
    fault.disarm();
    io::poll_state_now_for_testing(*driver);
    const std::string failure = slewing_failure(*driver);
    CHECK(contains(failure, "no zero sensor search status could be read at its 120 s bound"));
    CHECK(contains(failure, refuse_stop ? "stopping the mount failed" : "the mount was stopped"));
    CHECK(mount.count(":Q#") == (refuse_stop ? 0 : 1));
    CHECK_FALSE(driver->get_at_home());
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("iOptron Connect releases the mount when the state poll thread cannot start",
          "[ioptron][telescope][unit][fake][connect]") {
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = io::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    const bool unexpected_failure = GENERATE(false, true);
    bool refuse = true;
    io::seams_for_testing(*driver).state_poll_spawn.set([&](std::function<void()> body) {
        if (std::exchange(refuse, false)) {
            if (unexpected_failure) throw 7;
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        }
        return std::thread(std::move(body));
    });
    if (unexpected_failure) {
        CHECK_THROWS_AS(driver->set_connected(true), int);
    } else {
        const auto failure = alpacacore::test::alpaca_error_message([&] { driver->set_connected(true); },
                                                                    alpacacore::AlpacaError::DriverException);
        CHECK(contains(failure, "the state poll did not start"));
    }
    CHECK_FALSE(driver->get_connected());
    CHECK(io::iOptronProtocolWrapper::link_holder_for_testing() == nullptr);
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_name() != "iOptron Telescope");
    driver->set_connected(false);
}

TEST_CASE("iOptron connect survives an unavailable mount identity, UTC and meridian treatment",
          "[ioptron][telescope][unit][fake][send-fault]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    const std::string name = driver->get_name();
    REQUIRE(name != "iOptron Telescope");
    driver->set_connected(false);

    IoptronSendFault fault(EHOSTUNREACH, [](const std::string& command) {
        return command == ":MountInfo#" || command == ":GUT#" || command == ":GMT#";
    });
    fault.arm();
    REQUIRE_NOTHROW(driver->set_connected(true));
    CHECK(driver->get_connected());
    CHECK(driver->get_name() == "iOptron Telescope");
    require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(fault.failed() >= 3);
    driver->set_connected(false);
    fault.disarm();
    driver->set_connected(true);
    CHECK(driver->get_name() == name);
    CHECK_NOTHROW((void)driver->get_utc_date());
    driver->set_connected(false);
}

// Falsified by: using the absent Connect-time reply as a clock sample or skipping the site's own query.
TEST_CASE("iOptron Connect can prime the site when its clock sample is unavailable",
          "[ioptron][telescope][unit][fake][send-fault][utcdate]") {
    const bool fallback_available = GENERATE(false, true);
    CAPTURE(fallback_available);
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_utc_reply("-18010000000000000#");
    mount.set_gps(0, -33.856784, 151.215297);
    FakeTaskClock clock;
    auto driver = link_driver(loopback_endpoint(mount.port()), clock);
    std::atomic<int> attempts{0};
    const int missing_replies = fallback_available ? 1 : 2;
    IoptronSendFault fault(EHOSTUNREACH, [&](const std::string& command) {
        return command == ":GUT#" && attempts.fetch_add(1) < missing_replies;
    });
    fault.arm();
    REQUIRE_NOTHROW(driver->set_connected(true));
    fault.disarm();
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    CHECK(attempts.load() == 2);
    CHECK(fault.failed() == missing_replies);
    CHECK(mount.count(":GUT#") == (fallback_available ? 1 : 0));
    require_alpaca_error([&] { (void)driver->get_utc_date(); }, AlpacaError::InvalidOperation);

    const int status_reads = mount.count(":GLS#");
    CHECK(driver->get_site_latitude() == Catch::Approx(-33.856784).margin(1e-5));
    CHECK(driver->get_site_longitude() == Catch::Approx(151.215297).margin(1e-5));
    CHECK(mount.count(":GLS#") == status_reads + (fallback_available ? 0 : 1));
    CHECK(mount.count(":GUT#") == 1);
    require_alpaca_error([&] { (void)driver->get_utc_date(); }, AlpacaError::InvalidOperation);
    driver->set_connected(false);
}

TEST_CASE("iOptron unconfirmed GOTO reports a failed status read and whether its stop reached the mount",
          "[ioptron][telescope][unit][fake][send-fault]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    mount.set_goto_tracks_off(true);
    mount.set_goto_reply("x", /*moves=*/true);  // it starts moving despite the unexpected reply

    bool fail_before = false;
    bool fail_stop = false;
    SECTION("a missing status before the GOTO prevents its later motion from confirming it") { fail_before = true; }
    SECTION("a missing status after the GOTO requires a stop") {}
    SECTION("a stop write that fails is reported to the client") { fail_stop = true; }
    IoptronSendFault fault(EHOSTUNREACH, [&](const std::string& command) {
        if (command == ":Q#") return fail_stop;
        if (command != ":GLS#") return false;
        const bool dispatched = mount.count(":MS1#") > 0;
        return fail_before ? !dispatched : dispatched;
    });
    const alpacacore::test::CaseLog log("iOptron");
    fault.arm();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    std::string failure;
    REQUIRE(wait_until([&] {
        failure = slewing_failure(*driver);
        return contains(failure, "its status does not confirm the slew");
    }));
    CHECK(contains(failure, fail_stop ? "the stop could not be sent" : "the mount was sent a stop"));
    CHECK(mount.count(":MS1#") == 1);
    CHECK(mount.count(":MS2#") == 0);
    REQUIRE(wait_until([&] { return mount.count(":Q#") == (fail_stop ? 0 : 1); }));
    CHECK(fault.failed() == (fail_stop ? 2 : 1));
    CHECK(driver->get_connected());
    fault.disarm();
    // A client can repeat the GOTO, and its failure names the consequence: the read's own line is INFO (#3806).
    CHECK(log.count("Status read before a GOTO failed") == (fail_before ? 1 : 0));
    CHECK(log.count("Status read before a GOTO failed", alpacacore::logging::LogLevel::Info) == (fail_before ? 1 : 0));
    driver->set_connected(false);
}

TEST_CASE("iOptron Telescope Driver - AbortSlew whose stop fails on a latched fault keeps the latch (#728)",
          "[ioptron][telescope][unit][fake][fault][send-fault]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, loopback_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    latch_by_polls(*driver, clock, mount);

    // The blind :Q# cannot be written on the live link: the stop was not sent, AbortSlew must say so, and the latch
    // must stay set.
    IoptronSendFault fault(EHOSTUNREACH, starts_with(":Q#"));
    fault.arm();
    try {
        driver->abort_slew();
        FAIL("AbortSlew succeeded although its stop could not be sent");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(contains(ex.what(), "AbortSlew failed"));
    }
    CHECK(fault.failed() == 1);
    CHECK(driver->get_connected());  // the link stayed up
    CHECK(contains(sync_failure(*driver), kLatched));
    require_alpaca_error([&]() { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::DriverException);

    fault.disarm();
    driver->set_connected(false);
}

// Rule 2: a failed dispatch clears the window. The synchronous slew's :SRA# write fails; Slewing reads the status
// cached at connect instead of the 2 s window.
TEST_CASE("iOptron hold window - a synchronous SlewToCoordinates whose dispatch fails leaves Slewing false",
          "[ioptron][telescope][unit][fake][hold-window][send-fault]") {
    // A dispatch that fails to fail runs the synchronous slew, which waits on a clock this case never steps (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    IoptronSendFault fault(EHOSTUNREACH, starts_with(":SRA"));
    fault.arm();
    CHECK_THROWS(driver->slew_to_coordinates(12.0, 20.0));
    CHECK(fault.failed() >= 1);
    CHECK(driver->get_connected());
    CHECK_FALSE(driver->get_slewing());
    fault.disarm();
    driver->set_connected(false);
}

// A synchronous slew whose dispatch throws also ends slew_in_progress_. Left true, it would stop the #843 mask: the
// mount's system status 2 during a guide pulse would read as Slewing. The status 2 is the one cached at connect, and
// the :SRA# write fails after the pulse, so no read goes to it.
TEST_CASE("iOptron hold window - a failed synchronous slew does not unmask a guide pulse",
          "[ioptron][telescope][unit][fake][hold-window][pulseguide][send-fault]") {
    // A dispatch that fails to fail runs the synchronous slew, which waits on a clock this case never steps (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(2);
    alpacacore::test::FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    driver->pulse_guide(0, 2000);
    REQUIRE(driver->get_is_pulse_guiding());
    IoptronSendFault fault(EHOSTUNREACH, starts_with(":SRA"));
    fault.arm();
    CHECK_THROWS(driver->slew_to_coordinates(12.0, 20.0));
    CHECK(fault.failed() >= 1);
    CHECK(driver->get_connected());
    CHECK(driver->get_is_pulse_guiding());
    CHECK_FALSE(driver->get_slewing());
    fault.disarm();
    driver->set_connected(false);
}

// Rule 2: a Park whose :MP1# cannot be written takes its window back.
TEST_CASE("iOptron hold window - a Park whose command fails leaves Slewing false",
          "[ioptron][telescope][unit][fake][hold-window][send-fault]") {
    alpacacore::test::FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    IoptronSendFault fault(EHOSTUNREACH, starts_with(":MP1"));
    fault.arm();
    require_alpaca_error([&] { driver->park(); }, alpacacore::AlpacaError::DriverException);
    CHECK(fault.failed() >= 1);
    CHECK(driver->get_connected());
    CHECK_FALSE(driver->get_slewing());
    fault.disarm();
    driver->set_connected(false);
}

// Rule 2: a PulseGuide whose command cannot be written leaves no pulse window: IsPulseGuiding is false and the next Dec
// read is the cached position, not a prediction. Inside the 30 s connect cache, so no read goes to the mount.
TEST_CASE("iOptron hold window - a PulseGuide whose command fails leaves no pulse window",
          "[ioptron][telescope][unit][fake][hold-window][pulseguide][send-fault]") {
    alpacacore::test::FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_position(10.0, 20.0);
    alpacacore::test::FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    REQUIRE(driver->get_declination() == Catch::Approx(20.0));

    driver->pulse_guide(2, 3000);
    REQUIRE(driver->get_is_pulse_guiding());
    IoptronSendFault fault(EHOSTUNREACH, starts_with(":Z"));
    fault.arm();
    CHECK_THROWS(driver->pulse_guide(0, 2000));
    CHECK(fault.failed() >= 1);
    CHECK(driver->get_connected());
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(driver->get_declination() == Catch::Approx(20.0));
    fault.disarm();
    driver->set_connected(false);
}

// ── Issue #2818: Command* carries no motion or limit command unless the device allows it ──────────────────────
//
// The fake splits what it receives on '#', so a refused string that reached it would show in its ledger; the state
// poll only reads, so asserting by the refused command's prefix is exact.
TEST_CASE("iOptron Command* refuses motion and limit commands and sends nothing",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    REQUIRE_FALSE(driver->allow_raw_motion_commands());

    for (const std::string command : {":MS2#", ":SAL-89#", ":mw#"}) {
        for (const bool raw : {true, false}) {
            CAPTURE(command, raw);
            require_alpaca_error([&] { driver->command_blind(command, raw); },
                                 alpacacore::AlpacaError::InvalidOperation);
            require_alpaca_error([&] { driver->command_bool(command, raw); },
                                 alpacacore::AlpacaError::InvalidOperation);
            require_alpaca_error([&] { driver->command_string(command, raw); },
                                 alpacacore::AlpacaError::InvalidOperation);
        }
    }
    CHECK(mount.count(":MS2") == 0);
    CHECK(mount.count(":SAL") == 0);
    CHECK(mount.count(":mw") == 0);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// The mount splits on '#' and would run the second command: a read in front never carries a move through.
TEST_CASE("iOptron Command* refuses a read with a motion command behind it",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    const int reads_before = mount.count(":GLS#");

    require_alpaca_error([&] { driver->command_blind(":GLS#:MS2#", true); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->command_bool(":GLS#:MS2#", true); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->command_string(":GLS#:MS2#", true); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(mount.count(":MS2") == 0);
    CHECK(mount.count(":GLS#") == reads_before);
    driver->set_connected(false);
}

TEST_CASE("iOptron CommandString still answers a read", "[ioptron][telescope][unit][fake][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    const int reads_before = mount.count(":GLS#");

    const std::string reply = driver->command_string(":GLS#", true);
    CHECK(mount.count(":GLS#") == reads_before + 1);
    // :GLS# is sign, 8 + 8 digits of longitude and latitude, then the status digits and '#'.
    CHECK(reply.size() >= 20);
    CHECK(driver->command_string(":GLS#", false) == reply);
    CHECK(mount.count(":GLS#") == reads_before + 2);
    driver->set_connected(false);
}

TEST_CASE("iOptron Command* sends a motion command once the device allows it",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    driver->set_allow_raw_motion_commands(true);
    driver->command_blind(":MS2#", true);
    CHECK(mount.count(":MS2#") == 1);
    driver->command_blind(":SAL-89#", false);
    CHECK(mount.count(":SAL-89#") == 1);
    driver->set_connected(false);
}

// ── Issue #2858: a raw read is answered on its own exchange ─────────────────────────────────────────────────────
//
// Sent blind, a read's reply that comes after the ack drain (50 ms over TCP) is read as the next command's reply.
TEST_CASE("iOptron CommandBlind of a read waits for its reply (#2858)",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    mount.set_command_reply_delay(":GAL#", std::chrono::milliseconds(400));

    CHECK(driver->command_blind(":GAL#", true).empty());
    CHECK(driver->command_string(":GMT#", true) == "0030");
    driver->set_connected(false);
}

TEST_CASE("iOptron CommandBool with raw=false returns the reply (#2858)",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    CHECK_FALSE(driver->command_bool(":GAL#", false));  // "-20" (the fake's default), not "1"
    CHECK_FALSE(driver->command_bool(":GAL#", true));
    driver->set_connected(false);
}

// ── Issue #2819: the read-only motionsafety Action ───────────────────────────────────────────────────────────
//
// Ara and the guider run automated polar alignment only on a driver that lists motionsafety. The reply comes from
// state the driver already holds, so the mount sees nothing: its command ledger is the same before and after.
TEST_CASE("iOptron motionsafety reports its v1 payload and sends nothing",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    const auto actions = driver->get_supported_actions();
    CHECK(std::find(actions.begin(), actions.end(), "motionsafety") != actions.end());
    CHECK(driver->can_action("MotionSafety"));  // action names are case-insensitive
    const auto sent = mount.commands().size();
    const std::string expected =
        "{\"version\":1,\"refusal_reaim\":false,\"raw_motion_filter\":true,\"pier_side_source\":\"ha_model\","
        "\"driver_limits\":true}";
    CHECK(driver->action("motionsafety", "") == expected);
    CHECK(driver->action("MotionSafety", "") == expected);
    CHECK(mount.commands().size() == sent);
    driver->set_connected(false);
    CHECK_FALSE(driver->can_action("motionsafety"));
    alpacacore::test::require_alpaca_error([&] { (void)driver->action("motionsafety", ""); },
                                           alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("iOptron motionsafety reports no raw motion filter while raw motion commands are allowed",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    driver->set_allow_raw_motion_commands(true);
    const auto sent = mount.commands().size();
    CHECK(driver->action("motionsafety", "") ==
          "{\"version\":1,\"refusal_reaim\":false,\"raw_motion_filter\":false,\"pier_side_source\":\"ha_model\","
          "\"driver_limits\":true}");
    CHECK(mount.commands().size() == sent);
    driver->set_connected(false);
}

// ── Issues #2766 and #2770: the mount's own altitude limit (:GAL#) ──────────────────────────────────────────────
//
// The driver reads :GAL# and :GMT# at connect (and :GAL# again for a command that finds it unread, #3774) and never
// writes them. A limit at or below -30 degrees (builds before 5.0.0-beta.1 wrote -89 on a refused GOTO) refuses GOTOs
// (equatorial and Alt/Az) unless the device's "Accept a low altitude limit" setting is on; an unread limit is "not
// verified" and refuses them too. The firmware's limit does not apply to arrow motion, so a MoveAxis whose altitude
// falls below it is stopped with the verified per-axis stop.

namespace {

// Where every MoveAxis floor case points: a site at latitude +90, where the altitude is the Declination whatever the
// sidereal time, so a case sets the altitude with set_position() alone.
void at_north_pole(FakeIoptronMount& mount, double dec_degrees) {
    mount.set_gps(0, 90.0, 0.0);
    mount.set_position(6.0, dec_degrees);
}

// Steps the poll until the fake has received `command` or 40 periods (10 s of task time) have passed.
void poll_until_sent(FakeTaskClock& clock, FakeIoptronMount& mount, const std::string& command) {
    for (int i = 0; i < 40 && mount.count(command) == 0; ++i) poll_ticks(clock, 1);
}

// Starts (or renews) a jog and waits until its cap body, which runs the altitude floor, waits on the task clock: a
// body that starts late would miss the ticks the case steps next and take a later frame as the jog's first.
void jog(alpacacore::TelescopeDriver& driver, FakeTaskClock& clock, MotionBoundThread& cap, int axis, double rate) {
    driver.move_axis(axis, rate);
    REQUIRE(clock.wait_for_waiter_thread(cap.current(), std::chrono::seconds(5)));
}

}  // namespace

TEST_CASE("iOptron altitude limit - a -89 degree :GAL# limit warns and refuses an equatorial GOTO",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("-89#");
    mount.set_position(2.0, 10.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    CHECK(mount.count(":GAL#") == 1);
    CHECK(mount.count(":GMT#") == 1);
    CHECK(contains(driver->get_description(), "the mount's altitude limit is -89"));

    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->slew_to_coordinates_async(5.5, 20.0); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::InvalidOperation));
    CHECK(contains(message, "set it in the hand controller"));
    // The synchronous GOTO waits on the task clock if it runs: step the clock until it returns.
    auto sync_slew = std::async(std::launch::async, [&] { driver->slew_to_coordinates(5.5, 20.0); });
    const auto real_bound = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (sync_slew.wait_for(std::chrono::milliseconds(2)) != std::future_status::ready &&
           std::chrono::steady_clock::now() < real_bound) {
        advance_polling(clock, std::chrono::milliseconds(100));
    }
    REQUIRE(sync_slew.wait_for(std::chrono::seconds(0)) == std::future_status::ready);
    require_alpaca_error([&] { sync_slew.get(); }, alpacacore::AlpacaError::InvalidOperation);
    driver->set_target_right_ascension(5.5);
    driver->set_target_declination(20.0);
    require_alpaca_error([&] { driver->slew_to_target_async(); }, alpacacore::AlpacaError::InvalidOperation);
    poll_ticks(clock, 2);

    CHECK(mount.count(":MS1#") == 0);
    CHECK(mount.count(":MS2#") == 0);
    CHECK(mount.count(":SAL") == 0);
    CHECK(mount.count(":SMT") == 0);
    CHECK(mount.ra_hours() == Catch::Approx(2.0).margin(1e-6));
    CHECK(mount.dec_degrees() == Catch::Approx(10.0).margin(1e-6));
    driver->set_connected(false);
}

// Falsified by: retaining the last session's altitude-limit warning after a successful reconnect or Disconnect, or
// ioptron_telescope_driver.cpp:678 the connect's session reset storing another value than kNoLimitWarning (the
// description shows a warning while the reconnect reads the mount, before its own :GAL#).
TEST_CASE("iOptron altitude limit - the warning belongs to the current session",
          "[ioptron][telescope][unit][fake][link-lost][goto-safety]") {
    FakeTaskClock clock;
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    auto driver = link_driver(loopback_endpoint(mount.port()), clock);
    const auto description = driver->get_description();
    mount.set_altitude_limit_reply("-89#");
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    REQUIRE(contains(driver->get_description(), "the mount's altitude limit is -89"));

    latch_by_polls(*driver, clock, mount);
    advance_polling(clock, alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)driver->get_tracking(); }, AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_connected());
    mount.set_fail_reads(false);
    mount.set_altitude_limit_reply("-20#");
    std::optional<bool> connected_during_time_sample;
    std::optional<std::string> description_during_time_sample;
    {
        const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                                 [&](auto, std::string_view message) {
                                                     if (message.starts_with("CMD :GUT# RESP ")) {
                                                         connected_during_time_sample = driver->get_connected();
                                                         description_during_time_sample = driver->get_description();
                                                     }
                                                 });
        driver->set_connected(true);
    }
    CHECK(connected_during_time_sample == std::optional<bool>(false));
    // The session reset dropped the old warning before the mount is read; the new :GAL# has not answered yet.
    CHECK(description_during_time_sample == std::optional<std::string>(description));
    CHECK(driver->get_description() == description);

    driver->set_connected(false);
    mount.set_altitude_limit_reply("-89#");
    driver->set_connected(true);
    REQUIRE(contains(driver->get_description(), "the mount's altitude limit is -89"));
    driver->set_connected(false);
    CHECK(driver->get_description() == description);
}

TEST_CASE("iOptron altitude limit - with Accept a low altitude limit on, the same GOTO runs",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("-89#");
    mount.set_position(2.0, 10.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    io::set_accept_low_altitude_limit(*driver, true);
    CHECK(contains(driver->get_description(), "the mount's altitude limit is -89"));  // still warned

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    // The fake records :MS1# before applying the target coordinates.
    REQUIRE(wait_until([&] {
        return mount.ra_hours() == Catch::Approx(5.5).margin(1e-4) &&
               mount.dec_degrees() == Catch::Approx(20.0).margin(1e-4);
    }));
    CHECK(mount.count(":MS1#") == 1);
    REQUIRE_NOTHROW(driver->abort_slew());
    driver->set_connected(false);
    CHECK(mount.count(":SAL") == 0);
    CHECK(mount.count(":SMT") == 0);
}

TEST_CASE("iOptron altitude limit - a malformed :GAL# reply is not verified and refuses GOTO and MoveAxis",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    // Unsupported command, or a correctly framed angle outside the signed -89 to +89 degree range.
    const std::string reply = GENERATE(std::string("0#"), std::string("+90#"), std::string("-90#"));
    CAPTURE(reply);
    mount.set_altitude_limit_reply(reply);
    mount.set_position(2.0, 10.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    CHECK(contains(driver->get_description(), "altitude limit could not be read; GOTOs and MoveAxis are refused"));
    io::set_accept_low_altitude_limit(*driver, true);  // the override lifts the GOTO refusal: the warning says so
    CHECK(contains(driver->get_description(), "altitude limit could not be read; MoveAxis is refused"));
    io::set_accept_low_altitude_limit(*driver, false);

    // A value only the mount supplies and it did not answer: DriverException (decision 0010 rule 8).
    require_alpaca_error([&] { driver->slew_to_coordinates_async(5.5, 20.0); },
                         alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&] { driver->move_axis(0, driver->get_axis_rate_range(0).second); },
                         alpacacore::AlpacaError::DriverException);
    poll_ticks(clock, 2);

    CHECK(mount.count(":MS1#") == 0);
    CHECK(mount.count(":mw#") + mount.count(":me#") == 0);
    CHECK(mount.count(":SR") == 0);
    CHECK_FALSE(driver->get_slewing());
    CHECK(mount.ra_hours() == Catch::Approx(2.0).margin(1e-6));
    CHECK(mount.dec_degrees() == Catch::Approx(10.0).margin(1e-6));
    driver->set_connected(false);
}

TEST_CASE("iOptron stops an RA jog when a fresh status still has no position to check its altitude",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("+10#");
    at_north_pole(mount, 15.0);
    mount.fail_next_position_reads(1);  // The connect seed has status, but no position.
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    io::set_state_poll_paused_for_testing(*driver, true);
    MotionBoundThread cap;
    cap.attach(*driver);
    const double rate = driver->get_axis_rate_range(0).second;

    jog(*driver, clock, cap, 0, rate);
    poll_ticks(clock, 6);
    const auto reads = mount.count(":GLS#");
    jog(*driver, clock, cap, 0, rate);  // The renewal refreshes the stale status but does not need a pier-side read.
    REQUIRE(mount.count(":GLS#") > reads);
    poll_until_sent(clock, mount, ":qR#");
    REQUIRE(mount.count(":qR#") == 1);
    poll_ticks(clock, 4);
    CHECK(contains(slewing_failure(*driver), "altitude of the move can no longer be checked"));
    driver->set_connected(false);
}

TEST_CASE("iOptron MoveAxis - a jog that falls below the :GAL# altitude limit is stopped and Slewing raises",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("+10#");
    at_north_pole(mount, 15.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);

    jog(*driver, clock, cap, 1, -driver->get_axis_rate_range(1).second);  // Dec falls: the altitude falls
    poll_ticks(clock, 2);
    REQUIRE(mount.count(":qD#") == 0);
    mount.set_position(6.0, 9.0);  // the jog carried the tube below the 10 degree limit
    poll_until_sent(clock, mount, ":qD#");
    CHECK(mount.count(":qD#") == 1);
    poll_ticks(clock, 4);  // the stop check: two still reads 500 ms apart
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));

    CHECK(mount.count(":qD#") == 1);  // verified at once: no resend
    CHECK(mount.count(":Q#") == 0);
    CHECK(mount.count(":ms#") + mount.count(":mn#") == 1);
    CHECK(mount.dec_degrees() == Catch::Approx(9.0).margin(1e-6));
    CHECK(contains(slewing_failure(*driver), "MoveAxis stopped at the mount's altitude limit 10"));
    driver->abort_slew();
    CHECK(alpacacore::test::slewing_ends_verified(*driver, clock));
    driver->set_connected(false);
}

// A jog the floor stopped must not start again the same way: each restart would carry the tube a further two polls
// below the limit before the floor stops it again. The other direction stays open so the tube can be brought back up.
TEST_CASE("iOptron MoveAxis - after a floor stop the same direction is refused and the other direction runs",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("+10#");
    at_north_pole(mount, 15.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    const double rate = driver->get_axis_rate_range(1).second;

    jog(*driver, clock, cap, 1, -rate);  // Dec falls: the altitude falls
    poll_ticks(clock, 2);
    mount.set_position(6.0, 9.0);  // the jog carried the tube below the 10 degree limit
    poll_until_sent(clock, mount, ":qD#");
    poll_ticks(clock, 4);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(mount.count(":qD#") == 1);
    REQUIRE(mount.count(":ms#") + mount.count(":mn#") == 1);

    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->move_axis(1, -rate); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::InvalidOperation));
    CHECK(contains(message, "altitude limit 10"));
    CHECK(mount.count(":ms#") + mount.count(":mn#") == 1);  // no arrow command for the refused restart

    jog(*driver, clock, cap, 1, rate);  // Dec rises: the altitude rises, away from the limit
    CHECK(mount.count(":ms#") + mount.count(":mn#") == 2);
    mount.set_position(6.0, 11.0);  // back above the limit
    poll_ticks(clock, 2);
    driver->move_axis(1, 0.0);

    jog(*driver, clock, cap, 1, -rate);  // above the limit the same direction runs again
    CHECK(mount.count(":ms#") + mount.count(":mn#") == 3);
    driver->move_axis(1, 0.0);
    driver->set_connected(false);
}

// Tracking can lower the tube faster than a slow raising jog lifts it, so the floor stops that jog too. That stop
// must not re-open the lowering direction: pressing the two directions in turn would walk the tube down.
TEST_CASE("iOptron MoveAxis - a floor stop of the other direction keeps the first direction refused",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("+10#");
    at_north_pole(mount, 15.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    const double rate = driver->get_axis_rate_range(1).second;

    jog(*driver, clock, cap, 1, -rate);
    poll_ticks(clock, 2);
    mount.set_position(6.0, 9.0);
    poll_until_sent(clock, mount, ":qD#");
    poll_ticks(clock, 4);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(mount.count(":qD#") == 1);

    jog(*driver, clock, cap, 1, rate);  // the raising direction runs
    poll_ticks(clock, 2);
    mount.set_position(6.0, 8.0);  // yet the altitude still falls
    poll_until_sent(clock, mount, ":qD#");
    poll_ticks(clock, 4);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(mount.count(":qD#") == 2);
    REQUIRE(mount.count(":ms#") + mount.count(":mn#") == 2);

    CHECK(alpacacore::test::error_code_of([&] { driver->move_axis(1, -rate); }) ==
          static_cast<int>(alpacacore::AlpacaError::InvalidOperation));
    CHECK(mount.count(":ms#") + mount.count(":mn#") == 2);  // no arrow command for the refused restart

    jog(*driver, clock, cap, 1, rate);  // the raising direction stays open
    CHECK(mount.count(":ms#") + mount.count(":mn#") == 3);
    driver->move_axis(1, 0.0);
    driver->set_connected(false);
}

// The floor mark outlives a disconnect. A reconnect whose first position read fails holds no altitude, so the
// restart cannot be checked: that is a value only the mount supplies (DriverException, decision 0010 rule 8).
TEST_CASE("iOptron MoveAxis - an unknown altitude after a floor stop refuses the restart with DriverException",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("+10#");
    at_north_pole(mount, 15.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    const double rate = driver->get_axis_rate_range(1).second;

    jog(*driver, clock, cap, 1, -rate);
    poll_ticks(clock, 2);
    mount.set_position(6.0, 9.0);
    poll_until_sent(clock, mount, ":qD#");
    poll_ticks(clock, 4);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(mount.count(":qD#") == 1);

    driver->set_connected(false);
    mount.fail_next_position_reads(1);  // the connect seed's :GEP# read fails
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->move_axis(1, -rate); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(contains(message, "altitude"));
    CHECK(mount.count(":ms#") + mount.count(":mn#") == 1);  // no arrow command for the refused restart
    driver->set_connected(false);
}

TEST_CASE("iOptron MoveAxis - a floor stop the mount ignores is sent 3 times and Slewing names the altitude limit",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("+10#");
    at_north_pole(mount, 15.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);

    jog(*driver, clock, cap, 1, -driver->get_axis_rate_range(1).second);
    poll_ticks(clock, 2);
    mount.set_position(6.0, 9.0);
    mount.set_system_status(2);  // the mount keeps reporting motion whatever it is sent
    poll_until_sent(clock, mount, ":qD#");
    CHECK(mount.count(":qD#") == 1);
    poll_ticks(clock, 14);  // the 3 s stop budget: a round is 1 s
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));

    CHECK(mount.count(":qD#") == 3);
    CHECK(mount.count(":Q#") == 0);
    const std::string failure = slewing_failure(*driver);
    CHECK(contains(failure, "MoveAxis stopped at the mount's altitude limit 10"));
    CHECK(contains(failure, "; the stop failed: "));
    CHECK(contains(failure, alpacacore::util::kStopNotVerifiedText));
    CHECK(mount.dec_degrees() == Catch::Approx(9.0).margin(1e-6));
    mount.set_system_status(1);
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("iOptron MoveAxis - a jog that raises the altitude from below the :GAL# limit runs until it falls again",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("+10#");
    at_north_pole(mount, 5.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);

    jog(*driver, clock, cap, 1, driver->get_axis_rate_range(1).second);  // Dec rises: the altitude rises
    poll_ticks(clock, 4);
    mount.set_position(6.0, 6.0);
    poll_ticks(clock, 4);
    mount.set_position(6.0, 7.0);
    poll_ticks(clock, 4);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));

    CHECK(mount.count(":qD#") == 0);
    CHECK(mount.count(":Q#") == 0);
    CHECK(slewing_failure(*driver).empty());
    CHECK(driver->get_slewing());
    CHECK(mount.dec_degrees() == Catch::Approx(7.0).margin(1e-6));

    mount.set_position(6.0, 6.5);  // still below the limit, and falling now
    poll_until_sent(clock, mount, ":qD#");
    CHECK(mount.count(":qD#") == 1);
    poll_ticks(clock, 4);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(mount.count(":qD#") == 1);
    CHECK(mount.dec_degrees() == Catch::Approx(6.5).margin(1e-6));
    CHECK(contains(slewing_failure(*driver), "MoveAxis stopped at the mount's altitude limit 10"));
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("iOptron MoveAxis - with no site known a jog is refused and nothing is sent",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_utc_reply("0#");  // the site's timezone fields are missing, so no site is cached or read later
    mount.set_position(2.0, 10.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);

    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->move_axis(0, driver->get_axis_rate_range(0).second); },
                                          &message) == static_cast<int>(alpacacore::AlpacaError::InvalidOperation));
    CHECK(contains(message, "the site is not known"));
    poll_ticks(clock, 2);

    CHECK(mount.count(":mw#") + mount.count(":me#") == 0);
    CHECK(mount.count(":SR") == 0);
    CHECK_FALSE(driver->get_slewing());
    CHECK(mount.ra_hours() == Catch::Approx(2.0).margin(1e-6));
    driver->set_connected(false);
}

// ── Review round 2 (#2766, #2770) ────────────────────────────────────────────────────────────────────────────────

namespace {

// Runs a synchronous slew on another thread and steps the task clock until it returns (a slew that runs waits on it).
// Returns the Alpaca code it threw, 0 when it returned.
int sync_slew_code(FakeTaskClock& clock, const std::function<void()>& slew) {
    int code = 0;
    const auto error =
        alpacacore::test::run_stepping_clock(clock, [&] { code = alpacacore::test::worker_code_of(slew); });
    if (error) std::rethrow_exception(error);
    return code;
}

}  // namespace

TEST_CASE("iOptron synchronous GOTO waits the configured settling time after landing",
          "[ioptron][telescope][unit][fake][settling]") {
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    driver->set_slew_settle_time(60);
    const auto started = clock.now();
    REQUIRE(sync_slew_code(clock, [&] { driver->slew_to_coordinates(5.5, 20.0); }) == 0);
    CHECK(clock.now() - started >= std::chrono::seconds(60));
    CHECK(mount.count(":MS1#") == 1);
    CHECK(mount.count(":Q#") == 0);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("iOptron altitude limit - SlewToAltAz is refused for a -89 degree or an unread :GAL# limit",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    // A low limit the user can change is InvalidOperation; an unread one is DriverException (decision 0010 rule 8).
    for (const auto& [reply, code] : {std::pair<std::string, int>{"-89#", alpacacore::AlpacaError::InvalidOperation},
                                      {"0#", alpacacore::AlpacaError::DriverException}}) {
        CAPTURE(reply);
        FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
        REQUIRE(mount.ok());
        mount.set_altitude_limit_reply(reply);
        mount.set_position(2.0, 10.0);
        FakeTaskClock clock;
        auto driver = hold_driver(mount, clock);
        driver->set_tracking(false);  // an Alt/Az slew needs Tracking off
        mount.set_system_status(0);   // and the mount reports it off past the 2 s read-back window

        CHECK(alpacacore::test::error_code_of([&] { driver->slew_to_alt_az_async(-60.0, 180.0); }) == code);
        CHECK(sync_slew_code(clock, [&] { driver->slew_to_alt_az(-60.0, 180.0); }) == code);
        poll_ticks(clock, 2);
        CHECK(mount.count(":MS1#") == 0);
        CHECK(mount.ra_hours() == Catch::Approx(2.0).margin(1e-6));
        CHECK(mount.dec_degrees() == Catch::Approx(10.0).margin(1e-6));

        io::set_accept_low_altitude_limit(*driver, true);  // the override lifts it, as for the other GOTOs
        CHECK(alpacacore::test::error_code_of([&] { driver->slew_to_alt_az_async(45.0, 180.0); }) == 0);
        REQUIRE(wait_for_goto_dispatch(mount));
        driver->abort_slew();
        driver->set_connected(false);
    }
}

// Issue #3774: a :GAL# the connect could not read is read again by the command that needs it, once per command, so one
// bad reply at connect does not block every GOTO and MoveAxis for the session.
namespace {

struct UnreadLimitCommand {
    std::string name;
    std::function<void(alpacacore::TelescopeDriver&)> run;
    std::string sent;           // what the mount receives when the command runs
    bool tracking_off = false;  // an Alt/Az slew needs Tracking off, an equatorial one needs it on
};

const std::vector<UnreadLimitCommand>& unread_limit_commands() {
    static const std::vector<UnreadLimitCommand> commands{
        {"MoveAxis", [](auto& d) { d.move_axis(0, d.get_axis_rate_range(0).second); }, ":mw#"},
        {"SlewToCoordinatesAsync", [](auto& d) { d.slew_to_coordinates_async(5.5, 20.0); }, ":MS1#"},
        {"SlewToCoordinates", [](auto& d) { d.slew_to_coordinates(5.5, 20.0); }, ":MS1#"},
        {"SlewToAltAzAsync", [](auto& d) { d.slew_to_alt_az_async(45.0, 180.0); }, ":MS1#", true},
        {"SlewToAltAz", [](auto& d) { d.slew_to_alt_az(45.0, 180.0); }, ":MS1#", true},
    };
    return commands;
}

// A connected driver whose connect could not read the limit.
std::unique_ptr<alpacacore::TelescopeDriver> unread_limit_driver(FakeIoptronMount& mount, FakeTaskClock& clock,
                                                                 bool tracking_off) {
    mount.set_altitude_limit_reply("0#");
    mount.set_position(2.0, 10.0);
    auto driver = hold_driver(mount, clock);
    if (tracking_off) {
        driver->set_tracking(false);
        mount.set_system_status(0);
    }
    REQUIRE(mount.count(":GAL#") == 1);
    return driver;
}

}  // namespace

TEST_CASE("iOptron altitude limit - a limit the connect could not read is read again by the command that needs it",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const auto& command = GENERATE(from_range(unread_limit_commands()));
    INFO(command.name);
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = unread_limit_driver(mount, clock, command.tracking_off);
    mount.set_altitude_limit_reply("-20#");  // the mount answers again

    CHECK(sync_slew_code(clock, [&] { command.run(*driver); }) == 0);
    CHECK(wait_until([&] { return mount.count(command.sent) == 1; }));
    CHECK(mount.count(":GAL#") == 2);
    CHECK_FALSE(contains(driver->get_description(), "warning"));

    driver->abort_slew();
    driver->move_axis(1, 0.0);  // a stop needs no limit
    CHECK(sync_slew_code(clock, [&] { driver->move_axis(1, driver->get_axis_rate_range(1).second); }) == 0);
    CHECK(mount.count(":GAL#") == 2);  // kept for the session
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("iOptron altitude limit - a limit that still cannot be read refuses each command after one read",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const auto& command = GENERATE(from_range(unread_limit_commands()));
    INFO(command.name);
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = unread_limit_driver(mount, clock, command.tracking_off);

    for (std::size_t reads = 2; reads <= 3; ++reads) {
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { command.run(*driver); }, &message) ==
              static_cast<int>(alpacacore::AlpacaError::DriverException));
        CHECK(contains(message, "check the mount's connection (Wi-Fi or cable) and try again"));
        CHECK_FALSE(contains(message, "at connect"));
        CHECK(static_cast<std::size_t>(mount.count(":GAL#")) == reads);
    }
    CHECK(mount.count(command.sent) == 0);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("iOptron altitude limit - a low limit found by a command's own read refuses the GOTO",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = unread_limit_driver(mount, clock, /*tracking_off=*/false);
    mount.set_altitude_limit_reply("-89#");

    require_alpaca_error([&] { driver->slew_to_coordinates_async(5.5, 20.0); }, AlpacaError::InvalidOperation);
    CHECK(mount.count(":GAL#") == 2);
    CHECK(mount.count(":MS1#") == 0);
    CHECK(contains(driver->get_description(), "the mount's altitude limit is -89"));

    io::set_accept_low_altitude_limit(*driver, true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    CHECK(mount.count(":GAL#") == 2);
    driver->abort_slew();
    driver->set_connected(false);
}

// #3806, decision 0007 rule 9: a client can send the command whose own read finds the low limit, so that line is INFO;
// the connect's is ERROR.
TEST_CASE("iOptron altitude limit - a low limit is logged at ERROR at connect and at INFO for a GOTO's own read",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    using alpacacore::logging::LogLevel;
    const bool at_connect = GENERATE(true, false);
    CAPTURE(at_connect);
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    const alpacacore::test::CaseLog log("iOptron");
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    if (at_connect) {
        mount.set_altitude_limit_reply("-89#");
        driver = hold_driver(mount, clock);
    } else {
        driver = unread_limit_driver(mount, clock, /*tracking_off=*/false);
        mount.set_altitude_limit_reply("-89#");
        require_alpaca_error([&] { driver->slew_to_coordinates_async(5.5, 20.0); }, AlpacaError::InvalidOperation);
    }
    constexpr const char* kLimitLine = "; GOTOs are refused";
    CHECK(log.count(kLimitLine, LogLevel::Error) == (at_connect ? 1 : 0));
    CHECK(log.count(kLimitLine, LogLevel::Info) == (at_connect ? 0 : 1));
    CHECK(log.count(kLimitLine) == 1);
    driver->set_connected(false);
}

// #3806: the same split for the :GSR# read of the GOTO deadline.
TEST_CASE("iOptron GOTO deadline - an unusable :GSR# is logged at WARN at connect and at INFO before a GOTO",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    using alpacacore::logging::LogLevel;
    const std::string reply = GENERATE(std::string("5#"), std::string());  // not understood; unanswered
    CAPTURE(reply);
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_position(2.0, 10.0);
    FakeTaskClock clock;
    const alpacacore::test::CaseLog log("iOptron");
    constexpr const char* kSpeedLine = "Maximum slewing speed (:GSR#)";
    SECTION("at connect") {
        mount.set_max_slew_speed_reply(reply);
        auto driver = hold_driver(mount, clock);
        CHECK(log.count(kSpeedLine, LogLevel::Warn) == 1);
        CHECK(log.count(kSpeedLine) == 1);
        driver->set_connected(false);
    }
    SECTION("before a GOTO") {
        auto driver = hold_driver(mount, clock);
        mount.set_max_slew_speed_reply(reply);
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
        // An unanswered :GSR# waits out its reply timeout before the :MS1#.
        REQUIRE(wait_until([&] { return mount.count(":MS1#") == 1; }, std::chrono::seconds(20)));
        CHECK(log.count(kSpeedLine, LogLevel::Info) == 1);
        CHECK(log.count(kSpeedLine) == 1);
        driver->abort_slew();
        driver->set_connected(false);
    }
}

TEST_CASE("iOptron Link - a hangup on a command's altitude limit read loses the link",
          "[ioptron][telescope][unit][fake][link-lost][goto-safety]") {
    const bool move_axis = GENERATE(true, false);
    INFO((move_axis ? "MoveAxis" : "SlewToCoordinatesAsync"));
    FakeTaskClock clock;
    PtyIoptronMount mount;
    mount.model().set_altitude_limit_reply("0#");  // the connect read fails
    auto driver = link_driver(serial_endpoint(mount.slave_path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    mount.unplug_on(on_command(":GAL#"));
    require_alpaca_error(
        [&] {
            if (move_axis) {
                driver->move_axis(0, driver->get_axis_rate_range(0).second);
            } else {
                driver->slew_to_coordinates_async(5.5, 20.0);
            }
        },
        AlpacaError::NotConnected);
    REQUIRE(mount.unplugged());
    CHECK(mount.model().count(":MS1#") == 0);
    CHECK(mount.model().count(":mw#") == 0);
}

TEST_CASE("iOptron altitude limit - a -30 degree :GAL# limit refuses a GOTO and -29 lets it run",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    for (const auto& [reply, refused] : {std::pair<std::string, bool>{"-30#", true}, {"-29#", false}}) {
        CAPTURE(reply);
        FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
        REQUIRE(mount.ok());
        mount.set_altitude_limit_reply(reply);
        FakeTaskClock clock;
        auto driver = hold_driver(mount, clock);
        const int code = alpacacore::test::error_code_of([&] { driver->slew_to_coordinates_async(5.5, 20.0); });
        if (refused) {
            CHECK(code == static_cast<int>(alpacacore::AlpacaError::InvalidOperation));
            poll_ticks(clock, 2);
            CHECK(mount.count(":MS1#") == 0);
            CHECK(contains(driver->get_description(), "the mount's altitude limit is -30"));
        } else {
            CHECK(code == 0);
            REQUIRE(wait_for_goto_dispatch(mount));
            CHECK_FALSE(contains(driver->get_description(), "warning"));
            driver->abort_slew();
        }
        driver->set_connected(false);
    }
}

// A frame the poll has not replaced is not a new reading: while the poll is held, the sky turning under a tracking
// mount must not read as the rising jog falling. At latitude 0 the target sits 85 degrees west of the meridian at
// altitude 5, so the sidereal time alone lowers its altitude by about 15 arcsec a second.
TEST_CASE("iOptron MoveAxis - a jog floor check counts each polled frame once",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("+10#");
    mount.set_gps(0, 0.0, 0.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    const double hour_angle = 85.0 / 15.0;
    mount.set_position(std::fmod(driver->get_sidereal_time() - hour_angle + 24.0, 24.0), 0.0);
    poll_ticks(clock, 2);

    double ra = mount.ra_hours();
    // RA rises: the hour angle falls, the altitude rises.
    jog(*driver, clock, cap, 0, driver->get_axis_rate_range(0).second);
    for (int i = 0; i < 3; ++i) {
        ra += 0.01;  // the jog outruns the sky (the scripted fake moves one step per arrow command)
        mount.set_position(ra, 0.0);
        poll_ticks(clock, 1);
    }
    REQUIRE(mount.count(":qR#") == 0);
    io::set_state_poll_paused_for_testing(*driver, true);  // the frame stays as it was
    poll_ticks(clock, 8);                                  // 2 s: the sky alone moves 30 arcsec
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(mount.count(":qR#") == 0);
    CHECK(slewing_failure(*driver).empty());
    io::set_state_poll_paused_for_testing(*driver, false);
    driver->move_axis(0, 0.0);
    driver->set_connected(false);
}

// A client that renews its MoveAxis faster than two poll periods supersedes the cap body each time; the floor keeps
// the jog's altitude across renewals of the same axis, so the renewals cannot hide the fall.
TEST_CASE("iOptron MoveAxis - renewing a jog every 300 ms does not hide a fall below the :GAL# limit",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("+10#");
    at_north_pole(mount, 15.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    const double rate = -driver->get_axis_rate_range(1).second;  // Dec falls: the altitude falls

    jog(*driver, clock, cap, 1, rate);
    for (int i = 0; i < 20 && mount.count(":qD#") == 0; ++i) {
        advance_polling(clock, std::chrono::milliseconds(300));
        if (i == 2) mount.set_position(6.0, 9.0);  // below the 10 degree limit
        if (mount.count(":qD#") == 0) jog(*driver, clock, cap, 1, rate);
    }
    CHECK(mount.count(":qD#") == 1);
    poll_ticks(clock, 4);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(contains(slewing_failure(*driver), "MoveAxis stopped at the mount's altitude limit 10"));
    driver->abort_slew();
    driver->set_connected(false);
}

// Decision 0006 rule 6: a cap body that a renewal superseded between its wake and its floor check writes nothing, so
// the new body still sees the fall from the jog's own baseline. The hook holds the old body after its wake while the
// client renews; the frame below the limit is already published.
TEST_CASE("iOptron MoveAxis - a cap body superseded before its floor check leaves the baseline to the renewal",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("+10#");
    at_north_pole(mount, 15.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    alpacacore::test::Latch held;
    std::atomic<bool> armed{false};
    io::seams_for_testing(*driver).jog_floor_check.set([&] {
        if (armed.exchange(false)) held.block();
    });
    const double rate = -driver->get_axis_rate_range(1).second;  // Dec falls: the altitude falls

    jog(*driver, clock, cap, 1, rate);
    poll_ticks(clock, 2);  // the baseline: 15 degrees
    REQUIRE(mount.count(":qD#") == 0);
    mount.set_position(6.0, 9.0);
    io::poll_state_now_for_testing(*driver);  // the frame below the 10 degree limit is published
    armed = true;
    clock.advance(std::chrono::milliseconds(250));  // the old body wakes and is held before its check
    REQUIRE(held.wait_entered());
    driver->move_axis(1, rate);    // the renewal supersedes the held body
    mount.set_position(6.0, 9.0);  // undo the scripted arrow step, so no later frame falls further
    held.release();
    REQUIRE(clock.wait_for_waiter_thread(cap.current(), std::chrono::seconds(5)));
    poll_until_sent(clock, mount, ":qD#");
    CHECK(mount.count(":qD#") == 1);
    poll_ticks(clock, 4);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(contains(slewing_failure(*driver), "MoveAxis stopped at the mount's altitude limit 10"));
    driver->abort_slew();
    driver->set_connected(false);
}

// SlewToAltAz after a Sync: the Alt/Az is a sky point, so the GOTO it sends must carry the Sync offset like the
// equatorial GOTOs do (RA/Dec less the offset). Two rigs at the same pinned UTC: one with no Sync gives the RA/Dec of
// the Alt/Az; the other, after a +0.3 h / +0.5 deg Sync, must send that RA/Dec less the offset.
namespace {

// The Dec, in degrees, of the last ":Sd" the mount received.
double last_sent_dec_degrees(const FakeIoptronMount& mount) {
    const auto sent = mount.commands();
    for (auto it = sent.rbegin(); it != sent.rend(); ++it) {
        if (it->rfind(":Sd", 0) == 0) return std::atoll(it->substr(3, 9).c_str()) / (3600.0 * 100.0);
    }
    return -999.0;
}

// Made-up site; the RA/Dec, in the mount's frame, of the GOTO SlewToAltAzAsync(45, 90) (or, with @p synchronous,
// SlewToAltAz) sends after a Sync that leaves the given offset (none when both are zero).
std::pair<double, double> altaz_goto_after_sync(double ra_offset_hours, double dec_offset_degrees,
                                                bool synchronous = false) {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_gps(0, -40.0, 170.0);
    mount.set_system_status(0);  // stopped, Tracking off: an Alt/Az slew needs it
    mount.set_position(6.0, -30.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    driver->set_utc_date(kPierUtc);
    if (ra_offset_hours != 0.0 || dec_offset_degrees != 0.0) {
        driver->sync_to_coordinates(6.0 + ra_offset_hours, -30.0 + dec_offset_degrees);
    }
    std::future<void> waiter;
    if (synchronous) {
        waiter = std::async(std::launch::async, [&] { driver->slew_to_alt_az(45.0, 90.0); });
    } else {
        driver->slew_to_alt_az_async(45.0, 90.0);
    }
    REQUIRE(wait_for_goto_dispatch(mount));
    const std::pair<double, double> sent{last_sent_ra_hours(mount), last_sent_dec_degrees(mount)};
    driver->abort_slew();
    if (synchronous) {
        // The wait sleeps on the fake clock on its own thread: step it until the aborted slew returns.
        const auto real_bound = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (waiter.wait_for(std::chrono::milliseconds(2)) != std::future_status::ready &&
               std::chrono::steady_clock::now() < real_bound) {
            advance_polling(clock, std::chrono::milliseconds(100));
        }
        REQUIRE(waiter.wait_for(std::chrono::seconds(0)) == std::future_status::ready);
        try {
            waiter.get();
        } catch (const std::exception&) {  // the abort may end the wait with an error; only the GOTO sent matters
        }
    }
    driver->set_connected(false);
    return sent;
}

}  // namespace

TEST_CASE("iOptron SlewToAltAzAsync - after a Sync the GOTO it sends carries the Sync offset",
          "[ioptron][telescope][unit][fake][goto-safety][altaz-sync-offset]") {
    const auto sky = altaz_goto_after_sync(0.0, 0.0);  // no offset: the RA/Dec of Alt 45 Az 90 itself
    const auto synced = altaz_goto_after_sync(0.3, 0.5);
    INFO("RA/Dec of the Alt/Az: " << sky.first << " h, " << sky.second << " deg; sent after the Sync: " << synced.first
                                  << " h, " << synced.second << " deg");
    CHECK(synced.first == Catch::Approx(alpacacore::util::wrap_hours(sky.first - 0.3)).margin(1e-3));
    CHECK(synced.second == Catch::Approx(sky.second - 0.5).margin(1e-3));
}

TEST_CASE("iOptron SlewToAltAz - after a Sync the GOTO it sends carries the Sync offset",
          "[ioptron][telescope][unit][fake][goto-safety][altaz-sync-offset]") {
    const auto sky = altaz_goto_after_sync(0.0, 0.0, /*synchronous=*/true);
    const auto synced = altaz_goto_after_sync(0.3, 0.5, /*synchronous=*/true);
    INFO("RA/Dec of the Alt/Az: " << sky.first << " h, " << sky.second << " deg; sent after the Sync: " << synced.first
                                  << " h, " << synced.second << " deg");
    CHECK(synced.first == Catch::Approx(alpacacore::util::wrap_hours(sky.first - 0.3)).margin(1e-3));
    CHECK(synced.second == Catch::Approx(sky.second - 0.5).margin(1e-3));
}

// #3700: a Park, GOTO or FindHome stops a running MoveAxis before its own command goes out, so the jog's flag and its
// 60 s cap do not outlive it.
TEST_CASE("iOptron MoveAxis - a Park, a GOTO or a FindHome ends the jog and its cap",
          "[ioptron][telescope][unit][fake][goto-safety][moveaxis]") {
    const int axis = GENERATE(0, 1);
    const std::string stop = axis == 0 ? ":qR#" : ":qD#";
    CAPTURE(axis);
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    driver->move_axis(axis, driver->get_axis_rate_range(axis).second);
    REQUIRE(driver->get_slewing());

    std::string command;
    SECTION("Park") {
        command = ":MP1#";
        mount.set_park_lands(true);
        driver->park();
    }
    SECTION("FindHome") {
        command = ":MH#";
        driver->find_home();
        mount.set_system_status(7);
    }
    SECTION("SlewToCoordinatesAsync") {
        command = ":MS1#";
        driver->slew_to_coordinates_async(13.0, 20.0);
        REQUIRE(wait_for_goto_dispatch(mount));
    }
    SECTION("SlewToAltAzAsync") {
        command = ":MS1#";
        driver->set_tracking(false);
        driver->slew_to_alt_az_async(45.0, 90.0);
        REQUIRE(wait_for_goto_dispatch(mount));
    }
    CHECK(mount.count(stop) == 1);
    const auto sent = mount.commands();
    const auto stopped = std::find(sent.begin(), sent.end(), stop);
    CHECK(stopped != sent.end());
    CHECK(std::find(stopped, sent.end(), command) != sent.end());  // the stop went out first

    advance_polling(clock, std::chrono::seconds(20));
    CHECK(slewing_failure(*driver).empty());
    CHECK_FALSE(driver->get_slewing());
    if (command == ":MP1#") {
        mount.set_system_status(1);
        driver->unpark();
        advance_polling(clock, std::chrono::seconds(5));
    }
    driver->set_tracking(true);
    mount.set_system_status(1);
    CHECK_NOTHROW(driver->pulse_guide(axis == 0 ? 2 : 0, 100));
    advance_polling(clock, std::chrono::seconds(50));  // the jog's 60 s pass
    CHECK(mount.count(stop) == 1);
    CHECK(slewing_failure(*driver).empty());
    driver->set_connected(false);
}

TEST_CASE("iOptron MoveAxis - a Park that runs past the jog's 60 s raises nothing",
          "[ioptron][telescope][unit][fake][goto-safety][moveaxis]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    driver->move_axis(0, driver->get_axis_rate_range(0).second);
    driver->park();
    mount.set_system_status(2);
    advance_polling(clock, std::chrono::seconds(70));
    CHECK(slewing_failure(*driver).empty());
    CHECK(driver->get_slewing());
    CHECK(mount.count(":qR#") == 1);
    mount.set_system_status(6);
    advance_polling(clock, std::chrono::seconds(2));
    CHECK(driver->get_at_park());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// ── #3371: windows between two steps of a driver body, held open so every run meets them ────────────────────────────

// Decision 0006 rule 6: a GOTO that starts after the stop check's last reads of a round, and before the resend they
// lead to, owns the mount, so the resend stays off the wire. The check is held at the clock read between the two.
// Falsified by: ioptron_telescope_driver.cpp run_stop_verify delete send_stop's "if (!owns_locked()) return;" (a second
// :Q# goes out and stops the new GOTO while Slewing still reads true).
TEST_CASE("iOptron AbortSlew - a GOTO that starts just before the stop check's resend is not stopped by it",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    alpacacore::test::ClockReadHold hold;
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    const alpacacore::test::ReleaseLatchOnExit release{hold.latch};
    io::set_state_poll_paused_for_testing(*driver, true);
    alpacacore::test::MotionWorker check;
    io::seams_for_testing(*driver).stop_verify_spawn.set(check.spawn());
    mount.ignore_stops(1);  // the first stop is missed, so the round ends in a resend
    driver->slew_to_coordinates_async(13.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    driver->abort_slew();
    REQUIRE(check.parked(clock));
    // The check's reads: the status, the position, then the round's verdict.
    hold.arm(clock, 3, [id = check.state->id.load()](std::thread::id thread) { return thread == id; });
    clock.advance(std::chrono::seconds(1));
    REQUIRE(hold.latch.wait_entered());
    driver->slew_to_coordinates_async(14.0, 21.0);
    REQUIRE(wait_until([&] { return mount.count(":MS1#") == 2; }));
    hold.latch.release();
    CHECK(wait_until([&] { return check.state->exited.load(); }));
    CHECK(mount.count(":Q#") == 1);
    CHECK(mount.moving());
    CHECK(driver->get_slewing());
    driver->set_connected(false);
}

// A GOTO the mount refuses while an AbortSlew already stops its dispatch is the abort's, not a failed slew: Slewing
// ends with the stop check and raises nothing. The refusal is held until the dispatch was told to stop. Falsified by:
// ioptron_telescope_driver.cpp reap_slew_dispatch delete slew_.cancel_all_and_join() (the dispatch is never told to
// stop). Dropping the stop_reason() check itself changes nothing a client sees: AbortSlew clears the stored failure
// after it joined the dispatch.
TEST_CASE("iOptron AbortSlew - a refusal that arrives while the dispatch is being stopped is no failed slew",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    io::set_state_poll_paused_for_testing(*driver, true);
    mount.set_reject_goto(true);
    alpacacore::test::Latch refused;
    const alpacacore::test::ReleaseLatchOnExit release{refused};
    mount.set_on_command([&](const std::string& cmd) {
        if (cmd == ":MS1#") refused.block();
    });
    driver->slew_to_coordinates_async(13.0, 20.0);
    REQUIRE(refused.wait_entered());
    auto abort = std::async(std::launch::async, [&] { driver->abort_slew(); });
    CHECK(wait_until([&] { return !io::slew_dispatch_live_for_testing(*driver); }, std::chrono::seconds(5)));
    refused.release();
    REQUIRE_NOTHROW(abort.get());
    CHECK(slewing_failure(*driver).empty());
    CHECK(alpacacore::test::slewing_ends_verified(*driver, clock));
    driver->set_connected(false);
}

// Decision 0016 item 4: a Disconnect that lands while the poll waits for its :GEP# reply ends the probe there. The
// :GAC# that would follow is never sent, so the Disconnect waits out one reply, not two. Falsified by:
// ioptron_telescope_driver.cpp Wire::call delete driver_.throw_if_poll_stopped() (the :GAC# goes out). Dropping
// read_altaz_optional_locked()'s own poll_stop_ check changes nothing: probe() checks the flag again right after.
TEST_CASE("iOptron Disconnect - a poll told to stop during its position read sends no Alt/Az read",
          "[ioptron][telescope][unit][fake]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    alpacacore::test::Latch position;
    const alpacacore::test::ReleaseLatchOnExit release{position};
    mount.set_on_command([&](const std::string& cmd) {
        if (cmd == ":GEP#") position.block();
    });
    const int altaz_reads = mount.count(":GAC#");
    clock.advance(std::chrono::milliseconds(250));
    REQUIRE(position.wait_entered());
    auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
    CHECK(wait_until([&] { return io::state_poll_stopping_for_testing(*driver); }, std::chrono::seconds(5)));
    position.release();
    REQUIRE_NOTHROW(disconnect.get());
    CHECK(mount.count(":GAC#") == altaz_reads);
    CHECK_FALSE(driver->get_connected());
}

// A Disconnect between a Park and the start of its bound watchdog leaves no body behind and sends nothing more.
// Falsified by: ioptron_telescope_driver.cpp run_motion_bound_watchdog drop its "!connected_ || ..." return together
// with its "!slew_bounded" return (the body then waits out a bound with no mount). The Disconnect also ends the bounded
// motion, so either one alone ends the body.
TEST_CASE("iOptron Park - a Disconnect before the park's bound watchdog starts leaves no watchdog running",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);
    io::seams_for_testing(*driver).motion_bound_watchdog_before_start.set([&] { driver->set_connected(false); });
    REQUIRE_NOTHROW(driver->park());
    REQUIRE(watchdog.current() != std::thread::id{});  // the body did start, after the Disconnect
    CHECK(wait_until([&] { return !io::motion_bound_watchdog_running_for_testing(*driver); }, std::chrono::seconds(5)));
    CHECK_FALSE(driver->get_connected());
    CHECK(mount.count(":Q#") == 0);
}

// A jog whose altitude check runs after the cable was pulled is left to the relink's stop: the floor did not stop it,
// so the next session may jog the same way. The check is held until the link is lost. Falsified by:
// ioptron_telescope_driver.cpp jog_floor_crossed drop "|| link_lost()" (the old frame marks the direction, and after
// the relink MoveAxis is refused for a floor stop that never went out).
TEST_CASE("iOptron MoveAxis - a floor check after the link was lost leaves the jog's direction open",
          "[ioptron][telescope][unit][fake][goto-safety][link-lost]") {
    alpacacore::test::Latch held;
    MovablePort port;
    PtyIoptronMount mount("0036");
    PtyIoptronMount replacement("0036");
    for (PtyIoptronMount* each : {&mount, &replacement}) {
        each->model().set_altitude_limit_reply("+10#");
        at_north_pole(each->model(), 15.0);
    }
    port.point_at(mount.slave_path());
    FakeTaskClock clock;
    auto driver = link_driver(serial_endpoint(port.path()), clock);
    const alpacacore::test::ReleaseLatchOnExit release{held};
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    std::atomic<bool> armed{false};
    io::seams_for_testing(*driver).jog_floor_check.set([&] {
        if (armed.exchange(false)) held.block();
    });
    const double rate = -driver->get_axis_rate_range(1).second;  // Dec falls: the altitude falls

    jog(*driver, clock, cap, 1, rate);
    poll_ticks(clock, 2);  // the baseline: 15 degrees
    REQUIRE(mount.model().count(":qD#") == 0);
    io::set_state_poll_paused_for_testing(*driver, true);
    mount.model().set_position(6.0, 9.0);
    io::poll_state_now_for_testing(*driver);  // the frame below the 10 degree limit is published
    armed = true;
    clock.advance(std::chrono::milliseconds(250));  // the cap body wakes and is held before its check
    REQUIRE(held.wait_entered());
    mount.unplug();
    io::poll_state_now_for_testing(*driver);  // its read meets the pull
    REQUIRE_FALSE(driver->get_connected());
    held.release();
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));

    replacement.model().set_position(6.0, 9.0);
    port.point_at(replacement.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(replacement.model().count(":Q#") == 1);  // the relink's stop
    io::poll_state_now_for_testing(*driver);
    CHECK_NOTHROW(driver->move_axis(1, rate));
    driver->abort_slew();
    driver->set_connected(false);
}

// A Disconnect that lands before the slew body sends its GOTO sends none. The body is held until it was told to stop,
// while the session still reads connected. Falsified by: ioptron_telescope_driver.cpp run_slew_body drop
// "|| ctx.stop_reason() != util::StopReason::None" (the :MS1# goes out and the mount slews with no client).
TEST_CASE("iOptron Disconnect - a GOTO whose body was told to stop before it ran is never sent",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    alpacacore::test::Latch body;
    auto driver = hold_driver(mount, clock);
    const alpacacore::test::ReleaseLatchOnExit release{body};
    io::seams_for_testing(*driver).slew_spawn.set(alpacacore::test::spawn_held_by(body));
    driver->slew_to_coordinates_async(13.0, 20.0);
    REQUIRE(body.wait_entered());
    auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
    CHECK(wait_until([&] { return !io::slew_dispatch_live_for_testing(*driver); }, std::chrono::seconds(5)));
    body.release();
    REQUIRE_NOTHROW(disconnect.get());
    CHECK(mount.count(":MS1#") == 0);
    CHECK_FALSE(mount.moving());
}

// A zero search that ended before its watchdog first ran leaves no watchdog waiting. Falsified by:
// ioptron_telescope_driver.cpp run_zero_search_watchdog drop "driver_motion_ != DriverMotion::HomeSearch" (the body
// waits out the 120 s bound of a search the client stopped).
TEST_CASE("iOptron zero search - an AbortSlew before the watchdog runs leaves no watchdog waiting",
          "[ioptron][telescope][unit][fake][zero-search]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    alpacacore::test::Latch body;
    auto driver = hold_driver(mount, clock);
    const alpacacore::test::ReleaseLatchOnExit release{body};
    age_past_connect_grace(clock);
    alpacacore::test::MotionWorker watchdog;
    io::seams_for_testing(*driver).zero_search_watchdog_spawn.set([&](std::function<void()> run) {
        return watchdog.spawn()([&body, run = std::move(run)] {
            body.block();
            run();
        });
    });
    driver->find_home();
    REQUIRE(mount.count(":MSH#") == 1);
    REQUIRE(body.wait_entered());
    driver->abort_slew();
    const int stops = mount.count(":Q#");
    body.release();
    CHECK(wait_until([&] { return watchdog.state->exited.load(); }, std::chrono::seconds(5)));
    CHECK(mount.count(":Q#") == stops);
    driver->set_connected(false);
}

// A watchdog that a newer FindHome superseded before it ran does nothing, even past the newer search's bound: that
// search is its own watchdog's. Both bodies are held, and only the older one is let go. Falsified by:
// ioptron_telescope_driver.cpp run_zero_search_watchdog drop "ctx.stop_reason() != util::StopReason::None" (the
// superseded body stops the newer search with a :Q#).
TEST_CASE("iOptron zero search - a watchdog superseded before it runs leaves the newer search alone",
          "[ioptron][telescope][unit][fake][zero-search]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    alpacacore::test::Latch older;
    alpacacore::test::Latch newer;
    auto driver = hold_driver(mount, clock);
    const alpacacore::test::ReleaseLatchOnExit release_older{older};
    const alpacacore::test::ReleaseLatchOnExit release_newer{newer};
    age_past_connect_grace(clock);
    io::set_state_poll_paused_for_testing(*driver, true);  // the poll stops an overdue search too
    alpacacore::test::MotionWorker first;
    io::seams_for_testing(*driver).zero_search_watchdog_spawn.set([&, held = false](std::function<void()> run) mutable {
        if (std::exchange(held, true)) return alpacacore::test::spawn_held_by(newer)(std::move(run));
        return first.spawn()([&older, run = std::move(run)] {
            older.block();
            run();
        });
    });
    driver->find_home();
    REQUIRE(older.wait_entered());
    driver->find_home();
    REQUIRE(newer.wait_entered());
    mount.set_system_status(2);
    const int stops = mount.count(":Q#");
    clock.advance(std::chrono::seconds(121));
    older.release();
    REQUIRE(wait_until([&] { return first.state->exited.load(); }, std::chrono::seconds(5)));
    CHECK(mount.count(":Q#") == stops);
    newer.release();
    CHECK(wait_until([&] { return mount.count(":Q#") == stops + 1; }));  // its own watchdog bounds it
    driver->set_connected(false);
}

// A synchronous slew takes the axes from an async GOTO and has its own bound. When the bound of the replaced GOTO runs
// out, its watchdog has no motion left to bound. Falsified by: ioptron_telescope_driver.cpp run_motion_bound_watchdog
// drop "&& owns_locked(*slew_bound_claim_)" (a :Q# stops the client's slew).
TEST_CASE("iOptron GOTO - the bound of a replaced GOTO does not stop the synchronous slew that replaced it",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.ignore_stops(0);  // motion is modelled: a GOTO runs until a stop
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    alpacacore::test::MotionWorker watchdog;
    io::seams_for_testing(*driver).motion_bound_watchdog_spawn.set(watchdog.spawn());
    driver->slew_to_coordinates_async(13.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    REQUIRE(watchdog.parked(clock));
    clock.advance(std::chrono::seconds(10));  // the new slew's bound ends this much later
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    auto slew = std::async(std::launch::async, [&] { driver->slew_to_coordinates(13.0, 20.0); });
    const bool sent = wait_until([&] { return mount.count(":MS1#") == 2; });
    const auto bound = clock.now() + alpacacore::util::kMaxSlewDuration;
    while (sent && !watchdog.state->exited && clock.now() < bound) {
        clock.advance(std::chrono::seconds(1));
        if (!clock.wait_for_woken_settled(std::chrono::seconds(5))) break;
    }
    const int stops = mount.count(":Q#");
    const bool bounded = watchdog.state->exited;
    const bool slewing = slew.wait_for(std::chrono::seconds(0)) != std::future_status::ready;
    driver->abort_slew();
    CHECK(wait_until([&] {
        clock.advance(std::chrono::milliseconds(250));
        return slew.wait_for(std::chrono::milliseconds(5)) == std::future_status::ready;
    }));
    CHECK_THROWS_AS(slew.get(), alpacacore::AlpacaException);
    REQUIRE(sent);
    REQUIRE(bounded);
    CHECK(slewing);
    CHECK(stops == 0);
    driver->set_connected(false);
}

// Falsified by: ioptron_telescope_driver.cpp stop_jogs_before_close_locked() without the owe() of a cap that is not
// verified: the mount ignored the cap's stops and can ignore the last one too.
TEST_CASE(
    "iOptron Disconnect - after a MoveAxis cap whose stop the mount ignored, the next Connect sends a stop (#4029)",
    "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    driver->move_axis(axis, driver->get_axis_rate_range(axis).second);
    REQUIRE(clock.wait_for_waiter_thread(cap.current(), std::chrono::seconds(5)));
    advance_polling(clock, std::chrono::seconds(59));
    mount.set_system_status(2);  // the mount keeps moving, whatever it is sent
    advance_polling(clock, std::chrono::seconds(2));
    poll_ticks(clock, 13);
    REQUIRE(contains(slewing_failure(*driver), alpacacore::util::kStopNotVerifiedText));
    REQUIRE(mount.count(":Q#") == 0);
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(mount.count(":Q#") == 1);
    driver->set_connected(false);
}

// Falsified by: ioptron_telescope_driver.cpp stop_jogs_before_close_locked() without the owe() of a stop that failed.
TEST_CASE("iOptron Disconnect - a MoveAxis stop that cannot be sent is sent by the next Connect (#3904)",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    driver->move_axis(0, driver->get_axis_rate_range(0).second);
    REQUIRE(clock.wait_for_waiter_thread(cap.current(), std::chrono::seconds(5)));
    {
        alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> fault(
            EHOSTUNREACH, [](const std::string& command) { return command == ":qR#"; });
        fault.arm();
        driver->set_connected(false);
        CHECK(fault.failed() == 1);
    }
    REQUIRE(mount.count(":qR#") == 0);
    REQUIRE(mount.count(":Q#") == 0);
    driver->set_connected(true);
    CHECK(mount.count(":Q#") == 1);
    driver->set_connected(false);
}

// Falsified by: ioptron_telescope_driver.cpp unconfirmed GOTO taking every slew for an Alt/Az one: the poll then turns
// off the Tracking that the client had on.
TEST_CASE("iOptron equatorial slew - one with no reply that is not confirmed leaves Tracking on",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_status_on_command(":ST1#", 1);
    mount.set_status_on_command(":ST0#", 0);
    mount.set_position(0.0, -80.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    driver->set_tracking(true);
    advance_polling(clock, std::chrono::seconds(3));
    const int offs = mount.count(":ST0#");
    mount.set_goto_reply("", /*moves=*/false);
    CHECK_THROWS_AS(driver->slew_to_coordinates(5.5, -70.0), alpacacore::AlpacaException);
    CHECK(mount.count(":Q#") >= 1);
    poll_ticks(clock, 20);
    CHECK(mount.count(":ST0#") == offs);
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

// #4408: the mount ignores the stop of a MoveAxis time limit and reports motion on (system status 2).
namespace {

struct IgnoredLimitRig {
    using SendFault = alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper>;

    FakeIoptronMount mount{"0012", /*landing_ra_error_arcsec=*/0.0};
    FakeTaskClock clock;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    MotionBoundThread cap;

    IgnoredLimitRig() {
        REQUIRE(mount.ok());
        mount.set_system_status(1);
        driver = hold_driver(mount, clock);
        driver->set_move_axis_time_limit(std::chrono::seconds(5));
        age_past_connect_grace(clock);
        cap.attach(*driver);
    }
    void start(int axis) { jog(*driver, clock, cap, axis, driver->get_axis_rate_range(axis).first); }
    void run_into_limit(int axis = 0) {
        start(axis);
        mount.set_system_status(2);
        require_error("the stop failed: ");
    }
    void require_error(std::string_view text) {
        for (int n = 0; n < 60 && !contains(slewing_failure(*driver), text); ++n) poll_ticks(clock, 1);
        REQUIRE(contains(slewing_failure(*driver), text));
    }
    // The stops (":Q#") that a Connect sends, once the mount obeys again.
    int stops_of_next_connect() {
        mount.set_system_status(1);
        const int stops = mount.count(":Q#");
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        return mount.count(":Q#") - stops;
    }
};

}  // namespace

TEST_CASE("iOptron MoveAxis - the next Connect sends the stop of a time limit that the mount ignored (#4408)",
          "[ioptron][telescope][unit][fake][goto-safety][motion-limits]") {
    enum class Then : std::uint8_t {
        DuringCheck,
        Nothing,
        LostRenewal,
        OtherAxisStopped,
        LostAbort,
        JogOverGoto,
        RefusedGoto,
        RefusedGotoOverDec,
        LostPark,
        LostFindHome,
        LinkLost,
        StopAgain,
        StopAgainLinkLost
    };
    const auto then =
        GENERATE(Then::DuringCheck, Then::Nothing, Then::LostRenewal, Then::OtherAxisStopped, Then::LostAbort,
                 Then::JogOverGoto, Then::RefusedGoto, Then::RefusedGotoOverDec, Then::LostPark, Then::LostFindHome,
                 Then::LinkLost, Then::StopAgain, Then::StopAgainLinkLost);
    CAPTURE(then);
    IgnoredLimitRig rig;
    auto& driver = *rig.driver;
    if (then == Then::JogOverGoto) {  // the MoveAxis has replaced the GOTO, so its limit is to stop the mount
        driver.slew_to_coordinates_async(12.0, 20.0);
        REQUIRE(wait_for_goto_dispatch(rig.mount));
    }
    if (then == Then::DuringCheck) {
        rig.start(0);
        rig.mount.set_system_status(2);
        for (int n = 0; n < 40 && rig.mount.count(":qR#") == 0; ++n) poll_ticks(rig.clock, 1);
        REQUIRE(rig.mount.count(":qR#") == 1);
    } else {
        rig.run_into_limit(then == Then::RefusedGotoOverDec ? 1 : 0);
    }
    const auto lost = [&](const std::string& sent, const std::function<void()>& call) {
        IgnoredLimitRig::SendFault fault(EHOSTUNREACH, [&](const std::string& command) { return command == sent; });
        fault.arm();
        CHECK(alpacacore::test::error_code_of(call) != 0);
        CHECK(fault.failed() == 1);
    };
    if (then == Then::LostRenewal) lost(":mw#", [&] { driver.move_axis(0, driver.get_axis_rate_range(0).second); });
    if (then == Then::OtherAxisStopped) {  // by its own time limit, and that stop is verified
        rig.start(1);
        rig.require_error("MoveAxis on axis 1 ran 5 s, the longest allowed; the driver stopped it");
    }
    if (then == Then::LostAbort) {  // polls of a mount at rest do not end what the lost stop owes
        lost(":Q#", [&] { driver.abort_slew(); });
        rig.mount.set_system_status(1);
        REQUIRE_NOTHROW(driver.move_axis(0, 0.0));
        for (int n = 0; n < 12; ++n) advance_polling(rig.clock, std::chrono::seconds(1));
    }
    // The mount can ignore the stop in front of it too, and it runs no GOTO.
    if (then == Then::RefusedGoto || then == Then::RefusedGotoOverDec) {
        rig.mount.set_reject_goto(true);
        REQUIRE_NOTHROW(driver.slew_to_coordinates_async(12.0, 20.0));
        REQUIRE(wait_until([&] { return contains(slewing_failure(driver), "mount rejected the target"); }));
    }
    if (then == Then::LostPark) lost(":MP1#", [&] { driver.park(); });
    if (then == Then::LostFindHome) lost(":MH#", [&] { driver.find_home(); });
    if (then == Then::StopAgain || then == Then::StopAgainLinkLost) REQUIRE_NOTHROW(driver.move_axis(0, 0.0));
    if (then == Then::LinkLost || then == Then::StopAgainLinkLost) {
        rig.mount.reset_link();
        for (int n = 0; n < 40 && driver.get_connected(); ++n) poll_ticks(rig.clock, 1);
        REQUIRE_FALSE(driver.get_connected());
    } else {
        driver.set_connected(false);
    }
    REQUIRE(rig.stops_of_next_connect() == 1);
    REQUIRE(alpacacore::test::slewing_ends_verified(driver, rig.clock));
    driver.set_connected(false);
    CHECK(rig.stops_of_next_connect() == 0);
    driver.set_connected(false);
}

// #4408: a stop owed to a mount at rest, or to a motion that is over, would end what another client started since.
TEST_CASE("iOptron MoveAxis - the next Connect owes no stop once a time limit's stop is done with (#4408)",
          "[ioptron][telescope][unit][fake][goto-safety][motion-limits]") {
    enum class Then : std::uint8_t {
        Verified,
        StopObeyed,
        StopParked,
        Renewed,
        Goto,
        Park,
        FindHome,
        Aborted,
        LimitUnderGoto,
        NoLimit
    };
    const auto then = GENERATE(Then::Verified, Then::StopObeyed, Then::StopParked, Then::Renewed, Then::Goto,
                               Then::Park, Then::FindHome, Then::Aborted, Then::LimitUnderGoto, Then::NoLimit);
    CAPTURE(then);
    IgnoredLimitRig rig;
    auto& driver = *rig.driver;
    if (then == Then::Verified) {
        rig.start(0);
        rig.require_error("the driver stopped it");
    } else if (then == Then::LimitUnderGoto) {  // the GOTO stopped the MoveAxis first (#3700), so no limit is left
        rig.start(0);
        driver.slew_to_coordinates_async(12.0, 20.0);
        REQUIRE(wait_for_goto_dispatch(rig.mount));
        rig.mount.set_system_status(2);
        poll_ticks(rig.clock, 24);
        REQUIRE(rig.mount.count(":qR#") == 1);
    } else if (then == Then::NoLimit) {  // MoveAxis(axis, 0) has no check: the command that went out is the stop
        rig.start(0);
        rig.mount.set_system_status(2);
        REQUIRE_NOTHROW(driver.move_axis(0, 0.0));
    } else {
        rig.run_into_limit();
        rig.mount.set_system_status(1);
    }
    if (then == Then::StopObeyed || then == Then::Aborted) {
        REQUIRE_NOTHROW(then == Then::Aborted ? driver.abort_slew() : driver.move_axis(0, 0.0));
        for (int n = 0; n < 12; ++n) advance_polling(rig.clock, std::chrono::seconds(1));  // see it at rest
    }
    if (then == Then::StopParked) {
        rig.mount.set_system_status(6);
        poll_ticks(rig.clock, 1);
        CHECK(alpacacore::test::error_code_of([&] { driver.move_axis(0, 0.0); }) == AlpacaError::InvalidWhileParked);
    }
    if (then == Then::Renewed) {
        rig.start(0);
        REQUIRE_NOTHROW(driver.move_axis(0, 0.0));
    }
    if (then == Then::Goto) {
        driver.slew_to_coordinates_async(12.0, 20.0);
        REQUIRE(wait_for_goto_dispatch(rig.mount));
    }
    if (then == Then::Park) REQUIRE_NOTHROW(driver.park());
    if (then == Then::FindHome) REQUIRE_NOTHROW(driver.find_home());
    driver.set_connected(false);
    CHECK(rig.stops_of_next_connect() == 0);
    driver.set_connected(false);
}

// #4408: the altitude floor stops a jog as the time limit does, so a floor stop that the mount ignored is owed too.
TEST_CASE("iOptron MoveAxis - the next Connect sends the stop of an altitude floor that the mount ignored (#4408)",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("+10#");
    at_north_pole(mount, 15.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    jog(*driver, clock, cap, 1, -driver->get_axis_rate_range(1).second);
    poll_ticks(clock, 2);
    mount.set_position(6.0, 9.0);
    mount.set_system_status(2);
    poll_until_sent(clock, mount, ":qD#");
    driver->set_connected(false);
    mount.set_system_status(1);
    REQUIRE(mount.count(":Q#") == 0);
    driver->set_connected(true);
    CHECK(mount.count(":Q#") == 1);
    driver->set_connected(false);
}

// #4408: the link is lost in the answer to a Park or FindHome, so nothing says that the mount took it. Its motion would
// end an older stop (#4029), but not one of a MoveAxis that ignored its time limit: that axis can still turn.
// Falsified by: ioptron_telescope_driver.cpp send_new_motion_locked() without its owe_second_limit_stop_locked().
TEST_CASE("iOptron Link - an unanswered Park or FindHome keeps the stop of an ignored time limit owed (#4408)",
          "[ioptron][telescope][unit][fake][link-lost][goto-safety]") {
    const bool park = GENERATE(true, false);
    CAPTURE(park);
    FakeTaskClock clock;
    MovablePort port;
    PtyIoptronMount mount("0012");
    port.point_at(mount.slave_path());
    auto driver = link_driver(serial_endpoint(port.path()), clock);
    driver->set_move_axis_time_limit(std::chrono::seconds(5));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    jog(*driver, clock, cap, 0, driver->get_axis_rate_range(0).first);
    mount.model().set_system_status(2);
    for (int n = 0; n < 60 && !contains(slewing_failure(*driver), "the stop failed: "); ++n) poll_ticks(clock, 1);
    REQUIRE(contains(slewing_failure(*driver), "the stop failed: "));
    mount.unplug_on(on_command(park ? ":MP1#" : ":MH#"));
    require_alpaca_error([&] { park ? driver->park() : driver->find_home(); }, AlpacaError::NotConnected);
    REQUIRE(mount.unplugged());
    REQUIRE(mount.model().count(":Q#") == 0);
    PtyIoptronMount replacement("0012");
    port.point_at(replacement.slave_path());
    driver->set_connected(true);
    CHECK(replacement.model().count(":Q#") == 1);
    driver->set_connected(false);
}
