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
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/skywatcher/skywatcher_telescope_driver.h>
#include <alpacacore/version.h>
#ifdef ALPACACORE_ENABLE_BISQUE
#include <alpacacore/vendor/bisque/bisque_telescope_driver.h>
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <mutex>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <typeinfo>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_skywatcher_mount.h"
#include "fake_task_clock.h"

using alpacacore::AlignmentMode;
using alpacacore::DeviceType;
using alpacacore::EquatorialSystem;
namespace sw = alpacacore::vendor::skywatcher;

namespace {

using alpacacore::test::FakeSkyWatcherMount;
using alpacacore::test::require_alpaca_error;

std::unique_ptr<alpacacore::TelescopeDriver> make_driver(int device_number = 0) {
    sw::ConnectionInfo conn;
    conn.type = sw::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    return sw::create_skywatcher_telescope(device_number, conn);
}

sw::ConnectionInfo endpoint(const FakeSkyWatcherMount& mount) {
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.udp_port = mount.port();
    info.response_timeout_ms = 250;
    return info;
}

}  // namespace

TEST_CASE("SkyWatcher Telescope Driver - Defaults", "[skywatcher][telescope][unit]") {
    auto driver = make_driver(0);

    REQUIRE(driver != nullptr);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_device_type() == DeviceType::Telescope);
    REQUIRE_FALSE(driver->get_connected());
    // Disconnected: no ":e" mount code has been read yet, so the name is generic.
    CHECK(driver->get_name() == "Sky-Watcher Telescope");

    REQUIRE(driver->get_can_slew());
    REQUIRE(driver->get_can_slew_async());
    REQUIRE_FALSE(driver->get_can_slew_alt_az());
    REQUIRE_FALSE(driver->get_can_slew_alt_az_async());
    REQUIRE(driver->get_can_sync());
    REQUIRE_FALSE(driver->get_can_sync_alt_az());
    REQUIRE(driver->get_can_find_home());
    REQUIRE(driver->get_can_park());
    REQUIRE(driver->get_can_unpark());
    REQUIRE(driver->get_can_set_park());
    REQUIRE(driver->get_can_pulse_guide());
    REQUIRE(driver->get_can_set_guide_rates());
    REQUIRE(driver->get_can_set_tracking());
    REQUIRE_FALSE(driver->get_can_set_pier_side());
    REQUIRE(driver->get_can_set_declination_rate());
    REQUIRE(driver->get_can_set_right_ascension_rate());
}

TEST_CASE("SkyWatcher Telescope Driver - Device metadata", "[skywatcher][telescope][unit]") {
    auto driver = make_driver(3);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "Sky-Watcher EQMOD direct mount");
    CHECK(driver->get_driver_info() == "AlpacaCore EQMOD Direct Driver v0.1");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "SkyWatcher_3");
    CHECK(driver->get_alignment_mode() == AlignmentMode::GermanPolar);
    CHECK(driver->get_equatorial_system() == EquatorialSystem::Topocentric);
}

TEST_CASE("SkyWatcher Telescope Driver - Not connected throws", "[skywatcher][telescope][unit]") {
    auto driver = make_driver(0);

    require_alpaca_error([&] { driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_declination(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_altitude(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_azimuth(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_tracking(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_tracking(true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_slewing(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->slew_to_coordinates(12.0, 45.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->slew_to_coordinates_async(12.0, 45.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->sync_to_coordinates(12.0, 45.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->move_axis(0, 1.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->pulse_guide(0, 100); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->park(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->unpark(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_utc_date(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("SkyWatcher Telescope Driver - Unsupported actions", "[skywatcher][telescope][unit]") {
    auto driver = make_driver(0);

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&] { driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { driver->command_blind("test", false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->command_bool("test", false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->command_string("test", false); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("SkyWatcher Telescope Driver - Target and site members while disconnected", "[skywatcher][telescope][unit]") {
    auto driver = make_driver(0);

    // open-astro#391: the target getters answer NotConnected before
    // InvalidOperation, like every other property. The set/independence logic is
    // covered on a connected driver in test_skywatcher_async.cpp.
    require_alpaca_error([&] { driver->get_target_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_target_declination(); }, alpacacore::AlpacaError::NotConnected);
    // The target-consuming members answer NotConnected before the unset target too (#2075).
    require_alpaca_error([&] { driver->slew_to_target(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->slew_to_target_async(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->sync_to_target(); }, alpacacore::AlpacaError::NotConnected);
    // The setters validate first, then refuse while disconnected (decision 0009 rule 3, open-astro#1786).
    require_alpaca_error([&] { driver->set_target_right_ascension(12.5); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_target_declination(-30.25); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_target_right_ascension(); }, alpacacore::AlpacaError::NotConnected);

    // The site setters work disconnected (the catalog and the web UI write them then); the getters do not (#3921).
    driver->set_site_latitude(51.5);
    CHECK(alpacacore::vendor::skywatcher::site_for_testing(*driver).latitude == 51.5);
    driver->set_site_longitude(-0.12);
    CHECK(alpacacore::vendor::skywatcher::site_for_testing(*driver).longitude == -0.12);
    driver->set_site_elevation(35.0);
    CHECK(alpacacore::vendor::skywatcher::site_for_testing(*driver).elevation == 35.0);

    // SlewSettleTime is an ASCOM member: NotConnected while disconnected (the optics too).
    require_alpaca_error([&] { (void)driver->get_slew_settle_time(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_slew_settle_time(2); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_focal_length(); }, alpacacore::AlpacaError::NotConnected);

    CHECK_FALSE(driver->get_tracking_rates().empty());
    require_alpaca_error([&] { (void)driver->get_tracking_rate(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("SkyWatcher Telescope Driver - half-set target refuses the target-based motions",
          "[skywatcher][telescope][unit]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // SlewToTarget and SyncToTarget need both halves, so a half-set pair
    // still reports InvalidOperation rather than slewing to a default Dec. A
    // target write needs the connection (decision 0009 rule 3), so this
    // runs on a connected driver.
    driver->set_target_right_ascension(7.25);
    require_alpaca_error([&] { driver->slew_to_target(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->slew_to_target_async(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->sync_to_target(); }, alpacacore::AlpacaError::InvalidOperation);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher Telescope Driver - Value range validation", "[skywatcher][telescope][unit]") {
    auto driver = make_driver(0);

    require_alpaca_error([&] { driver->set_target_right_ascension(-0.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_target_right_ascension(24.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_target_declination(-90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_target_declination(90.1); }, alpacacore::AlpacaError::InvalidValue);

    require_alpaca_error([&] { driver->set_site_latitude(-90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_site_latitude(90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_site_longitude(-180.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_site_longitude(180.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_site_elevation(-300.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_site_elevation(10000.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_slew_settle_time(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_aperture_diameter(-1.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_focal_length(-1.0); }, alpacacore::AlpacaError::InvalidValue);

    // #574: a NaN or infinity passes `x < min || x > max` (both comparisons
    // are false), so the driver's own range check must reject non-finite
    // values explicitly rather than relying on the comparison to catch them.
    const double nan_value = std::nan("");
    const double pos_inf = std::numeric_limits<double>::infinity();
    const double neg_inf = -std::numeric_limits<double>::infinity();
    require_alpaca_error([&] { driver->set_target_right_ascension(nan_value); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_target_right_ascension(pos_inf); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_target_right_ascension(neg_inf); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_target_declination(nan_value); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_target_declination(pos_inf); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_target_declination(neg_inf); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("SkyWatcher Telescope Driver - State machine", "[skywatcher][telescope][unit]") {
    auto driver = make_driver(0);

    // Disconnected state machine facts that need no hardware. AtPark and AtHome throw NotConnected like every
    // other operational property (open-astro#656); they used to return the driver-side parked_ / at_home_ flags.
    require_alpaca_error([&] { (void)driver->get_at_park(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_at_home(); }, alpacacore::AlpacaError::NotConnected);
    // The rate offsets too (open-astro#882): they report mount state, not driver configuration.
    require_alpaca_error([&] { (void)driver->get_declination_rate(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_right_ascension_rate(); }, alpacacore::AlpacaError::NotConnected);

    // Sidereal time is computed host-side from the site longitude, but NotConnected comes first (#3921), with the
    // site set or not. test_skywatcher_async.cpp checks it on a connected driver.
    require_alpaca_error([&] { (void)driver->get_sidereal_time(); }, alpacacore::AlpacaError::NotConnected);
    driver->set_site_latitude(51.477833);
    driver->set_site_longitude(-0.0015);
    require_alpaca_error([&] { (void)driver->get_sidereal_time(); }, alpacacore::AlpacaError::NotConnected);

    // The guide rate is mount configuration but still a property of a connected device (open-astro#1786). Its
    // default is checked on a connected driver in test_skywatcher_snapshot.cpp.
    require_alpaca_error([&] { (void)driver->get_guide_rate(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("SkyWatcher Telescope Driver - Axis rate ranges", "[skywatcher][telescope][unit]") {
    auto driver = make_driver(0);

    auto primary = driver->get_axis_rate_range(0);
    REQUIRE(primary.first == 0.0);
    REQUIRE(primary.second > primary.first);

    auto secondary = driver->get_axis_rate_range(1);
    REQUIRE(secondary.first == 0.0);
    REQUIRE(secondary.second > secondary.first);

    // Tertiary axis: empty range set, and the single-range getter throws
    // InvalidValue (not MethodNotImplemented) per ASCOM semantics.
    auto tertiary_ranges = driver->get_axis_rate_ranges(2);
    REQUIRE(tertiary_ranges.empty());
    require_alpaca_error([&] { driver->get_axis_rate_range(2); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->get_axis_rate_ranges(5); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("SkyWatcher Telescope Driver - Unsupported methods", "[skywatcher][telescope][unit]") {
    auto driver = make_driver(0);

    // FindHome is supported (goto to the power-on index); unconnected it
    // must raise NotConnected like every other motion method.
    require_alpaca_error([&] { driver->find_home(); }, alpacacore::AlpacaError::NotConnected);
    // Unsupported members check the connection first (#1919); their connected answer is pinned in
    // "connected unsupported members keep their NotImplemented answers".
    require_alpaca_error([&] { driver->slew_to_alt_az(45.0, 180.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->slew_to_alt_az_async(45.0, 180.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->sync_to_alt_az(45.0, 180.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_side_of_pier(0); }, alpacacore::AlpacaError::NotConnected);
    // Rate offsets are supported; like every motion method they raise
    // NotConnected when unconnected.
    require_alpaca_error([&] { driver->set_declination_rate(1.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_right_ascension_rate(1.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_tracking_rate(1); }, alpacacore::AlpacaError::NotConnected);
}

// #627: `x < min || x > max` is false for NaN, so NaN was stored by all three
// site setters. Sky-Watcher's setters validate without a connection.
TEST_CASE("SkyWatcher Telescope Driver - non-finite site input is rejected",
          "[skywatcher][telescope][unit][nonfinite]") {
    auto driver = make_driver();
    const double nan = std::numeric_limits<double>::quiet_NaN();

    SECTION("SiteElevation") {
        driver->set_site_elevation(120.0);
        require_alpaca_error([&] { driver->set_site_elevation(nan); }, alpacacore::AlpacaError::InvalidValue);
        CHECK(alpacacore::vendor::skywatcher::site_for_testing(*driver).elevation == 120.0);
    }
    SECTION("SiteLatitude") {
        driver->set_site_latitude(35.0);
        require_alpaca_error([&] { driver->set_site_latitude(nan); }, alpacacore::AlpacaError::InvalidValue);
        CHECK(alpacacore::vendor::skywatcher::site_for_testing(*driver).latitude == 35.0);
    }
    SECTION("SiteLongitude") {
        driver->set_site_longitude(-106.0);
        require_alpaca_error([&] { driver->set_site_longitude(nan); }, alpacacore::AlpacaError::InvalidValue);
        CHECK(alpacacore::vendor::skywatcher::site_for_testing(*driver).longitude == -106.0);
    }
}

// #627: the guide-rate range check is `fraction < 0 || fraction > 1`, which NaN
// passes, so a NaN rate was stored (and, for iOptron, clamped to NaN and
// written to the mount). The finite check runs before the connection check,
// like every other parameter validation, so a disconnected driver proves it.
TEST_CASE("SkyWatcher Telescope Driver - non-finite guide rate is rejected",
          "[skywatcher][telescope][unit][nonfinite]") {
    auto driver = make_driver();

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    require_alpaca_error([&]() { driver->set_guide_rate({nan, 0.004}); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_guide_rate({0.004, nan}); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_guide_rate({inf, 0.004}); }, alpacacore::AlpacaError::InvalidValue);
}

// #2287: the rate-offset setters refuse a non-finite rate before the connection
// check. The sweep probes NaN; this pins +/-Inf, which the same isfinite check refuses.
TEST_CASE("SkyWatcher Telescope Driver - infinite rate offsets are rejected before NotConnected",
          "[skywatcher][telescope][unit][nonfinite]") {
    auto driver = make_driver();

    const double inf = std::numeric_limits<double>::infinity();
    for (double bad : {inf, -inf}) {
        require_alpaca_error([&] { driver->set_right_ascension_rate(bad); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->set_declination_rate(bad); }, alpacacore::AlpacaError::InvalidValue);
    }
}

// open-astro#1786: the guide-rate range check (0 to 1x sidereal, per axis) ran
// after the connection check, so a disconnected mount answered an out-of-range
// GuideRateRightAscension or GuideRateDeclination write with NotConnected.
TEST_CASE("SkyWatcher Telescope Driver - guide-rate range errors precede NotConnected",
          "[skywatcher][telescope][unit]") {
    auto driver = make_driver();
    const double two_sidereal = 2.0 * 360.0 / 86164.0905;

    for (const double bad : {two_sidereal, -1.0, 99999.0}) {
        require_alpaca_error([&] { driver->set_guide_rate_right_ascension(bad); },
                             alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->set_guide_rate_declination(bad); }, alpacacore::AlpacaError::InvalidValue);
    }

    // An in-range value still reaches the connection check and is not stored.
    require_alpaca_error([&] { driver->set_guide_rate_right_ascension(0.002); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_guide_rate_declination(0.002); }, alpacacore::AlpacaError::NotConnected);
    // A driver that never connected has no guide rate to read, and no target to read or write.
    require_alpaca_error([&] { (void)driver->get_guide_rate(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_target_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_target_right_ascension(5.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_target_declination(10.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_target_right_ascension(25.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_target_declination(95.0); }, alpacacore::AlpacaError::InvalidValue);
}

// open-astro#1786: Sky-Watcher stores one rate per axis, so writing one axis
// keeps the other, and a refused write keeps both.
TEST_CASE("SkyWatcher Telescope Driver - individual guide-rate writes keep the other axis",
          "[skywatcher][telescope][unit]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount));
    REQUIRE_NOTHROW(driver->set_connected(true));

    driver->set_guide_rate({0.001, 0.002});
    driver->set_guide_rate_right_ascension(0.003);
    CHECK(driver->get_guide_rate().ra == 0.003);
    CHECK(driver->get_guide_rate().dec == 0.002);
    driver->set_guide_rate_declination(0.004);
    CHECK(driver->get_guide_rate().ra == 0.003);
    CHECK(driver->get_guide_rate().dec == 0.004);

    require_alpaca_error([&] { driver->set_guide_rate_right_ascension(-1.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_guide_rate_declination(99999.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_guide_rate().ra == 0.003);
    CHECK(driver->get_guide_rate().dec == 0.004);

    driver->set_connected(false);
}

// open-astro#1786 review note: the base per-axis setters read the pair and then wrote it under two lock
// acquisitions, so a concurrent single-axis write could be overwritten by the stale pair. One thread keeps
// rewriting RA while the other writes Dec once; the Dec value must survive.
TEST_CASE("SkyWatcher Telescope Driver - concurrent individual guide-rate writes both land",
          "[skywatcher][telescope][unit]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount));
    REQUIRE_NOTHROW(driver->set_connected(true));

    for (int round = 0; round < 200; ++round) {
        driver->set_guide_rate({0.001, 0.001});
        std::atomic<bool> dec_done{false};
        std::thread ra_writer([&] {
            for (int i = 0; i < 100 || !dec_done.load(); ++i) {
                driver->set_guide_rate_right_ascension(0.002);
            }
        });
        std::thread dec_writer([&] {
            driver->set_guide_rate_declination(0.003);
            dec_done = true;
        });
        dec_writer.join();
        ra_writer.join();
        REQUIRE(driver->get_guide_rate().ra == 0.002);
        REQUIRE(driver->get_guide_rate().dec == 0.003);
    }

    driver->set_connected(false);
}

// ── #1478 spec-audit items ───────────────────────────────────────────────────

TEST_CASE("SkyWatcher Telescope Driver spec audit - DestinationSideOfPier rejects out-of-range RA and Dec",
          "[skywatcher][telescope][unit][spec-audit]") {
    auto driver = make_driver(0);
    // ITelescopeV4.DestinationSideOfPier: InvalidValue for RA outside 0..24 h or Dec outside -90..90, checked
    // before the connection (ascom-contract), so a disconnected driver answers InvalidValue too.
    require_alpaca_error([&] { (void)driver->get_destination_side_of_pier(25.0, 0.0); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)driver->get_destination_side_of_pier(-1.0, 0.0); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)driver->get_destination_side_of_pier(12.0, 91.0); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)driver->get_destination_side_of_pier(12.0, -91.0); },
                         alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("SkyWatcher Telescope Driver spec audit - DoesRefraction is not implemented",
          "[skywatcher][telescope][unit][spec-audit]") {
    auto driver = make_driver(0);
    // The driver applies no refraction correction: ITelescopeV4 has it raise on read and on write. While
    // disconnected the connection check answers first (#1919); the connected answer is pinned below.
    require_alpaca_error([&] { (void)driver->get_does_refraction(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_does_refraction(true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_does_refraction(false); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Sky-Watcher Telescope Driver - connected unsupported members keep their NotImplemented answers",
          "[skywatcher][telescope][unit]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount));
    REQUIRE_NOTHROW(driver->set_connected(true));
    REQUIRE(driver->get_connected());

    // Falsified by: skywatcher_telescope_driver.cpp sync_to_alt_az() without its MethodNotImplemented throw.
    require_alpaca_error([&] { driver->set_side_of_pier(0); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)driver->get_does_refraction(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_does_refraction(true); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->slew_to_alt_az(45.0, 180.0); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { driver->slew_to_alt_az_async(45.0, 180.0); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { driver->sync_to_alt_az(45.0, 180.0); }, alpacacore::AlpacaError::MethodNotImplemented);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher Telescope Driver - CanMoveAxis connected (#1869)", "[skywatcher][telescope][unit]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount));
    REQUIRE_NOTHROW(driver->set_connected(true));

    // Falsified by: get_can_move_axis returning false for axis 0 or 1.
    CHECK(driver->get_can_move_axis(0));
    CHECK(driver->get_can_move_axis(1));
    // Falsified by: get_can_move_axis returning true for axis 2 (no tertiary axis).
    CHECK_FALSE(driver->get_can_move_axis(2));
    // Falsified by: dropping the axis range check, so -1 or 3 answers a bool.
    require_alpaca_error([&] { (void)driver->get_can_move_axis(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)driver->get_can_move_axis(3); }, alpacacore::AlpacaError::InvalidValue);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher Telescope Driver - ApertureArea connected (#1869)", "[skywatcher][telescope][unit]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount));
    REQUIRE_NOTHROW(driver->set_connected(true));

    // Falsified by: the area not being recomputed from the diameter (a constant 0.0 or a stale value).
    driver->set_aperture_diameter(0.2);
    CHECK(driver->get_aperture_area() == Catch::Approx(std::numbers::pi * 0.1 * 0.1).margin(1e-9));
    driver->set_aperture_diameter(0.4);
    CHECK(driver->get_aperture_area() == Catch::Approx(std::numbers::pi * 0.2 * 0.2).margin(1e-9));
    // Falsified by: a zero diameter leaving the previous area in place.
    driver->set_aperture_diameter(0.0);
    CHECK(driver->get_aperture_area() == 0.0);
    driver->set_connected(false);
}

// Ara trusts AtHome after FindHome only for a real sensor search: a board with the home index sensor on both axes
// (the Wave, feature bit 0x04) runs AutoHome; any other board's FindHome is the count-frame goto.
TEST_CASE("SkyWatcher Telescope Driver - findhomeissensorsearch follows the home index feature",
          "[skywatcher][telescope][unit][findhome-sensor]") {
    const bool wave = GENERATE(true, false);
    FakeSkyWatcherMount mount(wave ? alpacacore::test::FakeMountProfile::wave_100i()
                                   : alpacacore::test::FakeMountProfile::eqm35_pro());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), -33.856784, 151.215297, 42.0);
    CHECK_FALSE(driver->can_action("findhomeissensorsearch"));
    require_alpaca_error([&] { (void)driver->action("findhomeissensorsearch", ""); },
                         alpacacore::AlpacaError::NotConnected);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const auto actions = driver->get_supported_actions();
    CHECK(std::find(actions.begin(), actions.end(), "findhomeissensorsearch") != actions.end());
    CHECK(driver->can_action("findhomeissensorsearch"));
    CHECK(driver->action("findhomeissensorsearch", "") ==
          (wave ? "{\"sensor_search\":true,\"method\":\"home_index_search\",\"model\":\"\"}"
                : "{\"sensor_search\":false,\"method\":\"goto_stored_home\",\"model\":\"\"}"));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher Telescope Driver - a driver that never connected reports no firmware",
          "[skywatcher][telescope][unit]") {
    auto driver = make_driver(0);
    CHECK_FALSE(driver->get_device_firmware().has_value());
}

TEST_CASE("SkyWatcher Telescope Driver - the deferred factory refuses an empty resolver",
          "[skywatcher][telescope][unit]") {
    std::string message;
    CHECK(alpacacore::test::error_code_of(
              [] { (void)sw::create_skywatcher_telescope_deferred(0, {}, std::nullopt, std::nullopt, std::nullopt); },
              &message) == alpacacore::AlpacaError::InvalidValue);
    CHECK(message == "Sky-Watcher telescope: a connection resolver is required");
}

TEST_CASE("SkyWatcher Telescope Driver - AxisRates lists one range per mount axis and none for the third",
          "[skywatcher][telescope][unit]") {
    auto driver = make_driver(0);
    for (int axis : {0, 1}) {
        const auto ranges = driver->get_axis_rate_ranges(axis);
        REQUIRE(ranges.size() == 1);
        CHECK(ranges[0] == driver->get_axis_rate_range(axis));
        CHECK(ranges[0].first == 0.0);
        CHECK(ranges[0].second > 0.0);
    }
    CHECK(driver->get_axis_rate_ranges(2).empty());
}

TEST_CASE("SkyWatcher Telescope Driver - CommandBool reads whether the board accepted the frame",
          "[skywatcher][telescope][unit]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->command_bool(":e1", false));
    mount.answer_next('e', "!0");
    CHECK_FALSE(driver->command_bool(":e1", false));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher Telescope Driver - AbortSlew is refused while parked", "[skywatcher][telescope][unit]") {
    // The mount and the driver share a fake clock, so the park body's waits pass in virtual time (#3274).
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    auto driver =
        sw::create_skywatcher_telescope(0, endpoint(mount), std::nullopt, std::nullopt, std::nullopt, {}, {}, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->park();  // the default park is home, where the mount starts
    // One 50 ms step each time the status poll and the park body are parked on the clock.
    for (int step = 0; step < 400 && !driver->get_at_park(); ++step) {
        if (clock.wait_for_waiters(2, std::chrono::milliseconds(50))) {
            clock.advance(std::chrono::milliseconds(50));
            static_cast<void>(clock.wait_for_woken_settled(std::chrono::seconds(2)));
        }
    }
    REQUIRE(driver->get_at_park());
    const int stops = mount.stop_count(1) + mount.stop_count(2);
    require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(mount.stop_count(1) + mount.stop_count(2) == stops);
    CHECK(driver->get_at_park());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher Telescope Driver - a DeclinationRate whose Dec start the board refuses throws",
          "[skywatcher][telescope][unit]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 39.7392, -104.9903, 1609.0);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_tracking(true);
    mount.reject_start_motion(2, 10);
    CHECK(alpacacore::test::error_code_of([&] { driver->set_declination_rate(5.0); }) ==
          alpacacore::AlpacaError::DriverException);
    mount.reject_start_motion(2, 0);
    CHECK_FALSE(mount.axis_running(2));
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher Telescope Driver - a serial port that opens but is no tty is refused, not re-scanned",
          "[skywatcher][telescope][unit]") {
    int scans = 0;
    auto driver = sw::create_skywatcher_telescope_deferred(0, [&scans] {
        ++scans;
        sw::ConnectionInfo info;
        info.type = sw::ConnectionType::Serial;
        info.port_path = "/dev/null";
        return info;
    });
    for (int attempt = 0; attempt < 2; ++attempt) {
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) ==
              alpacacore::AlpacaError::DriverException);
        CHECK(message.find("Could not open /dev/null for the Sky-Watcher mount: ") == 0);
    }
    CHECK(scans == 1);  // the endpoint is there, so the second connect retries it rather than scanning again
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("SkyWatcher Telescope Driver - a board that refuses the feature inquiry connects without AutoHome",
          "[skywatcher][telescope][unit][findhome-sensor]") {
    FakeSkyWatcherMount mount;  // a Wave: the home index sensor, when ':q' answers
    REQUIRE(mount.ok());
    mount.answer_next('q', "!0");
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), -33.856784, 151.215297, 42.0);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->action("findhomeissensorsearch", "") ==
          "{\"sensor_search\":false,\"method\":\"goto_stored_home\",\"model\":\"\"}");
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher Telescope Driver - a Wi-Fi connect whose setup read is refused fails with the board's answer",
          "[skywatcher][telescope][unit]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    mount.answer_next('a', "!0");
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount));
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message == "Motor controller rejected 'a1': Unknown command");
    CHECK_FALSE(driver->get_connected());
    driver->set_connected(true);  // the next connect starts clean
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher Telescope Driver - a failed position warm-up does not fail the connect",
          "[skywatcher][telescope][unit]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    mount.answer_next('j', "!0");  // the connect reads no position before its warm-up
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount));
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(mount.frames_seen('j') >= 1);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher Telescope Driver - an axis found running at connect is described with its blocked flag",
          "[skywatcher][telescope][unit][relink]") {
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    mount.answer_next('f', "=131");  // the connect's first status read: RA in speed mode, running, blocked
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount));
    std::mutex logged_mutex;
    std::vector<std::string> messages;
    {
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                           [&](alpacacore::logging::LogLevel, std::string_view message) {
                                               std::lock_guard<std::mutex> lock(logged_mutex);
                                               messages.emplace_back(message);
                                           });
        driver->set_connected(true);
    }
    CHECK(driver->get_connected());
    std::lock_guard<std::mutex> lock(logged_mutex);
    CHECK(std::any_of(messages.begin(), messages.end(), [](const std::string& m) {
        return m.find("axis 1 (speed mode, blocked)") != std::string::npos;
    }));
    driver->set_connected(false);
}

#ifdef ALPACACORE_ENABLE_BISQUE
TEST_CASE("Sky-Watcher Telescope Driver - the test seams refuse another vendor's driver",
          "[skywatcher][telescope][unit][test-seams]") {
    auto other = alpacacore::vendor::bisque::create_bisque_telescope(0, {});
    CHECK_THROWS_AS(sw::seams_for_testing(*other), std::bad_cast);
}
#endif
