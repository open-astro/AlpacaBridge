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
#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/client_utc_warning.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/celestron/celestron_cgx_protocol_wrapper.h>
#include <alpacacore/vendor/celestron/celestron_protocol_wrapper.h>
#include <alpacacore/vendor/celestron/celestron_telescope_driver.h>
#include <alpacacore/version.h>
#ifdef ALPACACORE_ENABLE_BISQUE
#include <alpacacore/vendor/bisque/bisque_telescope_driver.h>
#endif
#include <termios.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <exception>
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
#include <tuple>
#include <typeinfo>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "driver_rig.h"
#include "fake_celestron_cgx_mount.h"
#include "fake_celestron_handset.h"
#include "fake_mount_server.h"
#include "fake_pty_write.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"
#include "gps_status_check.h"
#include "hc_motion_rig.h"
#include "late_reply_checks.h"
#include "pty_responder.h"
#include "sidereal_time_check.h"

using alpacacore::DeviceType;

namespace {

using alpacacore::test::parse_timestamp;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::returns_within;
using alpacacore::test::time_stamp_of;
using alpacacore::test::timed;

// A connected driver on a fake mount, for the members whose answer depends on being connected. The server is
// declared first, so it outlives the driver. The canned position-pair reply keeps every fixed-length connect read
// from waiting out its timeout (see test_celestron_concurrency_stress.cpp).
struct ConnectedFakeCelestron {
    alpacacore::test::FakeMountServer server{[](const std::string&) { return std::string("00000000,00000000#"); }};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    ConnectedFakeCelestron() {
        REQUIRE(server.ok());
        alpacacore::vendor::celestron::ConnectionInfo conn;
        conn.type = alpacacore::vendor::celestron::ConnectionType::Network;
        conn.host = "127.0.0.1";
        conn.tcp_port = server.port();
        conn.response_timeout_ms = 500;
        driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    }
};

}  // namespace

TEST_CASE("Celestron Telescope Driver - Defaults", "[celestron][telescope][unit]") {
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);

    REQUIRE(driver != nullptr);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_device_type() == DeviceType::Telescope);
    REQUIRE_FALSE(driver->get_connected());

    CHECK(driver->get_name() == "Celestron NexStar Telescope");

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
    REQUIRE_FALSE(driver->get_can_pulse_guide());
    REQUIRE_FALSE(driver->get_can_set_guide_rates());
    REQUIRE(driver->get_can_set_tracking());
}

TEST_CASE("Celestron Telescope Driver - Device metadata", "[celestron][telescope][unit]") {
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(3, conn);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "Celestron NexStar Mount Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore Celestron NexStar Driver v0.1");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "Celestron_3");
}

TEST_CASE("Celestron serial backends - refuse a NexStar open of a CGX AUX port",
          "[celestron][telescope][protocol][unit]") {
    alpacacore::test::FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    alpacacore::vendor::celestron::CelestronCgxProtocol direct;
    direct.connect_serial(mount.slave_path());

    alpacacore::vendor::celestron::CelestronProtocolWrapper nexstar;
    alpacacore::vendor::celestron::ConnectionInfo info;
    info.type = alpacacore::vendor::celestron::ConnectionType::Serial;
    info.port_path = mount.slave_path();
    // SerialLink (#1202, #1448) refuses the held port before opening it: the
    // connect fails, names the CGX link that holds it, and leaves it working.
    CHECK_FALSE(nexstar.connect(info));
    CHECK_FALSE(nexstar.is_connected());
    CHECK(nexstar.last_connect_error().find("Celestron CGX mount") != std::string::npos);
    CHECK(direct.is_connected());
}

TEST_CASE("Celestron serial backend - a present node that cannot be configured is not scanned again",
          "[celestron][telescope][unit]") {
    namespace cel = alpacacore::vendor::celestron;
    int scans = 0;
    auto driver = cel::create_celestron_telescope_deferred(0, [&] {
        ++scans;
        cel::ConnectionInfo endpoint;
        endpoint.type = cel::ConnectionType::Serial;
        endpoint.port_path = "/dev/null";  // present and unclaimed, but cannot accept a tty configuration
        return endpoint;
    });
    for (int attempt = 0; attempt < 2; ++attempt) {
        try {
            driver->set_connected(true);
            FAIL("Non-tty accepted a telescope connection");
        } catch (const alpacacore::AlpacaException& error) {
            CHECK(error.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(error.what()).find("/dev/null") != std::string::npos);
        }
        CHECK_FALSE(driver->get_connected());
    }
    CHECK(scans == 1);
}

TEST_CASE("Celestron Telescope Driver - Disconnected Behavior", "[celestron][telescope][unit]") {
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);

    REQUIRE_FALSE(driver->get_connected());

    // Position queries require connection
    require_alpaca_error([&] { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_declination(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_altitude(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_azimuth(); }, alpacacore::AlpacaError::NotConnected);

    // Tracking requires connection
    require_alpaca_error([&] { (void)driver->get_tracking(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_tracking(true); }, alpacacore::AlpacaError::NotConnected);

    // NotConnected precedes the unset-target error (#2075)
    require_alpaca_error([&]() { driver->slew_to_target_async(); }, alpacacore::AlpacaError::NotConnected);

    // Park requires connection
    require_alpaca_error([&] { driver->park(); }, alpacacore::AlpacaError::NotConnected);
    // Action and command methods: the "Unsupported actions" case below pins them.
}

TEST_CASE("Celestron Telescope Driver - Unsupported actions", "[celestron][telescope][unit]") {
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&] { (void)driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    // Raw commands pass through to the mount, so a disconnected driver refuses them.
    require_alpaca_error([&] { driver->command_blind("test", false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->command_bool("test", false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->command_string("test", false); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Celestron Telescope Driver - Target Range Validation", "[celestron][telescope][unit]") {
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);

    // Target not yet set
    REQUIRE_THROWS(driver->get_target_right_ascension());
    REQUIRE_THROWS(driver->get_target_declination());

    // RA range: [0, 24)
    REQUIRE_THROWS(driver->set_target_right_ascension(-0.1));
    REQUIRE_THROWS(driver->set_target_right_ascension(24.0));
    REQUIRE_NOTHROW(driver->set_target_right_ascension(0.0));
    REQUIRE_NOTHROW(driver->set_target_right_ascension(12.0));
    REQUIRE_NOTHROW(driver->set_target_right_ascension(23.999));

    // Dec range: [-90, 90]
    REQUIRE_THROWS(driver->set_target_declination(-90.1));
    REQUIRE_THROWS(driver->set_target_declination(90.1));
    REQUIRE_NOTHROW(driver->set_target_declination(-90.0));
    REQUIRE_NOTHROW(driver->set_target_declination(0.0));
    REQUIRE_NOTHROW(driver->set_target_declination(90.0));
    REQUIRE_NOTHROW(driver->set_target_declination(45.0));
}

TEST_CASE("Celestron Telescope Driver - Axis Rate Ranges", "[celestron][telescope][unit]") {
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);

    // Primary axis (RA/Azimuth)
    auto primary = driver->get_axis_rate_range(0);
    REQUIRE(primary.first == 0.0);
    REQUIRE(primary.second > primary.first);

    // Secondary axis (Dec/Altitude)
    auto secondary = driver->get_axis_rate_range(1);
    REQUIRE(secondary.first == 0.0);
    REQUIRE(secondary.second > secondary.first);

    // Tertiary axis not supported
    auto tertiary_ranges = driver->get_axis_rate_ranges(2);
    REQUIRE(tertiary_ranges.empty());

    REQUIRE_THROWS(driver->get_axis_rate_range(2));

    // Out-of-range axis raises InvalidValue from AxisRates (#516).
    require_alpaca_error([&]() { (void)driver->get_axis_rate_ranges(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { (void)driver->get_axis_rate_ranges(3); }, alpacacore::AlpacaError::InvalidValue);
}

// Reading a target back needs a connection (NotConnected precedes InvalidOperation, #2075), so the round trip runs on a
// connected driver; the disconnected answer is pinned by the contract sweep and by the independence case below.
TEST_CASE("Celestron Telescope Driver - Target Coordinate Persistence", "[celestron][telescope][unit]") {
    ConnectedFakeCelestron mount;
    auto& driver = mount.driver;

    REQUIRE_NOTHROW(driver->set_target_right_ascension(12.0));
    ALPACA_REQUIRE_APPROX(driver->get_target_right_ascension(), 12.0);

    REQUIRE_NOTHROW(driver->set_target_declination(45.0));
    ALPACA_REQUIRE_APPROX(driver->get_target_declination(), 45.0);

    REQUIRE_NOTHROW(driver->set_target_right_ascension(6.0));
    ALPACA_REQUIRE_APPROX(driver->get_target_right_ascension(), 6.0);
    ALPACA_REQUIRE_APPROX(driver->get_target_declination(), 45.0);

    REQUIRE_NOTHROW(driver->set_target_right_ascension(0.0));
    ALPACA_REQUIRE_APPROX(driver->get_target_right_ascension(), 0.0);
    REQUIRE_NOTHROW(driver->set_target_right_ascension(23.999));
    ALPACA_REQUIRE_APPROX(driver->get_target_right_ascension(), 23.999);

    REQUIRE_NOTHROW(driver->set_target_declination(-90.0));
    ALPACA_REQUIRE_APPROX(driver->get_target_declination(), -90.0);
    REQUIRE_NOTHROW(driver->set_target_declination(90.0));
    ALPACA_REQUIRE_APPROX(driver->get_target_declination(), 90.0);
}

TEST_CASE("Celestron Telescope Driver - Site Property Validation", "[celestron][telescope][unit]") {
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);

    require_alpaca_error([&]() { driver->set_site_elevation(-300.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_site_elevation(10000.1); }, alpacacore::AlpacaError::InvalidValue);
    REQUIRE_NOTHROW(driver->set_site_elevation(-300.0));
    REQUIRE_NOTHROW(driver->set_site_elevation(10000.0));
    // The setter works disconnected (the catalog uses it); the getter does not (#3921).
    require_alpaca_error([&]() { (void)driver->get_site_elevation(); }, alpacacore::AlpacaError::NotConnected);

    require_alpaca_error([&]() { driver->set_site_latitude(-90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_site_latitude(90.1); }, alpacacore::AlpacaError::InvalidValue);

    require_alpaca_error([&]() { driver->set_site_longitude(-180.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_site_longitude(180.1); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("Celestron Telescope Driver - Telescope Properties", "[celestron][telescope][unit]") {
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);

    CHECK(driver->get_interface_version() >= 3);

    // Pinned, not an OR of every value (#1858): the driver reports J2000 coordinates.
    CHECK(driver->get_equatorial_system() == alpacacore::EquatorialSystem::J2000);

    require_alpaca_error([&] { (void)driver->get_alignment_mode(); }, alpacacore::AlpacaError::NotConnected);

    auto rates = driver->get_tracking_rates();
    CHECK_FALSE(rates.empty());

    require_alpaca_error([&] { (void)driver->get_slew_settle_time(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Celestron Telescope Driver - ASCOM Error Codes", "[celestron][telescope][unit]") {
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);

    require_alpaca_error([&]() { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_declination(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_altitude(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_azimuth(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_tracking(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_tracking(true); }, alpacacore::AlpacaError::NotConnected);

    require_alpaca_error([&]() { driver->set_target_right_ascension(-0.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_right_ascension(24.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_declination(-90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_declination(90.1); }, alpacacore::AlpacaError::InvalidValue);
}

// open-astro#769: MoveAxis validates its arguments before the connection check
// (driver-lifecycle.instructions.md error precedence), so a disconnected driver answers a bad
// argument with InvalidValue rather than NotConnected.
TEST_CASE("Celestron Telescope Driver - MoveAxis argument errors precede NotConnected",
          "[celestron][telescope][unit]") {
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);

    require_alpaca_error([&]() { driver->move_axis(2, 0.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->move_axis(0, std::numeric_limits<double>::quiet_NaN()); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->move_axis(0, 1000.0); }, alpacacore::AlpacaError::InvalidValue);

    // Valid arguments still reach the connection check.
    require_alpaca_error([&]() { driver->move_axis(0, 0.0); }, alpacacore::AlpacaError::NotConnected);
}

// open-astro#346, the shape #304 fixed on the Sky-Watcher driver: ASCOM treats
// TargetRightAscension and TargetDeclination as independent properties, each
// throwing InvalidOperation until that property itself has been written. One shared
// flag let a write to either unlock both, so a client reading the target it
// did not set got a default 0 rather than an error -- which ConformU reports as
// "Read before write should generate an error and didn't".
TEST_CASE("Celestron Telescope Driver - the two target properties are independent", "[celestron][telescope][unit]") {
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);

    // Disconnected, a read answers NotConnected before it can answer InvalidOperation (#2075), so the getters'
    // independence is checked on a connected driver below.
    require_alpaca_error([&]() { (void)driver->get_target_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::NotConnected);

    driver->set_target_right_ascension(7.25);

    // Disconnected, SlewToTarget, SlewToTargetAsync and SyncToTarget answer NotConnected before the unset
    // target (#2075); the half-set refusal is pinned on a connected driver below.
    require_alpaca_error([&]() { driver->slew_to_target(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->slew_to_target_async(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->sync_to_target(); }, alpacacore::AlpacaError::NotConnected);

    ConnectedFakeCelestron mount;
    auto& connected = *mount.driver;
    // Neither written yet: both refuse.
    require_alpaca_error([&]() { (void)connected.get_target_right_ascension(); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { (void)connected.get_target_declination(); },
                         alpacacore::AlpacaError::InvalidOperation);

    // RA alone unlocks RA alone. This is the assertion that fails on one
    // shared flag: Dec used to read back 0.0 here.
    connected.set_target_right_ascension(7.25);
    CHECK(connected.get_target_right_ascension() == 7.25);
    require_alpaca_error([&]() { (void)connected.get_target_declination(); },
                         alpacacore::AlpacaError::InvalidOperation);

    // SlewToTarget, SlewToTargetAsync and SyncToTarget still need BOTH halves: a half-set pair must refuse
    // rather than slew to a default Dec.
    require_alpaca_error([&]() { connected.slew_to_target(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { connected.slew_to_target_async(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { connected.sync_to_target(); }, alpacacore::AlpacaError::InvalidOperation);
    // Once Dec is written too, both read back.
    connected.set_target_declination(-30.25);
    CHECK(connected.get_target_right_ascension() == 7.25);
    CHECK(connected.get_target_declination() == -30.25);

    // One NexStar mount per bridge (#3906): the second one connects once the first has let go.
    connected.set_connected(false);
    // The other half: Dec alone, on a mount whose RA was never written.
    // Falsified by: celestron_telescope_driver.cpp slew_to_target_async() dropping `!target_ra_set_ ||`, (the client's
    // half-set target starts a slew to RA 0).
    {
        ConnectedFakeCelestron dec_only;
        dec_only.driver->set_target_declination(-30.25);
        require_alpaca_error([&]() { dec_only.driver->slew_to_target(); }, alpacacore::AlpacaError::InvalidOperation);
        require_alpaca_error([&]() { dec_only.driver->slew_to_target_async(); },
                             alpacacore::AlpacaError::InvalidOperation);
        require_alpaca_error([&]() { dec_only.driver->sync_to_target(); }, alpacacore::AlpacaError::InvalidOperation);
    }
}

// ── The client-clock disagreement warning (#409) ─────────────────────────────

TEST_CASE("Celestron Telescope Driver - a far-off client UTCDate is logged once per connection on a disciplined host",
          "[celestron][telescope][unit]") {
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
            if (level == alpacacore::logging::LogLevel::Warn && component == "Celestron" &&
                message.find("Client UTCDate disagrees") != std::string::npos) {
                ++warns;
            }
        });

    // NexStar "H" (set time) ignores the reply; a position-pair sized reply
    // with the trailing '#' keeps every fixed-length connect read from
    // waiting out its timeout (see test_celestron_concurrency_stress.cpp).
    alpacacore::test::FakeMountServer server([](const std::string&) { return std::string("00000000,00000000#"); });
    REQUIRE(server.ok());
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    // 500 ms, not the stress files' 50 ms: the "H" reply is read one byte at
    // a time against the whole-response budget, and 50 ms is not enough for
    // the 18-byte canned reply even on loopback (timed out every run).
    conn.response_timeout_ms = 500;
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);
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

// ── PulseGuide on one axis leaves the other axis's pulse alone (#813) ────────
//
// MC_AUX_GUIDE takes at most 255 cs, so a longer pulse is continued by a
// chunk-chain thread. With one thread and one end time shared by both axes, a
// Dec pulse reaped the RA chain (the rest of a long RA pulse was never sent)
// and overwrote the RA end time (IsPulseGuiding went false while RA guided).

namespace {

// Records the MC_AUX_GUIDE duration byte (cs) of each pulse sent to one motor.
class AuxGuideLog {
public:
    void add(const std::string& command) {
        std::lock_guard<std::mutex> lock(mutex_);
        commands_.push_back(command);
    }

    std::vector<int> guide_chunks_cs(char motor) {
        const std::string needle{'P', '\x03', motor, '\x26'};
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<int> chunks;
        for (const auto& command : commands_) {
            for (auto pos = command.find(needle); pos != std::string::npos; pos = command.find(needle, pos + 1)) {
                if (pos + 5 < command.size()) {
                    chunks.push_back(static_cast<unsigned char>(command[pos + 5]));
                }
            }
        }
        return chunks;
    }

private:
    std::mutex mutex_;
    std::vector<std::string> commands_;
};

// The status poll asks the mount whether it is slewing: the goto flag (L) on a hand controller, the slew-done
// query (MC_SLEW_DONE, 0x13) on the pass-through path this canned mount takes. The canned position pair is no
// answer to either, so these two get the "not slewing" replies. It tracks (t): a pulse needs that.
std::optional<std::string> pulse_mount_idle_reply(const std::string& command) {
    if (!command.empty() && command[0] == 'L') return std::string("0#");
    if (!command.empty() && command[0] == 't') return std::string("\x02#");
    if (command.size() > 3 && command[0] == 'P' && static_cast<unsigned char>(command[3]) == 0x13) {
        return std::string("\xFF#");
    }
    return std::nullopt;
}

std::unique_ptr<alpacacore::TelescopeDriver> connect_pulse_guide_mount(
    alpacacore::test::FakeMountServer& server,
    alpacacore::util::TaskClock& clock = alpacacore::util::default_task_clock()) {
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 500;  // see the UTCDate case above
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, conn, std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    // The canned reply answers the AUX-bus probe, so an autoguider port is found.
    REQUIRE(driver->get_can_pulse_guide());
    // The connect's blind AUX commands drain a reply for 40 ms of real time (celestron_protocol_wrapper.cpp,
    // send_command_blind); a reply that comes later stays on the wire and is read as the answer to the next exchange
    // (seen: the position read got an L reply), which leaves the frame without a position. Read the position again
    // until a frame holds it.
    REQUIRE(alpacacore::test::wait_until(
        [&] {
            static_cast<void>(alpacacore::vendor::celestron::poll_status_now_for_testing(*driver));
            try {
                static_cast<void>(driver->get_right_ascension());
                return true;
            } catch (const alpacacore::AlpacaException&) {
                return false;
            }
        },
        std::chrono::seconds(5)));
    return driver;
}

// Advances `clock` by `span` in `step`s, letting each woken pulse body register its next wait first, so a chunk
// fires at its own virtual time (decision 0005 rule 2: no wall-clock waits in an adopted driver's tests, #2088).
void step_clock(alpacacore::test::FakeTaskClock& clock, std::chrono::milliseconds span,
                std::chrono::milliseconds step = std::chrono::milliseconds(50)) {
    for (auto done = std::chrono::milliseconds(0); done < span; done += step) {
        clock.advance(std::min(step, span - done));
        REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
}

}  // namespace

TEST_CASE("Celestron Telescope Driver - a Dec pulse does not cut the chunk chain of a long RA pulse",
          "[celestron][telescope][unit][pulseguide]") {
    auto log = std::make_shared<AuxGuideLog>();
    alpacacore::test::FakeMountServer server([log](const std::string& command) {
        log->add(command);
        if (const auto idle = pulse_mount_idle_reply(command)) return *idle;
        return std::string("00000000,00000000#");
    });
    REQUIRE(server.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = connect_pulse_guide_mount(server, clock);
    // The canned mount cannot answer the status poll, and three failed polls latch a fault IsPulseGuiding refuses;
    // this case is about the pulse timers, so the poll stays off.
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    // The paused poll body may still be inside its first tick and not yet parked. Count it before the pulses, or its
    // later parking is taken for a pulse body and the Dec chain starts its wait after the clock has moved on.
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
    const std::size_t idle_waiters = clock.waiter_count();
    driver->pulse_guide(2, 5000);  // East, RA: 255 cs now, 245 cs chained at 2.55 s
    REQUIRE(clock.wait_for_waiters(idle_waiters + 1, std::chrono::seconds(5)));
    step_clock(clock, std::chrono::milliseconds(300));
    driver->pulse_guide(0, 3000);  // North, Dec: 255 cs now, 45 cs chained
    REQUIRE(clock.wait_for_waiters(idle_waiters + 2, std::chrono::seconds(5)));
    step_clock(clock, std::chrono::milliseconds(4300));  // t0 + 4.6 s

    // The chain body returns once it sends a chunk, but the fake server logs that chunk later, on its own thread: wait
    // for the log (a fake-server event, not a driver timer). A cut chain never sends its second chunk and fails here.
    const auto log_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while ((log->guide_chunks_cs('\x10').size() < 2 || log->guide_chunks_cs('\x11').size() < 2) &&
           std::chrono::steady_clock::now() < log_deadline) {
        std::this_thread::yield();
    }
    CHECK(driver->get_is_pulse_guiding());
    CHECK(log->guide_chunks_cs('\x10') == std::vector<int>{255, 245});
    CHECK(log->guide_chunks_cs('\x11') == std::vector<int>{255, 45});
    // The RA pulse runs until t0 + 5.0 s, plus the 1 s completion delay: exact to the tick.
    step_clock(clock, std::chrono::milliseconds(1399));
    CHECK(driver->get_is_pulse_guiding());
    clock.advance(std::chrono::milliseconds(1));
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// #3907: a long pulse whose later chunk fails is not a completed pulse. IsPulseGuiding raises it until the next
// PulseGuide or a reconnect, and the position no longer includes the part the mount never got.
TEST_CASE("Celestron Telescope Driver - a failed pulse chunk is raised by IsPulseGuiding and leaves RA and Dec",
          "[celestron][telescope][unit][pulseguide]") {
    const int direction = GENERATE(0, 2);  // North (Dec), East (RA)
    CAPTURE(direction);
    std::atomic<int> guides{0};
    std::atomic<bool> lose_later_chunks{true};
    alpacacore::test::FakeMountServer server([&](const std::string& command) {
        if (const auto idle = pulse_mount_idle_reply(command)) return *idle;
        // The echo that proves the link in step again after the lost reply.
        if (command.size() == 2 && command[0] == 'K') return std::string{command[1], '#'};
        const bool guide = command.size() > 5 && command[0] == 'P' && command[3] == '\x26' && command[5] != 0;
        if (guide && guides.fetch_add(1) > 0 && lose_later_chunks.load()) return std::string();
        return std::string("00000000,00000000#");
    });
    REQUIRE(server.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = connect_pulse_guide_mount(server, clock);
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
    const std::size_t idle_waiters = clock.waiter_count();
    guides.store(0);

    driver->pulse_guide(direction, 5000);  // 255 cs now, 245 cs chained at 2.55 s
    CHECK(driver->get_is_pulse_guiding());
    REQUIRE(clock.wait_for_waiters(idle_waiters + 1, std::chrono::seconds(5)));
    clock.advance(std::chrono::milliseconds(2550));
    const auto raised = [&] { return alpacacore::test::error_code_of([&] { (void)driver->get_is_pulse_guiding(); }); };
    REQUIRE(alpacacore::test::wait_until([&] { return raised() != 0; }, std::chrono::seconds(10)));
    REQUIRE(guides.load() == 2);
    lose_later_chunks.store(false);
    CHECK(raised() == alpacacore::AlpacaError::DriverException);
    // The canned mount stays at RA 0 h, Dec 0 degrees.
    CHECK(driver->get_right_ascension() == 0.0);
    CHECK(driver->get_declination() == 0.0);

    SECTION("a refused PulseGuide keeps it and the next one clears it") {
        require_alpaca_error([&] { driver->pulse_guide(7, 100); }, alpacacore::AlpacaError::InvalidValue);
        CHECK(raised() == alpacacore::AlpacaError::DriverException);
        driver->pulse_guide(direction, 100);
        CHECK(driver->get_is_pulse_guiding());
    }
    SECTION("a reconnect clears it") {
        driver->set_connected(false);
        lose_later_chunks.store(false);  // the connect probes the AUX bus again
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        REQUIRE(driver->get_can_pulse_guide());
        CHECK_FALSE(driver->get_is_pulse_guiding());
    }
    driver->set_connected(false);
}

TEST_CASE("Celestron Telescope Driver - a short Dec pulse does not end IsPulseGuiding of a running RA pulse",
          "[celestron][telescope][unit][pulseguide]") {
    alpacacore::test::FakeMountServer server([](const std::string& command) {
        if (const auto idle = pulse_mount_idle_reply(command)) return *idle;
        return std::string("00000000,00000000#");
    });
    REQUIRE(server.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = connect_pulse_guide_mount(server, clock);
    // The canned mount cannot answer the status poll, and three failed polls latch a fault IsPulseGuiding refuses;
    // this case is about the pulse timers, so the poll stays off.
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    // The paused poll body may still be inside its first tick and not yet parked. Count it before the clock moves.
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));

    driver->pulse_guide(2, 2000);  // East, RA, 2.0 s (one chunk)
    step_clock(clock, std::chrono::milliseconds(100));
    driver->pulse_guide(0, 200);  // North, Dec, 0.2 s: ends (with the delay) at t0 + 1.3 s
    step_clock(clock, std::chrono::milliseconds(1700));
    CHECK(driver->get_is_pulse_guiding());  // RA guides until t0 + 2.0 s + 1 s delay

    step_clock(clock, std::chrono::milliseconds(1199));  // t0 + 2.999 s
    CHECK(driver->get_is_pulse_guiding());
    clock.advance(std::chrono::milliseconds(1));  // t0 + 3.0 s: exact to the tick
    CHECK_FALSE(driver->get_is_pulse_guiding());  // both axes ended
    driver->set_connected(false);
}

// #627: `x < min || x > max` is false for NaN, so NaN passed every range check
// and was stored (targets, elevation) or reached the mount (the site latitude
// and longitude setters check the connection only AFTER the range, so a NaN
// used to surface as NotConnected instead of InvalidValue).
TEST_CASE("Celestron Telescope Driver - non-finite input is rejected", "[celestron][telescope][unit][nonfinite]") {
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);

    const double nan = std::numeric_limits<double>::quiet_NaN();

    SECTION("TargetDeclination") {
        require_alpaca_error([&]() { driver->set_target_declination(nan); }, alpacacore::AlpacaError::InvalidValue);
        // The rejected write must leave the target unset: readable only on a connected driver (#2075).
        ConnectedFakeCelestron mount;
        require_alpaca_error([&]() { mount.driver->set_target_declination(nan); },
                             alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)mount.driver->get_target_declination(); },
                             alpacacore::AlpacaError::InvalidOperation);
    }
    SECTION("TargetRightAscension") {
        require_alpaca_error([&]() { driver->set_target_right_ascension(nan); }, alpacacore::AlpacaError::InvalidValue);
        ConnectedFakeCelestron mount;
        require_alpaca_error([&]() { mount.driver->set_target_right_ascension(nan); },
                             alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)mount.driver->get_target_right_ascension(); },
                             alpacacore::AlpacaError::InvalidOperation);
    }
    SECTION("SiteElevation") {
        require_alpaca_error([&]() { driver->set_site_elevation(nan); }, alpacacore::AlpacaError::InvalidValue);
    }
    SECTION("SiteLatitude") {
        require_alpaca_error([&]() { driver->set_site_latitude(nan); }, alpacacore::AlpacaError::InvalidValue);
    }
    SECTION("SiteLongitude") {
        require_alpaca_error([&]() { driver->set_site_longitude(nan); }, alpacacore::AlpacaError::InvalidValue);
    }
}

// #627: Celestron's guide-rate setter only exists when the AUX bus probe found
// an autoguider port, so it is reachable only on a connected driver. The
// canned reply makes every bus probe answer, which the CanSetGuideRates
// precondition below confirms. NaN used to be converted to a percentage and
// written to the mount.
TEST_CASE("Celestron Telescope Driver - non-finite guide rate is rejected", "[celestron][telescope][unit][nonfinite]") {
    alpacacore::test::FakeMountServer server([](const std::string&) { return std::string("00000000,00000000#"); });
    REQUIRE(server.ok());
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 500;
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    REQUIRE(driver->get_can_set_guide_rates());

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    require_alpaca_error([&]() { driver->set_guide_rate({nan, 0.004}); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_guide_rate({0.004, nan}); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_guide_rate({inf, 0.004}); }, alpacacore::AlpacaError::InvalidValue);
    // #2257: a negative rate is refused, not sent to the mount.
    require_alpaca_error([&]() { driver->set_guide_rate({-0.004, 0.004}); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_guide_rate_declination(-0.004); }, alpacacore::AlpacaError::InvalidValue);
    driver->set_connected(false);
}

// #2379: disconnected, a NaN or infinite rate is InvalidValue on the per-axis setters as on set_guide_rate(); they
// used to read GuideRate first and answer NotConnected. A negative rate keeps NotConnected (#2257 decision: the
// autoguider port is known only once connected). Falsified by: dropping the finite check from either per-axis
// override, or calling the base setter before it.
TEST_CASE("Celestron Telescope Driver - per-axis guide-rate setters refuse a non-finite rate before the connection",
          "[celestron][telescope][unit][nonfinite]") {
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    for (const double bad : {nan, inf, -inf}) {
        require_alpaca_error([&]() { driver->set_guide_rate({bad, 0.004}); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->set_guide_rate_right_ascension(bad); },
                             alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->set_guide_rate_declination(bad); }, alpacacore::AlpacaError::InvalidValue);
    }
    require_alpaca_error([&]() { driver->set_guide_rate_right_ascension(-1.0); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_guide_rate_declination(-1.0); }, alpacacore::AlpacaError::NotConnected);
}

// #627: `validate_ra_dec` is `ra < 0 || ra >= 24` / `dec < -90 || dec > 90`,
// both false for NaN, so a NaN coordinate went through slew and sync to the
// mount. Both check the connection before validating, so this needs a
// connected driver.
TEST_CASE("Celestron Telescope Driver - non-finite slew and sync coordinates are rejected",
          "[celestron][telescope][unit][nonfinite]") {
    alpacacore::test::FakeMountServer server([](const std::string&) { return std::string("00000000,00000000#"); });
    REQUIRE(server.ok());
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 500;
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    const double nan = std::numeric_limits<double>::quiet_NaN();

    SECTION("SlewToCoordinatesAsync RightAscension") {
        require_alpaca_error([&]() { driver->slew_to_coordinates_async(nan, 45.0); },
                             alpacacore::AlpacaError::InvalidValue);
    }
    SECTION("SlewToCoordinatesAsync Declination") {
        require_alpaca_error([&]() { driver->slew_to_coordinates_async(12.0, nan); },
                             alpacacore::AlpacaError::InvalidValue);
    }
    SECTION("SyncToCoordinates RightAscension") {
        require_alpaca_error([&]() { driver->sync_to_coordinates(nan, 45.0); }, alpacacore::AlpacaError::InvalidValue);
    }
    SECTION("SyncToCoordinates Declination") {
        require_alpaca_error([&]() { driver->sync_to_coordinates(12.0, nan); }, alpacacore::AlpacaError::InvalidValue);
    }

    driver->set_connected(false);
}

// #781: AbortSlew ran the cancel and both axis stops bare, so a throw from the
// first skipped the other two, and a stop lost on a dead link was reported as a
// clean abort. Every stop is tried, a failure throws DriverException afterwards
// and Slewing is left alone; the success path is unchanged.
TEST_CASE("Celestron Telescope Driver - AbortSlew reports a stop it could not send", "[celestron][telescope][unit]") {
    auto log = std::make_shared<std::vector<std::string>>();
    auto log_mutex = std::make_shared<std::mutex>();
    alpacacore::test::FakeMountServer server([log, log_mutex](const std::string& command) {
        std::lock_guard<std::mutex> lock(*log_mutex);
        log->push_back(command);
        if (command.empty()) return std::string("#");
        switch (command[0]) {
            case 'K':
                return command.substr(1, 1) + "#";
            case 'V':
                return std::string("\x05\x23#", 3);
            case 'm':
                return std::string("\x18#", 2);
            case 'e':
            case 'E':
            case 'z':
            case 'Z':
                return std::string("00000000,00000000#");
            case 'J':
                return std::string("\x01#", 2);
            case 'L':
                return std::string("0#");
            case 'M':
            case 'T':
                return std::string("#");
            case 'P':
                if (command.size() >= 4 && static_cast<unsigned char>(command[3]) == 0xFE) {
                    return std::string("\x01\x00#", 3);
                }
                if (command.size() >= 4 && static_cast<unsigned char>(command[3]) == 0x13) {
                    return std::string("\xFF#");  // MC_SLEW_DONE: done (AbortSlew's verified stop reads it)
                }
                return std::string("#");
            default:
                return std::string("#");
        }
    });
    REQUIRE(server.ok());
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    alpacacore::test::FakeTaskClock clock;  // the verified stop waits on the task clock (decision 0005)
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, conn, std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    driver->move_axis(0, 1.0);
    REQUIRE(driver->get_slewing());

    SECTION("success clears Slewing and sends the cancel and both axis stops") {
        {
            std::lock_guard<std::mutex> lock(*log_mutex);
            log->clear();
        }
        // #2920: the stop check's body starts on its own thread. Stepping the clock before it waits pushed its first
        // read past 500 ms, so the stillness pair could not complete inside the 1 s round and the stop went out again.
        // The status poll and the MoveAxis cap wait now; the step loop starts once a third thread (the check) waits.
        REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(5)));
        const auto waiting_before = clock.waiter_threads();
        REQUIRE_NOTHROW(driver->abort_slew());
        REQUIRE(alpacacore::test::wait_until(
            [&] {
                const auto now = clock.waiter_threads();
                return std::any_of(now.begin(), now.end(),
                                   [&](const std::thread::id& t) { return waiting_before.count(t) == 0; });
            },
            std::chrono::seconds(5)));
        // #2409: Slewing stays true until the verified stop sees the mount still (two reads 500 ms apart). Each step
        // waits for the status poll and the stop check on the clock.
        for (int i = 0; i < 100 && driver->get_slewing(); ++i) {
            if (!clock.wait_for_waiters(2, std::chrono::seconds(5))) break;
            clock.advance(std::chrono::milliseconds(100));
            clock.wait_for_woken_settled(std::chrono::seconds(2));
        }
        CHECK_FALSE(driver->get_slewing());
        std::lock_guard<std::mutex> lock(*log_mutex);
        CHECK(std::count(log->begin(), log->end(), std::string("M")) == 1);
        const auto axis_stops = std::count_if(log->begin(), log->end(), [](const std::string& c) {
            return c.size() >= 5 && c[0] == 'P' && c[1] == '\x02' && (c[3] == '\x24' || c[3] == '\x25') && c[4] == '\0';
        });
        CHECK(axis_stops == 4);  // each axis gets both stop directions
    }

    // Over TCP the dropped connection is a lost link at once (decision 0009 rule 2a, #2718): AbortSlew reports its
    // stop failure as a DriverException, and the reads that follow answer NotConnected; neither waits for the
    // staleness bound.
    SECTION("a dropped link is lost at once: AbortSlew fails and Slewing throws NotConnected") {
        REQUIRE(server.drop_connections());
        try {
            driver->abort_slew();
            FAIL("AbortSlew returned success although the stops could not be sent");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        }
        CHECK_FALSE(driver->get_connected());
        try {
            (void)driver->get_slewing();
            FAIL("Slewing returned a value over a lost link");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::NotConnected);
        }
    }

    driver->set_connected(false);
}

// Getters and DeviceState served from the polled snapshot (decision 0010, Celestron adoption; link-loss policy of
// decision 0009). The driver runs on a FakeTaskClock, so its status poll runs only when a case advances the clock,
// and the fake mount answers on the wall clock after an injected latency per transaction: a getter that asked the
// mount would pay it and show in the transaction count.
namespace {

using alpacacore::test::FakeTaskClock;
namespace cel = alpacacore::vendor::celestron;

constexpr auto kSnapshotLatency = std::chrono::milliseconds(100);
// A getter that reached the mount would pay kSnapshotLatency, so the budget only has to sit below it. Sanitized
// builds run several times slower on a loaded runner and get more room; the transaction count is the strict check.
#if defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_THREAD__)
#define ALPACACORE_CELESTRON_SANITIZED 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer) || __has_feature(thread_sanitizer) || __has_feature(undefined_behavior_sanitizer)
#define ALPACACORE_CELESTRON_SANITIZED 1
#endif
#endif
#if defined(ALPACACORE_CELESTRON_SANITIZED)
constexpr auto kSnapshotGetterBudget = std::chrono::milliseconds(60);
#else
constexpr auto kSnapshotGetterBudget = std::chrono::milliseconds(20);
#endif

struct SnapshotMount {
    std::atomic<int> transactions{0};
    std::atomic<int> latency_ms{0};
    std::atomic<bool> mute{false};
    std::atomic<bool> slewing{false};
    std::atomic<bool> tracking{true};
    std::atomic<char> pier{'W'};
    std::atomic<bool> shifted{false};
    std::atomic<bool> runaway{false};  // Dec keeps moving after an acknowledged stop
    std::atomic<int> runaway_reads{0};
    std::atomic<int> obeys_stop_at{0};  // with runaway: the goto cancel (m_count) from which Dec holds still; 0: never
    std::atomic<bool> w_fail{false};    // the location query goes unanswered
    std::atomic<int> w_delay_ms{0};     // the location query answers after this long
    std::atomic<int> w_count{0};        // location queries received
    std::atomic<bool> l_fail{false};    // the slewing query goes unanswered
    std::atomic<bool> z_fail{false};    // the alt-az query goes unanswered
    std::atomic<bool> tracking_read_fails{false};
    std::atomic<int> slow_count{0};       // pier-side and tracking-mode queries received
    std::atomic<bool> level_mute{false};  // the FindHome level-done query goes unanswered
    std::atomic<int> level_count{0};      // level-done queries received
    std::atomic<int> m_delay_ms{0};       // the goto cancel (a stop exchange) answers after this long
    std::atomic<int> m_count{0};          // goto cancels received
    std::atomic<bool> m_mute{false};      // the goto cancel goes unanswered
    std::atomic<int> t_delay_ms{0};       // the tracking-mode write answers after this long
    std::atomic<int> t_count{0};          // tracking-mode writes received
    std::atomic<bool> h_mute{false};      // the time write goes unanswered
    std::atomic<int> s_delay_ms{0};       // the sync reply arrives after this long
    std::atomic<bool> p_mute{false};      // the pier-side query goes unanswered
    std::atomic<int> p_count{0};          // pier-side queries received
    std::atomic<int> s_count{0};          // sync and time commands received
    std::atomic<bool> gps_absent{false};
    // The RA and Dec home switch devices (AUX 0x30, 0x31) are on the bus. On by default (#3274): an absent switch's
    // version probe waits out its 1 s GET_VER timeout, twice per connect, and only findhomeissensorsearch reads the
    // switches; the case about that action sets this both ways.
    std::atomic<bool> home_switches{true};
    std::atomic<int> model_id{24};        // the 'm' reply: CGX-L  //
                                          // no GPS module on the AUX bus: its version probe goes unanswered
    std::atomic<bool> gps_linked{false};  // GPS_LINKED (0x37) answer
    std::atomic<int> gps_lat_raw{0};      // GPS_GET_LAT: 24-bit signed fraction of 360 degrees
    std::atomic<int> gps_long_raw{0};     // GPS_GET_LONG: the same encoding
    std::atomic<int> order{0};            // arrival counter shared by the goto and cancel records below
    std::atomic<int> goto_last{0};        // arrival number of the last goto, GOTO or axis goto-fast (0: none)
    std::atomic<int> cancel_first{0};     // arrival number of the first goto cancel (0: none)
};

std::string snapshot_reply(SnapshotMount& st, const std::string& chunk) {
    st.transactions.fetch_add(1);
    if (chunk.empty()) return "0#";
    if (st.mute.load()) return "";
    if (st.latency_ms.load() > 0) std::this_thread::sleep_for(std::chrono::milliseconds(st.latency_ms.load()));
    switch (chunk[0]) {
        case 'K':  // echo, the check after a reply timeout (#3710)
            return chunk.substr(1, 1) + "#";
        case 'm':  // CGX-L (24) by default: German equatorial
            return std::string(1, static_cast<char>(st.model_id.load())) + "#";
        case 'V':
            return std::string("\x05\x23#", 3);
        case 'w':
            st.w_count.fetch_add(1);
            if (st.w_fail.load()) return "";
            if (st.w_delay_ms.load() > 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(st.w_delay_ms.load()));
            }
            return std::string(8, '\0') + "#";
        case 'e':
        case 'E':
            // Dec moves 0.025 degrees between two reads, whatever stops were acknowledged (until a stop is obeyed)
            if (st.runaway.load() && (st.obeys_stop_at.load() == 0 || st.m_count.load() < st.obeys_stop_at.load())) {
                char buf[32];
                std::snprintf(buf, sizeof buf, "12AB0500,%08X#",
                              0x20000500u + 298262u * static_cast<unsigned>(st.runaway_reads.fetch_add(1) + 1));
                return buf;
            }
            return st.shifted.load() ? "13AB0500,21000500#" : "12AB0500,20000500#";
        case 'z':
        case 'Z':
            if (st.z_fail.load()) return "";
            return "20AB0500,10000500#";
        case 'r':
        case 'R':
            st.goto_last.store(st.order.fetch_add(1) + 1);
            return "#";
        case 'L':
            if (st.l_fail.load()) return "";
            return st.slewing.load() ? "1#" : "0#";
        case 'J':
            return "1#";
        case 'p':
            st.slow_count.fetch_add(1);
            st.p_count.fetch_add(1);
            if (st.p_mute.load()) return "";
            return std::string(1, st.pier.load()) + "#";
        case 't':
            st.slow_count.fetch_add(1);
            if (st.tracking_read_fails) return "";
            return st.tracking.load() ? std::string("\x02#") : std::string("\x00#", 2);
        case 'T':
            st.t_count.fetch_add(1);
            if (st.t_delay_ms.load() > 0) std::this_thread::sleep_for(std::chrono::milliseconds(st.t_delay_ms.load()));
            st.tracking.store(chunk.size() > 1 && chunk[1] != 0);
            return "#";
        case 'h': {  // the mount's clock: the host's UTC with a zero zone, so UTCDate has a mount time to seed from
            const std::time_t now = std::time(nullptr);
            std::tm utc{};
            gmtime_r(&now, &utc);
            std::string reply;
            for (const int field :
                 {utc.tm_hour, utc.tm_min, utc.tm_sec, utc.tm_mon + 1, utc.tm_mday, utc.tm_year % 100, 0, 0}) {
                reply.push_back(static_cast<char>(field));
            }
            return reply + "#";
        }
        case 'H':
            if (st.h_mute.load()) return "";
            return "#";
        case 'M':
            st.m_count.fetch_add(1);
            if (st.m_mute.load()) return "";
            {
                int none = 0;
                st.cancel_first.compare_exchange_strong(none, st.order.fetch_add(1) + 1);
            }
            if (st.m_delay_ms.load() > 0) std::this_thread::sleep_for(std::chrono::milliseconds(st.m_delay_ms.load()));
            return "#";
        case 'W':
        case 's':
        case 'S':
            st.s_count.fetch_add(1);
            if (st.s_delay_ms.load() > 0) std::this_thread::sleep_for(std::chrono::milliseconds(st.s_delay_ms.load()));
            return "#";
        case 'P': {  // AUX passthrough: P len dev op ...
            const unsigned char op = chunk.size() > 3 ? static_cast<unsigned char>(chunk[3]) : 0;
            const unsigned char device = chunk.size() > 2 ? static_cast<unsigned char>(chunk[2]) : 0;
            if (device == 0xB0) {  // GPS module (AUX 0xB0)
                if (op == 0xFE) return st.gps_absent.load() ? std::string() : std::string("\x01\x00#", 3);
                if (op == 0x37) return std::string(1, st.gps_linked.load() ? '\x01' : '\x00') + "#";
                if (op == 0x01 || op == 0x02) {
                    const int raw = (op == 0x01 ? st.gps_lat_raw.load() : st.gps_long_raw.load()) & 0xFFFFFF;
                    return std::string{static_cast<char>((raw >> 16) & 0xFF), static_cast<char>((raw >> 8) & 0xFF),
                                       static_cast<char>(raw & 0xFF), '#'};
                }
            }
            if (op == 0xFE && device == 0x32) return std::string("\x01\x00#", 3);  // DEC autoguider port probe
            if (op == 0xFE && (device == 0x30 || device == 0x31)) {
                // Home switch devices (CGX, CGX-L, CGE Pro): a version when present, else a reply too short to
                // carry one, which the probe reads as no device.
                return st.home_switches.load() ? std::string("\x01\x00#", 3) : std::string("#");
            }
            if (op == 0xFE) return std::string("\x00\x00#", 3);  // absent bus devices
            if (op == 0x13) return st.slewing.load() ? std::string("\x00#", 2) : std::string("\xFF#");  // MC_SLEW_DONE
            if (op == 0x26) return "#";                                                                 // MC_AUX_GUIDE
            // Record direct motor GOTO commands independently of the handset GOTO.
            if (op == 0x02) {
                st.goto_last.store(st.order.fetch_add(1) + 1);
                return "#";
            }
            if (op == 0x12) {  // MC_LEVEL_DONE
                st.level_count.fetch_add(1);
                if (st.level_mute.load()) return "";
            }
            return std::string("\xFF#");
        }
        default:
            return "0#";
    }
}

std::unique_ptr<alpacacore::TelescopeDriver> snapshot_driver(alpacacore::test::FakeMountServer& server,
                                                             FakeTaskClock& clock) {
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = server.port();
    info.response_timeout_ms = 300;
    auto driver = cel::create_celestron_telescope_with_site(0, info, -33.856784, 151.215297, 42.0, false,
                                                            cel::CelestronAlignmentSetting::Auto, clock);
    driver->set_connected(true);
    return driver;
}

bool snapshot_has_entry(const alpacacore::TelescopeDriver& driver, const std::string& name) {
    for (const auto& entry : driver.get_device_state()) {
        if (entry.name == name) return true;
    }
    return false;
}

}  // namespace

// #1408: a second PulseGuide waits out the serial transaction the previous pulse's chunk is in (since #2263 it
// supersedes that pulse in the send gate instead of joining it). Waiting with mutex_ held stalls every getter for
// that long. The mount is the snapshot fake, which answers every poll query with a valid frame, so the link cannot
// fault and let the case pass without the wait.
TEST_CASE("Celestron Telescope Driver - PulseGuide supersedes the previous pulse without holding the driver mutex",
          "[celestron][telescope][unit][pulseguide]") {
    auto st = std::make_shared<SnapshotMount>();
    auto chunk_in_flight = std::make_shared<std::atomic<bool>>(false);
    alpacacore::test::FakeMountServer server([st, chunk_in_flight](const std::string& command) {
        // The chained 245 cs chunk of the long RA pulse: a slow serial transaction.
        if (command.size() > 5 && command[0] == 'P' && command[2] == '\x10' && command[3] == '\x26' &&
            static_cast<unsigned char>(command[5]) == 245) {
            chunk_in_flight->store(true);
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
        }
        return snapshot_reply(*st, command);
    });
    REQUIRE(server.ok());
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = server.port();
    info.response_timeout_ms = 1000;  // above the 300 ms delay
    // The chain waits for its second chunk on the task clock (#3274): the case steps it instead of waiting 2.55 s.
    FakeTaskClock clock;
    auto driver = cel::create_celestron_telescope_with_site(0, info, std::nullopt, std::nullopt, std::nullopt,
                                                            std::nullopt, cel::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    REQUIRE(driver->get_can_pulse_guide());

    driver->pulse_guide(2, 5000);  // East, RA: 255 cs now, 245 cs chained at 2.55 s of the task clock
    // The chain parks on the clock with the status poll; one 2.55 s step lets the chained chunk go out.
    REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(5)));
    clock.advance(std::chrono::milliseconds(2550));
    REQUIRE(alpacacore::test::wait_until([&] { return chunk_in_flight->load(); }, std::chrono::seconds(10)));

    std::atomic<bool> stop{false};
    std::atomic<long long> max_blocked_ms{0};
    std::thread sampler([&]() {
        while (!stop.load()) {
            const auto begin = std::chrono::steady_clock::now();
            (void)driver->get_is_pulse_guiding();
            const auto waited =
                std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - begin).count();
            long long seen = max_blocked_ms.load();
            while (waited > seen && !max_blocked_ms.compare_exchange_weak(seen, waited)) {
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    });

    // Same axis: supersedes the body while its chunk is in flight, and waits for that exchange in the send gate.
    bool second_threw = false;
    try {
        driver->pulse_guide(2, 1000);
    } catch (const std::exception&) {
        second_threw = true;
    }
    stop.store(true);
    sampler.join();

    CHECK_FALSE(second_threw);
    INFO("longest get_is_pulse_guiding wait " << max_blocked_ms.load() << " ms");
    CHECK(max_blocked_ms.load() < 100);
    driver->set_connected(false);
}

// #1408: a refused chain start leaves the first chunk running on the mount; the driver stops the axis as
// AbortSlew does and drops the pulse state before the refusal reaches the client.
TEST_CASE("Celestron Telescope Driver - a refused PulseGuide chain start stops the axis and clears the pulse",
          "[celestron][telescope][unit][pulseguide]") {
    const bool stop_unanswered = GENERATE(false, true);
    std::atomic<int> failed_stops{0};
    alpacacore::test::CaseLogSink errors(alpacacore::logging::LogLevel::Error, [&](auto, std::string_view message) {
        if (message.find("PulseGuide stop after a refused chain start failed on axis 0") != std::string_view::npos) {
            ++failed_stops;
        }
    });
    auto st = std::make_shared<SnapshotMount>();
    auto commands = std::make_shared<std::vector<std::string>>();
    auto commands_mutex = std::make_shared<std::mutex>();
    alpacacore::test::FakeMountServer server(
        [st, commands, commands_mutex, stop_unanswered](const std::string& command) {
            {
                std::lock_guard<std::mutex> lock(*commands_mutex);
                commands->push_back(command);
            }
            if (stop_unanswered && command.starts_with(std::string("P\x02\x10\x24\x00", 5))) return std::string{};
            return snapshot_reply(*st, command);
        });
    REQUIRE(server.ok());
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = server.port();
    info.response_timeout_ms = 300;  // the unanswered stop waits it out (#3274)
    auto driver = cel::create_celestron_telescope(0, info);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    cel::nexstar_seams_for_testing(*driver).pulse_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    {
        std::lock_guard<std::mutex> lock(*commands_mutex);
        commands->clear();
    }
    // 5 s needs a chained chunk; the refused thread reaches the caller as DriverException.
    require_alpaca_error([&] { driver->pulse_guide(2, 5000); }, alpacacore::AlpacaError::DriverException);

    const auto sent = [&](const std::string& prefix) {
        std::lock_guard<std::mutex> lock(*commands_mutex);
        for (const auto& c : *commands) {
            if (c.compare(0, prefix.size(), prefix) == 0) return true;
        }
        return false;
    };
    CHECK(sent(std::string("P\x03\x10\x26", 4)));  // the first guide chunk
    const bool stop = sent(std::string("P\x02\x10\x24\x00", 5));
    CHECK(stop);  // then the stop
    CHECK(failed_stops.load() == (stop_unanswered ? 1 : 0));
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

TEST_CASE("Celestron snapshot - getters and DeviceState make no mount transaction at 100 ms per transaction",
          "[celestron][telescope][snapshot]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    // The poll is parked on the clock once its first tick (the connect's reads) is over. The old driver has no
    // poll, so this wait only times out there.
    (void)clock.wait_for_waiters(1, std::chrono::milliseconds(1000));
    // Past the old 2 s position cache: a getter that still ran its own TTL would ask the mount from here on.
    clock.advance(std::chrono::seconds(3));
    (void)clock.wait_for_woken_settled(std::chrono::milliseconds(2000));

    st->latency_ms = static_cast<int>(kSnapshotLatency.count());
    const int before = st->transactions.load();

    const std::vector<std::pair<const char*, std::function<void()>>> reads = {
        {"RightAscension", [&] { (void)driver->get_right_ascension(); }},
        {"Declination", [&] { (void)driver->get_declination(); }},
        {"Azimuth", [&] { (void)driver->get_azimuth(); }},
        {"Altitude", [&] { (void)driver->get_altitude(); }},
        {"Slewing", [&] { (void)driver->get_slewing(); }},
        {"Tracking", [&] { (void)driver->get_tracking(); }},
        {"SideOfPier", [&] { (void)driver->get_side_of_pier(); }},
        {"UTCDate", [&] { (void)driver->get_utc_date(); }},
        {"SiderealTime", [&] { (void)driver->get_sidereal_time(); }},
        {"AtPark", [&] { (void)driver->get_at_park(); }},
        {"AtHome", [&] { (void)driver->get_at_home(); }},
        {"IsPulseGuiding", [&] { (void)driver->get_is_pulse_guiding(); }},
        {"DeviceState", [&] { (void)driver->get_device_state(); }},
    };
    for (const auto& [name, read] : reads) {
        CAPTURE(name);
        const int transactions = st->transactions.load();
        CHECK(returns_within(kSnapshotGetterBudget, read));
        CHECK(st->transactions.load() == transactions);
    }
    CHECK(st->transactions.load() == before);
    // DeviceState drops a getter that throws, so a read that quietly failed would still be fast: name what must be in
    // it.
    for (const char* name :
         {"RightAscension", "Declination", "Altitude", "Azimuth", "Slewing", "Tracking", "SideOfPier", "TimeStamp"}) {
        CAPTURE(name);
        CHECK(snapshot_has_entry(*driver, name));
    }
    driver->set_connected(false);
}

TEST_CASE("Celestron snapshot - a setter's value is read back at once and a stale poll does not undo it",
          "[celestron][telescope][snapshot]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE(driver->get_tracking());

    driver->set_tracking(false);
    CHECK_FALSE(driver->get_tracking());
    driver->set_tracking(true);
    CHECK(driver->get_tracking());

    // A sync reads back at once, with no poll in between. Within 5 deg of the mount's position (1.75 h, +45 deg):
    // every Sync is bounded (#2409).
    driver->sync_to_coordinates(1.85, 43.5);
    CHECK(std::abs(driver->get_right_ascension() - 1.85) < 1e-3);
    CHECK(std::abs(driver->get_declination() - 43.5) < 1e-3);

    // A poll that sampled the mount before the write must not publish over it: the write lands between that
    // poll's sample and its publish.
    cel::nexstar_seams_for_testing(*driver).status_poll_after_sample.set([&driver] { driver->set_tracking(false); });
    CHECK(cel::poll_status_now_for_testing(*driver));
    cel::nexstar_seams_for_testing(*driver).status_poll_after_sample.set(nullptr);
    CHECK_FALSE(driver->get_tracking());
    // The next poll measures the mount, which the write reached.
    CHECK(cel::poll_status_now_for_testing(*driver));
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("Celestron lifecycle - only destruction of the connected handset driver closes its transport",
          "[celestron][telescope][lifecycle]") {
    FakeTaskClock clock;
    SnapshotMount mount;
    alpacacore::test::FakeMountServer server(
        [&](const std::string& command) { return snapshot_reply(mount, command); });
    REQUIRE(server.ok());
    auto owner = snapshot_driver(server, clock);
    const auto* const link = cel::CelestronProtocolWrapper::link_holder_for_testing();
    REQUIRE(link != nullptr);
    auto idle = cel::create_celestron_telescope(1, {});
    idle.reset();
    CHECK(cel::CelestronProtocolWrapper::link_holder_for_testing() == link);
    CHECK(owner->get_connected());
    owner.reset();
    CHECK(cel::CelestronProtocolWrapper::link_holder_for_testing() == nullptr);
}

TEST_CASE("Celestron snapshot - a tick crossing a disconnect cannot publish into the next connection",
          "[celestron][telescope][snapshot][polledstate]") {
    const bool after_sample = GENERATE(false, true);
    FakeTaskClock clock;
    SnapshotMount mount;
    alpacacore::test::FakeMountServer server(
        [&](const std::string& command) { return snapshot_reply(mount, command); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    const double initial_ra = driver->get_right_ascension();
    const int initial_requests = mount.transactions.load();
    bool disconnected = false;
    const auto drop = [&] {
        driver->set_connected(false);
        disconnected = true;
    };
    if (after_sample) {
        cel::nexstar_seams_for_testing(*driver).status_poll_after_sample.set(drop);
    } else {
        cel::nexstar_seams_for_testing(*driver).status_poll_before_tick.set(drop);
    }
    (void)cel::poll_status_now_for_testing(*driver);
    cel::nexstar_seams_for_testing(*driver).status_poll_before_tick.set(nullptr);
    cel::nexstar_seams_for_testing(*driver).status_poll_after_sample.set(nullptr);
    REQUIRE(disconnected);
    CHECK((mount.transactions.load() > initial_requests) == after_sample);
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    mount.shifted = true;
    driver->set_connected(true);
    CHECK(driver->get_right_ascension() - initial_ra == Catch::Approx(24.0 / 256.0));
    driver->set_connected(false);
}

TEST_CASE("Celestron snapshot - a position the mount moved is served after the next poll, stamped when measured",
          "[celestron][telescope][snapshot]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);

    const double ra_before = driver->get_right_ascension();
    st->shifted = true;
    CHECK(std::abs(driver->get_right_ascension() - ra_before) < 1e-9);  // served from memory until the poll
    CHECK(cel::poll_status_now_for_testing(*driver));
    CHECK(std::abs(driver->get_right_ascension() - ra_before) > 1e-3);

    // The TimeStamp names when the poll measured, not when DeviceState was asked.
    clock.advance(std::chrono::seconds(2));
    const auto age = std::chrono::system_clock::now() - parse_timestamp(time_stamp_of(*driver));
    CHECK(age > std::chrono::milliseconds(1500));
    CHECK(age < std::chrono::milliseconds(4000));
    driver->set_connected(false);
}

TEST_CASE("Celestron snapshot - a site written during the poll's location read is not overwritten",
          "[celestron][telescope][snapshot]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = server.port();
    info.response_timeout_ms = 300;
    st->w_fail = true;  // the connect-time location read fails: the site is not valid yet
    auto driver = cel::create_celestron_telescope_with_site(0, info, std::nullopt, std::nullopt, std::nullopt, false,
                                                            cel::CelestronAlignmentSetting::Auto, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    require_alpaca_error([&] { (void)driver->get_site_latitude(); }, alpacacore::AlpacaError::InvalidOperation);

    st->w_fail = false;
    st->w_delay_ms = 200;
    clock.advance(std::chrono::seconds(31));  // the poll's site retry delay has passed
    const int w_before = st->w_count.load();
    std::thread poll([&] { (void)cel::poll_status_now_for_testing(*driver); });
    // The write must land while the poll's location read is in flight: wait for the mount to receive it.
    for (int i = 0; i < 500 && st->w_count.load() == w_before; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    REQUIRE(st->w_count.load() > w_before);
    driver->set_site_latitude(-33.856784);
    poll.join();
    CHECK(std::abs(driver->get_site_latitude() - (-33.856784)) < 1e-6);
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar retries the initial Slewing query before publishing Connected",
          "[celestron][telescope][snapshot][nexstar-slewing-seed]") {
    const bool moving = GENERATE(false, true);
    FakeTaskClock clock;
    SnapshotMount mount;
    mount.slewing = moving;
    std::atomic<int> checks{0};
    alpacacore::test::FakeMountServer server([&](const std::string& command) {
        if (command == "L" && checks.fetch_add(1) == 0) return std::string("#");
        return snapshot_reply(mount, command);
    });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    const int at_connect = checks.load();
    CHECK(driver->get_slewing() == moving);
    CHECK(at_connect == 2);
    CHECK(checks.load() == at_connect);
    driver->set_connected(false);
}

TEST_CASE("Celestron snapshot - Slewing is unknown, not false, until a query has answered",
          "[celestron][telescope][snapshot]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    st->l_fail = true;  // the connect-time slewing query goes unanswered
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    CHECK_NOTHROW(driver->get_right_ascension());  // the position is known
    try {
        (void)driver->get_slewing();
        FAIL("an unanswered slewing query must not be served as false");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(e.what()).find("not available yet") != std::string::npos);
    }
    st->l_fail = false;
    CHECK(cel::poll_status_now_for_testing(*driver));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("Celestron snapshot - a failed seed leaves position and tracking unknown until measured",
          "[celestron][telescope][snapshot]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    std::atomic<bool> reject_position{true};
    std::atomic<int> requests{0};
    alpacacore::test::FakeMountServer server([&](const std::string& c) {
        ++requests;
        if ((c == "e" || c == "E") && reject_position.load()) return std::string("?#");
        return snapshot_reply(*st, c);
    });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    cel::set_status_poll_paused_for_testing(*driver, true);
    const int reads = requests.load();
    CHECK_THROWS_WITH(driver->get_right_ascension(), "Celestron mount position is not available: the last read failed");
    CHECK_THROWS_WITH(driver->get_altitude(), "Celestron mount alt/az is not available: the last read failed");
    CHECK_THROWS_WITH(driver->get_tracking(), "Celestron mount tracking state is not available: the last read failed");
    CHECK(requests.load() == reads);

    // A command may ask once for an unknown tracking mode. The mount is stopped, so it refuses the slew and
    // publishes that measured mode. Neither the slew nor the next getter should issue another motion command.
    st->tracking = false;
    std::string message;
    REQUIRE(alpacacore::test::error_code_of([&] { driver->slew_to_coordinates_async(3.0, 20.0); }, &message) ==
            alpacacore::AlpacaError::InvalidOperation);
    CHECK(message.find("requires Tracking to be true") != std::string::npos);
    const int after = requests.load();
    CHECK_FALSE(driver->get_tracking());
    CHECK(requests.load() == after);
    CHECK(st->goto_last.load() == 0);
    reject_position = false;
    const int pier_reads = st->p_count.load();
    for (int tick = 0; tick < 20 && st->p_count.load() == pier_reads; ++tick) {
        REQUIRE(cel::poll_status_now_for_testing(*driver));
    }
    REQUIRE(st->p_count.load() > pier_reads);
    CHECK(std::isfinite(driver->get_right_ascension()));
    CHECK(std::isfinite(driver->get_altitude()));
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar publishes a canonical direction for the handset Alt/Az reply",
          "[celestron][telescope][snapshot][nexstar-altaz]") {
    // 0x400128 is the CGX handset reading captured after FindHome (#3228).
    const auto [reply, altitude, azimuth] =
        GENERATE(std::make_tuple("20000000,40012800#", 89.99364852905273, 225.0),
                 std::make_tuple("C0000000,BFFED800#", -89.99364852905273, 90.0),
                 std::make_tuple("20000000,E0000000#", -45.0, 45.0), std::make_tuple("20000000,40000000#", 90.0, 45.0));
    FakeTaskClock clock;
    SnapshotMount mount;
    alpacacore::test::FakeMountServer server([&](const std::string& command) {
        return command == "z" ? std::string(reply) : snapshot_reply(mount, command);
    });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);

    ALPACA_REQUIRE_APPROX(driver->get_altitude(), altitude);
    ALPACA_REQUIRE_APPROX(driver->get_azimuth(), azimuth);
    driver->set_connected(false);
}

TEST_CASE("Celestron snapshot - a failed tracking read retains the last measured mode",
          "[celestron][telescope][snapshot]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    cel::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE(driver->get_tracking());
    st->tracking = false;
    st->tracking_read_fails = true;
    REQUIRE(cel::poll_status_now_for_testing(*driver));
    CHECK(driver->get_tracking());
    st->tracking_read_fails = false;
    REQUIRE(cel::poll_status_now_for_testing(*driver));
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar - SyncToTarget writes both saved coordinates", "[celestron][telescope][snapshot]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    cel::set_status_poll_paused_for_testing(*driver, true);
    driver->set_target_right_ascension(1.85);
    driver->set_target_declination(43.5);
    const auto writes = st->s_count.load();
    driver->sync_to_target();
    CHECK(st->s_count.load() == writes + 1);
    CHECK(std::abs(driver->get_right_ascension() - 1.85) < 1e-3);
    CHECK(std::abs(driver->get_declination() - 43.5) < 1e-3);
    driver->set_connected(false);
}

TEST_CASE("Celestron snapshot - the slow fields of a tick stop at the first failure",
          "[celestron][telescope][snapshot]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    st->z_fail = true;  // alt-az times out; pier side and tracking mode would each wait out their own timeout
    st->slow_count = 0;
    (void)cel::poll_status_now_for_testing(*driver);  // tick 0 is a full tick
    CHECK(st->slow_count.load() == 0);
    st->z_fail = false;
    (void)cel::poll_status_now_for_testing(*driver);
    CHECK(st->slow_count.load() > 0);  // the same tick asks for them when alt-az answers
    driver->set_connected(false);
}

TEST_CASE("Celestron snapshot - a failed location read ends the tick", "[celestron][telescope][snapshot]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = server.port();
    info.response_timeout_ms = 200;
    st->w_fail = true;  // the location read fails at connect and again in the poll
    auto driver = cel::create_celestron_telescope_with_site(0, info, std::nullopt, std::nullopt, std::nullopt, false,
                                                            cel::CelestronAlignmentSetting::Auto, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    clock.advance(std::chrono::seconds(31));  // the poll's site retry delay has passed
    const int before = st->transactions.load();
    SECTION("the unanswered location consumes the only exchange") {
        (void)cel::poll_status_now_for_testing(*driver);
        // 2 with the echo the connect's own unanswered read asks for (#3710).
        CHECK(st->transactions.load() - before == 2);
    }
    SECTION("a disconnect after planning the location read ends the old tick") {
        bool disconnected = false;
        cel::nexstar_seams_for_testing(*driver).status_poll_after_plan.set([&] {
            driver->set_connected(false);
            disconnected = true;
        });
        (void)cel::poll_status_now_for_testing(*driver);
        cel::nexstar_seams_for_testing(*driver).status_poll_after_plan.set(nullptr);
        REQUIRE(disconnected);
        CHECK_FALSE(driver->get_connected());
        CHECK(st->transactions.load() == before);
        st->w_fail = false;
        driver->set_connected(true);
        CHECK(driver->get_link_fault().empty());
        CHECK(driver->get_connected());
    }
    driver->set_connected(false);
}

TEST_CASE("Celestron snapshot - a link whose location never reads still samples on the next full tick",
          "[celestron][telescope][snapshot]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = server.port();
    info.response_timeout_ms = 200;
    st->w_fail = true;  // the location never reads
    auto driver = cel::create_celestron_telescope_with_site(0, info, std::nullopt, std::nullopt, std::nullopt, false,
                                                            cel::CelestronAlignmentSetting::Auto, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    // In steps with a good tick between, so no frame ages past the loss bound while the site retry falls due.
    for (int step = 0; step < 3; ++step) {
        clock.advance(std::chrono::seconds(10));
        (void)cel::poll_status_now_for_testing(*driver);
    }
    clock.advance(std::chrono::seconds(1));
    (void)cel::poll_status_now_for_testing(*driver);  // the site read fails and fails this tick
    clock.advance(std::chrono::seconds(4));           // the next full tick
    const int before = st->transactions.load();
    (void)cel::poll_status_now_for_testing(*driver);
    // The site is not retried yet, so this tick samples instead of paying another location timeout.
    CHECK(st->transactions.load() - before > 1);
    driver->set_connected(false);
}

// Decision 0010 rule 7 (#2493): the position and status frame is one util::PolledState. Every case below runs on a
// PolledRig (driver_rig.h) over the snapshot fake: the rig owns the clock, the fake mount and the driver.
namespace {

struct PolledMount {
    std::shared_ptr<SnapshotMount> st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server{[state = st](const std::string& c) { return snapshot_reply(*state, c); }};
};

struct PolledMountRig : alpacacore::test::PolledRig<PolledMount, alpacacore::TelescopeDriver> {
    using Base = alpacacore::test::PolledRig<PolledMount, alpacacore::TelescopeDriver>;
    explicit PolledMountRig(bool with_site = true)
        : Base(
              {std::chrono::seconds(1), std::chrono::milliseconds(3000)},
              [with_site](PolledMount& fake, FakeTaskClock& clock) {
                  cel::ConnectionInfo info;
                  info.type = cel::ConnectionType::Network;
                  info.host = "127.0.0.1";
                  info.tcp_port = fake.server.port();
                  info.response_timeout_ms = 300;
                  if (!with_site) {
                      return cel::create_celestron_telescope_with_site(0, info, std::nullopt, std::nullopt,
                                                                       std::nullopt, false,
                                                                       cel::CelestronAlignmentSetting::Auto, clock);
                  }
                  return cel::create_celestron_telescope_with_site(0, info, -33.856784, 151.215297, 42.0, false,
                                                                   cel::CelestronAlignmentSetting::Auto, clock);
              },
              cel::set_status_poll_paused_for_testing,
              [](alpacacore::TelescopeDriver& driver) { (void)cel::poll_status_now_for_testing(driver); }) {}
};

}  // namespace

TEST_CASE("Celestron PolledState - a getter returns from the frame while the mount holds every reply for 200 ms",
          "[celestron][telescope][snapshot][polledstate]") {
    PolledMountRig rig;
    REQUIRE(rig.fake().server.ok());
    REQUIRE(rig.connect());
    auto& driver = rig.driver();
    REQUIRE(driver.get_connected());
    const int before = rig.fake().st->transactions.load();
    rig.fake().st->latency_ms = 200;
    const std::vector<std::pair<const char*, std::function<void()>>> reads = {
        {"RightAscension", [&] { (void)driver.get_right_ascension(); }},
        {"Declination", [&] { (void)driver.get_declination(); }},
        {"Azimuth", [&] { (void)driver.get_azimuth(); }},
        {"Altitude", [&] { (void)driver.get_altitude(); }},
        {"Slewing", [&] { (void)driver.get_slewing(); }},
        {"Tracking", [&] { (void)driver.get_tracking(); }},
        {"SideOfPier", [&] { (void)driver.get_side_of_pier(); }},
        {"DeviceState", [&] { (void)driver.get_device_state(); }},
    };
    for (const auto& [name, read] : reads) {
        CAPTURE(name);
        CHECK(returns_within(std::chrono::milliseconds(20), read));
    }
    CHECK(rig.fake().st->transactions.load() == before);
}

TEST_CASE("Celestron PolledState - three failed probes latch the fault and one good probe clears it",
          "[celestron][telescope][snapshot][polledstate]") {
    PolledMountRig rig;
    REQUIRE(rig.connect());
    auto& driver = rig.driver();
    rig.pause(true);
    const double ra_at_connect = driver.get_right_ascension();
    rig.fake().st->mute = true;
    for (int i = 0; i < 2; ++i) rig.poll_now();
    CHECK(driver.get_link_fault().empty());  // two failures: not yet
    CHECK(driver.get_right_ascension() == ra_at_connect);
    rig.poll_now();
    CHECK_FALSE(driver.get_link_fault().empty());
    CHECK(driver.get_connected());  // a young fault keeps Connected
    rig.expect_error(alpacacore::AlpacaError::DriverException, [&] { (void)driver.get_right_ascension(); });
    rig.fake().st->mute = false;
    rig.poll_now();
    CHECK(driver.get_link_fault().empty());
    CHECK(driver.get_right_ascension() == ra_at_connect);
}

TEST_CASE("Celestron PolledState - a pause set after the poll thread passed its pause check stops that tick",
          "[celestron][telescope][snapshot][polledstate]") {
    PolledMountRig rig;
    REQUIRE(rig.connect());
    auto& driver = rig.driver();
    // The poll thread is past the module's pause check and about to take the tick mutex when the pause lands.
    auto named = std::make_shared<std::promise<std::thread::id>>();
    auto first = std::make_shared<std::atomic<bool>>(false);
    cel::nexstar_seams_for_testing(driver).status_poll_before_tick.set([&driver, named, first] {
        if (first->exchange(true)) return;
        cel::set_status_poll_paused_for_testing(driver, true);
        named->set_value(std::this_thread::get_id());
    });
    auto ready = named->get_future();
    const int before = rig.fake().st->transactions.load();
    rig.clock().advance(std::chrono::seconds(1));
    REQUIRE(ready.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    const auto body = ready.get();
    // The body is back to waiting for its next period: its tick is over.
    REQUIRE(rig.clock().wait_for_waiter_thread(body, std::chrono::seconds(5)));
    CHECK(rig.fake().st->transactions.load() == before);
    cel::nexstar_seams_for_testing(driver).status_poll_before_tick.set(nullptr);
}

TEST_CASE("Celestron PolledState - a FindHome tick that reaches nothing keeps a latched fault",
          "[celestron][telescope][snapshot][polledstate]") {
    PolledMountRig rig;
    REQUIRE(rig.connect());
    auto& driver = rig.driver();
    rig.pause(true);
    rig.fake().st->mute = true;
    for (int i = 0; i < 3; ++i) rig.poll_now();
    REQUIRE_FALSE(driver.get_link_fault().empty());
    rig.fake().st->mute = false;
    driver.find_home();
    rig.fake().st->mute = true;
    rig.poll_now();  // the home check gets no answer: a failed probe, not a good one
    CHECK_FALSE(driver.get_link_fault().empty());
    rig.expect_error(alpacacore::AlpacaError::DriverException, [&] { (void)driver.get_right_ascension(); });
}

TEST_CASE("Celestron PolledState - a fault standing for the staleness bound drops Connected once",
          "[celestron][telescope][snapshot][polledstate]") {
    PolledMountRig rig;
    REQUIRE(rig.connect());
    auto& driver = rig.driver();
    rig.pause(true);
    rig.fake().st->mute = true;
    for (int i = 0; i < 3; ++i) rig.poll_now();
    REQUIRE_FALSE(driver.get_link_fault().empty());
    REQUIRE(driver.get_connected());
    rig.clock().advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    rig.poll_now();
    CHECK_FALSE(driver.get_connected());
    rig.expect_error(alpacacore::AlpacaError::NotConnected, [&] { (void)driver.get_right_ascension(); });
    // The loss is final until a reconnect: a later tick reaches the mount no more, and Connected stays false.
    rig.fake().st->mute = false;
    const int before = rig.fake().st->transactions.load();
    rig.poll_now();
    CHECK(rig.fake().st->transactions.load() == before);
    CHECK_FALSE(driver.get_connected());
}

// Falsified by: celestron_telescope_driver.cpp: delete the link_lost_at_.note(clock_.now()) call in release_lost_link()
// (no stamp at the loss), and the link_lost_at_.consume() call in set_connected() before connect_session() (the stamp
// outlives the relink).
TEST_CASE("Celestron NexStar - a lost link is stamped once on the task clock and the next Connect clears it",
          "[celestron][telescope][snapshot][polledstate][link-lost]") {
    PolledMountRig rig;
    REQUIRE(rig.connect());
    auto& driver = rig.driver();
    rig.pause(true);
    CHECK_FALSE(cel::consume_nexstar_link_lost_at_for_testing(driver).has_value());  // a young link has no stamp

    const auto lose = [&] {
        rig.fake().st->mute = true;
        for (int i = 0; i < 3; ++i) rig.poll_now();
        rig.clock().advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
        const auto lost_at = rig.clock().now();
        rig.poll_now();
        REQUIRE_FALSE(driver.get_connected());
        return lost_at;
    };

    // The loss is stamped; the Connect that relinks consumes it.
    lose();
    rig.clock().advance(std::chrono::seconds(5));
    rig.poll_now();
    rig.fake().st->mute = false;
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    rig.pause(true);
    CHECK_FALSE(cel::consume_nexstar_link_lost_at_for_testing(driver).has_value());

    // The first detection wins: a later poll while lost does not move the stamp.
    const auto lost_at = lose();
    rig.clock().advance(std::chrono::seconds(5));
    rig.poll_now();
    CHECK(cel::consume_nexstar_link_lost_at_for_testing(driver) == lost_at);
    CHECK_FALSE(cel::consume_nexstar_link_lost_at_for_testing(driver).has_value());
}

TEST_CASE("Celestron PolledState - a sync and a slew end read back the written state before the next poll",
          "[celestron][telescope][snapshot][polledstate]") {
    PolledMountRig rig;
    REQUIRE(rig.connect());
    auto& driver = rig.driver();
    rig.pause(true);
    // The mount reports its own position, which neither the sync nor the slew below moves: only a write through the
    // frame can make the getter answer with the written value.
    driver.sync_to_coordinates(1.85, 43.5);  // within 5 deg of the mount's position (#2409)
    CHECK(std::abs(driver.get_right_ascension() - 1.85) < 1e-3);
    CHECK(std::abs(driver.get_declination() - 43.5) < 1e-3);

    // A slew that ends: Slewing is written false with the position the mount stopped at, with no poll between. The
    // read is the control path's, not a poll's: the frame keeps the age of the last poll (the connect's).
    rig.clock().advance(std::chrono::seconds(3));
    rig.fake().st->shifted = true;
    // The hook runs on the slew body's thread, so the case can wait for that thread alone: the paused poll body is a
    // waiter on the same clock and must not stand in for it.
    auto body_thread = std::make_shared<std::promise<std::thread::id>>();
    auto body_future = body_thread->get_future();
    auto named = std::make_shared<std::atomic<bool>>(false);
    const cel::SlewBodyHook name_thread = [body_thread, named](const auto&) {
        if (!named->exchange(true)) body_thread->set_value(std::this_thread::get_id());
    };
    cel::nexstar_seams_for_testing(driver).slew_body.set([name_thread](cel::SlewBodyStep step) {
        return step == cel::SlewBodyStep::Dispatched ? name_thread : cel::SlewBodyHook{};
    });
    // The shifted position is where the GOTO comes to rest, so the landing gate (#2409) sees it arrive.
    rig.fake().st->pier = '0';  // no pier side: no forced flip, which #2767 refuses
    driver.slew_to_coordinates_async(1.8438, 46.4077);
    CHECK(driver.get_slewing());
    const auto bound = std::chrono::seconds(5);
    REQUIRE(body_future.wait_for(bound) == std::future_status::ready);
    const auto body_id = body_future.get();
    REQUIRE(rig.clock().wait_for_waiter_thread(body_id, bound));  // the body is parked
    cel::nexstar_seams_for_testing(driver).slew_body.set(nullptr);
    // The body polls every 250 ms: step it by that, once per advance(), and let every woken waiter settle before the
    // next step, so the frame ages by the slew's length only.
    for (int i = 0; i < 200 && driver.get_slewing(); ++i) {
        rig.clock().advance(std::chrono::milliseconds(250));
        REQUIRE(rig.clock().wait_for_woken_settled(bound));
    }
    REQUIRE_FALSE(driver.get_slewing());
    CHECK(std::abs(driver.get_right_ascension() - 1.85) > 1e-3);  // the frame the slew end measured, not the sync's
    CHECK(std::abs(driver.get_declination() - 43.5) > 1e-3);
    const auto age = std::chrono::system_clock::now() - parse_timestamp(time_stamp_of(driver));
    CHECK(age > std::chrono::milliseconds(2500));
}

TEST_CASE("Celestron PolledState - a site read that times out fails the tick and counts toward the loss",
          "[celestron][telescope][snapshot][polledstate]") {
    PolledMountRig rig(false);
    rig.fake().st->w_fail = true;  // the location never reads: not at connect, not in the poll
    REQUIRE(rig.connect());
    auto& driver = rig.driver();
    REQUIRE(driver.get_connected());
    rig.pause(true);
    // The site retry falls due and the frame is past the loss bound: the tick that times out on the site read is a
    // failed probe, so the loss verdict reads the frame's age and drops Connected, with no sample attempted.
    rig.clock().advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    const int before = rig.fake().st->transactions.load();
    rig.poll_now();
    // The echo that the connect's own unanswered read asks for (#3710), and the location query: no second timeout.
    CHECK(rig.fake().st->transactions.load() - before == 2);
    CHECK_FALSE(driver.get_connected());
}

TEST_CASE("Celestron snapshot - past the staleness bound DeviceState is empty with no TimeStamp",
          "[celestron][telescope][snapshot]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    CHECK(snapshot_has_entry(*driver, "TimeStamp"));
    const double ra_at_connect = driver->get_right_ascension();
    driver->set_target_right_ascension(7.25);
    driver->set_target_declination(-30.25);

    st->mute = true;
    for (int i = 0; i < 3; ++i) (void)cel::poll_status_now_for_testing(*driver);
    CHECK_FALSE(driver->get_link_fault().empty());
    CHECK(driver->get_connected());  // a young fault keeps Connected
    // SetPark reads the actual equatorial pair. When that exchange fails during an established link fault,
    // the caller gets the same communications diagnosis as a position getter.
    try {
        driver->set_park();
        FAIL("SetPark accepted an unreadable position");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("communications compromised: " + driver->get_link_fault()) !=
              std::string::npos);
    }
    // Faulted, a commanded target is refused like the frame (decision 0009 rule 1), though the driver holds it.
    require_alpaca_error([&] { (void)driver->get_target_right_ascension(); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&] { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::DriverException);
    st->mute = false;
    CHECK(cel::poll_status_now_for_testing(*driver));  // a reply clears the fault
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_target_right_ascension() == 7.25);
    CHECK(driver->get_target_declination() == -30.25);
    // Fault the link again: the staleness advance below times the loss from this second onset.
    st->mute = true;
    for (int i = 0; i < 3; ++i) (void)cel::poll_status_now_for_testing(*driver);
    REQUIRE_FALSE(driver->get_link_fault().empty());

    clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    (void)cel::poll_status_now_for_testing(*driver);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    CHECK_FALSE(snapshot_has_entry(*driver, "TimeStamp"));
    try {
        (void)driver->get_right_ascension();
        FAIL("a lost link must refuse the read");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::NotConnected);
    }
    st->mute = false;

    // Decision 0009 point 4: Connected=true against a lost link relinks, on both entry points.
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(std::abs(driver->get_right_ascension() - ra_at_connect) < 1e-9);

    st->mute = true;
    for (int i = 0; i < 3; ++i) (void)cel::poll_status_now_for_testing(*driver);
    clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    (void)cel::poll_status_now_for_testing(*driver);
    REQUIRE_FALSE(driver->get_connected());
    st->mute = false;
    driver->connect();  // the async route
    CHECK(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(driver->get_connected());
    CHECK(std::abs(driver->get_right_ascension() - ra_at_connect) < 1e-9);
    driver->set_connected(false);
}

// The UTCDate readback is the client's value plus the host time elapsed since the write, and that elapsed time is read
// from the driver's TaskClock (decision 0014), so the case moves it with advance() and never sleeps.
TEST_CASE("Celestron UTCDate - a written UTCDate reads back advanced by the task clock and is dropped on reconnect",
          "[celestron][telescope][snapshot][utc-offset]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    (void)clock.wait_for_waiters(1, std::chrono::milliseconds(1000));

    // An hour from the host, with a sub-second part, so neither the re-seed after a reconnect nor a truncating
    // readback can equal it by coincidence.
    const auto written = std::chrono::time_point_cast<std::chrono::milliseconds>(std::chrono::system_clock::now() +
                                                                                 std::chrono::hours(1)) +
                         std::chrono::milliseconds(250);
    driver->set_utc_date(written);
    CHECK(driver->get_utc_date() - written < std::chrono::seconds(2));

    clock.advance(std::chrono::seconds(60));
    (void)clock.wait_for_woken_settled(std::chrono::milliseconds(2000));
    REQUIRE(driver->get_connected());
    const auto advanced = driver->get_utc_date();
    CHECK(advanced >= written + std::chrono::seconds(60));
    CHECK(advanced < written + std::chrono::seconds(62));

    driver->set_connected(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const auto reseeded = driver->get_utc_date();
    const auto gap = reseeded > written ? reseeded - written : written - reseeded;
    CHECK(gap > std::chrono::minutes(30));
    driver->set_connected(false);
}

// ASCOM Telescope.SiderealTime: "It is required for a mount to calculate this from its source of UTCDate and
// SiteLongitude." After a client UTCDate write the mount runs on the client's clock (client_utc_warning.h), so a
// client must be able to explain SiderealTime from its own UTCDate and SiteLongitude reads.
TEST_CASE("Celestron SiderealTime - follows the UTCDate source after a client write",
          "[celestron][telescope][snapshot][utc-offset]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());

    driver->set_utc_date(std::chrono::system_clock::now() + std::chrono::hours(1));
    const auto utc = driver->get_utc_date();
    const double expected = alpacacore::util::local_sidereal_hours(utc, driver->get_site_longitude());
    const double off_seconds =
        std::abs(alpacacore::util::wrap_hour_angle(driver->get_sidereal_time() - expected)) * 3600.0;
    INFO("SiderealTime is " << off_seconds << " s of sidereal time away from the one UTCDate explains");
    CHECK(off_seconds < 2.0);
    driver->set_connected(false);
}

// DestinationSideOfPier takes the hour angle at the sidereal time of the UTCDate source. The other cases that read it
// aim at the wall clock's sidereal time, so a constant sidereal time agreed with them for half of every day (weekly
// Mull run 49766611875, #3672). One RA read 12 hours of UTCDate apart must land on both sides.
// Falsified by: celestron_telescope_driver.cpp get_destination_side_of_pier() initializing lst_hours to 42.
TEST_CASE("Celestron DestinationSideOfPier - takes the hour angle at the UTCDate source's sidereal time",
          "[celestron][telescope][snapshot][utc-offset]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());

    const auto first = std::chrono::system_clock::now() + std::chrono::hours(1);
    driver->set_utc_date(first);
    const double ra = std::fmod(driver->get_sidereal_time() + 3.0, 24.0);  // hour angle -3 h: pier West
    CHECK(driver->get_destination_side_of_pier(ra, 20.0) == 1);
    driver->set_utc_date(first + std::chrono::hours(12));  // hour angle about +9 h: pier East
    CHECK(driver->get_destination_side_of_pier(ra, 20.0) == 0);
    driver->set_connected(false);
}

// Decision 0016 rule 1 (#1437): a control-path exchange runs under the link's I/O lock only, never under the
// driver mutex_ a getter takes. Each case parks one exchange in the fake mount and times the getters meanwhile.
namespace {

bool snapshot_wait_for(const std::function<bool()>& done) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!done()) {
        if (std::chrono::steady_clock::now() > deadline) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
}

// Every case here holds its exchange for kSlowExchangeMs or longer.
constexpr int kSlowExchangeMs = 150;

// Whether `getter` answers within the budget while such an exchange is held. A busy host can stop this thread past the
// budget, so a slow try is repeated; one that waited for the exchange is slower than half of it and fails at once.
bool answers_during_slow_exchange(const std::function<void()>& getter) {
    return returns_within(kSnapshotGetterBudget, getter, {}, std::chrono::milliseconds(kSlowExchangeMs) / 2);
}

// A no-device getter and a snapshot getter, each held to the budget a fake-mount exchange would overrun.
void check_getters_do_not_wait(alpacacore::TelescopeDriver& driver) {
    CHECK(answers_during_slow_exchange([&] { (void)driver.get_name(); }));
    CHECK(answers_during_slow_exchange([&] { (void)driver.get_can_find_home(); }));
    CHECK(answers_during_slow_exchange([&] { (void)driver.get_right_ascension(); }));
}

}  // namespace

TEST_CASE("Celestron FindHome - a completion check on a silent link does not hold the getters",
          "[celestron][telescope][snapshot][iolock]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    driver->find_home();
    st->level_mute = true;

    const bool disconnect_during_read = GENERATE(false, true);
    std::thread tick([&] { (void)cel::poll_status_now_for_testing(*driver); });
    const bool reading = snapshot_wait_for([&] { return st->level_count.load() > 0; });
    if (reading) {
        check_getters_do_not_wait(*driver);
        if (disconnect_during_read) driver->set_connected(false);
    }
    tick.join();
    REQUIRE(reading);
    CHECK(driver->get_connected() == !disconnect_during_read);
    if (disconnect_during_read) {
        st->level_mute = false;
        driver->set_connected(true);
        CHECK_FALSE(driver->get_at_home());
        CHECK(driver->get_link_fault().empty());
    }
    driver->set_connected(false);
}

TEST_CASE("Celestron FindHome - the third failed check still sends the stops and no getter waits for them",
          "[celestron][telescope][snapshot][iolock]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    driver->find_home();
    st->level_mute = true;
    CHECK(cel::poll_status_now_for_testing(*driver));
    CHECK(cel::poll_status_now_for_testing(*driver));
    CHECK(st->m_count.load() == 0);  // two failures: no stop yet

    st->m_delay_ms = 600;
    std::thread tick([&] { (void)cel::poll_status_now_for_testing(*driver); });
    REQUIRE(snapshot_wait_for([&] { return st->m_count.load() > 0; }));  // the safety stop went out
    check_getters_do_not_wait(*driver);
    tick.join();
    // The third failure latched the link fault, which Slewing raises first; then the failure that was kept (#4146).
    CHECK_THROWS_WITH(driver->get_slewing(), Catch::Matchers::ContainsSubstring("communications compromised"));
    st->level_mute = false;
    CHECK(cel::poll_status_now_for_testing(*driver));
    CHECK_THROWS_WITH(driver->get_slewing(), Catch::Matchers::ContainsSubstring("FindHome completion polling failed"));
    driver->set_connected(false);
}

TEST_CASE("Celestron setters - a slow set_tracking exchange does not hold the getters",
          "[celestron][telescope][snapshot][iolock]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);

    st->t_delay_ms = 200;  // under the 300 ms exchange timeout: the write succeeds
    const int writes = st->t_count.load();
    std::thread setter([&] { driver->set_tracking(false); });
    REQUIRE(snapshot_wait_for([&] { return st->t_count.load() > writes; }));
    check_getters_do_not_wait(*driver);
    setter.join();
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

namespace {

// Runs `op` on its own thread with every mount exchange slowed to kSlowExchangeMs (under the 300 ms exchange timeout,
// so each succeeds), waits until its first exchange is on the wire and checks the getters meanwhile. A getter that
// waited behind the exchange would pay the whole of kSlowExchangeMs. Once they are checked the mount answers at full
// speed.

// The driver runs on the fake task clock, so an op that waits on it (the blocking slew) gets virtual seconds from the
// loop below once the getters have been checked.
template <typename Op>
void check_getters_during(FakeTaskClock& clock, SnapshotMount& st, alpacacore::TelescopeDriver& driver, Op&& op) {
    st.latency_ms = kSlowExchangeMs;
    const int before = st.transactions.load();
    std::atomic<bool> done{false};
    std::thread worker([&] {
        try {
            op();
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the case checks the getters, not the op
        }
        done.store(true);
    });
    REQUIRE(snapshot_wait_for([&] { return st.transactions.load() > before; }));
    check_getters_do_not_wait(driver);
    st.latency_ms = 0;  // the getters are checked: the op's later exchanges need not pay the latency (#3274)
    while (!done.load()) {
        clock.advance(std::chrono::seconds(1));
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    worker.join();
    st.latency_ms = 0;
}

struct SlowMountDriver {
    FakeTaskClock clock;
    std::shared_ptr<SnapshotMount> st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server{[this](const std::string& c) { return snapshot_reply(*st, c); }};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    SlowMountDriver() {
        REQUIRE(server.ok());
        driver = snapshot_driver(server, clock);
        REQUIRE(driver->get_connected());
        cel::set_status_poll_paused_for_testing(*driver, true);
        st->pier = '0';  // no pier side: no forced flip, which #2767 refuses
    }
    ~SlowMountDriver() { CHECK_NOTHROW(driver->set_connected(false)); }
};

}  // namespace

TEST_CASE("Celestron connect - a slow handshake does not hold Connected or Name",
          "[celestron][telescope][snapshot][iolock]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = server.port();
    info.response_timeout_ms = 300;
    auto driver = cel::create_celestron_telescope_with_site(0, info, -33.856784, 151.215297, 42.0, false,
                                                            cel::CelestronAlignmentSetting::Auto, clock);
    st->latency_ms = kSlowExchangeMs;
    std::thread connecting([&] { driver->set_connected(true); });
    REQUIRE(snapshot_wait_for([&] { return st->transactions.load() > 0; }));
    CHECK(answers_during_slow_exchange([&] { CHECK_FALSE(driver->get_connected()); }));
    CHECK(answers_during_slow_exchange([&] { (void)driver->get_name(); }));
    CHECK(answers_during_slow_exchange([&] { (void)driver->get_can_find_home(); }));
    st->latency_ms = 0;  // the getters are checked: the rest of the handshake need not pay the latency (#3274)
    connecting.join();
    CHECK(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    driver->set_connected(false);
}

TEST_CASE("Celestron disconnect - a close behind an exchange in flight does not hold the getters",
          "[celestron][telescope][snapshot][iolock]") {
    SlowMountDriver mount;
    mount.st->latency_ms = kSlowExchangeMs;
    const int before = mount.st->transactions.load();
    std::thread setter([&] {
        try {
            mount.driver->set_tracking(false);
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the case checks the getters
        }
    });
    REQUIRE(snapshot_wait_for([&] { return mount.st->transactions.load() > before; }));
    std::atomic<bool> close_started{false};
    std::thread closing([&] {
        close_started.store(true);
        mount.driver->set_connected(false);
    });
    REQUIRE(snapshot_wait_for([&] { return close_started.load(); }));
    CHECK(answers_during_slow_exchange([&] { (void)mount.driver->get_name(); }));
    CHECK(answers_during_slow_exchange([&] { (void)mount.driver->get_connected(); }));
    setter.join();
    closing.join();
    mount.st->latency_ms = 0;
    CHECK_FALSE(mount.driver->get_connected());
}

TEST_CASE("Celestron SlewToCoordinatesAsync - the initiator and its goto do not hold the getters",
          "[celestron][telescope][snapshot][iolock]") {
    SlowMountDriver mount;
    check_getters_during(mount.clock, *mount.st, *mount.driver,
                         [&] { mount.driver->slew_to_coordinates_async(5.0, 20.0); });
}

TEST_CASE("Celestron SlewToCoordinates - the blocking initiator does not hold the getters",
          "[celestron][telescope][snapshot][iolock]") {
    SlowMountDriver mount;
    check_getters_during(mount.clock, *mount.st, *mount.driver, [&] { mount.driver->slew_to_coordinates(5.0, 20.0); });
}

TEST_CASE("Celestron Park - the initiator and the park slew do not hold the getters",
          "[celestron][telescope][snapshot][iolock]") {
    SlowMountDriver mount;
    check_getters_during(mount.clock, *mount.st, *mount.driver, [&] { mount.driver->park(); });
}

TEST_CASE("Celestron SyncToCoordinates - the sync exchange does not hold the getters",
          "[celestron][telescope][snapshot][iolock]") {
    SlowMountDriver mount;
    check_getters_during(mount.clock, *mount.st, *mount.driver, [&] { mount.driver->sync_to_coordinates(1.8, 44.0); });
}

TEST_CASE("Celestron FindHome - the dispatch does not hold the getters", "[celestron][telescope][snapshot][iolock]") {
    SlowMountDriver mount;
    check_getters_during(mount.clock, *mount.st, *mount.driver, [&] { mount.driver->find_home(); });
}

TEST_CASE("Celestron MoveAxis - the rate write does not hold the getters", "[celestron][telescope][snapshot][iolock]") {
    SlowMountDriver mount;
    check_getters_during(mount.clock, *mount.st, *mount.driver, [&] { mount.driver->move_axis(0, 1.0); });
}

TEST_CASE("Celestron AbortSlew - the stops do not hold the getters", "[celestron][telescope][snapshot][iolock]") {
    SlowMountDriver mount;
    check_getters_during(mount.clock, *mount.st, *mount.driver, [&] { mount.driver->abort_slew(); });
}

TEST_CASE("Celestron PulseGuide - the pier read and the guide write do not hold the getters",
          "[celestron][telescope][snapshot][iolock]") {
    SlowMountDriver mount;
    REQUIRE(mount.driver->get_can_pulse_guide());
    check_getters_during(mount.clock, *mount.st, *mount.driver, [&] { mount.driver->pulse_guide(0, 500); });
}

TEST_CASE("Celestron site and time writes - the write exchange does not hold the getters",
          "[celestron][telescope][snapshot][iolock]") {
    SlowMountDriver mount;
    SECTION("SiteLatitude") {
        check_getters_during(mount.clock, *mount.st, *mount.driver,
                             [&] { mount.driver->set_site_latitude(-33.856784); });
    }
    SECTION("SiteLongitude") {
        check_getters_during(mount.clock, *mount.st, *mount.driver,
                             [&] { mount.driver->set_site_longitude(151.215297); });
    }
    SECTION("UTCDate") {
        check_getters_during(mount.clock, *mount.st, *mount.driver,
                             [&] { mount.driver->set_utc_date(std::chrono::system_clock::now()); });
    }
    SECTION("CommandString") {
        check_getters_during(mount.clock, *mount.st, *mount.driver,
                             [&] { (void)mount.driver->command_string("V", true); });
    }
    SECTION("GuideRate") {
        check_getters_during(mount.clock, *mount.st, *mount.driver,
                             [&] { mount.driver->set_guide_rate(alpacacore::GuideRate{0.002, 0.002}); });
    }
}

// The FindHome failure stops go out only while no newer initiator has taken the mount. The hook stands in for the
// client that saw the sticky FindHome error and sent a new goto before the stops: the poll then skips them.
TEST_CASE("Celestron FindHome - the failure stops are skipped when a new goto took the mount first",
          "[celestron][telescope][snapshot][iolock]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    driver->find_home();
    st->level_mute = true;
    CHECK(cel::poll_status_now_for_testing(*driver));
    CHECK(cel::poll_status_now_for_testing(*driver));
    REQUIRE(st->m_count.load() == 0);

    const auto step = GENERATE(cel::FailureStopStep::BeforeSend, cel::FailureStopStep::BeforePublish);
    int m_after_goto = -1;
    st->pier = '0';  // no pier side: no forced flip, which #2767 refuses
    cel::nexstar_seams_for_testing(*driver).failure_stop.set([&](cel::FailureStopStep at) {
        if (at != step) return;
        driver->slew_to_coordinates_async(1.5, 20.0);
        m_after_goto = st->m_count.load();
    });
    (void)cel::poll_status_now_for_testing(*driver);
    cel::nexstar_seams_for_testing(*driver).failure_stop.set(nullptr);
    REQUIRE(m_after_goto >= 0);
    CHECK((m_after_goto > 0) == (step == cel::FailureStopStep::BeforePublish));
    CHECK(st->m_count.load() == m_after_goto);  // no stale goto cancel after the new goto
    // The third failed home read also raised the shared link fault. A good full poll clears that independent error.
    REQUIRE(cel::poll_status_now_for_testing(*driver));
    REQUIRE(driver->get_link_fault().empty());
    CHECK(driver->get_slewing());  // the old home stop cannot clear the new GOTO's completion flag
    driver->set_connected(false);
}

// A sync holds the initiator lock without taking a motion generation. The third-failure stops that find the lock busy
// stay pending and go out on a later poll tick, once the sync is done.
TEST_CASE("Celestron FindHome - the failure stops still go out when a sync held the initiator lock",
          "[celestron][telescope][snapshot][iolock]") {
    enum class Next : std::uint8_t { Poll, Reconnect, GotoThenReconnect, AbortThenRefusedPark };
    const auto next = GENERATE(Next::Poll, Next::Reconnect, Next::GotoThenReconnect, Next::AbortThenRefusedPark);
    const bool reconnects = next == Next::Reconnect || next == Next::GotoThenReconnect;
    CAPTURE(next);
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    if (next == Next::AbortThenRefusedPark) {
        const int destination =
            driver->get_destination_side_of_pier(driver->get_right_ascension(), driver->get_declination());
        REQUIRE((destination == 0 || destination == 1));
        st->pier = destination == 0 ? 'W' : 'E';
    }
    driver->find_home();
    st->level_mute = true;
    CHECK(cel::poll_status_now_for_testing(*driver));
    CHECK(cel::poll_status_now_for_testing(*driver));
    REQUIRE(st->m_count.load() == 0);

    st->s_delay_ms = 300;
    std::thread syncer;
    cel::nexstar_seams_for_testing(*driver).failure_stop.set([&](cel::FailureStopStep step) {
        if (step != cel::FailureStopStep::BeforeSend) return;
        if (!syncer.joinable()) {
            const int before = st->s_count.load();
            syncer = std::thread([&] { driver->sync_to_coordinates(1.8, 44.0); });
            REQUIRE(snapshot_wait_for([&] { return st->s_count.load() > before; }));  // the sync owns initiator_mutex_
        }
    });
    (void)cel::poll_status_now_for_testing(*driver);  // third failure: the lock is busy, the stop stays pending
    if (next == Next::GotoThenReconnect) {            // a good poll ends the link fault, and finds the lock busy again
        syncer.join();
        syncer = {};
        st->level_mute = false;
        CHECK(cel::poll_status_now_for_testing(*driver));
    }
    cel::nexstar_seams_for_testing(*driver).failure_stop.set(nullptr);
    REQUIRE(syncer.joinable());
    syncer.join();
    REQUIRE(st->m_count.load() == 0);
    std::atomic<int> attempts{0};
    if (reconnects) {
        if (next == Next::GotoThenReconnect) {  // the pending stop is not for this GOTO
            st->pier = '0';                     // no pier side: no forced flip, which #2767 refuses
            REQUIRE_NOTHROW(driver->slew_to_coordinates_async(1.5, 20.0));
            REQUIRE(snapshot_wait_for([&] { return st->goto_last.load() > 0; }));
        }
        driver->set_connected(false);
        st->level_mute = false;
        const int stops = st->m_count.load();
        driver->set_connected(true);
        CHECK(st->m_count.load() == stops + (next == Next::Reconnect ? 1 : 0));  // the pending stop is owed (#4029)
    }
    if (next == Next::AbortThenRefusedPark) {
        // Abort took the axes, so a failed Park start must not revive the deferred stop from FindHome.
        driver->abort_slew();
        cel::nexstar_seams_for_testing(*driver).slew_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
        const auto message =
            alpacacore::test::alpaca_error_message([&] { driver->park(); }, alpacacore::AlpacaError::DriverException);
        REQUIRE(message.find("could not start a background thread") != std::string::npos);
    }
    cel::nexstar_seams_for_testing(*driver).failure_stop.set([&](cel::FailureStopStep step) {
        if (step != cel::FailureStopStep::BeforeSend) return;
        ++attempts;
    });
    const int stops_before = st->m_count.load();
    for (int i = 0; i < 3; ++i) {
        (void)cel::poll_status_now_for_testing(*driver);
    }
    cel::nexstar_seams_for_testing(*driver).failure_stop.set(nullptr);
    CHECK(attempts.load() == (reconnects ? 0 : 1));
    CHECK(st->m_count.load() - stops_before == (next == Next::Poll ? 1 : 0));
    driver->set_connected(false);
}

// Unpark with no park in flight sends nothing to the mount and takes no motion generation, so a failure stop that a
// sync deferred stays pending through it and still goes out on a later poll tick.
TEST_CASE("Celestron FindHome - the failure stops still go out after an Unpark",
          "[celestron][telescope][snapshot][iolock]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    driver->find_home();
    st->level_mute = true;
    CHECK(cel::poll_status_now_for_testing(*driver));
    CHECK(cel::poll_status_now_for_testing(*driver));

    st->s_delay_ms = 300;
    std::thread syncer;
    cel::nexstar_seams_for_testing(*driver).failure_stop.set([&](cel::FailureStopStep step) {
        if (step != cel::FailureStopStep::BeforeSend) return;
        if (!syncer.joinable()) {
            const int before = st->s_count.load();
            syncer = std::thread([&] { driver->sync_to_coordinates(1.8, 44.0); });
            REQUIRE(snapshot_wait_for([&] { return st->s_count.load() > before; }));  // the sync owns initiator_mutex_
        }
    });
    (void)cel::poll_status_now_for_testing(*driver);  // third failure: the lock is busy, the stop stays pending
    cel::nexstar_seams_for_testing(*driver).failure_stop.set(nullptr);
    REQUIRE(syncer.joinable());
    syncer.join();
    REQUIRE(st->m_count.load() == 0);
    driver->unpark();
    for (int i = 0; i < 3; ++i) {
        (void)cel::poll_status_now_for_testing(*driver);
    }
    CHECK(st->m_count.load() >= 1);
    driver->set_connected(false);
}

// SlewToCoordinatesAsync takes a motion generation before its pier-side read. When that read fails no goto went out,
// so a failure stop deferred meanwhile stays pending, through a poll tick in the window too, and still goes out.
TEST_CASE("Celestron FindHome - the failure stops still go out when an async goto fails before it is sent",
          "[celestron][telescope][snapshot][iolock]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    driver->find_home();
    st->level_mute = true;
    CHECK(cel::poll_status_now_for_testing(*driver));
    CHECK(cel::poll_status_now_for_testing(*driver));

    st->p_mute = true;  // the pier-side read times out, before the goto
    std::thread slewer;
    std::atomic<bool> refused{false};
    cel::nexstar_seams_for_testing(*driver).failure_stop.set([&](cel::FailureStopStep step) {
        if (step != cel::FailureStopStep::BeforeSend) return;
        if (!slewer.joinable()) {
            const int before = st->p_count.load();
            slewer = std::thread([&] {
                try {
                    driver->slew_to_coordinates_async(1.5, 20.0);
                } catch (const std::exception&) {
                    refused = true;
                }
            });
            CHECK(snapshot_wait_for([&] { return st->p_count.load() > before; }));  // the slew owns the mount
        }
    });
    (void)cel::poll_status_now_for_testing(*driver);  // third failure: the lock is busy, the stop stays pending
    cel::nexstar_seams_for_testing(*driver).failure_stop.set(nullptr);
    (void)cel::poll_status_now_for_testing(*driver);  // a tick while the read is out keeps it pending
    REQUIRE(slewer.joinable());
    slewer.join();
    REQUIRE(refused.load());
    REQUIRE(st->m_count.load() == 0);
    for (int i = 0; i < 3; ++i) {
        (void)cel::poll_status_now_for_testing(*driver);
    }
    CHECK(st->m_count.load() >= 1);
    driver->set_connected(false);
}

// A poll tick reads the pending stop while the async goto still owns the mount. The goto then fails before it is sent
// and hands the stop to its own generation, and a sync queued behind it takes the lock before the tick's try_lock: the
// tick finds the lock busy again but must not move the stop back to the older generation, which the next free tick
// would drop as superseded.
TEST_CASE("Celestron FindHome - the failure stops still go out when a sync follows an async goto that was not sent",
          "[celestron][telescope][snapshot][iolock]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    driver->find_home();
    st->level_mute = true;
    CHECK(cel::poll_status_now_for_testing(*driver));
    CHECK(cel::poll_status_now_for_testing(*driver));

    st->p_mute = true;     // the pier-side read times out, before the goto
    st->s_delay_ms = 300;  // the sync holds the initiator lock through the retry's try_lock
    std::thread slewer;
    std::thread syncer;
    std::atomic<bool> refused{false};
    int calls = 0;
    int s_before = 0;
    cel::nexstar_seams_for_testing(*driver).failure_stop.set([&](cel::FailureStopStep step) {
        if (step != cel::FailureStopStep::BeforeSend) return;
        ++calls;
        if (calls == 1) {  // the third failure
            const int p_before = st->p_count.load();
            slewer = std::thread([&] {
                try {
                    driver->slew_to_coordinates_async(1.5, 20.0);
                } catch (const std::exception&) {
                    refused = true;
                }
            });
            CHECK(snapshot_wait_for([&] { return st->p_count.load() > p_before; }));  // the slew owns the mount
            s_before = st->s_count.load();
            syncer = std::thread([&] {
                try {
                    driver->sync_to_coordinates(1.8, 44.0);  // queues on the initiator lock
                } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): only its hold on the lock counts
                }
            });
        } else if (calls == 2) {  // the retry tick, which read the stop before the hand-back
            CHECK(snapshot_wait_for([&] { return refused.load(); }));                 // the stop was handed back
            CHECK(snapshot_wait_for([&] { return st->s_count.load() > s_before; }));  // the sync owns the lock
        }
    });
    (void)cel::poll_status_now_for_testing(*driver);  // third failure: the lock is busy, the stop stays pending
    (void)cel::poll_status_now_for_testing(*driver);  // the retry finds the lock busy again
    cel::nexstar_seams_for_testing(*driver).failure_stop.set(nullptr);
    REQUIRE(calls == 2);
    REQUIRE(slewer.joinable());
    REQUIRE(syncer.joinable());
    slewer.join();
    syncer.join();
    REQUIRE(refused.load());
    REQUIRE(st->m_count.load() == 0);
    for (int i = 0; i < 3; ++i) {
        (void)cel::poll_status_now_for_testing(*driver);
    }
    CHECK(st->m_count.load() >= 1);
    driver->set_connected(false);
}

// Park takes a motion generation before its body starts. When the slot refuses the start and no body was displaced no
// goto went out, so a failure stop deferred meanwhile stays pending, through a poll tick in the window too.
TEST_CASE("Celestron FindHome - the failure stops still go out when Park cannot start its body",
          "[celestron][telescope][snapshot][iolock]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    const int destination =
        driver->get_destination_side_of_pier(driver->get_right_ascension(), driver->get_declination());
    REQUIRE((destination == 0 || destination == 1));
    st->pier = destination == 0 ? 'W' : 'E';
    driver->find_home();
    st->level_mute = true;
    CHECK(cel::poll_status_now_for_testing(*driver));
    CHECK(cel::poll_status_now_for_testing(*driver));

    std::atomic<bool> in_spawn{false};
    std::atomic<bool> release{false};
    cel::nexstar_seams_for_testing(*driver).slew_spawn.set([&](std::function<void()>) -> std::thread {
        in_spawn = true;  // Park owns the mount
        while (!release.load()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    std::thread parker;
    std::atomic<bool> refused{false};
    cel::nexstar_seams_for_testing(*driver).failure_stop.set([&](cel::FailureStopStep step) {
        if (step != cel::FailureStopStep::BeforeSend) return;
        if (!parker.joinable()) {
            parker = std::thread([&] {
                try {
                    driver->park();
                } catch (const std::exception&) {
                    refused = true;
                }
            });
            CHECK(snapshot_wait_for([&] { return in_spawn.load(); }));
        }
    });
    (void)cel::poll_status_now_for_testing(*driver);  // third failure: the lock is busy, the stop stays pending
    cel::nexstar_seams_for_testing(*driver).failure_stop.set(nullptr);
    (void)cel::poll_status_now_for_testing(*driver);  // a tick while the start is held keeps it pending
    release = true;
    REQUIRE(parker.joinable());
    parker.join();
    REQUIRE(refused.load());
    REQUIRE(st->m_count.load() == 0);
    for (int i = 0; i < 3; ++i) {
        (void)cel::poll_status_now_for_testing(*driver);
    }
    CHECK(st->m_count.load() >= 1);
    driver->set_connected(false);
}

// A connect whose post-open init throws (the time write goes unanswered) closes the link again and leaves
// Connected false, so a retry opens it afresh.
TEST_CASE("Celestron connect - a failed time write closes the link and leaves Connected false",
          "[celestron][telescope][snapshot][iolock]") {
    alpacacore::test::HostClockTrustGuard trusted(true);  // the connect writes the clock only from a trusted host
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = server.port();
    info.response_timeout_ms = 300;
    auto driver = cel::create_celestron_telescope_with_site(0, info, -33.856784, 151.215297, 42.0, true,
                                                            cel::CelestronAlignmentSetting::Auto, clock);
    st->h_mute = true;
    CHECK_THROWS(driver->set_connected(true));
    CHECK_FALSE(driver->get_connected());
    st->h_mute = false;
    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// A slewing read taken with mutex_ free is not applied after a newer motion command took the mount. The hook stands in
// for the client whose AbortSlew lands between the read and its publish: the read still says "slewing", and Slewing
// must stay false.
TEST_CASE("Celestron Slewing read - a read that lands after AbortSlew is not applied",
          "[celestron][telescope][snapshot][iolock]") {
    const bool stale_error = GENERATE(false, true);
    std::atomic<int> poll_warnings{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view message) {
        if (message.starts_with("Slew status poll failed (")) ++poll_warnings;
    });
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    st->slewing = true;
    bool aborted = false;
    cel::nexstar_seams_for_testing(*driver).slewing_read.set([&](cel::SlewingReadStep step) {
        if (step != cel::SlewingReadStep::Status) return;
        if (!aborted) {
            aborted = true;
            driver->abort_slew();
            st->slewing = false;  // the mount obeys the stop, so AbortSlew's verified stop (#2409) can verify it
            if (stale_error) throw alpacacore::AlpacaException("superseded status sample");
        }
    });
    std::atomic<bool> done{false};
    st->pier = '0';  // no pier side: no forced flip, which #2767 refuses
    std::thread slewer([&] {
        try {
            driver->slew_to_coordinates(1.5, 20.0);
        } catch (const std::exception&) {
            // superseded by the abort: the blocking slew ends with an error
        }
        done.store(true);
    });
    // Each step waits for two waiters, the paused poller and the slew body: on the poller alone, a slew thread that
    // starts late finds the steps used up and sleeps on a clock nobody advances (#1949).
    for (int i = 0; i < 400 && !done.load(); ++i) {  // past the forced-slewing window, to the first real read
        if (!clock.wait_for_waiters(2, std::chrono::seconds(5))) {
            break;
        }
        clock.advance(std::chrono::milliseconds(250));
        clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
    const bool finished = done.load();  // false: a rendezvous timed out or the 400 steps ran out with the slew pending
    if (!finished &&
        !clock.drain_until([&] { return done.load(); }, std::chrono::seconds(1), std::chrono::seconds(10))) {
        std::terminate();  // the slew thread is stuck off the clock: joining it would hang
    }
    slewer.join();
    REQUIRE(finished);  // the slew ended within the stepped window
    cel::nexstar_seams_for_testing(*driver).slewing_read.set(nullptr);
    REQUIRE(aborted);
    CHECK(poll_warnings.load() == 0);
    // #2409: Slewing holds true until AbortSlew's verified stop sees the mount still.
    for (int i = 0; i < 100 && driver->get_slewing(); ++i) {  // each step waits for the paused poll and the check
        if (!clock.wait_for_waiters(2, std::chrono::seconds(5))) break;
        clock.advance(std::chrono::milliseconds(100));
        clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// AbortSlew claims the slot instead of joining the park body, so the park body that was held before its GOTO finds
// itself superseded at the send gate and sends nothing: the cancel is the only motion command that reaches the mount.
// The hook holds the park body past its last supersede check, before the gate, until the cancel reaches the mount or
// 500 ms pass. A GOTO that was already on the wire would have to land before the cancel (the gate), never after it.
TEST_CASE("Celestron AbortSlew - the cancel reaches the mount and the held park GOTO never follows it",
          "[celestron][telescope][snapshot][iolock]") {
    SlowMountDriver mount;
    std::atomic<bool> in_dispatch{false};
    const std::function<void()> wait_for_stop = [&] {
        in_dispatch = true;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
        while (mount.st->m_count.load() == 0 && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    };
    cel::nexstar_seams_for_testing(*mount.driver).slew_dispatch.set([wait_for_stop] { return wait_for_stop; });
    mount.driver->park();
    REQUIRE(snapshot_wait_for([&] { return in_dispatch.load(); }));
    try {
        mount.driver->abort_slew();
    } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the case checks the exchange order
    }
    cel::nexstar_seams_for_testing(*mount.driver).slew_dispatch.set(nullptr);
    mount.driver->set_connected(false);  // joins the park body: it has seen the claim by now
    REQUIRE(mount.st->cancel_first.load() > 0);
    CHECK(mount.st->goto_last.load() == 0);  // the park body lost the slot before the gate: no GOTO at all
}

// Decision 0009 rule 2a (issue #1723): a pulled cable loses a serial link at once. The snapshot mount answers on a pty
// behind a by-id style link (ReplugPort), so a case pulls the cable mid-exchange (PtyResponder::unplug_on) or while
// idle (unplug) and plugs a new mount in under the same name. The driver runs on a FakeTaskClock, as above.
namespace {

namespace err = alpacacore::AlpacaError;

// Long enough that a read which waited it out could not pass for a hangup (each such case checks the call returned in
// under half of it), short enough for the one case whose connect waits one out.
constexpr int kLinkReadTimeoutMs = 1000;
constexpr auto kAtOnce = std::chrono::milliseconds(kLinkReadTimeoutMs / 2);

struct SerialLinkRig {
    FakeTaskClock clock;
    std::shared_ptr<SnapshotMount> st = std::make_shared<SnapshotMount>();
    std::unique_ptr<alpacacore::test::PtyResponder> mount = plug();
    alpacacore::test::ReplugPort port{*mount};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    explicit SerialLinkRig(std::optional<double> latitude = -33.856784, std::optional<double> longitude = 151.215297,
                           bool sync_time = false) {
        cel::ConnectionInfo info;
        info.type = cel::ConnectionType::Serial;
        info.port_path = port.path.string();
        info.response_timeout_ms = kLinkReadTimeoutMs;
        driver = cel::create_celestron_telescope_with_site(0, info, latitude, longitude, 42.0, sync_time,
                                                           cel::CelestronAlignmentSetting::Auto, clock);
    }
    ~SerialLinkRig() {
        if (driver) CHECK_NOTHROW(driver->set_connected(false));  // one Celestron link per process
    }
    SerialLinkRig(const SerialLinkRig&) = delete;
    SerialLinkRig& operator=(const SerialLinkRig&) = delete;

    std::unique_ptr<alpacacore::test::PtyResponder> plug() const {
        const auto state = st;
        return std::make_unique<alpacacore::test::PtyResponder>(
            [state](const std::string& c) { return snapshot_reply(*state, c); }, "Celestron handset");
    }
    // A new mount on a new pty, under the configured name.
    void replug() {
        mount = plug();
        port.replug(*mount);
    }
    // Connects and parks the poll body on the clock, so only the case's own calls reach the mount.
    void connect() {
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        cel::set_status_poll_paused_for_testing(*driver, true);
        REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
    }
    // Moves the task clock and waits until every woken body has parked on it again or ended.
    void advance(std::chrono::milliseconds by) {
        clock.advance(by);
        REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
};

std::function<bool(const std::string&)> on_command(char command) {
    return [command](const std::string& chunk) { return !chunk.empty() && chunk[0] == command; };
}

bool is_aux_command(const std::string& chunk, unsigned char op) {
    return chunk.size() > 3 && chunk[0] == 'P' && static_cast<unsigned char>(chunk[3]) == op;
}

// The first exchange after a GOTO that is not itself one: the motion body's first completion read.
std::function<bool(const std::string&)> after_goto() {
    auto seen = std::make_shared<bool>(false);
    return [seen](const std::string& chunk) {
        const bool is_goto = !chunk.empty() && (chunk[0] == 'r' || chunk[0] == 'R' || is_aux_command(chunk, 0x02));
        if (is_goto) {
            *seen = true;
            return false;
        }
        return *seen;
    };
}

// Rule 3: Connected false, operations NotConnected, DeviceState empty, the port released.
void check_lost(alpacacore::TelescopeDriver& driver) {
    CHECK_FALSE(driver.get_connected());
    // The loss reads as Connected false before the port is closed, so a caller that saw it from outside waits here.
    CHECK(alpacacore::test::wait_until(
        [] { return cel::CelestronProtocolWrapper::link_holder_for_testing() == nullptr; }));
    CHECK(driver.get_device_state().empty());
    CHECK(driver.get_supported_actions().empty());  // the fake answers the GPS module probe, so it was listed
    CHECK_FALSE(driver.can_action("gps_status"));
    require_alpaca_error([&] { (void)driver.get_right_ascension(); }, err::NotConnected);
    require_alpaca_error([&] { (void)driver.get_slewing(); }, err::NotConnected);
    require_alpaca_error([&] { (void)driver.get_at_park(); }, err::NotConnected);
    require_alpaca_error([&] { (void)driver.get_tracking(); }, err::NotConnected);
}

}  // namespace

TEST_CASE("Celestron Link - a cable pulled during a command loses the link at once and Connect reopens it",
          "[celestron][telescope][unit][fake][link-lost]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    const double ra_at_connect = driver.get_right_ascension();

    rig.mount->unplug_on(on_command('T'));  // the tracking write's '#' never comes: the cable is pulled first
    const auto took = timed([&] { require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected); });
    CHECK(took < kAtOnce);
    check_lost(driver);
    const std::string reason = driver.get_link_fault();
    CHECK(reason.find("serial link lost (hangup)") != std::string::npos);

    // Rule 4: nothing relinks on its own. The poll body ends at its next tick and time reopens nothing.
    rig.replug();
    cel::set_status_poll_paused_for_testing(driver, false);
    rig.advance(std::chrono::seconds(10));
    CHECK(rig.clock.waiter_count() == 0);  // the poll body has ended
    CHECK_FALSE(cel::poll_status_now_for_testing(driver));
    CHECK(rig.mount->received().empty());
    CHECK_FALSE(driver.get_connected());
    CHECK(driver.get_link_fault() == reason);  // rule 5: kept until the next Connect or Disconnect

    // The client's Connect reopens the replugged port without a Disconnect first, and clears the reason.
    driver.set_connected(true);
    CHECK(driver.get_connected());
    CHECK(driver.get_link_fault().empty());
    CHECK(std::abs(driver.get_right_ascension() - ra_at_connect) < 1e-9);
}

// Both rate-0 moves for the axis motor `device` (0x10 RA, 0x11 Dec) came before the handshake's first read ('V').
static bool relink_stops_lead(const std::string& received, unsigned char device) {
    const auto first_read = received.find('V');
    for (const unsigned char direction : {0x24, 0x25}) {
        const std::string stop{'P', '\x02', static_cast<char>(device), static_cast<char>(direction), '\0'};
        const auto at = received.find(stop);
        if (at == std::string::npos || at > first_read) return false;
    }
    return true;
}

// #2409 (#2396 AB-9): a MoveAxis left running when the link was lost may still run on the mount. The client's
// Connect over the lost link stops it before anything else goes out; a reconnect with nothing moving stops nothing.
TEST_CASE("Celestron Link - a reconnect over a lost link stops a MoveAxis first",
          "[celestron][telescope][unit][fake][link-lost][goto-safety]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    const bool moving = GENERATE(true, false);
    if (moving) REQUIRE_NOTHROW(driver.move_axis(0, 1.0));

    rig.mount->unplug_on(on_command('T'));
    require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    check_lost(driver);
    rig.replug();
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    const std::string received = rig.mount->received();
    REQUIRE_FALSE(received.empty());
    // The cancel ('M') and the rate-0 moves lead the new session, ahead of the handshake ('V' is its first read).
    CHECK((received.front() == 'M') == moving);
    if (moving) {
        CHECK(relink_stops_lead(received, 0x10));
        CHECK(relink_stops_lead(received, 0x11));
    }
    driver.set_connected(false);
}

// #2409 review: the stop due from a lost link survives a Connect that cannot open the port and a client Disconnect, so
// the first Connect that does open it still sends the stops ahead of the handshake.
TEST_CASE("Celestron Link - a relink stop survives a failed open and a Disconnect",
          "[celestron][telescope][unit][fake][link-lost][goto-safety]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    REQUIRE_NOTHROW(driver.move_axis(0, 1.0));
    rig.mount->unplug_on(on_command('T'));
    require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    // The cable is still out: the Connect cannot open the port.
    CHECK_THROWS(driver.set_connected(true));
    CHECK_FALSE(driver.get_connected());
    driver.set_connected(false);
    rig.replug();
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    const std::string received = rig.mount->received();
    REQUIRE_FALSE(received.empty());
    CHECK(received.front() == 'M');
    CHECK(relink_stops_lead(received, 0x10));
    CHECK(relink_stops_lead(received, 0x11));
    driver.set_connected(false);
}

// A relink stop the mount acknowledges but does not obey: Slewing must not settle on false while Dec still moves.
// The AbortSlew section is the control: the same mount, the same motion, the stop check that exists today.
TEST_CASE("Celestron Link - an acknowledged relink stop the mount ignores is not reported as stopped",
          "[celestron][telescope][unit][fake][link-lost][goto-safety]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    REQUIRE_NOTHROW(driver.move_axis(1, 0.025));
    rig.st->runaway.store(true);
    SECTION("reconnect over a lost link") {
        rig.mount->unplug_on(on_command('T'));
        require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
        rig.replug();
        driver.set_connected(true);
        REQUIRE(driver.get_connected());
        CHECK(rig.mount->received().front() == 'M');  // the stop went out and was answered
    }
    SECTION("control: AbortSlew") { REQUIRE_NOTHROW(driver.abort_slew()); }
    cel::set_status_poll_paused_for_testing(driver, false);  // the poll serves Dec and Slewing, as on a rig
    // The poll body and the stop check park on the fake clock before it moves; one that parks late would wait
    // 250 ms of a clock that has already passed. Not a waiter count: the MoveAxis cap's body can be one of them.
    REQUIRE(rig.clock.wait_for_quiescent(std::chrono::seconds(5)));
    const auto read_slewing = [&]() -> std::string {
        try {
            return driver.get_slewing() ? "true" : "false";
        } catch (const alpacacore::AlpacaException& e) {
            return e.what();
        }
    };
    const double dec1 = driver.get_declination();
    for (int i = 0; i < 120; ++i) rig.advance(std::chrono::milliseconds(250));  // 30 s, past the three-stop check
    const std::string outcome = read_slewing();
    const double dec2 = driver.get_declination();
    INFO("Slewing after 30 s: " << outcome << "; Dec " << dec1 << " -> " << dec2);
    CHECK(dec2 - dec1 > 0.02);  // the axis did keep moving
    CHECK(outcome != "true");
    CHECK(outcome != "false");
    driver.set_connected(false);
}

// #3293: the first relink stop is acknowledged but not obeyed; the resend is. Slewing holds true meanwhile and then
// ends false with no error, and the log says "stopped" only after the check passed.
TEST_CASE("Celestron Link - a relink stop that takes a resend to verify ends with Slewing false",
          "[celestron][telescope][unit][fake][link-lost][goto-safety]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    REQUIRE_NOTHROW(driver.move_axis(1, 0.025));
    rig.st->runaway.store(true);
    rig.mount->unplug_on(on_command('T'));
    require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    rig.replug();
    rig.st->obeys_stop_at.store(rig.st->m_count.load() + 2);  // the relink stop is the first, its resend the second
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    CHECK(driver.get_slewing());  // Connect did not wait for the check, and the stop is not yet verified
    cel::set_status_poll_paused_for_testing(driver, false);
    // The poll body and the stop check park on the fake clock before it moves; one that parks late would wait
    // 250 ms of a clock that has already passed. Not a waiter count: the MoveAxis cap's body can be one of them.
    REQUIRE(rig.clock.wait_for_quiescent(std::chrono::seconds(5)));
    for (int i = 0; i < 120 && driver.get_slewing(); ++i) rig.advance(std::chrono::milliseconds(250));
    CHECK_FALSE(driver.get_slewing());  // throws if the check failed
    CHECK(rig.st->m_count.load() >= rig.st->obeys_stop_at.load());
    driver.set_connected(false);
}

// #4014: the relink stop was answered, but the check of it did not end. A MoveAxis that takes the mount from the check
// leaves the FindHome of the lost session its other axis.
TEST_CASE("Celestron Link - a MoveAxis over a relink stop check still knows of the lost FindHome (#4014)",
          "[celestron][telescope][unit][fake][link-lost][goto-safety]") {
    const bool disconnect = GENERATE(false, true);
    CAPTURE(disconnect);
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    REQUIRE_NOTHROW(driver.find_home());
    REQUIRE_NOTHROW(driver.move_axis(0, 0.5));
    rig.mount->unplug_on(on_command('T'));
    require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    if (disconnect) driver.set_connected(false);
    rig.replug();
    driver.set_connected(true);
    REQUIRE_NOTHROW(driver.move_axis(0, 0.5));
    require_alpaca_error([&] { driver.pulse_guide(0, 100); }, err::InvalidOperation);
    const int cancels = rig.st->m_count.load();
    REQUIRE_NOTHROW(driver.move_axis(0, 0.0));
    CHECK(rig.st->m_count.load() == cancels + 1);
    driver.set_connected(false);
}

// #3293: a newer motion command or a Disconnect takes the check over, as it does AbortSlew's.
TEST_CASE("Celestron Link - a relink stop check is taken over by AbortSlew and by Disconnect",
          "[celestron][telescope][unit][fake][link-lost][goto-safety]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    REQUIRE_NOTHROW(driver.move_axis(1, 0.025));
    rig.st->runaway.store(true);
    rig.mount->unplug_on(on_command('T'));
    require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    rig.replug();
    driver.set_connected(true);
    REQUIRE(driver.get_slewing());
    SECTION("AbortSlew") {
        rig.st->obeys_stop_at.store(rig.st->m_count.load() + 1);  // the AbortSlew stop is obeyed
        REQUIRE_NOTHROW(driver.abort_slew());
        cel::set_status_poll_paused_for_testing(driver, false);
        REQUIRE(rig.clock.wait_for_quiescent(std::chrono::seconds(5)));  // the poll and the AbortSlew check
        for (int i = 0; i < 120 && driver.get_slewing(); ++i) rig.advance(std::chrono::milliseconds(250));
        CHECK_FALSE(driver.get_slewing());
    }
    SECTION("Disconnect") {
        REQUIRE_NOTHROW(driver.set_connected(false));
        CHECK_FALSE(driver.get_connected());
    }
    driver.set_connected(false);
}

// #2409 review: a relink stop the mount does not answer may leave it moving, so Slewing raises it after the reconnect.
TEST_CASE("Celestron Link - a relink stop that fails is raised by Slewing",
          "[celestron][telescope][unit][fake][link-lost][goto-safety]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    REQUIRE_NOTHROW(driver.move_axis(0, 1.0));
    rig.mount->unplug_on(on_command('T'));
    require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    rig.replug();
    rig.st->m_mute.store(true);  // the new session's cancel goes unanswered
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    rig.st->m_mute.store(false);
    try {
        (void)driver.get_slewing();
        FAIL("Slewing must raise the failed relink stop");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == err::DriverException);
        CHECK(std::string(e.what()).find("the mount may still be moving") != std::string::npos);
    }
    driver.set_connected(false);
}

// #3921: the link of the new session works, so the driver sends that stop again itself. Its check verifies it, so the
// Connect after that sends none (#4029).
TEST_CASE("Celestron Link - a relink stop that fails is sent again in the same session (#3921)",
          "[celestron][telescope][unit][fake][link-lost][goto-safety]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    REQUIRE_NOTHROW(driver.move_axis(0, 1.0));
    rig.mount->unplug_on(on_command('T'));
    require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    rig.replug();
    rig.st->m_mute.store(true);
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    rig.st->m_mute.store(false);
    const int stops = rig.st->m_count.load();
    // The poll body and the stop check. Not a REQUIRE: without the fix there is no stop check.
    (void)rig.clock.wait_for_waiters(2, std::chrono::seconds(5));
    for (int i = 0; i < 40; ++i) rig.advance(std::chrono::milliseconds(250));
    CHECK(rig.st->m_count.load() == stops + 1);
    CHECK(alpacacore::test::alpaca_error_message([&] { (void)driver.get_slewing(); }, err::DriverException)
              .find("the mount may still be moving") != std::string::npos);
    driver.set_connected(false);
    rig.replug();
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    const std::string received = rig.mount->received();
    REQUIRE_FALSE(received.empty());
    CHECK(received.front() != 'M');
    driver.set_connected(false);
}

// #3921: a FindHome from rest that loses the link at its second start has one axis on its way home.
TEST_CASE("Celestron Link - a FindHome that loses the link at its second start is stopped by the next Connect (#3921)",
          "[celestron][telescope][unit][fake][link-lost][goto-safety]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    auto starts = std::make_shared<int>(0);
    rig.mount->unplug_on([starts](const std::string& chunk) { return is_aux_command(chunk, 0x0B) && ++*starts == 2; });
    CHECK_THROWS(driver.find_home());
    REQUIRE(rig.mount->unplugged());
    rig.replug();
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    const std::string received = rig.mount->received();
    REQUIRE_FALSE(received.empty());
    CHECK(received.front() == 'M');
    CHECK(relink_stops_lead(received, 0x10));
    CHECK(relink_stops_lead(received, 0x11));
    driver.set_connected(false);
}

// #2409 review: a relink stop the mount does not answer stays owed when a later handshake step then fails the
// Connect, so the next Connect that opens the port sends the stops again ahead of the handshake.
TEST_CASE("Celestron Link - a failed relink stop stays owed when the handshake then fails",
          "[celestron][telescope][unit][fake][link-lost][goto-safety]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    REQUIRE_NOTHROW(driver.move_axis(0, 1.0));
    rig.mount->unplug_on(on_command('T'));
    require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    rig.replug();
    rig.st->m_mute.store(true);             // the relink cancel goes unanswered
    rig.mount->unplug_on(on_command('V'));  // and the cable is pulled at the handshake's first read
    CHECK_THROWS(driver.set_connected(true));
    CHECK_FALSE(driver.get_connected());
    rig.st->m_mute.store(false);
    rig.replug();
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    const std::string received = rig.mount->received();
    REQUIRE_FALSE(received.empty());
    CHECK(received.front() == 'M');
    CHECK(relink_stops_lead(received, 0x10));
    CHECK(relink_stops_lead(received, 0x11));
    driver.set_connected(false);
}

// #2409: a Connect whose status poll cannot start is a failed Connect (no poll would run the MoveAxis cap or the
// link-loss latch), and a relink stop the mount did not answer stays owed for the next Connect that completes.
TEST_CASE("Celestron Link - a failed relink stop stays owed when the status poll cannot start",
          "[celestron][telescope][unit][fake][link-lost][goto-safety]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    REQUIRE_NOTHROW(driver.move_axis(0, 1.0));
    rig.mount->unplug_on(on_command('T'));
    require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    rig.replug();
    rig.st->m_mute.store(true);  // the relink cancel goes unanswered
    cel::nexstar_seams_for_testing(driver).status_poll_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK_THROWS(driver.set_connected(true));
    CHECK_FALSE(driver.get_connected());
    cel::nexstar_seams_for_testing(driver).status_poll_spawn.set(
        [](std::function<void()> body) { return std::thread(std::move(body)); });
    rig.st->m_mute.store(false);
    rig.replug();
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    const std::string received = rig.mount->received();
    REQUIRE_FALSE(received.empty());
    CHECK(received.front() == 'M');
    CHECK(relink_stops_lead(received, 0x10));
    CHECK(relink_stops_lead(received, 0x11));
    driver.set_connected(false);
}

// #3072 review: only a stop that went out clears the stop a lost link owes. A GoTo cut off by a pulled cable, a relink
// stop the mount does not answer and a handshake that still completes leave it owed: Slewing raises the failure, and
// the next Connect sends the stops again ahead of the handshake.
TEST_CASE("Celestron Link - a failed relink stop after a lost GoTo is retried at the next Connect",
          "[celestron][telescope][unit][fake][link-lost][goto-safety]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    const auto idle = rig.clock.waiter_count();  // the paused poll body
    rig.mount->unplug_on(after_goto());
    rig.st->pier = '0';  // no pier side: no forced flip, which #2767 refuses
    driver.slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(rig.clock.wait_for_waiters(idle + 1, std::chrono::seconds(5)));  // the GOTO is out, the body waits
    rig.advance(std::chrono::milliseconds(250));  // its first completion read meets the pulled cable
    REQUIRE(rig.mount->unplugged());
    check_lost(driver);
    rig.replug();
    rig.st->m_mute.store(true);  // the relink cancel goes unanswered, but the handshake completes
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    rig.st->m_mute.store(false);
    driver.set_connected(false);
    rig.replug();
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    const std::string received = rig.mount->received();
    REQUIRE_FALSE(received.empty());
    CHECK(received.front() == 'M');
    CHECK(relink_stops_lead(received, 0x10));
    CHECK(relink_stops_lead(received, 0x11));
    driver.set_connected(false);
}

namespace {

// The new session opened with the cancel and both axes' rate-0 moves, ahead of the handshake.
void check_relink_stops_lead(SerialLinkRig& rig) {
    const std::string received = rig.mount->received();
    REQUIRE_FALSE(received.empty());
    CHECK(received.front() == 'M');
    CHECK(relink_stops_lead(received, 0x10));
    CHECK(relink_stops_lead(received, 0x11));
}

// An async GOTO whose first completion read meets the pulled cable. `idle` is the waiter count with the GOTO body gone.
std::size_t lose_link_during_goto(SerialLinkRig& rig) {
    auto& driver = *rig.driver;
    const auto idle = rig.clock.waiter_count();  // the paused poll body
    rig.mount->unplug_on(after_goto());
    rig.st->pier = '0';  // no pier side: no forced flip, which #2767 refuses
    driver.slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(rig.clock.wait_for_waiters(idle + 1, std::chrono::seconds(5)));  // the GOTO is out, the body waits
    rig.advance(std::chrono::milliseconds(250));
    REQUIRE(rig.mount->unplugged());
    check_lost(driver);
    return idle;
}

}  // namespace

// #3738: a client Disconnect over a lost link tears the session down too, so it keeps the stop owed for the motion
// under way, as a Connect over the lost link does. The next Connect that opens the port sends it first.
TEST_CASE("Celestron Link - a Disconnect over a lost link keeps the stop owed for the motion under way",
          "[celestron][telescope][unit][fake][link-lost][goto-safety]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    SECTION("a MoveAxis") {
        REQUIRE_NOTHROW(driver.move_axis(0, 1.0));
        rig.mount->unplug_on(on_command('T'));
        require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
        check_lost(driver);
    }
    SECTION("a GOTO") { (void)lose_link_during_goto(rig); }
    driver.set_connected(false);
    rig.replug();
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    check_relink_stops_lead(rig);
    driver.set_connected(false);
}

// #3738, #3904: a Disconnect over a live link stops the MoveAxis itself, and an answered stop is not owed. The next
// Connect sends no relink stop.
TEST_CASE("Celestron Link - a Disconnect over a live link with a MoveAxis running owes no relink stop",
          "[celestron][telescope][unit][fake][link-lost][goto-safety]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    REQUIRE_NOTHROW(driver.move_axis(0, 1.0));
    driver.set_connected(false);
    rig.replug();
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    const std::string received = rig.mount->received();
    REQUIRE_FALSE(received.empty());
    CHECK(received.front() != 'M');
    driver.set_connected(false);
}

// #3738: a slew or Park body that meets the pulled cable ends on its own, long before the client sends Disconnect and
// then Connect. The motion it was watching may still run, so that Connect stops it first.
TEST_CASE("Celestron Link - a Disconnect after a body ended over the lost link keeps its stop owed",
          "[celestron][telescope][unit][fake][link-lost][goto-safety]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    std::size_t idle = 0;
    SECTION("an async GOTO") { idle = lose_link_during_goto(rig); }
    SECTION("a Park") {
        idle = rig.clock.waiter_count();
        rig.mount->unplug_on(after_goto());
        const int side = driver.get_destination_side_of_pier(driver.get_right_ascension(), driver.get_declination());
        REQUIRE((side == 0 || side == 1));
        rig.st->pier = side == 0 ? 'W' : 'E';
        driver.park();
        REQUIRE(rig.clock.wait_for_waiters(idle + 1, std::chrono::seconds(5)));
        rig.advance(std::chrono::milliseconds(8250));  // past the park's forced-Slewing window: it reads the mount
        REQUIRE(rig.mount->unplugged());
        check_lost(driver);
    }
    for (int i = 0; i < 4 && rig.clock.waiter_count() > idle; ++i) rig.advance(std::chrono::milliseconds(250));
    REQUIRE(rig.clock.waiter_count() == idle);  // the body has ended
    rig.advance(std::chrono::seconds(10));      // and every Slewing hold window with it
    driver.set_connected(false);
    rig.replug();
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    check_relink_stops_lead(rig);
    driver.set_connected(false);
}

// #2409 review: a lost link clears neither motion flag (the relink stop reads them), so the site setters' motion check
// must not answer first: while lost they answer NotConnected, as every member does (decision 0009 rule 3).
TEST_CASE("Celestron Link - site writes answer NotConnected while lost with a MoveAxis running",
          "[celestron][telescope][unit][fake][link-lost][goto-safety]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    REQUIRE_NOTHROW(driver.move_axis(0, 1.0));
    rig.mount->unplug_on(on_command('T'));
    require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    require_alpaca_error([&] { driver.set_site_latitude(10.0); }, err::NotConnected);
    require_alpaca_error([&] { driver.set_site_longitude(10.0); }, err::NotConnected);
}

TEST_CASE("Celestron Link - a write to a pulled mount loses the link at once and Disconnect clears the reason",
          "[celestron][telescope][unit][fake][link-lost]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    rig.mount->unplug();  // idle: the next command's write meets the dead port (EIO)

    SECTION("a command") {
        require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    }
    SECTION("a fire-and-forget command") {
        driver.set_allow_raw_motion_commands(true);  // #2818: M is a motion command, refused without the override
        require_alpaca_error([&] { (void)driver.command_blind("M", true); }, err::NotConnected);
    }
    check_lost(driver);
    CHECK(driver.get_link_fault().find("serial link lost (write)") != std::string::npos);
    driver.set_connected(false);
    CHECK(driver.get_link_fault().empty());
}

// Issue #2262: EBADF on the mount's own serial fd is a lost link, as on every serial vendor (the shared
// util::SerialLink verdict). Before #2262 the wrapper said "EBADF is not one": the write failed with DriverException
// and Connected kept reading true over a dead fd.
TEST_CASE("Celestron Link - EBADF on a command write loses the link at once",
          "[celestron][telescope][unit][fake][link-lost][issue2262]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    const std::string pts = rig.mount->slave_path();
    const auto before = alpacacore::test::fds_open_on(pts);
    rig.connect();  // the poll is parked: only the case's own call reaches the fd
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(pts));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::make_fd_unwritable(fd));

    require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    check_lost(driver);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(pts));
    CHECK(driver.get_link_fault().find("serial link lost (write): " + alpacacore::util::errno_string(EBADF)) !=
          std::string::npos);
    driver.set_connected(false);
    CHECK(driver.get_link_fault().empty());
}

TEST_CASE("Celestron Link - a hangup in a fire-and-forget command's reply drain fails that call",
          "[celestron][telescope][unit][fake][link-lost]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    rig.mount->unplug_on(on_command('M'));       // the drain after the write hangs up instead of going quiet
    driver.set_allow_raw_motion_commands(true);  // #2818: M is a motion command, refused without the override
    require_alpaca_error([&] { (void)driver.command_blind("M", true); }, err::NotConnected);
    check_lost(driver);
}

TEST_CASE("Celestron Link - a cable pulled during the status poll ends the poll in that tick",
          "[celestron][telescope][unit][fake][link-lost]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    SECTION("the position read") { rig.mount->unplug_on(on_command('e')); }
    SECTION("the pier-side read, whose failure the sample does without") { rig.mount->unplug_on(on_command('p')); }
    bool ticked = true;
    const auto took = timed([&] { ticked = cel::poll_status_now_for_testing(driver); });  // tick 0: a full frame
    REQUIRE(rig.mount->unplugged());
    CHECK_FALSE(ticked);
    CHECK(took < kAtOnce);
    check_lost(driver);
    CHECK(driver.get_link_fault().find("serial link lost (hangup)") != std::string::npos);
}

TEST_CASE("Celestron NexStar - a recovered site read provides the hemisphere or the meridian flip decision",
          "[celestron][telescope][snapshot]") {
    const bool enable_tracking = GENERATE(false, true);
    SerialLinkRig rig(std::nullopt, std::nullopt);
    rig.st->w_fail = true;
    rig.connect();
    auto& driver = *rig.driver;
    require_alpaca_error([&] { (void)driver.get_site_latitude(); }, alpacacore::AlpacaError::InvalidOperation);
    const int w_before = rig.st->w_count.load();
    rig.st->w_fail = false;
    rig.advance(std::chrono::seconds(3));

    if (enable_tracking) {
        const int writes_before = rig.st->t_count.load();
        driver.set_tracking(true);
        CHECK(rig.st->t_count.load() == writes_before + 1);
        CHECK(driver.get_tracking());
    } else {
        // At longitude zero, a target six hours east of the meridian needs the opposite side from the handset's W.
        const double target =
            std::fmod(alpacacore::util::local_sidereal_hours(std::chrono::system_clock::now(), 0.0) + 6.0, 24.0);
        std::string message;
        REQUIRE(alpacacore::test::error_code_of([&] { driver.slew_to_coordinates_async(target, 20.0); }, &message) ==
                alpacacore::AlpacaError::InvalidOperation);
        CHECK(message.find("forced meridian flip") != std::string::npos);
        CHECK(rig.st->goto_last.load() == 0);
    }
    CHECK(driver.get_site_latitude() == 0.0);
    CHECK(driver.get_site_longitude() == 0.0);
    CHECK(rig.st->w_count.load() == w_before + 1);
}

TEST_CASE("Celestron Link - a cable pulled during the poll's site read ends the poll in that tick",
          "[celestron][telescope][unit][fake][link-lost]") {
    SerialLinkRig rig(std::nullopt, std::nullopt);  // no configured site: the connect reads the mount's
    rig.st->w_fail = true;                          // and gets no answer, so the poll reads it again
    rig.connect();
    rig.st->w_fail = false;
    rig.advance(std::chrono::seconds(31));  // the poll's site retry delay has passed
    rig.mount->unplug_on(on_command('w'));
    CHECK_FALSE(cel::poll_status_now_for_testing(*rig.driver));
    REQUIRE(rig.mount->unplugged());
    check_lost(*rig.driver);
}

TEST_CASE("Celestron Link - a cable pulled during a FindHome completion check ends the poll in that tick",
          "[celestron][telescope][unit][fake][link-lost]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    driver.find_home();
    rig.mount->unplug_on([](const std::string& chunk) { return is_aux_command(chunk, 0x12); });  // MC_LEVEL_DONE
    CHECK_FALSE(cel::poll_status_now_for_testing(driver));
    REQUIRE(rig.mount->unplugged());
    check_lost(driver);
    require_alpaca_error([&] { (void)driver.get_at_home(); }, err::NotConnected);
}

TEST_CASE("Celestron Link - a cable pulled during the connect fails the Connect with NotConnected",
          "[celestron][telescope][unit][fake][link-lost]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.mount->unplug_on(on_command('V'));  // the first handshake query; the connect swallows its failure
    require_alpaca_error([&] { driver.set_connected(true); }, err::NotConnected);
    CHECK_FALSE(driver.get_connected());
    CHECK(cel::CelestronProtocolWrapper::link_holder_for_testing() == nullptr);
    rig.replug();
    driver.set_connected(true);
    CHECK(driver.get_connected());
}

TEST_CASE(
    "Celestron Link - a cable pulled during the connect with sync_time_on_connect on fails the Connect with "
    "NotConnected",
    "[celestron][telescope][unit][fake][link-lost]") {
    alpacacore::test::HostClockTrustGuard trusted(true);  // the connect writes the clock only from a trusted host
    SerialLinkRig rig(-33.856784, 151.215297, true);
    auto& driver = *rig.driver;
    rig.mount->unplug_on(on_command('V'));  // the first handshake query; the time write would meet the released port
    require_alpaca_error([&] { driver.set_connected(true); }, err::NotConnected);
    CHECK_FALSE(driver.get_connected());
    CHECK(cel::CelestronProtocolWrapper::link_holder_for_testing() == nullptr);
    rig.replug();
    driver.set_connected(true);
    CHECK(driver.get_connected());
}

TEST_CASE("Celestron Link - a cable pulled mid-slew loses the link and the slew body ends on its own",
          "[celestron][telescope][unit][fake][link-lost]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    const auto idle = rig.clock.waiter_count();  // the paused poll body
    rig.mount->unplug_on(after_goto());
    rig.st->pier = '0';  // no pier side: no forced flip, which #2767 refuses
    driver.slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(rig.clock.wait_for_waiters(idle + 1, std::chrono::seconds(5)));  // the GOTO is out, the body waits
    rig.advance(std::chrono::milliseconds(250));  // its first completion read meets the pulled cable
    REQUIRE(rig.mount->unplugged());
    check_lost(driver);
    // Each further completion read fails at once on the released port; the third in a row ends the body.
    for (int i = 0; i < 4 && rig.clock.waiter_count() > idle; ++i) rig.advance(std::chrono::milliseconds(250));
    CHECK(rig.clock.waiter_count() == idle);
    CHECK_FALSE(driver.get_connected());
}

TEST_CASE("Celestron Link - a cable pulled mid-park loses the link and the park body ends on its own",
          "[celestron][telescope][unit][fake][link-lost]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    const auto idle = rig.clock.waiter_count();
    rig.mount->unplug_on(after_goto());
    const int side = driver.get_destination_side_of_pier(driver.get_right_ascension(), driver.get_declination());
    REQUIRE((side == 0 || side == 1));
    rig.st->pier = side == 0 ? 'W' : 'E';
    driver.park();
    REQUIRE(rig.clock.wait_for_waiters(idle + 1, std::chrono::seconds(5)));
    rig.advance(std::chrono::milliseconds(8250));  // past the park's forced-Slewing window: it reads the mount
    REQUIRE(rig.mount->unplugged());
    check_lost(driver);
    for (int i = 0; i < 4 && rig.clock.waiter_count() > idle; ++i) rig.advance(std::chrono::milliseconds(250));
    CHECK(rig.clock.waiter_count() == idle);
    CHECK_FALSE(driver.get_connected());
}

TEST_CASE("Celestron Link - a cable pulled mid-pulse loses the link and the pulse chain ends",
          "[celestron][telescope][unit][fake][link-lost]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    REQUIRE(driver.get_can_pulse_guide());
    const auto idle = rig.clock.waiter_count();
    auto guides = std::make_shared<int>(0);
    rig.mount->unplug_on([guides](const std::string& chunk) { return is_aux_command(chunk, 0x26) && ++*guides == 2; });
    driver.pulse_guide(2, 5000);  // 2.55 s now, the rest chained on the axis's slot
    REQUIRE(rig.clock.wait_for_waiters(idle + 1, std::chrono::seconds(5)));
    rig.advance(std::chrono::milliseconds(2550));  // the chain's second chunk meets the pulled cable
    REQUIRE(rig.mount->unplugged());
    check_lost(driver);
    require_alpaca_error([&] { (void)driver.get_is_pulse_guiding(); }, err::NotConnected);
    CHECK(rig.clock.waiter_count() == idle);  // the chain ended on its failed re-arm
}

// Over TCP a peer hangup is positive evidence that the transport is gone, as a pulled cable is over serial (decision
// 0009 rule 2a, #2718): the exchange in flight answers NotConnected and Connected reads false at once.
// Falsified by: celestron_protocol_wrapper.cpp throw_link_lost() failing the link over serial only (the exchange
// answers DriverException and Connected stays true)
TEST_CASE("Celestron Link - over TCP a hangup is a lost link at once",
          "[celestron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = server.port();
    info.response_timeout_ms = 5000;
    auto driver = cel::create_celestron_telescope_with_site(0, info, -33.856784, 151.215297, 42.0, false,
                                                            cel::CelestronAlignmentSetting::Auto, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);

    st->mute = true;
    const int before = st->transactions.load();
    int code = 0;
    std::thread call([&] {
        try {
            driver->set_tracking(false);
        } catch (const alpacacore::AlpacaException& e) {
            code = e.error_code();
        }
    });
    // A failed REQUIRE below unwinds the case; joining here keeps a joinable thread from reaching std::terminate.
    struct JoinOnExit {
        std::thread& t;
        ~JoinOnExit() {
            if (t.joinable()) t.join();
        }
    } join_call{call};
    REQUIRE(snapshot_wait_for([&] { return st->transactions.load() > before; }));
    REQUIRE(server.drop_connections());  // the read in flight meets the reset
    call.join();
    CHECK(code == err::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// ── #1478 spec-audit items ───────────────────────────────────────────────────

TEST_CASE("Celestron spec audit - DestinationSideOfPier rejects out-of-range RA and Dec",
          "[celestron][telescope][unit][spec-audit]") {
    alpacacore::test::FakeMountServer server([](const std::string& command) {
        if (const auto idle = pulse_mount_idle_reply(command)) return *idle;
        return std::string("00000000,00000000#");
    });
    REQUIRE(server.ok());
    auto driver = connect_pulse_guide_mount(server);
    // ITelescopeV4.DestinationSideOfPier: InvalidValueException for RA outside 0..24 h or Dec outside -90..90.
    require_alpaca_error([&] { (void)driver->get_destination_side_of_pier(25.0, 0.0); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)driver->get_destination_side_of_pier(-1.0, 0.0); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)driver->get_destination_side_of_pier(12.0, 91.0); },
                         alpacacore::AlpacaError::InvalidValue);
    driver->set_connected(false);
}

TEST_CASE("Celestron spec audit - SiteElevation never set throws InvalidOperation",
          "[celestron][telescope][unit][spec-audit]") {
    alpacacore::test::FakeMountServer server([](const std::string& command) {
        if (const auto idle = pulse_mount_idle_reply(command)) return *idle;
        return std::string("00000000,00000000#");
    });
    REQUIRE(server.ok());
    auto driver = connect_pulse_guide_mount(server);
    // ASCOM time-and-place FAQ: reading a site value that was never set throws InvalidOperationException.
    require_alpaca_error([&] { (void)driver->get_site_elevation(); }, alpacacore::AlpacaError::InvalidOperation);
    driver->set_connected(false);
}

TEST_CASE("Celestron spec audit - UTCDate throws InvalidOperation when the mount clock cannot be read",
          "[celestron][telescope][unit][spec-audit]") {
    // Only the position queries get the canned pair. Every other reply is a bare terminator, so no leftover bytes
    // of a longer reply sit in the socket and answer the clock read ('h') as a time; the clock read gets no time.
    std::atomic<int> clock_reads{0};
    alpacacore::test::FakeMountServer server([&clock_reads](const std::string& command) {
        if (const auto idle = pulse_mount_idle_reply(command)) return *idle;
        if (command == "e" || command == "z") return std::string("00000000,00000000#");
        // The connect's AUX bus probe (GET_VER, 0xFE) gets a version, a whole reply with nothing left over: a bare
        // terminator would leave each of its 14 devices to wait out the probe's 1 s timeout (#3274).
        if (command.size() > 3 && command[0] == 'P' && static_cast<unsigned char>(command[3]) == 0xFE) {
            return std::string("\x01\x00#", 3);
        }
        if (command == "h") ++clock_reads;
        return std::string("#");
    });
    REQUIRE(server.ok());
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 100;
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    // Decision 0014 item 4 leaves seeding in the driver; the host clock must not stand in for the mount's.
    require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
    // Getters never wait on device I/O: the failed connect-time read is remembered, so a poll sends no further 'h'.
    const int reads_after_first = clock_reads.load();
    require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
    INFO("h reads " << reads_after_first << " -> " << clock_reads.load());
    CHECK(clock_reads.load() == reads_after_first);
    driver->set_connected(false);
}

TEST_CASE("Celestron spec audit - PulseGuide rejects a negative duration", "[celestron][telescope][unit][spec-audit]") {
    alpacacore::test::FakeMountServer server([](const std::string& command) {
        if (const auto idle = pulse_mount_idle_reply(command)) return *idle;
        return std::string("00000000,00000000#");
    });
    REQUIRE(server.ok());
    auto driver = connect_pulse_guide_mount(server);
    require_alpaca_error([&] { driver->pulse_guide(0, -5); }, alpacacore::AlpacaError::InvalidValue);
    driver->set_connected(false);
}

TEST_CASE("Celestron spec audit - DoesRefraction is not implemented", "[celestron][telescope][unit][spec-audit]") {
    alpacacore::test::FakeMountServer server([](const std::string& command) {
        if (const auto idle = pulse_mount_idle_reply(command)) return *idle;
        return std::string("00000000,00000000#");
    });
    REQUIRE(server.ok());
    auto driver = connect_pulse_guide_mount(server);
    // The driver applies no refraction correction: ITelescopeV4 has it raise on read and on write.
    require_alpaca_error([&] { (void)driver->get_does_refraction(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_does_refraction(true); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_does_refraction(false); }, alpacacore::AlpacaError::PropertyNotImplemented);
    driver->set_connected(false);
}

// Issue #1868: the pier-side and rate capabilities and SlewToAltAz, read on a connected driver. The NexStar hand
// controller has an Alt/Az GOTO ('B'/'b'), but the driver offers none, so a connected SlewToAltAz is
// MethodNotImplemented and sends no Alt/Az GOTO.
TEST_CASE("Celestron Telescope Driver - connected pier-side and rate capabilities and SlewToAltAz",
          "[celestron][telescope][unit][spec-audit]") {
    std::atomic<int> alt_az_gotos{0};
    alpacacore::test::FakeMountServer server([&alt_az_gotos](const std::string& command) {
        if (!command.empty() && (command[0] == 'B' || command[0] == 'b')) ++alt_az_gotos;
        return std::string("00000000,00000000#");
    });
    REQUIRE(server.ok());
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 500;
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, conn);
    // Disconnected, the connection check comes first (#1919).
    require_alpaca_error([&] { driver->slew_to_alt_az(45.0, 180.0); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    CHECK_FALSE(driver->get_can_set_pier_side());
    CHECK_FALSE(driver->get_can_set_right_ascension_rate());
    CHECK_FALSE(driver->get_can_set_declination_rate());
    CHECK_FALSE(driver->get_can_slew_alt_az());
    require_alpaca_error([&] { driver->slew_to_alt_az(45.0, 180.0); }, alpacacore::AlpacaError::MethodNotImplemented);
    CHECK(alt_az_gotos.load() == 0);
    driver->set_connected(false);
}

TEST_CASE("Celestron spec audit - PulseGuide rejects a bad direction or duration before the connection check",
          "[celestron][telescope][unit][spec-audit]") {
    alpacacore::test::FakeMountServer server([](const std::string& command) {
        if (const auto idle = pulse_mount_idle_reply(command)) return *idle;
        return std::string("00000000,00000000#");
    });
    REQUIRE(server.ok());
    auto driver = connect_pulse_guide_mount(server);
    // MC_AUX_GUIDE chains 255 cs commands up to 2550 cs: a longer duration used to be cut to 25.5 s silently.
    require_alpaca_error([&] { driver->pulse_guide(0, 25501); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->pulse_guide(4, 100); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->pulse_guide(-1, 100); }, alpacacore::AlpacaError::InvalidValue);
    driver->set_connected(false);
    // The range check precedes the connected check: a disconnected driver says InvalidValue, not NotConnected.
    require_alpaca_error([&] { driver->pulse_guide(0, -5); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->pulse_guide(0, 25501); }, alpacacore::AlpacaError::InvalidValue);
}

namespace {

// 24-bit signed fraction of a full rotation, as the GPS module reports a latitude or longitude.
int gps_raw_from_degrees(double degrees) {
    return static_cast<int>(std::lround(degrees / 360.0 * 16777216.0)) & 0xFFFFFF;
}

}  // namespace

// Issue #1277: Action("gps_status") reads the GPS module over the AUX bus (GPS_LINKED 0x37, then GPS_GET_LAT 0x01
// and GPS_GET_LONG 0x02): the module's own reading, not the hand controller's stored site.
TEST_CASE("Celestron snapshot - gps_status reports the GPS module's link and reading",
          "[celestron][telescope][snapshot]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());

    CHECK(driver->get_supported_actions() ==
          std::vector<std::string>{"gps_status", "findhomeissensorsearch", "motionsafety"});
    CHECK(driver->can_action("gps_status"));
    CHECK(driver->can_action("GPS_Status"));  // action names are case-insensitive
    CHECK(driver->action("GPS_STATUS", "") == driver->action("gps_status", ""));
    require_alpaca_error([&] { (void)driver->action("other_action", ""); },
                         alpacacore::AlpacaError::ActionNotImplemented);

    SECTION("linked: fix with the module's latitude and longitude") {
        st->gps_linked = true;
        st->gps_lat_raw = gps_raw_from_degrees(-33.856784);
        st->gps_long_raw = gps_raw_from_degrees(151.215297);
        const std::string reply = driver->action("gps_status", "");
        CHECK(reply.rfind("{\"fix\":true,", 0) == 0);
        REQUIRE(alpacacore::test::gps_status_number(reply, "latitude").has_value());
        // One count of the 24-bit fraction is 2.1e-5 degrees.
        CHECK(*alpacacore::test::gps_status_number(reply, "latitude") == Catch::Approx(-33.856784).margin(3e-5));
        CHECK(*alpacacore::test::gps_status_number(reply, "longitude") == Catch::Approx(151.215297).margin(3e-5));
        CHECK(reply.find("\"elevation\":null") != std::string::npos);
    }
    SECTION("not linked: no fix, and no coordinates") {
        st->gps_linked = false;
        st->gps_lat_raw = gps_raw_from_degrees(51.477833);
        st->gps_long_raw = gps_raw_from_degrees(-0.0015);
        CHECK(driver->action("gps_status", "") ==
              "{\"fix\":false,\"latitude\":null,\"longitude\":null,\"elevation\":null}");
    }
    driver->set_connected(false);
    CHECK(driver->get_supported_actions().empty());
    CHECK_FALSE(driver->can_action("gps_status"));
    require_alpaca_error([&] { (void)driver->action("gps_status", ""); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Celestron snapshot - gps_status is not listed once the link is lost", "[celestron][telescope][snapshot]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    cel::set_status_poll_paused_for_testing(*driver, true);
    CHECK(driver->can_action("gps_status"));

    st->mute = true;
    for (int i = 0; i < 3; ++i) (void)cel::poll_status_now_for_testing(*driver);
    clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    (void)cel::poll_status_now_for_testing(*driver);
    REQUIRE_FALSE(driver->get_connected());

    CHECK(driver->get_supported_actions().empty());
    CHECK_FALSE(driver->can_action("gps_status"));
    require_alpaca_error([&] { (void)driver->action("gps_status", ""); }, alpacacore::AlpacaError::NotConnected);
    st->mute = false;
    driver->set_connected(false);
}

TEST_CASE("Celestron snapshot - gps_status is not listed on a mount without a GPS module",
          "[celestron][telescope][snapshot]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    st->gps_absent = true;
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());

    CHECK(driver->get_supported_actions() == std::vector<std::string>{"findhomeissensorsearch", "motionsafety"});
    CHECK_FALSE(driver->can_action("gps_status"));
    require_alpaca_error([&] { (void)driver->action("gps_status", ""); },
                         alpacacore::AlpacaError::ActionNotImplemented);
    driver->set_connected(false);
}

TEST_CASE("Celestron snapshot - a mount without an autoguider refuses a pulse before accessing either axis",
          "[celestron][telescope][snapshot][pulseguide]") {
    FakeTaskClock clock;
    SnapshotMount mount;
    std::atomic<int> guide_commands{0};
    alpacacore::test::FakeMountServer server([&](const std::string& command) {
        if (command.size() == 8 && command[0] == 'P') {
            const auto opcode = static_cast<unsigned char>(command[3]);
            if (command[2] == 0x32 && opcode == 0xFE) return std::string("#");
            if (opcode == 0x26) ++guide_commands;
        }
        return snapshot_reply(mount, command);
    });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(driver->get_can_pulse_guide());
    for (int direction : {0, 2}) {
        require_alpaca_error([&] { driver->pulse_guide(direction, 1000); },
                             alpacacore::AlpacaError::MethodNotImplemented);
    }
    CHECK(guide_commands.load() == 0);
    driver->set_connected(false);
}

// FindHome sends MC_LEVEL_START, which drives each axis to its hardware home switch: a real sensor search only on a
// home-switch model (CGE Pro, CGX, CGX-L) whose two switch devices answered the AUX bus probe at connect.
TEST_CASE("Celestron snapshot - findhomeissensorsearch needs a home-switch model with its switches on the bus",
          "[celestron][telescope][snapshot][findhome-sensor]") {
    FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    // Model 24 is a CGX-L and 20 an AVX: true needs both a home-switch model and its switches on the bus.
    const auto [model, switches, expected] =
        GENERATE(std::make_tuple(24, true, true), std::make_tuple(24, false, false), std::make_tuple(20, true, false));
    st->model_id = model;
    st->home_switches = switches;
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());

    const auto actions = driver->get_supported_actions();
    CHECK(std::find(actions.begin(), actions.end(), "findhomeissensorsearch") != actions.end());
    CHECK(driver->can_action("findhomeissensorsearch"));
    const std::string reply = driver->action("findhomeissensorsearch", "");
    if (expected) {
        CHECK(reply.rfind("{\"sensor_search\":true,\"method\":\"home_switch_search\",\"model\":\"", 0) == 0);
    } else {
        CHECK(reply.rfind("{\"sensor_search\":false,\"method\":\"no_home_sensor\",\"model\":\"", 0) == 0);
    }
    driver->set_connected(false);
    CHECK_FALSE(driver->can_action("findhomeissensorsearch"));
    require_alpaca_error([&] { (void)driver->action("findhomeissensorsearch", ""); },
                         alpacacore::AlpacaError::NotConnected);
}

// FakeCelestronHandset in ConformU mode (#2692): the NexStar hand-controller wire answered from FakeMountMotionModel.
// The cases talk to the responder directly, on a clock they advance (hc_motion_rig.h).
namespace {

using std::chrono::seconds;
using ModelledNexStar = alpacacore::test::HcMotionRig<alpacacore::test::FakeCelestronHandset>;

}  // namespace

TEST_CASE("Celestron NexStar - CGE and Advanced GT tracking modes follow the handset firmware",
          "[celestron][telescope][tracking]") {
    const auto [model, major, minor, south_mode] =
        GENERATE(std::make_tuple(5, 3, 0, 3), std::make_tuple(5, 3, 1, 2), std::make_tuple(6, 3, 2, 2),
                 std::make_tuple(5, 3, 3, 2), std::make_tuple(6, 3, 4, 2), std::make_tuple(6, 3, 5, 3),
                 std::make_tuple(5, 3, 10, 3), std::make_tuple(6, 4, 1, 3), std::make_tuple(24, 3, 1, 3),
                 std::make_tuple(5, 0, 0, 0));
    ModelledNexStar rig;
    rig.handset.model_id = model;
    rig.handset.firmware_major = major;
    rig.handset.firmware_minor = minor;
    alpacacore::test::FakeMountServer server(rig.handset.responder());
    REQUIRE(server.ok());
    cel::ConnectionInfo conn;
    conn.type = cel::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    auto driver = cel::create_celestron_telescope_with_site(0, conn, -33.856784, 151.215297, 42.0, false,
                                                            cel::CelestronAlignmentSetting::Auto, rig.task_clock);
    driver->set_connected(true);
    if (south_mode == 0) {
        const int writes = rig.handset.t_count.load();
        require_alpaca_error([&] { driver->set_tracking(true); }, alpacacore::AlpacaError::DriverException);
        CHECK(rig.handset.t_count.load() == writes);
        driver->set_connected(false);
        return;
    }
    driver->set_tracking(true);
    CHECK(rig.ask("t") == std::string(1, static_cast<char>(south_mode)) + "#");
    driver->set_site_latitude(45.0);
    driver->set_tracking(true);
    CHECK(rig.ask("t") == std::string(1, static_cast<char>(south_mode - 1)) + "#");
    driver->set_connected(false);
}

TEST_CASE("FakeCelestronHandset ConformU mode: motor position reads return both modelled coordinates",
          "[celestron][fake][mount-model][unit]") {
    ModelledNexStar rig;
    REQUIRE(rig.ask("s" + ModelledNexStar::pair_of(90.0, -45.0)) == "#");
    CHECK(rig.ask(std::string("P\x01\x10\x01\0\0\0\x03", 8)) == std::string("\x40\0\0#", 4));
    CHECK(rig.ask(std::string("P\x01\x11\x01\0\0\0\x03", 8)) == std::string("\xe0\0\0#", 4));
}

TEST_CASE("FakeCelestronHandset ConformU mode: a GOTO reports slewing and the target only after its travel time",
          "[celestron][fake][mount-model][unit]") {
    ModelledNexStar rig;
    REQUIRE(rig.handset.motion() != nullptr);
    rig.handset.goto_stops_tracking.store(
        false);  // the landed position is read a minute on: tracking is the next case's
    rig.ask(std::string("T") + '\x03');
    const double aim_ra = std::fmod(rig.handset.motion()->lst_hours() + 1.0, 24.0);
    const double dec_before = rig.dec_degrees();
    REQUIRE(rig.ask("r" + ModelledNexStar::pair_of(aim_ra * 15.0, -30.0)) == "#");

    CHECK(rig.slewing());
    CHECK(rig.ask(std::string("P\x01\x10\x13\0\0\0\x01", 8)) == std::string("\x00#", 2));  // MC_SLEW_DONE: busy
    rig.advance(seconds(5));
    CHECK(rig.slewing());
    const double mid = rig.dec_degrees();
    CHECK(mid != Catch::Approx(dec_before).margin(0.5));
    CHECK(mid != Catch::Approx(-30.0).margin(0.5));  // on its way, not there

    rig.advance(seconds(60));
    CHECK_FALSE(rig.slewing());
    CHECK(rig.ask(std::string("P\x01\x10\x13\0\0\0\x01", 8)) == std::string("\xFF#"));  // MC_SLEW_DONE: done
    CHECK(rig.dec_degrees() == Catch::Approx(-30.0).margin(1e-3));
    CHECK(ModelledNexStar::ra_gap_hours(rig.ra_hours(), aim_ra) == Catch::Approx(0.0).margin(1e-4));
}

TEST_CASE("FakeCelestronHandset ConformU mode: a Sync re-labels the reported position",
          "[celestron][fake][mount-model][unit]") {
    ModelledNexStar rig;
    const double dec_before = rig.dec_degrees();
    REQUIRE(rig.ask("s" + ModelledNexStar::pair_of(90.0, 40.0)) == "#");  // 6 h, +40 degrees
    CHECK(rig.dec_degrees() != Catch::Approx(dec_before).margin(1.0));
    CHECK(rig.dec_degrees() == Catch::Approx(40.0).margin(1e-3));
    CHECK(rig.ra_hours() == Catch::Approx(6.0).margin(1e-4));
    CHECK_FALSE(rig.slewing());  // a sync moves nothing
}

TEST_CASE("FakeCelestronHandset ConformU mode: tracking holds RA, a GOTO leaves it stopped until a T write",
          "[celestron][fake][mount-model][unit]") {
    ModelledNexStar rig;
    rig.ask("s" + ModelledNexStar::pair_of(90.0, 40.0));
    REQUIRE(rig.ask(std::string("T") + '\x03') == "#");
    CHECK(rig.ask("t") == std::string("\x03#"));
    rig.advance(seconds(600));
    CHECK(rig.ra_hours() == Catch::Approx(6.0).margin(1e-4));  // tracking: the sky position holds

    // A GOTO to the spot it is on lands at once but leaves the RA motor at rate 0 (CGX-L fw 7.18), whatever `t` says.
    REQUIRE(rig.ask("r" + ModelledNexStar::pair_of(rig.ra_hours() * 15.0, 40.0)) == "#");
    CHECK(rig.ask("t") == std::string("\x03#"));
    rig.advance(seconds(600));
    const double drifted = 6.0 + 600.0 * 360.98564736629 / 86400.0 / 15.0;  // 600 s of sidereal time east
    CHECK(rig.ra_hours() == Catch::Approx(drifted).margin(1e-3));
    rig.ask(std::string("T") + '\x03');
    const double held = rig.ra_hours();
    rig.advance(seconds(600));
    CHECK(rig.ra_hours() == Catch::Approx(held).margin(1e-4));  // the T write resumed tracking
}

TEST_CASE("FakeCelestronHandset ConformU mode: an AUX guide pulse moves its axis for its duration and then stops",
          "[celestron][fake][mount-model][unit]") {
    ModelledNexStar rig;
    rig.ask("s" + ModelledNexStar::pair_of(90.0, 40.0));
    rig.ask(std::string("T") + '\x03');
    REQUIRE(rig.ask("p") == "W#");  // pierEast: the hour angle is positive
    // MTR_AUX_GUIDE on Dec at +100% of sidereal for 200 cs: south on a west-pier ('W') mount.
    REQUIRE(rig.ask(std::string("P\x03\x11\x26\x64\xC8\0\0", 8)) == "#");
    rig.advance(seconds(1));
    const double after_one = rig.dec_degrees();
    CHECK(after_one < 40.0 - 0.9 * 360.98564736629 / 86400.0);
    rig.advance(seconds(5));
    const double after_pulse = rig.dec_degrees();
    CHECK(after_pulse == Catch::Approx(40.0 - 2.0 * 360.98564736629 / 86400.0).margin(1e-4));  // 2 s, then held
    rig.advance(seconds(5));
    CHECK(rig.dec_degrees() == Catch::Approx(after_pulse).margin(1e-6));
}

TEST_CASE("FakeCelestronHandset ConformU mode: a variable-rate and a fixed-rate move run their axis",
          "[celestron][fake][mount-model][unit]") {
    ModelledNexStar rig;
    rig.ask("s" + ModelledNexStar::pair_of(90.0, 40.0));
    rig.ask(std::string("T") + '\x03');
    constexpr double kSiderealDegPerSec = 360.98564736629 / 86400.0;
    // Variable rate on Dec at 600"/s (scaled by 4: 2400 = 0x0960), positive (code 6).
    REQUIRE(rig.ask(std::string("P\x03\x11\x06\x09\x60\0\0", 8)) == "#");
    rig.advance(seconds(10));
    CHECK(rig.dec_degrees() == Catch::Approx(40.0 + 600.0 * 10.0 / 3600.0).margin(1e-2));
    REQUIRE(rig.ask(std::string("P\x03\x11\x06\0\0\0\0", 8)) == "#");  // rate 0: the stop
    const double after_variable = rig.dec_degrees();
    rig.advance(seconds(10));
    CHECK(rig.dec_degrees() == Catch::Approx(after_variable).margin(1e-6));

    // Fixed rate 3 (8x sidereal) on Dec, negative (code 37).
    REQUIRE(rig.ask(std::string("P\x02\x11\x25\x03\0\0\0", 8)) == "#");
    rig.advance(seconds(10));
    CHECK(rig.dec_degrees() == Catch::Approx(after_variable - 8.0 * kSiderealDegPerSec * 10.0).margin(1e-3));
    REQUIRE(rig.ask(std::string("P\x02\x11\x24\0\0\0\0", 8)) == "#");
    const double after_fixed = rig.dec_degrees();
    rig.advance(seconds(10));
    CHECK(rig.dec_degrees() == Catch::Approx(after_fixed).margin(1e-6));
}

// ConformU "Parked:Tracking = true didn't raise an error when Parked as required" (fake ConformU run of #2692, the
// NexStar row): the driver over the ConformU-mode handset, the way fake_conformu_server builds it, with the task clock
// and the model's clock stepped by the case (decision 0005 rule 2). It was [!shouldfail] until #2692 added the
// parked check to set_tracking().
// ITelescopeV4 (ConformU Parked:Tracking = true): Tracking = true while AtPark is InvalidWhileParked, as Bisque refuses
// it (#2807); Tracking = false stays allowed (#2692).
TEST_CASE("Celestron Telescope Driver - enabling Tracking while parked is refused with InvalidWhileParked",
          "[celestron][telescope][fake][mount-model][unit]") {
    ModelledNexStar rig;
    // Park compares the handset's reported pier side to the driver's current sidereal time. Model the same epoch and
    // choose a saved position well clear of the meridian, so the parked-state test works at every time of day.
    *rig.now = std::chrono::system_clock::now();
    const double park_ra = std::fmod(rig.handset.motion()->lst_hours() + 18.0, 24.0);
    REQUIRE(rig.ask("s" + ModelledNexStar::pair_of(park_ra * 15.0, -45.0)) == "#");
    alpacacore::test::FakeMountServer server(rig.handset.responder());
    REQUIRE(server.ok());
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, conn, -33.856784, 151.215297, 42.0, /*sync_time_on_connect=*/true,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, rig.task_clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    driver->park();
    // The park GOTO takes modelled time and the driver polls it on the task clock: step both a second at a time.
    for (int second = 0; second < 600 && !driver->get_at_park(); ++second) {
        if (!rig.task_clock.wait_for_waiters(2, std::chrono::seconds(5))) break;  // the status poll and the park body
        rig.advance(std::chrono::seconds(1));
        rig.task_clock.advance(std::chrono::seconds(1));
        REQUIRE(rig.task_clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
    REQUIRE(driver->get_at_park());
    const int t_writes = rig.handset.t_count.load();
    require_alpaca_error([&] { driver->set_tracking(true); }, alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(rig.handset.t_count.load() == t_writes);  // refused before the T write
    driver->set_tracking(false);
    CHECK_FALSE(driver->get_tracking());
}

// #3109: Park stops tracking, then reads the landing with mutex_ free before it publishes AtPark. A Tracking = true
// that passes the parked check in that gap (parking_ is allowed) sends its T write after Park's T 0, so the mount
// tracks while AtPark is true. The position hold armed at Park's T write keeps that gap open in real time.
TEST_CASE("Celestron Telescope Driver - Tracking enabled while Park reads its landing leaves tracking off at AtPark",
          "[celestron][telescope][fake][mount-model][unit]") {
    ModelledNexStar rig;
    *rig.now = std::chrono::system_clock::now();
    const double park_ra = std::fmod(rig.handset.motion()->lst_hours() + 18.0, 24.0);
    REQUIRE(rig.ask("s" + ModelledNexStar::pair_of(park_ra * 15.0, -45.0)) == "#");
    alpacacore::test::FakeMountServer server(rig.handset.responder());
    REQUIRE(server.ok());
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, conn, -33.856784, 151.215297, 42.0, /*sync_time_on_connect=*/true,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, rig.task_clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    if (driver->get_at_park()) driver->unpark();
    driver->set_tracking(true);
    rig.handset.e_hold_after_tracking_ms.store(2000);  // Park's T 0 arms it; the landing read after it is held
    driver->park();
    // A watcher, not the stepping loop: a getter in that loop can wait for the held exchange.
    std::atomic<bool> enabled_in_hold{false};
    std::atomic<int> enable_code{-2};
    std::future<void> enable = std::async(std::launch::async, [&] {
        const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(60);
        while (rig.handset.e_hold_entered.load() == 0) {
            if (std::chrono::steady_clock::now() > give_up) return;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        enabled_in_hold.store(true);
        enable_code.store(alpacacore::test::worker_code_of([&] { driver->set_tracking(true); }));
    });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (!driver->get_at_park() && std::chrono::steady_clock::now() < deadline) {
        if (!rig.task_clock.wait_for_waiters(2, std::chrono::milliseconds(20))) continue;
        rig.advance(std::chrono::seconds(1));
        rig.task_clock.advance(std::chrono::seconds(1));
        REQUIRE(rig.task_clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
    REQUIRE_NOTHROW(enable.get());
    REQUIRE(enabled_in_hold.load());  // the hold was reached, so Tracking = true ran inside Park's landing reads
    // It ran after Park's tracking stop, so it is refused rather than sent after that stop.
    CHECK(enable_code.load() == static_cast<int>(alpacacore::AlpacaError::InvalidWhileParked));
    REQUIRE(driver->get_at_park());
    CHECK(rig.ask("t") == std::string("\x00#", 2));  // the handset is not tracking
    CHECK_FALSE(driver->get_tracking());
    driver->set_tracking(false);  // Tracking = false stays legal while parked
    CHECK(rig.ask("t") == std::string("\x00#", 2));
}

// #3109, the issue's own window: an equatorial Tracking = true with no cached site reads the site with mutex_ free.
// Its site read waits behind Park's held landing read, and is held itself while Park publishes AtPark, so the write
// that follows comes after AtPark. It must be refused and the handset must stay at tracking mode 0.
TEST_CASE("Celestron Telescope Driver - Tracking enabled with an uncached site while Park completes stays off",
          "[celestron][telescope][fake][mount-model][unit]") {
    ModelledNexStar rig;
    *rig.now = std::chrono::system_clock::now();
    const double park_ra = std::fmod(rig.handset.motion()->lst_hours() + 18.0, 24.0);
    REQUIRE(rig.ask("s" + ModelledNexStar::pair_of(park_ra * 15.0, -45.0)) == "#");
    rig.handset.w_unanswered.store(true);  // the connect's site read fails: the site stays uncached
    alpacacore::test::FakeMountServer server(rig.handset.responder());
    REQUIRE(server.ok());
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    // The connect's unanswered site read waits out the reply timeout: 3 s instead of the 5 s default, still well
    // above the 2 s and 1 s holds below, which must be answered (#3274).
    conn.response_timeout_ms = 3000;
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, conn, std::nullopt, std::nullopt, 42.0, /*sync_time_on_connect=*/true,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, rig.task_clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(30)));
    if (driver->get_at_park()) driver->unpark();
    rig.handset.w_unanswered.store(false);
    rig.handset.w_hold_ms.store(1000);                 // held after Park's landing read, while Park publishes AtPark
    rig.handset.e_hold_after_tracking_ms.store(2000);  // Park's T 0 arms it; the landing read after it is held
    driver->park();
    std::atomic<bool> enabled_in_hold{false};
    std::atomic<int> enable_code{-2};
    std::future<void> enable = std::async(std::launch::async, [&] {
        const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(60);
        while (rig.handset.e_hold_entered.load() == 0) {
            if (std::chrono::steady_clock::now() > give_up) return;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        enabled_in_hold.store(true);
        enable_code.store(alpacacore::test::worker_code_of([&] { driver->set_tracking(true); }));
    });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (!driver->get_at_park() && std::chrono::steady_clock::now() < deadline) {
        if (!rig.task_clock.wait_for_waiters(2, std::chrono::milliseconds(20))) continue;
        rig.advance(std::chrono::seconds(1));
        rig.task_clock.advance(std::chrono::seconds(1));
        REQUIRE(rig.task_clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
    REQUIRE_NOTHROW(enable.get());
    REQUIRE(enabled_in_hold.load());
    REQUIRE(rig.handset.w_hold_entered.load() != 0);  // Tracking = true read the uncached site inside the window
    CHECK(enable_code.load() == static_cast<int>(alpacacore::AlpacaError::InvalidWhileParked));
    REQUIRE(driver->get_at_park());
    CHECK(rig.ask("t") == std::string("\x00#", 2));
    CHECK_FALSE(driver->get_tracking());
}

// Decision 0022 rule 3: landing detection polls the device and never reads a hold window. The blocking
// SlewToCoordinates waited out the 8 s Slewing hold before it asked the hand controller, so a short GOTO landed at
// once and the RA motor stood still (CGX-L fw 7.18 stops it after a GOTO until the T write) for the rest of the hold:
// on the fake ConformU row the mount drifted about 110" east of every short slew's target (#2692).
TEST_CASE("Celestron Telescope Driver - a short blocking slew lands and restores tracking before the 8 s hold ends",
          "[celestron][telescope][fake][mount-model][unit]") {
    ModelledNexStar rig;
    // The driver reads the sidereal time from the host clock, and the forced flip it refuses (#2767) follows from that
    // hour angle and the pier side the model reports from its own. The model's clock starts at the host's so the two
    // agree; on the rig's fixed 2026-01-01 clock the case wanted the flip for part of every day.
    *rig.now = std::chrono::system_clock::now();
    alpacacore::test::FakeMountServer server(rig.handset.responder());
    REQUIRE(server.ok());
    alpacacore::vendor::celestron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::celestron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, conn, -33.856784, 151.215297, 42.0, /*sync_time_on_connect=*/true,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, rig.task_clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    if (driver->get_at_park()) driver->unpark();
    driver->set_tracking(true);
    // Runs a blocking slew on its own thread and steps the model and task clocks 250 ms at a time, each step only
    // while that thread waits on the task clock, until it returns; gives the modelled time it took.
    const auto timed_slew = [&](double ra, double dec) {
        std::atomic<bool> finished{false};
        std::exception_ptr error;
        std::thread slew([&] {
            try {
                driver->slew_to_coordinates(ra, dec);
            } catch (...) {
                error = std::current_exception();
            }
            finished.store(true);
        });
        auto elapsed = std::chrono::milliseconds(0);
        while (!finished.load() && elapsed < std::chrono::seconds(120)) {
            if (!rig.task_clock.wait_for_waiter_thread(slew.get_id(), std::chrono::seconds(5))) {
                break;  // returned meanwhile, or stuck off the task clock (checked below)
            }
            *rig.now += std::chrono::milliseconds(250);
            rig.task_clock.advance(std::chrono::milliseconds(250));
            elapsed += std::chrono::milliseconds(250);
            REQUIRE(rig.task_clock.wait_for_woken_settled(std::chrono::seconds(5)));
        }
        const bool returned = finished.load();
        if (!returned) {
            (void)rig.task_clock.drain_until([&] { return finished.load(); }, std::chrono::seconds(1),
                                             std::chrono::seconds(30));
        }
        slew.join();
        REQUIRE(returned);
        if (error) std::rethrow_exception(error);
        return elapsed;
    };
    const double lst = rig.handset.motion()->lst_hours();
    const double ra = std::fmod(lst + 23.0, 24.0);  // an hour west of the meridian
    (void)timed_slew(ra, -30.0);                    // a long slew off the pole first

    const auto short_slew = timed_slew(std::fmod(ra + 23.9, 24.0), -31.0);  // 1.5 degrees: under half a second
    CHECK(short_slew < std::chrono::seconds(4));
    CHECK(rig.handset.motion()->tracking());  // the T write after the landing came
}

// #2858: a read sent through CommandBlind or CommandBool is answered on its own exchange, so a reply that comes after
// the 40 ms blind drain never answers the next command.
TEST_CASE("Celestron raw commands - CommandBlind of a read waits for its reply (#2858)",
          "[celestron][telescope][unit][fake][goto-safety]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    rig.st->w_delay_ms = 400;
    const int w_before = rig.st->w_count.load();
    CHECK(driver.command_blind("w", true).empty());
    CHECK(rig.st->w_count.load() == w_before + 1);
    CHECK(driver.command_string("e", true) == "12AB0500,20000500");
}

TEST_CASE("Celestron raw commands - CommandBool with raw=false returns the reply (#2858)",
          "[celestron][telescope][unit][fake][goto-safety]") {
    SerialLinkRig rig;
    auto& driver = *rig.driver;
    rig.connect();
    CHECK_FALSE(driver.command_bool("L", false));  // "0#": no GOTO
    CHECK_FALSE(driver.command_bool("L", true));
}

// ── Issue #2819: the read-only motionsafety Action ───────────────────────────────────────────────────────────
//
// Ara and the guider run automated polar alignment only on a driver that lists motionsafety. The reply comes from
// state the driver already holds, so the mount sees nothing: its command ledger is the same before and after.
TEST_CASE("Celestron NexStar motionsafety reports its v1 payload and sends nothing",
          "[celestron][telescope][snapshot][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the poll is parked: only the case talks
    const auto actions = driver->get_supported_actions();
    CHECK(std::find(actions.begin(), actions.end(), "motionsafety") != actions.end());
    CHECK(driver->can_action("MotionSafety"));  // action names are case-insensitive
    const auto sent = st->transactions.load();
    const std::string expected =
        "{\"version\":1,\"refusal_reaim\":false,\"raw_motion_filter\":true,\"pier_side_source\":\"ha_model\","
        "\"driver_limits\":false}";
    CHECK(driver->action("motionsafety", "") == expected);
    CHECK(driver->action("MotionSafety", "") == expected);
    CHECK(st->transactions.load() == sent);
    driver->set_connected(false);
    CHECK_FALSE(driver->can_action("motionsafety"));
    alpacacore::test::require_alpaca_error([&] { (void)driver->action("motionsafety", ""); },
                                           alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Celestron NexStar motionsafety reports no raw motion filter while raw motion commands are allowed",
          "[celestron][telescope][snapshot][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<SnapshotMount>();
    alpacacore::test::FakeMountServer server([st](const std::string& c) { return snapshot_reply(*st, c); });
    REQUIRE(server.ok());
    auto driver = snapshot_driver(server, clock);
    REQUIRE(driver->get_connected());
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the poll is parked: only the case talks
    driver->set_allow_raw_motion_commands(true);
    const auto sent = st->transactions.load();
    CHECK(driver->action("motionsafety", "") ==
          "{\"version\":1,\"refusal_reaim\":false,\"raw_motion_filter\":false,\"pier_side_source\":\"ha_model\","
          "\"driver_limits\":false}");
    CHECK(st->transactions.load() == sent);
    driver->set_connected(false);
}

// ---- The NexStar wrapper and the serial scan on their own seams (#2881) ----

namespace {

// A NexStar hand controller for the scan's probe: `K` is echoed when @p echo, `V` gets @p version (empty: no
// answer). @p stall_after_echo suspends the tty's output once it has echoed, so the probe's `V` write times out.
class ProbeHandset {
public:
    explicit ProbeHandset(std::string version = std::string{'\x05', '\x10', '#'}, bool echo = true,
                          bool stall_after_echo = false)
        : version_(std::move(version)),
          echo_(echo),
          stall_after_echo_(stall_after_echo),
          device_([this](const std::string& chunk) { return answer(chunk); }, "Celestron probe handset") {}
    ~ProbeHandset() { resume(); }
    ProbeHandset(const ProbeHandset&) = delete;
    ProbeHandset& operator=(const ProbeHandset&) = delete;

    std::string slave_path() const { return device_.slave_path(); }
    std::string received() const { return device_.received(); }
    // A tty whose output is suspended (tcflow TCOOFF) takes no write: a write times out with the link still open.
    void stall() { (void)::tcflow(device_.keepalive_fd(), TCOOFF); }
    void resume() { (void)::tcflow(device_.keepalive_fd(), TCOON); }

private:
    std::string answer(const std::string& chunk) {
        if (chunk.size() >= 2 && chunk[0] == 'K') {
            if (stall_after_echo_) stall();
            return echo_ ? std::string(1, chunk[1]) + "#" : std::string("x#");
        }
        if (chunk == "V") return version_;
        return "";
    }

    const std::string version_;
    const bool echo_;
    const bool stall_after_echo_;
    alpacacore::test::PtyResponder device_;
};

// A NexStar wrapper connected to a pty that answers every chunk with the reply set last.
class NexStarWire {
public:
    explicit NexStarWire(int baud_rate = 9600)
        : device_([this](const std::string& chunk) { return answer(chunk); }, "Celestron NexStar wire") {
        wrapper.disconnect();
        cel::ConnectionInfo info;
        info.type = cel::ConnectionType::Serial;
        info.port_path = device_.slave_path();
        info.baud_rate = baud_rate;
        info.response_timeout_ms = 500;
        REQUIRE(wrapper.connect(info));
    }
    ~NexStarWire() {
        (void)::tcflow(device_.keepalive_fd(), TCOON);
        wrapper.disconnect();
    }
    NexStarWire(const NexStarWire&) = delete;
    NexStarWire& operator=(const NexStarWire&) = delete;

    void reply(std::string bytes) {
        std::lock_guard<std::mutex> lock(mutex_);
        reply_ = std::move(bytes);
    }
    std::string received() const { return device_.received(); }
    int keepalive_fd() const { return device_.keepalive_fd(); }

    cel::CelestronProtocolWrapper wrapper;

private:
    std::string answer(const std::string&) {
        std::lock_guard<std::mutex> lock(mutex_);
        return reply_;
    }

    std::mutex mutex_;
    std::string reply_ = "#";
    alpacacore::test::PtyResponder device_;
};

std::string pass_through(int length, int device, int command, int a = 0, int b = 0, int c = 0, int reply = 0) {
    return std::string{'P',
                       static_cast<char>(length),
                       static_cast<char>(device),
                       static_cast<char>(command),
                       static_cast<char>(a),
                       static_cast<char>(b),
                       static_cast<char>(c),
                       static_cast<char>(reply)};
}

}  // namespace

TEST_CASE("Celestron scan - by-id and raw nodes in order with held ports listed or skipped and the rest refused",
          "[celestron][telescope][unit][fake][scan]") {
    alpacacore::test::FakeUsbSerialTree tree;
    ProbeHandset found_by_id;                                  // by-id, and again as a raw node (probed once)
    ProbeHandset found_raw(std::string{'\x04', '\x21', '#'});  // a raw node with a Prolific descriptor only
    ProbeHandset no_version(std::string{});                    // echoes, never answers V
    ProbeHandset wrong_echo(std::string{'\x05', '\x10', '#'}, false);
    ProbeHandset sibling;        // the connected Celestron mount holds it
    ProbeHandset other;          // another kind of device holds it
    ProbeHandset stalled;        // its output is suspended: the probe's K write times out
    ProbeHandset not_candidate;  // a raw node with no USB descriptor
    ProbeHandset ftdi_named;     // a by-id name no Celestron cable has
    // Its output is suspended once it has echoed: the probe's V write times out.
    ProbeHandset stalled_after_echo(std::string{'\x05', '\x10', '#'}, true, true);
    stalled.stall();

    tree.add_by_id_link("usb-Prolific_A-if00-port0", found_by_id.slave_path());
    tree.add_by_id_link("usb-Prolific_Alias-if00-port0", found_by_id.slave_path());
    tree.add_by_id_link("usb-Prolific_B-if00-port0", (tree.dev() / "gone").string());
    tree.add_by_id_link("usb-Prolific_C-if00-port0", tree.add_port("notatty", "067b", "Prolific", "USB-Serial"));
    tree.add_by_id_link("usb-Prolific_D-if00-port0", no_version.slave_path());
    tree.add_by_id_link("usb-Prolific_E-if00-port0", wrong_echo.slave_path());
    tree.add_by_id_link("usb-Prolific_F-if00-port0", sibling.slave_path());
    tree.add_by_id_link("usb-Prolific_G-if00-port0", other.slave_path());
    tree.add_by_id_link("usb-Prolific_H-if00-port0", stalled.slave_path());
    tree.add_by_id_link("usb-Prolific_I-if00-port0", stalled_after_echo.slave_path());
    tree.add_by_id_link("usb-1a86_USB2.0-Ser_-if00-port0", ftdi_named.slave_path());
    tree.add_linked_port("ttyUSB0", found_by_id.slave_path(), "067b", "Prolific", "USB-Serial Controller");
    tree.add_linked_port("ttyACM12", found_raw.slave_path(), "067b", "Prolific", "USB-Serial Controller");
    std::filesystem::create_symlink(not_candidate.slave_path(), tree.dev() / "ttyUSB2");

    cel::CelestronProtocolWrapper holder;
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Serial;
    info.port_path = sibling.slave_path();
    REQUIRE(holder.connect(info));
    auto claim = alpacacore::util::SerialPortClaim::acquire(other.slave_path(), alpacacore::util::SerialClaimKind::Link,
                                                            "Other device");
    REQUIRE(claim.held());

    const auto ports = cel::enumerate_celestron_ports(tree.roots());
    holder.disconnect();

    REQUIRE(ports.size() == 4);
    CHECK(ports[0].port_path == found_by_id.slave_path());
    CHECK(ports[0].device_id == "usb-Prolific_A-if00-port0");
    CHECK(ports[0].firmware_version == "5.16");
    CHECK(ports[1].port_path == no_version.slave_path());
    CHECK(ports[1].firmware_version == "unknown");  // an echo with no version is still a NexStar
    CHECK(ports[2].port_path == sibling.slave_path());
    CHECK(ports[2].firmware_version.empty());  // listed at its place, never probed
    CHECK(ports[3].port_path == found_raw.slave_path());
    CHECK(ports[3].device_id.empty());
    CHECK(ports[3].firmware_version == "4.33");
    CHECK(found_by_id.received() == std::string("K\x42V"));  // its raw node was not probed again
    CHECK(wrong_echo.received() == "K\x42");                 // no V after a wrong echo
    CHECK(sibling.received().empty());
    CHECK(other.received().empty());
    CHECK(stalled_after_echo.received() == "K\x42");  // the V write never went out
    CHECK(not_candidate.received().empty());
    CHECK(ftdi_named.received().empty());
}

TEST_CASE("Celestron scan - a firmware byte that reads as the terminator is still the version",
          "[celestron][telescope][unit][fake][scan]") {
    alpacacore::test::FakeUsbSerialTree tree;
    ProbeHandset handset(std::string{'\x05', '#', '#'});  // HC firmware 5.35: the minor byte is 0x23, '#'
    tree.add_by_id_link("usb-Prolific_A-if00-port0", handset.slave_path());

    const auto ports = cel::enumerate_celestron_ports(tree.roots());

    REQUIRE(ports.size() == 1);
    CHECK(ports[0].firmware_version == "5.35");
}

TEST_CASE("Celestron auto-detect - resolves the mount at its index and refuses none and an index past the scan",
          "[celestron][telescope][unit][fake][scan]") {
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::ScopedSerialScan scan(cel::set_celestron_scan_for_testing,
                                            [roots = tree.roots()] { return cel::enumerate_celestron_ports(roots); });
    try {
        (void)cel::resolve_celestron_serial_auto(0);
        FAIL("an empty scan resolved a mount");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()) == alpacacore::util::serial_auto_detect_failed_message("Celestron NexStar mount"));
    }

    ProbeHandset handset;
    tree.add_by_id_link("usb-Prolific_A-if00-port0", handset.slave_path());
    try {
        (void)cel::resolve_celestron_serial_auto(1);
        FAIL("an index past the scan resolved a mount");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()) == "Mount index 1 out of range (found 1 mount(s))");
    }

    const auto conn = cel::resolve_celestron_serial_auto(0);
    CHECK(conn.type == cel::ConnectionType::Serial);
    CHECK(conn.port_path == handset.slave_path());
}

TEST_CASE("Celestron auto factory - Connect scans for the configured NexStar index", "[celestron][telescope][scan]") {
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::ScopedSerialScan scan(cel::set_celestron_scan_for_testing,
                                            [roots = tree.roots()] { return cel::enumerate_celestron_ports(roots); });
    ProbeHandset handset;
    tree.add_by_id_link("usb-Prolific_A-if00-port0", handset.slave_path());

    auto driver = cel::create_celestron_telescope_auto(0, 1);
    CHECK(handset.received().empty());
    std::string message;
    REQUIRE(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) ==
            alpacacore::AlpacaError::DriverException);
    CHECK(message.find("Mount index 1 out of range (found 1 mount(s))") != std::string::npos);
    CHECK(handset.received() == "KBV");
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("Celestron NexStar wrapper - connect refuses an empty port or host and a second connect",
          "[celestron][telescope][protocol][unit]") {
    cel::CelestronProtocolWrapper wrapper;
    cel::ConnectionInfo serial;
    serial.type = cel::ConnectionType::Serial;
    CHECK_FALSE(wrapper.connect(serial));
    cel::ConnectionInfo network;
    network.type = cel::ConnectionType::Network;
    CHECK_FALSE(wrapper.connect(network));
    CHECK_FALSE(wrapper.is_connected());

    NexStarWire wire;
    cel::ConnectionInfo again;
    again.type = cel::ConnectionType::Serial;
    again.port_path = "/dev/null";
    try {
        (void)wire.wrapper.connect(again);
        FAIL("a second connect took the connected wrapper");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()).find("Only one Celestron mount per bridge") != std::string::npos);
    }
    CHECK(wire.wrapper.is_connected());
}

TEST_CASE("Celestron NexStar wrapper - an axis out of range is refused before anything is sent",
          "[celestron][telescope][protocol][unit]") {
    NexStarWire wire;
    auto& w = wire.wrapper;
    const std::vector<std::function<void()>> calls = {
        [&] { w.level_start(2); },
        [&] { (void)w.is_level_done(-1); },
        [&] { w.pulse_guide_axis(2, 50, 10); },
        [&] { w.set_autoguide_rate(-1, 50.0); },
        [&] { (void)w.is_slew_done(2); },
        [&] { (void)w.get_mc_position(-1); },
        [&] { w.mc_goto_fast(2, 0x400000); },
        [&] { w.mc_set_position(-1, 0x400000); },
        [&] { w.move_axis_fixed_rate(2, 3); },
        [&] { w.move_axis_variable_rate(-1, 0.5); },
    };
    for (std::size_t i = 0; i < calls.size(); ++i) {
        INFO("call " << i);
        CHECK_THROWS_AS(calls[i](), alpacacore::AlpacaException);
    }
    CHECK(wire.received().empty());
}

TEST_CASE("Celestron NexStar wrapper - a tracking mode out of range is clamped to Off or EQ South",
          "[celestron][telescope][protocol][unit]") {
    NexStarWire wire;
    wire.wrapper.set_tracking_mode(-1);
    wire.wrapper.set_tracking_mode(7);
    CHECK(wire.received() == std::string("T\x00T\x03", 4));
}

TEST_CASE("Celestron NexStar wrapper - an empty L reply fails and cancel_goto sends M",
          "[celestron][telescope][protocol][unit]") {
    NexStarWire wire;
    try {
        (void)wire.wrapper.is_goto_in_progress();
        FAIL("an empty L reply read as a GOTO state");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(e.what()) == "Slew completion query (L) returned no response");
    }
    wire.wrapper.cancel_goto();
    CHECK(wire.received() == "LM");
}

TEST_CASE("Celestron NexStar wrapper - a motor controller position is its three reply bytes",
          "[celestron][telescope][protocol][unit]") {
    NexStarWire wire;
    wire.reply(std::string{'\x12', '\x34', '\x56', '#'});
    CHECK(wire.wrapper.get_mc_position(1) == 0x123456U);
    CHECK(wire.received() == pass_through(1, 0x11, 0x01, 0, 0, 0, 3));
}

TEST_CASE("Celestron NexStar wrapper - a negative fixed rate and variable rates past either bound",
          "[celestron][telescope][protocol][unit]") {
    NexStarWire wire;
    wire.wrapper.move_axis_fixed_rate(0, -4);
    CHECK(wire.received() == pass_through(2, 16, 37, 4));

    wire.wrapper.move_axis_variable_rate(0, 2e-6);  // 0.03 quarter-arcsec/s rounds to 0, sent as 1
    CHECK(wire.received().substr(8) == pass_through(3, 16, 6, 0, 1));
    wire.wrapper.move_axis_variable_rate(1, -100.0);  // 1,440,000 quarter-arcsec/s, sent as 65535
    CHECK(wire.received().substr(16) == pass_through(3, 17, 7, 0xFF, 0xFF));
}

TEST_CASE("Celestron NexStar wrapper - RA/Dec and Alt/Az replies that never parse fail after two reads",
          "[celestron][telescope][protocol][unit]") {
    NexStarWire wire;
    wire.reply("garbage#");
    CHECK_THROWS_WITH(wire.wrapper.get_ra_dec_raw(true), "Invalid Celestron RA/Dec response");
    CHECK_THROWS_WITH(wire.wrapper.get_alt_az_raw(false), "Invalid Celestron Alt/Az response");
    CHECK(wire.received() == "eeZZ");
}

TEST_CASE("Celestron NexStar wrapper - alignment distinguishes both encodings of true and false from an unknown byte",
          "[celestron][telescope][protocol][unit]") {
    NexStarWire wire;
    for (char yes : {char{1}, '1'}) {
        wire.reply(std::string{yes, '#'});
        CHECK(wire.wrapper.is_aligned());
    }
    for (char no : {char{0}, '0'}) {
        wire.reply(std::string{no, '#'});
        CHECK_FALSE(wire.wrapper.is_aligned());
    }
    wire.reply("?#");
    CHECK_THROWS_WITH(wire.wrapper.is_aligned(), "unexpected reply byte 0x3F to J");
    CHECK(wire.received() == "JJJJJ");
}

TEST_CASE("Celestron NexStar wrapper - a zone west of UTC is the 256-zone byte both ways",
          "[celestron][telescope][protocol][unit]") {
    NexStarWire wire;
    wire.reply(std::string{12, 30, 0, 6, 15, 25, static_cast<char>(251), 1, '#'});
    const cel::TimeInfo read = wire.wrapper.get_time();
    CHECK(read.timezone_offset_minutes == -300);
    CHECK(read.dst_enabled);

    wire.reply("#");
    cel::TimeInfo info;
    info.hour = 1;
    info.timezone_offset_minutes = -120;
    wire.wrapper.set_time(info);
    CHECK(wire.received().substr(1) == std::string{'H', 1, 0, 0, 1, 1, 0, static_cast<char>(254), 0});
}

TEST_CASE("Celestron NexStar wrapper - a set_time_if whose check declines sends nothing",
          "[celestron][telescope][protocol][unit]") {
    NexStarWire wire;
    CHECK_FALSE(wire.wrapper.set_time_if([] { return std::optional<cel::TimeInfo>{}; }));
    CHECK(wire.received().empty());
}

TEST_CASE("Celestron NexStar wrapper - the configured baud rate sets the line speed",
          "[celestron][telescope][protocol][unit]") {
    const std::vector<std::pair<int, speed_t>> rates = {
        {19200, B19200}, {38400, B38400}, {57600, B57600}, {115200, B115200}, {4800, B9600}};
    for (const auto& [baud, speed] : rates) {
        INFO("baud " << baud);
        NexStarWire wire(baud);
        struct termios tty {};
        REQUIRE(::tcgetattr(wire.keepalive_fd(), &tty) == 0);
        CHECK(::cfgetospeed(&tty) == speed);
    }
}

TEST_CASE("Celestron NexStar wrapper - a reply that runs past the length cap fails",
          "[celestron][telescope][protocol][unit]") {
    // The pty fake bounds each write to 250 ms and can truncate a large reply under load.
    // A loopback handset can queue the entire unterminated frame for the shared NexStar parser.
    alpacacore::test::FakeMountServer server([](const std::string&) { return std::string(70000, 'x'); });
    REQUIRE(server.ok());
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = server.port();
    info.response_timeout_ms = 5000;
    cel::CelestronProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(info));
    CHECK_THROWS_WITH(wrapper.is_goto_in_progress(), "Celestron response too long");
    CHECK(wrapper.is_connected());
    wrapper.disconnect();
}

TEST_CASE("Celestron NexStar wrapper - a write that times out fails its exchange and keeps the link",
          "[celestron][telescope][protocol][unit]") {
    NexStarWire wire;
    (void)::tcflow(wire.keepalive_fd(), TCOOFF);
    CHECK_THROWS_WITH(wire.wrapper.is_goto_in_progress(), "Failed to send command to Celestron mount");
    CHECK_THROWS_WITH(wire.wrapper.send_command_blind("M"), "Failed to send command to Celestron mount");
    CHECK(wire.wrapper.is_connected());
    CHECK(wire.wrapper.link_alive());
    (void)::tcflow(wire.keepalive_fd(), TCOON);
    wire.reply("0#");
    CHECK_FALSE(wire.wrapper.is_goto_in_progress());
    CHECK(wire.received() == "L");

    wire.wrapper.disconnect();
    CHECK_THROWS_WITH(wire.wrapper.send_command_blind("M"), "Not connected to Celestron mount");
}

namespace {

// A NexStar driver over the scripted FakeCelestronHandset (a CGX-L-class GEM, model 24, HC 5.35) on a fake task
// clock nobody advances, so after the connect the status poll stays parked and only the case talks to the mount.
// @p bus_filter returns true for a chunk the mount leaves unanswered. A case whose filter leaves a read to its timeout
// may pass a shorter @p response_timeout_ms, so each unanswered exchange costs less.
struct HandsetRig {
    explicit HandsetRig(std::function<bool(const std::string&)> bus_filter = {}, int response_timeout_ms = 1000)
        : st(std::make_shared<alpacacore::test::FakeCelestronHandset>(
              clock, alpacacore::test::CelestronTracking::EqNorth, "12AB0500,20000500#")),
          server([this, filter = std::move(bus_filter)](const std::string& chunk) {
              if (filter && filter(chunk)) return std::string();
              return st->responder()(chunk);
          }) {
        REQUIRE(server.ok());
        cel::ConnectionInfo info;
        info.type = cel::ConnectionType::Network;
        info.host = "127.0.0.1";
        info.tcp_port = server.port();
        info.response_timeout_ms = response_timeout_ms;
        driver = cel::create_celestron_telescope_with_site(0, info, std::nullopt, std::nullopt, std::nullopt,
                                                           std::nullopt, cel::CelestronAlignmentSetting::Auto, clock);
    }
    ~HandsetRig() {
        if (driver && driver->get_connected()) CHECK_NOTHROW(driver->set_connected(false));
    }
    HandsetRig(const HandsetRig&) = delete;
    HandsetRig& operator=(const HandsetRig&) = delete;

    void connect() {
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the poll is parked
    }

    alpacacore::test::FakeTaskClock clock;
    std::shared_ptr<alpacacore::test::FakeCelestronHandset> st;
    alpacacore::test::FakeMountServer server;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
};

}  // namespace

// #1298: the LST helper cut UTC to whole seconds.
TEST_CASE("Celestron Telescope Driver - SiderealTime follows the clock to under a second",
          "[celestron][telescope][unit]") {
    HandsetRig rig;
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = rig.server.port();
    const auto driver = cel::create_celestron_telescope(0, info);  // the check measures real time
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    alpacacore::test::check_sidereal_time_follows_the_clock(*driver);
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar telescope - rates, pier side and Alt/Az members it does not offer refuse while connected",
          "[celestron][telescope][unit][fake]") {
    HandsetRig rig;
    rig.connect();
    auto& d = *rig.driver;
    require_alpaca_error([&] { d.set_declination_rate(0.0); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { d.set_right_ascension_rate(0.0); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { d.set_side_of_pier(0); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { d.set_tracking_rate(0); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { d.slew_to_alt_az_async(45.0, 90.0); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { d.sync_to_alt_az(45.0, 90.0); }, alpacacore::AlpacaError::MethodNotImplemented);
}

namespace {

// Fails every motor frame ('P') at send() with an errno that keeps the link up.
class FailedMotorSend {
public:
    FailedMotorSend() : previous_(alpacacore::util::send_syscall_for_testing().exchange(send)) {}
    ~FailedMotorSend() { alpacacore::util::send_syscall_for_testing().store(previous_); }
    FailedMotorSend(const FailedMotorSend&) = delete;
    FailedMotorSend& operator=(const FailedMotorSend&) = delete;

private:
    static ssize_t send(int fd, const void* data, std::size_t size, int flags) {
        if (size > 0 && *static_cast<const char*>(data) == 'P') {
            errno = ENOBUFS;
            return -1;
        }
        return ::send(fd, data, size, flags);
    }
    alpacacore::util::SendFn previous_;
};

}  // namespace

// The link is up and the stop did not go out, so the axis still turns when the Disconnect closes the link.
TEST_CASE(
    "Celestron NexStar telescope - a Disconnect that cannot send the MoveAxis stop owes it to the next Connect "
    "(#3904)",
    "[celestron][telescope][unit][fake][goto-safety]") {
    HandsetRig rig;
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));
    {
        const FailedMotorSend fail;
        REQUIRE_NOTHROW(rig.driver->set_connected(false));
    }
    REQUIRE_FALSE(rig.driver->get_connected());
    const auto sent = [&] {
        std::lock_guard<std::mutex> lock(rig.st->command_mutex);
        return rig.st->commands;
    };
    const auto before = sent().size();
    alpacacore::test::call_stepping(rig.clock, [&] { rig.driver->set_connected(true); });
    REQUIRE(rig.driver->get_connected());
    std::string received;
    const auto all = sent();
    for (auto it = all.begin() + static_cast<std::ptrdiff_t>(before); it != all.end(); ++it) received += *it;
    CHECK(relink_stops_lead(received, 0x10));
}

TEST_CASE("Celestron NexStar telescope - optics, settle time, MoveAxis capability and axis rates",
          "[celestron][telescope][unit][fake]") {
    HandsetRig rig;
    rig.connect();
    auto& d = *rig.driver;
    require_alpaca_error([&] { d.set_aperture_diameter(-0.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_focal_length(-1.0); }, alpacacore::AlpacaError::InvalidValue);
    d.set_aperture_diameter(0.2);
    CHECK(d.get_aperture_area() == Catch::Approx(0.0314159).epsilon(1e-4));
    d.set_aperture_diameter(0.0);
    CHECK(d.get_aperture_area() == 0.0);

    require_alpaca_error([&] { d.set_slew_settle_time(-1); }, alpacacore::AlpacaError::InvalidValue);
    d.set_slew_settle_time(3);
    CHECK(d.get_slew_settle_time() == 3);

    CHECK(d.get_can_move_axis(0));
    CHECK(d.get_can_move_axis(1));
    CHECK_FALSE(d.get_can_move_axis(2));
    require_alpaca_error([&] { (void)d.get_can_move_axis(3); }, alpacacore::AlpacaError::InvalidValue);
    const auto rates = d.get_axis_rate_ranges(1);
    REQUIRE(rates.size() == 1);
    CHECK(rates[0].first == 0.0);
    CHECK(rates[0].second == 4.0);
    CHECK(d.get_axis_rate_ranges(2).empty());
    require_alpaca_error([&] { (void)d.get_axis_rate_ranges(-1); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("Celestron NexStar telescope - the handset firmware and gps_status are published by the connect",
          "[celestron][telescope][unit][fake]") {
    HandsetRig rig;
    CHECK_FALSE(rig.driver->get_device_firmware().has_value());
    rig.connect();
    CHECK(rig.driver->get_device_firmware() == std::optional<std::string>("5.35"));
    const auto actions = rig.driver->get_supported_actions();
    CHECK(std::find(actions.begin(), actions.end(), "gps_status") != actions.end());
}

TEST_CASE("Celestron NexStar exposes IsPulseGuiding only when it can pulse guide",
          "[celestron][telescope][unit][fake][nexstar-pulse-capability]") {
    const bool has_autoguider = GENERATE(false, true);
    HandsetRig rig([has_autoguider](const std::string& chunk) {
        return !has_autoguider && chunk.size() == 8 && chunk[0] == 'P' &&
               static_cast<unsigned char>(chunk[2]) == 0x32 && static_cast<unsigned char>(chunk[3]) == 0xFE;
    });
    require_alpaca_error([&] { (void)rig.driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
    rig.connect();
    REQUIRE(rig.driver->get_can_pulse_guide() == has_autoguider);

    if (has_autoguider) {
        CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    } else {
        require_alpaca_error([&] { (void)rig.driver->get_is_pulse_guiding(); },
                             alpacacore::AlpacaError::PropertyNotImplemented);
    }
}

TEST_CASE("Celestron NexStar telescope - a bus with no autoguider port refuses guide rates",
          "[celestron][telescope][unit][fake]") {
    // The DEC autoguider port (0x32) does not answer the connect's bus probe.
    HandsetRig rig([](const std::string& chunk) {
        return chunk.size() == 8 && chunk[0] == 'P' && static_cast<unsigned char>(chunk[2]) == 0x32 &&
               static_cast<unsigned char>(chunk[3]) == 0xFE;
    });
    rig.connect();
    require_alpaca_error([&] { (void)rig.driver->get_guide_rate(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    alpacacore::GuideRate rate;
    rate.ra = 0.002;
    rate.dec = 0.002;
    require_alpaca_error([&] { rig.driver->set_guide_rate(rate); }, alpacacore::AlpacaError::PropertyNotImplemented);
}

TEST_CASE("Celestron NexStar telescope - with no site from the mount the site members refuse or answer unknown",
          "[celestron][telescope][unit][fake]") {
    auto site_reads = std::make_shared<std::atomic<int>>(0);
    HandsetRig rig(
        [site_reads](const std::string& chunk) {
            if (chunk != "w") return false;
            site_reads->fetch_add(1);
            return true;  // the site read gets no answer
        },
        300);  // two site reads wait out the reply timeout (#3274)
    rig.connect();
    REQUIRE(site_reads->load() == 1);  // the connect's read
    auto& d = *rig.driver;
    require_alpaca_error([&] { (void)d.get_site_longitude(); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(d.get_destination_side_of_pier(1.0, 10.0) == -1);
    require_alpaca_error([&] { (void)d.get_sidereal_time(); }, alpacacore::AlpacaError::InvalidOperation);

    // Equatorial tracking needs the hemisphere: the first try reads the site again, a second one inside the retry
    // delay does not.
    require_alpaca_error([&] { d.set_tracking(true); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(site_reads->load() == 2);
    require_alpaca_error([&] { d.set_tracking(true); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(site_reads->load() == 2);
}

// #3909: the site a mount reported in the last session is not this session's: it may be another mount.
TEST_CASE("Celestron NexStar telescope - SiderealTime does not use the site of the last connection",
          "[celestron][telescope][unit][fake]") {
    auto silent = std::make_shared<std::atomic<bool>>(false);
    HandsetRig rig([silent](const std::string& chunk) { return chunk == "w" && silent->load(); }, 300);
    rig.connect();
    auto& d = *rig.driver;
    CHECK_NOTHROW(d.get_sidereal_time());
    d.set_connected(false);
    require_alpaca_error([&] { (void)d.get_sidereal_time(); }, alpacacore::AlpacaError::NotConnected);
    silent->store(true);
    rig.connect();
    require_alpaca_error([&] { (void)d.get_sidereal_time(); }, alpacacore::AlpacaError::InvalidOperation);
}

TEST_CASE("FakeCelestronHandset - MC_GET_POSITION answers each motor's 24 bits of the position reply",
          "[celestron][telescope][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeCelestronHandset st(clock, alpacacore::test::CelestronTracking::EqNorth,
                                              "12AB0500,20000500#");
    const auto ask = st.responder();
    CHECK(ask(pass_through(1, 0x10, 0x01, 0, 0, 0, 3)) == std::string("\x12\xAB\x05#", 4));
    CHECK(ask(pass_through(1, 0x11, 0x01, 0, 0, 0, 3)) == std::string("\x20\x00\x05#", 4));
    st.set_position("40000000,10000000#");
    CHECK(ask(pass_through(1, 0x10, 0x01, 0, 0, 0, 3)) == std::string("\x40\x00\x00#", 4));
}

TEST_CASE(
    "Celestron NexStar telescope - with no hand controller the position comes from the motors and the pier "
    "side is unknown",
    "[celestron][telescope][unit][fake]") {
    HandsetRig rig;
    rig.st->firmware_major.store(0);  // HC firmware 0.0: no hand controller answers
    rig.st->firmware_minor.store(0);
    rig.connect();
    CHECK_FALSE(rig.driver->get_device_firmware().has_value());
    CHECK(rig.driver->get_side_of_pier() == -1);
    CHECK(rig.driver->get_right_ascension() == Catch::Approx(0x12AB05 / 16777216.0 * 24.0).margin(1e-9));
    CHECK(rig.driver->get_declination() == Catch::Approx(0x200005 / 16777216.0 * 360.0).margin(1e-9));
}

TEST_CASE("Celestron NexStar telescope - a pier read that fails leaves the side unavailable",
          "[celestron][telescope][unit][fake]") {
    HandsetRig rig([](const std::string& chunk) { return chunk == "p"; }, 300);  // the pier read waits it out (#3274)
    rig.connect();
    try {
        (void)rig.driver->get_side_of_pier();
        FAIL("a pier side was served with no pier read answered");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(e.what()).find("pier side is not available") != std::string::npos);
    }
}

TEST_CASE("Celestron NexStar wrapper - every model id in the table has its name and another id has none",
          "[celestron][telescope][protocol][unit]") {
    const std::vector<std::pair<int, std::string>> models = {{1, "NexStar GPS"},
                                                             {3, "NexStar i-Series"},
                                                             {4, "NexStar i-Series SE"},
                                                             {5, "CGE"},
                                                             {6, "Advanced GT"},
                                                             {7, "SLT"},
                                                             {9, "CPC"},
                                                             {10, "NexStar GT"},
                                                             {11, "NexStar 4/5 SE"},
                                                             {12, "NexStar 6/8 SE"},
                                                             {13, "CGE Pro"},
                                                             {14, "CGEM DX"},
                                                             {15, "LCM"},
                                                             {16, "Sky Prodigy"},
                                                             {17, "CPC Deluxe"},
                                                             {18, "GT 16"},
                                                             {19, "StarSeeker"},
                                                             {20, "Advanced VX"},
                                                             {21, "Cosmos"},
                                                             {22, "NexStar Evolution"},
                                                             {23, "CGX"},
                                                             {24, "CGX-L"},
                                                             {25, "Astro Fi"},
                                                             {26, "SkyWatcher"},
                                                             {2, ""},
                                                             {27, ""}};
    NexStarWire wire;
    for (const auto& [id, name] : models) {
        INFO("model " << id);
        wire.reply(std::string{static_cast<char>(id), '#'});
        CHECK(wire.wrapper.get_model_name() == name);
    }
}

// #3710: the checks and their scripted hand controller are in late_reply_checks.h, one set for both NexStar wrappers.
using CelestronLateReplyRig = alpacacore::test::LateReplyRig<alpacacore::vendor::celestron::CelestronProtocolWrapper,
                                                             alpacacore::vendor::celestron::ConnectionInfo,
                                                             alpacacore::vendor::celestron::ConnectionType>;

TEST_CASE("Celestron Link - a reply that comes after its timeout answers no later command",
          "[celestron][telescope][unit][fake]") {
    alpacacore::test::check_late_reply_is_skipped<CelestronLateReplyRig>(GENERATE(false, true));
}

TEST_CASE("Celestron Link - a reply sent twice answers no later command", "[celestron][telescope][unit][fake]") {
    alpacacore::test::check_repeated_reply_is_dropped<CelestronLateReplyRig>(GENERATE(false, true));
}

TEST_CASE("Celestron Link - the stops after a reply timeout go out before the echo check",
          "[celestron][telescope][unit][fake]") {
    alpacacore::test::check_stops_go_before_the_echo<CelestronLateReplyRig>(GENERATE(false, true));
}

TEST_CASE("Celestron Link - a hand controller that stays silent fails each command after one timeout",
          "[celestron][telescope][unit][fake]") {
    alpacacore::test::check_silence_fails_as_before<CelestronLateReplyRig>(GENERATE(false, true),
                                                                           "Timeout waiting for Celestron response");
}

TEST_CASE("Celestron Link - an echo check that cannot be written fails its command and keeps the link",
          "[celestron][telescope][unit][fake]") {
    alpacacore::test::check_unsent_echo_keeps_the_link<CelestronLateReplyRig>(
        "Failed to send command to Celestron mount");
}

TEST_CASE("Celestron Link - an echo check with no time left is a timeout", "[celestron][telescope][unit][fake]") {
    alpacacore::test::check_spent_echo_time_is_a_timeout<CelestronLateReplyRig>(
        GENERATE(false, true), "Timeout waiting for Celestron response");
}

TEST_CASE("Celestron Link - every echo check takes a new byte from g to z", "[celestron][telescope][unit][fake]") {
    alpacacore::test::check_each_echo_takes_a_new_byte<CelestronLateReplyRig>(GENERATE(false, true));
}

TEST_CASE("Celestron Link - an echo check gives up at its timeout while stale replies keep coming",
          "[celestron][telescope][unit][fake]") {
    alpacacore::test::check_echo_gives_up_at_its_timeout_while_replies_come<CelestronLateReplyRig>(
        GENERATE(false, true), "Timeout waiting for Celestron response");
}

TEST_CASE("Celestron Link - an echo slower than one read slice is waited for", "[celestron][telescope][unit][fake]") {
    alpacacore::test::check_slow_echo_is_waited_for<CelestronLateReplyRig>(GENERATE(false, true));
}

TEST_CASE("Celestron Link - a binary reply whose terminator comes late answers no later command",
          "[celestron][telescope][unit][fake]") {
    alpacacore::test::check_late_binary_terminator_answers_no_later_command<CelestronLateReplyRig>(
        GENERATE(false, true));
}

TEST_CASE("Celestron Link - an echo check whose write finds the link gone loses the link",
          "[celestron][telescope][unit][fake]") {
    alpacacore::test::check_echo_on_a_gone_link_loses_it<CelestronLateReplyRig>(GENERATE(false, true));
}

#ifdef ALPACACORE_ENABLE_BISQUE
TEST_CASE("Celestron Telescope Driver - the test seams refuse another vendor's driver",
          "[celestron][telescope][unit][test-seams]") {
    auto other = alpacacore::vendor::bisque::create_bisque_telescope(0, {});
    CHECK_THROWS_AS(cel::nexstar_seams_for_testing(*other), std::bad_cast);
}
#endif
