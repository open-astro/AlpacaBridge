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
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/vendor/onstep/onstep_telescope_driver.h>
#include <alpacacore/version.h>
#ifdef ALPACACORE_ENABLE_SYNSCAN
#include <alpacacore/vendor/synscan/synscan_protocol_wrapper.h>
#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>
#endif

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <functional>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <typeinfo>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_onstep_scripted.h"
#include "fake_task_clock.h"
#include "onstep_controller.h"
#include "onstep_read_slice.h"
#include "sidereal_time_check.h"

using alpacacore::DeviceType;

namespace {

using alpacacore::test::require_alpaca_error;
using alpacacore::test::ScriptedOnStep;

std::unique_ptr<alpacacore::TelescopeDriver> make_driver(int device_number) {
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    return alpacacore::vendor::onstep::create_onstep_telescope(device_number, conn);
}

// A connected driver on the scripted OnStepX, for the members whose answer depends on being connected. The server is
// declared first, so it outlives the driver.
struct ConnectedRig {
    alpacacore::test::FakeMountServer server{alpacacore::test::onstep_responder(
        std::make_shared<ScriptedOnStep>(alpacacore::test::OnStepScenario{.product = "OnStep",
                                                                          .version = "10.23a",
                                                                          .coordinate_mode = "1",
                                                                          .status = "NpEW180#",
                                                                          .local_time = "10:20:30",
                                                                          .local_date = "10/28/26",
                                                                          .utc_offset = "+00:00"}))};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    ConnectedRig() {
        REQUIRE(server.ok());
        alpacacore::vendor::onstep::ConnectionInfo conn;
        conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
        conn.host = "127.0.0.1";
        conn.tcp_port = server.port();
        conn.response_timeout_ms = 50;
        driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    }
};

}  // namespace

TEST_CASE("OnStep Telescope Driver - Defaults", "[onstep][telescope][unit]") {
    auto driver = make_driver(0);

    REQUIRE(driver != nullptr);
    REQUIRE(driver->get_device_type() == DeviceType::Telescope);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE_FALSE(driver->get_connected());
    CHECK(driver->get_name() == "OnStep Telescope");

    CHECK(driver->get_can_slew());
    CHECK(driver->get_can_slew_async());
    CHECK(driver->get_can_slew_alt_az());
    CHECK(driver->get_can_slew_alt_az_async());
    CHECK(driver->get_can_sync());
    CHECK(driver->get_can_sync_alt_az());
    CHECK(driver->get_can_find_home());
    CHECK(driver->get_can_park());
    CHECK(driver->get_can_unpark());
    CHECK(driver->get_can_set_park());
    CHECK(driver->get_can_pulse_guide());
    CHECK_FALSE(driver->get_can_set_guide_rates());
    CHECK_FALSE(driver->get_can_set_pier_side());
    CHECK_FALSE(driver->get_can_set_declination_rate());
    CHECK_FALSE(driver->get_can_set_right_ascension_rate());
    CHECK(driver->get_can_set_tracking());
    CHECK(driver->get_alignment_mode() == alpacacore::AlignmentMode::GermanPolar);
}

TEST_CASE("OnStep Telescope Driver - Device metadata", "[onstep][telescope][unit]") {
    auto driver = make_driver(3);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "OnStep LX200-Protocol Telescope Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore OnStep Driver v0.1");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "OnStep_3");
}

TEST_CASE("OnStep Telescope Driver - Not connected throws", "[onstep][telescope][unit]") {
    auto driver = make_driver(0);

    require_alpaca_error([&]() { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_declination(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_altitude(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_azimuth(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_tracking(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->slew_to_target_async(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->slew_to_coordinates_async(1.0, 1.0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("OnStep Telescope Driver - Unsupported actions", "[onstep][telescope][unit]") {
    auto driver = make_driver(0);

    CHECK(driver->get_supported_actions().empty());
    CHECK_FALSE(driver->can_action("anything"));
    require_alpaca_error([&]() { driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->command_bool("test", false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->command_string("test", false); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("OnStep Telescope Driver - Device-specific behavior", "[onstep][telescope][unit]") {
    auto driver = make_driver(0);

    // Target coordinates are stored without a live connection, but reading them back needs one: NotConnected
    // precedes InvalidOperation (#2075). The sweep's target-flags case checks InvalidOperation, independence and the
    // round trip on a connected driver.
    driver->set_target_right_ascension(12.5);
    driver->set_target_declination(-30.0);
    require_alpaca_error([&]() { (void)driver->get_target_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::NotConnected);

    // Axis rate ranges: primary/secondary valid, tertiary unsupported.
    auto primary = driver->get_axis_rate_range(0);
    CHECK(primary.second >= primary.first);
    auto secondary = driver->get_axis_rate_range(1);
    CHECK(secondary.second >= secondary.first);
    CHECK(driver->get_axis_rate_ranges(2).empty());
    auto tertiary = driver->get_axis_rate_range(2);
    CHECK(tertiary.first == 0.0);
    CHECK(tertiary.second == 0.0);

    // Telescope-wide static properties.
    CHECK(driver->get_tracking_rates() == std::vector<int>{0});
    require_alpaca_error([&]() { (void)driver->get_slew_settle_time(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_equatorial_system() == alpacacore::EquatorialSystem::Topocentric);
}

TEST_CASE("OnStep Telescope Driver - Value range validation", "[onstep][telescope][unit]") {
    auto driver = make_driver(0);

    require_alpaca_error([&]() { driver->set_target_right_ascension(-0.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_right_ascension(24.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_declination(-90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_declination(90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_site_elevation(-300.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_site_elevation(10000.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_site_latitude(-90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_site_latitude(90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_site_longitude(-180.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_site_longitude(180.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_slew_settle_time(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_aperture_diameter(-0.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_focal_length(-0.1); }, alpacacore::AlpacaError::InvalidValue);

    // Out-of-range axis raises InvalidValue from AxisRates even while disconnected (#516);
    // the same rule for CanMoveAxis is pinned for every telescope by the contract sweep.
    require_alpaca_error([&]() { (void)driver->get_axis_rate_ranges(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { (void)driver->get_axis_rate_ranges(3); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("OnStep Telescope Driver - State machine", "[onstep][telescope][unit]") {
    auto driver = make_driver(0);

    // Nothing is knowable about live mount state without a connection, so
    // Slewing/IsPulseGuiding must throw NotConnected rather than report a
    // stale/default value that could mislead a client into skipping Connect.
    require_alpaca_error([&]() { (void)driver->get_slewing(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_at_home(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_at_park(); }, alpacacore::AlpacaError::NotConnected);
    // TrackingRate too: it answered 0 while disconnected before #1680.
    require_alpaca_error([&]() { (void)driver->get_tracking_rate(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("OnStep Telescope Driver - Unsupported methods", "[onstep][telescope][unit]") {
    auto driver = make_driver(0);

    // Guide rate and pier side cannot be written on this driver (the guide rate is the mount's :GX90#,
    // read-only). While disconnected the connection check comes first (#1919), not a generic driver
    // error or a silent no-op.
    require_alpaca_error([&]() { driver->set_guide_rate({0.001, 0.001}); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_side_of_pier(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_declination_rate(1.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_right_ascension_rate(1.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->sync_to_alt_az(45.0, 90.0); }, alpacacore::AlpacaError::NotConnected);
    // A DriveRates value is a connected-only write; one outside 0-3 is the value's InvalidValue, before the check.
    require_alpaca_error([&]() { driver->set_tracking_rate(1); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_tracking_rate(4); }, alpacacore::AlpacaError::InvalidValue);
}

// open-astro#346, the shape #304 fixed on the Sky-Watcher driver: ASCOM treats
// TargetRightAscension and TargetDeclination as independent properties, each
// throwing InvalidOperation until that property itself has been written. One shared
// flag let a write to either unlock both, so a client reading the target it
// did not set got a default 0 rather than an error -- which ConformU reports as
// "Read before write should generate an error and didn't".
TEST_CASE("OnStep Telescope Driver - the two target properties are independent", "[onstep][telescope][unit]") {
    auto driver = make_driver(0);

    // Disconnected, a read answers NotConnected before it can answer InvalidOperation (#2075), so the getters'
    // independence is checked on a connected driver below.
    driver->set_target_right_ascension(7.25);

    // Disconnected, SlewToTarget, SlewToTargetAsync and SyncToTarget answer NotConnected before the unset
    // target (#2075); the half-set refusal is pinned on a connected driver below.
    require_alpaca_error([&]() { driver->slew_to_target(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->slew_to_target_async(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->sync_to_target(); }, alpacacore::AlpacaError::NotConnected);

    driver->set_target_declination(-30.25);
    require_alpaca_error([&]() { (void)driver->get_target_right_ascension(); }, alpacacore::AlpacaError::NotConnected);

    ConnectedRig mount;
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

    // Dec alone is no target either. Falsified by: onstep_telescope_driver.cpp target_or_throw_locked drop the
    // "!target_ra_set_" half (the mount is sent to RA 0, which no client asked for).
    ConnectedRig dec_only;
    dec_only.driver->set_target_declination(-30.25);
    require_alpaca_error([&]() { dec_only.driver->slew_to_target_async(); }, alpacacore::AlpacaError::InvalidOperation);

    // SlewToTarget, SlewToTargetAsync and SyncToTarget still need BOTH halves: a half-set pair must refuse
    // rather than slew to a default Dec.
    require_alpaca_error([&]() { connected.slew_to_target(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { connected.slew_to_target_async(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { connected.sync_to_target(); }, alpacacore::AlpacaError::InvalidOperation);

    // Once Dec is written too, both read back.
    connected.set_target_declination(-30.25);
    CHECK(connected.get_target_right_ascension() == 7.25);
    CHECK(connected.get_target_declination() == -30.25);
}

// ── The client-clock disagreement warning (#409) ─────────────────────────────

TEST_CASE("OnStep Telescope Driver - a far-off client UTCDate is logged once per connection on a disciplined host",
          "[onstep][telescope][unit]") {
    // OnStep keeps its own clock and UTCDate writes it, so the driver keeps
    // aiming by the client's instant (the mount does too); what it adds is
    // the shared once-per-connection WARN when the host is NTP-disciplined
    // and the client disagrees by more than the router's threshold. The
    // discipline probe is forced so the case is deterministic on a CI
    // runner with no NTP, and the sink is restored by the guard.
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
            if (level == alpacacore::logging::LogLevel::Warn && component == "OnStep" &&
                message.find("Client UTCDate disagrees") != std::string::npos) {
                ++warns;
            }
        });

    // :SG, :SL and :SC are the three writes set_time() makes; the wrapper
    // wants a bare "1" for the time and the offset and anything non-empty
    // for the date. The canned "0#" default would make the mount reject the
    // time and the driver throw before it ever cached the instant.
    alpacacore::test::FakeMountServer server([](const std::string& chunk) {
        if (chunk.rfind(":SL", 0) == 0 || chunk.rfind(":SC", 0) == 0 || chunk.rfind(":SG", 0) == 0) {
            return std::string("1");
        }
        if (chunk.size() >= 2 && chunk[0] == 'K') {
            return std::string(1, chunk[1]) + "#";
        }
        return std::string("0#");
    });
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    const auto far = std::chrono::system_clock::now() + std::chrono::minutes(30);
    driver->set_utc_date(std::chrono::system_clock::now());  // agrees: no line, budget untouched
    CHECK(warns.load() == 0);
    driver->set_utc_date(far);
    CHECK(warns.load() == 1);
    driver->set_utc_date(far + std::chrono::seconds(1));
    driver->set_utc_date(far + std::chrono::seconds(2));
    CHECK(warns.load() == 1);

    // The readback still honours the client: it is the client's property.
    const auto readback = driver->get_utc_date();
    const auto delta = std::chrono::duration_cast<std::chrono::seconds>(readback - far);
    CHECK(delta >= std::chrono::seconds(0));
    CHECK(delta < std::chrono::seconds(5));

    // A reconnect re-arms it.
    driver->set_connected(false);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    driver->set_utc_date(far);
    CHECK(warns.load() == 2);
    driver->set_connected(false);
}

// The UTCDate readback is the client's value plus the time elapsed since the
// write, read from the driver's TaskClock (decision 0014), so the case moves
// it with advance() and never sleeps.
TEST_CASE(
    "OnStep Telescope Driver - a written UTCDate reads back advanced by the task clock and is dropped on reconnect",
    "[onstep][telescope][unit][utc-offset]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeMountServer server([](const std::string& chunk) {
        if (chunk.rfind(":SL", 0) == 0 || chunk.rfind(":SC", 0) == 0 || chunk.rfind(":SG", 0) == 0) {
            return std::string("1");
        }
        // A real mount clock (2026-01-15 12:00:00, offset 0), months from the
        // write: the connect's clock read rejects a reply that does not parse (#1626).
        if (chunk == ":GL#") {
            return std::string("12:00:00#");
        }
        if (chunk == ":GC#") {
            return std::string("01/15/26#");
        }
        if (chunk == ":GG#") {
            return std::string("+00:00#");
        }
        return std::string("0#");
    });
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    // An hour from the host, so the re-seed after a reconnect cannot equal it.
    const auto written = std::chrono::system_clock::now() + std::chrono::hours(1);
    driver->set_utc_date(written);
    CHECK(driver->get_utc_date() == written);  // the fake clock has not moved

    // Under util::kLinkStalenessBound: this fake's 50 ms replies can time out on a loaded runner, and a frame no tick
    // refreshed for that long is a lost link (#2495).
    clock.advance(std::chrono::seconds(20));
    (void)clock.wait_for_woken_settled(std::chrono::seconds(2));
    CHECK(driver->get_utc_date() == written + std::chrono::seconds(20));

    driver->set_connected(false);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    const auto reseeded = driver->get_utc_date();
    const auto gap = reseeded > written ? reseeded - written : written - reseeded;
    CHECK(gap > std::chrono::minutes(30));
    driver->set_connected(false);
}

// #1478: the host clock never stands in for the mount's. The connect reads the
// mount clock once; when that fails UTCDate throws InvalidOperation and reads
// nothing until a UTCDate write or the next connect, and an LST computation in
// between does not store the host clock either.
TEST_CASE("OnStep Telescope Driver - UTCDate throws InvalidOperation when the mount clock cannot be read",
          "[onstep][telescope][unit][utc-offset]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    std::atomic<bool> clock_answers{false};
    std::atomic<bool> clock_silent{false};  // :GL# gets no reply: the read times out (#1626)
    std::atomic<int> clock_reads{0};
    // 0 valid, 1 garbled, 2 out of range, 3 not a calendar date (#1626), 4 a month past 255 (wraps in
    // std::chrono::month), 5 a three-digit year (2100-01-01 is a calendar date)
    std::atomic<int> date_reply{0};
    std::atomic<bool> hour_out_of_range{false};  // :GL# "25:00:00#"
    std::atomic<int> offset_reply{0};            // 0 "+00", 1 "+05:00" (EST), 2 garbled (#1626)
    alpacacore::test::FakeMountServer server([&](const std::string& chunk) {
        if (chunk.rfind(":GL", 0) == 0) {
            ++clock_reads;
            if (clock_silent) {
                return std::string();
            }
            if (hour_out_of_range) {
                return std::string("25:00:00#");
            }
            return clock_answers ? std::string("10:20:30#") : std::string("x#");
        }
        if (chunk.rfind(":GC", 0) == 0) {
            switch (date_reply.load()) {
                case 0:
                    return std::string("10/23/26#");
                case 2:
                    return std::string("13/40/26#");
                case 3:
                    return std::string("02/31/26#");
                case 4:
                    return std::string("257/01/26#");
                case 5:
                    return std::string("01/01/100#");
                default:
                    return std::string("xx#");
            }
        }
        if (chunk.rfind(":GG", 0) == 0) {
            return offset_reply == 0   ? std::string("+00#")
                   : offset_reply == 1 ? std::string("+05:00#")
                                       : std::string("?#");
        }
        if (chunk.rfind(":Gt", 0) == 0) {
            return std::string("+40*30#");
        }
        if (chunk.rfind(":Gg", 0) == 0) {
            return std::string("+085*30#");
        }
        if (chunk.rfind(":S", 0) == 0) {
            return std::string("1");  // bare-digit set acks (:SG/:SL/:SC)
        }
        return std::string("0#");
    });
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn, clock);
    using namespace std::chrono;
    const auto mount_utc = sys_days{year{2026} / October / 23} + hours{10} + minutes{20} + seconds{30};

    SECTION("a clock the connect could not read: UTCDate throws, and no read is tried again") {
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        CHECK(clock_reads == 1);  // the connect's read
        require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
        REQUIRE_NOTHROW((void)driver->get_sidereal_time());  // computes LST from the host clock
        clock_answers = true;
        // Under util::kLinkStalenessBound: this fake's 50 ms replies can time out on a loaded runner, and a frame no
        // tick refreshed for that long is a lost link (#2495).
        clock.advance(std::chrono::seconds(20));
        (void)clock.wait_for_woken_settled(std::chrono::seconds(2));
        require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
        (void)driver->get_device_state();
        (void)driver->get_device_state();
        CHECK(clock_reads == 1);  // UTCDate and DeviceState never read the clock (#1478)

        const auto written = sys_days{year{2026} / October / 24} + hours{1};
        REQUIRE_NOTHROW(driver->set_utc_date(written));
        CHECK(driver->get_utc_date() >= written);  // a UTCDate write sets it

        driver->set_connected(false);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        CHECK(clock_reads == 2);  // the next connect reads it again
        CHECK(driver->get_utc_date() == mount_utc);
    }

    SECTION("a clock read that times out at connect: the connect succeeds and UTCDate says why") {
        clock_silent = true;
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        CHECK(clock_reads == 1);
        try {
            (void)driver->get_utc_date();
            FAIL("UTCDate answered with no mount clock");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
            CHECK(std::string(ex.what()).find("Timeout") != std::string::npos);  // the reason is kept
        }
        CHECK(driver->get_connected());
        CHECK(driver->get_link_fault().empty());  // one slow clock read is not a silent mount
        REQUIRE_NOTHROW((void)driver->get_right_ascension());
        driver->set_connected(false);
    }

    SECTION("a clock the connect read: DeviceState makes no clock reads") {
        clock_answers = true;
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        CHECK(clock_reads == 1);
        (void)driver->get_device_state();
        (void)driver->get_device_state();
        CHECK(driver->get_utc_date() == mount_utc);
        CHECK(clock_reads == 1);
    }

    // #1626: a garbled date or offset reply used to leave the defaults
    // (2000-01-01, offset 0) to be stored as the mount clock.
    SECTION("a garbled :GC# or :GG# reply is an unreadable clock, not a wrong one") {
        clock_answers = true;
        for (const int reply : {1, 2, 3, 4, 5}) {  // garbled, out of range, 31 February, month 257, year 100
            INFO("date reply " << reply);
            date_reply = reply;
            REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
            require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
            driver->set_connected(false);
        }
        date_reply = 0;
        offset_reply = 2;
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
        driver->set_connected(false);
        offset_reply = 0;
        hour_out_of_range = true;  // a local time of 25:00:00
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
    }

    // #1626: OnStepX :GG# is the hours to ADD to local time to get UTC
    // (Site.command.cpp), so EST reads "+05:00" and UTC = local + 5 h. The
    // driver used to subtract it.
    SECTION("a non-zero :GG# offset is added to the local time") {
        clock_answers = true;
        offset_reply = 1;
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        CHECK(driver->get_utc_date() == mount_utc + hours{5});
    }

    driver->set_connected(false);
}

TEST_CASE("OnStep Telescope Driver - SiteElevation throws InvalidOperation until it is set",
          "[onstep][telescope][unit]") {
    ConnectedRig rig;  // the read needs a connection (#3921)
    auto& unset = rig.driver;
    require_alpaca_error([&] { (void)unset->get_site_elevation(); }, alpacacore::AlpacaError::InvalidOperation);
    unset->set_site_elevation(250.0);
    CHECK(unset->get_site_elevation() == 250.0);
    unset->set_connected(false);
    require_alpaca_error([&] { (void)unset->get_site_elevation(); }, alpacacore::AlpacaError::NotConnected);

    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = rig.server.port();
    conn.response_timeout_ms = 50;
    auto configured = alpacacore::vendor::onstep::create_onstep_telescope_with_site(0, conn, std::nullopt, std::nullopt,
                                                                                    0.0, std::nullopt);
    REQUIRE(alpacacore::test::settle_connected(*configured, true, std::chrono::seconds(5)));
    CHECK(configured->get_site_elevation() == 0.0);  // a configured 0 m is a real place
}

TEST_CASE("OnStep Telescope Driver - DestinationSideOfPier and PulseGuide check arguments before the connection",
          "[onstep][telescope][unit]") {
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = 1;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (const auto& [ra, dec] : std::vector<std::pair<double, double>>{
             {-0.1, 0.0}, {24.0, 0.0}, {nan, 0.0}, {12.0, -90.1}, {12.0, 90.1}, {12.0, nan}}) {
        require_alpaca_error([&] { (void)driver->get_destination_side_of_pier(ra, dec); },
                             alpacacore::AlpacaError::InvalidValue);
    }
    try {
        (void)driver->get_destination_side_of_pier(24.0, 0.0);
        FAIL("Expected AlpacaException");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(std::string(ex.what()).find("DestinationSideOfPier: RightAscension must be in range") !=
              std::string::npos);
    }
    require_alpaca_error([&] { (void)driver->get_destination_side_of_pier(0.0, 90.0); },
                         alpacacore::AlpacaError::NotConnected);

    require_alpaca_error([&] { driver->pulse_guide(-1, 100); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->pulse_guide(4, 100); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->pulse_guide(0, -1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->pulse_guide(0, 10000); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->pulse_guide(3, 9999); }, alpacacore::AlpacaError::NotConnected);

    require_alpaca_error([&] { driver->sync_to_coordinates(24.0, 0.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->sync_to_coordinates(12.0, 90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->sync_to_coordinates(12.0, 10.0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("OnStep Telescope Driver - a slow mount ack does not turn an accurate client clock into a warning",
          "[onstep][telescope][unit]") {
    // The offset is sampled BEFORE the mount write (review round 2 on #471):
    // set_time() is three serial round trips (:SG, :SL, :SC) against a 2 s
    // threshold, so a mount slow to ack them would otherwise make a
    // perfectly set client clock read as seconds out. With the offset
    // sampled after the write, this case logs a line; sampled before, nothing.
    //
    // The per-ack sleep sits between two fixed constants this test cannot
    // change: the summed round trip (3 acks) must clear the 2 s
    // kClientDisagreementWarn threshold, and each INDIVIDUAL ack must stay
    // under the wrapper's internal per-ack timeout (OnStepProtocolWrapper's
    // kSetAckTimeoutMs, 1000 ms -- private to the .cpp, so not reachable
    // from here, and NOT retried on expiry: it throws straight away). set_time()
    // always sends exactly three commands (:SG, :SL, :SC), and the driver
    // sends nothing else during set_utc_date(), so there is no fourth leg to
    // spread the load across -- a first attempt at this (950 ms/ack) widened
    // the threshold margin from 250 ms to 850 ms but crushed the per-ack
    // margin from 250 ms to 50 ms, trading one flake risk for a worse one
    // (review round on the #512/#513/#514 bundle).
    //
    // With 3 fixed legs, an equal per-leg sleep is what maximizes the sum for
    // a given per-leg ceiling, so 750 ms is the unique point that keeps both
    // margins at their largest simultaneously achievable value:
    //   threshold margin: 3 * 750 ms - 2000 ms = 250 ms
    //   per-ack margin:   1000 ms - 750 ms     = 250 ms
    // Any higher sleep buys threshold margin only by spending per-ack margin
    // (and vice versa) -- this is the balanced optimum, not an arbitrary
    // choice. The REQUIRE below pins that the round trip actually cleared the
    // threshold (so a regression in the threshold, the per-ack timeout, or
    // the ack count fails loudly here instead of silently vanishing), and the
    // set_utc_date() call itself is wrapped in REQUIRE_NOTHROW so that on a
    // loaded CI runner nudging one ack over its 1 s cap, the failure is a
    // clean, named assertion rather than an unattributed exception.
    constexpr auto kThreshold = alpacacore::util::HostClock::kClientDisagreementWarn;
    const auto per_ack_sleep = std::chrono::milliseconds(750);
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
            if (level == alpacacore::logging::LogLevel::Warn && component == "OnStep" &&
                message.find("Client UTCDate disagrees") != std::string::npos) {
                ++warns;
            }
        });

    alpacacore::test::FakeMountServer server([&](const std::string& chunk) {
        if (chunk.rfind(":SL", 0) == 0 || chunk.rfind(":SC", 0) == 0 || chunk.rfind(":SG", 0) == 0) {
            std::this_thread::sleep_for(per_ack_sleep);  // the slow ack, x3
            return std::string("1");
        }
        if (chunk.size() >= 2 && chunk[0] == 'K') {
            return std::string(1, chunk[1]) + "#";
        }
        return std::string("0#");
    });
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    const auto call_started = std::chrono::steady_clock::now();
    // accurate client, slow mount; REQUIRE_NOTHROW so a per-ack timeout on a
    // loaded runner reports as a named assertion, not a bare uncaught exception.
    REQUIRE_NOTHROW(driver->set_utc_date(std::chrono::system_clock::now()));
    const auto elapsed = std::chrono::steady_clock::now() - call_started;
    // The case only proves the sampling order matters if the round trip it
    // drove actually cleared the threshold -- otherwise sampling AFTER the
    // write would read as agreeing too, and the CHECK below would pass
    // either way.
    REQUIRE(elapsed > kThreshold);
    CHECK(warns.load() == 0);
    driver->set_connected(false);
}

// #627: `x < min || x > max` is false for NaN, so NaN passed every range check
// and was stored (targets, elevation) or reached the mount (the site latitude
// and longitude setters check the connection only AFTER the range, so a NaN
// used to surface as NotConnected instead of InvalidValue).
TEST_CASE("OnStep Telescope Driver - non-finite input is rejected", "[onstep][telescope][unit][nonfinite]") {
    auto driver = make_driver(0);

    const double nan = std::numeric_limits<double>::quiet_NaN();

    SECTION("TargetDeclination") {
        require_alpaca_error([&]() { driver->set_target_declination(nan); }, alpacacore::AlpacaError::InvalidValue);
        // The rejected write must leave the target unset: readable only on a connected driver (#2075).
        ConnectedRig mount;
        require_alpaca_error([&]() { mount.driver->set_target_declination(nan); },
                             alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)mount.driver->get_target_declination(); },
                             alpacacore::AlpacaError::InvalidOperation);
    }
    SECTION("TargetRightAscension") {
        require_alpaca_error([&]() { driver->set_target_right_ascension(nan); }, alpacacore::AlpacaError::InvalidValue);
        ConnectedRig mount;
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

// #627: `validate_ra_dec` is `ra < 0 || ra >= 24` / `dec < -90 || dec > 90`,
// both false for NaN, so a NaN coordinate went through slew and sync to the
// mount. Both check the connection before validating, so this needs a
// connected driver.
TEST_CASE("OnStep Telescope Driver - non-finite slew and sync coordinates are rejected",
          "[onstep][telescope][unit][nonfinite]") {
    alpacacore::test::FakeMountServer server([](const std::string& chunk) {
        if (chunk.rfind(":SL", 0) == 0 || chunk.rfind(":SC", 0) == 0 || chunk.rfind(":SG", 0) == 0) {
            return std::string("1");
        }
        if (chunk.size() >= 2 && chunk[0] == 'K') {
            return std::string(1, chunk[1]) + "#";
        }
        return std::string("0#");
    });
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);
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
    // The alt/az entry points refuse NaN in the gate's range check
    // (util::check_alt_az_arguments()), before the conversion to RA/Dec.
    SECTION("SlewToAltAzAsync Altitude") {
        require_alpaca_error([&]() { driver->slew_to_alt_az_async(nan, 90.0); }, alpacacore::AlpacaError::InvalidValue);
    }
    SECTION("SlewToAltAzAsync Azimuth") {
        require_alpaca_error([&]() { driver->slew_to_alt_az_async(45.0, nan); }, alpacacore::AlpacaError::InvalidValue);
    }

    driver->set_connected(false);
}

// #742: MoveAxis(axis, 0) swallowed both direction stops and cleared the
// manual-slew flag, so a stop lost on a dead link read as Slewing false while
// the mount kept moving. The stops are blind sends, which a responder cannot
// fail, so the fake hangs up as the first stop arrives: the call has passed its
// connection check, the stop's drain meets the hangup and the link is lost
// (#2220), so the next stop cannot be sent either.
TEST_CASE("OnStep Telescope Driver - MoveAxis at rate 0 reports a stop it could not send",
          "[onstep][telescope][unit]") {
    alpacacore::test::FakeMountServer server(
        alpacacore::test::FakeMountServer::hash_terminated([](const std::string& chunk) {
            if (chunk.rfind(":SL", 0) == 0 || chunk.rfind(":SC", 0) == 0 || chunk.rfind(":SG", 0) == 0) {
                return std::string("1");
            }
            // Status: not tracking, not slewing, not parked. The canned "0#"
            // lacks the 'N' and so reads as a GOTO in progress, which would make
            // Slewing true whatever MoveAxis did.
            if (chunk.rfind(":GU", 0) == 0) {
                return std::string("nNp#");
            }
            // No reply to the blind rate, move and stop commands: it would answer the next read, which a busy host can
            // hand to the server in one chunk with them.
            if (chunk.rfind(":R", 0) == 0 || chunk.rfind(":M", 0) == 0 || chunk.rfind(":Q", 0) == 0) {
                return std::string();
            }
            return std::string("0#");
        }));
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    REQUIRE_FALSE(driver->get_slewing());  // only the axis move below makes it true
    driver->move_axis(0, 1.0);
    REQUIRE(driver->get_slewing());

    server.hang_up_on(":Qe#");
    try {
        driver->move_axis(0, 0.0);
        FAIL("MoveAxis(0, 0) returned success although the stop could not be sent");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).rfind("MoveAxis stop failed: ", 0) == 0);
    }
    // The mount may still be moving: never Slewing false, the lost link answers NotConnected.
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&]() { (void)driver->get_slewing(); }, alpacacore::AlpacaError::NotConnected);

    driver->set_connected(false);
}

namespace {

// A FakeMountServer whose responder gets one command per call, also when the server reads two commands in one chunk.
struct FramedServer : alpacacore::test::FakeMountServer {
    explicit FramedServer(Responder respond) : FakeMountServer(hash_terminated(std::move(respond))) {}
};

// #1378: a fake OnStepX for the MoveAxis re-send. Counts every :Me# sent and
// answers :GU# with or without 'g' (a guide-style move is running).
struct MoveAxisFake {
    std::shared_ptr<std::mutex> mutex = std::make_shared<std::mutex>();
    std::shared_ptr<std::string> sent = std::make_shared<std::string>();
    std::shared_ptr<std::atomic<bool>> guide_active = std::make_shared<std::atomic<bool>>(false);
    std::shared_ptr<std::atomic<bool>> pulse_guide = std::make_shared<std::atomic<bool>>(false);
    // :GA# in tenths of a degree, and the :Gh#/:Go# limits in degrees.
    std::shared_ptr<std::atomic<int>> altitude_tenths = std::make_shared<std::atomic<int>>(450);
    std::shared_ptr<std::atomic<int>> horizon = std::make_shared<std::atomic<int>>(0);
    std::shared_ptr<std::atomic<int>> overhead = std::make_shared<std::atomic<int>>(90);
    // #2885: :GA# answers something that does not parse; :GU# gets no reply.
    std::shared_ptr<std::atomic<bool>> garble_altitude = std::make_shared<std::atomic<bool>>(false);
    std::shared_ptr<std::atomic<bool>> silent_status = std::make_shared<std::atomic<bool>>(false);
    // #3811: :GU# reads the late reply to a :GRa# that timed out.
    std::shared_ptr<std::atomic<bool>> late_ra_reply = std::make_shared<std::atomic<bool>>(false);
    // #2885: the :GU# mount-type letter (none by default; "A" an alt-az mount). Set before the connect.
    std::shared_ptr<std::string> type_letter = std::make_shared<std::string>();
    // A 1.5 deg/s base slew rate (:GX93# 166.667 us per step, :GXE4# 4000 steps per degree) when set before the
    // connect.
    std::shared_ptr<std::atomic<bool>> slow_base = std::make_shared<std::atomic<bool>>(false);
    // Every driver timer runs on this (decision 0005): the re-send interval,
    // the poll tick. Declared before `server` and the driver, so it
    // outlives both.
    alpacacore::test::FakeTaskClock clock;
    FramedServer server;

    explicit MoveAxisFake(bool firmware_sends_g)
        : server([m = mutex, sent = sent, g = guide_active, pg = pulse_guide, alt = altitude_tenths, hz = horizon,
                  oh = overhead, ga = garble_altitude, gu = silent_status, late = late_ra_reply, type = type_letter,
                  slow = slow_base, firmware_sends_g](const std::string& chunk) {
              {
                  std::lock_guard<std::mutex> lock(*m);
                  *sent += chunk;
              }
              if (chunk.rfind(":SL", 0) == 0 || chunk.rfind(":SC", 0) == 0 || chunk.rfind(":SG", 0) == 0 ||
                  chunk.rfind(":ST", 0) == 0) {
                  return std::string("1");  // bare-digit acks (:ST too, #1379)
              }
              if (chunk.rfind(":GA", 0) == 0) {
                  if (ga->load()) {
                      return std::string("?#");
                  }
                  const int tenths = alt->load();
                  const int whole = std::abs(tenths) / 10;
                  const int minutes = (std::abs(tenths) % 10) * 6;
                  char reply[32];
                  std::snprintf(reply, sizeof(reply), "%c%02d*%02d:00#", tenths < 0 ? '-' : '+', whole, minutes);
                  return std::string(reply);
              }
              if (chunk.rfind(":GZ", 0) == 0) {
                  return std::string("180*00:00#");
              }
              if (slow->load() && chunk.rfind(":GX93", 0) == 0) {
                  return std::string("166.667#");
              }
              if (slow->load() && chunk.rfind(":GXE4", 0) == 0) {
                  return std::string("4000#");
              }
              if (chunk.rfind(":Gh", 0) == 0) {
                  char reply[16];
                  std::snprintf(reply, sizeof(reply), "%+d*#", hz->load());
                  return std::string(reply);
              }
              if (chunk.rfind(":Go", 0) == 0) {
                  char reply[16];
                  std::snprintf(reply, sizeof(reply), "%02d*#", oh->load());
                  return std::string(reply);
              }
              if (chunk.rfind(":GU", 0) == 0) {
                  if (gu->load()) {
                      return std::string();
                  }
                  if (late->load()) {
                      return std::string("16:47:30.2773#");
                  }
                  if (pg->load()) {
                      return std::string("nNpG#");  // OnStepX drops 'g' while a pulse guide runs
                  }
                  return std::string(firmware_sends_g && g->load() ? "nNpg" : "nNp") + *type + "#";
              }
              // Blind move and stop commands draw no reply.
              if (chunk.rfind(":M", 0) == 0 || chunk.rfind(":Q", 0) == 0 || chunk.rfind(":R", 0) == 0) {
                  return std::string();
              }
              return std::string("0#");
          }) {}

    // First waits until the fake has every command the driver sent, as ScriptedOnStep::count() does.
    std::size_t count(const std::string& needle) const {
        static_cast<void>(server.wait_received());
        std::lock_guard<std::mutex> lock(*mutex);
        std::size_t n = 0;
        for (auto pos = sent->find(needle); pos != std::string::npos; pos = sent->find(needle, pos + 1)) {
            ++n;
        }
        return n;
    }

    std::unique_ptr<alpacacore::TelescopeDriver> connect() {
        alpacacore::vendor::onstep::ConnectionInfo conn;
        conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
        conn.host = "127.0.0.1";
        conn.tcp_port = server.port();
        conn.response_timeout_ms = 50;
        auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn, clock);
        // These cases count the re-send body's :GU# reads and rendezvous on its
        // waits: the status poll (#1783) would add reads and a waiter of its own.
        alpacacore::vendor::onstep::set_status_poll_paused_for_testing(*driver, true);
        return driver;
    }

    // Moves virtual time by `d` and waits until every task it woke has run
    // and is waiting again or has returned (the re-send body's tick).
    void advance(std::chrono::nanoseconds d) {
        clock.advance(d);
        REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }

    // Starts or changes a move, and waits until the new re-send body and the new cap body wait on
    // the clock: a replaced body may still be registered for a moment, so the
    // rendezvous is the wait count, which only the new bodies' waits raise.
    void start_move(alpacacore::TelescopeDriver& driver, int axis, double rate) {
        const auto before = clock.wait_count();
        driver.move_axis(axis, rate);
        REQUIRE(clock.wait_for_wait_count(before + 2, std::chrono::seconds(5)));
    }

    // One re-send interval (7 s) with the re-send body waiting for it.
    void resend_tick() {
        REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
        advance(std::chrono::seconds(7));
    }

    // Serial I/O, not a driver timer: waits (real time) until the server has
    // logged `n` of `needle`; false at `timeout`.
    bool logged(const std::string& needle, std::size_t n,
                std::chrono::milliseconds timeout = std::chrono::milliseconds(2000)) const {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (count(needle) < n) {
            if (std::chrono::steady_clock::now() >= deadline) {
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return true;
    }
};

}  // namespace

// #1378 (review): OnStepX drops 'g' while a pulse guide runs ('G'), even
// with a MoveAxis still running, so 'G' must not end the move. Those ticks
// send nothing; the re-send resumes once 'g' is back.
TEST_CASE("OnStep Telescope Driver - a pulse guide does not end a running MoveAxis", "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    fake.resend_tick();  // the re-send has seen 'g'
    REQUIRE(fake.logged(":Me#", 2));
    fake.pulse_guide->store(true);
    fake.resend_tick();
    CHECK_FALSE(fake.logged(":Me#", 3, std::chrono::milliseconds(300)));  // nothing sent during the pulse
    CHECK(driver->get_slewing());

    fake.pulse_guide->store(false);
    fake.resend_tick();
    CHECK(fake.logged(":Me#", 3));
    CHECK(driver->get_slewing());

    driver->move_axis(0, 0.0);
    driver->set_connected(false);
}

// #3811: an RA reply read in place of the status has no 'g' and no 'N'. Taken as the status it ended the MoveAxis,
// and the next real status read Slewing false with the axis still running.
TEST_CASE("OnStep Telescope Driver - a late RA reply read as the status does not end a running MoveAxis",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    namespace ons = alpacacore::vendor::onstep;

    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    REQUIRE(ons::poll_status_now_for_testing(*driver, false));  // the driver has seen 'g'
    REQUIRE(driver->get_slewing());

    fake.late_ra_reply->store(true);
    (void)ons::poll_status_now_for_testing(*driver, false);
    CHECK(driver->get_slewing());
    fake.late_ra_reply->store(false);
    REQUIRE(ons::poll_status_now_for_testing(*driver, false));  // a real status, 'g' still set
    CHECK(driver->get_slewing());

    driver->move_axis(0, 0.0);
    driver->set_connected(false);
}

// #1378 (review): a Tracking write is written through to the frame without a
// :GU# read, so the frame's status, from before the move, must not end it.
TEST_CASE("OnStep Telescope Driver - a Tracking write right after MoveAxis does not end the move",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    namespace ons = alpacacore::vendor::onstep;

    // A first move teaches the driver that this firmware sends 'g': a poll
    // tick (#1783) reads :GU# while the move runs.
    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    REQUIRE(ons::poll_status_now_for_testing(*driver, false));
    REQUIRE(driver->get_slewing());
    fake.guide_active->store(false);
    driver->move_axis(0, 0.0);
    REQUIRE(ons::poll_status_now_for_testing(*driver, false));  // the frame now holds a :GU# without 'g'

    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    driver->set_tracking(true);  // writes Tracking through, without a :GU# read
    CHECK(driver->get_slewing());

    driver->move_axis(0, 0.0);
    driver->set_connected(false);
}

// #1378 (review): OnStepX stops an equatorial mount at the horizon and
// overhead limits only on the crossing, so a re-send must never go out within
// 1 degree of either limit, or past it. 90 overhead means no overhead limit.
TEST_CASE("OnStep Telescope Driver - the MoveAxis re-send stays clear of the altitude limits",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    fake.guide_active->store(true);
    fake.horizon->store(10);
    fake.overhead->store(80);
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    // True when one re-send tick sent the move again.
    const auto resends_at = [&](int altitude_tenths, int overhead) {
        fake.altitude_tenths->store(altitude_tenths);
        fake.overhead->store(overhead);
        const auto before = fake.count(":Mn#");
        fake.start_move(*driver, 1, 1.0);
        REQUIRE(fake.logged(":Mn#", before + 1));  // the start
        fake.resend_tick();
        const bool resent = fake.logged(":Mn#", before + 2, std::chrono::milliseconds(300));
        driver->move_axis(1, 0.0);
        return resent;
    };

    CHECK(resends_at(450, 80));        // well inside both limits
    CHECK_FALSE(resends_at(105, 80));  // 0.5 deg above the horizon limit
    CHECK_FALSE(resends_at(50, 80));   // below the horizon limit
    CHECK_FALSE(resends_at(795, 80));  // 0.5 deg under the overhead limit
    CHECK(resends_at(895, 90));        // overhead limit off
    CHECK_FALSE(resends_at(450, 0));   // an overhead reply out of range sends nothing

    driver->set_connected(false);
}

// #1378 (review): OnStepX times each axis on its own, so a MoveAxis on one
// axis must not push the other axis's re-send back: not when it starts later,
// and not when a joystick-style client updates it faster than the interval.
TEST_CASE("OnStep Telescope Driver - a MoveAxis on one axis does not delay the other axis's re-send",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    fake.guide_active->store(true);
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    fake.start_move(*driver, 0, 1.0);  // axis 0 due at 7 s
    fake.advance(std::chrono::seconds(4));
    fake.start_move(*driver, 1, 1.0);  // a new body; axis 0 is still due at 7 s, not 11 s
    fake.advance(std::chrono::seconds(3));
    CHECK(fake.logged(":Me#", 2));
    CHECK(fake.count(":Mn#") == 1);  // axis 1 is not due yet

    // Axis 1 updated every 3 s, faster than the interval: axis 0 keeps its
    // own 7 s rhythm (due again at 14 s).
    for (int i = 0; i < 3; ++i) {
        fake.advance(std::chrono::seconds(3));
        fake.start_move(*driver, 1, 1.0 + 0.1 * i);
    }
    CHECK(fake.logged(":Me#", 3));

    driver->move_axis(0, 0.0);
    driver->move_axis(1, 0.0);
    driver->set_connected(false);
}

// #1378: OnStepX ends a :Me# move after GUIDE_TIME_LIMIT (10 s by default),
// so a running MoveAxis must be re-sent until the client stops it, and never
// after.
TEST_CASE("OnStep Telescope Driver - a running MoveAxis is re-sent until it is stopped", "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    fake.resend_tick();
    fake.resend_tick();
    CHECK(fake.logged(":Me#", 3));  // the start plus two re-sends

    driver->move_axis(0, 0.0);
    const auto after_stop = fake.count(":Me#");
    fake.advance(std::chrono::seconds(7));
    CHECK_FALSE(fake.logged(":Me#", after_stop + 1, std::chrono::milliseconds(300)));
    CHECK_FALSE(driver->get_slewing());

    driver->set_connected(false);
}

// #1378: once :GU# has shown 'g', its absence means OnStepX ended the move (a
// limit, or its time limit), so Slewing must read false and the re-send must
// stop.
TEST_CASE("OnStep Telescope Driver - Slewing drops when OnStepX ends a MoveAxis by itself",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    fake.guide_active->store(true);
    fake.start_move(*driver, 1, -1.0);
    fake.resend_tick();  // its :GU# showed 'g'
    REQUIRE(fake.logged(":Ms#", 2));
    REQUIRE(driver->get_slewing());

    fake.guide_active->store(false);
    REQUIRE(alpacacore::vendor::onstep::poll_status_now_for_testing(*driver));  // #1783: the poll reads :GU#
    CHECK_FALSE(driver->get_slewing());

    const auto after_end = fake.count(":Ms#");
    fake.advance(std::chrono::seconds(7));
    CHECK_FALSE(fake.logged(":Ms#", after_end + 1, std::chrono::milliseconds(300)));

    driver->set_connected(false);
}

// #1378 (review): a stop from a hand controller or another app, or a horizon
// limit, ends the move on the mount. The re-send must see that on its own,
// with no client polling Slewing, and must not start the move again, not even
// when the mount shows a move again later (the hand controller's own).
TEST_CASE("OnStep Telescope Driver - the MoveAxis re-send never restarts a move the mount ended",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    fake.resend_tick();
    REQUIRE(fake.logged(":Me#", 2));  // re-sending while the mount shows the move

    fake.guide_active->store(false);  // stopped at the mount
    fake.resend_tick();               // the body sees it and ends
    const auto after_end = fake.count(":Me#");
    fake.guide_active->store(true);  // a move the hand controller started
    fake.advance(std::chrono::seconds(7));
    CHECK_FALSE(fake.logged(":Me#", after_end + 1, std::chrono::milliseconds(300)));
    fake.guide_active->store(false);
    CHECK_FALSE(driver->get_slewing());

    driver->set_connected(false);
}

// #1378: a move the mount does not show ('g') is never re-sent: firmware
// without the letter, or a move the firmware let lapse (its time limit, or
// the 5 s cap while its soft limits are off). Slewing stays true until the
// client stops the move, as before. #1461: the body ends after that first
// read instead of reading :GU# every 7 s for nothing.
TEST_CASE("OnStep Telescope Driver - a MoveAxis the mount does not show is never re-sent",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(false);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    const auto status_reads = fake.count(":GU#");
    fake.start_move(*driver, 0, -1.0);
    fake.resend_tick();
    REQUIRE(fake.logged(":GU#", status_reads + 1));
    fake.advance(std::chrono::seconds(21));                               // three more intervals
    CHECK(fake.count(":GU#") == status_reads + 1);                        // no read after the first
    CHECK_FALSE(fake.logged(":Mw#", 2, std::chrono::milliseconds(300)));  // the start only
    CHECK(driver->get_slewing());

    driver->move_axis(0, 0.0);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

namespace {

// Counts the OnStep WARN lines that contain `needle`; restores the sink when it goes.
class WarnCounter {
public:
    explicit WarnCounter(std::string needle) : needle_(std::move(needle)) {
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Warn && component == "OnStep" &&
                    message.find(needle_) != std::string_view::npos) {
                    ++count_;
                }
            });
    }
    ~WarnCounter() { alpacacore::logging::set_log_sink(previous_); }
    WarnCounter(const WarnCounter&) = delete;
    WarnCounter& operator=(const WarnCounter&) = delete;

    int count() const { return count_.load(); }

private:
    alpacacore::logging::LogSink previous_ = alpacacore::logging::get_log_sink();
    std::string needle_;
    std::atomic<int> count_{0};
};

}  // namespace

// #1458: the re-send slot can refuse its body (no thread, or replaced bodies
// still finishing) after the move went out. The bump has then superseded the
// running body, so nothing would keep the move going while Slewing read true:
// MoveAxis stops the axis and fails.
TEST_CASE("OnStep Telescope Driver - a MoveAxis whose re-send cannot start stops the axis and fails",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    const auto refuse = [](const std::function<void()>&) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    };
    alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_resend_spawn.set(refuse);
    fake.guide_active->store(true);
    const auto refused_move = [&](int axis) {
        try {
            driver->move_axis(axis, 1.0);
            FAIL("MoveAxis returned success although nothing keeps the move going");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(ex.what()).find("the axis was stopped") != std::string::npos);
        }
    };

    SECTION("axis 0") {
        refused_move(0);
        CHECK(fake.logged(":Me#", 1));
        CHECK(fake.logged(":Qe#", 1));
        CHECK(fake.logged(":Qw#", 1));
    }
    SECTION("axis 1") {
        refused_move(1);
        CHECK(fake.logged(":Mn#", 1));
        CHECK(fake.logged(":Qn#", 1));
        CHECK(fake.logged(":Qs#", 1));
    }
    fake.guide_active->store(false);  // the mount stopped
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// #2651 review: the same for the 60 s cap body. A cap the slot refuses leaves no jog running uncapped: MoveAxis stops
// the axis it just started and fails.
TEST_CASE("OnStep Telescope Driver - a MoveAxis whose cap cannot start stops the axis and fails",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_cap_spawn.set(
        [](const std::function<void()>&) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    fake.guide_active->store(true);
    try {
        driver->move_axis(0, 1.0);
        FAIL("MoveAxis returned success although no cap limits the move");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("the axis was stopped") != std::string::npos);
    }
    CHECK(fake.logged(":Me#", 1));
    CHECK(fake.logged(":Qe#", 1));
    CHECK(fake.logged(":Qw#", 1));
    fake.guide_active->store(false);  // the mount stopped
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// #3304: when the stop after a refused cap start fails too, the MoveAxis error says so, not that the axis stopped.
TEST_CASE("OnStep Telescope Driver - a refused cap start whose stop fails too reports it",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    // The link drops as the slot refuses: the stop that follows cannot be sent.
    alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_cap_spawn.set(
        [&fake](const std::function<void()>&) -> std::thread {
            (void)fake.server.drop_connections();
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    fake.guide_active->store(true);
    try {
        driver->move_axis(0, 1.0);
        FAIL("MoveAxis returned success although no cap limits the move");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("; the emergency stop failed: ") != std::string::npos);
        CHECK(std::string(ex.what()).find("the axis was stopped") == std::string::npos);
    }
    CHECK_FALSE(driver->get_connected());
    driver->set_connected(false);
}

// #1458: when the stop after a refused re-send fails too, the message says
// so and Slewing stays true (#742): the mount may still be moving.
TEST_CASE("OnStep Telescope Driver - a refused re-send whose stop fails too leaves Slewing true",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    // The link drops as the slot refuses: the stops that follow cannot be sent.
    alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_resend_spawn.set(
        [&fake](const std::function<void()>&) -> std::thread {
            (void)fake.server.drop_connections();
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });

    fake.guide_active->store(true);
    try {
        driver->move_axis(0, 1.0);
        FAIL("MoveAxis returned success although nothing keeps the move going");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("stopping the axis failed too") != std::string::npos);
    }
    // The dropped connection is a lost link (#2220): never Slewing false, NotConnected.
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&]() { (void)driver->get_slewing(); }, alpacacore::AlpacaError::NotConnected);
    driver->set_connected(false);
}

// #1458: an AbortSlew that ended the move while the refused start was still
// in the slot owns the motion: the refused call reports the refusal as it
// came and sends no stops of its own, which could end a newer GOTO or Park.
TEST_CASE("OnStep Telescope Driver - a refused re-send stops nothing after an AbortSlew", "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    // The slot calls the spawn hook under its own lock, which AbortSlew's
    // cancel() needs: the AbortSlew runs on its own thread, and the hook
    // fails the start once its stops went out. It still holds the driver
    // lock then, so it finishes before MoveAxis looks at the axis again.
    std::thread abort;
    alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_resend_spawn.set(
        [&](const std::function<void()>&) -> std::thread {
            abort = std::thread([&driver] { driver->abort_slew(); });
            (void)(fake.logged(":Qe#", 1) && fake.logged(":Qw#", 1) && fake.logged(":Qn#", 1) &&
                   fake.logged(":Qs#", 1));
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });

    fake.guide_active->store(true);
    try {
        driver->move_axis(0, 1.0);
        FAIL("MoveAxis returned success although its re-send did not start");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(std::string(ex.what()).find("MoveAxis could not keep") == std::string::npos);
    }
    REQUIRE(abort.joinable());  // the spawn hook ran: a regression fails here, not in join()
    abort.join();
    REQUIRE(fake.logged(":Qe#", 1));
    CHECK_FALSE(fake.logged(":Qe#", 2, std::chrono::milliseconds(200)));  // the AbortSlew's stop only
    driver->set_connected(false);
}

// #1458: a newer MoveAxis that went out while the refused start was still
// in the slot owns the motion: the refused call reports the refusal as it
// came and stops nothing.
TEST_CASE("OnStep Telescope Driver - a refused re-send stops nothing after a newer MoveAxis",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    // The first start waits until the newer MoveAxis went out, then fails;
    // the starts after it get a real thread.
    std::mutex latch_mutex;
    std::condition_variable latch_cv;
    bool released = false;
    std::atomic<int> starts{0};
    std::atomic<std::thread::id> resend_thread{};  // the newer move's re-send body
    alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_resend_spawn.set(
        [&](std::function<void()> body) -> std::thread {
            if (starts.fetch_add(1) == 0) {
                std::unique_lock<std::mutex> lock(latch_mutex);
                latch_cv.wait(lock, [&] { return released; });
                throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
            }
            std::thread resend(std::move(body));
            resend_thread.store(resend.get_id());
            return resend;
        });

    fake.guide_active->store(true);
    std::exception_ptr first_error;
    std::exception_ptr newer_error;
    std::thread first([&] {
        try {
            driver->move_axis(0, 1.0);
        } catch (...) {
            first_error = std::current_exception();  // Catch2 asserts only on the test thread
        }
    });
    std::thread newer([&] {
        // Bounded: a first start that fails before the spawn never counts, and the case must fail, not hang.
        if (!alpacacore::test::wait_until([&] { return starts.load() != 0; }, std::chrono::seconds(5))) {
            return;
        }
        try {
            driver->move_axis(1, 1.0);
        } catch (...) {
            newer_error = std::current_exception();
        }
    });
    CHECK(fake.logged(":Mn#", 1));  // the newer move went out (and bumped) while the first start waits
    {
        std::lock_guard<std::mutex> lock(latch_mutex);
        released = true;
    }
    latch_cv.notify_all();
    first.join();
    newer.join();
    CHECK_FALSE(newer_error);
    REQUIRE(first_error);
    try {
        std::rethrow_exception(first_error);
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(std::string(ex.what()).find("could not start a background thread") != std::string::npos);
        CHECK(std::string(ex.what()).find("could not keep the move going") == std::string::npos);
    }
    CHECK(fake.count(":Qe#") == 0);
    CHECK(fake.count(":Qw#") == 0);
    // The re-send body reads the clock for its wait, then registers it: a step between the two is lost to it.
    // resend_tick() steps once any task waits (the cap body may be first), so wait for the re-send body by name.
    REQUIRE(fake.clock.wait_for_waiter_thread(resend_thread.load(), std::chrono::seconds(5)));
    fake.resend_tick();
    CHECK(fake.logged(":Mn#", 2));  // the newer move keeps its re-send
    driver->move_axis(1, 0.0);
    driver->set_connected(false);
}

// #1461: a pulse guide ('G') hides 'g', so a first tick that sees 'G' and no
// 'g' does not end the body: the move is re-sent once the pulse is over.
TEST_CASE("OnStep Telescope Driver - a pulse guide at the first re-send tick does not end the re-send",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    fake.guide_active->store(true);
    fake.pulse_guide->store(true);  // 'G' and no 'g' from the start
    fake.start_move(*driver, 0, 1.0);
    fake.resend_tick();
    fake.pulse_guide->store(false);
    fake.resend_tick();  // the body still waits for it
    CHECK(fake.logged(":Me#", 2));

    driver->move_axis(0, 0.0);
    driver->set_connected(false);
}

// #1459: a MoveAxis(axis, 0) whose stop cannot be sent still ends that axis's
// re-send (the flag drops before the stop), so no tick runs for it later. The
// controller hangs up as the stop arrives, after the call's connection check,
// which loses the link (#2220).
TEST_CASE("OnStep Telescope Driver - a MoveAxis stop that cannot be sent still ends the re-send",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    WarnCounter resend_warns("MoveAxis re-send");

    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    fake.resend_tick();
    REQUIRE(fake.logged(":Me#", 2));
    fake.server.hang_up_on(":Qe#");
    require_alpaca_error([&]() { driver->move_axis(0, 0.0); }, alpacacore::AlpacaError::DriverException);
    fake.advance(std::chrono::seconds(14));  // two intervals: no tick may run
    CHECK(resend_warns.count() == 0);
    driver->set_connected(false);
}

// #1459: a MoveAxis whose command cannot be sent drops its own axis's
// earlier move from the re-send first, so the old direction is not kept
// going for a move the client changed. The controller hangs up as the new
// move's rate arrives, after the call's connection check (#2220).
TEST_CASE("OnStep Telescope Driver - a MoveAxis that cannot be sent ends its axis's earlier re-send",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    WarnCounter resend_warns("MoveAxis re-send");

    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    fake.resend_tick();
    REQUIRE(fake.logged(":Me#", 2));
    fake.server.hang_up_on(":RA");
    require_alpaca_error([&]() { driver->move_axis(0, -1.0); }, alpacacore::AlpacaError::NotConnected);
    fake.advance(std::chrono::seconds(14));  // two intervals: no tick may run
    CHECK(resend_warns.count() == 0);
    driver->set_connected(false);
}

// #2220 (decision 0009 rule 2a): a MoveAxis on one axis that meets a hangup of
// the TCP link loses the link, so the other axis's re-send ends with it: its
// next tick sends nothing on a link that is gone, and Connected reads false.
// (Before #2220 a dropped TCP link failed the write with the link still read as
// alive, and this case showed the other axis's re-send kept running, #1459. No
// fake fails a send without a loss now, so that half is reviewed, not tested.)
TEST_CASE("OnStep Telescope Driver - a MoveAxis that meets a hangup ends the other axis's re-send with the link",
          "[onstep][telescope][unit][network]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    fake.resend_tick();
    REQUIRE(fake.logged(":Me#", 2));
    WarnCounter resend_warns("MoveAxis re-send");  // a re-send tick that outlives the link logs it skipped
    fake.server.hang_up_on(":RE");
    require_alpaca_error([&]() { driver->move_axis(1, 1.0); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    fake.advance(std::chrono::seconds(14));  // axis 0 was due twice: the re-send ended with the link
    CHECK(resend_warns.count() == 0);
    CHECK(fake.count(":Me#") == 2);
    driver->set_connected(false);
}

// #781: AbortSlew swallowed every direction stop and then cleared Slewing, so a
// stop lost on a dead link read as a clean abort while the mount kept moving.
// A failed stop must surface as DriverException after every stop was tried, and
// must leave Slewing alone; the success path keeps clearing it.
TEST_CASE("OnStep Telescope Driver - AbortSlew reports a stop it could not send", "[onstep][telescope][unit]") {
    auto log = std::make_shared<std::vector<std::string>>();
    auto log_mutex = std::make_shared<std::mutex>();
    FramedServer server([log, log_mutex](const std::string& chunk) {
        {
            std::lock_guard<std::mutex> lock(*log_mutex);
            log->push_back(chunk);
        }
        if (chunk.rfind(":SL", 0) == 0 || chunk.rfind(":SC", 0) == 0 || chunk.rfind(":SG", 0) == 0) {
            return std::string("1");
        }
        if (chunk.rfind(":GU", 0) == 0) {
            return std::string("nNp#");
        }
        return std::string("0#");
    });
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    driver->move_axis(0, 1.0);
    REQUIRE(driver->get_slewing());

    SECTION("success clears Slewing and sends the abort and all four stops") {
        REQUIRE(server.wait_received());  // the MoveAxis commands have no reply
        {
            std::lock_guard<std::mutex> lock(*log_mutex);
            log->clear();
        }
        REQUIRE_NOTHROW(driver->abort_slew());
        // #3907: true until a :GU# read since the stops shows no motion.
        CHECK(alpacacore::test::wait_until([&] { return !driver->get_slewing(); }, std::chrono::seconds(10)));
        REQUIRE(server.wait_received());
        std::lock_guard<std::mutex> lock(*log_mutex);
        const auto count = [&](const char* needle) {
            return std::count_if(log->begin(), log->end(),
                                 [&](const std::string& c) { return c.find(needle) != std::string::npos; });
        };
        CHECK(count(":Q#") == 1);
        CHECK(count(":Qe#") >= 1);
        CHECK(count(":Qw#") >= 1);
        CHECK(count(":Qn#") >= 1);
        CHECK(count(":Qs#") >= 1);
    }

    SECTION("a hangup at the first stop throws DriverException and never reads Slewing false") {
        // After the call's connection check: the :Q# drain meets the hangup, the link is lost (#2220) and the
        // per-axis stops cannot be sent either.
        server.hang_up_on(":Q#");
        try {
            driver->abort_slew();
            FAIL("AbortSlew returned success although the stops could not be sent");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(ex.what()).rfind("AbortSlew stop failed: ", 0) == 0);
        }
        CHECK_FALSE(driver->get_connected());
        require_alpaca_error([&]() { (void)driver->get_slewing(); }, alpacacore::AlpacaError::NotConnected);
    }

    driver->set_connected(false);
}

// #3062: over TCP each blind stop waited a whole 200 ms read slice for a stray ack, so AbortSlew's five stops
// alone took 1 s, ConformU's AbortSlew response limit. Only the last stop now waits, and its window covers the
// acks of the stops before it; an ack that comes after that window is still dropped before the next command,
// as tcflush() does on serial.
TEST_CASE("OnStep Telescope Driver - AbortSlew over TCP keeps its stops and the next reply's framing",
          "[onstep][telescope][unit]") {
    const alpacacore::test::ProductionOnStepReadSlice production_slice;  // the case times the 200 ms TCP slice
    auto log = std::make_shared<std::vector<std::string>>();
    auto log_mutex = std::make_shared<std::mutex>();
    FramedServer server([log, log_mutex](const std::string& chunk) {
        {
            std::lock_guard<std::mutex> lock(*log_mutex);
            log->push_back(chunk);
        }
        if (chunk.rfind(":SL", 0) == 0 || chunk.rfind(":SC", 0) == 0 || chunk.rfind(":SG", 0) == 0) {
            return std::string("1");
        }
        if (chunk.rfind(":GU", 0) == 0) {
            return std::string("nNp#");
        }
        if (chunk.rfind(":GR", 0) == 0) {
            return std::string("12:34:56#");
        }
        if (chunk.rfind(":Q", 0) == 0 || chunk.rfind(":M", 0) == 0 || chunk.rfind(":R", 0) == 0) {
            return std::string();  // the stops and moves are not acked
        }
        return std::string("0#");
    });
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    driver->move_axis(0, 1.0);
    REQUIRE(driver->get_slewing());
    REQUIRE(server.wait_received());  // the MoveAxis commands have no reply
    {
        std::lock_guard<std::mutex> lock(*log_mutex);
        log->clear();
    }

    // Five 200 ms first-byte waits cannot end before 1 s, so the old path fails this whatever the load.
    const auto start = std::chrono::steady_clock::now();
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(1));

    // An ack the mount sends after the stops' drain window is not taken as the next command's reply.
    server.push("0#");
    CHECK(driver->command_string(":GR#", false) == "12:34:56");

    std::lock_guard<std::mutex> lock(*log_mutex);
    std::string wire;
    for (const auto& chunk : *log) wire += chunk;
    for (const char* stop : {":Q#", ":Qn#", ":Qs#", ":Qe#", ":Qw#"}) {
        CAPTURE(stop);
        CHECK(wire.find(stop) != std::string::npos);
    }
}

TEST_CASE("OnStep protocol wrapper - a reply-bearing TCP command waits for a deferred stop acknowledgement",
          "[onstep][telescope][unit]") {
    const alpacacore::test::ProductionOnStepReadSlice production_slice;  // the case times the 200 ms TCP slice
    std::promise<void> stop_received;
    auto received = stop_received.get_future();
    alpacacore::test::FakeMountServer server([&](const std::string& chunk) {
        if (chunk == ":Q#") {
            stop_received.set_value();
            // Read the next command during the delayed stop reply, as a busy mount can do.
            std::this_thread::sleep_for(std::chrono::milliseconds(40));
            return std::string("0#");
        }
        return std::string("OnStepX#");
    });
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    alpacacore::vendor::onstep::OnStepProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(conn));
    const auto start = std::chrono::steady_clock::now();
    wrapper.abort_slew(false);
    REQUIRE(received.wait_for(std::chrono::seconds(2)) == std::future_status::ready);
    CHECK(wrapper.get_product_name() == "OnStepX");
    CHECK(std::chrono::steady_clock::now() - start >= std::chrono::milliseconds(200));
}

TEST_CASE("OnStep protocol wrapper - :GU# pier side is T/W/o and not the mount-type E", "[onstep][telescope][unit]") {
    auto status_mutex = std::make_shared<std::mutex>();
    auto reply = std::make_shared<std::string>();
    alpacacore::test::FakeMountServer server([reply, status_mutex](const std::string& chunk) {
        if (chunk.rfind(":GU", 0) == 0) {
            std::lock_guard<std::mutex> lock(*status_mutex);
            return *reply;
        }
        return std::string("0#");
    });
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    alpacacore::vendor::onstep::OnStepProtocolWrapper wrapper;  // a link of its own, outside the registry (#2223)
    REQUIRE(wrapper.connect(conn));
    // Disconnect on every exit, so a throw here leaves no port open.
    struct DisconnectOnExit {
        alpacacore::vendor::onstep::OnStepProtocolWrapper& w;
        ~DisconnectOnExit() { w.disconnect(); }
    } disconnect_on_exit{wrapper};

    const auto status_for = [&](const std::string& raw) {
        {
            std::lock_guard<std::mutex> lock(*status_mutex);
            *reply = raw + "#";
        }
        return wrapper.get_status();
    };

    // Real TeSeek HM-17 (OnStepX 10.23a) replies.
    auto west = status_for("nNpEW180");
    CHECK(west.side_of_pier == 1);
    CHECK_FALSE(west.is_tracking);
    CHECK_FALSE(west.is_slewing);

    auto east = status_for("nNpET1:0");
    CHECK(east.side_of_pier == 0);

    auto parked = status_for("nNPHEo180");
    CHECK(parked.side_of_pier == -1);
    CHECK(parked.is_parked);
    CHECK(parked.is_at_home);

    auto tracking_east = status_for("NpET180");
    CHECK(tracking_east.side_of_pier == 0);
    CHECK(tracking_east.is_tracking);
}

// Falsified by: is_gem reading anything but the uppercase mount-type letter 'E' (#2179), or mount_type mapping
// E/K/A/L/none to the wrong value (#2214).
TEST_CASE("OnStep protocol wrapper - :GU# mount type E is a German mount", "[onstep][telescope][unit][pierside]") {
    auto reply = std::make_shared<std::string>();
    auto reply_mutex = std::make_shared<std::mutex>();
    alpacacore::test::FakeMountServer server([reply, reply_mutex](const std::string& chunk) {
        if (chunk.rfind(":GU", 0) == 0) {
            std::lock_guard<std::mutex> lock(*reply_mutex);
            return *reply;
        }
        return std::string("0#");
    });
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    alpacacore::vendor::onstep::OnStepProtocolWrapper wrapper;  // a link of its own, outside the registry (#2223)
    REQUIRE(wrapper.connect(conn));
    struct DisconnectOnExit {
        alpacacore::vendor::onstep::OnStepProtocolWrapper& w;
        ~DisconnectOnExit() { w.disconnect(); }
    } disconnect_on_exit{wrapper};
    const auto status_of = [&](const std::string& raw) {
        {
            std::lock_guard<std::mutex> lock(*reply_mutex);
            *reply = raw + "#";
        }
        return wrapper.get_status();
    };

    using alpacacore::vendor::onstep::MountType;
    const auto is_gem = [&](const std::string& raw) { return status_of(raw).is_gem; };
    CHECK(is_gem("nNpEW180"));
    CHECK(is_gem("NpET1:0"));
    CHECK(is_gem("nNPHEo180"));
    CHECK_FALSE(is_gem("nNpKo180"));  // fork
    CHECK_FALSE(is_gem("nNpAo180"));  // alt-az
    CHECK_FALSE(is_gem("nNpLo180"));  // alt-alt
    CHECK_FALSE(is_gem("Np180"));     // no type sent

    // The mount type behind is_gem (#2214).
    CHECK(status_of("nNpEW180").mount_type == MountType::GermanEquatorial);
    CHECK(status_of("nNpKo180").mount_type == MountType::Fork);
    CHECK(status_of("nNpAo180").mount_type == MountType::AltAz);
    CHECK(status_of("nNpLo180").mount_type == MountType::AltAlt);
    CHECK(status_of("Np180").mount_type == MountType::Unknown);
}

// #2296: the general error is '0' + code in the last of the three trailing code characters (OnStepX
// Status.command.cpp, OnStep 4.x Command.ino), so 10-15 are ':' to '?' (12, above the overhead limit, is '<'); a
// reply without the three reads as no error (-1). 'F' replaces p/I/P when a park failed.
TEST_CASE("OnStep protocol wrapper - :GU# general error is the last code character and F is a failed park",
          "[onstep][telescope][unit][limit-stop]") {
    auto reply = std::make_shared<std::string>();
    auto reply_mutex = std::make_shared<std::mutex>();
    alpacacore::test::FakeMountServer server([reply, reply_mutex](const std::string& chunk) {
        if (chunk.rfind(":GU", 0) == 0) {
            std::lock_guard<std::mutex> lock(*reply_mutex);
            return *reply;
        }
        return std::string("0#");
    });
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    alpacacore::vendor::onstep::OnStepProtocolWrapper wrapper;  // a link of its own, outside the registry (#2223)
    REQUIRE(wrapper.connect(conn));
    struct DisconnectOnExit {
        alpacacore::vendor::onstep::OnStepProtocolWrapper& w;
        ~DisconnectOnExit() { w.disconnect(); }
    } disconnect_on_exit{wrapper};
    const auto status_of = [&](const std::string& raw) {
        {
            std::lock_guard<std::mutex> lock(*reply_mutex);
            *reply = raw + "#";
        }
        return wrapper.get_status();
    };

    const auto minimal = status_of("080");
    CHECK(minimal.pulse_guide_rate_select == 0);
    CHECK(minimal.general_error == 0);
    CHECK(status_of("nNpEW980").pulse_guide_rate_select == 9);
    CHECK(status_of("nNpEW:80").pulse_guide_rate_select == -1);
    CHECK(status_of("nNpEW/80").pulse_guide_rate_select == -1);
    CHECK(status_of("nNpEW1X0").general_error == -1);
    CHECK(status_of("18").general_error == -1);
    CHECK(status_of("18").pulse_guide_rate_select == -1);
    CHECK(status_of("nNpEW180").general_error == 0);
    CHECK(status_of("nNpEW182").general_error == 2);   // below the horizon limit
    CHECK(status_of("nNpET1:7").general_error == 7);   // meridian, after a guide rate of 10 (HM-17 trace shape)
    CHECK(status_of("nNpEW18<").general_error == 12);  // above the overhead limit
    CHECK(status_of("nNpEW18?").general_error == 15);
    CHECK(status_of("nNpEW").general_error == -1);  // no code characters
    CHECK(status_of("nNpEW1").general_error == -1);
    CHECK(status_of("nNpH").general_error == -1);

    const auto failed = status_of("nNFEW180");
    CHECK(failed.is_park_failed);
    CHECK_FALSE(failed.is_parked);
    CHECK_FALSE(failed.is_parking);
    CHECK_FALSE(status_of("nNPHEo180").is_park_failed);
    CHECK_FALSE(status_of("nNpEW180").is_park_failed);
}

// The settings reads are strict: a reply that does not parse is unknown, never a guess (#2179).
// Falsified by: a parser that takes a prefix ("60x"), an empty reply, or a "<n> N" with another suffix.
TEST_CASE("OnStep protocol wrapper - the pier-side settings parse strictly", "[onstep][telescope][unit][pierside]") {
    auto replies = std::make_shared<std::map<std::string, std::string>>();
    auto reply_mutex = std::make_shared<std::mutex>();
    alpacacore::test::FakeMountServer server([replies, reply_mutex](const std::string& chunk) {
        std::lock_guard<std::mutex> lock(*reply_mutex);
        const auto found = replies->find(chunk.substr(0, 6));
        return found == replies->end() ? std::string("0#") : found->second;
    });
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    alpacacore::vendor::onstep::OnStepProtocolWrapper wrapper;  // a link of its own, outside the registry (#2223)
    REQUIRE(wrapper.connect(conn));
    struct DisconnectOnExit {
        alpacacore::vendor::onstep::OnStepProtocolWrapper& w;
        ~DisconnectOnExit() { w.disconnect(); }
    } disconnect_on_exit{wrapper};
    const auto answer = [&](const std::string& command, const std::string& reply) {
        std::lock_guard<std::mutex> lock(*reply_mutex);
        (*replies)[command] = reply;
    };

    for (const char letter : {'E', 'W', 'B', 'A'}) {
        answer(":GX96#", std::string(1, letter) + "#");
        CHECK(wrapper.get_preferred_pier_side() == letter);
    }
    for (const char* bad : {"X#", "BB#", "#", "b#", "0#"}) {
        answer(":GX96#", bad);
        CHECK_FALSE(wrapper.get_preferred_pier_side().has_value());
    }

    for (const char* on : {"0#", "1#", "2#"}) {
        answer(":GX94#", on);
        CHECK(wrapper.get_pier_flips_enabled() == true);
    }
    for (const char* off : {"0 N#", "1 N#", "2 N#"}) {
        answer(":GX94#", off);
        CHECK(wrapper.get_pier_flips_enabled() == false);
    }
    for (const char* bad : {"3#", "2 X#", "2N#", "2  N#", "#", "x#", "12#"}) {
        answer(":GX94#", bad);
        CHECK_FALSE(wrapper.get_pier_flips_enabled().has_value());
    }

    for (const auto& [reply, expected] : std::vector<std::pair<const char*, int>>{
             {"60#", 60}, {"0#", 0}, {"-15#", -15}, {"+10#", 10}, {"180#", 180}, {"-180#", -180}}) {
        answer(":GXE9#", reply);
        answer(":GXEA#", reply);
        answer(":GXEe#", reply);
        answer(":GXEw#", reply);
        CHECK(wrapper.get_meridian_limit_minutes(true) == expected);
        CHECK(wrapper.get_meridian_limit_minutes(false) == expected);
        CHECK(wrapper.get_axis1_limit_degrees(false) == expected);
        CHECK(wrapper.get_axis1_limit_degrees(true) == expected);
    }
    for (const char* bad : {"#", "60x#", "x60#", "6 0#", "-#", "1.5#", "1234567#"}) {
        answer(":GXE9#", bad);
        answer(":GXEw#", bad);
        CHECK_FALSE(wrapper.get_meridian_limit_minutes(true).has_value());
        CHECK_FALSE(wrapper.get_axis1_limit_degrees(true).has_value());
    }

    // The flip GOTO reads a bare digit, like :MS#.
    answer(":MNe#", "0");
    CHECK(wrapper.goto_current_position_on_side('e') == "0");
    answer(":MNw#", "6");
    CHECK(wrapper.goto_current_position_on_side('w') == "6");
    answer(":MNe#", "");  // no reply: empty here; the driver fails a flip with no reply as a timeout (DriverException)
    CHECK(wrapper.goto_current_position_on_side('e').empty());
}

TEST_CASE("OnStep protocol wrapper - a long reply costs no time per character", "[onstep][telescope][unit]") {
    // The fake answers at once, so the wire adds nothing: what is measured is
    // the read loop. A pause after every character costs 10 ms each (#1242).
    const std::string long_reply(60, 'x');
    alpacacore::test::FakeMountServer server([long_reply](const std::string&) { return long_reply + "#"; });
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 2000;
    alpacacore::vendor::onstep::OnStepProtocolWrapper wrapper;  // a link of its own, outside the registry (#2223)
    REQUIRE(wrapper.connect(conn));
    struct DisconnectOnExit {
        alpacacore::vendor::onstep::OnStepProtocolWrapper& w;
        ~DisconnectOnExit() { w.disconnect(); }
    } disconnect_on_exit{wrapper};

    const auto started = std::chrono::steady_clock::now();
    const std::string reply = wrapper.send_command(":GVP#");
    const auto elapsed = std::chrono::steady_clock::now() - started;

    CHECK(reply == long_reply);
    // 60 characters at 10 ms each would take 600 ms; the bound leaves room
    // for a slow sanitizer build.
    CHECK(elapsed < std::chrono::milliseconds(200));
}

namespace {

// The scripted fake as an OnStep 4.x, not at home or parked, in the state `status` names (:GU#). The driver sends a 4.x
// mount :ST60.164275# to track, which the cases here count, where OnStepX gets :Te#.
std::shared_ptr<ScriptedOnStep> onstep4_mount(const char* status) {
    return std::make_shared<ScriptedOnStep>(alpacacore::test::OnStepScenario{.product = "On-Step",
                                                                             .version = "4.24s",
                                                                             .coordinate_mode = "0",
                                                                             .status = status,
                                                                             .local_time = "10:20:30",
                                                                             .local_date = "10/28/26",
                                                                             .utc_offset = "+00:00"});
}

// The driver runs on `clock` (decision 0005): moves virtual time past the
// slew grace and takes one status-poll tick (#1783: the poll fetches the
// scripted in-progress status with a :GU#; the getters read its frame), so
// the driver has seen the slew running and will notice its end. Call right
// after set_status().
void observe_slewing(alpacacore::TelescopeDriver& driver, ScriptedOnStep& mount,
                     alpacacore::test::FakeTaskClock& clock) {
    const std::size_t polls_before = mount.count(":GU#");
    clock.advance(std::chrono::milliseconds(2100));
    (void)clock.wait_for_woken_settled(std::chrono::seconds(5));
    REQUIRE(alpacacore::vendor::onstep::poll_status_now_for_testing(driver));
    REQUIRE(driver.get_slewing());
    REQUIRE(mount.count(":GU#") > polls_before);
}

// Moves virtual time past the slew grace and takes one poll tick; true when Slewing then reads false.
bool wait_slew_done(alpacacore::TelescopeDriver& driver, alpacacore::test::FakeTaskClock& clock) {
    clock.advance(std::chrono::milliseconds(2100));
    (void)clock.wait_for_woken_settled(std::chrono::seconds(5));
    REQUIRE(alpacacore::vendor::onstep::poll_status_now_for_testing(driver));
    return !driver.get_slewing();
}

// Runs a synchronous slew on a thread and steps `clock` in the driver's 250 ms
// poll steps until it returns. `while_polling` runs once, after the slew's first
// poll wait has begun. The slew's exception, if any, is rethrown here.
void run_synchronous_slew(alpacacore::test::FakeTaskClock& clock, const std::function<void()>& slew,
                          const std::function<void()>& while_polling = {}) {
    std::exception_ptr error;
    std::atomic<bool> done{false};
    std::thread runner([&] {
        try {
            slew();
        } catch (...) {
            error = std::current_exception();  // Catch2 asserts only on the test thread
        }
        done = true;
    });
    bool first = true;
    const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    while (!done && std::chrono::steady_clock::now() < give_up) {
        if (!clock.wait_for_waiters(1, std::chrono::milliseconds(50))) {
            continue;  // the slew is talking to the mount, or has returned
        }
        if (first && while_polling) {
            while_polling();
        }
        first = false;
        clock.advance(std::chrono::milliseconds(250));
        (void)clock.wait_for_woken_settled(std::chrono::seconds(5));
    }
    alpacacore::test::join_or_abort(runner, [&] { return done.load(); }, clock, std::chrono::milliseconds(250));
    CHECK(done);
    if (error) {
        std::rethrow_exception(error);
    }
}

// The Park and FindHome bodies a case follows (track_bodies()): how many run, counted before each thread exists,
// and their threads, so a stepping loop can tell a body that waits on the clock from one at work or ended.
struct ParkHomeBodies {
    std::mutex mutex;
    int running = 0;
    std::set<std::thread::id> live;

    bool none_runs() {
        std::lock_guard<std::mutex> lock(mutex);
        return running == 0;
    }
    bool one_waits(const alpacacore::test::FakeTaskClock& clock) {
        std::set<std::thread::id> threads;
        {
            std::lock_guard<std::mutex> lock(mutex);
            threads = live;
        }
        const auto waiting = clock.waiter_threads();
        return std::any_of(threads.begin(), threads.end(), [&](const auto& id) { return waiting.count(id) != 0; });
    }
};

// #1430: a scripted OnStepX 10.23a for Park and FindHome. A stop (:Q...) ends
// the guide move, GOTO, home or pulse guide after `brake_ms` of braking ('g',
// no 'N', 'h' or 'G' stays until then); :hP# and :hC# are refused with
// CE_SLEW_IN_MOTION (22) while any of them shows (Park::request,
// Home::request), or while
// `refuse_in_motion` refusals are left, or with `refuse_code`; :GE# answers
// the code of the command before it, which any other command resets, as
// OnStepX does (ProcessCmds.cpp).
struct ParkHomeFake {
    // One per case: a Park or FindHome body that deadlocks or spins holding the state lock blocks the case's next
    // Slewing read or Disconnect, which no wait in the case can bound. The case then fails in 60 s, not at Mull's
    // timeout (#3274); a passing case ends long before.
    alpacacore::test::CaseWatchdog watchdog{std::chrono::seconds(60)};
    std::mutex mutex;
    std::vector<std::string> log;
    std::string version = "10.23a";
    bool guide_active = false;
    bool goto_active = false;
    bool parking = false;
    bool homing = false;
    bool pulse_active = false;     // 'G'; a pulse guide ends only on a stop here
    bool sends_g = true;           // false: firmware without 'g' in :GU#
    bool tracking = true;          // false: 'n' in :GU#
    bool home_ack_25 = false;      // :hC# accepted with :GE# 25 instead of 0
    bool park_zero_ok = false;     // :hP# accepted, reply reads '0', :GE# 00
    bool park_runs = false;        // :hP# accepted: the park runs ('I' and a GOTO) until the case ends it
    char goto_reply = '0';         // the :MS# digit; anything but '0' refuses the GOTO
    std::string ge_reply;          // non-empty: :GE# answers this instead of the code
    bool silent_after_ge = false;  // goes silent once it has answered a :GE#
    int brake_ms = 300;
    // Every driver timer and this fake's braking run on it (decision 0005).
    alpacacore::test::FakeTaskClock clock;
    alpacacore::util::TaskClock::clock::time_point stop_at{};
    bool stopping = false;
    int refuse_in_motion = 0;
    int refuse_code = 0;
    bool parked = false;
    bool has_ge = true;           // false: firmware without :GE# (answers like an unknown command)
    bool garbled_accept = false;  // :hP# accepted, but its reply reads as '0'
    bool silent = false;          // a mount that stops answering: every command times out
    int last_error = 0;
    // The fake time of the first :hP# or :hC#, and of every :hP#.
    std::optional<alpacacore::util::TaskClock::clock::time_point> first_try_at;
    std::vector<alpacacore::util::TaskClock::clock::time_point> park_tries;
    // Set by track_bodies(): settle() and run_clock() step on the body itself.
    std::shared_ptr<ParkHomeBodies> bodies;
    alpacacore::test::FakeMountServer::Source source;
    // One command per answer(), also when the server reads two commands in one chunk.
    const alpacacore::test::FakeMountServer::Responder framed =
        alpacacore::test::FakeMountServer::hash_terminated([this](const std::string& c) { return answer(c); });

    void settle_locked() {
        if (stopping && clock.now() - stop_at >= std::chrono::milliseconds(brake_ms)) {
            guide_active = false;
            goto_active = false;
            homing = false;
            parking = false;  // OnStepX: :Q# aborts a park (Park::requestAborted())
            pulse_active = false;
            stopping = false;
        }
    }
    bool g_locked() {
        settle_locked();
        return guide_active;
    }
    // count() and first() first wait until the fake has every command the driver sent, as ScriptedOnStep::count() does.
    std::size_t count(const std::string& needle) {
        source.wait_received();
        std::lock_guard<std::mutex> lock(mutex);
        return static_cast<std::size_t>(std::count_if(
            log.begin(), log.end(), [&](const std::string& c) { return c.find(needle) != std::string::npos; }));
    }
    // Index of the first logged command containing `needle`, or log size.
    std::size_t first(const std::string& needle) {
        source.wait_received();
        std::lock_guard<std::mutex> lock(mutex);
        for (std::size_t i = 0; i < log.size(); ++i) {
            if (log[i].find(needle) != std::string::npos) return i;
        }
        return log.size();
    }
    // Refusal for :hP#/:hC#, or 0 when accepted.
    int refusal_locked() {
        if (parking) return 18;  // OnStepX: a home during a park, "mount parked or parking"; the park runs on
        if (g_locked() || goto_active || homing || pulse_active) return 22;
        if (refuse_in_motion > 0) {
            --refuse_in_motion;
            return 22;
        }
        return refuse_code;
    }
    std::string reply(const std::string& chunk) {
        source.note();
        return framed(chunk);
    }
    std::string answer(const std::string& chunk) {
        std::lock_guard<std::mutex> lock(mutex);
        log.push_back(chunk);
        if (silent) return "";
        if (chunk.rfind(":GE", 0) == 0) {
            if (!has_ge) return "0";
            if (!ge_reply.empty()) return ge_reply;
            char buf[8];
            std::snprintf(buf, sizeof(buf), "%02d#", last_error);
            if (silent_after_ge) silent = true;
            return buf;
        }
        last_error = 0;
        if (chunk.rfind(":GVN", 0) == 0) return version + "#";
        if (chunk.rfind(":GXEE", 0) == 0) return "1";
        if (chunk.rfind(":GU", 0) == 0) {
            const bool g = g_locked();
            return std::string(tracking ? "" : "n") + (goto_active ? "" : "N") +
                   (parked ? "P" : (parking ? "I" : "p")) + (g && sends_g ? "g" : "") + (pulse_active ? "G" : "") +
                   (homing ? "h" : "") + "EW180#";
        }
        if (chunk.rfind(":Q", 0) == 0) {
            if ((guide_active || goto_active || homing || parking || pulse_active) && !stopping) {
                stopping = true;
                stop_at = clock.now();
            }
            return "";
        }
        if (chunk.rfind(":MS", 0) == 0) {
            if (parking) return "4";  // OnStepX: a GOTO during a park is refused and the park runs on
            goto_active = goto_reply == '0';
            return std::string(1, goto_reply);  // a bare digit: '0' accepted
        }
        if (chunk.rfind(":M", 0) == 0 || chunk.rfind(":R", 0) == 0) {
            guide_active = guide_active || chunk.rfind(":M", 0) == 0;
            return "";
        }
        if ((chunk.rfind(":hP", 0) == 0 || chunk.rfind(":hC", 0) == 0) && !first_try_at) {
            first_try_at = clock.now();
        }
        if (chunk.rfind(":hP", 0) == 0) {
            park_tries.push_back(clock.now());
            last_error = refusal_locked();
            if (last_error == 9) parked = true;  // "already parked": the mount is parked
            if (last_error != 0) return "0";
            last_error = park_zero_ok ? 0 : 25;
            if (park_runs) {
                parking = true;
                goto_active = true;
            } else {
                parked = true;
            }
            return garbled_accept || park_zero_ok ? "0" : "1";
        }
        if (chunk.rfind(":hC", 0) == 0) {
            last_error = refusal_locked();
            if (last_error == 0 && home_ack_25) last_error = 25;
            return "";
        }
        if (chunk.rfind(":S", 0) == 0) return "1";
        return "0#";
    }
};

std::unique_ptr<alpacacore::TelescopeDriver> connect_park_home_fake(alpacacore::test::FakeMountServer& server,
                                                                    ParkHomeFake& mount) {
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    return alpacacore::vendor::onstep::create_onstep_telescope(0, conn, mount.clock);
}

// A MoveAxis whose re-send body is already waiting on the fake clock.
void start_move(alpacacore::TelescopeDriver& driver, ParkHomeFake& mount, int axis, double rate) {
    const auto before = mount.clock.wait_count();
    driver.move_axis(axis, rate);
    REQUIRE(mount.clock.wait_for_wait_count(before + 1, std::chrono::seconds(5)));
}

// Puts the Park/FindHome slot's spawn seam on `mount.bodies`, so settle() and run_clock() step on the body itself:
// a step goes out once a body waits on the clock, or at once when none runs, instead of after a real-time bound that
// guesses the body has ended (200 ms a step in settle(), 1 s in run_clock()). Call it after the connect and before
// the first Park or FindHome; a case that sets the seam itself does not call it.
void track_bodies(alpacacore::TelescopeDriver& driver, ParkHomeFake& mount) {
    auto bodies = std::make_shared<ParkHomeBodies>();
    mount.bodies = bodies;
    alpacacore::vendor::onstep::seams_for_testing(driver).park_home_spawn.set([bodies](std::function<void()> body) {
        {
            std::lock_guard<std::mutex> lock(bodies->mutex);
            ++bodies->running;
        }
        try {
            return std::thread([bodies, body = std::move(body)] {
                {
                    std::lock_guard<std::mutex> lock(bodies->mutex);
                    bodies->live.insert(std::this_thread::get_id());
                }
                struct Done {
                    ParkHomeBodies& bodies;
                    ~Done() {
                        std::lock_guard<std::mutex> lock(bodies.mutex);
                        bodies.live.erase(std::this_thread::get_id());
                        --bodies.running;
                    }
                } done{*bodies};
                body();
            });
        } catch (...) {
            std::lock_guard<std::mutex> lock(bodies->mutex);
            --bodies->running;
            throw;
        }
    });
}

// The background part of a Park or FindHome (#1430) runs on the fake clock:
// advance it in `step`s until Slewing reads false, so the stop, the settle
// wait and the retries run without a sleep for a driver timer (decision 0005
// rule 2). Slewing raises a refusal the body kept, which this rethrows.
// `waits_before` is mount.clock.wait_count() read before the Park or FindHome
// call. A MoveAxis re-send waiter can still sit on the clock after that call,
// so the rendezvous counts the body's own waits: step n goes out once wait
// number n after `waits_before` is registered.
void settle(ParkHomeFake& mount, alpacacore::TelescopeDriver& driver, std::uint64_t waits_before,
            std::chrono::milliseconds step = std::chrono::milliseconds(100)) {
    const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    if (mount.bodies) {
        // track_bodies(): each step waits for a body to wait on the clock, so none lands while it works, a 1 s
        // :GE# timeout included; once none runs, Slewing waits for the status poll, which the steps wake.
        while (driver.get_slewing()) {
            REQUIRE(std::chrono::steady_clock::now() < give_up);
            REQUIRE(alpacacore::test::wait_until(
                [&] { return mount.bodies->none_runs() || mount.bodies->one_waits(mount.clock); },
                std::chrono::seconds(10)));
            mount.clock.advance(step);
            REQUIRE(mount.clock.wait_for_woken_settled(std::chrono::seconds(5)));
        }
        return;
    }
    std::uint64_t waits_wanted = waits_before;
    while (driver.get_slewing()) {
        REQUIRE(std::chrono::steady_clock::now() < give_up);
        // Let the body reach its next wait first, so no step lands while it
        // works. A body past its last wait (the mount still slews on the
        // clock) registers none: advance after the bound, and count from the
        // waits seen so far.
        if (mount.clock.wait_for_wait_count(waits_wanted + 1, std::chrono::milliseconds(200))) {
            ++waits_wanted;
        } else {
            waits_wanted = mount.clock.wait_count();
        }
        mount.clock.advance(step);
        REQUIRE(mount.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
}

// A Park or FindHome as a client sees it: the call (which throws a refusal it
// can decide at once), then Slewing until the background part ends.
void on_clock(ParkHomeFake& mount, alpacacore::TelescopeDriver& driver, const std::function<void()>& call,
              std::chrono::milliseconds step = std::chrono::milliseconds(100)) {
    const auto waits_before = mount.clock.wait_count();
    call();
    settle(mount, driver, waits_before, step);
}

}  // namespace

// #1430 (HM-17, 2026-10-20): MoveAxis(1, 0) and Park at once returned success
// and the mount never parked: OnStepX refuses a park while the axis brakes.
// Park now stops any motion, waits until the mount shows none, and parks.
TEST_CASE("OnStep Telescope Driver - Park during a MoveAxis stops the move and parks", "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    start_move(*driver, *mount, 0, 1.0);
    const auto t0 = mount->clock.now();
    REQUIRE_NOTHROW(on_clock(*mount, *driver, [&] { driver->park(); }));
    REQUIRE(mount->first_try_at);
    // Braking ends at 300 ms; with 100 ms polls the park goes out at the first
    // poll that finds the mount still.
    CHECK(mount->first_try_at.value_or(t0 + std::chrono::hours(1)) - t0 < std::chrono::milliseconds(400));
    CHECK(mount->first(":Qe#") < mount->first(":hP#"));  // stopped before the park
    CHECK(mount->count(":hP#") >= 1);
    const auto moves = mount->count(":Me#");
    mount->clock.advance(std::chrono::seconds(7));  // past the re-send interval
    (void)mount->clock.wait_for_woken_settled(std::chrono::seconds(5));
    CHECK(mount->count(":Me#") == moves);  // the re-send ended with the move

    driver->set_connected(false);
}

// Connected to OnStep 4.x, the settings it does not offer keep their capability answers (disconnected: NotConnected,
// above). The rate offsets are an OnStepX feature (#2214); SyncToAltAz is offered on both.
TEST_CASE("OnStep Telescope Driver - connected unsupported setters keep their NotImplemented answers",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->version = "4.24s";
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    namespace AlpacaError = alpacacore::AlpacaError;
    require_alpaca_error([&]() { driver->set_guide_rate({0.001, 0.001}); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&]() { driver->set_side_of_pier(0); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&]() { driver->set_declination_rate(1.0); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&]() { driver->set_right_ascension_rate(1.0); }, AlpacaError::PropertyNotImplemented);
    CHECK(driver->get_tracking_rates() == std::vector<int>{0});
    CHECK(driver->get_can_sync_alt_az());
    driver->set_connected(false);
}

TEST_CASE("OnStep Telescope Driver - Park is retried while the mount reports it still in motion",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->refuse_in_motion = 2;
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    REQUIRE_NOTHROW(on_clock(*mount, *driver, [&] { driver->park(); }));
    CHECK(mount->count(":hP#") == 3);
    CHECK(mount->count(":GE#") == 2);
    std::lock_guard<std::mutex> lock(mount->mutex);
    REQUIRE(mount->park_tries.size() == 3);
    for (std::size_t i = 1; i < mount->park_tries.size(); ++i) {
        CHECK(mount->park_tries[i] - mount->park_tries[i - 1] >= std::chrono::milliseconds(200));  // paced retries
    }

    driver->set_connected(false);
}

// #1430: a :hP# reply that reads as '0' while :GE# says the park was taken
// (25) is a park in progress, not a refusal: no error, and no second :hP#,
// which OnStepX would refuse while parking.
TEST_CASE("OnStep Telescope Driver - Park taken by the mount despite a garbled reply succeeds",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->garbled_accept = true;
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    REQUIRE_NOTHROW(on_clock(*mount, *driver, [&] { driver->park(); }));
    CHECK(mount->count(":hP#") == 1);
    CHECK(mount->count(":GE#") == 1);

    driver->set_connected(false);
}

// The 6 s settle and the 3 s of retries run on the task clock: a mount that
// brakes for a minute ends the Park after about 9 s of fake time. A deadline
// read from the real clock would let fake time run far past that. 1 s steps
// land on both deadlines exactly, with three tries (6, 7 and 8 s) instead of
// sixteen, each waiting out the 100 ms quiet gap of its bare-digit reply.
TEST_CASE("OnStep Telescope Driver - Park gives up when the mount does not stop in time", "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->brake_ms = 60000;
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    track_bodies(*driver, *mount);

    start_move(*driver, *mount, 0, 1.0);
    const auto t0 = mount->clock.now();
    try {
        on_clock(*mount, *driver, [&] { driver->park(); }, std::chrono::seconds(1));
        FAIL("Park returned success although the mount never stopped");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
        CHECK(std::string(ex.what()).find("in motion") != std::string::npos);
    }
    const auto elapsed = mount->clock.now() - t0;
    CHECK(elapsed >= std::chrono::seconds(9));
    CHECK(elapsed < std::chrono::seconds(10));
    CHECK(mount->count(":hP#") >= 1);

    driver->set_connected(false);
}

TEST_CASE("OnStep Telescope Driver - Park reports why the mount refused it", "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->refuse_code = 12;  // CE_NO_PARK_POSITION_SET
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    try {
        on_clock(*mount, *driver, [&] { driver->park(); });
        FAIL("Park returned success although the mount refused it");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
        CHECK(std::string(ex.what()).find("no park position set") != std::string::npos);
    }
    CHECK(mount->count(":hP#") == 1);  // not a motion refusal: no retry
    CHECK(mount->count(":Q") == 0);    // a still mount gets no stops

    driver->set_connected(false);
}

TEST_CASE("OnStep Telescope Driver - FindHome reports why the mount refused it", "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->refuse_code = 20;  // CE_SLEW_ERR_OUTSIDE_LIMITS
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    try {
        on_clock(*mount, *driver, [&] { driver->find_home(); });
        FAIL("FindHome returned success although the mount refused it");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
        CHECK(std::string(ex.what()).find("outside configured limits") != std::string::npos);
    }

    driver->set_connected(false);
}

TEST_CASE("OnStep Telescope Driver - FindHome during a MoveAxis stops the move and homes",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    start_move(*driver, *mount, 1, 1.0);
    const auto t0 = mount->clock.now();
    REQUIRE_NOTHROW(on_clock(*mount, *driver, [&] { driver->find_home(); }));
    REQUIRE(mount->first_try_at);
    CHECK(mount->first_try_at.value_or(t0 + std::chrono::hours(1)) - t0 < std::chrono::seconds(1));
    CHECK(mount->first(":Qn#") < mount->first(":hC#"));
    CHECK(mount->count(":hC#") >= 1);
    const auto moves = mount->count(":Mn#");
    mount->clock.advance(std::chrono::seconds(7));  // past the re-send interval
    (void)mount->clock.wait_for_woken_settled(std::chrono::seconds(5));
    CHECK(mount->count(":Mn#") == moves);  // the re-send ended with the move

    driver->set_connected(false);
}

// #1430: a Park while one runs ('I') and a FindHome while one runs ('h') are
// no-ops: nothing is stopped or sent.
TEST_CASE("OnStep Telescope Driver - Park while parking and FindHome while homing send nothing",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->parking = true;
    }
    REQUIRE_NOTHROW(on_clock(*mount, *driver, [&] { driver->park(); }));
    CHECK(mount->count(":hP#") == 0);
    CHECK(mount->count(":Q") == 0);
    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->parking = false;
        mount->homing = true;
    }
    // A home already running is not started again; Slewing follows its 'h' (a handset's home has no watch), so no
    // settle loop: that mount homes for ever.
    REQUIRE_NOTHROW(driver->find_home());
    CHECK(mount->count(":hC#") == 0);
    CHECK(mount->count(":Q") == 0);
    CHECK(driver->get_slewing());

    driver->set_connected(false);
}

// #1430: OnStepX refuses a park during a GOTO; Park stops the GOTO first.
TEST_CASE("OnStep Telescope Driver - Park during a GOTO stops the GOTO and parks", "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->goto_active = true;
    }
    REQUIRE_NOTHROW(on_clock(*mount, *driver, [&] { driver->park(); }));
    CHECK(mount->first(":Q#") < mount->first(":hP#"));
    CHECK(mount->count(":hP#") >= 1);

    driver->set_connected(false);
}

// The mount comes to rest between two status reads of the Park body and would take a :hQ#: it would then park where it
// stopped, and the stored park position would be lost.
// Falsified by: onstep_telescope_driver.cpp set_park() without "park_home_request_ ||".
TEST_CASE("OnStep Telescope Driver - SetPark while a Park still stops the mount is refused (#3921)",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->goto_active = true;
    }
    track_bodies(*driver, *mount);
    const auto waits_before = mount->clock.wait_count();
    REQUIRE_NOTHROW(driver->park());
    // The body itself waits for the stop: a wait count can be the status poll's, with the body yet to read :GU#.
    REQUIRE(
        alpacacore::test::wait_until([&] { return mount->bodies->one_waits(mount->clock); }, std::chrono::seconds(10)));
    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->goto_active = false;
    }
    REQUIRE(alpacacore::vendor::onstep::poll_status_now_for_testing(*driver));  // the frame shows no motion any more
    CHECK(alpacacore::test::error_code_of([&] { driver->set_park(); }) == alpacacore::AlpacaError::InvalidOperation);
    CHECK(mount->count(":hQ#") == 0);
    CHECK_NOTHROW(settle(*mount, *driver, waits_before));
    CHECK(mount->count(":hP#") >= 1);
    driver->set_connected(false);
}

// #1430 (review): OnStepX also refuses a park while a home ('h') or a pulse
// guide ('G') runs (Park::request: guide.state != GU_NONE, a home running), so
// Park stops those first too.
TEST_CASE("OnStep Telescope Driver - Park during a home stops the home and parks", "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->homing = true;
    }
    REQUIRE_NOTHROW(on_clock(*mount, *driver, [&] { driver->park(); }));
    CHECK(mount->first(":Q#") < mount->first(":hP#"));
    CHECK(mount->count(":hP#") == 1);  // accepted at once: the home had ended

    driver->set_connected(false);
}

// #1478: the :Mg[nsew]#### field holds 4 digits, so a longer PulseGuide is
// refused (InvalidValue) instead of being clamped to 9999 ms and reported as
// done; 9999 ms itself still goes out.
TEST_CASE("OnStep Telescope Driver - PulseGuide refuses a duration over 9999 ms", "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    require_alpaca_error([&] { driver->pulse_guide(0, 10000); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(mount->count(":Mg") == 0);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    REQUIRE_NOTHROW(driver->pulse_guide(0, 9999));
    CHECK(mount->count(":Mgn9999#") == 1);
    driver->set_connected(false);
}

TEST_CASE("OnStep Telescope Driver - Park during a pulse guide stops it and parks", "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->pulse_active = true;
    }
    REQUIRE_NOTHROW(on_clock(*mount, *driver, [&] { driver->park(); }));
    CHECK(mount->first(":Q#") < mount->first(":hP#"));
    CHECK(mount->count(":hP#") == 1);  // accepted at once: the pulse had ended

    driver->set_connected(false);
}

// #1430: what the mount accepts. A home with no :GE# (firmware without it)
// or with 25 counts as started, and a park whose reply reads '0' counts as
// taken when :GE# says 00.
TEST_CASE("OnStep Telescope Driver - Park and FindHome accepted without a clean reply succeed",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    track_bodies(*driver, *mount);

    SECTION("FindHome on firmware without :GE#") {
        mount->has_ge = false;
        // 1 s steps: the :GE# read waits out its 1 s timeout in real time.
        REQUIRE_NOTHROW(on_clock(*mount, *driver, [&] { driver->find_home(); }, std::chrono::seconds(1)));
        CHECK(mount->count(":hC#") == 1);
    }
    SECTION("FindHome whose :GE# reply is not a two-digit code") {
        const auto reply = GENERATE(std::string("E1#"), std::string("1E#"), std::string("123#"));
        mount->ge_reply = reply;
        REQUIRE_NOTHROW(on_clock(*mount, *driver, [&] { driver->find_home(); }));
        CHECK(mount->count(":hC#") == 1);
    }
    SECTION("FindHome answered 25") {
        mount->home_ack_25 = true;
        REQUIRE_NOTHROW(on_clock(*mount, *driver, [&] { driver->find_home(); }));
        CHECK(mount->count(":hC#") == 1);
    }
    SECTION("Park answered 0 with :GE# 00") {
        mount->park_zero_ok = true;
        REQUIRE_NOTHROW(on_clock(*mount, *driver, [&] { driver->park(); }));
        CHECK(mount->count(":hP#") == 1);
    }
    driver->set_connected(false);
}

// #1430: on firmware without 'g' only the driver knows a MoveAxis runs, so
// Park and FindHome stop it from the driver's own flags.
TEST_CASE("OnStep Telescope Driver - Park and FindHome stop a MoveAxis on firmware without 'g'",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->sends_g = false;
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    track_bodies(*driver, *mount);

    SECTION("Park, axis 0") {
        start_move(*driver, *mount, 0, 1.0);
        REQUIRE_NOTHROW(on_clock(*mount, *driver, [&] { driver->park(); }));
        CHECK(mount->first(":Qe#") < mount->first(":hP#"));
    }
    SECTION("FindHome, axis 1") {
        start_move(*driver, *mount, 1, 1.0);
        REQUIRE_NOTHROW(on_clock(*mount, *driver, [&] { driver->find_home(); }));
        CHECK(mount->first(":Qn#") < mount->first(":hC#"));
    }
    driver->set_connected(false);
}

// #1430: a Park that stopped a GOTO drops the tracking restore that GOTO
// carried, and Slewing reads false at once, even when the park is then
// refused: an AbortSlew afterwards must not restart tracking.
TEST_CASE("OnStep Telescope Driver - a GOTO stopped by Park is not resumed as a slew or a tracking restore",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    driver->slew_to_coordinates_async(12.0, 45.0);
    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->refuse_code = 12;  // CE_NO_PARK_POSITION_SET, once the GOTO is stopped
        mount->tracking = false;  // the stopped GOTO left tracking off
    }
    require_alpaca_error([&]() { on_clock(*mount, *driver, [&] { driver->park(); }); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(mount->first(":Q#") < mount->first(":hP#"));
    REQUIRE_NOTHROW(driver->abort_slew());  // drops the kept refusal
    CHECK_FALSE(driver->get_slewing());     // inside the 2 s slew grace: the stop cleared it
    CHECK(mount->count(":ST6") == 0);       // no tracking restore (:ST60.164275#) for the stopped GOTO

    driver->set_connected(false);
}

// #1430: a stop that cannot be sent fails the Park with DriverException
// before :hP#, as MoveAxis(axis, 0) and AbortSlew report theirs (#742,
// #781). The stops are blind sends, so the fake hangs up as the first stop
// arrives, after the call's connection check: the link is lost (#2220) and
// the stops after it cannot be sent.
TEST_CASE("OnStep Telescope Driver - Park reports a stop it could not send", "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    start_move(*driver, *mount, 0, 1.0);
    server.hang_up_on(":Q#");
    try {
        on_clock(*mount, *driver, [&] { driver->park(); });
        FAIL("Park returned success although the motion could not be stopped");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("could not stop the running motion first") != std::string::npos);
    }
    CHECK(mount->count(":hP#") == 0);
    // The re-send ends with the failed stop, as AbortSlew's does (#781): no
    // tick runs, so no status read fails on the lost link.
    std::atomic<int> resend_warns{0};
    {
        struct SinkGuard {
            alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
            ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
        } sink_guard;
        alpacacore::logging::set_log_sink(
            [&](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Warn && component == "OnStep" &&
                    message.find("MoveAxis re-send") != std::string_view::npos) {
                    ++resend_warns;
                }
            });
        mount->clock.advance(std::chrono::seconds(14));  // two re-send intervals
        (void)mount->clock.wait_for_woken_settled(std::chrono::seconds(5));
    }
    CHECK(resend_warns.load() == 0);
    driver->set_connected(false);
}

// #1430: each OnStepX refusal code reads as its reason (COMMAND_REFERENCE.md,
// "Command Error Codes"), and an unknown one as its number. 9 ("already
// parked") is a no-op instead (next case).
TEST_CASE("OnStep Telescope Driver - Park names every OnStepX refusal code", "[onstep][telescope][unit]") {
    const auto [code, reason] = GENERATE(table<int, std::string>({
        {8, "not parked or at home"},
        {10, "park failed"},
        {11, "not parked"},
        {12, "no park position set"},
        {13, "goto failed"},
        {15, "target below the horizon limit"},
        {16, "target above the overhead limit"},
        {17, "controller in standby"},
        {18, "mount parked or parking"},
        {19, "goto already active"},
        {20, "outside configured limits"},
        {21, "hardware fault"},
        {23, "slew error"},
        {14, "error code 14"},
    }));
    auto mount = std::make_shared<ParkHomeFake>();
    mount->refuse_code = code;
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    try {
        on_clock(*mount, *driver, [&] { driver->park(); });
        FAIL("Park returned success although the mount refused it");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
        CHECK(std::string(ex.what()).find("(" + reason + ")") != std::string::npos);
    }
    driver->set_connected(false);
}

// A Park that stops a running GOTO leaves the mount braking for a moment
// (OnStepX keeps the GOTO state about 1.6 s after :Q# on the HM-17). A slew
// sent then is refused as "GOTO running", as any slew during a GOTO is
// (#1379), and the Park goes on: the slew does not supersede it.
TEST_CASE(
    "OnStep Telescope Driver - a slew while a Park still brakes the GOTO it stopped is refused and the Park "
    "goes on",
    "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(2.0, 10.0));  // the fake runs the GOTO
    const auto waits_before = mount->clock.wait_count();
    REQUIRE_NOTHROW(driver->park());  // stops the GOTO; the body waits for the mount to settle
    try {
        driver->slew_to_coordinates_async(3.0, 20.0);
        FAIL("a slew went out while the stopped GOTO still braked");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
        CHECK(std::string(ex.what()) == "SlewToCoordinatesAsync is not allowed while a GOTO is running");
    }
    CHECK(mount->count(":MS#") == 1);  // only the first GOTO
    settle(*mount, *driver, waits_before);
    CHECK(mount->count(":hP#") >= 1);  // the Park still went out
    CHECK(driver->get_at_park());
    driver->set_connected(false);
}

// OnStep 4.x answers a park of a parked mount with 9 ("already parked",
// Park.ino park()) and a home of one with 18 ("mount parked", Home.ino
// goHome() -> validateGoto()); the driver meets them when its last :GU# read
// the mount unparked. ASCOM: Park on a parked mount is a no-op,
// and FindHome while parked is InvalidWhileParked.
TEST_CASE(
    "OnStep Telescope Driver - a park answered already parked is a no-op and a home answered parked is "
    "InvalidWhileParked",
    "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    SECTION("Park answered 9") {
        mount->refuse_code = 9;
        REQUIRE_NOTHROW(on_clock(*mount, *driver, [&] { driver->park(); }));
        CHECK(mount->count(":hP#") == 1);  // no retry
        CHECK(driver->get_at_park());
        CHECK_FALSE(driver->get_slewing());
    }
    SECTION("Park answered 9, then a status read that fails: still a no-op") {
        mount->refuse_code = 9;
        mount->silent_after_ge = true;  // the re-read of :GU# after the code gets no reply
        REQUIRE_NOTHROW(driver->park());
        CHECK(mount->count(":hP#") == 1);
        CHECK(driver->get_at_park());  // from the mount's 9: the one failed read leaves the frame as it was
        {
            std::lock_guard<std::mutex> lock(mount->mutex);
            mount->silent = false;
        }
    }
    SECTION("FindHome answered 18") {
        mount->refuse_code = 18;
        try {
            driver->find_home();
            FAIL("FindHome succeeded on a parked mount");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidWhileParked);
        }
    }
    driver->set_connected(false);
}

// Park and FindHome send AbortSlew's stops before a moving mount parks or
// homes; :Q# ends every guide, a pulse guide included, so IsPulseGuiding ends
// with them, as it does after AbortSlew.
TEST_CASE("OnStep Telescope Driver - the stops before a Park or FindHome end IsPulseGuiding",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    driver->pulse_guide(0, 5000);  // the fake shows the guide move: the mount moves
    REQUIRE(driver->get_is_pulse_guiding());
    const auto stops_before = mount->count(":Q#");
    SECTION("Park") { REQUIRE_NOTHROW(driver->park()); }
    SECTION("FindHome") { REQUIRE_NOTHROW(driver->find_home()); }
    CHECK(mount->count(":Q#") > stops_before);  // the stops went out
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// A no-op Park or FindHome is a new command: it drops the refusal an earlier
// body kept, as any other new command does (the shared async rule), so
// Slewing no longer raises it.
TEST_CASE("OnStep Telescope Driver - a no-op Park or FindHome drops an earlier body's kept refusal",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    start_move(*driver, *mount, 0, 1.0);  // so the park runs in the body
    mount->refuse_code = 21;              // the body's try is refused: hardware fault
    require_alpaca_error([&]() { on_clock(*mount, *driver, [&] { driver->park(); }); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { (void)driver->get_slewing(); },
                         alpacacore::AlpacaError::InvalidOperation);  // the kept refusal

    SECTION("the mount was parked meanwhile, then Park") {
        {
            std::lock_guard<std::mutex> lock(mount->mutex);
            mount->parked = true;  // the handset parked it
        }
        mount->clock.advance(std::chrono::milliseconds(2100));  // wakes the poll; Park reads :GU# itself
        REQUIRE_NOTHROW(driver->park());
    }
    SECTION("the mount was homed meanwhile, then FindHome") {
        {
            std::lock_guard<std::mutex> lock(mount->mutex);
            mount->homing = true;  // on its way home
        }
        mount->clock.advance(std::chrono::milliseconds(2100));
        REQUIRE_NOTHROW(driver->find_home());
    }
    CHECK_NOTHROW((void)driver->get_slewing());
    driver->set_connected(false);
}

// A home with home sensors runs as a guide move (:GU# 'h' with 'N'), not a
// GOTO, so the GOTO-running check missed it: a slew went out, ended the
// waiting FindHome and met the mount's "already moving" (8).
TEST_CASE("OnStep Telescope Driver - a slew or sync while the mount homes is refused", "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->homing = true;
    }
    mount->clock.advance(std::chrono::milliseconds(2100));  // wakes the poll; FindHome reads :GU# itself
    const auto stops_before = mount->count(":Q");
    const auto require_refused = [](const std::function<void()>& fn, const std::string& who) {
        try {
            fn();
            FAIL(who + " went out while the mount homes");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
            CHECK(std::string(ex.what()) == who + " is not allowed while the mount is homing");
        }
    };
    require_refused([&] { driver->slew_to_coordinates_async(2.0, 10.0); }, "SlewToCoordinatesAsync");
    require_refused([&] { driver->sync_to_coordinates(2.0, 10.0); }, "SyncToCoordinates");
    CHECK(mount->count(":MS#") == 0);
    CHECK(mount->count(":CM#") == 0);
    CHECK(mount->count(":Q") == stops_before);  // the home was not stopped
    driver->set_connected(false);
}

// OnStepX :Q# ends every guide (Guide::stop()) and :Qe#/:Qw#, :Qn#/:Qs# end
// the guides on one axis, a pulse guide included; IsPulseGuiding read true
// until the pulse's own end time after them.
TEST_CASE("OnStep Telescope Driver - AbortSlew and a MoveAxis stop on its axis end IsPulseGuiding",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    driver->pulse_guide(0, 5000);  // North: axis 1
    REQUIRE(driver->get_is_pulse_guiding());

    SECTION("AbortSlew") {
        driver->abort_slew();
        CHECK_FALSE(driver->get_is_pulse_guiding());
    }
    SECTION("MoveAxis(1, 0)") {
        driver->move_axis(1, 0.0);
        CHECK_FALSE(driver->get_is_pulse_guiding());
    }
    SECTION("MoveAxis(0, 0) leaves a North pulse") {
        driver->move_axis(0, 0.0);
        CHECK(driver->get_is_pulse_guiding());
    }
    driver->set_connected(false);
}

// #2504, ITelescopeV4: a guide pulse during a GOTO, a Park or a FindHome changes the motion the mount runs, so a
// PulseGuide is refused with InvalidOperation while the driver's own slew, park or home runs: before anything is sent,
// with nothing stopped. Each leg covers the window the driver alone knows (the slew grace, the write-through of a
// park or home the mount took, a Park still to be sent after its stops) and the one the mount's status shows (a GOTO,
// 'I' parking, also with no GOTO, 'h' homing). Once the motion ends the pulse is accepted; a park ends parked, where
// InvalidWhileParked answers, as before.
TEST_CASE(
    "OnStep Telescope Driver - PulseGuide while a GOTO, Park or FindHome runs is refused and sends nothing (#2504)",
    "[onstep][telescope][unit][goto-safety]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    using alpacacore::test::error_code_of;
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    const auto refused = [&](int direction) {
        const auto stops = mount->count(":Q");
        CHECK(error_code_of([&] { driver->pulse_guide(direction, 1000); }) == AlpacaError::InvalidOperation);
        CHECK(mount->count(":Mg") == 0);
        CHECK(mount->count(":Q") == stops);  // the motion was not stopped
        CHECK_FALSE(driver->get_is_pulse_guiding());
    };
    // The fake clock does not move in these legs, so the poll ticks only here: the case decides what each frame holds.
    const auto poll = [&] { REQUIRE(alpacacore::vendor::onstep::poll_status_now_for_testing(*driver)); };
    const auto change = [&](const std::function<void(ParkHomeFake&)>& apply) {
        std::lock_guard<std::mutex> lock(mount->mutex);
        apply(*mount);
    };

    SECTION("a GOTO") {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(2.0, 10.0));
        refused(0);  // in the slew grace
        poll();      // the mount shows the GOTO
        refused(2);
        change([](ParkHomeFake& m) { m.goto_active = false; });
        poll();  // landed
        CHECK(error_code_of([&] { driver->pulse_guide(2, 1000); }) == 0);
        CHECK(mount->count(":Mge1000#") == 1);
    }
    SECTION("a Park still to be sent after its stops") {
        start_move(*driver, *mount, 0, 1.0);  // so the park waits in its body for the mount to be still
        const auto waits_before = mount->clock.wait_count();
        REQUIRE_NOTHROW(driver->park());
        REQUIRE(driver->get_slewing());
        refused(0);
        settle(*mount, *driver, waits_before);
        REQUIRE(driver->get_at_park());
        CHECK(error_code_of([&] { driver->pulse_guide(0, 1000); }) == AlpacaError::InvalidWhileParked);
        CHECK(mount->count(":Mg") == 0);
    }
    SECTION("a Park the mount runs") {
        mount->park_runs = true;
        REQUIRE_NOTHROW(driver->park());  // a still mount: :hP# goes out at once and the mount takes it
        refused(0);                       // the park's write-through
        poll();                           // the mount shows 'I' and the GOTO
        refused(2);
        change([](ParkHomeFake& m) { m.goto_active = false; });
        poll();  // 'I' alone, no GOTO: only the parking letter refuses now
        refused(2);
        change([](ParkHomeFake& m) {
            m.parking = false;
            m.goto_active = false;
            m.parked = true;
        });
        poll();
        CHECK(error_code_of([&] { driver->pulse_guide(0, 1000); }) == AlpacaError::InvalidWhileParked);
        CHECK(mount->count(":Mg") == 0);
    }
    SECTION("a FindHome") {
        REQUIRE_NOTHROW(driver->find_home());  // a still mount: :hC# goes out at once
        refused(0);                            // the home's write-through
        change([](ParkHomeFake& m) { m.homing = true; });
        poll();  // a home with switches: 'h', no GOTO
        refused(2);
        change([](ParkHomeFake& m) { m.homing = false; });
        poll();
        CHECK(error_code_of([&] { driver->pulse_guide(0, 1000); }) == 0);
        CHECK(mount->count(":Mgn1000#") == 1);
    }
    driver->set_connected(false);
}

// #2503 (maintainer decision of 2026-11-22, the #2467 rule): a PulseGuide on the axis a non-zero MoveAxis drives is
// refused with InvalidOperation. Nothing is sent and the jog runs on. A pulse on the other axis is accepted and leaves
// the jog running. Both a zero rate and AbortSlew free the jogging axis for a pulse.
TEST_CASE("OnStep Telescope Driver - PulseGuide on the axis a MoveAxis drives is refused and the jog runs on (#2503)",
          "[onstep][telescope][unit][goto-safety][motion-owner]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    const int axis = GENERATE(0, 1);
    const bool abort = GENERATE(false, true);
    CAPTURE(axis, abort);
    const int direction = axis == 0 ? 2 : 0;        // East on RA, North on Dec
    const int other_direction = axis == 0 ? 0 : 2;  // North on Dec, East on RA
    const std::string guide = axis == 0 ? ":Mge" : ":Mgn";
    const std::string other_guide = axis == 0 ? ":Mgn" : ":Mge";
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    const auto jogging = [&] {
        std::lock_guard<std::mutex> lock(mount->mutex);
        return mount->guide_active && !mount->stopping;
    };
    start_move(*driver, *mount, axis, 1.0);
    const auto stops = mount->count(":Q");

    SECTION("same axis") {
        const auto message = alpacacore::test::alpaca_error_message([&] { driver->pulse_guide(direction, 1000); },
                                                                    AlpacaError::InvalidOperation);
        CHECK(message == "PulseGuide is not allowed on an axis MoveAxis is moving");
        CHECK(mount->count(":Mg") == 0);
        CHECK_FALSE(driver->get_is_pulse_guiding());
    }
    SECTION("other axis") {
        CHECK_NOTHROW(driver->pulse_guide(other_direction, 1000));
        CHECK(mount->count(other_guide) == 1);
        CHECK(mount->count(guide) == 0);
    }
    CHECK(mount->count(":Q") == stops);
    CHECK(jogging());
    CHECK(driver->get_slewing());

    if (abort) {
        driver->abort_slew();
    } else {
        driver->move_axis(axis, 0.0);
    }
    REQUIRE_NOTHROW(driver->pulse_guide(direction, 1000));
    CHECK(mount->count(guide) == 1);
    driver->set_connected(false);
}

// #2522: OnStep 4.x has no 'h', so a home with switches shows only 'g' while it runs, and the home ends at the first
// status with no GOTO, no 'h' and no 'g' (#2296, note_motion_end_locked()). The FindHome claim is held until then: a
// PulseGuide is refused, nothing is sent and the home is not stopped; once a status shows the end it is accepted.
TEST_CASE("OnStep motion owner - PulseGuide during a home shown only as 'g' is refused (#2522)",
          "[onstep][telescope][unit][goto-safety][motion-owner]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    using alpacacore::test::error_code_of;
    auto mount = std::make_shared<ParkHomeFake>();
    mount->version = "4.24q";
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    const auto poll = [&] { REQUIRE(alpacacore::vendor::onstep::poll_status_now_for_testing(*driver)); };
    const auto searching = [&](bool on) {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->guide_active = on;
    };
    const auto home_runs = [&] {
        std::lock_guard<std::mutex> lock(mount->mutex);
        return mount->guide_active && !mount->stopping;
    };
    REQUIRE_NOTHROW(driver->find_home());  // a still mount: :hC# goes out at once
    REQUIRE(mount->count(":hC#") == 1);
    searching(true);  // the switch search: 'g', no 'h' and no GOTO
    poll();
    const auto stops = mount->count(":Q");
    for (const int direction : {0, 2}) {
        CAPTURE(direction);
        CHECK(error_code_of([&] { driver->pulse_guide(direction, 1000); }) == AlpacaError::InvalidOperation);
        CHECK(mount->count(":Mg") == 0);
        CHECK(mount->count(":Q") == stops);  // the home was not stopped
        CHECK(home_runs());
        CHECK_FALSE(driver->get_is_pulse_guiding());
    }
    searching(false);
    poll();  // no 'g': the home ended
    CHECK(error_code_of([&] { driver->pulse_guide(0, 1000); }) == 0);
    CHECK(mount->count(":Mgn1000#") == 1);
    driver->set_connected(false);
}

// #2522: a GOTO or a Park the mount does not take moved nothing, so no status will end its claim: the command gives it
// up on the way out, and a PulseGuide is accepted at once, with no poll in between.
TEST_CASE("OnStep motion owner - a GOTO or Park the mount refused leaves PulseGuide accepted (#2522)",
          "[onstep][telescope][unit][motion-owner]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    using alpacacore::test::error_code_of;
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    alpacacore::vendor::onstep::set_status_poll_paused_for_testing(*driver, true);  // no status ends a claim here
    SECTION("a GOTO refused below the horizon (:MS# 1)") {
        mount->goto_reply = '1';
        CHECK(error_code_of([&] { driver->slew_to_coordinates_async(2.0, 10.0); }) != 0);
        CHECK(mount->count(":MS#") == 1);
    }
    SECTION("a Park refused with no park position (:GE# 13)") {
        mount->refuse_code = 13;
        CHECK(error_code_of([&] { driver->park(); }) == AlpacaError::InvalidOperation);
        CHECK(mount->count(":hP#") == 1);
    }
    CHECK(error_code_of([&] { driver->pulse_guide(0, 1000); }) == 0);
    CHECK(mount->count(":Mgn1000#") == 1);
    driver->set_connected(false);
}

namespace {

// run_clock's rendezvous waits for one waiter: the Park or FindHome body's. The status poll (#1783) is a
// waiter too and could satisfy it before the body reaches its wait, so these cases pause the poll and read
// Slewing with poll_status_now_for_testing().
void pause_poll(alpacacore::TelescopeDriver& driver) {
    alpacacore::vendor::onstep::set_status_poll_paused_for_testing(driver, true);
}

// Moves the fake clock `total` in 100 ms steps, letting each woken task run.
void run_clock(ParkHomeFake& mount, std::chrono::milliseconds total) {
    for (auto t = std::chrono::milliseconds(0); t < total; t += std::chrono::milliseconds(100)) {
        // A body reaches its wait first. None within the bound means it has ended (the poll is paused), so
        // nothing is left to advance for. With track_bodies() that is known at once: no waiter and no body.
        if (mount.bodies) {
            if (!alpacacore::test::wait_until(
                    [&] { return mount.clock.waiter_count() >= 1 || mount.bodies->none_runs(); },
                    std::chrono::seconds(1)) ||
                mount.clock.waiter_count() == 0) {
                break;
            }
        } else if (!mount.clock.wait_for_waiters(1, std::chrono::seconds(1))) {
            break;
        }
        mount.clock.advance(std::chrono::milliseconds(100));
        (void)mount.clock.wait_for_woken_settled(std::chrono::seconds(5));
    }
}

}  // namespace

// #1430: Park and FindHome are asynchronous initiators (the 1 s STANDARD
// target): they send the stops and return; the wait for the mount to be still
// and the park or home itself run in the background, with Slewing true.
TEST_CASE("OnStep Telescope Driver - Park and FindHome return at once while they stop a motion",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->brake_ms = 3000;
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    start_move(*driver, *mount, 0, 1.0);
    const auto t0 = mount->clock.now();
    const auto call = GENERATE(0, 1);
    const char* const sent = call == 0 ? ":hP#" : ":hC#";
    const auto waits_before = mount->clock.wait_count();
    if (call == 0) {
        REQUIRE_NOTHROW(driver->park());
    } else {
        REQUIRE_NOTHROW(driver->find_home());
    }
    CHECK(mount->clock.now() == t0);  // no wait in the call
    CHECK(mount->count(":Qe#") >= 1);
    CHECK(mount->count(sent) == 0);  // the mount still brakes
    CHECK(driver->get_slewing());    // the background part runs
    CHECK_NOTHROW(driver->get_at_park());
    settle(*mount, *driver, waits_before);
    CHECK(mount->count(sent) == 1);
    driver->set_connected(false);
}

// #1430: a newer command ends a Park or FindHome still finishing in the
// background, before or between its tries; nothing more is sent for it.
TEST_CASE("OnStep Telescope Driver - a newer command ends a Park still finishing", "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->brake_ms = 3000;
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    track_bodies(*driver, *mount);
    pause_poll(*driver);
    start_move(*driver, *mount, 0, 1.0);
    REQUIRE_NOTHROW(driver->park());
    REQUIRE(mount->count(":hP#") == 0);

    SECTION("AbortSlew") { REQUIRE_NOTHROW(driver->abort_slew()); }
    SECTION("a GOTO") { REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 45.0)); }
    SECTION("Unpark") { REQUIRE_NOTHROW(driver->unpark()); }
    SECTION("a MoveAxis") { REQUIRE_NOTHROW(driver->move_axis(1, 1.0)); }
    SECTION("a FindHome") {
        REQUIRE_NOTHROW(driver->find_home());
        run_clock(*mount, std::chrono::seconds(10));
        CHECK(mount->count(":hC#") == 1);  // the newer one runs
    }
    SECTION("a disconnect") { driver->set_connected(false); }
    SECTION("a reconnect") {
        driver->set_connected(false);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
    }
    run_clock(*mount, std::chrono::seconds(10));
    CHECK(mount->count(":hP#") == 0);
    driver->set_connected(false);
}

// #1430, decision 0006 rule 3: Park claims its background part under the
// driver lock, before it releases it. A newer command that lands between the
// release and the task's start (another client's AbortSlew) still ends it.
TEST_CASE("OnStep Telescope Driver - a newer command before Park's background part starts still ends it",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->brake_ms = 3000;
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    pause_poll(*driver);
    start_move(*driver, *mount, 0, 1.0);
    alpacacore::vendor::onstep::seams_for_testing(*driver).park_home_before_start.set([&] { driver->abort_slew(); });

    REQUIRE_NOTHROW(driver->park());
    alpacacore::vendor::onstep::seams_for_testing(*driver).park_home_before_start.set(nullptr);
    run_clock(*mount, std::chrono::seconds(10));
    CHECK(mount->count(":hP#") == 0);  // the AbortSlew won
    REQUIRE(alpacacore::vendor::onstep::poll_status_now_for_testing(*driver));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// #1430: a newer FindHome whose start() lands before the older Park's still
// homes: the body started last runs the newer request.
TEST_CASE("OnStep Telescope Driver - a FindHome started before an older Park's background part still homes",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->brake_ms = 3000;
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    pause_poll(*driver);
    start_move(*driver, *mount, 0, 1.0);
    alpacacore::vendor::onstep::seams_for_testing(*driver).park_home_before_start.set([&] {
        alpacacore::vendor::onstep::seams_for_testing(*driver).park_home_before_start.set(nullptr);
        driver->find_home();  // runs to its own start() inside the Park's gap
    });

    REQUIRE_NOTHROW(driver->park());
    REQUIRE(driver->get_slewing());
    run_clock(*mount, std::chrono::seconds(10));
    CHECK(mount->count(":hC#") == 1);  // the FindHome won
    CHECK(mount->count(":hP#") == 0);
    driver->set_connected(false);
}

// #1430: a Park body whose thread starts late, after a newer FindHome
// cancelled it and stored its own request but before that FindHome's start()
// marked it superseded, must leave that request alone. It read the request,
// saw itself stopped and cleared it as done, so FindHome reported success
// and nothing homed (about 1 run in 100 of "a newer command ends a Park
// still finishing"). The spawn seam holds the Park's thread until the gap.
TEST_CASE("OnStep Telescope Driver - a Park body that starts late leaves a newer FindHome to run",
          "[onstep][telescope][unit]") {
    std::mutex gate_mutex;
    std::condition_variable gate_cv;
    bool released = false;
    bool park_body_returned = false;
    std::atomic<int> spawns{0};
    auto mount = std::make_shared<ParkHomeFake>();
    mount->brake_ms = 3000;
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    start_move(*driver, *mount, 0, 1.0);
    alpacacore::vendor::onstep::seams_for_testing(*driver).park_home_spawn.set(
        [&](std::function<void()> body) -> std::thread {
            if (spawns.fetch_add(1) != 0) {
                return std::thread(std::move(body));
            }
            return std::thread([&, body = std::move(body)] {  // the Park's body: held until released
                {
                    std::unique_lock<std::mutex> lock(gate_mutex);
                    // Bounded, so a case that fails before the release ends.
                    gate_cv.wait_for(lock, std::chrono::seconds(10), [&] { return released; });
                }
                body();
                {
                    std::lock_guard<std::mutex> lock(gate_mutex);
                    park_body_returned = true;
                }
                gate_cv.notify_all();
            });
        });

    REQUIRE_NOTHROW(driver->park());  // its body is held
    // In FindHome's gap (its request stored, its start() not yet called):
    // let the held Park body run to its end.
    alpacacore::vendor::onstep::seams_for_testing(*driver).park_home_before_start.set([&] {
        std::unique_lock<std::mutex> lock(gate_mutex);
        released = true;
        gate_cv.notify_all();
        gate_cv.wait_for(lock, std::chrono::seconds(5), [&] { return park_body_returned; });
    });
    const auto waits_before = mount->clock.wait_count();
    REQUIRE_NOTHROW(driver->find_home());
    alpacacore::vendor::onstep::seams_for_testing(*driver).park_home_before_start.set(nullptr);
    {
        std::lock_guard<std::mutex> lock(gate_mutex);
        REQUIRE(park_body_returned);
    }
    settle(*mount, *driver, waits_before);
    CHECK(mount->count(":hC#") == 1);  // the FindHome still runs
    CHECK(mount->count(":hP#") == 0);
    driver->set_connected(false);
}

// #3371: a Park body that a newer FindHome superseded while it waited for the mount to stop must leave the FindHome's
// request alone when it ends. The body is held as its wait ends, until the FindHome's own body was started.
// Falsified by: onstep_telescope_driver.cpp run_park_or_home reset park_home_request_ without its three checks (the old
// Park ends the newer FindHome: Slewing reads false while the home still runs).
TEST_CASE("OnStep Telescope Driver - a Park body superseded in its settle leaves a newer FindHome to run",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->brake_ms = 3000;
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    alpacacore::test::Latch woken;
    auto driver = connect_park_home_fake(server, *mount);
    const alpacacore::test::ReleaseLatchOnExit release{woken};
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    pause_poll(*driver);
    start_move(*driver, *mount, 0, 1.0);  // so Park stops first and its body waits for the settle
    alpacacore::test::MotionWorker park_body;
    alpacacore::vendor::onstep::seams_for_testing(*driver).park_home_spawn.set(
        [&, first = true](std::function<void()> body) mutable {
            return std::exchange(first, false) ? park_body.spawn()(std::move(body)) : std::thread(std::move(body));
        });
    REQUIRE_NOTHROW(driver->park());
    REQUIRE(park_body.parked(mount->clock));
    mount->clock.set_after_wake(
        [&, id = park_body.state->id.load()](std::unique_lock<std::mutex>& lock, const std::function<bool()>&) {
            if (std::this_thread::get_id() != id) return;
            lock.unlock();
            woken.block();
            lock.lock();
        });
    REQUIRE_NOTHROW(driver->find_home());
    REQUIRE(woken.wait_entered());
    woken.release();
    REQUIRE(alpacacore::test::wait_until([&] { return park_body.state->exited.load(); }));
    CHECK(driver->get_slewing());  // the FindHome still waits for the mount to stop
    run_clock(*mount, std::chrono::seconds(10));
    CHECK(mount->count(":hC#") == 1);
    CHECK(mount->count(":hP#") == 0);
    driver->set_connected(false);
}

// The same when the Park body ends before the FindHome started its own: cancelled, not superseded, with the FindHome's
// request already stored. Falsified by: onstep_telescope_driver.cpp run_park_or_home drop the same_claim() check (the
// old Park ends the FindHome's request, so no home is ever sent).
TEST_CASE("OnStep Telescope Driver - a Park body that ends before a newer FindHome starts leaves its request alone",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->brake_ms = 3000;
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    pause_poll(*driver);
    start_move(*driver, *mount, 0, 1.0);  // so Park stops first and its body waits for the settle
    alpacacore::test::MotionWorker park_body;
    alpacacore::vendor::onstep::seams_for_testing(*driver).park_home_spawn.set(
        [&, first = true](std::function<void()> body) mutable {
            return std::exchange(first, false) ? park_body.spawn()(std::move(body)) : std::thread(std::move(body));
        });
    REQUIRE_NOTHROW(driver->park());
    REQUIRE(park_body.parked(mount->clock));
    bool ended = false;
    alpacacore::vendor::onstep::seams_for_testing(*driver).park_home_before_start.set(
        [&] { ended = alpacacore::test::wait_until([&] { return park_body.state->exited.load(); }); });
    REQUIRE_NOTHROW(driver->find_home());
    REQUIRE(ended);
    CHECK(driver->get_slewing());
    run_clock(*mount, std::chrono::seconds(10));
    CHECK(mount->count(":hC#") == 1);
    CHECK(mount->count(":hP#") == 0);
    driver->set_connected(false);
}

// #1626 (from the #1564 review): a MoveAxis, slew or Unpark refused for a
// latched link fault is refused before it supersedes a waiting Park, so the
// Park still runs once the mount answers. The spawn seam holds the Park's body
// while the fault latches and the command is refused.
TEST_CASE("OnStep Telescope Driver - a command refused for a link fault leaves a waiting Park to run",
          "[onstep][telescope][unit]") {
    std::mutex gate_mutex;
    std::condition_variable gate_cv;
    bool released = false;
    bool park_body_returned = false;
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    start_move(*driver, *mount, 0, 1.0);  // so Park stops first and its body waits for the settle
    alpacacore::vendor::onstep::seams_for_testing(*driver).park_home_spawn.set(
        [&](std::function<void()> body) -> std::thread {
            return std::thread([&, body = std::move(body)] {  // held until released
                {
                    std::unique_lock<std::mutex> lock(gate_mutex);
                    // Bounded, so a case that fails before the release ends.
                    gate_cv.wait_for(lock, std::chrono::seconds(10), [&] { return released; });
                }
                body();
                {
                    std::lock_guard<std::mutex> lock(gate_mutex);
                    park_body_returned = true;
                }
                gate_cv.notify_all();
            });
        });
    REQUIRE_NOTHROW(driver->park());  // its body is held

    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->silent = true;
    }
    // Three failed status-poll ticks latch the fault (#1783: the poll is the only reader).
    alpacacore::vendor::onstep::set_status_poll_paused_for_testing(*driver, true);
    for (int i = 0; i < 3; ++i) {
        (void)alpacacore::vendor::onstep::poll_status_now_for_testing(*driver);
    }
    REQUIRE_FALSE(driver->get_link_fault().empty());
    // Slewing refuses too while the Park is pending, though it asks the mount
    // nothing then (decision 0009 rule 1).
    try {
        (void)driver->get_slewing();
        FAIL("Slewing answered during the fault");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
    }
    const auto require_refused = [](const std::function<void()>& fn, const std::string& what) {
        try {
            fn();
            FAIL(what + " succeeded during a fault");
        } catch (const alpacacore::AlpacaException& ex) {
            INFO(ex.what());
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(ex.what()).rfind(what + ": ", 0) == 0);
        }
    };
    SECTION("MoveAxis") {
        require_refused([&] { driver->move_axis(1, 1.0); }, "MoveAxis");
    }
    SECTION("SlewToCoordinatesAsync") {
        require_refused([&] { driver->slew_to_coordinates_async(2.0, 10.0); }, "SlewToCoordinatesAsync");
    }
    SECTION("Unpark") {
        require_refused([&] { driver->unpark(); }, "Unpark");
    }

    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->silent = false;
    }
    // A good poll tick clears the fault first, and the poll runs again so Slewing sees the park end.
    REQUIRE(alpacacore::vendor::onstep::poll_status_now_for_testing(*driver));
    alpacacore::vendor::onstep::set_status_poll_paused_for_testing(*driver, false);
    REQUIRE_NOTHROW((void)driver->get_right_ascension());
    REQUIRE(driver->get_link_fault().empty());
    const auto waits_before = mount->clock.wait_count();
    {
        std::lock_guard<std::mutex> lock(gate_mutex);
        released = true;
    }
    gate_cv.notify_all();
    settle(*mount, *driver, waits_before, std::chrono::milliseconds(500));
    {
        std::unique_lock<std::mutex> lock(gate_mutex);
        REQUIRE(gate_cv.wait_for(lock, std::chrono::seconds(5), [&] { return park_body_returned; }));
    }
    CHECK(mount->count(":hP#") == 1);  // the Park still ran
    CHECK(driver->get_at_park());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

TEST_CASE("OnStep Telescope Driver - an AbortSlew between Park's in-motion retries ends it",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->refuse_in_motion = 1000;  // a still mount that keeps answering 22
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    pause_poll(*driver);

    REQUIRE_NOTHROW(driver->park());  // the first try, refused "in motion", then the background retries
    REQUIRE(mount->count(":hP#") == 1);
    REQUIRE_NOTHROW(driver->abort_slew());
    run_clock(*mount, std::chrono::seconds(5));
    CHECK(mount->count(":hP#") == 1);
    CHECK_NOTHROW(driver->get_slewing());  // ended, not refused
    driver->set_connected(false);
}

// #1430: a FindHome the mount takes at once also ends a Park still waiting
// to retry, although it starts no background part of its own.
TEST_CASE("OnStep Telescope Driver - a FindHome taken at once ends a Park still retrying",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->refuse_in_motion = 1;  // the Park's first try only
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    pause_poll(*driver);

    REQUIRE_NOTHROW(driver->park());  // refused "in motion": the retries go to the background
    REQUIRE(mount->count(":hP#") == 1);
    REQUIRE_NOTHROW(driver->find_home());  // taken at once
    REQUIRE(mount->count(":hC#") == 1);
    run_clock(*mount, std::chrono::seconds(5));
    CHECK(mount->count(":hP#") == 1);
    driver->set_connected(false);
}

// #1430, the shared rule "A failed async operation body keeps its error": a
// refusal the background part meets is kept and raised by Slewing and AtPark
// (a park's) until the next motion command or a reconnect, each a clear site
// of its own.
TEST_CASE("OnStep Telescope Driver - a Park refusal met in the background is kept until the next motion command",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->refuse_code = 12;  // CE_NO_PARK_POSITION_SET
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    start_move(*driver, *mount, 0, 1.0);
    const auto waits_before = mount->clock.wait_count();
    REQUIRE_NOTHROW(driver->park());  // stops, then refused in the background
    const auto require_refusal = [](const std::function<void()>& fn) {
        try {
            fn();
            FAIL("the kept refusal was not raised");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
            CHECK(std::string(ex.what()).find("no park position set") != std::string::npos);
        }
    };
    require_refusal([&] { settle(*mount, *driver, waits_before); });
    require_refusal([&] { (void)driver->get_slewing(); });  // still kept
    require_refusal([&] { (void)driver->get_at_park(); });
    CHECK_NOTHROW(driver->get_at_home());  // a park's refusal only
    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->refuse_code = 0;
    }

    SECTION("AbortSlew clears it") { REQUIRE_NOTHROW(driver->abort_slew()); }
    SECTION("a MoveAxis clears it") { REQUIRE_NOTHROW(driver->move_axis(1, 1.0)); }
    SECTION("a GOTO clears it") { REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 45.0)); }
    SECTION("Unpark clears it") { REQUIRE_NOTHROW(driver->unpark()); }
    SECTION("FindHome clears it") { REQUIRE_NOTHROW(driver->find_home()); }
    SECTION("Park clears it") { REQUIRE_NOTHROW(driver->park()); }
    SECTION("a reconnect clears it") {
        driver->set_connected(false);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
    }
    CHECK_NOTHROW(driver->get_slewing());
    CHECK_NOTHROW(driver->get_at_park());
    driver->set_connected(false);
}

TEST_CASE("OnStep Telescope Driver - a FindHome refusal met in the background is raised by AtHome only",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->refuse_code = 20;  // CE_SLEW_ERR_OUTSIDE_LIMITS
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    start_move(*driver, *mount, 1, 1.0);
    const auto waits_before = mount->clock.wait_count();
    REQUIRE_NOTHROW(driver->find_home());
    require_alpaca_error([&]() { settle(*mount, *driver, waits_before); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { (void)driver->get_at_home(); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK_NOTHROW(driver->get_at_park());
    driver->set_connected(false);
}

TEST_CASE("OnStep Telescope Driver - FindHome is retried while the mount reports it still in motion",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->refuse_in_motion = 2;
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    REQUIRE_NOTHROW(on_clock(*mount, *driver, [&] { driver->find_home(); }));
    CHECK(mount->count(":hC#") == 3);

    driver->set_connected(false);
}

// OnStep 4.x has :GE# with the same codes (OnStep Globals.h CommandErrors):
// the reason is reported as on OnStepX.
TEST_CASE("OnStep Telescope Driver - Park refused by OnStep 4.x reports the reason", "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->version = "4.24j";
    mount->refuse_code = 10;  // CE_PARK_FAILED
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    try {
        on_clock(*mount, *driver, [&] { driver->park(); });
        FAIL("Park returned success although the mount refused it");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
        CHECK(std::string(ex.what()).find("park failed") != std::string::npos);
    }
    CHECK(mount->count(":hP#") == 1);

    driver->set_connected(false);
}

// Firmware without :GE#: a refused park is retried for the window, then
// reported without a reason.
TEST_CASE("OnStep Telescope Driver - Park refused by firmware without :GE# is reported without a reason",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->version = "3.16o";
    mount->has_ge = false;
    mount->refuse_code = 10;
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    track_bodies(*driver, *mount);

    try {
        // Each try waits out the 1 s :GE# timeout in real time. One 3 s step
        // spans the retry window: the call's try, one retry, then the refusal.
        on_clock(*mount, *driver, [&] { driver->park(); }, std::chrono::seconds(3));
        FAIL("Park returned success although the mount refused it");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
        CHECK(std::string(ex.what()).find("no reason given") != std::string::npos);
    }
    CHECK(mount->count(":hP#") >= 2);  // retried: the reason is unknown

    driver->set_connected(false);
}

TEST_CASE("OnStep Telescope Driver - FindHome and Park never restart tracking", "[onstep][telescope][unit]") {
    alpacacore::test::FakeTaskClock clock;   // every driver timer (decision 0005); outlives the driver
    auto mount = onstep4_mount("NpEW180#");  // tracking, not at home or parked
    alpacacore::test::FakeMountServer server(alpacacore::test::onstep_responder(mount));
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    const auto finish_home = [&]() {
        mount->set_status("npHhEo180#");  // homing
        observe_slewing(*driver, *mount, clock);
        mount->clear_log();
        mount->set_status("nNpHEo180#");  // at home, not tracking (HM-17 trace, #1218)
        REQUIRE(wait_slew_done(*driver, clock));
        CHECK(driver->get_at_home());
        CHECK(mount->count(":ST6") == 0);
        CHECK(mount->count(":Te#") == 0);
    };
    // A GOTO whose end the driver never saw, so its tracking flag is still set.
    const auto abort_a_goto = [&]() {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 45.0));
        REQUIRE_NOTHROW(driver->abort_slew());
        mount->set_status("NpEW180#");
    };

    SECTION("FindHome after an aborted GOTO") {
        abort_a_goto();
        REQUIRE_NOTHROW(driver->find_home());
        finish_home();
    }

    SECTION("Park from home reads as slewing and away from home at once") {
        mount->set_status("NpHEW180#");  // tracking, at home
        REQUIRE_NOTHROW(driver->park());
        CHECK(driver->get_slewing());
        CHECK_FALSE(driver->get_at_home());
    }

    SECTION("Park after an aborted GOTO") {
        abort_a_goto();
        REQUIRE_NOTHROW(driver->park());
        mount->set_status("nIEW180#");  // parking
        observe_slewing(*driver, *mount, clock);
        mount->clear_log();
        mount->set_status("nNPHEo180#");  // parked
        REQUIRE(wait_slew_done(*driver, clock));
        CHECK(driver->get_at_park());
        CHECK(mount->count(":ST6") == 0);
        CHECK(mount->count(":Te#") == 0);
    }

    driver->set_connected(false);
}

TEST_CASE("OnStep Telescope Driver - a coordinate slew restores tracking only if the mount lost it",
          "[onstep][telescope][unit]") {
    alpacacore::test::FakeTaskClock clock;   // every driver timer (decision 0005); outlives the driver
    auto mount = onstep4_mount("NpEW180#");  // tracking before the slew
    alpacacore::test::FakeMountServer server(alpacacore::test::onstep_responder(mount));
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    REQUIRE(driver->get_tracking());

    SECTION("tracking kept through the GOTO: nothing is sent") {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 45.0));
        mount->set_status("pEW180#");  // slewing, tracking
        observe_slewing(*driver, *mount, clock);
        mount->clear_log();
        mount->set_status("NpEW180#");  // done, still tracking (OnStepX)
        REQUIRE(wait_slew_done(*driver, clock));
        CHECK(mount->count(":ST6") == 0);
    }

    SECTION("a slew already running at connect is left alone") {
        mount->set_status("npEW180#");  // slewing, not tracking: started elsewhere
        observe_slewing(*driver, *mount, clock);
        mount->clear_log();
        mount->set_status("nNpEW180#");
        REQUIRE(wait_slew_done(*driver, clock));
        CHECK(mount->count(":ST6") == 0);
    }

    SECTION("tracking lost during the GOTO: restored once") {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 45.0));
        mount->set_status("pEW180#");  // slewing, tracking
        observe_slewing(*driver, *mount, clock);
        mount->clear_log();
        mount->set_status("nNpEW180#");  // done, tracking off
        REQUIRE(wait_slew_done(*driver, clock));
        CHECK(mount->count(":ST6") == 1);
    }

    driver->set_connected(false);
}

namespace {

// The scripted OnStepX, at home, counting the two connect reads the firmware version decides (#1216, #2232). A firmware
// without :GVC# writes nothing back (OnStepX sets CE_CMD_UNKNOWN for an unknown :GV command), so that is what it gets
// unless the case scripts a description.
struct VersionedOnStep : ScriptedOnStep {
    std::atomic<int> gvc_queries{0};
    std::atomic<int> gxee_queries{0};

    explicit VersionedOnStep(const std::string& firmware)
        : ScriptedOnStep({.product = "On-Step",
                          .version = firmware.c_str(),
                          .coordinate_mode = "1",
                          .status = "nNpEo180#",
                          .local_time = "10:20:30",
                          .local_date = "10/28/26",
                          .utc_offset = "+00:00"}) {
        script(":GVC", "");
        set_on_command([this](const std::string& command) {
            if (command == ":GVC#") ++gvc_queries;
            if (command == ":GXEE#") ++gxee_queries;
        });
    }
};

}  // namespace

// Decision 0016: get_device_firmware() takes only firmware_mutex_, which the
// connect held across its :GVP#/:GVN# round trips, so a hook called during
// the handshake waited for the serial reads (the contract sweep's hook bound
// failed on a loaded CI runner). The fake holds its :GVP# reply until
// released; the hook must return before that.
TEST_CASE("OnStep Telescope Driver - the firmware hook does not wait for the connect's version reads",
          "[onstep][telescope][unit]") {
    std::mutex gate_mutex;
    std::condition_variable gate_cv;
    bool released = false;
    std::atomic<bool> gvp_asked{false};
    alpacacore::test::FakeMountServer server([&](const std::string& chunk) -> std::string {
        if (chunk.rfind(":GVP", 0) == 0) {
            gvp_asked = true;
            std::unique_lock<std::mutex> lock(gate_mutex);
            gate_cv.wait(lock, [&] { return released; });
            return "On-Step#";
        }
        if (chunk.rfind(":GVN", 0) == 0) return "10.23a#";
        if (chunk.rfind(":GU", 0) == 0) return "nNpEo180#";
        if (chunk.rfind(":S", 0) == 0) return "1";
        return "0#";
    });
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 10000;  // the held reply must not time out first
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);
    const auto release = [&] {
        std::lock_guard<std::mutex> lock(gate_mutex);
        released = true;
        gate_cv.notify_all();
    };

    std::thread connector([&] { (void)alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(20)); });
    const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!gvp_asked && std::chrono::steady_clock::now() < give_up) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    REQUIRE(gvp_asked);
    // Releases the reply after 1.2 s, past the 1 s bound below, so a hook that
    // waits still returns and still fails the bound.
    std::thread releaser([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(1200));
        release();
    });
    const auto t0 = std::chrono::steady_clock::now();
    (void)driver->get_device_firmware();
    const auto took = std::chrono::steady_clock::now() - t0;
    release();
    releaser.join();
    connector.join();
    CHECK(took < std::chrono::seconds(1));
    CHECK(driver->get_device_firmware().value_or("") == "On-Step 10.23a");
    driver->set_connected(false);
}

// Decision 0024: OnStep is the brand and OnStepX's :GVC# description the model. Falsified by:
// onstep_telescope_driver.cpp connect skipping the :GVC# read (every OnStepX is named "OnStep Telescope").
TEST_CASE("OnStep Telescope Driver - the Name is OnStep and the OnStepX product description",
          "[onstep][telescope][unit]") {
    auto fake = std::make_shared<VersionedOnStep>("10.24a");
    fake->gxee = "1";
    std::string expected;
    SECTION("OnStepX with a product description") {
        fake->script(":GVC", "Example Mount 7#");
        expected = "OnStep Example Mount 7";
    }
    SECTION("a description that starts with the brand is not branded twice") {
        fake->script(":GVC", "OnStepX#");
        expected = "OnStepX";
    }
    SECTION("a description's qualifier and the text after a comma leave the name") {
        fake->script(":GVC", "EQ6 (belt mod), roof#");
        expected = "OnStep EQ6";
    }
    SECTION("a qualifier with no space before its bracket leaves the name") {
        fake->script(":GVC", "EQ6(belt)#");
        expected = "OnStep EQ6";
    }
    SECTION("an unclosed qualifier leaves the name with the rest of the description") {
        fake->script(":GVC", "EQ6 (belt mod#");
        expected = "OnStep EQ6";
    }
    SECTION("OnStepX that answers :GVC# with 0") {
        fake->script(":GVC", "0#");  // real firmware never sends it; the guard stays
        expected = "OnStep Telescope";
    }
    SECTION("legacy OnStep is not asked") {
        fake->version = "4.24s";
        fake->script(":GVC", "Not Asked#");
        expected = "OnStep Telescope";
    }
    alpacacore::test::FakeMountServer server(alpacacore::test::onstep_responder(fake));
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);
    CHECK(driver->get_name() == "OnStep Telescope");
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    CHECK(driver->get_name() == expected);
    driver->set_connected(false);
    CHECK(driver->get_name() == expected);  // kept across a disconnect
}

// OnStepX answers :GVC# from 10.23b (6cf2e575, 2024-06-10), and from two unreleased 10.23a commits minutes before it
// (d9de0b8d adds it, parent 1b6a020f has no 'C' case); a firmware without it sends nothing back, so asking costs the
// whole response timeout (#2232). Falsified by: onstep_telescope_driver.cpp firmware_answers_product_description()
// returning true for 10.23a or 10.22 (the counts and the connect time fail), or false for 10.23b, 10.24a or 11.01.
TEST_CASE("OnStep Telescope Driver - the connect asks :GVC# only where the firmware answers it",
          "[onstep][telescope][unit]") {
    auto fake = std::make_shared<VersionedOnStep>("10.24a");
    fake->gxee = "1";
    fake->script(":GVC", "Fake Mount#");  // answered only if asked; the default fake stays silent
    bool expect_asked = true;
    std::string expected = "OnStep Fake Mount";
    SECTION("10.22 is not asked") {
        fake->version = "10.22";
        expect_asked = false;
        expected = "OnStep Telescope";
    }
    SECTION("10.23a is not asked, so the connect does not wait for the response timeout") {
        fake->version = "10.23a";
        expect_asked = false;
        expected = "OnStep Telescope";
    }
    SECTION("10.23 with no patch letter is not asked") {
        fake->version = "10.23";
        expect_asked = false;
        expected = "OnStep Telescope";
    }
    SECTION("an OnStepX version with no minor is not asked") {
        fake->version = "10";  // OnStepX by its major, but no minor to judge
        expect_asked = false;
        expected = "OnStep Telescope";
    }
    SECTION("10.23b is asked") { fake->version = "10.23b"; }
    SECTION("10.24a is asked") { fake->version = "10.24a"; }
    SECTION("a major above 10 is asked") { fake->version = "11.01"; }
    alpacacore::test::FakeMountServer server(alpacacore::test::onstep_responder(fake));
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 5000;  // left at the default: a wrongly asked :GVC# would wait all of it
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);
    const auto t0 = std::chrono::steady_clock::now();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(20)));
    const auto took = std::chrono::steady_clock::now() - t0;
    INFO("connect took " << std::chrono::duration_cast<std::chrono::milliseconds>(took).count() << " ms");
    CHECK(fake->gvc_queries.load() == (expect_asked ? 1 : 0));
    CHECK(driver->get_name() == expected);
    if (!expect_asked) CHECK(took < std::chrono::seconds(2));
    CHECK(fake->gxee_queries.load() > 0);
    CHECK(driver->get_does_refraction());  // :GXEE# 1, read after the :GVC# step
    driver->set_connected(false);
}

TEST_CASE("OnStep Telescope Driver - DoesRefraction follows the OnStepX coordinate mode", "[onstep][telescope][unit]") {
    std::string version = "10.23a";
    std::string gxee = "1";
    bool expect_query = true;
    bool from_firmware = true;
    bool expected = true;

    SECTION("topocentric firmware (:GXEE# 1) applies refraction") {}
    SECTION("topocentric strict firmware (:GXEE# 2) applies refraction") { gxee = "2"; }
    SECTION("observed-place firmware (:GXEE# 0) does not") {
        gxee = "0";
        expected = false;
    }
    SECTION("OnStepX that does not answer :GXEE# keeps the local flag") {
        gxee = "";
        from_firmware = false;
        expected = false;
    }
    SECTION("legacy OnStep is not asked, since it answers unknown commands with 0") {
        version = "4.24s";
        gxee = "0";
        expect_query = false;
        from_firmware = false;
        expected = false;
    }
    auto fake = std::make_shared<VersionedOnStep>(version);
    fake->gxee = gxee;

    alpacacore::test::FakeMountServer server(alpacacore::test::onstep_responder(fake));
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);

    require_alpaca_error([&] { (void)driver->get_does_refraction(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_does_refraction(true); }, alpacacore::AlpacaError::NotConnected);

    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    CHECK((fake->gxee_queries.load() > 0) == expect_query);
    CHECK(driver->get_does_refraction() == expected);

    if (from_firmware) {
        REQUIRE_NOTHROW(driver->set_does_refraction(expected));  // the firmware's own value
        require_alpaca_error([&] { driver->set_does_refraction(!expected); },
                             alpacacore::AlpacaError::PropertyNotImplemented);
        CHECK(driver->get_does_refraction() == expected);
    } else {
        REQUIRE_NOTHROW(driver->set_does_refraction(true));
        CHECK(driver->get_does_refraction());
        REQUIRE_NOTHROW(driver->set_does_refraction(false));
        CHECK_FALSE(driver->get_does_refraction());
    }

    driver->set_connected(false);
    require_alpaca_error([&] { (void)driver->get_does_refraction(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("OnStep Telescope Driver - the tracking restore never outlives its slew", "[onstep][telescope][unit]") {
    alpacacore::test::FakeTaskClock clock;   // every driver timer (decision 0005); outlives the driver
    auto mount = onstep4_mount("NpEW180#");  // tracking, not slewing
    alpacacore::test::FakeMountServer server(alpacacore::test::onstep_responder(mount));
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    REQUIRE(driver->get_tracking());
    // run_synchronous_slew() steps the clock while the slew's own wait is the only waiter: the status poll
    // (#1783) would be a second one. The helpers below tick it by hand.
    alpacacore::vendor::onstep::set_status_poll_paused_for_testing(*driver, true);

    // A slew the driver did not start (handset, another program) that ends
    // with tracking off: a left-over flag would restart tracking here.
    const auto foreign_slew_ends_untracked = [&]() {
        mount->set_status("npEW180#");  // slewing, not tracking
        observe_slewing(*driver, *mount, clock);
        mount->set_status("nNpEW180#");
        REQUIRE(wait_slew_done(*driver, clock));
    };

    SECTION("synchronous GOTO, then a foreign slew: no restore") {
        REQUIRE_NOTHROW(run_synchronous_slew(clock, [&] {
            driver->slew_to_coordinates(12.0, 45.0);
        }));  // the mount answers no GOTO: ends at about 250 ms
        mount->clear_log();
        foreign_slew_ends_untracked();
        CHECK(mount->count(":ST6") == 0);
    }

    SECTION("synchronous GOTO that loses tracking: restored once at its end") {
        REQUIRE_NOTHROW(run_synchronous_slew(
            clock, [&] { driver->slew_to_coordinates(12.0, 45.0); },
            [&] {
                mount->clear_log();
                mount->set_status("nNpEW180#");  // done, tracking off
            }));
        CHECK(mount->count(":ST6") == 1);
    }

    SECTION("Tracking=false during a GOTO wins over the restore") {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 45.0));
        mount->set_status("pEW180#");  // slewing, tracking
        observe_slewing(*driver, *mount, clock);
        REQUIRE_NOTHROW(driver->set_tracking(false));
        mount->clear_log();
        mount->set_status("nNpEW180#");  // done, tracking off as asked
        REQUIRE(wait_slew_done(*driver, clock));
        CHECK(mount->count(":ST6") == 0);
    }

    SECTION("AbortSlew with tracking kept, then a foreign slew: no restore") {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 45.0));
        mount->set_status("NpEW180#");  // stopped, still tracking
        REQUIRE_NOTHROW(driver->abort_slew());
        CHECK(mount->count(":ST6") == 0);
        mount->clear_log();
        foreign_slew_ends_untracked();
        CHECK(mount->count(":ST6") == 0);
    }

    SECTION("AbortSlew of a GOTO that lost tracking: restored at once, not later") {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 45.0));
        mount->set_status("nNpEW180#");  // stopped, tracking off
        mount->clear_log();
        REQUIRE_NOTHROW(driver->abort_slew());
        CHECK(mount->count(":ST6") == 1);
        mount->clear_log();
        foreign_slew_ends_untracked();
        CHECK(mount->count(":ST6") == 0);
    }

    driver->set_connected(false);
}

namespace {

// The error code and text an AlpacaException carries, or -1 when `fn` returns.
std::pair<int, std::string> alpaca_error_of(const std::function<void()>& fn) {
    try {
        fn();
    } catch (const alpacacore::AlpacaException& ex) {
        return {ex.error_code(), ex.what()};
    }
    return {-1, ""};
}

}  // namespace

// #1274: ITelescopeV4 refuses an equatorial slew while Tracking is false.
// OnStepX turns tracking on at a GOTO only for the first one after a boot or a
// home reset (Goto.cpp, firstGoto), so this is the interface contract.
TEST_CASE("OnStep Telescope Driver - an equatorial slew needs Tracking", "[onstep][telescope][unit]") {
    auto mount = onstep4_mount("nNpEW180#");  // not tracking, not slewing, not parked
    alpacacore::test::FakeMountServer server(alpacacore::test::onstep_responder(mount));
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    REQUIRE_FALSE(driver->get_tracking());
    driver->set_target_right_ascension(12.0);
    driver->set_target_declination(45.0);
    mount->clear_log();

    const auto nothing_sent = [&]() {
        CHECK(mount->count(":Sr") == 0);
        CHECK(mount->count(":Sd") == 0);
        CHECK(mount->count(":MS#") == 0);
        CHECK_FALSE(driver->get_slewing());
    };

    SECTION("all four forms are InvalidOperation and nothing reaches the mount") {
        require_alpaca_error([&]() { driver->slew_to_coordinates_async(12.0, 45.0); },
                             alpacacore::AlpacaError::InvalidOperation);
        require_alpaca_error([&]() { driver->slew_to_coordinates(12.0, 45.0); },
                             alpacacore::AlpacaError::InvalidOperation);
        // Each form refuses under its own name (#1379).
        for (const auto& [form, who] : std::vector<std::pair<std::function<void()>, std::string>>{
                 {[&]() { driver->slew_to_target_async(); }, "SlewToTargetAsync"},
                 {[&]() { driver->slew_to_target(); }, "SlewToTarget"}}) {
            const auto error = alpaca_error_of(form);
            CHECK(error.first == alpacacore::AlpacaError::InvalidOperation);
            CHECK(error.second == who + " requires Tracking to be true");
        }
        nothing_sent();
    }

    SECTION("a bad coordinate is InvalidValue first") {
        require_alpaca_error([&]() { driver->slew_to_coordinates_async(25.0, 45.0); },
                             alpacacore::AlpacaError::InvalidValue);
        nothing_sent();
    }

    SECTION("parked is InvalidWhileParked first") {
        mount->set_status("nNPHEo180#");  // parked at home, not tracking
        driver->set_connected(false);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        mount->clear_log();
        require_alpaca_error([&]() { driver->slew_to_coordinates_async(12.0, 45.0); },
                             alpacacore::AlpacaError::InvalidWhileParked);
        nothing_sent();
    }

    SECTION("a Tracking=false just written counts as off") {
        mount->set_status("NpEW180#");  // the mount still reports tracking
        REQUIRE_NOTHROW(driver->set_tracking(true));
        REQUIRE_NOTHROW(driver->set_tracking(false));
        mount->clear_log();
        require_alpaca_error([&]() { driver->slew_to_coordinates_async(12.0, 45.0); },
                             alpacacore::AlpacaError::InvalidOperation);
        nothing_sent();
    }

    SECTION("with Tracking on the slew goes out") {
        REQUIRE_NOTHROW(driver->set_tracking(true));
        mount->set_status("NpEW180#");
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 45.0));
        CHECK(mount->count(":MS#") == 1);
    }

    driver->set_connected(false);
}

// #1377: ITelescopeV4 refuses an Alt/Az slew while Tracking is true (a tracking
// mount drifts off the requested Alt/Az). Without Tracking it goes out.
TEST_CASE("OnStep Telescope Driver - an Alt/Az slew is refused while Tracking is true", "[onstep][telescope][unit]") {
    auto mount = onstep4_mount("nNpEW180#");  // not tracking, not slewing, not parked
    alpacacore::test::FakeMountServer server(alpacacore::test::onstep_responder(mount));
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    REQUIRE_FALSE(driver->get_tracking());
    mount->clear_log();

    const auto nothing_sent = [&]() {
        CHECK(mount->count(":Sr") == 0);
        CHECK(mount->count(":Sd") == 0);
        CHECK(mount->count(":MS#") == 0);
    };

    SECTION("with Tracking off the slew goes out") {
        REQUIRE_NOTHROW(driver->slew_to_alt_az_async(45.0, 180.0));
        CHECK(mount->count(":MS#") == 1);
    }

    SECTION("with Tracking on both forms are InvalidOperation under their own names") {
        REQUIRE_NOTHROW(driver->set_tracking(true));
        mount->set_status("NpEW180#");  // tracking
        mount->clear_log();
        const auto async_error = alpaca_error_of([&]() { driver->slew_to_alt_az_async(45.0, 180.0); });
        CHECK(async_error.first == alpacacore::AlpacaError::InvalidOperation);
        CHECK(async_error.second.rfind("SlewToAltAzAsync ", 0) == 0);
        const auto sync_error = alpaca_error_of([&]() { driver->slew_to_alt_az(45.0, 180.0); });
        CHECK(sync_error.first == alpacacore::AlpacaError::InvalidOperation);
        CHECK(sync_error.second.rfind("SlewToAltAz ", 0) == 0);
        nothing_sent();
    }

    SECTION("a bad altitude is InvalidValue first") {
        REQUIRE_NOTHROW(driver->set_tracking(true));
        mount->clear_log();
        require_alpaca_error([&]() { driver->slew_to_alt_az_async(91.0, 180.0); },
                             alpacacore::AlpacaError::InvalidValue);
        nothing_sent();
    }

    SECTION("parked is InvalidWhileParked first, under the Alt/Az name") {
        mount->set_status("NPHEo180#");  // parked at home, tracking flag set
        driver->set_connected(false);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        mount->clear_log();
        const auto error = alpaca_error_of([&]() { driver->slew_to_alt_az_async(45.0, 180.0); });
        CHECK(error.first == alpacacore::AlpacaError::InvalidWhileParked);
        CHECK(error.second.rfind("SlewToAltAzAsync ", 0) == 0);
        nothing_sent();
    }

    driver->set_connected(false);
}

// #1379: OnStepX answers a GOTO sent while one runs by stopping the running one
// (Goto.cpp request(): CE_SLEW_IN_SLEW -> abort(), :MS# reply 5). The driver
// refuses the new slew first, so the running GOTO, park or home keeps going.
TEST_CASE("OnStep Telescope Driver - a slew while a GOTO runs is refused and the GOTO keeps going",
          "[onstep][telescope][unit]") {
    alpacacore::test::FakeTaskClock clock;   // the slew grace and the poll (decision 0005); outlives the driver
    auto mount = onstep4_mount("NpEW180#");  // tracking, not slewing
    alpacacore::test::FakeMountServer server(alpacacore::test::onstep_responder(mount));
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    REQUIRE(driver->get_tracking());
    driver->set_target_right_ascension(12.0);
    driver->set_target_declination(45.0);

    // A synchronous slew that is wrongly sent waits for the GOTO on the fake clock,
    // so each call runs on a thread with a real-time bound: a regression fails
    // here instead of hanging (the thread is released by ending the GOTO).
    const auto call_bounded = [&](const std::function<void()>& slew) {
        std::pair<int, std::string> error{-1, ""};
        std::atomic<bool> done{false};
        std::thread caller([&] {
            error = alpaca_error_of(slew);
            done = true;
        });
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (!done && std::chrono::steady_clock::now() < until) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        const bool returned = done;
        if (!returned) {
            mount->set_status("NpEW180#");  // end the GOTO so the waiting slew returns
            for (int i = 0; i < 200 && !done; ++i) {
                clock.advance(std::chrono::milliseconds(250));
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        }
        caller.join();
        CHECK(returned);  // a refused slew returns at once
        return error;
    };
    const auto refused_and_left_running = [&](const std::function<void()>& slew, const char* who) {
        mount->clear_log();
        const auto error = call_bounded(slew);
        INFO(error.second);
        CHECK(error.first == alpacacore::AlpacaError::InvalidOperation);
        CHECK(error.second == std::string(who) + " is not allowed while a GOTO is running");
        CHECK(mount->count(":Sr") == 0);
        CHECK(mount->count(":MS#") == 0);
        CHECK(mount->count(":Q") == 0);  // nothing is stopped
    };

    SECTION("our own GOTO, before the mount shows it") {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 45.0));
        refused_and_left_running([&]() { driver->slew_to_coordinates_async(13.0, 40.0); }, "SlewToCoordinatesAsync");
        CHECK(driver->get_slewing());
    }

    SECTION("our own GOTO the mount shows: every slew form") {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 45.0));
        mount->set_status("pEW180#");  // slewing, tracking
        observe_slewing(*driver, *mount, clock);
        refused_and_left_running([&]() { driver->slew_to_coordinates_async(13.0, 40.0); }, "SlewToCoordinatesAsync");
        refused_and_left_running([&]() { driver->slew_to_target_async(); }, "SlewToTargetAsync");
        refused_and_left_running([&]() { driver->slew_to_coordinates(13.0, 40.0); }, "SlewToCoordinates");
        refused_and_left_running([&]() { driver->slew_to_target(); }, "SlewToTarget");
        CHECK(driver->get_slewing());
    }

    SECTION("our own GOTO the mount shows, with Tracking off: the Alt/Az forms") {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 45.0));
        mount->set_status("npEW180#");  // slewing, not tracking: the Alt/Az check passes
        observe_slewing(*driver, *mount, clock);
        refused_and_left_running([&]() { driver->slew_to_alt_az_async(45.0, 180.0); }, "SlewToAltAzAsync");
        refused_and_left_running([&]() { driver->slew_to_alt_az(45.0, 180.0); }, "SlewToAltAz");
        CHECK(driver->get_slewing());
    }

    SECTION("a GOTO started elsewhere (handset)") {
        mount->set_status("pEW180#");                    // slewing, tracking: not ours
        clock.advance(std::chrono::milliseconds(2100));  // wakes the poll; the slew reads :GU# itself
        refused_and_left_running([&]() { driver->slew_to_coordinates_async(13.0, 40.0); }, "SlewToCoordinatesAsync");
    }

    SECTION("a park already moving") {
        REQUIRE_NOTHROW(driver->park());
        mount->set_status("pIEW180#");  // parking: a GOTO to the park position
        clock.advance(std::chrono::milliseconds(2100));
        refused_and_left_running([&]() { driver->slew_to_coordinates_async(13.0, 40.0); }, "SlewToCoordinatesAsync");
        CHECK(driver->get_slewing());
    }

    SECTION("once the GOTO has ended the next slew goes out") {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 45.0));
        mount->set_status("pEW180#");
        observe_slewing(*driver, *mount, clock);
        mount->set_status("NpEW180#");  // arrived, tracking
        REQUIRE(wait_slew_done(*driver, clock));
        mount->clear_log();
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(13.0, 40.0));
        CHECK(mount->count(":MS#") == 1);
    }

    SECTION("after an AbortSlew the next slew goes out, inside what was the slew grace") {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(12.0, 45.0));
        mount->set_status("NpEW180#");          // stopped
        REQUIRE_NOTHROW(driver->abort_slew());  // ends the 2 s grace; no clock advance
        mount->clear_log();
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(13.0, 40.0));
        CHECK(mount->count(":MS#") == 1);
    }

    driver->set_connected(false);
}

// AGENTS.md: InvalidValue precedes the connection check. The slews used to check
// the connection (and the park state) before their coordinates.
TEST_CASE("OnStep Telescope Driver - slews and syncs check their coordinates before the connection",
          "[onstep][telescope][unit]") {
    auto driver = make_driver(0);  // never connected
    const double nan = std::numeric_limits<double>::quiet_NaN();
    require_alpaca_error([&]() { driver->slew_to_coordinates_async(24.0, 0.0); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->slew_to_coordinates(12.0, 90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->slew_to_alt_az_async(91.0, 0.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->slew_to_alt_az(45.0, nan); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->slew_to_coordinates_async(12.0, 45.0); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->slew_to_alt_az_async(45.0, 180.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->sync_to_coordinates(24.0, 0.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->sync_to_coordinates(12.0, 45.0); }, alpacacore::AlpacaError::NotConnected);
}

// #1379: every :MS# refusal used to read "below horizon or limit". The error now
// names the reason from the reply digit (OnStepX Goto.command.cpp).
TEST_CASE("OnStep Telescope Driver - a refused GOTO reports the mount's reason", "[onstep][telescope][unit]") {
    auto mount = onstep4_mount("NpEW180#");  // tracking, not slewing
    alpacacore::test::FakeMountServer server(alpacacore::test::onstep_responder(mount));
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    struct Case {
        const char* reply;
        int code;
        const char* reason;
    };
    SECTION("each OnStepX refusal digit") {
        for (const Case& c : {Case{"1", alpacacore::AlpacaError::InvalidOperation, "below the horizon limit"},
                              Case{"2", alpacacore::AlpacaError::InvalidOperation, "above the overhead limit"},
                              Case{"3", alpacacore::AlpacaError::InvalidOperation, "in standby"},
                              Case{"4", alpacacore::AlpacaError::InvalidWhileParked, "the mount is parked or parking"},
                              Case{"5", alpacacore::AlpacaError::InvalidOperation, "the mount stopped it"},
                              Case{"6", alpacacore::AlpacaError::InvalidOperation, "outside the limits"},
                              Case{"7", alpacacore::AlpacaError::InvalidOperation, "a hardware fault"},
                              Case{"8", alpacacore::AlpacaError::InvalidOperation, "already moving"},
                              Case{"9", alpacacore::AlpacaError::InvalidOperation, "an unspecified error"}}) {
            mount->script(":MS", c.reply);
            const auto error = alpaca_error_of([&]() { driver->slew_to_coordinates_async(12.0, 45.0); });
            INFO("reply " << c.reply << ": " << error.second);
            CHECK(error.first == c.code);
            CHECK(error.second.rfind("SlewToCoordinatesAsync: the mount refused the GOTO: ", 0) == 0);
            CHECK(error.second.find(c.reason) != std::string::npos);
            CHECK(error.second.find(std::string("reply '") + c.reply + "'") != std::string::npos);
            CHECK_FALSE(driver->get_slewing());  // a refused GOTO is not a slew
        }
    }

    // OnStep and OnStepX reply with one digit (Command.ino, Goto.command.cpp); a
    // reply outside 0-9 still refuses, and the message shows what came back.
    SECTION("a reply that is not a known digit is an unknown reason") {
        mount->script(":MS", "X");
        const auto error = alpaca_error_of([&]() { driver->slew_to_coordinates_async(12.0, 45.0); });
        INFO(error.second);
        CHECK(error.first == alpacacore::AlpacaError::InvalidOperation);
        CHECK(error.second.find("an unknown reason") != std::string::npos);
        CHECK(error.second.find("reply 'X'") != std::string::npos);
    }

    driver->set_connected(false);
}

// #3018: OnStepX refuses a GOTO (reply 4) or a home (code 18) while a park runs, and the park runs on. The mount is
// not parked yet, so the refusal is InvalidOperation, not InvalidWhileParked, and nothing stops the park.
TEST_CASE("OnStep Telescope Driver - a GOTO or FindHome refused during a park is InvalidOperation and the park runs on",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->parking = true;
    }

    const auto home = alpaca_error_of([&] { on_clock(*mount, *driver, [&] { driver->find_home(); }); });
    INFO("FindHome: " << home.second);
    CHECK(home.first == alpacacore::AlpacaError::InvalidOperation);
    CHECK(home.second.find("(mount parked or parking)") != std::string::npos);

    const auto slew = alpaca_error_of([&] { driver->slew_to_coordinates_async(12.0, 45.0); });
    INFO("SlewToCoordinatesAsync: " << slew.second);
    CHECK(slew.first == alpacacore::AlpacaError::InvalidOperation);
    CHECK(slew.second.find("the mount is parked or parking") != std::string::npos);

    CHECK(mount->count(":Q") == 0);  // the park is left running
    driver->set_connected(false);
}

// #4255: OnStepX takes :Te# during a park, and on a servo mount or with MOUNT_ENABLE_IN_STANDBY ON the tracking
// outlives the park: the mount reads parked and tracks away. Tracking=true is refused while the park runs, before
// anything is sent; Tracking=false, a stop, still goes out.
TEST_CASE("OnStep Telescope Driver - Tracking=true during a park is refused and Tracking=false is sent (#4255)",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    mount->park_runs = true;
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    driver->park();  // taken at once: the write-through shows a slew, and only :GU# shows 'I'
    const auto during = alpaca_error_of([&] { driver->set_tracking(true); });
    INFO("Tracking=true: " << during.second);
    CHECK(during.first == alpacacore::AlpacaError::InvalidOperation);
    CHECK(during.second.find("parking") != std::string::npos);
    CHECK(mount->count(":Te#") == 0);
    CHECK(mount->count(":Q") == 0);  // the park is left running

    CHECK_NOTHROW(driver->set_tracking(false));
    CHECK(mount->count(":ST0#") == 1);

    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->parking = false;
        mount->goto_active = false;
        mount->parked = true;
    }
    // The park ended since the last status: the refusal names the parked mount.
    CHECK(alpaca_error_of([&] { driver->set_tracking(true); }).first == alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(mount->count(":Te#") == 0);
    driver->set_connected(false);
}

// #4255: a park another client or the hand controller started shows only as 'I'. When it has ended unparked since the
// last status (an abort on the hand controller), the write reads :GU# again and goes out.
TEST_CASE("OnStep Telescope Driver - Tracking=true reads the status again before it refuses for a park (#4255)",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->parking = true;
    }
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    CHECK(alpaca_error_of([&] { driver->set_tracking(true); }).first == alpacacore::AlpacaError::InvalidOperation);
    CHECK(mount->count(":Te#") == 0);

    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->parking = false;
    }
    CHECK_NOTHROW(driver->set_tracking(true));
    CHECK(mount->count(":Te#") == 1);
    driver->set_connected(false);
}

// #4255: a Park that still stops a MoveAxis has sent no :hP# yet, so no status shows it.
TEST_CASE("OnStep Telescope Driver - Tracking=true is refused while a Park waits for the mount to stop (#4255)",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    start_move(*driver, *mount, 0, 1.0);
    const auto waits_before = mount->clock.wait_count();
    driver->park();
    REQUIRE(mount->count(":hP#") == 0);
    CHECK(alpaca_error_of([&] { driver->set_tracking(true); }).first == alpacacore::AlpacaError::InvalidOperation);
    CHECK(mount->count(":Te#") == 0);
    REQUIRE_NOTHROW(settle(*mount, *driver, waits_before));
    CHECK(mount->count(":hP#") >= 1);  // the refused write left the Park to run
    driver->set_connected(false);
}

// #3018: while the park still runs its GOTO ('I' without 'N'), FindHome supersedes it as it does any slew: AbortSlew's
// stops end the park, and the home goes out once the mount is still.
TEST_CASE("OnStep Telescope Driver - FindHome during a park's GOTO stops the park and homes",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->parking = true;
        mount->goto_active = true;
    }

    REQUIRE_NOTHROW(on_clock(*mount, *driver, [&] { driver->find_home(); }));
    CHECK(mount->first(":Q#") < mount->first(":hC#"));
    CHECK(mount->count(":hC#") >= 1);
    driver->set_connected(false);
}

// #1379: Tracking, SetPark, Unpark and Sync sent their commands blind or ignored
// the reply, so a mount that refused them read as success. Each now reads the
// reply (a bare '0'/'1', or N/A# / En# for :CM#) and throws on a refusal, with
// the :GE# reason; a '0' that :GE# then calls no error is taken (as for :hP#).
TEST_CASE("OnStep Telescope Driver - a Tracking write SetPark Unpark or Sync the mount refuses throws",
          "[onstep][telescope][unit]") {
    alpacacore::test::FakeTaskClock clock;   // the poll (decision 0005); outlives the driver
    auto mount = onstep4_mount("NpEW180#");  // tracking, not slewing, not parked
    alpacacore::test::FakeMountServer server(alpacacore::test::onstep_responder(mount));
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    const auto refused = [&](const std::function<void()>& call, const std::string& prefix, const char* reason) {
        const auto error = alpaca_error_of(call);
        INFO(error.second);
        CHECK(error.first == alpacacore::AlpacaError::InvalidOperation);
        CHECK(error.second.rfind(prefix, 0) == 0);
        CHECK(error.second.find(reason) != std::string::npos);
    };

    SECTION("a Tracking write the mount refuses throws and leaves Tracking as the mount has it") {
        mount->refuse(":ST", "22#");  // OnStep 4.x: in motion
        refused([&]() { driver->set_tracking(false); }, "Tracking refused by the mount", "mount still in motion");
        CHECK(driver->get_tracking());  // the frame was not patched to the refused value
        CHECK(mount->count(":ST0#") == 1);
    }

    SECTION("a refused SetPark throws") {
        mount->refuse(":hQ", "22#");  // OnStepX Park::set(): a GOTO or guide move runs
        refused([&]() { driver->set_park(); }, "SetPark refused by the mount", "mount still in motion");
    }

    SECTION("a SetPark refused as already parked names it (#2885)") {
        mount->refuse(":hQ", "09#");
        refused([&]() { driver->set_park(); }, "SetPark refused by the mount", "already parked");
    }

    SECTION("a '0' that :GE# calls no error is taken") {
        mount->refuse(":hQ", "00#");
        REQUIRE_NOTHROW(driver->set_park());
        mount->refuse(":ST", "25#");
        REQUIRE_NOTHROW(driver->set_tracking(false));
    }

    // #1379 review: firmware without :GE# answers it with no two-digit code. The
    // driver has then just re-read :GU#, which decides where it can.
    SECTION("a 0 with no :GE# code: :GU# decides for Unpark and Tracking, SetPark stays refused") {
        mount->refuse(":hR", "?#");         // not a code
        REQUIRE_NOTHROW(driver->unpark());  // :GU# shows not parked: taken
        CHECK_FALSE(driver->get_at_park());
        mount->refuse(":ST", "?#");
        REQUIRE_NOTHROW(driver->set_tracking(true));  // :GU# already shows tracking: taken
        refused([&]() { driver->set_tracking(false); }, "Tracking refused by the mount", "no reason given");
        mount->refuse(":hQ", "?#");
        refused([&]() { driver->set_park(); }, "SetPark refused by the mount", "no reason given");
        mount->set_status("nNPHEo180#");  // parked
        driver->set_connected(false);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        mount->refuse(":hR", "?#");
        refused([&]() { driver->unpark(); }, "Unpark refused by the mount", "no reason given");
        CHECK(driver->get_at_park());
    }

    SECTION("a refused Unpark throws and the mount stays parked; 'not parked' is a no-op") {
        mount->set_status("nNPHEo180#");  // parked at home
        driver->set_connected(false);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        REQUIRE(driver->get_at_park());
        mount->refuse(":hR", "21#");  // OnStepX Park::restore(): motor fault
        refused([&]() { driver->unpark(); }, "Unpark refused by the mount", "hardware fault");
        CHECK(driver->get_at_park());
        mount->refuse(":hR", "11#");  // not parked
        REQUIRE_NOTHROW(driver->unpark());
        CHECK_FALSE(driver->get_at_park());
    }

    SECTION("a Sync the mount refuses throws with the reason; both forms under their names") {
        mount->script(":CM", "E6#");  // outside limits
        auto error = alpaca_error_of([&]() { driver->sync_to_coordinates(12.0, 45.0); });
        INFO(error.second);
        CHECK(error.first == alpacacore::AlpacaError::InvalidOperation);
        CHECK(error.second.rfind("SyncToCoordinates: the mount refused the sync: ", 0) == 0);
        CHECK(error.second.find("outside the limits") != std::string::npos);
        CHECK(error.second.find(":CM# reply 'E6'") != std::string::npos);
        driver->set_target_right_ascension(12.0);
        driver->set_target_declination(45.0);
        error = alpaca_error_of([&]() { driver->sync_to_target(); });
        CHECK(error.second.rfind("SyncToTarget: ", 0) == 0);
        mount->unscript(":CM");
        REQUIRE_NOTHROW(driver->sync_to_coordinates(12.0, 45.0));
    }

    SECTION("a Sync during a GOTO is refused before anything is sent") {
        mount->set_status("pEW180#");                    // a GOTO runs
        clock.advance(std::chrono::milliseconds(2100));  // wakes the poll; the Sync reads :GU# itself
        mount->clear_log();
        const auto error = alpaca_error_of([&]() { driver->sync_to_coordinates(12.0, 45.0); });
        CHECK(error.first == alpacacore::AlpacaError::InvalidOperation);
        CHECK(error.second == "SyncToCoordinates is not allowed while a GOTO is running");
        CHECK(mount->count(":Sr") == 0);
        CHECK(mount->count(":CM#") == 0);
    }

    driver->set_connected(false);
}

// #910: set_connected(true) holds the driver mutex for the whole connect, so a
// Connected read that took it waited for the whole connect. The router checks
// Connecting before its own Connected reads; DeviceState does not, and a read
// that lands just before the connect task shows as running gets past it.
TEST_CASE("OnStep Telescope Driver - Connected answers while a connect is in flight", "[onstep][telescope][unit]") {
    std::atomic<bool> in_slow_reply{false};
    std::atomic<bool> release{false};
    alpacacore::test::FakeMountServer server([&](const std::string& chunk) {
        if (chunk.rfind(":GVN", 0) == 0) {
            // The firmware query runs inside set_connected(true), under mutex_.
            in_slow_reply = true;
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
            while (!release && std::chrono::steady_clock::now() < deadline) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            return std::string("10.23a#");
        }
        if (chunk.size() >= 2 && chunk[0] == 'K') {
            return std::string(1, chunk[1]) + "#";
        }
        return std::string("0#");
    });
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 5000;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);

    driver->connect();
    const auto wait_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!in_slow_reply && std::chrono::steady_clock::now() < wait_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    REQUIRE(in_slow_reply);  // the connect is now parked in the firmware query
    REQUIRE(driver->get_connecting());

    auto start = std::chrono::steady_clock::now();
    const bool connected_mid_connect = driver->get_connected();
    const auto connected_elapsed = std::chrono::steady_clock::now() - start;
    // DeviceState has no Connecting gate in the router: it is the read that stalled.
    start = std::chrono::steady_clock::now();
    const auto state_mid_connect = driver->get_device_state();
    const auto state_elapsed = std::chrono::steady_clock::now() - start;
    release = true;
    CHECK(connected_elapsed < std::chrono::milliseconds(500));
    CHECK_FALSE(connected_mid_connect);  // Connected stays false until the connect has finished
    CHECK(state_elapsed < std::chrono::milliseconds(500));
    CHECK(state_mid_connect.empty());

    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(driver->get_connected());
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());

    // A reconnect starts from a cleared flag: the first session's published
    // Connected must not show through the second connect's warm-up.
    in_slow_reply = false;
    release = false;
    driver->connect();
    const auto again_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!in_slow_reply && std::chrono::steady_clock::now() < again_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    const bool held_again = in_slow_reply;
    const bool connected_mid_reconnect = driver->get_connected();
    release = true;
    REQUIRE(held_again);
    CHECK_FALSE(connected_mid_reconnect);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// #1762 B4: members no case called while connected. These four read no mount
// reply when called: GuideRate serves what the connect read from :GX90# (this
// fake answers "0", which is no answer, so the rate is unknown;
// CanSetGuideRates is false), and the optics are the device config's
// values, so each case also checks that nothing reached the mount.
namespace {
std::unique_ptr<alpacacore::TelescopeDriver> connect_scripted(alpacacore::test::FakeMountServer& server) {
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    return driver;
}
}  // namespace

TEST_CASE("OnStep Telescope Driver - an unknown GuideRate raises, and no GuideRate can be written",
          "[onstep][telescope][unit]") {
    auto mount = onstep4_mount("nNpEW180#");
    alpacacore::test::FakeMountServer server(alpacacore::test::onstep_responder(mount));
    REQUIRE(server.ok());
    auto driver = connect_scripted(server);
    mount->clear_log();

    require_alpaca_error([&]() { (void)driver->get_guide_rate(); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_can_set_guide_rates());
    // The one-axis writes too: they read no rate first, so an unknown one does not change their answer (#3921).
    require_alpaca_error([&]() { driver->set_guide_rate({0.002, 0.002}); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&]() { driver->set_guide_rate_right_ascension(0.002); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&]() { driver->set_guide_rate_declination(0.002); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK(mount->count(":") == 0);
    driver->set_connected(false);
}

TEST_CASE("OnStep Telescope Driver - the aperture and focal length members read back what was set",
          "[onstep][telescope][unit]") {
    auto mount = onstep4_mount("nNpEW180#");
    alpacacore::test::FakeMountServer server(alpacacore::test::onstep_responder(mount));
    REQUIRE(server.ok());
    auto driver = connect_scripted(server);
    mount->clear_log();

    driver->set_aperture_diameter(0.2);
    CHECK(driver->get_aperture_diameter() == 0.2);
    CHECK(std::fabs(driver->get_aperture_area() - 0.01 * 3.14159265358979323846) < 1e-12);  // pi r^2, r = 0.1 m
    driver->set_aperture_diameter(0.0);
    CHECK(driver->get_aperture_diameter() == 0.0);
    CHECK(driver->get_aperture_area() == 0.0);
    driver->set_focal_length(1.2);
    CHECK(driver->get_focal_length() == 1.2);
    require_alpaca_error([&]() { driver->set_focal_length(-1.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_focal_length() == 1.2);  // a refused write keeps the value
    CHECK(mount->count(":") == 0);
    driver->set_connected(false);
}

TEST_CASE("OnStep Telescope Driver - CanMoveAxis is true for the RA and Dec axes only", "[onstep][telescope][unit]") {
    // A MoveAxis(2) that passed its argument check would index past the driver's two axes, and may never return:
    // the case fails in 60 s instead of hanging (#3274).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    auto mount = onstep4_mount("nNpEW180#");
    alpacacore::test::FakeMountServer server(alpacacore::test::onstep_responder(mount));
    REQUIRE(server.ok());
    auto driver = connect_scripted(server);

    CHECK(driver->get_can_move_axis(0));
    CHECK(driver->get_can_move_axis(1));
    CHECK_FALSE(driver->get_can_move_axis(2));  // no third (rotator) axis
    require_alpaca_error([&]() { (void)driver->get_can_move_axis(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { (void)driver->get_can_move_axis(3); }, alpacacore::AlpacaError::InvalidValue);
    // MoveAxis agrees: the axis CanMoveAxis says no to is refused before anything is sent.
    mount->clear_log();
    require_alpaca_error([&]() { driver->move_axis(2, 1.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(mount->count(":M") == 0);
    driver->set_connected(false);
}

// #1298: the LST helper cut UTC to whole seconds.
TEST_CASE("OnStep Telescope Driver - SiderealTime follows the clock to under a second", "[onstep][telescope][unit]") {
    alpacacore::test::FakeMountServer server([](const std::string& chunk) {
        if (chunk.size() >= 2 && chunk[0] == 'K') {
            return std::string(1, chunk[1]) + "#";
        }
        return std::string("0#");
    });
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    alpacacore::test::check_sidereal_time_follows_the_clock(*driver);
    driver->set_connected(false);
}

// #2406 (motion fails closed, #2396): the bounds and stop checks the OnStep driver had none of.
namespace {

struct BoundedOnStep {
    // First, so it outlives the driver's teardown: a slew or Park body that deadlocks holding the state lock blocks
    // the case's next poll tick, Slewing read or Disconnect, which no wait in the case can bound. The case then fails
    // in 60 s, not at Mull's timeout (#3274); a passing case ends long before.
    alpacacore::test::CaseWatchdog watchdog{std::chrono::seconds(60)};
    alpacacore::test::FakeTaskClock clock;                              // outlives the driver (decision 0005)
    std::shared_ptr<ScriptedOnStep> mount = onstep4_mount("NpEW180#");  // tracking, not slewing
    alpacacore::test::FakeMountServer server{alpacacore::test::onstep_responder(mount)};
    // #2960: the thread of each stop-check body, in start order (the "body_start" seam), and the case's own hook.
    // Declared before the driver, so they outlive the bodies the driver joins.
    std::mutex hook_mutex;
    std::vector<std::thread::id> check_threads;
    std::function<void(const char*)> case_hook;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    // `gx93`/`gxe4`: the base slew rate replies the connect reads (empty: the default mount's, which do not read).
    explicit BoundedOnStep(const char* gx93 = "", const char* gxe4 = "") {
        REQUIRE(server.ok());
        mount->gx93 = gx93;
        mount->gxe4 = gxe4;
        alpacacore::vendor::onstep::ConnectionInfo conn;
        conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
        conn.host = "127.0.0.1";
        conn.tcp_port = server.port();
        conn.response_timeout_ms = 200;
        driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn, clock);
        alpacacore::vendor::onstep::seams_for_testing(*driver).abort_verify.set([this](const char* where) {
            std::function<void(const char*)> hook;
            {
                const std::lock_guard<std::mutex> lock(hook_mutex);
                if (std::string(where) == "body_start") check_threads.push_back(std::this_thread::get_id());
                hook = case_hook;
            }
            if (hook) hook(where);  // outside hook_mutex: a case hook may wait for a check (start_and_wait_parked())
        });
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        REQUIRE(driver->get_tracking());
    }
    ~BoundedOnStep() {
        if (driver) driver->set_connected(false);
    }
    // Moves virtual time and takes one status-poll tick.
    // `tick_fails`: the tick's :GU# is meant to fail, so the tick reports no healthy link (the loss latch may close
    // it).
    void poll_after(std::chrono::milliseconds d, bool tick_fails = false) {
        clock.advance(d);
        (void)clock.wait_for_woken_settled(std::chrono::seconds(5));
        const bool healthy = alpacacore::vendor::onstep::poll_status_now_for_testing(*driver);
        if (!tick_fails) {
            REQUIRE(healthy);
        }
    }
    // 5 s of 250 ms steps: past the 3 s of a stop check (#2698) that wait_check_parked() saw park.
    void run_stop_check() {
        for (int step = 0; step < 20; ++step) {
            poll_after(std::chrono::milliseconds(250));
        }
    }
    // The case's own stop-check hook (OnStepTelescopeSeams::abort_verify); empty clears it.
    void set_case_hook(std::function<void(const char*)> hook) {
        const std::lock_guard<std::mutex> lock(hook_mutex);
        case_hook = std::move(hook);
    }
    std::size_t checks_started() {
        const std::lock_guard<std::mutex> lock(hook_mutex);
        return check_threads.size();
    }
    // Waits (real time, at most 5 s each) until the stop check that starts after the first `before` ones has parked
    // on the clock (#2960). The loop in run_stop_check() waits only for threads an advance woke, so a body thread
    // the scheduler runs late would otherwise miss its steps and not finish inside them. Call it with no driver lock
    // held, on the test thread or a hook thread.
    bool wait_check_parked(std::size_t before) {
        std::thread::id body;
        const bool started = alpacacore::test::wait_until(
            [&] {
                const std::lock_guard<std::mutex> lock(hook_mutex);
                if (check_threads.size() <= before) return false;
                body = check_threads[before];
                return true;
            },
            std::chrono::seconds(5));
        return started && clock.wait_for_waiter_thread(body, std::chrono::seconds(5));
    }
    // Runs `start`, then waits until the stop check it began has parked on the clock (wait_check_parked()).
    template <typename Start>
    bool start_and_wait_parked(Start&& start) {
        const std::size_t before = checks_started();
        start();
        return wait_check_parked(before);
    }
};

}  // namespace

TEST_CASE("OnStep Telescope Driver - an async GOTO still running past its bound is stopped and Slewing raises",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
    rig.mount->set_status("pEW180#");  // slewing, tracking: the GOTO never ends
    observe_slewing(*rig.driver, *rig.mount, rig.clock);
    CHECK(rig.mount->count(":Q#") == 0);

    rig.poll_after(std::chrono::seconds(120));
    CHECK(rig.mount->count(":Q#") == 1);
    require_alpaca_error([&] { (void)rig.driver->get_slewing(); }, alpacacore::AlpacaError::DriverException);

    rig.mount->set_status("NpEW180#");          // the stop landed
    REQUIRE_NOTHROW(rig.driver->abort_slew());  // a new motion command clears the stored failure
    rig.poll_after(std::chrono::seconds(1));
    CHECK_FALSE(rig.driver->get_slewing());
}

// #2698: the stops the 120 s bound sends are checked by the same verified stop as AbortSlew's. The poll tick starts
// the check once its locks are released; a mount that keeps the GOTO running gets 3 stops in all, and Slewing raises
// the bound text with util::kStopNotVerifiedText appended.
TEST_CASE("OnStep Telescope Driver - a GOTO bound stop the mount ignores is sent again, then Slewing raises",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
    rig.mount->set_status("pEW180#");  // slewing, tracking: the GOTO never ends, and no stop takes
    observe_slewing(*rig.driver, *rig.mount, rig.clock);

    REQUIRE(rig.start_and_wait_parked([&] { rig.poll_after(std::chrono::seconds(120)); }));
    CHECK(rig.mount->count(":Q#") == 1);
    rig.run_stop_check();
    CHECK(rig.mount->count(":Q#") == 3);
    std::string message;
    try {
        (void)rig.driver->get_slewing();
    } catch (const alpacacore::AlpacaException& ex) {
        message = ex.what();
    }
    CHECK(message.find("The GOTO did not end within 120 s; the driver stopped it") != std::string::npos);
    CHECK(message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
}

TEST_CASE("OnStep Telescope Driver - a synchronous GOTO that times out stops the mount first",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    alpacacore::vendor::onstep::set_status_poll_paused_for_testing(*rig.driver, true);  // the wait reads :GU#
    bool timed_out = false;
    try {
        run_synchronous_slew(
            rig.clock, [&] { rig.driver->slew_to_coordinates(12.0, 45.0); },
            [&] {
                rig.mount->set_status("pEW180#");  // the mount shows the GOTO, which never ends
                // A frame no tick refreshes for 30 s is a lost link (#2495): four ticks inside the 120 s bound keep
                // it fresh, and none reaches the poll's own bound check.
                for (int i = 0; i < 4; ++i) {
                    rig.clock.advance(std::chrono::seconds(29));
                    (void)rig.clock.wait_for_woken_settled(std::chrono::seconds(5));
                    REQUIRE(alpacacore::vendor::onstep::poll_status_now_for_testing(*rig.driver));
                }
                rig.clock.advance(std::chrono::seconds(5));  // 121 s: past the wait's own timeout
            });
    } catch (const alpacacore::AlpacaException& ex) {
        timed_out = ex.error_code() == alpacacore::AlpacaError::DriverException;
    }
    CHECK(timed_out);
    CHECK(rig.mount->count(":Q#") == 1);
}

// #2698: the stops the synchronous slew's own timeout sends are checked too, started as the slew call returns (the
// status poll stays paused here, so no poll tick starts it).
TEST_CASE("OnStep Telescope Driver - a synchronous GOTO timeout stop the mount ignores is sent again",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    alpacacore::vendor::onstep::set_status_poll_paused_for_testing(*rig.driver, true);  // the wait reads :GU#
    const std::size_t checks_before = rig.checks_started();
    CHECK_THROWS_AS(run_synchronous_slew(
                        rig.clock, [&] { rig.driver->slew_to_coordinates(12.0, 45.0); },
                        [&] {
                            rig.mount->set_status("pEW180#");  // the GOTO never ends, and no stop takes
                            for (int i = 0; i < 4; ++i) {      // fresh frames inside the 120 s bound (#2495)
                                rig.clock.advance(std::chrono::seconds(29));
                                (void)rig.clock.wait_for_woken_settled(std::chrono::seconds(5));
                                REQUIRE(alpacacore::vendor::onstep::poll_status_now_for_testing(*rig.driver));
                            }
                            rig.clock.advance(std::chrono::seconds(5));  // 121 s: past the wait's own timeout
                        }),
                    alpacacore::AlpacaException);
    CHECK(rig.mount->count(":Q#") == 1);
    // The check the slew call started as it returned.
    REQUIRE(rig.wait_check_parked(checks_before));
    for (int step = 0; step < 20; ++step) {  // 5 s, no poll tick
        rig.clock.advance(std::chrono::milliseconds(250));
        (void)rig.clock.wait_for_woken_settled(std::chrono::seconds(5));
    }
    CHECK(rig.mount->count(":Q#") == 3);
    std::string message;
    try {
        (void)rig.driver->get_slewing();
    } catch (const alpacacore::AlpacaException& ex) {
        message = ex.what();
    }
    CHECK(message.find("The GOTO did not end within 120 s; the driver stopped it") != std::string::npos);
    CHECK(message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
}

TEST_CASE("OnStep Telescope Driver - a GOTO whose :MS# reply is lost is stopped",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    rig.mount->script(":MS", "");  // no digit before the reply timeout
    CHECK_THROWS_AS(rig.driver->slew_to_coordinates_async(12.0, 45.0), alpacacore::AlpacaException);
    CHECK(rig.mount->count(":Q#") == 1);
}

TEST_CASE("OnStep Telescope Driver - an AbortSlew the mount ignores is sent again, then Slewing raises",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
    rig.mount->set_status("pEW180#");  // still slewing after every stop
    observe_slewing(*rig.driver, *rig.mount, rig.clock);

    REQUIRE(rig.start_and_wait_parked([&] { rig.driver->abort_slew(); }));
    CHECK(rig.mount->count(":Q#") == 1);
    rig.run_stop_check();
    CHECK(rig.mount->count(":Q#") == 3);  // three stops in all
    require_alpaca_error([&] { (void)rig.driver->get_slewing(); }, alpacacore::AlpacaError::DriverException);
}

TEST_CASE("OnStep Telescope Driver - an AbortSlew the mount obeys is not sent again",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
    rig.mount->set_status("pEW180#");
    observe_slewing(*rig.driver, *rig.mount, rig.clock);

    REQUIRE(rig.start_and_wait_parked([&] { rig.driver->abort_slew(); }));
    for (int step = 0; step < 12 && rig.mount->count(":Q#") < 2; ++step) {
        rig.poll_after(std::chrono::milliseconds(250));  // still braking: one more round
    }
    CHECK(rig.mount->count(":Q#") == 2);
    rig.mount->set_status("NpEW180#");  // stopped
    for (int step = 0; step < 16; ++step) {
        rig.poll_after(std::chrono::milliseconds(250));  // verified once two position reads 500 ms apart agree
    }
    CHECK(rig.mount->count(":Q#") == 2);
    CHECK_FALSE(rig.driver->get_slewing());
}

// #2698: a stop the check sends again that fails is logged at ERROR with what it was (#2406), and the check ends there.
TEST_CASE("OnStep Telescope Driver - an AbortSlew re-send that fails is logged at ERROR",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
    rig.mount->set_status("pEW180#");  // still slewing after the stop
    observe_slewing(*rig.driver, *rig.mount, rig.clock);
    REQUIRE(rig.start_and_wait_parked([&] { rig.driver->abort_slew(); }));
    std::atomic<int> errors{0};
    const alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Warn, [&errors](alpacacore::logging::LogLevel level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Error &&
                message.find("AbortSlew re-send failed (") != std::string_view::npos) {
                errors.fetch_add(1);
            }
        });
    rig.server.hang_up_on(":Q#");  // the re-send's first stop finds the controller gone
    for (int step = 0; step < 16 && errors.load() == 0; ++step) {
        rig.poll_after(std::chrono::milliseconds(250), /*tick_fails=*/true);
    }
    CHECK(errors.load() >= 1);
}

// #4146: a stop check that cannot start (its slot refused, or anything else thrown at its start) verified nothing. The
// AbortSlew that asked for it returns, for its stops went out; Slewing raises why until the next command or a
// reconnect, and the next Connect sends the stop first.
TEST_CASE("OnStep Telescope Driver - an AbortSlew whose stop check cannot start leaves Slewing raising it (#4146)",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
    rig.mount->set_status("pEW180#");
    observe_slewing(*rig.driver, *rig.mount, rig.clock);
    const bool standard = GENERATE(true, false);
    rig.set_case_hook([standard](const char* where) {
        if (std::string(where) != "before_start") return;
        if (standard) throw std::runtime_error("no thread");
        throw 7;
    });
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    const std::string expected = std::string("The stop is not verified, the stop check did not start: ") +
                                 (standard ? "no thread" : "unknown exception");
    const auto slewing_error = [&] {
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { (void)rig.driver->get_slewing(); }, &message) ==
              alpacacore::AlpacaError::DriverException);
        return message;
    };
    CHECK(slewing_error() == expected);
    rig.poll_after(std::chrono::seconds(1));
    CHECK(slewing_error() == expected);
    CHECK(rig.mount->count(":Q#") == 1);
    CHECK(rig.checks_started() == 0);
    SECTION("the next Connect sends the stop") {
        rig.driver->set_connected(false);
        rig.set_case_hook({});
        REQUIRE(alpacacore::test::settle_connected(*rig.driver, true, std::chrono::seconds(5)));
        CHECK(rig.mount->count(":Q#") == 2);
    }
    SECTION("the next AbortSlew clears it") {
        rig.set_case_hook({});
        rig.mount->set_status("NpEW180#");
        REQUIRE_NOTHROW(rig.driver->abort_slew());
        CHECK(alpacacore::test::error_code_of([&] { (void)rig.driver->get_slewing(); }) == 0);
    }
}

// #4146: a Disconnect ends the check of an older stop, so a check that then cannot start reports nothing.
// Falsified by: onstep_telescope_driver.cpp fail_abort_verify_start() without the `!connected_` test (Mull, #4190).
TEST_CASE("OnStep Telescope Driver - a stop check that cannot start after a Disconnect reports nothing (#4190)",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
    rig.mount->set_status("pEW180#");
    observe_slewing(*rig.driver, *rig.mount, rig.clock);
    bool disconnected = false;
    rig.set_case_hook([&](const char* where) {
        if (std::string(where) != "before_start") return;
        rig.driver->set_connected(false);
        disconnected = true;
        throw std::runtime_error("no thread");
    });
    std::atomic<int> errors{0};
    const alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Warn, [&errors](alpacacore::logging::LogLevel, std::string_view message) {
            if (message.find("the stop check did not start") != std::string_view::npos) errors.fetch_add(1);
        });
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    REQUIRE(disconnected);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(errors.load() == 0);
}

// #2698: AbortSlew runs util::run_verified_stop(): a :GU# that reads "no motion" while the position still moves is not
// a verified stop. The stops go out again, and after the third Slewing raises util::kStopNotVerifiedText.
TEST_CASE("OnStep Telescope Driver - an AbortSlew whose status reads stopped while the position moves is not verified",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
    rig.mount->set_status("pEW180#");
    observe_slewing(*rig.driver, *rig.mount, rig.clock);

    REQUIRE(rig.start_and_wait_parked([&] { rig.driver->abort_slew(); }));
    CHECK(rig.mount->count(":Q#") == 1);
    rig.mount->set_status("NpEW180#");  // :GU# shows no motion at once
    for (int step = 1; step <= 20; ++step) {
        rig.mount->set_position(12.0, 45.0 + step / 60.0);  // 60 arcsec of Dec per 250 ms: still moving
        rig.poll_after(std::chrono::milliseconds(250));
    }
    CHECK(rig.mount->count(":Q#") == 3);
    std::string message;
    try {
        (void)rig.driver->get_slewing();
    } catch (const alpacacore::AlpacaException& ex) {
        message = ex.what();
    }
    CHECK(message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
}

// A slow mount's AbortSlew: the stop check's budget is the slowest stop at the base slew rate read at connect plus 2 s
// (OnStepX brakes over SLEW_ACCELERATION_DIST, 5 degrees by default, at every slew-speed preset down to 0.5x: 2 x 5 /
// (0.5 x 1.5) = 13.3 s at 1.5 deg/s, so the budget is 15.33 s). The stops stay at 0, 1 and 2 s and the check watches
// on. A mount that reads moving until 14 s after the stop is verified after those three stops, where the fixed 3 s
// failed it with "still reports motion after 3 stops"; one that never stops fails at 15.33 s. A 0.00025 deg/s base
// would ask hours: the budget stops at 25 s; a 200 deg/s base asks 2.1 s, and the 3 s floor applies. Falsified by:
// seed_motion_bounds_locked() not setting stop_budget_ms_, or run_abort_verify() not passing stop_budget() (the 1.5
// deg/s sections fail at 3 s), or the
// + kStopSpare dropped (the first section fails at 13.3 s), or the std::min(..., kStopBudgetCap) dropped (the third
// section is not yet failed at 25.25 s), or the std::max(..., util::kStopVerifyBudget) dropped (the 200 deg/s section
// fails at 2.1 s), or the budget not reset on a relink (the last section is not yet failed at 3.25 s).
TEST_CASE("OnStep Telescope Driver - an AbortSlew's stop check waits for a slow mount, up to 25 s",
          "[onstep][telescope][unit][goto-safety]") {
    SECTION("1.5 deg/s: moving until 14 s after the stop is verified") {
        BoundedOnStep rig("166.667", "4000");
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
        rig.mount->set_status("pEW180#");
        observe_slewing(*rig.driver, *rig.mount, rig.clock);
        REQUIRE(rig.start_and_wait_parked([&] { rig.driver->abort_slew(); }));
        for (int step = 1; step <= 60; ++step) {
            if (step == 57) rig.mount->set_status("NpEW180#");  // the axis stops 14 s after the first stop
            rig.poll_after(std::chrono::milliseconds(250));
            if (step == 3) CHECK(rig.mount->count(":Q#") == 1);   // 0.75 s: only the first stop
            if (step == 5) CHECK(rig.mount->count(":Q#") == 2);   // 1.25 s: resent at 1 s
            if (step == 9) CHECK(rig.mount->count(":Q#") == 3);   // 2.25 s: resent at 2 s
            if (step == 40) CHECK(rig.mount->count(":Q#") == 3);  // 10 s: no stop after the third
        }
        CHECK(rig.mount->count(":Q#") == 3);  // the first stop and the resends at 1 s and 2 s, none after
        CHECK_NOTHROW((void)rig.driver->get_slewing());
    }
    SECTION("1.5 deg/s: a mount that never stops fails at 15.33 s (seen at 15.75 s), not before") {
        BoundedOnStep rig("166.667", "4000");
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
        rig.mount->set_status("pEW180#");
        observe_slewing(*rig.driver, *rig.mount, rig.clock);
        REQUIRE(rig.start_and_wait_parked([&] { rig.driver->abort_slew(); }));
        for (int step = 1; step <= 61; ++step) {  // 15.25 s
            rig.poll_after(std::chrono::milliseconds(250));
        }
        CHECK_NOTHROW((void)rig.driver->get_slewing());
        for (int step = 1; step <= 2; ++step) {  // 15.75 s
            rig.poll_after(std::chrono::milliseconds(250));
        }
        std::string message;
        try {
            (void)rig.driver->get_slewing();
        } catch (const alpacacore::AlpacaException& ex) {
            message = ex.what();
        }
        CHECK(message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
        CHECK(rig.mount->count(":Q#") == 3);
    }
    SECTION("0.00025 deg/s: a mount that never stops fails at 25 s, not before") {
        BoundedOnStep rig("1000000.000", "4000");
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
        rig.mount->set_status("pEW180#");
        observe_slewing(*rig.driver, *rig.mount, rig.clock);
        REQUIRE(rig.start_and_wait_parked([&] { rig.driver->abort_slew(); }));
        for (int step = 1; step <= 99; ++step) {  // 24.75 s
            rig.poll_after(std::chrono::milliseconds(250));
        }
        CHECK_NOTHROW((void)rig.driver->get_slewing());
        for (int step = 1; step <= 2; ++step) {  // 25.25 s
            rig.poll_after(std::chrono::milliseconds(250));
        }
        std::string message;
        try {
            (void)rig.driver->get_slewing();
        } catch (const alpacacore::AlpacaException& ex) {
            message = ex.what();
        }
        CHECK(message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
        CHECK(rig.mount->count(":Q#") == 3);
    }
    SECTION("200 deg/s: the raw budget is 2.1 s, and a mount that never stops still gets the 3 s floor") {
        BoundedOnStep rig("1.250", "4000");
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
        rig.mount->set_status("pEW180#");
        observe_slewing(*rig.driver, *rig.mount, rig.clock);
        REQUIRE(rig.start_and_wait_parked([&] { rig.driver->abort_slew(); }));
        for (int step = 1; step <= 11; ++step) {  // 2.75 s
            rig.poll_after(std::chrono::milliseconds(250));
        }
        CHECK_NOTHROW((void)rig.driver->get_slewing());
        for (int step = 1; step <= 2; ++step) {  // 3.25 s
            rig.poll_after(std::chrono::milliseconds(250));
        }
        std::string message;
        try {
            (void)rig.driver->get_slewing();
        } catch (const alpacacore::AlpacaException& ex) {
            message = ex.what();
        }
        CHECK(message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    }
    SECTION("a relink to a mount whose rate no longer reads goes back to the 3 s check") {
        BoundedOnStep rig("166.667", "4000");  // 1.5 deg/s: 15.33 s
        rig.mount->gx93 = "";
        rig.mount->gxe4 = "";
        rig.driver->set_connected(false);
        rig.driver->set_connected(true);
        REQUIRE(alpacacore::test::settle_connected(*rig.driver, true, std::chrono::seconds(5)));
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
        rig.mount->set_status("pEW180#");
        observe_slewing(*rig.driver, *rig.mount, rig.clock);
        REQUIRE(rig.start_and_wait_parked([&] { rig.driver->abort_slew(); }));
        for (int step = 1; step <= 11; ++step) {  // 2.75 s
            rig.poll_after(std::chrono::milliseconds(250));
        }
        CHECK_NOTHROW((void)rig.driver->get_slewing());
        for (int step = 1; step <= 2; ++step) {  // 3.25 s
            rig.poll_after(std::chrono::milliseconds(250));
        }
        std::string message;
        try {
            (void)rig.driver->get_slewing();
        } catch (const alpacacore::AlpacaException& ex) {
            message = ex.what();
        }
        CHECK(message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    }
}

// #2698 review: a second AbortSlew lands while the first stop check waits to read. Its own check must run: the first
// body, cancelled by it, must not cancel the second body (AsyncOperation::cancel() reaches the slot's current body).
TEST_CASE("OnStep Telescope Driver - a second AbortSlew during the first stop check's read keeps its own check",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
    rig.mount->set_status("pEW180#");  // still slewing after every stop
    observe_slewing(*rig.driver, *rig.mount, rig.clock);

    std::atomic<bool> fired{false};
    std::atomic<bool> second_parked{false};
    rig.set_case_hook([&](const char* where) {
        if (std::string(where) == "read_status" && !fired.exchange(true)) {
            // On the first body's thread, with no driver lock held: the second check parks before this body goes on.
            second_parked = rig.start_and_wait_parked([&] {
                try {
                    rig.driver->abort_slew();
                } catch (...) {  // NOLINT(bugprone-empty-catch): the counts below decide
                }
            });
        }
    });
    REQUIRE(rig.start_and_wait_parked([&] { rig.driver->abort_slew(); }));
    rig.run_stop_check();
    rig.set_case_hook({});
    CHECK(fired.load());
    CHECK(second_parked.load());
    CHECK(rig.mount->count(":Q#") == 4);  // two AbortSlews, then the second check's two resends
    std::string message;
    try {
        (void)rig.driver->get_slewing();
    } catch (const alpacacore::AlpacaException& ex) {
        message = ex.what();
    }
    CHECK(message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
}

// #2698 review: a GOTO that starts after a stop asked for its check, but before the check's body starts, is a newer
// motion command. The check must not judge (and stop) that GOTO.
TEST_CASE("OnStep Telescope Driver - a GOTO started in the stop check's start gap is not stopped by the check",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    std::atomic<bool> fired{false};
    rig.set_case_hook([&](const char* where) {
        if (std::string(where) == "before_start" && !fired.exchange(true)) {
            try {
                rig.driver->slew_to_coordinates_async(12.0, 45.0);
            } catch (...) {  // NOLINT(bugprone-empty-catch): the counts below decide
            }
            rig.mount->set_status("pEW180#");  // the new GOTO runs
        }
    });
    REQUIRE(rig.start_and_wait_parked([&] { rig.driver->abort_slew(); }));
    CHECK(rig.mount->count(":Q#") == 1);
    rig.run_stop_check();
    rig.set_case_hook({});
    CHECK(fired.load());
    CHECK(rig.mount->count(":Q#") == 1);  // the GOTO is never stopped
    CHECK_NOTHROW((void)rig.driver->get_slewing());
}

// #4057: the status poll stops a GOTO past its bound and starts that stop's check. A client's AbortSlew lands after the
// poll took its request and before the check's body starts. The poll's older check must not replace AbortSlew's: only
// the newer one sends AbortSlew's stops again to a mount that ignored them, and reports that the mount still moves.
TEST_CASE("OnStep Telescope Driver - an AbortSlew in the start gap of the status poll's stop check keeps its own check",
          "[onstep][telescope][unit][goto-safety][issue4057]") {
    BoundedOnStep rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
    rig.mount->set_status("pEW180#");  // the GOTO never ends, and the mount ignores every stop
    observe_slewing(*rig.driver, *rig.mount, rig.clock);

    std::atomic<bool> fired{false};
    std::atomic<bool> abort_sent{false};
    std::atomic<bool> abort_returned{false};
    std::atomic<int> abort_code{-1};
    std::jthread client;  // after the rig: joined before the driver goes
    rig.set_case_hook([&](const char* where) {
        if (std::string(where) != "before_start" || fired.exchange(true)) return;
        client = std::jthread([&] {
            abort_code = alpacacore::test::worker_code_of([&] { rig.driver->abort_slew(); });
            abort_returned = true;
        });
        abort_sent =
            alpacacore::test::wait_until([&] { return rig.mount->count(":Q#") == 2; }, std::chrono::seconds(5));
        // Returns once AbortSlew has started its check, when nothing orders the starts; a correct driver holds that
        // start until this hook is done, so the wait then runs out.
        static_cast<void>(alpacacore::test::wait_until([&] { return abort_returned.load(); }, std::chrono::seconds(2)));
    });
    rig.poll_after(std::chrono::seconds(120));  // past the bound: the poll sends its stop and starts the check
    REQUIRE(fired.load());
    REQUIRE(abort_sent.load());  // AbortSlew's stops went out inside the gap
    REQUIRE(alpacacore::test::wait_until([&] { return abort_returned.load(); }, std::chrono::seconds(5)));
    CHECK(abort_code == 0);
    // The two bodies can reach their first wait in either order, and a replaced one ends without another wait. So this
    // waits until each body that lives is parked, not for one of them by its place.
    REQUIRE(rig.clock.wait_for_quiescent(std::chrono::seconds(5)));
    rig.run_stop_check();
    rig.set_case_hook({});

    CHECK(rig.mount->count(":Q#") == 4);  // the bound's stop, AbortSlew's, then its check's two resends
    std::string message;
    try {
        (void)rig.driver->get_slewing();
    } catch (const alpacacore::AlpacaException& ex) {
        message = ex.what();
    }
    CHECK(message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
}

TEST_CASE("OnStep Telescope Driver - a MoveAxis past its cap is stopped and Slewing raises",
          "[onstep][telescope][unit][goto-safety]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    for (int i = 0; i < 8; ++i) {
        fake.advance(std::chrono::seconds(7));  // re-sent every 7 s: 56 s
    }
    CHECK(fake.count(":Qe#") == 0);
    fake.advance(std::chrono::seconds(4));  // 60 s from the start
    CHECK(fake.count(":Qe#") == 1);
    CHECK(fake.count(":Qw#") == 1);
    fake.guide_active->store(false);  // the mount obeys the stop; the cap verifies it (#2651)
    for (int i = 0; i < 6; ++i) {
        fake.advance(std::chrono::milliseconds(500));  // the verify's reads, one per round
    }
    const auto resends = fake.count(":Me#");
    fake.advance(std::chrono::seconds(7));
    CHECK(fake.count(":Me#") == resends);  // no re-send after the cap
    require_alpaca_error([&] { (void)driver->get_slewing(); }, alpacacore::AlpacaError::DriverException);
    driver->set_connected(false);
}

// #2642: a configured cap stops a MoveAxis at its own time, not at the 60 s default.
TEST_CASE("OnStep Telescope Driver - a configured 20 s cap stops a MoveAxis at 20 s, not 60 s",
          "[onstep][telescope][unit][goto-safety][motion-limits]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    driver->set_move_axis_time_limit(std::chrono::seconds(20));

    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    fake.advance(std::chrono::seconds(7));
    fake.advance(std::chrono::seconds(7));
    fake.advance(std::chrono::seconds(4));  // 18 s
    CHECK(fake.count(":Qe#") == 0);
    fake.advance(std::chrono::seconds(4));  // past 20 s from the start
    CHECK(fake.count(":Qe#") == 1);
    fake.guide_active->store(false);
    for (int i = 0; i < 6; ++i) {
        fake.advance(std::chrono::milliseconds(500));
    }
    std::string message;
    try {
        (void)driver->get_slewing();
    } catch (const alpacacore::AlpacaException& e) {
        message = e.what();
    }
    CHECK(message.find("MoveAxis on axis 0 ran 20 s, the longest allowed") != std::string::npos);
    driver->set_connected(false);
}

// A mount that brakes slowly: OnStepX brakes over SLEW_ACCELERATION_DIST (5 degrees by default) at every slew-speed
// preset down to 0.5x, 13.3 s at 1.5 deg/s. The verified stop's budget is that plus 2 s, 15.33 s, so the cap's stop of
// a MoveAxis whose axis still brakes 13 s after it is verified, not failed (a DIY OnStepX controller logged "the stop
// failed" at 3 s). Falsified by: seed_motion_bounds_locked() not setting stop_budget_ms_ (the stop fails at 3 s: "the
// stop failed" in the kept text), or start_move_axis_cap() not setting body.stop_budget (the same), or the + kStopSpare
// dropped (the stop fails at 13.3 s).
TEST_CASE("OnStep Telescope Driver - a MoveAxis cap's stop of a slowly braking axis is verified within the budget",
          "[onstep][telescope][unit][goto-safety][motion-limits]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    fake.slow_base->store(true);
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    driver->set_move_axis_time_limit(std::chrono::seconds(20));
    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    fake.advance(std::chrono::seconds(7));
    fake.advance(std::chrono::seconds(7));
    fake.advance(std::chrono::seconds(7));  // past 20 s: the cap's stop went out
    CHECK(fake.count(":Qe#") >= 1);
    for (int i = 0; i < 52; ++i) {  // the axis keeps braking until 13 s after the stop
        fake.advance(std::chrono::milliseconds(250));
    }
    CHECK(fake.count(":Qe#") == 3);  // 0, 1 and 2 s after the cap, none while the axis keeps braking
    fake.guide_active->store(false);
    for (int i = 0; i < 20; ++i) {
        fake.advance(std::chrono::milliseconds(250));
    }
    std::string message;
    try {
        (void)driver->get_slewing();
    } catch (const alpacacore::AlpacaException& e) {
        message = e.what();
    }
    CHECK(message.find("MoveAxis on axis 0 ran 20 s, the longest allowed; the driver stopped it") != std::string::npos);
    CHECK(message.find("the stop failed") == std::string::npos);
    driver->set_connected(false);
}

// #2856: the cap's stop ends the MoveAxis in the lease book, so a later slew no route started gets the configured
// silence interval.
TEST_CASE("OnStep Telescope Driver - a MoveAxis cap stop ends that MoveAxis in the lease book",
          "[onstep][telescope][unit][goto-safety][move-axis-lease]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    auto& book = driver->move_axis_leases();
    fake.guide_active->store(true);
    fake.start_move(*driver, 1, 1.0);
    book.note_move_axis("client-1", 1, 1.0, std::chrono::steady_clock::now(), book.generation());
    for (int i = 0; i < 8; ++i) {
        fake.advance(std::chrono::seconds(7));
    }
    fake.advance(std::chrono::seconds(4));  // 60 s from the start
    REQUIRE(fake.count(":Qn#") == 1);
    CHECK(book.move_axis_running());
    fake.guide_active->store(false);  // the mount obeys the stop; the cap verifies it
    for (int i = 0; i < 6; ++i) {
        fake.advance(std::chrono::milliseconds(500));
    }
    require_alpaca_error([&] { (void)driver->get_slewing(); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(book.move_axis_running());
    driver->set_connected(false);
}

// Review of #4312: a refused renewal fails its MoveAxis, so the HTTP layer notes no stop in the lease book.
TEST_CASE("OnStep Telescope Driver - the stop of a refused MoveAxis renewal ends that MoveAxis in the lease book",
          "[onstep][telescope][unit][goto-safety][move-axis-lease]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    const bool cap = GENERATE(false, true);         // which body cannot start: the time limit's or the re-send's
    const bool stop_fails = GENERATE(false, true);  // the axis may still move, so its entry stays
    CAPTURE(cap, stop_fails);
    auto& book = driver->move_axis_leases();
    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    book.note_move_axis("client-1", 0, 1.0, std::chrono::steady_clock::now(), book.generation());
    const auto refuse = [&fake, stop_fails](const std::function<void()>&) -> std::thread {
        if (stop_fails) (void)fake.server.drop_connections();
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    };
    if (cap) {
        alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_cap_spawn.set(refuse);
    } else {
        alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_resend_spawn.set(refuse);
    }
    require_alpaca_error([&] { driver->move_axis(0, 1.0); }, alpacacore::AlpacaError::DriverException);
    CHECK(book.move_axis_running() == stop_fails);
    fake.guide_active->store(false);
    driver->set_connected(false);
}

// #2651 (decision 0006 rules 3 and 6): a MoveAxis renewal claims its axis before its rate command, so the cap of the
// move it renews sends no stop while the renewal holds the wire, even when the first move's 60 s passes then.
TEST_CASE("OnStep Telescope Driver - a renewal that lands as the cap fires is not stopped by the old cap",
          "[onstep][telescope][unit][goto-safety]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    for (int i = 0; i < 8; ++i) {
        fake.advance(std::chrono::seconds(7));  // 56 s
    }
    REQUIRE(fake.count(":Qe#") == 0);
    std::atomic<bool> fired{false};
    alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_send.set([&] {
        if (!fired.exchange(true)) fake.clock.advance(std::chrono::seconds(6));  // 62 s, mid-renewal
    });
    fake.start_move(*driver, 0, 1.0);
    alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_send.set(nullptr);
    CHECK(fired.load());
    fake.advance(std::chrono::seconds(7));
    CHECK(fake.count(":Qe#") == 0);
    CHECK(fake.count(":Qw#") == 0);
    CHECK(driver->get_slewing());
    driver->set_connected(false);
}

// #2651: the cap no longer rides on the re-send body. Firmware that never sends 'g' ends the re-send body at its first
// tick, and the 60 s cap still stops the axis.
TEST_CASE("OnStep Telescope Driver - a MoveAxis on firmware without status g is still stopped at 60 s",
          "[onstep][telescope][unit][goto-safety]") {
    MoveAxisFake fake(false);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    fake.start_move(*driver, 0, 1.0);
    fake.advance(std::chrono::seconds(7));  // the re-send body's first tick ends it: no 'g'
    fake.advance(std::chrono::seconds(52));
    CHECK(fake.count(":Qe#") == 0);
    fake.advance(std::chrono::seconds(1));  // 60 s from the start
    CHECK(fake.count(":Qe#") == 1);
    CHECK(fake.count(":Qw#") == 1);
    for (int i = 0; i < 6; ++i) {
        fake.advance(std::chrono::milliseconds(500));  // the verify's reads, one per round
    }
    std::string message;
    try {
        (void)driver->get_slewing();
    } catch (const alpacacore::AlpacaException& ex) {
        message = ex.what();
    }
    CHECK(message.find("MoveAxis on axis 0 ran 60 s, the longest allowed; the driver stopped it") != std::string::npos);
    driver->set_connected(false);
}

// A MoveAxis(axis, 0) that lands after the cap's stop verified and before the body keeps its outcome owns the axis: the
// cap keeps nothing, so Slewing raises no cap text (#2651). The seam lands it in that gap every time.
TEST_CASE("OnStep Telescope Driver - a stop that lands before the cap keeps its outcome leaves none",
          "[onstep][telescope][unit][goto-safety]") {
    MoveAxisFake fake(false);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    std::atomic<int> landed{0};
    alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_cap_before_outcome.set([&] {
        driver->move_axis(0, 0.0);  // the client stops the axis itself
        landed.fetch_add(1);
    });
    fake.start_move(*driver, 0, 1.0);
    fake.advance(std::chrono::seconds(7));   // the re-send body's first tick ends it: no 'g'
    fake.advance(std::chrono::seconds(53));  // 60 s from the start: the cap stops the axis
    for (int i = 0; i < 6; ++i) {
        fake.advance(std::chrono::milliseconds(500));  // the verify's reads, one per round
    }
    REQUIRE(landed.load() == 1);
    REQUIRE(alpacacore::vendor::onstep::poll_status_now_for_testing(*driver));  // a fresh frame after 60 s
    CHECK_NOTHROW(driver->get_slewing());
    alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_cap_before_outcome.set({});
    driver->set_connected(false);
}

// #2651: a cap stop the mount ignores (it still reports motion) is sent 3 times, then Slewing raises the kept error and
// nothing more goes out for this move.
TEST_CASE("OnStep Telescope Driver - a MoveAxis cap stop the mount ignores is sent 3 times and Slewing raises it",
          "[onstep][telescope][unit][goto-safety]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    fake.guide_active->store(true);  // the mount keeps moving through every stop
    fake.start_move(*driver, 0, 1.0);
    for (int i = 0; i < 8; ++i) {
        fake.advance(std::chrono::seconds(7));  // 56 s
    }
    fake.advance(std::chrono::seconds(4));  // 60 s: the first stop
    for (int i = 0; i < 16; ++i) {
        fake.advance(std::chrono::milliseconds(500));  // 8 s of verify rounds
    }
    CHECK(fake.count(":Qe#") == 3);
    CHECK(fake.count(":Qw#") == 3);
    std::string message;
    try {
        (void)driver->get_slewing();
    } catch (const alpacacore::AlpacaException& ex) {
        message = ex.what();
    }
    CHECK(message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    fake.advance(std::chrono::seconds(30));
    CHECK(fake.count(":Qe#") == 3);  // no further retry from the cap
    driver->set_connected(false);
}

// #4029: the mount ignored the cap's stop, so the one the Disconnect sends proves nothing either.
TEST_CASE("OnStep Telescope Driver - a Disconnect after a MoveAxis cap stop the mount ignored owes the stop",
          "[onstep][telescope][unit][goto-safety]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    fake.guide_active->store(true);  // the mount keeps moving through every stop
    fake.start_move(*driver, 0, 1.0);
    for (int i = 0; i < 8; ++i) {
        fake.advance(std::chrono::seconds(7));  // 56 s
    }
    fake.advance(std::chrono::seconds(4));  // 60 s: the cap's first stop
    REQUIRE(fake.count(":Qe#") >= 1);
    const auto stops = fake.count(":Q#");
    driver->set_connected(false);
    CHECK(fake.count(":Q#") == stops);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.count(":Q#") == stops + 1);
    driver->set_connected(false);
}

TEST_CASE("OnStep Telescope Driver - site and time writes are refused while a GOTO runs",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
    rig.mount->clear_log();
    require_alpaca_error([&] { rig.driver->set_site_latitude(40.0); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { rig.driver->set_site_longitude(-70.0); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { rig.driver->set_utc_date(std::chrono::system_clock::now()); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.mount->count(":St") == 0);
    CHECK(rig.mount->count(":Sg") == 0);
    CHECK(rig.mount->count(":SC") == 0);

    REQUIRE(wait_slew_done(*rig.driver, rig.clock));  // landed (the status reads not slewing)
    CHECK_NOTHROW(rig.driver->set_site_latitude(40.0));
}

TEST_CASE("OnStep Telescope Driver - MoveAxis sends both stops for the requested axis before reporting parked",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    rig.mount->set_status("nNPEW180#");  // parked
    rig.poll_after(std::chrono::seconds(1));
    rig.mount->clear_log();
    require_alpaca_error([&] { rig.driver->move_axis(0, 0.0); }, alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(rig.mount->count(":Qe#") == 1);
    CHECK(rig.mount->count(":Qw#") == 1);
    CHECK(rig.mount->count(":Qn#") == 0);
    CHECK(rig.mount->count(":Qs#") == 0);
    require_alpaca_error([&] { rig.driver->move_axis(1, 0.0); }, alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(rig.mount->count(":Qe#") == 1);
    CHECK(rig.mount->count(":Qw#") == 1);
    CHECK(rig.mount->count(":Qn#") == 1);
    CHECK(rig.mount->count(":Qs#") == 1);
    require_alpaca_error([&] { rig.driver->move_axis(0, 1.0); }, alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(rig.driver->get_at_park());
}

TEST_CASE("OnStep Telescope Driver - a site write right after a synchronous slew lands is allowed",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    alpacacore::vendor::onstep::set_status_poll_paused_for_testing(*rig.driver, true);  // no tick clears the bound
    run_synchronous_slew(
        rig.clock, [&] { rig.driver->slew_to_coordinates(12.0, 45.0); },
        [&] { rig.clock.advance(std::chrono::seconds(3)); });  // past the slew grace: the wait's :GU# lands it
    CHECK_NOTHROW(rig.driver->set_site_latitude(40.0));
}

TEST_CASE("OnStep Telescope Driver - a MoveAxis during a GOTO keeps the GOTO's bound",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
    rig.mount->set_status("pEW180#");  // the GOTO never ends
    observe_slewing(*rig.driver, *rig.mount, rig.clock);
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 0.0));  // a stop on the other axis: a motion command
    rig.poll_after(std::chrono::seconds(120));
    CHECK(rig.mount->count(":Q#") == 1);
    require_alpaca_error([&] { (void)rig.driver->get_slewing(); }, alpacacore::AlpacaError::DriverException);
}

TEST_CASE("OnStep Telescope Driver - site and time writes are refused while a MoveAxis runs",
          "[onstep][telescope][unit][goto-safety]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    require_alpaca_error([&] { driver->set_site_latitude(40.0); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->set_utc_date(std::chrono::system_clock::now()); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(fake.count(":St") == 0);
    CHECK(fake.count(":SC") == 0);
    driver->set_connected(false);
}

TEST_CASE("OnStep Telescope Driver - site and time writes are refused while a Park is being started",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    rig.mount->set_status("pEW180#");  // a GOTO from the hand controller: Park stops it and waits for it to end
    rig.poll_after(std::chrono::seconds(1));
    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(rig.driver->get_slewing());  // the Park body waits for the stop to settle
    rig.mount->clear_log();
    require_alpaca_error([&] { rig.driver->set_site_latitude(40.0); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { rig.driver->set_utc_date(std::chrono::system_clock::now()); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.mount->count(":St") == 0);
    CHECK(rig.mount->count(":SC") == 0);
}

TEST_CASE("OnStep Telescope Driver - a synchronous GOTO the poll stops at its bound fails, not lands",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;  // the status poll runs
    bool failed = false;
    try {
        run_synchronous_slew(
            rig.clock, [&] { rig.driver->slew_to_coordinates(12.0, 45.0); },
            [&] {
                // The poller is a clock waiter too, so this can run before the slew sent its :MS#.
                const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(5);
                while (rig.mount->count(":MS#") == 0 && std::chrono::steady_clock::now() < until) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                }
                REQUIRE(rig.mount->count(":MS#") == 1);
                REQUIRE(rig.clock.wait_for_waiters(2, std::chrono::seconds(5)));  // the slew's wait and the poll
                rig.mount->set_status("pEW180#");                                 // the GOTO runs, tracking on
                // Exactly the bound: the poll's check (>=) fires, the wait's own timeout (>) does not yet. In 1 s
                // steps, one per poll period: a frame 30 s old is a lost link (#2495), and with 29 s steps one tick
                // that published nothing under load left the next step's frame past it.
                for (int i = 0; i < 120; ++i) {
                    rig.clock.advance(std::chrono::seconds(1));
                    (void)rig.clock.wait_for_woken_settled(std::chrono::seconds(5));
                }
                REQUIRE(alpacacore::vendor::onstep::poll_status_now_for_testing(*rig.driver));  // the bound fires
                rig.mount->set_status("nNpEW180#");  // the stop landed: no GOTO, tracking off
                rig.mount->clear_log();
            });
    } catch (const alpacacore::AlpacaException& ex) {
        failed = ex.error_code() == alpacacore::AlpacaError::DriverException;
    }
    CHECK(failed);
    CHECK(rig.mount->count(":ST60") == 0);  // no tracking restore for a stopped slew
}

TEST_CASE("OnStep Telescope Driver - a MoveAxis whose cap stop fails is never re-sent",
          "[onstep][telescope][unit][goto-safety]") {
    std::atomic<int> cap_errors{0};
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn && component == "MotionGuards" &&
                message.find("the stop failed") != std::string::npos) {
                ++cap_errors;
            }
        });
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    std::atomic<int> resends{0};
    alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_resend_before_send.set([&] {
        ++resends;
        return false;
    });

    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    fake.advance(std::chrono::seconds(56));  // eight re-sends due on the way: the body ticks
    const int resends_before = resends.load();
    REQUIRE(fake.server.drop_connections());  // every stop from here fails
    fake.advance(std::chrono::seconds(4));    // the cap: its stop fails
    for (int i = 0; i < 5; ++i) {
        fake.advance(std::chrono::seconds(7));
    }
    CHECK(cap_errors.load() == 3);            // the guard's 3 stops, no spin and no further retry
    CHECK(resends.load() == resends_before);  // never re-sent after the cap
    CHECK(fake.clock.waiter_count() == 0);    // the re-send body has ended
    // The dropped connection is a lost link (the stop met the hangup), so every member answers NotConnected first
    // (decision 0009 rule 3); the axis the failed stop left is the relink's to stop.
    require_alpaca_error([&] { (void)driver->get_slewing(); }, alpacacore::AlpacaError::NotConnected);
    alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_resend_before_send.set({});
    driver->set_connected(false);
}

TEST_CASE("OnStep Telescope Driver - a stored motion failure does not outlive a reconnect",
          "[onstep][telescope][unit][goto-safety]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    fake.advance(std::chrono::seconds(60));  // the cap: the axis is stopped
    fake.guide_active->store(false);         // the mount obeys the stop; the cap verifies it (#2651)
    for (int i = 0; i < 6; ++i) {
        fake.advance(std::chrono::milliseconds(500));  // the verify's reads, one per round
    }
    require_alpaca_error([&] { (void)driver->get_slewing(); }, alpacacore::AlpacaError::DriverException);
    driver->set_connected(false);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    CHECK_NOTHROW((void)driver->get_slewing());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// #2406 (#2396 AB-7): a GOTO the mount ends far from its target did not land. The scripted mount reads 12h +45.
TEST_CASE("OnStep Telescope Driver - an async GOTO that ends far from its target is stopped and Slewing raises",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(2.0, 20.0));
    rig.mount->set_status("pEW180#");  // the GOTO runs
    observe_slewing(*rig.driver, *rig.mount, rig.clock);
    rig.mount->set_status("NpEW180#");  // it ended, still at 12h +45
    rig.poll_after(std::chrono::seconds(1));
    CHECK(rig.mount->count(":Q#") == 1);
    require_alpaca_error([&] { (void)rig.driver->get_slewing(); }, alpacacore::AlpacaError::DriverException);
}

namespace {
// Fails the write of each stop command that starts with `prefix` while `on`, with the link left up (a send timeout),
// and counts them.
struct OnStepStopFault {
    std::atomic<bool> on{false};
    std::atomic<int> failed{0};
    explicit OnStepStopFault(const std::string& prefix = ":Q") {
        alpacacore::vendor::onstep::detail::set_send_fault_for_testing([this, prefix](const std::string& command) {
            if (!on.load() || command.rfind(prefix, 0) != 0) return 0;
            ++failed;
            return EHOSTUNREACH;
        });
    }
    ~OnStepStopFault() { alpacacore::vendor::onstep::detail::set_send_fault_for_testing({}); }
    OnStepStopFault(const OnStepStopFault&) = delete;
    OnStepStopFault& operator=(const OnStepStopFault&) = delete;
};
}  // namespace

// #3905: the mount reads still here (no GOTO, one position), which proves nothing while no stop went out: a slow motion
// reads the same. The stop check sends the stops again, and Slewing does not say that the driver stopped the mount.
TEST_CASE("OnStep Telescope Driver - a GOTO stop that could not be sent is sent again although the mount reads still",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    OnStepStopFault fault;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(2.0, 20.0));
    rig.mount->set_status("pEW180#");  // the GOTO runs
    observe_slewing(*rig.driver, *rig.mount, rig.clock);
    rig.mount->set_status("NpEW180#");  // it ended, still at 12h +45: a far miss
    fault.on = true;
    REQUIRE(rig.start_and_wait_parked([&] { rig.poll_after(std::chrono::seconds(1)); }));
    CHECK(fault.failed.load() == 5);  // :Q# and the four axis stops
    const bool recovers = GENERATE(true, false);
    INFO((recovers ? "the next stops go out" : "no stop goes out"));
    fault.on = !recovers;
    rig.run_stop_check();
    CHECK(rig.mount->count(":Q#") == (recovers ? 1 : 0));
    CHECK(fault.failed.load() == (recovers ? 5 : 15));
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)rig.driver->get_slewing(); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.find("arcsec from its target; stopping it failed: ") != std::string::npos);
    CHECK((message.find(alpacacore::util::kStopNotVerifiedText) == std::string::npos) == recovers);
}

// #3905: the same for the stops a reconnect owes the motion that a lost link left running (#3348).
TEST_CASE("OnStep Telescope Driver - a relink stop that could not be sent is sent again although the mount reads still",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    OnStepStopFault fault;
    REQUIRE(rig.server.drop_connections());
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver->get_connected(); }));
    fault.on = true;
    REQUIRE(rig.start_and_wait_parked([&] { rig.driver->set_connected(true); }));
    REQUIRE(rig.driver->get_connected());
    CHECK(fault.failed.load() == 5);
    CHECK(rig.mount->count(":Q#") == 0);
    fault.on = false;
    rig.run_stop_check();
    CHECK(rig.mount->count(":Q#") == 1);
    CHECK_FALSE(rig.driver->get_slewing());
}

// #4029: neither do the polls that read the mount as still end the record of stops that never went out.
TEST_CASE("OnStep Telescope Driver - stops that could not be sent are sent by the next Connect (#4029)",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    OnStepStopFault fault;
    rig.mount->set_status("pEW180#");  // another client's GOTO
    rig.poll_after(std::chrono::seconds(1));
    fault.on = true;
    require_alpaca_error([&] { rig.driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    rig.mount->set_status("NpEW180#");
    for (int n = 0; n < 4; ++n) rig.poll_after(std::chrono::seconds(1));
    rig.driver->set_connected(false);
    fault.on = false;
    REQUIRE(rig.mount->count(":Q#") == 0);
    rig.driver->set_connected(true);
    CHECK(rig.mount->count(":Q#") == 1);
}

// #4029: a motion command ends the check of the stop before it. When its send fails, the stop is still owed.
TEST_CASE(
    "OnStep Telescope Driver - a GOTO that fails after a lost AbortSlew leaves the stop to the next Connect (#4029)",
    "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    {
        OnStepStopFault fault;
        rig.mount->set_status("pEW180#");  // another client's GOTO
        rig.poll_after(std::chrono::seconds(1));
        fault.on = true;
        require_alpaca_error([&] { rig.driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
        rig.mount->set_status("NpEW180#");
    }
    rig.mount->overlong_goto = true;
    REQUIRE_THROWS_AS(rig.driver->slew_to_coordinates_async(12.0, 45.0), alpacacore::AlpacaException);
    REQUIRE(rig.mount->count(":MS#") == 1);
    rig.driver->set_connected(false);
    REQUIRE(rig.mount->count(":Q#") == 0);
    rig.driver->set_connected(true);
    CHECK(rig.mount->count(":Q#") == 1);
}

// #3904, #4029: the Disconnect stops a MoveAxis with the axis stops, and a :Q# is owed for those that do not go out.
TEST_CASE(
    "OnStep Telescope Driver - a MoveAxis whose stops the Disconnect could not send is stopped by the next Connect",
    "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    OnStepStopFault fault;
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));
    fault.on = true;
    rig.driver->set_connected(false);
    fault.on = false;
    REQUIRE(fault.failed.load() > 0);
    REQUIRE(rig.mount->count(":Q#") == 0);
    rig.driver->set_connected(true);
    CHECK(rig.mount->count(":Q#") == 1);
}

// #1289 item 5, #4029: the next Connect repeats a stop that no check verified, but only the stop of a Park ends a Park.
TEST_CASE("OnStep Telescope Driver - a stop owed for another motion leaves a Park running (#4029)",
          "[onstep][telescope][unit][goto-safety]") {
    enum class Stopped : std::uint8_t {
        Jog,             // by the Disconnect
        Goto,            // by an AbortSlew
        GotoBeforePark,  // by the client's own Park, whose reply is lost with the link
        VerifiedPark,    // the check verified the stop, and the link is lost after that
        GotoAfterPark,   // the check verified the stop of a Park, and a later AbortSlew stops a GOTO
        Park,
        ParkTwice,  // two AbortSlews, and nothing has read the mount between them
        ForeignPark
    };
    const auto stopped = GENERATE(Stopped::Jog, Stopped::Goto, Stopped::GotoBeforePark, Stopped::VerifiedPark,
                                  Stopped::GotoAfterPark, Stopped::Park, Stopped::ParkTwice, Stopped::ForeignPark);
    CAPTURE(stopped);
    const bool repeats = stopped == Stopped::Park || stopped == Stopped::ParkTwice || stopped == Stopped::ForeignPark;
    BoundedOnStep rig;
    auto& driver = *rig.driver;
    if (stopped == Stopped::Jog) {
        OnStepStopFault fault;
        REQUIRE_NOTHROW(driver.move_axis(0, 1.0));
        fault.on = true;
        driver.set_connected(false);
    } else {
        if (stopped == Stopped::Goto || stopped == Stopped::GotoBeforePark || stopped == Stopped::ForeignPark) {
            rig.mount->set_status(stopped == Stopped::ForeignPark ? "nIEW180#" : "pEW180#");
            rig.poll_after(std::chrono::seconds(1));
        } else {
            REQUIRE_NOTHROW(driver.park());
        }
        if (stopped == Stopped::GotoBeforePark) {
            rig.server.hang_up_on(":hP");
            (void)alpacacore::test::error_code_of([&] { driver.park(); });
        } else if (stopped == Stopped::VerifiedPark || stopped == Stopped::GotoAfterPark) {
            REQUIRE(rig.start_and_wait_parked([&] { driver.abort_slew(); }));
            rig.run_stop_check();
            REQUIRE_FALSE(driver.get_slewing());
            if (stopped == Stopped::GotoAfterPark) {
                rig.mount->set_status("pEW180#");
                rig.poll_after(std::chrono::seconds(1));
                REQUIRE_NOTHROW(driver.abort_slew());
            } else {
                REQUIRE(rig.server.drop_connections());
                REQUIRE(alpacacore::test::wait_until([&] { return !driver.get_connected(); }));
            }
        } else {
            REQUIRE_NOTHROW(driver.abort_slew());
            if (stopped == Stopped::ParkTwice) REQUIRE_NOTHROW(driver.abort_slew());
        }
        driver.set_connected(false);
    }
    rig.mount->set_status("nIEW180#");  // parking: the client's own Park, or another client's
    const auto stops = rig.mount->count(":Q#");
    driver.set_connected(true);
    CHECK(rig.mount->count(":Q#") == stops + (repeats ? 1 : 0));
    if (repeats) return;
    driver.set_connected(false);
    rig.mount->set_status("nEW180#");  // a GOTO of another client
    driver.set_connected(true);
    CHECK(rig.mount->count(":Q#") == stops);  // the stop is not owed any more
}

// #4029: the client starts a MoveAxis and aborts it while the check of the stop before is about to note its verdict.
TEST_CASE("OnStep Telescope Driver - a verified stop leaves the stop of a newer AbortSlew owed (#4029)",
          "[onstep][telescope][unit][goto-safety]") {
    OnStepStopFault fault(":Q#");
    BoundedOnStep rig;
    auto& driver = *rig.driver;
    rig.mount->set_status("pEW180#");  // a GOTO
    rig.poll_after(std::chrono::seconds(1));
    std::atomic<bool> aborted{false};
    rig.set_case_hook([&](const char* where) {
        if (std::string(where) != "verified" || aborted.load()) return;
        const int moved = alpacacore::test::error_code_of([&] { driver.move_axis(0, 1.0); });
        fault.on = true;
        aborted = moved == 0 && alpacacore::test::error_code_of([&] { driver.abort_slew(); }) != 0;
    });
    REQUIRE(rig.start_and_wait_parked([&] { driver.abort_slew(); }));
    rig.mount->set_status("NpEW180#");
    rig.run_stop_check();
    REQUIRE(aborted.load());
    driver.set_connected(false);
    rig.set_case_hook({});
    fault.on = false;
    REQUIRE(rig.mount->count(":Q#") == 1);
    driver.set_connected(true);
    CHECK(rig.mount->count(":Q#") == 2);
}

// #1289 item 5, #4029: the stop of the client's Park was verified, so a stop owed later is not for a Park.
TEST_CASE("OnStep Telescope Driver - a verified AbortSlew of a Park lets the Park of another client run (#4029)",
          "[onstep][telescope][unit][goto-safety]") {
    enum class Later : std::uint8_t { JogStopFails, GotoUnanswered, RelinkStop };
    const auto later = GENERATE(Later::JogStopFails, Later::GotoUnanswered, Later::RelinkStop);
    CAPTURE(later);
    BoundedOnStep rig;
    auto& driver = *rig.driver;
    REQUIRE_NOTHROW(driver.park());
    REQUIRE(rig.start_and_wait_parked([&] { driver.abort_slew(); }));
    rig.run_stop_check();
    REQUIRE_FALSE(driver.get_slewing());
    rig.mount->set_status("NpEW180#");
    driver.set_connected(false);
    driver.set_connected(true);
    REQUIRE(rig.mount->count(":Q#") == 1);  // that stop is not owed

    OnStepStopFault fault;
    if (later == Later::JogStopFails) {
        REQUIRE_NOTHROW(driver.move_axis(0, 1.0));
        fault.on = true;
    } else if (later == Later::GotoUnanswered) {
        rig.mount->set_on_command([&rig](const std::string& received) {
            if (received.rfind(":MS", 0) == 0) rig.mount->mute = true;
        });
        REQUIRE_THROWS_AS(driver.slew_to_coordinates_async(2.0, 20.0), alpacacore::AlpacaException);
        REQUIRE(rig.mount->count(":Q#") == 2);  // the driver's own stop
    } else {
        rig.mount->set_status("pEW180#");  // a GOTO
        rig.poll_after(std::chrono::seconds(1));
        REQUIRE(rig.server.drop_connections());
        REQUIRE(alpacacore::test::wait_until([&] { return !driver.get_connected(); }));
        driver.set_connected(true);
        REQUIRE(rig.mount->count(":Q#") == 2);  // not verified: the clock stands
    }
    driver.set_connected(false);
    fault.on = false;
    rig.mount->mute = false;
    rig.mount->set_on_command({});
    rig.mount->set_status("nIEW180#");  // the Park of another client
    const auto stops = rig.mount->count(":Q#");
    driver.set_connected(true);
    CHECK(rig.mount->count(":Q#") == stops);
}

// #4029: the mount took the Park or FindHome and gave no answer to it. The stop of the Park before is not for that one.
TEST_CASE(
    "OnStep Telescope Driver - a Park or FindHome with no answer gets no older stop from the next Connect (#4029)",
    "[onstep][telescope][unit][goto-safety]") {
    const bool home = GENERATE(false, true);
    enum class After : std::uint8_t { Silent, TooLong, LinkLost, Refused };
    const auto after = GENERATE(After::Silent, After::TooLong, After::LinkLost, After::Refused);
    if (home && after == After::LinkLost) return;  // a lost link stops a FindHome in any case
    if (home && after == After::TooLong) return;   // nothing reads a reply of :hC#
    CAPTURE(home, after);
    BoundedOnStep rig;
    auto& driver = *rig.driver;
    REQUIRE_NOTHROW(driver.park());
    REQUIRE_NOTHROW(driver.abort_slew());
    REQUIRE(rig.mount->count(":Q#") == 1);
    const std::string command = home ? ":hC" : ":hP";
    if (after == After::Silent) {
        rig.mount->set_on_command([&rig, command](const std::string& received) {
            if (received.rfind(command, 0) == 0) rig.mount->mute = true;
        });
    } else if (after == After::LinkLost) {
        rig.server.hang_up_on(command);
    } else if (after == After::TooLong) {
        rig.mount->script(command, std::string(2000, 'x'));
    } else {
        const std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->scripted[command] = {home ? "" : "0", "11#"};
    }
    REQUIRE(alpacacore::test::error_code_of([&] { home ? driver.find_home() : driver.park(); }) != 0);
    driver.set_connected(false);
    rig.mount->mute = false;
    rig.mount->set_on_command({});
    rig.mount->set_status(home ? "NhEW180#" : "nIEW180#");
    const auto stops = rig.mount->count(":Q#");
    driver.set_connected(true);
    CHECK(rig.mount->count(":Q#") == stops + (after == After::Refused ? 1 : 0));
}

TEST_CASE("OnStep Telescope Driver - a synchronous GOTO that ends far from its target fails",
          "[onstep][telescope][unit][goto-safety]") {
    std::atomic<int> goto_reads_left{0};  // before the rig: its hook runs until the rig's teardown ends
    BoundedOnStep rig;
    alpacacore::vendor::onstep::set_status_poll_paused_for_testing(*rig.driver, true);  // the wait reads :GU#
    // The wait sees the GOTO run for four reads, then end, still at 12h +45.
    rig.mount->set_on_command([&](const std::string& command) {
        if (command == ":MS#") {
            goto_reads_left = 5;
            rig.mount->set_status("pEW180#");  // a GOTO keeps the tracking flag
        }
        if (command == ":GU#" && goto_reads_left.load() > 0) {
            --goto_reads_left;
            if (goto_reads_left.load() == 0) rig.mount->end_goto();
        }
    });
    bool failed = false;
    try {
        run_synchronous_slew(
            rig.clock, [&] { rig.driver->slew_to_coordinates(2.0, 20.0); },
            [&] { rig.clock.advance(std::chrono::seconds(3)); });  // past the grace
    } catch (const alpacacore::AlpacaException& ex) {
        failed = ex.error_code() == alpacacore::AlpacaError::DriverException;
    }
    CHECK(failed);
    CHECK(rig.mount->count(":Q#") == 1);
}

// #2406: a frame that shows no GOTO yet ends Slewing, but a GOTO the mount starts after it is still bounded.
// The target is far from where the mount is (12h +45): a frame taken before the GOTO started is no far miss.
TEST_CASE("OnStep Telescope Driver - a GOTO the mount starts after a frame without it keeps its bound",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(2.0, 20.0));
    REQUIRE(wait_slew_done(*rig.driver, rig.clock));  // the first frame shows no GOTO yet
    CHECK(rig.mount->count(":Q#") == 0);
    rig.mount->set_status("pEW180#");  // the mount starts it now
    rig.poll_after(std::chrono::seconds(10));
    CHECK(rig.mount->count(":Q#") == 0);
    CHECK(rig.driver->get_slewing());

    SECTION("it lands on its target: nothing is stopped") {
        rig.mount->set_position(2.0, 20.0);
        rig.mount->set_status("NpEW180#");
        rig.poll_after(std::chrono::seconds(1));
        CHECK_FALSE(rig.driver->get_slewing());
        CHECK(rig.mount->count(":Q#") == 0);
    }
    SECTION("it never ends: stopped at the bound") {
        rig.poll_after(std::chrono::seconds(110));  // 120 s from the :MS#
        CHECK(rig.mount->count(":Q#") == 1);
        require_alpaca_error([&] { (void)rig.driver->get_slewing(); }, alpacacore::AlpacaError::DriverException);
    }
}

// #2406: a GOTO no frame has seen run may still start; a failing poll at the deadline still stops it.
TEST_CASE("OnStep Telescope Driver - a GOTO never seen running is stopped at its bound when the status poll fails",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(2.0, 20.0));
    REQUIRE(wait_slew_done(*rig.driver, rig.clock));  // the first frame shows no GOTO yet
    rig.poll_after(std::chrono::seconds(98));         // a good frame, 98 s from the :MS#
    rig.mount->set_status("");                        // :GU# times out from here
    // 120 s from the :MS#, 22 s since the last good frame: under the 30 s a silent mount takes to read as lost.
    rig.poll_after(std::chrono::seconds(22), /*tick_fails=*/true);
    CHECK(rig.mount->count(":Q#") == 1);
    require_alpaca_error([&] { (void)rig.driver->get_slewing(); }, alpacacore::AlpacaError::DriverException);
}

TEST_CASE("OnStep Telescope Driver - a synchronous GOTO the mount has not started yet is no far miss",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    alpacacore::vendor::onstep::set_status_poll_paused_for_testing(*rig.driver, true);  // the wait reads :GU#
    REQUIRE_NOTHROW(run_synchronous_slew(
        rig.clock, [&] { rig.driver->slew_to_coordinates(2.0, 20.0); },
        [&] { rig.clock.advance(std::chrono::seconds(3)); }));  // past the grace: no GOTO shown yet
    CHECK(rig.mount->count(":Q#") == 0);
}

// #2406: the 120 s bound fires on a poll tick whose :GU# fails too.
TEST_CASE("OnStep Telescope Driver - a GOTO's bound stops the mount when the status poll fails",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 45.0));
    rig.mount->set_status("pEW180#");
    observe_slewing(*rig.driver, *rig.mount, rig.clock);
    rig.poll_after(std::chrono::seconds(100));  // a good frame
    rig.mount->set_status("");                  // :GU# times out from here
    // 120 s from the :MS#, 20 s since the last good frame: under the 30 s a silent mount takes to read as lost.
    rig.poll_after(std::chrono::seconds(20), /*tick_fails=*/true);
    CHECK(rig.mount->count(":Q#") == 1);
    require_alpaca_error([&] { (void)rig.driver->get_slewing(); }, alpacacore::AlpacaError::DriverException);
}

// The #2406 Decisions (2026-11-24): an OnStep mount has no reference at power-up, so the first sync after each
// Connect sets it and is not bounded; every later sync in the session moves the pointing by 5 degrees at most.
TEST_CASE("OnStep Telescope Driver - a sync after the first one of a session is bounded",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;                                            // the mount reads 12h +45
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(2.0, 20.0));  // the first sync: any distance
    CHECK(rig.mount->count(":CM#") == 1);
    require_alpaca_error([&] { rig.driver->sync_to_coordinates(12.0, 45.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(rig.mount->count(":CM#") == 1);
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(2.1, 21.0));  // about 1.8 degrees from 2h +20
    CHECK(rig.mount->count(":CM#") == 2);

    rig.driver->set_connected(false);
    REQUIRE(alpacacore::test::settle_connected(*rig.driver, true, std::chrono::seconds(5)));
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(2.0, 20.0));  // a new session: the first sync again
    CHECK(rig.mount->count(":CM#") == 3);
}

// #2642: a configured sync bound refuses a Sync just past it and takes one just inside it.
TEST_CASE("OnStep Telescope Driver - a configured 2 degree sync bound refuses 2.1 degrees and takes 1.9",
          "[onstep][telescope][unit][goto-safety][motion-limits]") {
    BoundedOnStep rig;
    rig.driver->set_max_sync_offset_degrees(2.0);
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(2.0, 20.0));  // the first sync: any distance
    CHECK(rig.mount->count(":CM#") == 1);
    require_alpaca_error([&] { rig.driver->sync_to_coordinates(2.0, 22.1); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(rig.mount->count(":CM#") == 1);
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(2.0, 21.9));
    CHECK(rig.mount->count(":CM#") == 2);
    rig.driver->set_connected(false);
}

// #2406: AbortSlew during a home search (:GU# 'h', a guide move with home sensors) is checked like any other stop.
TEST_CASE("OnStep Telescope Driver - an AbortSlew during a home search is checked",
          "[onstep][telescope][unit][goto-safety]") {
    BoundedOnStep rig;
    rig.mount->set_status("NphEW180#");  // homing
    rig.poll_after(std::chrono::seconds(1));
    REQUIRE(rig.start_and_wait_parked([&] { rig.driver->abort_slew(); }));
    CHECK(rig.mount->count(":Q#") == 1);

    SECTION("the mount ignores the stop: sent again, then Slewing raises") {
        rig.run_stop_check();
        CHECK(rig.mount->count(":Q#") == 3);
        require_alpaca_error([&] { (void)rig.driver->get_slewing(); }, alpacacore::AlpacaError::DriverException);
    }
    SECTION("the home search stops: nothing is sent again") {
        rig.mount->set_status("NpEW180#");
        for (int step = 0; step < 16; ++step) {
            rig.poll_after(std::chrono::milliseconds(250));  // verified once two position reads 500 ms apart agree
        }
        CHECK(rig.mount->count(":Q#") == 1);
        CHECK_FALSE(rig.driver->get_slewing());
    }
}

// OnStep's FindHome is :hC#. The driver cannot read whether OnStepX was built with home switches, so until a status
// shows a switch home it reports a slew to the stored home (the cases that see one are in
// test_onstep_telescope_park_home_watch.cpp). Falsified by: onstep_telescope_driver.cpp action() answering
// `sensor_search` true (the action reads a sensor search before any home).
TEST_CASE("OnStep Telescope Driver - findhomeissensorsearch is false before a switch home is seen",
          "[onstep][telescope][unit][findhome-sensor]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    require_alpaca_error([&] { (void)driver->action("findhomeissensorsearch", ""); },
                         alpacacore::AlpacaError::NotConnected);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    const auto actions = driver->get_supported_actions();
    CHECK(std::find(actions.begin(), actions.end(), "findhomeissensorsearch") != actions.end());
    CHECK(driver->can_action("findhomeissensorsearch"));
    CHECK(driver->action("findhomeissensorsearch", "") ==
          "{\"sensor_search\":false,\"method\":\"goto_stored_home\",\"model\":\"\"}");
    driver->set_connected(false);
}

// Falsified by: onstep_protocol_wrapper.cpp connect_network() returning false without setting last_connect_error_
// (Connect failed with "Failed to connect to OnStep mount" alone)
TEST_CASE("OnStep network - a refused connect fails at once, naming the host, the port and the reason",
          "[onstep][telescope][network][connected]") {
    int port = 0;
    {
        alpacacore::test::FakeMountServer gone;  // its port, now closed
        REQUIRE(gone.ok());
        port = gone.port();
    }
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = port;
    // Decision 0007 rule 9: a client can point the entry at a dead port, so the wrapper logs the refusal below WARNING.
    std::atomic<int> loud{0};
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } guard;
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
            if (level >= alpacacore::logging::LogLevel::Warn && component == "OnStep" &&
                message.find("Network connect failed") != std::string_view::npos) {
                ++loud;
            }
        });
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn);
    std::string message;
    const auto start = std::chrono::steady_clock::now();
    try {
        driver->set_connected(true);
    } catch (const alpacacore::AlpacaException& e) {
        message = e.what();
    }
    INFO("message: " << message);
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(2));
    CHECK(message.find("could not connect to 127.0.0.1:" + std::to_string(port)) != std::string::npos);
    CHECK(message.find("refused") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(loud.load() == 0);
}

// #2818: CommandBlind/CommandBool/CommandString send only a read on the OnStep allow-list unless the device's
// "Allow raw motion commands" setting is on; a GOTO, a limit write or a focuser move is InvalidOperation with nothing
// sent. The controller's poll sends its own reads, so the ledger is checked by the refused command's prefix.
namespace {

using alpacacore::test::onstep_controller::Controller;

std::vector<std::function<void()>> onstep_raw_command_members(alpacacore::TelescopeDriver& driver,
                                                              const std::string& command) {
    return {[&driver, command] { (void)driver.command_blind(command, true); },
            [&driver, command] { (void)driver.command_bool(command, true); },
            [&driver, command] { (void)driver.command_string(command, true); }};
}

}  // namespace

TEST_CASE("OnStep raw commands - a GOTO, a limit write and a focuser move are refused with nothing sent (#2818)",
          "[onstep][telescope][goto-safety]") {
    Controller ctl;
    auto t = ctl.telescope();
    t->set_connected(true);
    REQUIRE(t->get_connected());
    for (const std::string command : {":MS#", ":Sh-10#", ":F1s5000#"}) {
        for (const auto& member : onstep_raw_command_members(*t, command)) {
            CAPTURE(command);
            CHECK(alpacacore::test::error_code_of(member) == alpacacore::AlpacaError::InvalidOperation);
        }
    }
    CHECK(ctl.state->count(":MS") == 0);
    CHECK(ctl.state->count(":Sh") == 0);
    CHECK(ctl.state->count(":F1s") == 0);
    t->set_connected(false);
}

TEST_CASE("OnStep raw commands - a read with a GOTO behind it never reaches the controller (#2818)",
          "[onstep][telescope][goto-safety]") {
    Controller ctl;
    auto t = ctl.telescope();
    t->set_connected(true);
    REQUIRE(t->get_connected());
    // The firmware splits on '#' and would run both.
    for (const auto& member : onstep_raw_command_members(*t, ":GR#:MS#")) {
        CHECK(alpacacore::test::error_code_of(member) == alpacacore::AlpacaError::InvalidOperation);
    }
    CHECK(ctl.state->count(":GR#") == 0);
    CHECK(ctl.state->count(":MS") == 0);
    t->set_connected(false);
}

TEST_CASE("OnStep raw commands - a read is still sent and answered (#2818)", "[onstep][telescope][goto-safety]") {
    Controller ctl;
    auto t = ctl.telescope();
    t->set_connected(true);
    REQUIRE(t->get_connected());
    const int reads_before = ctl.state->count(":GVP#");
    CHECK(t->command_string(":GVP#", false) == "On-Step");
    CHECK(ctl.state->count(":GVP#") == reads_before + 1);
    t->set_connected(false);
}

TEST_CASE("OnStep raw commands - with Allow raw motion commands on, a GOTO reaches the controller (#2818)",
          "[onstep][telescope][goto-safety]") {
    Controller ctl;
    auto t = ctl.telescope();
    t->set_connected(true);
    REQUIRE(t->get_connected());
    t->set_allow_raw_motion_commands(true);
    REQUIRE_NOTHROW(t->command_blind(":MS#", true));
    // Blind: the controller may log it after the drain returns.
    CHECK(alpacacore::test::wait_until([&] { return ctl.state->count(":MS") == 1; }, std::chrono::seconds(2)));
    t->set_connected(false);
}

// #2858: a read sent through CommandBlind or CommandBool is answered on its own exchange, so a reply that comes after
// the blind drain (50 ms, at least one read slice) never answers the next command. The poll is parked on the task
// clock, so only the case's own commands reach the controller.
namespace {

struct LateReadController {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    std::atomic<int> late_ms{0};            // the :GXA1# reply comes this late
    alpacacore::test::FakeMountServer server{[this](const std::string& chunk) {
        if (chunk == ":GXA1#") {
            std::this_thread::sleep_for(std::chrono::milliseconds(late_ms.load()));
            return std::string("late#");
        }
        if (chunk == ":GXA2#") return std::string("own#");
        return std::string("0#");
    }};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    LateReadController() {
        REQUIRE(server.ok());
        alpacacore::vendor::onstep::ConnectionInfo conn;
        conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
        conn.host = "127.0.0.1";
        conn.tcp_port = server.port();
        conn.response_timeout_ms = 1000;
        driver = alpacacore::vendor::onstep::create_onstep_telescope(0, conn, clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
    }
    ~LateReadController() {
        if (driver) driver->set_connected(false);
    }
};

}  // namespace

TEST_CASE("OnStep raw commands - CommandBlind of a read waits for its reply (#2858)",
          "[onstep][telescope][unit][fake][goto-safety]") {
    LateReadController ctl;
    ctl.late_ms = 400;
    CHECK(ctl.driver->command_blind(":GXA1#", true).empty());
    CHECK(ctl.driver->command_string(":GXA2#", true) == "own");
}

TEST_CASE("OnStep raw commands - CommandBool with raw=false returns the reply (#2858)",
          "[onstep][telescope][unit][fake][goto-safety]") {
    LateReadController ctl;
    CHECK_FALSE(ctl.driver->command_bool(":GXA3#", false));  // "0#"
    CHECK_FALSE(ctl.driver->command_bool(":GXA3#", true));
}

// ── Issue #2819: the read-only motionsafety Action ───────────────────────────────────────────────────────────
//
// Ara and the guider run automated polar alignment only on a driver that lists motionsafety. The reply comes from
// state the driver already holds, so the mount sees nothing: its command ledger is the same before and after.
TEST_CASE("OnStep motionsafety reports its v1 payload and sends nothing", "[onstep][telescope][unit][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    Controller ctl;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, ctl.info(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the poll is parked: only the case talks
    const auto actions = driver->get_supported_actions();
    CHECK(std::find(actions.begin(), actions.end(), "motionsafety") != actions.end());
    CHECK(driver->can_action("MotionSafety"));  // action names are case-insensitive
    const auto sent = ctl.state->commands().size();
    const std::string expected =
        "{\"version\":1,\"refusal_reaim\":false,\"raw_motion_filter\":true,\"pier_side_source\":\"ha_model\","
        "\"driver_limits\":true}";
    CHECK(driver->action("motionsafety", "") == expected);
    CHECK(driver->action("MotionSafety", "") == expected);
    CHECK(ctl.state->commands().size() == sent);
    driver->set_connected(false);
    CHECK_FALSE(driver->can_action("motionsafety"));
    alpacacore::test::require_alpaca_error([&] { (void)driver->action("motionsafety", ""); },
                                           alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("OnStep motionsafety reports no raw motion filter while raw motion commands are allowed",
          "[onstep][telescope][unit][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    Controller ctl;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, ctl.info(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the poll is parked: only the case talks
    driver->set_allow_raw_motion_commands(true);
    const auto sent = ctl.state->commands().size();
    CHECK(driver->action("motionsafety", "") ==
          "{\"version\":1,\"refusal_reaim\":false,\"raw_motion_filter\":false,\"pier_side_source\":\"ha_model\","
          "\"driver_limits\":true}");
    CHECK(ctl.state->commands().size() == sent);
    driver->set_connected(false);
}

// ── #2885: the MoveAxis re-send and cap bodies, deterministically ─────────────────────────────────────────────────

// A re-send body that starts after a newer MoveAxis superseded it ends at its first check and sends nothing; the
// newer body keeps both axes going. The first body's thread is held at its spawn until the second MoveAxis went out,
// so it always meets its stop reason before its first wait (the line CI saw switch between runs, #2906).
TEST_CASE("OnStep Telescope Driver - a re-send body superseded before it starts sends nothing",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    fake.guide_active->store(true);
    auto held = std::make_shared<alpacacore::test::Latch>();
    auto spawned = std::make_shared<std::atomic<int>>(0);
    alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_resend_spawn.set(
        [held, spawned](std::function<void()> body) {
            if (spawned->fetch_add(1) == 0) {
                return std::thread([held, body = std::move(body)] {
                    held->block();
                    body();
                });
            }
            return std::thread(std::move(body));
        });
    driver->move_axis(0, 1.0);  // body 1, held
    REQUIRE(held->wait_entered());
    driver->move_axis(1, 1.0);                                         // body 2 supersedes it
    held->release();                                                   // body 1 meets its stop reason at once
    REQUIRE(fake.clock.wait_for_waiters(3, std::chrono::seconds(5)));  // body 2 and the two caps
    CHECK(spawned->load() == 2);
    fake.advance(std::chrono::seconds(7));
    CHECK(fake.logged(":Me#", 2));  // the start and one re-send of each axis, from body 2 alone
    CHECK(fake.logged(":Mn#", 2));
    CHECK_FALSE(fake.logged(":Me#", 3, std::chrono::milliseconds(300)));
    driver->set_connected(false);
}

// #3371: a Disconnect that lands between a MoveAxis and the start of its re-send body leaves no body behind: nothing is
// re-sent, and nothing waits on the clock for a mount that is gone.
// Falsified by: onstep_telescope_driver.cpp start_move_axis_resend drop "|| !connected_" from the body's first check
// together with the "!wants_resend(0) && !wants_resend(1)" return after it (the body then waits on the clock with no
// mount). The Disconnect also clears the manual motion, so either one alone ends the body.
TEST_CASE("OnStep Telescope Driver - a Disconnect before a MoveAxis re-send starts leaves no re-send running",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    fake.guide_active->store(true);
    alpacacore::test::MotionWorker resend;
    alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_resend_spawn.set(resend.spawn());
    alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_resend_before_start.set(
        [&] { driver->set_connected(false); });
    REQUIRE_NOTHROW(driver->move_axis(0, 1.0));
    REQUIRE(resend.state->id.load() != std::thread::id{});  // the body did start, after the Disconnect
    CHECK(alpacacore::test::wait_until([&] { return resend.state->exited.load(); }, std::chrono::seconds(5)));
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.logged(":Me#", 1));
}

// A MoveAxis(axis, 0) that lands between a MoveAxis's re-send start and its cap start clears the move's window, so
// the cap body is never started (#2651 review), whichever thread gets there first.
TEST_CASE("OnStep Telescope Driver - a stop in the gap before the cap starts starts no cap",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    fake.guide_active->store(true);
    auto caps = std::make_shared<std::atomic<int>>(0);
    alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_cap_spawn.set([caps](std::function<void()> body) {
        caps->fetch_add(1);
        return std::thread(std::move(body));
    });
    alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_cap_before_start.set([&] {
        alpacacore::vendor::onstep::seams_for_testing(*driver).move_axis_cap_before_start.set({});
        driver->move_axis(0, 0.0);
    });
    REQUIRE_NOTHROW(driver->move_axis(0, 1.0));
    CHECK(caps->load() == 0);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// A re-send tick whose status read, altitude read or send fails logs it and sends nothing more that tick.
TEST_CASE("OnStep Telescope Driver - a re-send tick whose read or send fails logs it and sends nothing",
          "[onstep][telescope][unit]") {
    MoveAxisFake fake(true);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    fake.guide_active->store(true);
    fake.start_move(*driver, 0, 1.0);
    SECTION("the status read") {
        WarnCounter warned("MoveAxis re-send skipped, status read failed");
        fake.silent_status->store(true);
        fake.resend_tick();
        CHECK(warned.count() == 1);
    }
    SECTION("the altitude read") {
        WarnCounter warned("MoveAxis re-send skipped, altitude read failed");
        fake.garble_altitude->store(true);
        fake.resend_tick();
        CHECK(warned.count() == 1);
    }
    SECTION("the send") {
        WarnCounter warned("MoveAxis re-send failed");
        fake.server.hang_up_on(":RA");
        fake.resend_tick();
        CHECK(warned.count() == 1);
    }
    CHECK(fake.count(":Me#") == 1);  // the start only
    fake.silent_status->store(false);
    driver->set_connected(false);
}

// ── #2885: Park and FindHome bodies that end early, synchronous slews, connect refusals ───────────────────────────

// A Park whose body the slot refuses (no thread) gives the claim back: the call throws, and Slewing reads false.
TEST_CASE("OnStep Telescope Driver - a Park whose body cannot start fails and gives its claim back",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    start_move(*driver, *mount, 0, 1.0);  // a moving mount: the park goes to the body
    alpacacore::vendor::onstep::seams_for_testing(*driver).park_home_spawn.set(
        [](const std::function<void()>&) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    CHECK(alpacacore::test::error_code_of([&] { driver->park(); }) != 0);
    // True until a status read after the stops of the MoveAxis shows the mount at rest (#4029).
    CHECK(driver->get_slewing());
    CHECK(alpacacore::test::step_until(mount->clock, [&] { return !driver->get_slewing(); }));
    CHECK(mount->count(":hP#") == 0);
    driver->set_connected(false);
}

// An AbortSlew while the Park body waits (for the mount to be still, or before a retry) ends the body there: no
// park goes out afterwards. The body's thread is taken from the spawn seam, so the AbortSlew lands once that thread
// waits on the clock, never before the body runs.
TEST_CASE("OnStep Telescope Driver - an AbortSlew during the Park body ends it without a park",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->brake_ms = 5000;  // still braking at the body's first polls
    }
    auto body_thread = std::make_shared<std::promise<std::thread::id>>();
    auto body_id = body_thread->get_future();
    alpacacore::vendor::onstep::seams_for_testing(*driver).park_home_spawn.set(
        [body_thread](std::function<void()> body) {
            std::thread t(std::move(body));
            body_thread->set_value(t.get_id());
            return t;
        });
    SECTION("during the wait for a still mount") {
        start_move(*driver, *mount, 0, 1.0);
        driver->park();  // stops the move; the body waits for the mount to be still
    }
    SECTION("before a retry") {
        {
            std::lock_guard<std::mutex> lock(mount->mutex);
            mount->refuse_in_motion = 1;  // the first :hP# is refused as in motion; the body retries in 200 ms
        }
        driver->park();
    }
    REQUIRE(body_id.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    REQUIRE(mount->clock.wait_for_waiter_thread(body_id.get(), std::chrono::seconds(5)));
    const auto parks = mount->count(":hP#");
    driver->abort_slew();
    for (int i = 0; i < 80; ++i) {  // 8 s of fake time, past the settle and retry windows
        mount->clock.advance(std::chrono::milliseconds(100));
        REQUIRE(mount->clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
    CHECK(mount->count(":hP#") == parks);
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

// A Park retried after an "in motion" refusal that the mount then answers "already parked" (9, OnStep 4.x) ends there
// as the no-op it is: no further try and no failure kept.
TEST_CASE("OnStep Telescope Driver - a Park retry the mount answers already parked ends as a no-op",
          "[onstep][telescope][unit]") {
    auto mount = std::make_shared<ParkHomeFake>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = connect_park_home_fake(server, *mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    {
        std::lock_guard<std::mutex> lock(mount->mutex);
        mount->refuse_in_motion = 1;  // the first :hP# is refused as in motion; the body retries in 200 ms
        mount->refuse_code = 9;       // and the retry is answered "already parked"
    }
    auto body_thread = std::make_shared<std::promise<std::thread::id>>();
    auto body_id = body_thread->get_future();
    alpacacore::vendor::onstep::seams_for_testing(*driver).park_home_spawn.set(
        [body_thread](std::function<void()> body) {
            std::thread t(std::move(body));
            body_thread->set_value(t.get_id());
            return t;
        });
    driver->park();
    REQUIRE(body_id.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    REQUIRE(mount->clock.wait_for_waiter_thread(body_id.get(), std::chrono::seconds(5)));
    for (int i = 0; i < 40; ++i) {  // 4 s of fake time, past the 3 s retry window
        mount->clock.advance(std::chrono::milliseconds(100));
        REQUIRE(mount->clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
    CHECK(mount->count(":hP#") == 2);
    CHECK_NOTHROW(driver->get_slewing());
    driver->set_connected(false);
}

// The deferred factory needs the resolver that finds the port at connect time.
TEST_CASE("OnStep Telescope Driver - a deferred factory without a resolver is InvalidValue",
          "[onstep][telescope][unit]") {
    alpacacore::test::require_alpaca_error(
        [] { (void)alpacacore::vendor::onstep::create_onstep_telescope_deferred(0, {}); },
        alpacacore::AlpacaError::InvalidValue);
}

// SlewToTarget and SlewToAltAz block until the GOTO ends and then the settle time has passed on the driver's clock.
TEST_CASE("OnStep Telescope Driver - the synchronous target and Alt/Az slews wait for the end and the settle time",
          "[onstep][telescope][unit]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    auto mount = onstep4_mount("nNpEW180#");
    alpacacore::test::FakeMountServer server(alpacacore::test::onstep_responder(mount));
    REQUIRE(server.ok());
    alpacacore::vendor::onstep::ConnectionInfo conn;
    conn.type = alpacacore::vendor::onstep::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    auto driver =
        alpacacore::vendor::onstep::create_onstep_telescope_with_site(0, conn, 40.5, -74.0, std::nullopt, false, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    alpacacore::vendor::onstep::set_status_poll_paused_for_testing(*driver, true);
    driver->set_slew_settle_time(1);
    const auto started = clock.now();
    SECTION("SlewToTarget") {
        mount->set_status("NpEW180#");  // tracking
        REQUIRE(alpacacore::vendor::onstep::poll_status_now_for_testing(*driver));
        driver->set_target_right_ascension(12.0);
        driver->set_target_declination(45.0);
        REQUIRE_NOTHROW(run_synchronous_slew(clock, [&] { driver->slew_to_target(); }));
    }
    SECTION("SlewToAltAz") {
        mount->set_status("nNpEW180#");  // not tracking
        REQUIRE(alpacacore::vendor::onstep::poll_status_now_for_testing(*driver));
        REQUIRE_NOTHROW(run_synchronous_slew(clock, [&] { driver->slew_to_alt_az(45.0, 180.0); }));
    }
    CHECK(mount->count(":MS#") == 1);
    CHECK(clock.now() - started >= std::chrono::seconds(1));
    driver->set_connected(false);
}

// A serial port that is there but cannot be opened as the mount's link refuses the connect with the wrapper's
// reason, and is not re-scanned (no resolver: a configured port).
TEST_CASE("OnStep Telescope Driver - a configured port that cannot be opened refuses the connect",
          "[onstep][telescope][unit]") {
    auto driver = make_driver(0);  // /dev/null: it exists, so it is not a stale endpoint
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) != 0);
    CHECK(message.find("Failed to connect to OnStep mount") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
}

// The transition seam runs in a destructor: a hook that throws ends nothing, and the connect stands.
TEST_CASE("OnStep Telescope Driver - a throwing transition seam does not end the connect",
          "[onstep][telescope][unit]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    Controller ctl;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, ctl.info(), clock);
    alpacacore::vendor::onstep::seams_for_testing(*driver).connected_before_transition_unlock.set(
        [] { throw std::runtime_error("seam"); });
    REQUIRE_NOTHROW(driver->set_connected(true));
    CHECK(driver->get_connected());
    alpacacore::vendor::onstep::seams_for_testing(*driver).connected_before_transition_unlock.set({});
    driver->set_connected(false);
}

// A synchronous Disconnect that lands while a Connect is in flight but has not reached its transition yet is recorded
// against that Connect and returns at once (AsyncConnectable obligation 4); the Connect then stays down and sends
// nothing. The spawn seam holds the connect task, so the Disconnect always lands in that window (#2942).
TEST_CASE("OnStep Telescope Driver - a synchronous Disconnect before an in-flight Connect starts keeps it down",
          "[onstep][telescope][unit]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    Controller ctl;
    auto held = std::make_shared<alpacacore::test::Latch>();
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, ctl.info(), clock);
    alpacacore::vendor::onstep::seams_for_testing(*driver).connection_spawn.set([held](std::function<void()> body) {
        return std::thread([held, body = std::move(body)] {
            held->block();
            body();
        });
    });
    driver->connect();
    REQUIRE(held->wait_entered());
    REQUIRE(driver->get_connecting());
    driver->set_connected(false);  // recorded against the held Connect
    held->release();
    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
    CHECK_FALSE(driver->get_connected());
    CHECK(ctl.state->commands().empty());  // the Connect never opened the link
}

// A connected driver that is destroyed disconnects as it goes; a disconnect that throws there ends nothing, and the
// shared link is still let go of, so the controller's port closes.
TEST_CASE("OnStep Telescope Driver - a destructor whose disconnect throws still lets the link go",
          "[onstep][telescope][unit]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    Controller ctl;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, ctl.info(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    REQUIRE(alpacacore::vendor::onstep::detail::registered_link_for_testing(ctl.info()));
    alpacacore::vendor::onstep::seams_for_testing(*driver).disconnect_before_close.set(
        [] { throw std::runtime_error("disconnect seam"); });
    REQUIRE_NOTHROW(driver.reset());
    CHECK_FALSE(alpacacore::vendor::onstep::detail::registered_link_for_testing(ctl.info()));
}

// Every exchange goes through the driver's gate, which refuses a caller without the operation lock (decision 0016):
// a defect, so DriverException instead of reaching the wire.
TEST_CASE("OnStep Telescope Driver - an exchange without the operation lock is refused before the wire",
          "[onstep][telescope][unit]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    Controller ctl;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, ctl.info(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the poll is parked: only the case talks
    const auto sent = ctl.state->commands().size();
    CHECK(alpacacore::vendor::onstep::exchange_without_operation_lock_for_testing(*driver).find(
              "without the operation lock") != std::string::npos);
    CHECK(ctl.state->commands().size() == sent);
    driver->set_connected(false);
}

// The cap verifies its own axis: on an alt-az mount it reads that axis's coordinate from :GA#/:GZ#, and while the
// other axis jogs it reads :GU# as stopped for this one (the other's motion is not this axis's).
TEST_CASE("OnStep Telescope Driver - the MoveAxis cap verifies its own axis",
          "[onstep][telescope][unit][goto-safety]") {
    MoveAxisFake fake(false);
    REQUIRE(fake.server.ok());
    SECTION("an alt-az mount") { *fake.type_letter = "A"; }
    SECTION("the other axis still jogs") {}
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    const bool alt_az = !fake.type_letter->empty();
    fake.start_move(*driver, 0, 1.0);
    fake.advance(std::chrono::seconds(7));  // the re-send body ends at its first tick: no 'g'
    if (!alt_az) {
        fake.start_move(*driver, 1, 1.0);       // axis 1 jogs on past axis 0's cap (its own is 7 s later)
        fake.advance(std::chrono::seconds(7));  // axis 1's re-send body ends at its first tick too
    }
    const auto azimuth_reads = fake.count(":GZ#");
    const auto status_reads = fake.count(":GU#");
    fake.advance(std::chrono::seconds(alt_az ? 53 : 46));  // 60 s from the start: axis 0's cap
    CHECK(fake.count(":Qe#") == 1);
    for (int i = 0; i < 6; ++i) {
        fake.advance(std::chrono::milliseconds(500));  // the verify's reads
    }
    if (alt_az) {
        CHECK(fake.count(":GZ#") > azimuth_reads);  // the axis's own coordinate, azimuth
    } else {
        CHECK(fake.count(":GU#") == status_reads);  // no status read while axis 1 jogs
        CHECK(fake.count(":Qn#") == 0);             // axis 1 keeps going
    }
    driver->set_connected(false);
}

// #3305: a verified cap stop ends the jog on its own axis in the motion owner, so a PulseGuide there is accepted while
// the other axis jogs on (with both axes stopped, clear_manual_motion_locked() would end it anyway).
// Falsified by: keep_move_axis_cap_outcome() dropping motion_owner_.cancel_jog(axis) (the pulse would be refused as
// one on an axis MoveAxis is moving).
TEST_CASE("OnStep Telescope Driver - a MoveAxis cap stop frees its axis for a pulse while the other axis jogs",
          "[onstep][telescope][unit][goto-safety][motion-owner]") {
    MoveAxisFake fake(false);
    REQUIRE(fake.server.ok());
    auto driver = fake.connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    fake.start_move(*driver, 0, 1.0);
    fake.advance(std::chrono::seconds(7));  // the re-send body ends at its first tick: no 'g'
    fake.start_move(*driver, 1, 1.0);       // axis 1 jogs on past axis 0's cap
    fake.advance(std::chrono::seconds(7));
    fake.advance(std::chrono::seconds(46));  // 60 s from the start: axis 0's cap
    REQUIRE(fake.count(":Qe#") == 1);
    for (int i = 0; i < 6; ++i) {
        fake.advance(std::chrono::milliseconds(500));  // the verify's reads
    }
    REQUIRE(fake.count(":Qn#") == 0);  // axis 1 still jogs
    CHECK_NOTHROW(driver->pulse_guide(2, 100));
    CHECK(fake.count(":Mge") == 1);
    driver->set_connected(false);
}

#ifdef ALPACACORE_ENABLE_SYNSCAN
TEST_CASE("OnStep Telescope Driver - the test seams refuse another vendor's driver",
          "[onstep][telescope][unit][test-seams]") {
    alpacacore::vendor::synscan::ConnectionInfo connection;
    connection.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    connection.port_path = "/dev/null";
    auto other = alpacacore::vendor::synscan::create_synscan_telescope(
        0, connection, alpacacore::vendor::synscan::SynScanVersion::Auto);
    CHECK_THROWS_AS(alpacacore::vendor::onstep::seams_for_testing(*other), std::bad_cast);
}
#endif

// #4408: the mount takes the stops of a MoveAxis time limit and moves on.
namespace {

struct IgnoredLimitRig : BoundedOnStep {
    IgnoredLimitRig() { driver->set_move_axis_time_limit(std::chrono::seconds(5)); }
    void ignore_stops(bool on) { mount->set_status(on ? "NpgEW180#" : "NpEW180#"); }
    void start_ignoring() {
        REQUIRE_NOTHROW(driver->move_axis(0, 1.0));
        ignore_stops(true);
    }
    void run_into_limit() {
        start_ignoring();
        poll_after(std::chrono::seconds(4));
        REQUIRE(wait_for_slewing_error("the stop failed: "));
    }
    bool wait_for_slewing_error(const std::string& text) {
        return poll_until([&] { return slewing_error().find(text) != std::string::npos; });
    }
    // Each step also takes one status-poll tick.
    bool poll_until(const std::function<bool()>& done) {
        return alpacacore::test::step_until(
            clock, done,
            {.step = std::chrono::milliseconds(500),
             .limit = std::chrono::seconds(20),
             .advance = [this](std::chrono::nanoseconds step) {
                 poll_after(std::chrono::duration_cast<std::chrono::milliseconds>(step));
             }});
    }
    std::string slewing_error() const {
        try {
            (void)driver->get_slewing();
        } catch (const alpacacore::AlpacaException& ex) {
            return ex.what();
        }
        return {};
    }
    // The ":Q#" that a Connect sends, once the mount obeys again.
    std::size_t stops_of_next_connect() {
        ignore_stops(false);
        const auto stops = mount->count(":Q#");
        REQUIRE_NOTHROW(driver->set_connected(true));
        return mount->count(":Q#") - stops;
    }
};

}  // namespace

TEST_CASE("OnStep Telescope Driver - the next Connect sends the stop of a time limit that the mount ignored (#4408)",
          "[onstep][telescope][unit][goto-safety][motion-limits]") {
    enum class Then : std::uint8_t { DuringCheck, Nothing, Rested, StopAgain };
    const auto then = GENERATE(Then::DuringCheck, Then::Nothing, Then::Rested, Then::StopAgain);
    CAPTURE(then);
    IgnoredLimitRig rig;
    auto& driver = *rig.driver;
    if (then == Then::DuringCheck) {
        rig.start_ignoring();
        REQUIRE(rig.poll_until([&] { return rig.mount->count(":Qe#") == 1; }));
    } else {
        rig.run_into_limit();
    }
    if (then == Then::Rested) {  // nothing has ended the MoveAxis, so no poll ends the record
        rig.ignore_stops(false);
        for (int n = 0; n < 4; ++n) rig.poll_after(std::chrono::seconds(1));
    }
    if (then == Then::StopAgain) REQUIRE_NOTHROW(driver.move_axis(0, 0.0));
    driver.set_connected(false);
    const std::size_t checks = rig.checks_started();
    REQUIRE(rig.stops_of_next_connect() == 1);
    if (then != Then::StopAgain) return;
    REQUIRE(rig.wait_check_parked(checks));
    rig.run_stop_check();
    CHECK(rig.slewing_error().empty());
    driver.set_connected(false);
    CHECK(rig.stops_of_next_connect() == 0);
}

TEST_CASE("OnStep Telescope Driver - a failed command or the other axis's stop leaves a time limit's stop owed (#4408)",
          "[onstep][telescope][unit][goto-safety][motion-limits]") {
    enum class Then : std::uint8_t { OtherAxisStopped, LostRenewal, LostAbort };
    const auto then = GENERATE(Then::OtherAxisStopped, Then::LostRenewal, Then::LostAbort);
    CAPTURE(then);
    IgnoredLimitRig rig;
    auto& driver = *rig.driver;
    rig.run_into_limit();
    if (then == Then::OtherAxisStopped) {  // by its own time limit, and that stop is verified
        REQUIRE_NOTHROW(driver.move_axis(1, 1.0));
        rig.poll_after(std::chrono::seconds(4));
        REQUIRE(rig.wait_for_slewing_error("MoveAxis on axis 1 ran 5 s, the longest allowed; the driver stopped it"));
    } else if (then == Then::LostRenewal) {
        OnStepStopFault fault(":M");
        fault.on = true;
        CHECK_THROWS(driver.move_axis(0, 0.5));
        REQUIRE(fault.failed.load() == 1);
    } else {  // no poll ends what a stop that was never sent owes
        OnStepStopFault fault;
        fault.on = true;
        CHECK_THROWS(driver.abort_slew());
        fault.on = false;
        rig.ignore_stops(false);
        REQUIRE_NOTHROW(driver.move_axis(0, 0.0));
        for (int n = 0; n < 4; ++n) rig.poll_after(std::chrono::seconds(1));
    }
    driver.set_connected(false);
    CHECK(rig.stops_of_next_connect() == 1);
}

// #4408: a stop owed to a mount at rest would end what another client started since.
TEST_CASE("OnStep Telescope Driver - the next Connect owes a mount at rest no stop of a time limit (#4408)",
          "[onstep][telescope][unit][goto-safety][motion-limits]") {
    enum class Then : std::uint8_t { Verified, StopObeyed, Ended, NoLimit };
    const auto then = GENERATE(Then::Verified, Then::StopObeyed, Then::Ended, Then::NoLimit);
    CAPTURE(then);
    IgnoredLimitRig rig;
    auto& driver = *rig.driver;
    if (then == Then::Verified) {
        REQUIRE_NOTHROW(driver.move_axis(0, 1.0));
        REQUIRE(rig.wait_for_slewing_error("the driver stopped it"));
    } else if (then == Then::StopObeyed) {
        rig.run_into_limit();
        rig.ignore_stops(false);
        REQUIRE_NOTHROW(driver.move_axis(0, 0.0));
    } else if (then == Then::Ended) {  // ":GU#" loses its 'g' in the check, and the read of Slewing ends the MoveAxis
        rig.start_ignoring();
        REQUIRE(rig.poll_until([&] { return rig.mount->count(":Qe#") == 1; }));
        rig.ignore_stops(false);
        rig.poll_after(std::chrono::milliseconds(100));
        CHECK_FALSE(driver.get_slewing());
    } else {  // MoveAxis(axis, 0) has no check: a stop that went out is the stop
        rig.start_ignoring();
        REQUIRE_NOTHROW(driver.move_axis(0, 0.0));
    }
    if (then == Then::StopObeyed || then == Then::Ended) {  // the polls see the mount at rest
        for (int n = 0; n < 4; ++n) rig.poll_after(std::chrono::seconds(1));
    }
    driver.set_connected(false);
    CHECK(rig.stops_of_next_connect() == 0);
}

TEST_CASE("OnStep Telescope Driver - a new motion ends the stop that an ignored time limit owes (#4408)",
          "[onstep][telescope][unit][goto-safety][motion-limits]") {
    enum class Then : std::uint8_t { Renewed, Goto, Parking, Homing };
    const auto then = GENERATE(Then::Renewed, Then::Goto, Then::Parking, Then::Homing);
    CAPTURE(then);
    IgnoredLimitRig rig;
    auto& driver = *rig.driver;
    rig.run_into_limit();
    rig.ignore_stops(false);
    if (then == Then::Renewed) {
        REQUIRE_NOTHROW(driver.move_axis(0, 0.5));
        REQUIRE_NOTHROW(driver.move_axis(0, 0.0));
    } else if (then == Then::Goto) {
        REQUIRE_NOTHROW(driver.slew_to_coordinates_async(12.0, 45.0));
        rig.mount->set_status("pEW180#");
        rig.poll_after(std::chrono::seconds(1));
    } else {  // the mount does it already
        rig.mount->set_status(then == Then::Parking ? "nIEW180#" : "NphEW180#");
        REQUIRE_NOTHROW(then == Then::Parking ? driver.park() : driver.find_home());
    }
    driver.set_connected(false);
    CHECK(rig.stops_of_next_connect() == 0);
}
