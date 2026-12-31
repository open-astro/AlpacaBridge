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
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>
#include <alpacacore/version.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_synscan_handset.h"
#include "fake_task_clock.h"
#include "hc_motion_rig.h"
#include "sidereal_time_check.h"

using alpacacore::DeviceType;

namespace {

using alpacacore::test::require_alpaca_error;

std::unique_ptr<alpacacore::TelescopeDriver> make_connected_driver(const alpacacore::test::FakeMountServer& server) {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    auto driver =
        alpacacore::vendor::synscan::create_synscan_telescope(0, conn, alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    return driver;
}

// A driver on the scripted handset and the fake task clock: no poll tick runs unless a case advances the clock.
struct HandsetRigOptions {
    int model = 50;
    alpacacore::vendor::synscan::SynScanAlignmentSetting alignment =
        alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto;
    std::optional<double> latitude;
    std::optional<double> longitude;
    std::optional<double> elevation;
    std::string position = "12AB0500,20000500#";
    // A command this returns true for gets no reply (set before the server starts; it is not changed after).
    std::function<bool(const std::string&)> unanswered;
    bool connect = true;
};

// The variable-rate P command the wrapper sends, "P" 3 dev code hi lo 0 0.
std::string variable_rate(int dev, int code, int rate) {
    return std::string{'P',
                       3,
                       static_cast<char>(dev),
                       static_cast<char>(code),
                       static_cast<char>((rate >> 8) & 0xFF),
                       static_cast<char>(rate & 0xFF),
                       0,
                       0};
}

// Fails every TCP send the hook picks with `err` (the wrapper's #2753 seam), for one case.
struct SendFault {
    explicit SendFault(std::function<bool(const std::string&)> pick, int err = EHOSTUNREACH) {
        alpacacore::vendor::synscan::SynScanProtocolWrapper::instance().set_send_fault_for_testing(
            [pick = std::move(pick), err](const std::string& command) { return pick(command) ? err : 0; });
    }
    ~SendFault() { alpacacore::vendor::synscan::SynScanProtocolWrapper::instance().set_send_fault_for_testing({}); }
    SendFault(const SendFault&) = delete;
    SendFault& operator=(const SendFault&) = delete;
};

// Records the SynScan component's log lines for one case and restores the sink and level after.
class SynScanLogLines {
public:
    SynScanLogLines() {
        alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Info);
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel, std::string_view component, std::string_view message) {
                if (component != "SynScan") return;
                std::lock_guard<std::mutex> lock(mutex_);
                lines_.emplace_back(message);
            });
    }
    ~SynScanLogLines() {
        alpacacore::logging::set_log_sink(previous_sink_);
        alpacacore::logging::set_log_level(previous_level_);
    }
    SynScanLogLines(const SynScanLogLines&) = delete;
    SynScanLogLines& operator=(const SynScanLogLines&) = delete;
    int count(std::string_view text) {
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<int>(std::count_if(lines_.begin(), lines_.end(), [&](const std::string& line) {
            return line.find(text) != std::string::npos;
        }));
    }

private:
    alpacacore::logging::LogSink previous_sink_ = alpacacore::logging::get_log_sink();
    alpacacore::logging::LogLevel previous_level_ = alpacacore::logging::get_log_level();
    std::mutex mutex_;
    std::vector<std::string> lines_;
};

HandsetRigOptions rig_options(const std::function<void(HandsetRigOptions&)>& edit) {
    HandsetRigOptions options;
    edit(options);
    return options;
}

struct HandsetRig {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSynScanHandset handset;
    std::function<bool(const std::string&)> unanswered;
    std::unique_ptr<alpacacore::test::FakeMountServer> server;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    explicit HandsetRig(HandsetRigOptions options = {})
        : handset(clock, alpacacore::test::SynScanGotoLanding::OnTarget, options.position),
          unanswered(std::move(options.unanswered)) {
        handset.model_id.store(static_cast<unsigned char>(options.model));
        server = std::make_unique<alpacacore::test::FakeMountServer>(
            [this, inner = handset.responder()](const std::string& chunk) {
                if (unanswered && unanswered(chunk)) return std::string();
                return inner(chunk);
            });
        REQUIRE(server->ok());
        alpacacore::vendor::synscan::ConnectionInfo conn;
        conn.type = alpacacore::vendor::synscan::ConnectionType::Network;
        conn.host = "127.0.0.1";
        conn.tcp_port = server->port();
        conn.response_timeout_ms = 300;
        driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
            0, conn, alpacacore::vendor::synscan::SynScanVersion::V4, options.latitude, options.longitude,
            options.elevation, std::nullopt, options.alignment, clock);
        if (options.connect) driver->set_connected(true);
    }
    void drop_link_during_goto() {
        handset.goto_never_ends.store(true);
        std::thread::id worker;
        alpacacore::vendor::synscan::set_slew_spawn_for_testing(*driver, [&](std::function<void()> body) {
            std::thread thread(std::move(body));
            worker = thread.get_id();
            return thread;
        });
        driver->slew_to_coordinates_async(2.0, 46.0);
        alpacacore::vendor::synscan::set_slew_spawn_for_testing(*driver, {});
        // The handset counts a GOTO before sending its acknowledgement. Cut the link only after the driver read
        // that acknowledgement and parked its own worker to monitor the running motion.
        REQUIRE(clock.wait_for_waiter_thread(worker, std::chrono::seconds(5)));
        REQUIRE(handset.goto_count.load() == 1);
        server->reset_connections();
        alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
        REQUIRE_FALSE(driver->get_connected());
    }

    ~HandsetRig() { driver->set_connected(false); }
    HandsetRig(const HandsetRig&) = delete;
    HandsetRig& operator=(const HandsetRig&) = delete;
};

// The text IsPulseGuiding raises as a DriverException, empty when it answers.
std::string pulse_error(alpacacore::TelescopeDriver& driver) {
    try {
        static_cast<void>(driver.get_is_pulse_guiding());
        return {};
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        return e.what();
    }
}

// A tracking rig whose guide pulses can end with a stop that fails (#4328). On an equatorial mount RA ends with its
// `T` alone, Dec with rate 0.
struct FailedPulseRig {
    HandsetRig rig;
    std::atomic<int> failing_stops{0};
    alpacacore::test::MotionWorker pulse;
    alpacacore::test::MotionWorker cap;
    SendFault fault{[this](const std::string& c) {
        int left = failing_stops.load();
        const bool stop = c == variable_rate(16, 6, 0) || c == variable_rate(17, 6, 0);
        return stop && left > 0 && failing_stops.compare_exchange_strong(left, left - 1);
    }};

    explicit FailedPulseRig(HandsetRigOptions options = {}) : rig(std::move(options)) {
        rig.driver->set_tracking(true);
        alpacacore::vendor::synscan::set_pulse_spawn_for_testing(*rig.driver, pulse.spawn());
        alpacacore::vendor::synscan::set_move_axis_cap_spawn_for_testing(*rig.driver, cap.spawn());
        alpacacore::test::wait_for_a_parked_waiter(rig.clock);  // the status poll
    }

    bool step_until(const std::function<bool()>& done) {
        return alpacacore::test::advance_verify_until(rig.clock, done, std::chrono::seconds(70));
    }

    // Runs a pulse whose three stops fail, up to the point where its time limit waits.
    void fail_pulse(int direction) {
        rig.driver->pulse_guide(direction, 100);
        REQUIRE(pulse.parked(rig.clock));
        REQUIRE(step_until([&] { return rig.driver->get_slewing(); }));
        REQUIRE(cap.parked(rig.clock));
    }

    // Rate 0 commands that reached the handset for `axis`.
    std::ptrdiff_t stops(int axis) {
        const auto wire = rig.handset.command_snapshot();
        return std::count(wire.begin(), wire.end(), variable_rate(16 + axis, 6, 0));
    }
};

}  // namespace

TEST_CASE("SynScan Telescope Driver - Defaults", "[synscan][telescope][unit]") {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);

    REQUIRE(driver != nullptr);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_device_type() == DeviceType::Telescope);
    REQUIRE_FALSE(driver->get_connected());

    REQUIRE(driver->get_can_slew());
    REQUIRE(driver->get_can_slew_async());
    REQUIRE_FALSE(driver->get_can_slew_alt_az());
    REQUIRE_FALSE(driver->get_can_slew_alt_az_async());
    REQUIRE(driver->get_can_sync());
    REQUIRE_FALSE(driver->get_can_sync_alt_az());
    REQUIRE_FALSE(driver->get_can_find_home());
    REQUIRE(driver->get_can_park());
    REQUIRE(driver->get_can_unpark());
    REQUIRE(driver->get_can_set_park());
    REQUIRE(driver->get_can_pulse_guide());
    REQUIRE(driver->get_can_set_guide_rates());
}

TEST_CASE("SynScan Telescope Driver - Park RA wraps below 24 h", "[synscan][telescope][unit]") {
    using alpacacore::vendor::synscan::park_ra_from_hour_angle;
    // A tiny negative remainder plus 24.0 rounds to exactly 24.0 in a double.
    for (const double tiny : {-std::numeric_limits<double>::denorm_min(), -1e-16}) {
        const double ra = park_ra_from_hour_angle(0.0, -tiny);
        CHECK(ra >= 0.0);
        CHECK(ra < 24.0);
    }
    CHECK(park_ra_from_hour_angle(6.0, 2.0) == 4.0);
    CHECK(park_ra_from_hour_angle(1.0, 3.0) == 22.0);
}

TEST_CASE("SynScan Telescope Driver - Target Range Validation", "[synscan][telescope][unit]") {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);

    require_alpaca_error([&]() { (void)driver->get_target_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::NotConnected);

    // A bad value is InvalidValue even while disconnected; a good one is NotConnected (open-astro#1786).
    require_alpaca_error([&]() { driver->set_target_right_ascension(-0.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_right_ascension(24.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_right_ascension(12.0); }, alpacacore::AlpacaError::NotConnected);

    require_alpaca_error([&]() { driver->set_target_declination(-90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_declination(90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_declination(45.0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("SynScan Telescope Driver - slew and sync arguments are checked before the connection",
          "[synscan][telescope][unit]") {
    // AGENTS.md: InvalidValue precedes the connection check (open-astro#2084).
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);

    require_alpaca_error([&]() { driver->slew_to_coordinates(25.0, 10.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->slew_to_coordinates_async(25.0, 10.0); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->sync_to_coordinates(25.0, 10.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->sync_to_coordinates(12.0, 91.0); }, alpacacore::AlpacaError::InvalidValue);
    // A valid pair still reports the connection.
    require_alpaca_error([&]() { driver->sync_to_coordinates(12.0, 10.0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("SynScan Telescope Driver - Axis Rate Ranges", "[synscan][telescope][unit]") {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);

    auto primary = driver->get_axis_rate_range(0);
    REQUIRE(primary.first == 0.0);
    REQUIRE(primary.second > primary.first);

    auto secondary = driver->get_axis_rate_range(1);
    REQUIRE(secondary.first == 0.0);
    REQUIRE(secondary.second > secondary.first);

    auto tertiary_ranges = driver->get_axis_rate_ranges(2);
    REQUIRE(tertiary_ranges.empty());

    REQUIRE_THROWS(driver->get_axis_rate_range(2));

    // Out-of-range axis raises InvalidValue from AxisRates (#516).
    require_alpaca_error([&]() { (void)driver->get_axis_rate_ranges(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { (void)driver->get_axis_rate_ranges(3); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("SynScan Telescope Driver - Device metadata", "[synscan][telescope][unit]") {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        3, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);

    CHECK(driver->get_name() == "Sky-Watcher Telescope");  // fallback before a model id is read
    CHECK(driver->get_description() == "Sky-Watcher SynScan V3/V4 Mount Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore SynScan Driver v0.1");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "SynScan_3");
}

TEST_CASE("SynScan Telescope Driver - Disconnected Behavior", "[synscan][telescope][unit]") {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);

    REQUIRE_FALSE(driver->get_connected());

    // Position queries require connection
    require_alpaca_error([&] { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_declination(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_altitude(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_azimuth(); }, alpacacore::AlpacaError::NotConnected);

    // Tracking requires connection
    require_alpaca_error([&] { (void)driver->get_tracking(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_tracking(true); }, alpacacore::AlpacaError::NotConnected);

    // Slew and park require connection; the connection check precedes the unset target (#2075)
    require_alpaca_error([&] { driver->slew_to_target_async(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->park(); }, alpacacore::AlpacaError::NotConnected);

    // Unsupported members report the connection first, then their NotImplemented answer once connected (#1919)
    require_alpaca_error([&] { driver->set_declination_rate(0.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_right_ascension_rate(0.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_side_of_pier(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_does_refraction(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_does_refraction(true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_tracking_rate(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->find_home(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->slew_to_alt_az(45.0, 180.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->slew_to_alt_az_async(45.0, 180.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->sync_to_alt_az(45.0, 180.0); }, alpacacore::AlpacaError::NotConnected);

    // Action and command methods
    require_alpaca_error([&] { driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { driver->command_blind("test", false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->command_bool("test", false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->command_string("test", false); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("SynScan Telescope Driver - Target Coordinate Persistence", "[synscan][telescope][unit]") {
    // A target write needs the connection (decision 0009 rule 3, open-astro#1786).
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    auto driver = make_connected_driver(server);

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
    driver->set_connected(false);
}

// Falsified by: AlpacaCore/src/vendors/synscan/synscan_telescope_driver.cpp get_destination_side_of_pier: putting back
// the old "<op>: RA out of range" / "<op>: Dec out of range" check, or changing the validate_ra_dec message text in
// util/pointing.h, fails the DestinationSideOfPier checks.
TEST_CASE("SynScan Telescope Driver - out of range arguments report the shared message before the connection",
          "[synscan][telescope][unit]") {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);
    const auto message_of = [](const std::function<void()>& call) {
        try {
            call();
        } catch (const alpacacore::AlpacaException& ex) {
            return std::string(ex.what());
        }
        return std::string("no exception");
    };
    CHECK(message_of([&] { driver->set_target_right_ascension(24.0); }).find("TargetRightAscension must be in range") !=
          std::string::npos);
    CHECK(message_of([&] { driver->set_site_latitude(90.1); }).find("SiteLatitude must be in range") !=
          std::string::npos);
    CHECK(message_of([&] {
              driver->get_destination_side_of_pier(24.0, 0.0);
          }).find("DestinationSideOfPier: RightAscension must be in range") != std::string::npos);
    CHECK(message_of([&] {
              driver->get_destination_side_of_pier(0.0, 90.1);
          }).find("DestinationSideOfPier: Declination must be in range") != std::string::npos);
}

TEST_CASE("SynScan Telescope Driver - Site Property Validation", "[synscan][telescope][unit]") {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);

    require_alpaca_error([&]() { driver->set_site_elevation(-300.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_site_elevation(10000.1); }, alpacacore::AlpacaError::InvalidValue);
    REQUIRE_NOTHROW(driver->set_site_elevation(-300.0));
    REQUIRE_NOTHROW(driver->set_site_elevation(10000.0));
    ALPACA_REQUIRE_APPROX(driver->get_site_elevation(), 10000.0);

    require_alpaca_error([&]() { driver->set_site_latitude(-90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_site_latitude(90.1); }, alpacacore::AlpacaError::InvalidValue);

    require_alpaca_error([&]() { driver->set_site_longitude(-180.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_site_longitude(180.1); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("SynScan Telescope Driver - Telescope Properties", "[synscan][telescope][unit]") {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);

    CHECK(driver->get_interface_version() >= 3);

    // Pinned, not an OR of every value (#1858): the driver reports J2000 coordinates.
    CHECK(driver->get_equatorial_system() == alpacacore::EquatorialSystem::J2000);

    require_alpaca_error([&] { (void)driver->get_alignment_mode(); }, alpacacore::AlpacaError::NotConnected);

    auto rates = driver->get_tracking_rates();
    CHECK_FALSE(rates.empty());

    require_alpaca_error([&] { (void)driver->get_slew_settle_time(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("SynScan Telescope Driver - ASCOM Error Codes", "[synscan][telescope][unit]") {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";

    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);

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

// open-astro#769: PulseGuide and MoveAxis validate their arguments before the
// connection check (driver-lifecycle.instructions.md error precedence), so a disconnected driver
// answers a bad argument with InvalidValue rather than NotConnected.
TEST_CASE("SynScan Telescope Driver - motion argument errors precede NotConnected", "[synscan][telescope][unit]") {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);

    require_alpaca_error([&]() { driver->pulse_guide(5, 100); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->pulse_guide(0, -1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->move_axis(2, 0.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->move_axis(0, std::numeric_limits<double>::quiet_NaN()); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->move_axis(0, 1000.0); }, alpacacore::AlpacaError::InvalidValue);

    // Valid arguments still reach the connection check.
    require_alpaca_error([&]() { driver->pulse_guide(0, 100); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move_axis(0, 0.0); }, alpacacore::AlpacaError::NotConnected);
}

// #2258: the command gate checks the PulseGuide direction before the duration, so a call with both wrong names the
// direction (before the gate, SynScan named the duration). The code is InvalidValue either way.
TEST_CASE("SynScan Telescope Driver - a PulseGuide with a bad direction and a negative duration names the direction",
          "[synscan][telescope][unit]") {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);
    try {
        driver->pulse_guide(5, -1);
        FAIL("a bad direction and a negative duration must be refused");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::InvalidValue);
        CHECK(std::string(e.what()) == "Invalid PulseGuide direction");
    }
}

// open-astro#1786: the guide-rate range check (0 to 1x sidereal, per axis) ran
// after the connection check, so a disconnected mount answered an out-of-range
// GuideRateRightAscension or GuideRateDeclination write with NotConnected.
TEST_CASE("SynScan Telescope Driver - guide-rate range errors precede NotConnected", "[synscan][telescope][unit]") {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);
    const double two_sidereal = 2.0 * 15.0411 / 3600.0;

    for (const double bad : {two_sidereal, -1.0, 99999.0}) {
        require_alpaca_error([&]() { driver->set_guide_rate_right_ascension(bad); },
                             alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->set_guide_rate_declination(bad); }, alpacacore::AlpacaError::InvalidValue);
    }

    // An in-range value still reaches the connection check and is not stored.
    require_alpaca_error([&]() { driver->set_guide_rate_right_ascension(0.002); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_guide_rate_declination(0.002); }, alpacacore::AlpacaError::NotConnected);
    // A driver that never connected has no guide rate to read, and no target to read or write.
    require_alpaca_error([&]() { (void)driver->get_guide_rate(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_target_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_target_right_ascension(5.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_target_declination(10.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_target_right_ascension(25.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_declination(95.0); }, alpacacore::AlpacaError::InvalidValue);
}

// open-astro#346, the shape #304 fixed on the Sky-Watcher driver: ASCOM treats
// TargetRightAscension and TargetDeclination as independent properties, each
// throwing ValueNotSet until that property itself has been written. One shared
// flag let a write to either unlock both, so a client reading the target it
// did not set got a default 0 rather than an error -- which ConformU reports as
// "Read before write should generate an error and didn't".
TEST_CASE("SynScan Telescope Driver - the two target properties are independent", "[synscan][telescope][unit]") {
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    auto driver = make_connected_driver(server);

    // Neither written yet: both refuse.
    require_alpaca_error([&]() { (void)driver->get_target_right_ascension(); }, alpacacore::AlpacaError::ValueNotSet);
    require_alpaca_error([&]() { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::ValueNotSet);

    // RA alone unlocks RA alone. This is the assertion that fails on one
    // shared flag: Dec used to read back 0.0 here.
    driver->set_target_right_ascension(7.25);
    CHECK(driver->get_target_right_ascension() == 7.25);
    require_alpaca_error([&]() { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::ValueNotSet);

    // SlewToTarget, SlewToTargetAsync and SyncToTarget still need BOTH halves:
    // a half-set pair must refuse rather than slew to a default Dec.
    require_alpaca_error([&]() { driver->slew_to_target(); }, alpacacore::AlpacaError::ValueNotSet);
    require_alpaca_error([&]() { driver->slew_to_target_async(); }, alpacacore::AlpacaError::ValueNotSet);
    require_alpaca_error([&]() { driver->sync_to_target(); }, alpacacore::AlpacaError::ValueNotSet);

    // Once Dec is written too, both read back.
    driver->set_target_declination(-30.25);
    CHECK(driver->get_target_right_ascension() == 7.25);
    CHECK(driver->get_target_declination() == -30.25);
    driver->set_connected(false);
}

TEST_CASE("SynScan Telescope Driver - UTCDate requires a mount sample or successful write without getter I/O",
          "[synscan][telescope][unit][utcdate]") {
    std::atomic<int> time_reads{0};
    std::atomic<bool> readable{false};
    alpacacore::test::FakeMountServer server([&](const std::string& command) -> std::string {
        if (command == "h") {
            ++time_reads;
            return readable.load() ? std::string{3, 4, 5, 1, 2, 20, 0, 0} + "#" : "#";
        }
        if (command == "e") return "40000000,20000000#";
        return alpacacore::test::FakeMountServer::default_responder()(command);
    });
    REQUIRE(server.ok());
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::V4, 30.0, -100.0, {}, false,
        alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    REQUIRE(time_reads.load() == 1);
    REQUIRE_NOTHROW(driver->get_sidereal_time());
    for (int i = 0; i < 2; ++i) {
        require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
        driver->get_device_state();
    }
    CHECK(time_reads.load() == 1);
    const auto written = std::chrono::sys_days{std::chrono::year{2001} / 1 / 2};
    driver->set_utc_date(written);
    CHECK(driver->get_utc_date() == written);
    driver->set_connected(false);
    require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
    driver->set_connected(false);
    readable.store(true);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    const auto mount = std::chrono::sys_days{std::chrono::year{2020} / 1 / 2} + std::chrono::hours(3) +
                       std::chrono::minutes(4) + std::chrono::seconds(5);
    CHECK(driver->get_utc_date() == mount);
    CHECK(driver->get_utc_date() == mount);
    CHECK(time_reads.load() == 3);
    driver->set_connected(false);
}

TEST_CASE("SynScan Telescope Driver - UTCDate adds back the handset zone and DST",
          "[synscan][telescope][unit][utcdate]") {
    // 22:05:09 on 29 Nov 2026 at UTC-5 with DST on: UTC is 4 h later.
    alpacacore::test::FakeMountServer server([&](const std::string& command) -> std::string {
        if (command == "h") return std::string{22, 5, 9, 11, 29, 26, static_cast<char>(251), 1} + "#";
        return alpacacore::test::FakeMountServer::default_responder()(command);
    });
    REQUIRE(server.ok());
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::V4, 30.0, -100.0, {}, false,
        alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    const auto expected = std::chrono::sys_days{std::chrono::year{2026} / 11 / 30} + std::chrono::hours(2) +
                          std::chrono::minutes(5) + std::chrono::seconds(9);
    CHECK(driver->get_utc_date() == expected);
    driver->set_connected(false);
}

// ── The client-clock disagreement warning (#409) ─────────────────────────────

TEST_CASE("SynScan Telescope Driver - a far-off client UTCDate is logged once per connection on a disciplined host",
          "[synscan][telescope][unit]") {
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
            if (level == alpacacore::logging::LogLevel::Warn && component == "SynScan" &&
                message.find("Client UTCDate disagrees") != std::string::npos) {
                ++warns;
            }
        });

    // The hand controller's "H" (set time) ignores the reply, so the default
    // canned responder is enough.
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    auto driver =
        alpacacore::vendor::synscan::create_synscan_telescope(0, conn, alpacacore::vendor::synscan::SynScanVersion::V4);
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

TEST_CASE(
    "SynScan Telescope Driver - UTCDate readback advances with the task clock and clears on connect and disconnect",
    "[synscan][telescope][unit]") {
    // Decision 0014: the written UTC value stays on system_clock, the elapsed
    // time since the write is measured on the driver's task clock, so a fake
    // clock moves the readback without a sleep.
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt, std::nullopt,
        std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    const std::chrono::system_clock::time_point written{std::chrono::seconds(4102444800)};
    driver->set_utc_date(written);
    CHECK(driver->get_utc_date() == written);
    clock.advance(std::chrono::milliseconds(900));
    CHECK(driver->get_utc_date() == written + std::chrono::milliseconds(900));

    // The default fake cannot supply a mount clock, so reconnect leaves time unset.
    driver->set_connected(false);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
    driver->set_connected(false);
}

TEST_CASE("SynScan Telescope Driver - a blind P command is in the TRACE wire log", "[synscan][telescope][unit]") {
    // MoveAxis, pulse guides and landing nudges all reach the handset as
    // fire-and-forget "P" commands. The wire log covered only commands that
    // wait for a reply, so a rig TRACE could not show which direction byte a
    // move actually sent (#1030: a commanded west RA move went east).
    std::mutex lines_mutex;
    std::vector<std::string> lines;
    struct LogGuard {
        alpacacore::logging::LogSink previous_sink = alpacacore::logging::get_log_sink();
        alpacacore::logging::LogLevel previous_level = alpacacore::logging::get_log_level();
        ~LogGuard() {
            alpacacore::logging::set_log_sink(previous_sink);
            alpacacore::logging::set_log_level(previous_level);
        }
    } log_guard;
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Trace && component == "SynScan") {
                std::lock_guard<std::mutex> lock(lines_mutex);
                lines.emplace_back(message);
            }
        });
    alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Trace);

    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    auto driver =
        alpacacore::vendor::synscan::create_synscan_telescope(0, conn, alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    driver->move_axis(0, 0.5);
    driver->move_axis(0, 0.0);
    driver->set_connected(false);

    // P, 3 bytes follow, device 16 (RA axis): the variable-rate move.
    const std::string ra_move = std::string("HC P\\x03\\x10");
    std::lock_guard<std::mutex> lock(lines_mutex);
    const auto hits =
        std::count_if(lines.begin(), lines.end(), [&](const std::string& line) { return line.rfind(ra_move, 0) == 0; });
    INFO("TRACE lines: " << lines.size());
    CHECK(hits >= 2);  // the move and its stop
}

// #627: `x < min || x > max` is false for NaN, so NaN passed every range check
// and was stored (targets, elevation) or reached the mount (the site latitude
// and longitude setters check the connection only AFTER the range, so a NaN
// used to surface as NotConnected instead of InvalidValue).
TEST_CASE("SynScan Telescope Driver - non-finite input is rejected", "[synscan][telescope][unit][nonfinite]") {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);

    const double nan = std::numeric_limits<double>::quiet_NaN();

    SECTION("TargetDeclination") {
        require_alpaca_error([&]() { driver->set_target_declination(nan); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::NotConnected);
    }
    SECTION("TargetRightAscension") {
        require_alpaca_error([&]() { driver->set_target_right_ascension(nan); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)driver->get_target_right_ascension(); },
                             alpacacore::AlpacaError::NotConnected);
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

// #627: the guide-rate range check is `fraction < 0 || fraction > 1`, which NaN
// passes, so a NaN rate was stored (and, for iOptron, clamped to NaN and
// written to the mount). The finite check runs before the connection check,
// like every other parameter validation, so a disconnected driver proves it.
TEST_CASE("SynScan Telescope Driver - non-finite guide rate is rejected", "[synscan][telescope][unit][nonfinite]") {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    require_alpaca_error([&]() { driver->set_guide_rate({nan, 0.004}); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_guide_rate({0.004, nan}); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_guide_rate({inf, 0.004}); }, alpacacore::AlpacaError::InvalidValue);
}

// open-astro#1786: SynScan stores one rate per axis, so writing one axis keeps
// the other, and a refused write keeps both.
TEST_CASE("SynScan Telescope Driver - individual guide-rate writes keep the other axis", "[synscan][telescope][unit]") {
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    auto driver =
        alpacacore::vendor::synscan::create_synscan_telescope(0, conn, alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    driver->set_guide_rate({0.001, 0.002});
    driver->set_guide_rate_right_ascension(0.003);
    CHECK(driver->get_guide_rate().ra == 0.003);
    CHECK(driver->get_guide_rate().dec == 0.002);
    driver->set_guide_rate_declination(0.004);
    CHECK(driver->get_guide_rate().ra == 0.003);
    CHECK(driver->get_guide_rate().dec == 0.004);

    require_alpaca_error([&]() { driver->set_guide_rate_right_ascension(-1.0); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_guide_rate_declination(99999.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_guide_rate().ra == 0.003);
    CHECK(driver->get_guide_rate().dec == 0.004);

    driver->set_connected(false);
}

// #627: `validate_ra_dec` is `ra < 0 || ra >= 24` / `dec < -90 || dec > 90`,
// both false for NaN, so a NaN coordinate went through slew and sync to the
// mount. Both check the connection before validating, so this needs a
// connected driver.
TEST_CASE("SynScan Telescope Driver - non-finite slew and sync coordinates are rejected",
          "[synscan][telescope][unit][nonfinite]") {
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 50;
    auto driver =
        alpacacore::vendor::synscan::create_synscan_telescope(0, conn, alpacacore::vendor::synscan::SynScanVersion::V4);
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

TEST_CASE("SynScan Telescope Driver - slews need Tracking and PulseGuide is refused mid-slew (#775)",
          "[synscan][telescope][unit][preconditions]") {
    std::atomic<int> tracking_mode{1};
    std::atomic<bool> goto_running{false};
    alpacacore::test::FakeMountServer server([&](const std::string& chunk) -> std::string {
        if (chunk.empty()) {
            return "0#";
        }
        switch (chunk[0]) {
            case 'K':
                return std::string(1, chunk.size() > 1 ? chunk[1] : 'K') + "#";
            case 'e':
            case 'E':
            case 'z':
            case 'Z':
                return "12AB0500,20000500#";
            case 'r':
            case 'R':
            case 'b':
            case 'B':
                goto_running = true;
                return "#";
            case 'L':
                return goto_running ? "1#" : "0#";
            case 'M':  // the cancel ends the GOTO: AbortSlew verifies the mount stopped (#2412)
                goto_running = false;
                return "#";
            case 't':
                return std::string(1, static_cast<char>(tracking_mode.load())) + "#";
            case 'T':
                if (chunk.size() > 1) {
                    tracking_mode = chunk[1];
                }
                return "#";
            case 'm':
                return std::string(1, static_cast<char>(50)) + "#";
            case 'w':
                return std::string(8, '\0') + "#";
            default:
                return "#";
        }
    });
    REQUIRE(server.ok());
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 500;
    auto driver =
        alpacacore::vendor::synscan::create_synscan_telescope(0, conn, alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    SECTION("SlewToCoordinatesAsync with Tracking false") {
        driver->set_tracking(false);
        REQUIRE_FALSE(driver->get_tracking());
        require_alpaca_error([&]() { driver->slew_to_coordinates_async(5.5, 20.0); },
                             alpacacore::AlpacaError::InvalidOperation);
    }
    SECTION("SlewToTargetAsync with Tracking false") {
        driver->set_target_right_ascension(5.5);
        driver->set_target_declination(20.0);
        driver->set_tracking(false);
        require_alpaca_error([&]() { driver->slew_to_target_async(); }, alpacacore::AlpacaError::InvalidOperation);
    }
    SECTION("SlewToCoordinates with Tracking false") {
        driver->set_tracking(false);
        REQUIRE_FALSE(driver->get_tracking());
        require_alpaca_error([&]() { driver->slew_to_coordinates(5.5, 20.0); },
                             alpacacore::AlpacaError::InvalidOperation);
    }
    SECTION("SlewToTarget with Tracking false") {
        driver->set_target_right_ascension(5.5);
        driver->set_target_declination(20.0);
        driver->set_tracking(false);
        require_alpaca_error([&]() { driver->slew_to_target(); }, alpacacore::AlpacaError::InvalidOperation);
    }
    SECTION("PulseGuide while a slew is in flight") {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
        REQUIRE(driver->get_slewing());
        require_alpaca_error([&]() { driver->pulse_guide(0, 100); }, alpacacore::AlpacaError::InvalidOperation);
    }

    driver->abort_slew();
    driver->set_connected(false);
}

// #781: AbortSlew ran the cancel and both axis stops bare, so a throw from the
// first skipped the other two, and a stop lost on a dead link was reported as a
// clean abort. Every stop is tried, a failure throws DriverException afterwards
// and Slewing is left alone; the success path is unchanged.
TEST_CASE("SynScan Telescope Driver - AbortSlew reports a stop it could not send", "[synscan][telescope][unit]") {
    auto log = std::make_shared<std::vector<std::string>>();
    auto log_mutex = std::make_shared<std::mutex>();
    alpacacore::test::FakeMountServer server([log, log_mutex](const std::string& command) {
        {
            std::lock_guard<std::mutex> lock(*log_mutex);
            log->push_back(command);
        }
        switch (command.empty() ? '\0' : command[0]) {
            case 'K':
                return std::string(1, command.size() > 1 ? command[1] : 'K') + "#";
            case 'e':
            case 'E':
            case 'z':
            case 'Z':
                return std::string("12AB0500,20000500#");
            case 't':
                return std::string(1, '\x01') + "#";
            case 'm':
                return std::string(1, static_cast<char>(50)) + "#";
            case 'w':
                return std::string(8, '\0') + "#";
            case 'L':
                return std::string("0#");
            default:
                return std::string("#");
        }
    });
    REQUIRE(server.ok());
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    auto driver =
        alpacacore::vendor::synscan::create_synscan_telescope(0, conn, alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    driver->move_axis(0, 1.0);
    REQUIRE(driver->get_slewing());

    SECTION("success clears Slewing and sends the cancel and both axis stops") {
        {
            std::lock_guard<std::mutex> lock(*log_mutex);
            log->clear();
        }
        REQUIRE_NOTHROW(driver->abort_slew());
        // The stop is verified on the slew slot after AbortSlew returns (#3202): Slewing clears once it is.
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (driver->get_slewing() && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        CHECK_FALSE(driver->get_slewing());
        std::lock_guard<std::mutex> lock(*log_mutex);
        CHECK(std::count(log->begin(), log->end(), std::string("M")) == 1);
        const auto axis_stops = std::count_if(log->begin(), log->end(), [](const std::string& c) {
            return c.size() >= 5 && c[0] == 'P' && c[1] == '\x02' && (c[3] == '\x24' || c[3] == '\x25') && c[4] == '\0';
        });
        CHECK(axis_stops == 4);  // each axis gets both stop directions
    }

    // Over TCP the dropped connection is a lost link at once (decision 0009 rule 2a, #2718): AbortSlew reports the
    // stops it could not send, and the Slewing read that follows answers NotConnected; neither waits for the
    // staleness bound.
    SECTION("a dropped link is lost at once: AbortSlew reports it and Slewing throws NotConnected") {
        REQUIRE(server.drop_connections());
        try {
            driver->abort_slew();
            FAIL("AbortSlew returned success although the stops could not be sent");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(ex.what()).rfind("AbortSlew stop failed: ", 0) == 0);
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

// #1725: a pulse cancelled by replacement, AbortSlew, disconnect or destruction makes a best-effort stop whose
// failure was swallowed, so a dead link left the axis possibly moving with nothing logged. The failed stop is logged
// at ERROR and the axis marked as possibly moving, as the refused-start path does.
// Falsified by: synscan_telescope_driver.cpp run_pulse_stop_body cancel branch, put the empty catch back.
TEST_CASE("SynScan Telescope Driver - a cancelled pulse whose stop fails logs the failure",
          "[synscan][telescope][unit]") {
    std::atomic<int> errors{0};
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Error && component == "SynScan" &&
                message.find("PulseGuide stop after a cancelled pulse failed on axis 0") != std::string::npos) {
                ++errors;
            }
        });
    alpacacore::test::FakeMountServer server([](const std::string& command) {
        switch (command.empty() ? '\0' : command[0]) {
            case 'K':
                return std::string(1, command.size() > 1 ? command[1] : 'K') + "#";
            case 'e':
            case 'E':
            case 'z':
            case 'Z':
                return std::string("12AB0500,20000500#");
            case 't':
                return std::string(1, '\x01') + "#";
            case 'm':
                return std::string(1, static_cast<char>(50)) + "#";
            case 'w':
                return std::string(8, '\0') + "#";
            case 'L':
                return std::string("0#");
            default:
                return std::string("#");
        }
    });
    REQUIRE(server.ok());
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    alpacacore::test::FakeTaskClock clock;  // the 300 ms pulse never elapses on its own
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt, std::nullopt,
        std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    driver->pulse_guide(2, 300);  // East, RA
    REQUIRE(server.drop_connections());

    SECTION("destruction logs the failed stop") {
        driver.reset();  // destruction cancels the pulse; its stop cannot be sent on the dropped link
        CHECK(errors == 1);
    }

    // The dropped TCP link is a lost link at once (decision 0009 rule 2a, #2718), so after AbortSlew's stops fail
    // a pulse is refused with NotConnected: the link, not the cancelled pulse's axis, is the reason. (The
    // InvalidOperation "axis may still be moving" refusal needs a failed stop on a link that stays up, which a
    // blind send over TCP cannot give.)
    SECTION("after the cancel over a dropped link a pulse is refused as NotConnected") {
        // abort_slew's own write meets the lost link, so it throws NotConnected (decision 0009 rule 2a, #2718).
        require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::NotConnected);
        try {
            driver->pulse_guide(2, 300);
            FAIL("PulseGuide started over a lost link");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::NotConnected);
        }
        CHECK(errors == 1);
        driver.reset();
    }
}

// Steps the fake clock until `pred` holds, so a pulse timer parked on it fires without a sleep. Each step waits for
// the woken task to settle; the 10 s bound is real time (the handset's response timeouts run on it).
bool advance_until(alpacacore::test::FakeTaskClock& clock, const std::function<bool()>& pred) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!pred() && std::chrono::steady_clock::now() < deadline) {
        clock.wait_for_waiters(1, std::chrono::milliseconds(100));
        clock.advance(std::chrono::milliseconds(250));
        clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
    return pred();
}

// A failed `T` restore after an RA stop leaves the handset in an unknown tracking state (the stop itself ends
// sidereal tracking), so the cached mode must not be served by the next Tracking read.
TEST_CASE("SynScan Telescope Driver - failed tracking restore after an RA stop drops the cached mode",
          "[synscan][telescope][unit]") {
    auto fail_t = std::make_shared<std::atomic<bool>>(false);
    auto handset_mode = std::make_shared<std::atomic<char>>(1);
    alpacacore::test::FakeMountServer server([fail_t, handset_mode](const std::string& command) {
        switch (command.empty() ? '\0' : command[0]) {
            case 'K':
                return std::string(1, command.size() > 1 ? command[1] : 'K') + "#";
            case 'e':
            case 'E':
            case 'z':
            case 'Z':
                return std::string("12AB0500,20000500#");
            case 't':
                return std::string(1, handset_mode->load()) + "#";
            case 'T':
                if (fail_t->load()) {
                    handset_mode->store(0);  // the RA stop halted tracking and the restore never landed
                    return std::string();    // no reply: the write times out
                }
                return std::string("#");
            case 'm':
                return std::string(1, static_cast<char>(50)) + "#";
            case 'w':
                return std::string(8, '\0') + "#";
            case 'L':
                return std::string("0#");
            default:
                return std::string("#");
        }
    });
    REQUIRE(server.ok());
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt, std::nullopt,
        std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    SECTION("AbortSlew") {
        driver->move_axis(0, 1.0);
        REQUIRE(driver->get_slewing());
        fail_t->store(true);
        // AbortSlew verifies its stop on the task clock (#2412). The stop check sends the restore (#4196).
        REQUIRE_NOTHROW(alpacacore::test::abort_slew_stepping(clock, *driver));
    }
    SECTION("MoveAxis stop") {
        driver->move_axis(0, 1.0);
        REQUIRE(driver->get_slewing());
        fail_t->store(true);
        require_alpaca_error([&] { driver->move_axis(0, 0.0); }, alpacacore::AlpacaError::DriverException);
    }
    SECTION("PulseGuide end") {
        driver->pulse_guide(2, 300);  // East, RA
        fail_t->store(true);          // the pulse end's tracking restore fails on all three attempts
        // The failed stop reports the axis as still slewing, in the same locked step that drops the cached mode.
        REQUIRE(advance_until(clock, [&] { return driver->get_slewing(); }));
    }

    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

// After a failed pulse-guide end restore the axis still runs at guide rate with tracking off. AbortSlew must restore
// the mode captured before the pulse, not the 0 the handset now reports mid-motion.
// Falsified by: synscan_telescope_driver.cpp pulse-guide failure branch, set tracking_mode_valid_ = false instead of
// ra_stop_unconfirmed_ = true.
TEST_CASE("SynScan Telescope Driver - AbortSlew after a failed pulse-guide end restores tracking",
          "[synscan][telescope][unit]") {
    auto fail_t = std::make_shared<std::atomic<bool>>(false);
    auto handset_mode = std::make_shared<std::atomic<char>>(1);
    alpacacore::test::FakeMountServer server([fail_t, handset_mode](const std::string& command) {
        switch (command.empty() ? '\0' : command[0]) {
            case 'K':
                return std::string(1, command.size() > 1 ? command[1] : 'K') + "#";
            case 'e':
            case 'E':
            case 'z':
            case 'Z':
                return std::string("12AB0500,20000500#");
            case 't':
                return std::string(1, handset_mode->load()) + "#";
            case 'T':
                if (fail_t->load()) {
                    handset_mode->store(0);
                    return std::string();
                }
                handset_mode->store(command.size() > 1 ? command[1] : 0);
                return std::string("#");
            case 'm':
                return std::string(1, static_cast<char>(50)) + "#";
            case 'w':
                return std::string(8, '\0') + "#";
            case 'L':
                return std::string("0#");
            default:
                return std::string("#");
        }
    });
    REQUIRE(server.ok());
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = server.port();
    conn.response_timeout_ms = 200;
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt, std::nullopt,
        std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    REQUIRE(driver->get_tracking());

    auto fail_pulse_end = [&] {
        driver->pulse_guide(2, 300);  // East, RA
        fail_t->store(true);
        REQUIRE(advance_until(clock, [&] { return driver->get_slewing(); }));
        CHECK_FALSE(driver->get_tracking());  // the restore failed
        fail_t->store(false);
    };

    SECTION("AbortSlew restores the captured mode") {
        fail_pulse_end();
        alpacacore::test::abort_slew_stepping(clock, *driver);  // verified on the task clock (#2412)
        CHECK(handset_mode->load() != 0);                       // AbortSlew sent the captured mode
        CHECK(driver->get_tracking());
    }

    // Falsified by: synscan_telescope_driver.cpp set_tracking() not clearing ra_stop_unconfirmed_ after the write.
    SECTION("a successful Tracking write clears the unconfirmed stop") {
        fail_pulse_end();
        driver->set_tracking(true);
        CHECK(driver->get_tracking());
    }

    // Falsified by: synscan_telescope_driver.cpp disconnect, remove the ra_stop_unconfirmed_ = false.
    SECTION("a disconnect and reconnect clears the unconfirmed stop") {
        fail_pulse_end();
        driver->set_connected(false);
        handset_mode->store(1);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        CHECK(driver->get_tracking());
    }

    // Falsified by: synscan_telescope_driver.cpp move_axis, remove the ra_stop_unconfirmed_ = false for axis 0.
    SECTION("MoveAxis on the RA axis clears the unconfirmed stop") {
        fail_pulse_end();
        driver->move_axis(0, 0.0);
        handset_mode->store(1);
        CHECK(driver->get_tracking());
    }

    // A GOTO needs Tracking true, so it is refused with InvalidOperation while the stop is unconfirmed.
    // Falsified by: synscan_telescope_driver.cpp:1518, bypass the sync Tracking check (only the sync assert fails).
    // Falsified by: synscan_telescope_driver.cpp:1557, bypass the async Tracking check (only the async assert fails).
    SECTION("a GOTO is refused while the stop is unconfirmed") {
        fail_pulse_end();
        require_alpaca_error([&]() { driver->slew_to_coordinates(5.0, 20.0); },
                             alpacacore::AlpacaError::InvalidOperation);
        require_alpaca_error([&]() { driver->slew_to_coordinates_async(5.0, 20.0); },
                             alpacacore::AlpacaError::InvalidOperation);
    }
    // Falsified by: synscan_telescope_driver.cpp park, remove the ra_stop_unconfirmed_ = false.
    SECTION("Park clears the unconfirmed stop") {
        fail_pulse_end();
        driver->park();
        handset_mode->store(1);  // as the sections above: the handset runs sidereal again for the next poll tick
        CHECK(advance_until(clock, [&] { return driver->get_tracking(); }));
    }
    driver->set_connected(false);
}

// #1298: the LST helper cut UTC to whole seconds.
TEST_CASE("SynScan Telescope Driver - SiderealTime follows the clock to under a second", "[synscan][telescope][unit]") {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);
    alpacacore::test::check_sidereal_time_follows_the_clock(*driver);
}

// ── #1478 spec-audit items ───────────────────────────────────────────────────

TEST_CASE("SynScan Telescope Driver spec audit - DestinationSideOfPier rejects out-of-range RA and Dec",
          "[synscan][telescope][unit][spec-audit]") {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);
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

TEST_CASE("SynScan Telescope Driver - connected unsupported members keep their NotImplemented answers",
          "[synscan][telescope][unit][spec-audit]") {
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    auto driver = make_connected_driver(server);
    REQUIRE(driver->get_connected());

    // The connection check comes first (#1919); once connected each absent capability keeps its ITelescopeV4 answer.
    // The driver applies no refraction correction, so DoesRefraction raises on read and on write.
    require_alpaca_error([&] { driver->set_declination_rate(0.0); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_right_ascension_rate(0.0); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_side_of_pier(0); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)driver->get_does_refraction(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_does_refraction(true); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_does_refraction(false); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_tracking_rate(0); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->find_home(); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { driver->slew_to_alt_az(45.0, 180.0); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { driver->slew_to_alt_az_async(45.0, 180.0); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { driver->sync_to_alt_az(45.0, 180.0); }, alpacacore::AlpacaError::MethodNotImplemented);
    driver->set_connected(false);
}

// Issue #1867: the driver applies no rate offset, so a connected DeclinationRate and RightAscensionRate read 0.0
// (their setters are PropertyNotImplemented, above), and Tracking is settable.
TEST_CASE("SynScan Telescope Driver - connected rate getters read zero and CanSetTracking is true",
          "[synscan][telescope][unit][spec-audit]") {
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    auto driver = make_connected_driver(server);
    REQUIRE(driver->get_connected());

    CHECK(driver->get_can_set_tracking());
    CHECK_FALSE(driver->get_can_set_declination_rate());
    CHECK_FALSE(driver->get_can_set_right_ascension_rate());
    CHECK(driver->get_declination_rate() == 0.0);
    CHECK(driver->get_right_ascension_rate() == 0.0);

    driver->set_connected(false);
    // Disconnected, both getters check the connection.
    require_alpaca_error([&] { (void)driver->get_declination_rate(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_right_ascension_rate(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("SynScan Telescope Driver spec audit - SiteElevation never set throws InvalidOperation",
          "[synscan][telescope][unit][spec-audit]") {
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, conn, alpacacore::vendor::synscan::SynScanVersion::Auto);
    // ASCOM time-and-place FAQ (decision 0019): a site value never set reads as InvalidOperation, not 0 m.
    require_alpaca_error([&] { (void)driver->get_site_elevation(); }, alpacacore::AlpacaError::InvalidOperation);
    driver->set_site_elevation(42.0);
    CHECK(driver->get_site_elevation() == 42.0);
}

// FakeSynScanHandset in ConformU mode (#2692): the handset wire answered from FakeMountMotionModel, driven by a clock
// the case advances. The cases talk to the responder directly, as test_ioptron_fake_motion_mode.cpp does.
namespace {

using std::chrono::seconds;

using ModelledHandset = alpacacore::test::HcMotionRig<alpacacore::test::FakeSynScanHandset>;

}  // namespace

TEST_CASE("FakeSynScanHandset ConformU mode: a GOTO reports slewing and the target only after its travel time",
          "[synscan][fake][mount-model][unit]") {
    ModelledHandset rig;
    REQUIRE(rig.handset.motion() != nullptr);
    rig.ask(std::string("T") + '\x02');
    const double aim_ra = std::fmod(rig.handset.motion()->lst_hours() + 1.0, 24.0);
    const double dec_before = rig.dec_degrees();
    REQUIRE(rig.ask("r" + ModelledHandset::pair_of(aim_ra * 15.0, -30.0)) == "#");

    CHECK(rig.slewing());
    rig.advance(seconds(5));
    CHECK(rig.slewing());
    const double mid = rig.dec_degrees();
    CHECK(mid != Catch::Approx(dec_before).margin(0.5));
    CHECK(mid != Catch::Approx(-30.0).margin(0.5));  // on its way, not there

    rig.advance(seconds(60));
    CHECK_FALSE(rig.slewing());
    CHECK(rig.dec_degrees() == Catch::Approx(-30.0).margin(1e-3));
    CHECK(ModelledHandset::ra_gap_hours(rig.ra_hours(), aim_ra) == Catch::Approx(0.0).margin(1e-4));
}

TEST_CASE("FakeSynScanHandset ConformU mode: a Sync re-labels the reported position",
          "[synscan][fake][mount-model][unit]") {
    ModelledHandset rig;
    const double dec_before = rig.dec_degrees();
    REQUIRE(rig.ask("s" + ModelledHandset::pair_of(90.0, 40.0)) == "#");  // 6 h, +40 degrees
    CHECK(rig.dec_degrees() != Catch::Approx(dec_before).margin(1.0));
    CHECK(rig.dec_degrees() == Catch::Approx(40.0).margin(1e-3));
    CHECK(rig.ra_hours() == Catch::Approx(6.0).margin(1e-4));
    CHECK_FALSE(rig.slewing());  // a sync moves nothing
}

TEST_CASE("FakeSynScanHandset ConformU mode: tracking holds RA and stopped tracking lets it drift east",
          "[synscan][fake][mount-model][unit]") {
    ModelledHandset rig;
    rig.ask("s" + ModelledHandset::pair_of(90.0, 40.0));
    rig.ask(std::string("T") + '\x02');
    CHECK(rig.ask("t") == std::string(1, '\x02') + "#");
    rig.advance(seconds(600));
    CHECK(rig.ra_hours() == Catch::Approx(6.0).margin(1e-4));  // tracking: the sky position holds

    REQUIRE(rig.ask(std::string("T") + '\0') == "#");
    CHECK(rig.ask("t") == std::string(1, '\0') + "#");
    rig.advance(seconds(600));
    // An hour of sidereal time is 1.00274 hours of RA east; 600 s is 600 * 360.98564736629 / 86400 degrees.
    CHECK(rig.ra_hours() == Catch::Approx(6.0 + 600.0 * 360.98564736629 / 86400.0 / 15.0).margin(1e-3));
}

TEST_CASE("FakeSynScanHandset ConformU mode: a variable-rate move moves its axis and replaces tracking",
          "[synscan][fake][mount-model][unit]") {
    ModelledHandset rig;
    rig.ask("s" + ModelledHandset::pair_of(90.0, 40.0));
    rig.ask(std::string("T") + '\x02');
    // Dec at 600"/s (scaled by 4: 2400 = 0x0960), positive (code 6). The mount points west ('W', OTA east of the pier),
    // where the Dec motor runs the other way (the driver sends code 7 for north there), so code 6 runs Dec south.
    const std::string dec_north = std::string("P\x03\x11\x06\x09\x60\0\0", 8);
    REQUIRE(rig.ask(dec_north) == "#");
    rig.advance(seconds(10));
    REQUIRE(rig.ask("p") == "W#");
    CHECK(rig.dec_degrees() == Catch::Approx(40.0 - 600.0 * 10.0 / 3600.0).margin(1e-2));
    rig.ask(std::string("P\x03\x11\x06\0\0\0\0", 8));
    const double stopped = rig.dec_degrees();
    rig.advance(seconds(10));
    CHECK(rig.dec_degrees() == Catch::Approx(stopped).margin(1e-6));

    // An RA variable-rate move replaces tracking: the handset's mode reads 0 until a T write.
    rig.ask(std::string("P\x03\x10\x07\0\x04\0\0", 8));
    CHECK(rig.ask("t") == std::string(1, '\0') + "#");
}

TEST_CASE("FakeSynScanHandset ConformU mode: a fixed-rate move runs its axis at its sidereal multiple",
          "[synscan][fake][mount-model][unit]") {
    ModelledHandset rig;
    rig.ask("s" + ModelledHandset::pair_of(90.0, 40.0));
    rig.ask(std::string("T") + '\x02');
    constexpr double kSiderealDegPerSec = 360.98564736629 / 86400.0;
    // Fixed rate 3 (8x sidereal) on the Dec motor, positive (code 36).
    REQUIRE(rig.ask(std::string("P\x02\x11\x24\x03\0\0\0", 8)) == "#");
    rig.advance(seconds(10));
    CHECK(rig.dec_degrees() == Catch::Approx(40.0 + 8.0 * kSiderealDegPerSec * 10.0).margin(1e-3));
    REQUIRE(rig.ask(std::string("P\x02\x11\x25\0\0\0\0", 8)) == "#");  // rate 0: the stop
    const double stopped = rig.dec_degrees();
    rig.advance(seconds(10));
    CHECK(rig.dec_degrees() == Catch::Approx(stopped).margin(1e-6));
}

TEST_CASE("SynScan Telescope Driver - the optics, settle time, firmware and axis members answer from the driver",
          "[synscan][telescope][unit]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    HandsetRig rig(rig_options([](HandsetRigOptions& o) { o.connect = false; }));
    auto& d = *rig.driver;
    CHECK_FALSE(d.get_device_firmware().has_value());  // nothing read before a connect
    require_alpaca_error([&] { d.set_aperture_diameter(-0.1); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_focal_length(-0.1); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_slew_settle_time(-1); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)d.get_can_move_axis(3); }, AlpacaError::InvalidValue);
    d.set_connected(true);
    REQUIRE(d.get_device_firmware().has_value());
    CHECK(*d.get_device_firmware() == "4.42.0");  // the V reply 042A00, as decimal fields
    d.set_aperture_diameter(0.2);
    CHECK(d.get_aperture_area() == Catch::Approx(std::numbers::pi * 0.01));
    d.set_aperture_diameter(0.0);
    CHECK(d.get_aperture_area() == 0.0);
    CHECK_FALSE(d.get_can_set_pier_side());
    d.set_slew_settle_time(3);
    CHECK(d.get_slew_settle_time() == 3);
    CHECK_FALSE(d.get_can_move_axis(2));
    const auto ranges = d.get_axis_rate_ranges(0);
    REQUIRE(ranges.size() == 1);
    CHECK(ranges[0] == d.get_axis_rate_range(0));
    CHECK(ranges[0].second > 0.0);
}

TEST_CASE("SynScan Telescope Driver - a focal length of zero is accepted", "[synscan][telescope][unit]") {
    HandsetRig rig(rig_options([](HandsetRigOptions& o) { o.connect = false; }));
    REQUIRE_NOTHROW(rig.driver->set_focal_length(0.0));
    rig.driver->set_connected(true);
    CHECK(rig.driver->get_focal_length() == 0.0);
}

TEST_CASE("SynScan Telescope Driver - DestinationSideOfPier follows the hour angle at a known site",
          "[synscan][telescope][unit]") {
    HandsetRig rig(rig_options([](HandsetRigOptions& o) {
        o.latitude = 40.0;
        o.longitude = 10.0;
    }));
    const auto wall = std::chrono::system_clock::time_point(std::chrono::seconds(1'800'000'000));
    alpacacore::vendor::synscan::set_sidereal_wall_clock_for_testing(*rig.driver, [wall] { return wall; });
    const double lst = rig.driver->get_sidereal_time();
    const auto wrap = [](double hours) { return hours - 24.0 * std::floor(hours / 24.0); };
    CHECK(rig.driver->get_destination_side_of_pier(wrap(lst - 3.0), 10.0) == 0);  // hour angle +3 h: east
    CHECK(rig.driver->get_destination_side_of_pier(wrap(lst + 3.0), 10.0) == 1);  // hour angle -3 h: west
    // An hour either side: an LST off by more than an hour flips one of them.
    CHECK(rig.driver->get_destination_side_of_pier(wrap(lst - 1.0), 10.0) == 0);
    CHECK(rig.driver->get_destination_side_of_pier(wrap(lst + 1.0), 10.0) == 1);
}

TEST_CASE("SynScan Telescope Driver - the name carries the model the handset reports", "[synscan][telescope][unit]") {
    const std::vector<std::pair<int, std::string>> models = {
        {0, "EQ6 Pro"},   {1, "HEQ5 Pro"},   {2, "EQ5"},        {3, "EQ3"},       {4, "EQ8"},
        {5, "AZ-EQ6"},    {6, "AZ-EQ5"},     {56, "HEQ5 Pro"},  {127, ""},        {128, "AZ GOTO"},
        {143, "AZ GOTO"}, {144, "DOB GOTO"}, {159, "DOB GOTO"}, {160, "AllView"}, {200, ""}};
    for (const auto& [model, name] : models) {
        INFO(model);
        HandsetRig rig(rig_options([&](HandsetRigOptions& o) { o.model = model; }));
        CHECK(rig.driver->get_name() == (name.empty() ? "Sky-Watcher Telescope" : "Sky-Watcher " + name));
    }
}

TEST_CASE("SynScan Telescope Driver - a reconnect to a handset that ignores the model query drops the old name",
          "[synscan][telescope][unit]") {
    std::atomic<bool> mute_model{false};
    HandsetRig rig(rig_options([&](HandsetRigOptions& o) {
        o.model = 5;
        o.unanswered = [&mute_model](const std::string& c) { return mute_model.load() && c == "m"; };
    }));
    auto& d = *rig.driver;
    REQUIRE(d.get_name() == "Sky-Watcher AZ-EQ6");
    d.set_connected(false);
    mute_model.store(true);
    d.set_connected(true);
    CHECK(d.get_name() == "Sky-Watcher Telescope");
}

TEST_CASE("SynScan Telescope Driver - a longitude with no latitude is not written to the handset at connect",
          "[synscan][telescope][unit]") {
    HandsetRig rig(rig_options([](HandsetRigOptions& o) {
        o.connect = false;
        o.longitude = -100.0;
    }));
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    CHECK(rig.handset.command_count('W') == 0);
}

TEST_CASE("SynScan Telescope Driver - a latitude with no longitude is not written to the handset at connect",
          "[synscan][telescope][unit]") {
    HandsetRig rig(rig_options([](HandsetRigOptions& o) {
        o.connect = false;
        o.latitude = 40.0;
    }));
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    CHECK(rig.driver->get_connected());
    CHECK(rig.handset.command_count('W') == 0);
}

TEST_CASE(
    "SynScan Telescope Driver - a configured site written at connect is served when the handset's site read fails",
    "[synscan][telescope][unit]") {
    HandsetRig rig(rig_options([](HandsetRigOptions& o) {
        o.connect = false;
        o.latitude = -33.5;
        o.longitude = 151.25;
    }));
    rig.handset.no_location.store(true);  // the `w` after the `W` goes unanswered
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    REQUIRE(rig.handset.command_count('W') == 1);
    CHECK(rig.driver->get_site_latitude() == -33.5);
    CHECK(rig.driver->get_site_longitude() == 151.25);
}

// #2858: only a read goes out as an exchange; a motion command a handset leaves unanswered is sent blind and does not
// wait out the response timeout.
TEST_CASE("SynScan Telescope Driver - CommandBlind of a motion command does not wait for a reply",
          "[synscan][telescope][unit]") {
    auto stops = std::make_shared<std::atomic<int>>(0);
    HandsetRig rig(rig_options([stops](HandsetRigOptions& o) {
        o.unanswered = [stops](const std::string& c) { return c == "M" && (stops->fetch_add(1), true); };
    }));
    auto& d = *rig.driver;
    d.set_allow_raw_motion_commands(true);
    CHECK_NOTHROW(d.command_blind("M", true));
    CHECK(stops->load() == 1);
}

TEST_CASE("SynScan Telescope Driver - a reconnect keeps a client site elevation or restores the configured one",
          "[synscan][telescope][unit]") {
    {
        HandsetRig rig;  // no configured elevation
        auto& d = *rig.driver;
        d.set_site_elevation(42.0);
        d.set_connected(false);
        d.set_connected(true);
        ALPACA_REQUIRE_APPROX(d.get_site_elevation(), 42.0);
    }
    HandsetRig rig(rig_options([](HandsetRigOptions& o) { o.elevation = 225.0; }));
    auto& d = *rig.driver;
    d.set_site_elevation(42.0);
    d.set_connected(false);
    d.set_connected(true);
    ALPACA_REQUIRE_APPROX(d.get_site_elevation(), 225.0);
}

TEST_CASE("SynScan Telescope Driver - a connect starts with no session state left from the last one",
          "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    CHECK_FALSE(d.get_at_home());
    SECTION("a pulse the last session left armed") {
        d.pulse_guide(2, 60000);
        REQUIRE(d.get_is_pulse_guiding());
        rig.server->reset_connections();
        alpacacore::vendor::synscan::poll_status_now_for_testing(d);
        REQUIRE_FALSE(d.get_connected());
        alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); });
        REQUIRE(d.get_connected());
        CHECK_FALSE(d.get_is_pulse_guiding());
    }
    SECTION("a slew the last session started") {
        rig.handset.goto_never_ends.store(true);
        d.slew_to_coordinates_async(2.0, 46.0);
        REQUIRE(
            alpacacore::test::wait_until([&] { return rig.handset.goto_count.load() == 1; }, std::chrono::seconds(5)));
        d.set_connected(false);
        rig.handset.goto_never_ends.store(false);
        rig.handset.goto_seen.store(false);  // the handset's own GOTO is over; only the driver's state is left
        d.set_connected(true);
        CHECK_FALSE(d.get_slewing());
    }
    SECTION("the firmware string of the last session") {
        REQUIRE(d.get_device_firmware().has_value());
        d.set_connected(false);
        CHECK_FALSE(d.get_device_firmware().has_value());
    }
}

TEST_CASE("SynScan Telescope Driver - the status poll runs after a disconnect and a reconnect",
          "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    d.set_connected(false);
    d.set_connected(true);
    const int before = rig.handset.requests.load();
    alpacacore::vendor::synscan::poll_status_now_for_testing(d);
    CHECK(rig.handset.requests.load() > before);  // a poll still marked as closing would send nothing
    CHECK(d.get_link_fault().empty());
}

TEST_CASE("SynScan Telescope Driver - SideOfPier maps a west pointing state and refuses an unread one",
          "[synscan][telescope][unit]") {
    {
        HandsetRig rig(rig_options([](HandsetRigOptions& o) { o.connect = false; }));
        rig.handset.pointing_state.store('W');
        rig.driver->set_connected(true);
        CHECK(rig.driver->get_side_of_pier() == 0);  // pointing west: the OTA is east of the pier
    }
    HandsetRig rig(
        rig_options([](HandsetRigOptions& o) { o.unanswered = [](const std::string& c) { return c == "p"; }; }));
    alpacacore::test::require_alpaca_error([&] { (void)rig.driver->get_side_of_pier(); },
                                           alpacacore::AlpacaError::DriverException);
}

TEST_CASE(
    "SynScan Telescope Driver - SlewToTargetAsync and SyncToTarget use the target, an RA just short of 24 h "
    "encodes as 0",
    "[synscan][telescope][unit]") {
    HandsetRig rig(rig_options(
        [](HandsetRigOptions& o) { o.position = "FFFFF000,20000000#"; }));  // RA just short of 24 h, Dec +45
    auto& d = *rig.driver;
    d.set_target_right_ascension(23.99999999);
    d.set_target_declination(45.0);
    d.sync_to_target();
    const auto commands = rig.handset.command_snapshot();
    REQUIRE_FALSE(commands.empty());
    CHECK(commands.back() == "s00000000,20000000");  // 23.99999999 h rounds to the full circle, which is 0
    CHECK(d.get_right_ascension() == 23.99999999);

    rig.handset.goto_never_ends.store(true);
    d.set_target_right_ascension(0.5);
    d.set_target_declination(40.0);
    REQUIRE_NOTHROW(d.slew_to_target_async());
    CHECK(d.get_slewing());  // the body's GOTO never ends; the rig's disconnect cancels it
}

TEST_CASE("SynScan Telescope Driver - SlewToTargetAsync sends the target Dec", "[synscan][telescope][unit]") {
    HandsetRig rig;
    rig.handset.goto_never_ends.store(true);
    rig.driver->set_target_right_ascension(0.5);
    rig.driver->set_target_declination(40.0);
    REQUIRE_NOTHROW(rig.driver->slew_to_target_async());
    REQUIRE(alpacacore::test::wait_until([&] { return rig.handset.goto_count.load() == 1; }, std::chrono::seconds(5)));
    const auto gotos = rig.handset.goto_snapshot();
    REQUIRE(gotos.size() == 1);
    REQUIRE(gotos[0].size() == 18);  // "r" RA "," Dec, 8 hex digits each
    const auto ra = static_cast<double>(std::stoul(gotos[0].substr(1, 8), nullptr, 16)) * 24.0 / 4294967296.0;
    const auto dec = static_cast<double>(std::stoul(gotos[0].substr(10, 8), nullptr, 16)) * 360.0 / 4294967296.0;
    CHECK(ra == Catch::Approx(0.5).margin(0.001));
    CHECK(dec == Catch::Approx(40.0).margin(0.001));
}

TEST_CASE("SynScan Telescope Driver - SyncToCoordinates sets the target and serves the synced position",
          "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    const double ra = d.get_right_ascension() + 0.1;  // within the Sync bound of where the mount reads
    const double dec = d.get_declination() + 1.0;
    REQUIRE_NOTHROW(d.sync_to_coordinates(ra, dec));
    CHECK(d.get_target_right_ascension() == ra);
    CHECK(d.get_target_declination() == dec);
    // A poll that sampled the handset after the Sync still reads where the handset says; for the next 10 s the driver
    // serves the synced position instead.
    alpacacore::vendor::synscan::poll_status_now_for_testing(d);
    CHECK(d.get_right_ascension() == ra);
    CHECK(d.get_declination() == dec);
}

TEST_CASE("SynScan Telescope Driver - the deferred factory refuses an empty resolver", "[synscan][telescope][unit]") {
    alpacacore::test::require_alpaca_error(
        [] {
            (void)alpacacore::vendor::synscan::create_synscan_telescope_deferred(
                0, alpacacore::util::ConnectionResolver<alpacacore::vendor::synscan::ConnectionInfo>{});
        },
        alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("SynScan Telescope Driver - an unread site is read again when Tracking or a site write needs it",
          "[synscan][telescope][unit]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    HandsetRig rig(rig_options([](HandsetRigOptions& o) { o.connect = false; }));
    rig.handset.no_location.store(true);
    auto& d = *rig.driver;
    d.set_connected(true);                                                          // the connect's `w` goes unanswered
    rig.clock.advance(std::chrono::seconds(3));                                     // past the site retry delay
    require_alpaca_error([&] { d.set_tracking(true); }, AlpacaError::ValueNotSet);  // the retry is unanswered too
    rig.handset.no_location.store(false);
    rig.clock.advance(std::chrono::seconds(3));
    d.set_tracking(true);  // the retry reads the handset's 0/0 site, so equatorial tracking goes on
    CHECK(rig.handset.tracking_mode.load() == 2);
    CHECK(d.get_site_latitude() == 0.0);
}

TEST_CASE("SynScan Telescope Driver - a site write with no site known reads the other coordinate from the handset",
          "[synscan][telescope][unit]") {
    HandsetRig rig(rig_options([](HandsetRigOptions& o) { o.connect = false; }));
    rig.handset.no_location.store(true);
    rig.driver->set_connected(true);
    rig.handset.no_location.store(false);
    rig.driver->set_site_latitude(-33.5);  // reads `w` for the longitude, then writes both
    CHECK(rig.handset.command_count('W') == 1);
    CHECK(rig.driver->get_site_latitude() == -33.5);
    CHECK(rig.driver->get_site_longitude() == 0.0);
}

// The cached getters come from the argument, so only the bytes on the wire show what was sent.
TEST_CASE("SynScan Telescope Driver - a site write sends the written coordinate and keeps the other",
          "[synscan][telescope][unit]") {
    HandsetRig rig;  // the handset's own site is 0/0, which the first write keeps
    const auto last_w = [&] {
        const auto commands = rig.handset.command_snapshot();
        const auto it = std::find_if(commands.rbegin(), commands.rend(),
                                     [](const std::string& c) { return !c.empty() && c[0] == 'W'; });
        REQUIRE(it != commands.rend());
        return *it;
    };
    rig.driver->set_site_latitude(-33.5);
    CHECK(last_w() == std::string{'W', 33, 30, 0, 1, 0, 0, 0, 0});
    rig.driver->set_site_longitude(-70.5);
    CHECK(last_w() == std::string{'W', 33, 30, 0, 1, 70, 30, 0, 1});
}

TEST_CASE("SynScan Telescope Driver - a refused pulse timer whose stop fails leaves the axis reading as moving",
          "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    alpacacore::vendor::synscan::set_pulse_spawn_for_testing(d, [](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again), "no thread");
    });
    SendFault fault([](const std::string& c) { return c == variable_rate(17, 6, 0); });  // the Dec stop
    CHECK_THROWS(d.pulse_guide(0, 200));  // North: Dec; the refusal goes to the caller
    CHECK(d.get_slewing());               // the stop never went out: the axis may still be moving
}

// #3921: a guide pulse whose stop failed may run on at the guide rate, so the axis gets the 60 s limit of a MoveAxis.
// Slewing raises nothing for a pulse: it reads true until the limit has stopped the axis.
TEST_CASE("SynScan Telescope Driver - a pulse whose stop failed is stopped by the time limit",
          "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    std::atomic<int> failures{0};
    SendFault fault([&](const std::string& c) {
        const bool stop = c[0] == 'M' || (c[0] == 'P' && c[4] == 0 && c[5] == 0);
        return stop && failures.fetch_sub(1) > 0;
    });
    const auto dec_stops = [&] {
        const auto wire = rig.handset.command_snapshot();
        return std::count(wire.begin(), wire.end(), variable_rate(17, 6, 0));
    };
    const auto step_until = [&](const std::function<bool()>& done) {
        return alpacacore::test::advance_verify_until(rig.clock, done, std::chrono::seconds(70));
    };
    const auto no_thread = [](const std::function<void()>&) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again), "no thread");
    };
    // A step of the clock is lost to a body that does not wait on it yet, so each body parks before the first step.
    std::atomic<std::thread::id> pulse_body;
    std::atomic<std::thread::id> cap_body;
    const auto record = [](std::atomic<std::thread::id>& id) {
        return [&id](std::function<void()> body) {
            std::thread thread(std::move(body));
            id = thread.get_id();
            return thread;
        };
    };
    const auto parked = [&](const std::atomic<std::thread::id>& id) {
        return alpacacore::test::wait_until([&] { return id.load() != std::thread::id(); }) &&
               rig.clock.wait_for_waiter_thread(id, std::chrono::seconds(5));
    };
    alpacacore::vendor::synscan::set_pulse_spawn_for_testing(d, record(pulse_body));
    alpacacore::vendor::synscan::set_move_axis_cap_spawn_for_testing(d, record(cap_body));
    alpacacore::test::wait_for_a_parked_waiter(rig.clock);  // the status poll
    bool capped = true;
    bool aborted = false;
    SECTION("the stop after a refused timer start") {
        failures = 1;
        alpacacore::vendor::synscan::set_pulse_spawn_for_testing(d, no_thread);
        CHECK_THROWS(d.pulse_guide(0, 200));  // North: Dec
        CHECK(d.get_slewing());
    }
    SECTION("the stop at the end of the pulse") {
        failures = 3;
        d.pulse_guide(0, 200);
        REQUIRE(parked(pulse_body));
        CHECK(step_until([&] { return d.get_slewing(); }));
    }
    SECTION("the stop at the end of the pulse, and the time limit cannot start: the stop goes out at once") {
        failures = 3;
        alpacacore::vendor::synscan::set_move_axis_cap_spawn_for_testing(d, no_thread);
        d.pulse_guide(0, 200);
        REQUIRE(parked(pulse_body));
        CHECK(step_until([&] { return failures.load() < 0; }));
        capped = false;
        CHECK(alpacacore::test::wait_until([&] { return !d.get_slewing(); }));
    }
    SECTION("the stop of a pulse that an AbortSlew cut short, whose own stops fail") {
        failures = 4;
        d.pulse_guide(0, 5000);
        CHECK_THROWS(d.abort_slew());
        aborted = true;
    }
    if (capped) CHECK(parked(cap_body));
    CHECK(step_until([&] { return dec_stops() > 0; }));
    if (!aborted) {  // else Slewing raises that AbortSlew's error
        CHECK(step_until([&] { return !d.get_slewing(); }));
    }
}

TEST_CASE("SynScan Telescope Driver - a cancelled pulse whose stop lands logs no failure",
          "[synscan][telescope][unit]") {
    SynScanLogLines log;
    HandsetRig rig;
    rig.driver->pulse_guide(2, 2000);  // East, RA
    rig.driver->move_axis(0, 0.0);     // cancels the pulse; its blind stop lands
    CHECK(log.count("PulseGuide stop after a cancelled pulse failed") == 0);
}

TEST_CASE("SynScan Telescope Driver - a Dec pulse whose end stop fails is tried three times and ends its window",
          "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    d.set_tracking(true);
    REQUIRE(d.get_tracking());
    std::atomic<int> stops{0};
    std::atomic<bool> failing{true};
    SendFault fault([&](const std::string& c) {
        if (c != variable_rate(17, 6, 0)) return false;  // the Dec stop
        ++stops;
        return failing.load();
    });
    const alpacacore::test::MotionWorker cap;
    alpacacore::vendor::synscan::set_move_axis_cap_spawn_for_testing(d, cap.spawn());
    d.pulse_guide(0, 2000);  // North: Dec
    // Small steps: the stop gives up well inside the pulse's 1 s completion window, which the failure must end.
    for (int i = 0; i < 4000 && !d.get_slewing(); ++i) {
        rig.clock.wait_for_waiters(1, std::chrono::milliseconds(100));
        rig.clock.advance(std::chrono::milliseconds(5));
        rig.clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
    REQUIRE(d.get_slewing());
    CHECK(stops.load() == 3);
    CHECK(d.get_tracking());  // no RA restore is owed for a Dec pulse
    CHECK(pulse_error(d).starts_with("PulseGuide on axis 1 could not be stopped after 3 attempts"));  // #4328
    failing = false;
    REQUIRE(cap.parked(rig.clock));
    CHECK(
        alpacacore::test::advance_verify_until(rig.clock, [&] { return !d.get_slewing(); }, std::chrono::seconds(70)));
    CHECK(stops.load() > 3);  // the time limit sent its own stop, which landed
    CHECK(d.get_tracking());
}

// #4328: a pulse whose stop failed keeps its error for IsPulseGuiding, and its axis has the time limit of a MoveAxis.
TEST_CASE("SynScan Telescope Driver - an RA pulse whose end gets no answer raises its error and leaves Tracking honest",
          "[synscan][telescope][unit]") {
    FailedPulseRig f;
    auto& d = *f.rig.driver;
    auto& handset = f.rig.handset;
    bool answers_again = true;
    SECTION("the handset never took the tracking command") {
        handset.reject_tracking = true;
        f.fail_pulse(2);                           // East
        CHECK(handset.tracking_mode.load() == 0);  // RA still runs at the pulse rate
    }
    SECTION("only the answers were lost, and RA tracks") {
        handset.lose_tracking_answer = true;
        f.fail_pulse(2);
        CHECK(handset.tracking_mode.load() == 2);
    }
    SECTION("the handset does not answer the time limit either") {
        handset.reject_tracking = true;
        f.fail_pulse(2);
        answers_again = false;
    }
    CHECK(pulse_error(d).starts_with("PulseGuide on axis 0 could not be stopped after 3 attempts"));
    CHECK_FALSE(d.get_tracking());  // no answer says that RA tracks
    if (answers_again) {
        handset.reject_tracking = false;
        handset.lose_tracking_answer = false;
    }
    CHECK(f.step_until([&] { return !d.get_slewing(); }));
    CHECK(f.stops(0) == 1);  // the time limit stops RA, then restores the drive
    CHECK(d.get_tracking() == answers_again);
    CHECK(handset.tracking_mode.load() == (answers_again ? 2 : 0));
    CHECK_FALSE(pulse_error(d).empty());  // why the axis ran on is still there for a client that polls late
}

TEST_CASE("SynScan Telescope Driver - a Tracking write after a failed RA pulse", "[synscan][telescope][unit]") {
    FailedPulseRig f;
    auto& d = *f.rig.driver;
    f.rig.handset.reject_tracking = true;
    f.fail_pulse(3);  // West
    f.rig.handset.reject_tracking = false;
    SECTION("Tracking on ends the pulse's motion, and the time limit does not stop RA") {
        d.set_tracking(true);
        CHECK_FALSE(d.get_slewing());
        CHECK(d.get_tracking());
        alpacacore::test::advance_verify_for(f.rig.clock, std::chrono::seconds(70));
        CHECK(f.stops(0) == 0);
        CHECK(d.get_tracking());
    }
    SECTION("Tracking off leaves RA to the time limit") {
        d.set_tracking(false);
        CHECK(d.get_slewing());
        CHECK(f.step_until([&] { return !d.get_slewing(); }));
        CHECK(f.stops(0) == 1);
        CHECK_FALSE(d.get_tracking());
    }
    CHECK_FALSE(pulse_error(d).empty());
}

// #4328: a Tracking write that waits behind the last try of the pulse end is answered. RA then tracks for the client,
// so the time limit must not stop it.
TEST_CASE("SynScan Telescope Driver - a Tracking write right after the last try of a failed RA pulse keeps RA",
          "[synscan][telescope][unit]") {
    FailedPulseRig f;
    auto& d = *f.rig.driver;
    f.rig.handset.reject_tracking = true;
    const int writes = f.rig.handset.command_count('T');
    d.pulse_guide(3, 100);  // West
    REQUIRE(f.pulse.parked(f.rig.clock));
    REQUIRE(f.step_until([&] { return f.rig.handset.command_count('T') >= writes + 3; }));
    f.rig.handset.reject_tracking = false;
    d.set_tracking(true);
    alpacacore::test::advance_verify_for(f.rig.clock, std::chrono::seconds(70));
    CHECK_FALSE(d.get_slewing());
    CHECK(f.stops(0) == 0);
    CHECK(d.get_tracking());
    CHECK_FALSE(pulse_error(d).empty());  // the three tries did fail
}

// An Alt-Az mount ends the pulse with rate 0 and then its `T`: the `T` alone does not end the motion.
TEST_CASE("SynScan Telescope Driver - Tracking on leaves a failed azimuth pulse to the time limit on an Alt-Az mount",
          "[synscan][telescope][unit]") {
    FailedPulseRig f(rig_options([](HandsetRigOptions& o) {
        o.model = 5;  // AZ-EQ6
        o.alignment = alpacacore::vendor::synscan::SynScanAlignmentSetting::AltAz;
    }));
    auto& d = *f.rig.driver;
    f.failing_stops = 3;
    f.fail_pulse(2);  // East
    d.set_tracking(true);
    CHECK(d.get_slewing());
    CHECK(f.step_until([&] { return !d.get_slewing(); }));
    CHECK(f.stops(0) == 1);
    CHECK(d.get_tracking());
}

TEST_CASE("SynScan Telescope Driver - the next PulseGuide on the axis ends the error of a failed pulse",
          "[synscan][telescope][unit]") {
    FailedPulseRig f;
    auto& d = *f.rig.driver;
    f.failing_stops = 3;
    f.fail_pulse(0);  // North: Dec
    // Refused while the axis may still move, which leaves the error.
    CHECK(alpacacore::test::error_code_of([&] { d.pulse_guide(0, 100); }) == alpacacore::AlpacaError::InvalidOperation);
    // Neither stop is a pulse command, so the error stays for the client that polls after it.
    SECTION("after MoveAxis(axis, 0)") { d.move_axis(1, 0.0); }
    SECTION("after the time limit") {}
    CHECK(f.step_until([&] { return !d.get_slewing(); }));
    CHECK_FALSE(pulse_error(d).empty());
    d.pulse_guide(0, 100);
    CHECK(pulse_error(d).empty());
    CHECK(d.get_is_pulse_guiding());
    CHECK(f.step_until([&] { return !d.get_is_pulse_guiding(); }));
}

TEST_CASE("SynScan Telescope Driver - a pulse on the other axis runs and keeps the error of a failed pulse",
          "[synscan][telescope][unit]") {
    FailedPulseRig f;
    auto& d = *f.rig.driver;
    f.failing_stops = 3;
    f.fail_pulse(0);        // North: Dec
    d.pulse_guide(2, 100);  // East: RA
    CHECK(pulse_error(d).starts_with("PulseGuide on axis 1 could not be stopped"));
    CHECK(f.step_until([&] { return f.rig.handset.command_count('T') == 2; }));  // its own end restored the drive
    CHECK(pulse_error(d).starts_with("PulseGuide on axis 1 could not be stopped"));
}

TEST_CASE("SynScan Telescope Driver - an AbortSlew ends the error of a failed pulse once its stops went out",
          "[synscan][telescope][unit]") {
    FailedPulseRig f;
    auto& d = *f.rig.driver;
    f.failing_stops = 3;
    f.fail_pulse(0);  // North: Dec
    {
        SendFault refused([](const std::string& c) { return c == "M" || c == variable_rate(17, 6, 0); });
        CHECK_THROWS(d.abort_slew());
    }
    CHECK_FALSE(pulse_error(d).empty());
    d.abort_slew();
    CHECK(pulse_error(d).empty());
    CHECK_FALSE(d.get_is_pulse_guiding());
}

TEST_CASE("SynScan Telescope Driver - a reconnect ends the error of a failed pulse", "[synscan][telescope][unit]") {
    FailedPulseRig f;
    auto& d = *f.rig.driver;
    f.failing_stops = 3;
    f.fail_pulse(0);  // North: Dec
    d.set_connected(false);
    d.set_connected(true);
    CHECK(pulse_error(d).empty());
    CHECK_FALSE(d.get_is_pulse_guiding());
}

TEST_CASE("SynScan Telescope Driver - a pulse that the client ends between two tries of its stop keeps no error",
          "[synscan][telescope][unit]") {
    FailedPulseRig f;
    auto& d = *f.rig.driver;
    f.failing_stops = 1;
    d.pulse_guide(0, 100);  // North: Dec
    REQUIRE(f.pulse.parked(f.rig.clock));
    f.rig.clock.advance(std::chrono::milliseconds(100));
    REQUIRE(alpacacore::test::wait_until([&] { return f.failing_stops.load() == 0; }));
    d.move_axis(1, 0.0);  // its own stop lands and answers the client
    CHECK(pulse_error(d).empty());
    CHECK_FALSE(d.get_is_pulse_guiding());
}

TEST_CASE(
    "SynScan Telescope Driver - an RA pulse on an AZ-EQ mount of unknown geometry runs the guide rate, then "
    "stops and restores tracking",
    "[synscan][telescope][unit]") {
    HandsetRig rig(rig_options([](HandsetRigOptions& o) { o.model = 5; }));  // AZ-EQ6, alignment not configured
    auto& d = *rig.driver;
    rig.handset.tracking_mode.store(1);
    rig.handset.log_status_reads.store(false);
    d.pulse_guide(3, 100);  // West
    const auto start = rig.handset.command_snapshot();
    REQUIRE_FALSE(start.empty());
    CHECK(start.back() == variable_rate(16, 6, 30));  // 7.5"/s, the guide rate itself: no sidereal base
    REQUIRE(rig.clock.drain_until([&] { return rig.handset.command_count('T') >= 1; }, std::chrono::milliseconds(10),
                                  std::chrono::seconds(10)));
    const auto end = rig.handset.command_snapshot();
    const std::vector<std::string> after(end.begin() + static_cast<std::ptrdiff_t>(start.size()), end.end());
    REQUIRE_FALSE(after.empty());
    CHECK(after.front() == variable_rate(16, 6, 0));  // the stop first
    CHECK(after.back() == std::string{'T', 1});       // then the mode the pulse found
}

TEST_CASE("SynScan Telescope Driver - a Dec pulse on a mount pointing west runs the other way",
          "[synscan][telescope][unit]") {
    HandsetRig rig;
    rig.handset.pointing_state.store('W');
    rig.driver->pulse_guide(0, 100);  // North
    const auto commands = rig.handset.command_snapshot();
    REQUIRE_FALSE(commands.empty());
    CHECK(commands.back() == variable_rate(17, 7, 30));  // north is the negative motor direction west of the meridian
}

TEST_CASE("SynScan Telescope Driver - a Dec pulse runs at the Dec guide rate and not the RA one",
          "[synscan][telescope][unit]") {
    HandsetRig rig;
    rig.driver->set_guide_rate({0.001, 0.002});  // RA 3.6"/s, Dec 7.2"/s
    rig.driver->pulse_guide(0, 100);             // North
    const auto commands = rig.handset.command_snapshot();
    REQUIRE_FALSE(commands.empty());
    CHECK(commands.back() == variable_rate(17, 6, 29));  // 7.2"/s in quarter arcseconds
}

TEST_CASE("SynScan Telescope Driver - MoveAxis does not put the mount at home", "[synscan][telescope][unit]") {
    HandsetRig rig;
    rig.driver->move_axis(0, 0.5);
    CHECK_FALSE(rig.driver->get_at_home());
}

TEST_CASE("SynScan Telescope Driver - a MoveAxis start that fails to send leaves Tracking on",
          "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    {
        SendFault fault([](const std::string& c) { return !c.empty() && c[0] == 'P'; });
        CHECK_THROWS(d.move_axis(1, 1.0));
    }
    CHECK(d.get_tracking());  // no stop of RA was owed, so no restore is missing
}

TEST_CASE("SynScan Telescope Driver - AbortSlew reports the first stop that failed", "[synscan][telescope][unit]") {
    HandsetRig rig;
    // The cancel's send loses the link, so the axis stops after it fail with another reason (not connected).
    SendFault fault([](const std::string& c) { return c == "M"; }, EPIPE);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->abort_slew(); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message == "AbortSlew stop failed: SynScan network link lost (write): Broken pipe");
}

TEST_CASE("SynScan Telescope Driver - a successful AbortSlew resend logs no failure", "[synscan][telescope][unit]") {
    SynScanLogLines log;
    HandsetRig rig;
    auto& d = *rig.driver;
    rig.handset.goto_never_ends.store(true);
    rig.handset.ignore_cancels.store(1);  // the first M is answered but the GOTO runs on: the stop is resent
    d.slew_to_coordinates_async(2.0, 46.0);
    REQUIRE(alpacacore::test::wait_until([&] { return rig.handset.goto_count.load() == 1; }, std::chrono::seconds(5)));
    alpacacore::test::abort_slew_stepping(rig.clock, d);  // the resend is on the slew slot since #3202
    CHECK(rig.handset.command_count('M') == 2);
    CHECK(log.count("AbortSlew resend failed") == 0);
}

TEST_CASE("SynScan Telescope Driver - an AbortSlew resend that loses the link ends the abort at once",
          "[synscan][telescope][unit]") {
    SynScanLogLines log;
    HandsetRig rig;
    auto& d = *rig.driver;
    rig.handset.goto_never_ends.store(true);
    rig.handset.ignore_cancels.store(1);
    d.slew_to_coordinates_async(2.0, 46.0);
    REQUIRE(alpacacore::test::wait_until([&] { return rig.handset.goto_count.load() == 1; }, std::chrono::seconds(5)));
    std::atomic<int> cancels{0};
    SendFault lost([&](const std::string& c) { return c == "M" && cancels.fetch_add(1) == 1; }, EPIPE);  // the resend
    std::atomic<bool> done{false};
    std::atomic<int> code{-1};
    std::thread abort([&] {
        code = alpacacore::test::worker_code_of([&] {
            d.abort_slew();  // returns before the verify (#3202); the resend's failure surfaces through Slewing
            while (d.get_slewing()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        });
        done = true;
    });
    rig.clock.drain_until([&] { return done.load(); }, std::chrono::milliseconds(50), std::chrono::seconds(30));
    abort.join();
    CHECK(code.load() == alpacacore::AlpacaError::NotConnected);
    CHECK(log.count("AbortSlew resend failed") == 1);  // the slot logs the resend that failed (#3202), once
}

TEST_CASE("SynScan Telescope Driver - an AbortSlew resend that fails to send is logged and the next resend verifies",
          "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    rig.handset.goto_never_ends.store(true);
    rig.handset.ignore_cancels.store(1);  // the first M is answered but the GOTO runs on: the round is unverified
    d.slew_to_coordinates_async(2.0, 46.0);
    REQUIRE(alpacacore::test::wait_until([&] { return rig.handset.goto_count.load() == 1; }, std::chrono::seconds(5)));
    std::atomic<int> cancels{0};
    SendFault fault([&](const std::string& c) { return c == "M" && cancels.fetch_add(1) == 1; });  // the first resend
    std::atomic<bool> done{false};
    std::atomic<int> code{-1};
    std::thread abort([&] {
        code = alpacacore::test::worker_code_of([&] { d.abort_slew(); });
        done = true;
    });
    rig.clock.drain_until([&] { return done.load(); }, std::chrono::milliseconds(50), std::chrono::seconds(30));
    abort.join();
    // AbortSlew returned once its stops were sent; the slew slot verifies them (#3202).
    rig.clock.drain_until([&] { return !d.get_slewing(); }, std::chrono::milliseconds(50), std::chrono::seconds(30));
    CHECK(code.load() == 0);                     // the second resend landed and the stop verified
    CHECK(cancels.load() == 3);                  // the stop, the resend that failed to send, the one that landed
    CHECK(rig.handset.command_count('M') == 2);  // only two reached the handset
    CHECK_FALSE(d.get_slewing());
}

TEST_CASE("SynScan Telescope Driver - a refused slew start whose tracking restore fails leaves Tracking false",
          "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    rig.handset.goto_never_ends.store(true);
    d.slew_to_coordinates_async(2.0, 46.0);  // a body in flight, which the second slew displaces
    REQUIRE(alpacacore::test::wait_until([&] { return rig.handset.goto_count.load() == 1; }, std::chrono::seconds(5)));
    alpacacore::vendor::synscan::set_slew_spawn_for_testing(d, [](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again), "no thread");
    });
    rig.handset.reject_tracking.store(true);  // the restore after the stop times out
    std::atomic<bool> done{false};
    std::atomic<int> code{-1};
    std::thread second([&] {
        try {
            d.slew_to_coordinates_async(2.1, 46.0);
            code = 0;
        } catch (...) {
            code = 1;
        }
        done = true;
    });
    rig.clock.drain_until([&] { return done.load(); }, std::chrono::milliseconds(50), std::chrono::seconds(30));
    second.join();
    CHECK(code.load() == 1);  // the refusal reaches the caller
    rig.handset.reject_tracking.store(false);
    CHECK_FALSE(d.get_tracking());  // the RA stop ended tracking and the restore never landed
}

TEST_CASE(
    "SynScan Telescope Driver - a MoveAxis whose time limit cannot start stops the axis and says how the stop "
    "went",
    "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    rig.handset.tracking_mode.store(2);
    alpacacore::vendor::synscan::set_move_axis_cap_spawn_for_testing(d, [](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again), "no thread");
    });
    std::string message;
    SECTION("the stop and the tracking restore land") {
        CHECK(alpacacore::test::error_code_of([&] { d.move_axis(0, 1.0); }, &message) ==
              alpacacore::AlpacaError::DriverException);
        CHECK(message.find("; the axis was stopped") != std::string::npos);
        CHECK(d.get_tracking());                       // the RA stop's restore landed
        CHECK(rig.handset.tracking_mode.load() == 2);  // the cached mode went back, not another one
        CHECK_FALSE(d.get_slewing());
    }
    SECTION("the restore does not land") {
        rig.handset.reject_tracking.store(true);
        CHECK(alpacacore::test::error_code_of([&] { d.move_axis(0, 1.0); }, &message) ==
              alpacacore::AlpacaError::DriverException);
        CHECK(message.find("; the axis was stopped") != std::string::npos);
        rig.handset.reject_tracking.store(false);
        CHECK_FALSE(d.get_tracking());  // the RA motor is stopped under a cached mode until a restore lands
    }
    SECTION("the stop does not go out") {
        SendFault fault([](const std::string& c) { return c == variable_rate(17, 6, 0); });
        CHECK(alpacacore::test::error_code_of([&] { d.move_axis(1, 1.0); }, &message) ==
              alpacacore::AlpacaError::DriverException);
        CHECK(message.find("; the emergency stop failed: ") != std::string::npos);
        CHECK(d.get_slewing());  // the axis may still be moving
    }
}

// #3304: a refused cap start's stop never follows a newer MoveAxis on the wire. The MoveAxis holds initiator_mutex_
// across the cap start and its emergency stop, and the stop goes out only while the move is still the axis's latest,
// so a newer MoveAxis that arrives while the slot refuses lands after the stop and keeps its jog.
TEST_CASE("SynScan Telescope Driver - a refused cap start's stop goes out before a newer MoveAxis, never after it",
          "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    // The scaled rate of the last variable-rate frame (codes 6/7) on RA: 0 is a stop, 2 deg/s is 28800.
    const auto last_ra_rate = [&] {
        const auto commands = rig.handset.command_snapshot();
        for (auto it = commands.rbegin(); it != commands.rend(); ++it) {
            const std::string& c = *it;
            if (c.size() >= 6 && c[0] == 'P' && c[1] == 3 && c[2] == 16 && (c[3] == 6 || c[3] == 7)) {
                return (static_cast<unsigned char>(c[4]) << 8) | static_cast<unsigned char>(c[5]);
            }
        }
        return -1;
    };
    std::thread newer;
    std::atomic<bool> newer_threw{false};
    std::atomic<int> spawns{0};
    alpacacore::vendor::synscan::set_move_axis_cap_spawn_for_testing(d, [&](std::function<void()> body) -> std::thread {
        if (spawns.fetch_add(1) > 0) return std::thread(std::move(body));  // the newer MoveAxis's cap
        newer = std::thread([&] {
            try {
                d.move_axis(0, 2.0);
            } catch (const std::exception&) {
                newer_threw = true;
            }
        });
        // Give the newer MoveAxis the time to reach the wire, were nothing holding it back.
        static_cast<void>(
            alpacacore::test::wait_until([&] { return last_ra_rate() == 28800; }, std::chrono::milliseconds(500)));
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });

    CHECK_THROWS_AS(d.move_axis(0, 1.0), alpacacore::AlpacaException);
    REQUIRE(newer.joinable());
    newer.join();
    CHECK_FALSE(newer_threw.load());
    CHECK(last_ra_rate() == 28800);  // the newer MoveAxis's rate is the last on the wire: no stop followed it
    CHECK(d.get_slewing());
    d.set_connected(false);
}

TEST_CASE(
    "SynScan Telescope Driver - a MoveAxis rate command that fails with no time limit available throws its own "
    "error",
    "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    alpacacore::vendor::synscan::set_move_axis_cap_spawn_for_testing(d, [](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again), "no thread");
    });
    SendFault fault([](const std::string& c) { return c.size() == 8 && c[0] == 'P' && c[1] == 3 && c[2] == 17; });
    std::string message;
    (void)alpacacore::test::error_code_of([&] { d.move_axis(1, 1.0); }, &message);
    CHECK(message == "Failed to send command to mount");  // the rate command's error, not the time limit's
    CHECK(d.get_slewing());                               // its outcome is unknown: the axis reads as moving
}

TEST_CASE("SynScan Telescope Driver - a relink stop resend that fails to send is logged and the next resend verifies",
          "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    rig.drop_link_during_goto();
    rig.handset.ignore_cancels.store(1);  // the relink's first M is answered but the GOTO runs on
    std::atomic<int> cancels{0};
    SendFault fault([&](const std::string& c) { return c == "M" && cancels.fetch_add(1) == 1; });  // the first resend
    alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); });
    CHECK(d.get_connected());    // the second resend landed and the stop verified
    CHECK(cancels.load() == 3);  // the stop, the resend that failed to send, the one that landed
}

TEST_CASE("SynScan Telescope Driver - a relink stop resend that lands is not logged as failed",
          "[synscan][telescope][unit]") {
    std::atomic<int> resend_warnings{0};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message.starts_with("relink stop resend failed"))
                                                     ++resend_warnings;
                                             });
    HandsetRig rig;
    auto& d = *rig.driver;
    rig.drop_link_during_goto();
    rig.handset.ignore_cancels.store(1);  // the relink's first M is answered but the GOTO runs on
    alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); });
    CHECK(d.get_connected());  // the resend landed and the stop verified
    CHECK(resend_warnings.load() == 0);
}

TEST_CASE(
    "SynScan Telescope Driver - a Park on a parking or parked mount sends nothing and AbortSlew is refused "
    "while parked",
    "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    d.park();
    REQUIRE(alpacacore::test::wait_until([&] { return rig.handset.goto_count.load() == 1; }, std::chrono::seconds(5)));
    d.park();  // still parking: harmless, no second GOTO
    REQUIRE(rig.clock.drain_until([&] { return d.get_at_park(); }, std::chrono::milliseconds(50),
                                  std::chrono::seconds(30)));
    d.park();  // parked: harmless too
    CHECK(rig.handset.goto_count.load() == 1);
    alpacacore::test::require_alpaca_error([&] { d.abort_slew(); }, alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(d.get_at_park());
}

TEST_CASE("SynScan Telescope Driver - a Sync whose command fails to send throws and keeps the served position",
          "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    const double ra_before = d.get_right_ascension();
    SendFault fault([](const std::string& c) { return !c.empty() && c[0] == 's'; });
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { d.sync_to_coordinates(ra_before + 0.01, 45.0); }, &message) != 0);
    CHECK(message == "Failed to send command to mount");
    CHECK(d.get_right_ascension() == ra_before);
}

TEST_CASE("SynScan Telescope Driver - a serial connect to a node that is not a tty names the failure",
          "[synscan][telescope][unit]") {
    const auto path =
        std::filesystem::temp_directory_path() / ("alpacacore-synscan-notatty-" + std::to_string(::getpid()));
    std::ofstream(path).put('\0');
    struct Remove {
        std::filesystem::path p;
        ~Remove() {
            std::error_code ec;
            std::filesystem::remove(p, ec);
        }
    } remove{path};
    alpacacore::vendor::synscan::ConnectionInfo conn;
    conn.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    conn.port_path = path.string();
    auto driver =
        alpacacore::vendor::synscan::create_synscan_telescope(0, conn, alpacacore::vendor::synscan::SynScanVersion::V4);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) != 0);
    CHECK(message.rfind("Failed to connect to SynScan mount: ", 0) == 0);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("SynScan Telescope Driver - a relink whose stops cannot be sent fails the Connect and keeps the record",
          "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    rig.drop_link_during_goto();
    std::string message;
    {
        SendFault fault([](const std::string& c) { return c == "M"; });
        // Stepped: a relink whose stop is sent waits on the task clock, so a missed fault fails here instead of
        // hanging.
        CHECK(alpacacore::test::error_code_of(
                  [&] { alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); }); }, &message) != 0);
    }
    CHECK(
        message.find("the stop for the motion running when the last session ended did not take: Failed to send command "
                     "to mount") != std::string::npos);
    CHECK_FALSE(d.get_connected());
    // The record stays: the next Connect sends the stops.
    alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); });
    CHECK(d.get_connected());
    CHECK(rig.handset.command_count('M') >= 1);
}

TEST_CASE("SynScan Telescope Driver - a relink with two failed stops reports the first", "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    rig.drop_link_during_goto();
    std::string message;
    {
        // The cancel's send fails first; the axis stops after it meet the closed link and fail with another reason.
        SendFault fault([](const std::string& c) { return c == "M"; }, EPIPE);
        CHECK(alpacacore::test::error_code_of(
                  [&] { alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); }); }, &message) != 0);
    }
    CHECK(message.find("did not take: SynScan network link lost (write)") != std::string::npos);
    CHECK_FALSE(d.get_connected());
}

TEST_CASE("SynScan Telescope Driver - a relink stops both axes at rate zero in both directions",
          "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    rig.drop_link_during_goto();
    alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); });
    REQUIRE(d.get_connected());
    const auto commands = rig.handset.command_snapshot();
    for (const int dev : {16, 17}) {
        for (const int direction : {36, 37}) {
            INFO("axis device " << dev << " direction " << direction);
            const std::string stop{'P', 2, static_cast<char>(dev), static_cast<char>(direction), 0, 0, 0, 0};
            CHECK(std::count(commands.begin(), commands.end(), stop) >= 1);
        }
    }
}

TEST_CASE("SynScan Telescope Driver - a relink whose stop failed sends no tracking restore",
          "[synscan][telescope][unit]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    rig.drop_link_during_goto();
    {
        SendFault fault([](const std::string& c) { return c == "M"; });
        CHECK_THROWS(alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); }));
    }
    CHECK(rig.handset.command_count('T') == 0);
}

TEST_CASE("SynScan Telescope Driver - a relink with no known tracking mode writes none", "[synscan][telescope][unit]") {
    HandsetRig rig(rig_options([](HandsetRigOptions& o) { o.connect = false; }));
    auto& d = *rig.driver;
    // The handset never answers `t`: no read gives a mode, so none is cached.
    rig.handset.reject_tracking_read.store(true);
    alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); });
    REQUIRE(d.get_connected());
    d.move_axis(1, 1.0);  // a Dec start reads the mode too (#3224), and that read fails
    rig.server->reset_connections();
    alpacacore::vendor::synscan::poll_status_now_for_testing(d);
    REQUIRE_FALSE(d.get_connected());
    alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); });
    REQUIRE(d.get_connected());
    CHECK(rig.handset.command_count('T') == 0);  // T 0 would switch tracking off
}

TEST_CASE("SynScan Telescope Driver - a destructor whose disconnect throws does not throw",
          "[synscan][telescope][unit]") {
    {
        HandsetRig rig(rig_options([](HandsetRigOptions& o) { o.connect = false; }));
        auto driver = std::move(rig.driver);
        rig.driver = alpacacore::vendor::synscan::create_synscan_telescope(
            1, alpacacore::vendor::synscan::ConnectionInfo{}, alpacacore::vendor::synscan::SynScanVersion::V4);
        driver->set_connected(true);
        auto calls = std::make_shared<std::atomic<int>>(0);
        // The destructor runs the hook itself, then once more inside its set_connected(false): that one throws.
        alpacacore::vendor::synscan::set_closing_hook_for_testing(*driver, [calls] {
            if (calls->fetch_add(1) == 1) throw std::runtime_error("closing hook");
        });
        REQUIRE_NOTHROW(driver.reset());
        CHECK(calls->load() == 2);
    }
    // The throw cut the teardown short of the wrapper's close: close it for the next case.
    alpacacore::vendor::synscan::SynScanProtocolWrapper::instance().disconnect();
}

TEST_CASE(
    "SynScan Telescope Driver - a capped RA MoveAxis on an AZ-EQ mount of unknown geometry whose restore fails "
    "leaves Tracking false",
    "[synscan][telescope][unit]") {
    HandsetRig rig(rig_options([](HandsetRigOptions& o) { o.model = 5; }));  // AZ-EQ6, alignment not configured
    auto& d = *rig.driver;
    rig.handset.tracking_mode.store(1);
    d.move_axis(0, 1.0);
    rig.handset.reject_tracking.store(true);  // the cap's restore after its stop times out
    std::string message;
    REQUIRE(rig.clock.drain_until(
        [&] { return alpacacore::test::error_code_of([&] { (void)d.get_slewing(); }, &message) != 0; },
        std::chrono::milliseconds(500), std::chrono::seconds(60)));
    CHECK(message.find("MoveAxis on axis 0 ran 60 s, the longest allowed; the driver stopped it") != std::string::npos);
    rig.handset.reject_tracking.store(false);
    CHECK_FALSE(d.get_tracking());  // the RA stop ended tracking and its restore never landed
}

TEST_CASE("SynScan Telescope Driver - a Park while a slew body runs and no position is served reads the handset",
          "[synscan][telescope][unit]") {
    auto drop = std::make_shared<std::atomic<char>>('e');  // the connect's seed finds no equatorial pair
    HandsetRig rig(rig_options([drop](HandsetRigOptions& o) {
        // No site (`w` unanswered): Park has no default park position and parks where the mount is (#3204).
        o.unanswered = [drop](const std::string& c) { return !c.empty() && (c[0] == drop->load() || c[0] == 'w'); };
    }));
    auto& d = *rig.driver;
    alpacacore::test::require_alpaca_error([&] { (void)d.get_right_ascension(); },
                                           alpacacore::AlpacaError::DriverException);  // not known yet
    drop->store('\0');
    rig.handset.goto_never_ends.store(true);
    d.slew_to_coordinates_async(2.0, 46.0);
    REQUIRE(alpacacore::test::wait_until([&] { return rig.handset.goto_count.load() == 1; }, std::chrono::seconds(5)));
    // Report a declination distinct from the first GOTO's target.
    rig.handset.set_position("12AB0500,20000500#");
    const int reads_before = rig.handset.command_count('e');
    REQUIRE_NOTHROW(d.park());  // the park position comes from an `e` read, not from a frame
    CHECK(rig.handset.command_count('e') > reads_before);
    REQUIRE(alpacacore::test::wait_until([&] { return rig.handset.goto_count.load() == 2; }, std::chrono::seconds(5)));
    CHECK(rig.handset.goto_snapshot().back().substr(9) == ",20000500");  // the park GOTO goes to the Dec read
}

TEST_CASE(
    "SynScan Telescope Driver - an Alt-Az SetPark while a slew body runs and no altitude is served reads the "
    "handset, and a failed read fails the SetPark",
    "[synscan][telescope][unit]") {
    auto drop = std::make_shared<std::atomic<char>>('z');  // the connect's seed finds no alt/az pair
    HandsetRig rig(rig_options([drop](HandsetRigOptions& o) {
        o.model = 128;  // AZ GOTO
        o.unanswered = [drop](const std::string& c) { return !c.empty() && c[0] == drop->load(); };
    }));
    auto& d = *rig.driver;
    rig.handset.goto_never_ends.store(true);
    d.slew_to_coordinates_async(2.0, 46.0);
    REQUIRE(alpacacore::test::wait_until([&] { return rig.handset.goto_count.load() == 1; }, std::chrono::seconds(5)));
    // Park alone goes to Az 0, Alt 0 and reads nothing (#3204): SetPark is what reads the position.
    SECTION("the read answers") {
        drop->store('\0');
        REQUIRE_NOTHROW(d.set_park());
        REQUIRE_NOTHROW(d.park());
        REQUIRE(
            alpacacore::test::wait_until([&] { return rig.handset.goto_count.load() == 2; }, std::chrono::seconds(5)));
        CHECK(rig.handset.goto_snapshot().back()[0] == 'b');  // an Alt-Az park GOTO
    }
    SECTION("the read fails") {
        CHECK(alpacacore::test::error_code_of([&] { d.set_park(); }) != 0);
        CHECK(rig.handset.goto_count.load() == 1);
        CHECK_FALSE(d.get_at_park());
    }
}

TEST_CASE("SynScan Telescope Driver - a slew whose stop of the pulse it supersedes fails logs it and still slews",
          "[synscan][telescope][unit]") {
    const int axis = GENERATE(0, 1);
    SynScanLogLines log;
    HandsetRig rig;
    auto& d = *rig.driver;
    d.pulse_guide(axis == 0 ? 3 : 0, 5000);  // West or North: a pulse that is still running when the slew comes
    SendFault fault([axis](const std::string& c) { return c == variable_rate(16 + axis, 6, 0); });  // the stop it owed
    rig.handset.goto_never_ends.store(true);
    REQUIRE_NOTHROW(d.slew_to_coordinates_async(2.0, 46.0));
    REQUIRE(alpacacore::test::wait_until([&] { return rig.handset.goto_count.load() == 1; }, std::chrono::seconds(5)));
    CHECK(log.count("stop of a pulse superseded by a slew failed on axis " + std::to_string(axis)) == 1);
    CHECK(log.count("stop of a pulse superseded by a slew failed") == 1);  // not for the axis whose stop landed
}

TEST_CASE("SynScan Telescope Driver - an Alt-Az Park whose landing read has no altitude fails the Park",
          "[synscan][telescope][unit]") {
    auto drop = std::make_shared<std::atomic<char>>('\0');
    HandsetRig rig(rig_options([drop](HandsetRigOptions& o) {
        o.model = 128;  // AZ GOTO
        o.unanswered = [drop](const std::string& c) { return !c.empty() && c[0] == drop->load(); };
    }));
    auto& d = *rig.driver;
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(d, true);
    d.park();
    REQUIRE(alpacacore::test::wait_until([&] { return rig.handset.goto_count.load() == 1; }, std::chrono::seconds(5)));
    drop->store('z');  // from the GOTO on, the handset does not answer the alt/az read
    std::string message;
    REQUIRE(rig.clock.drain_until(
        [&] { return alpacacore::test::error_code_of([&] { (void)d.get_slewing(); }, &message) != 0; },
        std::chrono::milliseconds(100), std::chrono::seconds(60)));
    CHECK(message.find("Park: the mount did not report its altitude and azimuth") != std::string::npos);
    CHECK_FALSE(d.get_at_park());
}

// #3709: the motion a link loss ended is stopped by the next Connect even when the driver's own body, or the command
// that met the loss, had dropped the motion state by then. Fourteen virtual seconds pass before the reconnect: every
// body has ended and the 8 s start window is over.
namespace {
void check_relink_stops(HandsetRig& rig, int stops_before) {
    auto& d = *rig.driver;
    for (int i = 0; i < 56; ++i) {
        rig.clock.advance(std::chrono::milliseconds(250));
        REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
    REQUIRE_FALSE(d.get_connected());
    const int modes_before = rig.handset.command_count('T');
    alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); });
    CHECK(d.get_connected());
    CHECK(rig.handset.command_count('M') > stops_before);
    CHECK(rig.handset.command_count('T') > modes_before);  // the RA stop ended tracking, so its mode goes back
    CHECK_FALSE(d.get_slewing());
}

// A GOTO or Park that never ends, run past its 8 s start window.
void start_endless(HandsetRig& rig, const std::function<void()>& start) {
    rig.handset.goto_never_ends.store(true);
    start();
    REQUIRE(alpacacore::test::wait_until([&] { return rig.handset.goto_count.load() == 1; }));
    for (int i = 0; i < 40; ++i) {
        rig.clock.advance(std::chrono::milliseconds(250));
        REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
    REQUIRE(rig.driver->get_slewing());
}

// The first command the reconnect sent after `from` that is not an echo check is the stop.
void check_stops_lead(HandsetRig& rig, std::size_t from) {
    const auto commands = rig.handset.command_snapshot();
    REQUIRE(commands.size() > from);
    const auto first = std::find_if(commands.begin() + static_cast<std::ptrdiff_t>(from), commands.end(),
                                    [](const std::string& c) { return c.empty() || c[0] != 'K'; });
    REQUIRE(first != commands.end());
    CHECK(*first == "M");
}
}  // namespace

TEST_CASE("SynScan Telescope Driver - a relink stops the motion whose own body ended over the lost link",
          "[synscan][telescope][unit][link-lost][goto-safety]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    d.set_tracking(true);  // a mode the driver knows, so the relink restores it
    SECTION("a SlewToCoordinatesAsync that was waiting") { rig.drop_link_during_goto(); }
    SECTION("a SlewToCoordinatesAsync whose GOTO met the loss") {
        rig.server->hang_up_on("r");
        d.slew_to_coordinates_async(2.0, 46.0);
        REQUIRE(alpacacore::test::wait_until([&] { return !d.get_connected(); }));
    }
    SECTION("a Park that was waiting") {
        start_endless(rig, [&] { d.park(); });
        rig.server->reset_connections();
    }
    SECTION("a blocking SlewToCoordinates") {
        rig.handset.goto_never_ends.store(true);
        std::thread dropper([&] {
            (void)alpacacore::test::wait_until([&] { return rig.handset.goto_count.load() == 1; });
            rig.server->reset_connections();
        });
        int code = 0;
        alpacacore::test::call_stepping(
            rig.clock, [&] { code = alpacacore::test::error_code_of([&] { d.slew_to_coordinates(2.0, 46.0); }); });
        dropper.join();
        CHECK(code == alpacacore::AlpacaError::NotConnected);
    }
    SECTION("an AbortSlew that was verifying its stops") {
        start_endless(rig, [&] { d.slew_to_coordinates_async(2.0, 46.0); });
        d.abort_slew();
        rig.server->reset_connections();
    }
    check_relink_stops(rig, rig.handset.command_count('M'));
}

TEST_CASE("SynScan Telescope Driver - a relink stops the motion that a command over the lost link was to end",
          "[synscan][telescope][unit][link-lost][goto-safety]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    d.set_tracking(true);
    const auto fails = [&](const std::function<void()>& command) {
        rig.server->reset_connections();
        CHECK(alpacacore::test::error_code_of(command) != 0);
    };
    SECTION("AbortSlew of a GOTO") {
        start_endless(rig, [&] { d.slew_to_coordinates_async(2.0, 46.0); });
        fails([&] { d.abort_slew(); });
    }
    SECTION("Unpark during a Park") {
        start_endless(rig, [&] { d.park(); });
        fails([&] { d.unpark(); });
    }
    SECTION("a Dec MoveAxis stop") {
        d.move_axis(1, 1.0);
        fails([&] { d.move_axis(1, 0.0); });
    }
    check_relink_stops(rig, rig.handset.command_count('M'));
}

TEST_CASE("SynScan Telescope Driver - a relink with no motion under way sends no stop",
          "[synscan][telescope][unit][link-lost]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    d.move_axis(1, 1.0);
    d.move_axis(1, 0.0);
    rig.clock.advance(std::chrono::seconds(3));                   // past the time a stop keeps the poll off the line
    alpacacore::vendor::synscan::poll_status_now_for_testing(d);  // the handset answers after the stop
    const int stops = rig.handset.command_count('M');
    rig.server->reset_connections();
    CHECK(alpacacore::test::error_code_of([&] { d.set_tracking(false); }) != 0);
    alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); });
    CHECK(d.get_connected());
    CHECK(rig.handset.command_count('M') == stops);
}

// #3739: a pulse guide running when the link is lost owes the mount a stop, as a GOTO does (#3709).
TEST_CASE("SynScan Link - a pulse guide running when the link is lost is stopped by the next Connect",
          "[synscan][telescope][unit][link-lost][goto-safety]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    d.set_tracking(true);                  // a mode the driver knows, so the relink restores it
    const int direction = GENERATE(3, 0);  // West: RA; North: Dec
    const bool disconnect_first = GENERATE(false, true);
    INFO("direction " << direction << (disconnect_first ? ", Disconnect first" : ""));
    d.pulse_guide(direction, 5000);  // its stop body waits out the pulse on the task clock
    REQUIRE(d.get_is_pulse_guiding());
    rig.server->reset_connections();
    alpacacore::vendor::synscan::poll_status_now_for_testing(d);
    REQUIRE_FALSE(d.get_connected());
    if (disconnect_first) d.set_connected(false);
    const int stops = rig.handset.command_count('M');
    const int modes = rig.handset.command_count('T');
    const auto from = rig.handset.command_snapshot().size();
    alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); });
    REQUIRE(d.get_connected());
    CHECK(rig.handset.command_count('M') > stops);
    CHECK(rig.handset.command_count('T') > modes);  // the RA stop ends tracking, so its mode goes back
    check_stops_lead(rig, from);
}

// #3739: a slew or Park supersedes a running pulse, whose body then returns and sends nothing, and sends the stop
// that pulse owed itself. When that stop meets the lost link nothing else shows the axis still runs at the guide
// rate, so the record is made there. RA only: the slew gate reads no tracking mode while an RA pulse runs, so no
// earlier exchange of the command meets the loss.
TEST_CASE(
    "SynScan Link - a pulse guide that a slew or Park superseded over the lost link is stopped by the next "
    "Connect",
    "[synscan][telescope][unit][link-lost][goto-safety]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    d.set_tracking(true);  // a mode the driver knows, so the relink restores it
    d.set_park();          // a Park that needs no read before its stop
    auto ended = std::make_shared<std::promise<void>>();
    const std::shared_future<void> body_ended = ended->get_future().share();
    alpacacore::vendor::synscan::set_pulse_spawn_for_testing(d, [ended](std::function<void()> body) {
        return std::thread([body = std::move(body), ended] {
            body();
            ended->set_value();
        });
    });
    d.pulse_guide(3, 5000);  // West: RA; its stop body waits out the pulse on the task clock
    alpacacore::vendor::synscan::set_pulse_spawn_for_testing(d, {});
    REQUIRE(d.get_is_pulse_guiding());
    const int stops = rig.handset.command_count('M');
    rig.server->reset_connections();
    {
        // The superseded body has returned before the stop goes out, so the pulse slot no longer shows the motion.
        const SendFault after_body([body_ended](const std::string&) {
            (void)body_ended.wait_for(std::chrono::seconds(5));
            return false;
        });
        SECTION("Park") {
            require_alpaca_error([&] { d.park(); }, alpacacore::AlpacaError::NotConnected);
        }
        SECTION("SlewToCoordinatesAsync") {
            require_alpaca_error([&] { d.slew_to_coordinates_async(2.0, 46.0); },
                                 alpacacore::AlpacaError::NotConnected);
        }
    }
    REQUIRE(body_ended.wait_for(std::chrono::seconds(0)) == std::future_status::ready);
    check_relink_stops(rig, stops);
}

// #3739: the link goes while the handset takes the pulse's rate command: the axis runs, and PulseGuide throws before a
// stop body exists. A MoveAxis in the same place is recorded through its jog flag.
TEST_CASE("SynScan Link - a pulse guide whose rate command met the lost link is stopped by the next Connect",
          "[synscan][telescope][unit][link-lost][goto-safety]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    d.set_tracking(true);                  // a mode the driver knows, so the relink restores it
    const int direction = GENERATE(3, 0);  // West: RA; North: Dec
    INFO("direction " << direction);
    rig.server->hang_up_on(std::string{'P', 3, static_cast<char>(direction == 3 ? 16 : 17)});
    CHECK(alpacacore::test::error_code_of([&] { d.pulse_guide(direction, 5000); }) != 0);
    check_relink_stops(rig, rig.handset.command_count('M'));
}

// #3739: the other side of the pulse record. A pulse that ran to its end sent its own stop, so a link lost after the
// handset answered again leaves the next Connect nothing to stop.
TEST_CASE("SynScan Link - a pulse guide that ended before the link was lost owes no relink stop",
          "[synscan][telescope][unit][link-lost]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    d.set_tracking(true);
    const int direction = GENERATE(3, 0);  // West: RA; North: Dec
    INFO("direction " << direction);
    const alpacacore::test::MotionWorker body;
    alpacacore::vendor::synscan::set_pulse_spawn_for_testing(d, body.spawn());
    d.pulse_guide(direction, 500);
    REQUIRE(advance_until(rig.clock, [&] { return body.state->exited && !d.get_is_pulse_guiding(); }));
    alpacacore::vendor::synscan::poll_status_now_for_testing(d);
    const int stops = rig.handset.command_count('M');
    rig.server->reset_connections();
    alpacacore::vendor::synscan::poll_status_now_for_testing(d);
    REQUIRE_FALSE(d.get_connected());
    alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); });
    CHECK(d.get_connected());
    CHECK(rig.handset.command_count('M') == stops);
}

// #3739: a client whose first motion command is a Dec pulse or a Park has made the driver read no tracking mode, but
// the polled frame knows it. The stop the next Connect owes ends sidereal tracking, so it restores that mode, and it
// never turns tracking on for a mount that did not track.
TEST_CASE("SynScan Link - the relink stop restores the tracking mode that only the polled frame knows",
          "[synscan][telescope][unit][link-lost][goto-safety][tracking]") {
    const bool tracking = GENERATE(true, false);
    const bool park = GENERATE(false, true);
    const bool disconnect_first = GENERATE(false, true);
    INFO((tracking ? "tracking, " : "not tracking, ")
         << (park ? "Park" : "Dec pulse") << (disconnect_first ? ", Disconnect first" : ""));
    HandsetRig rig(rig_options([](HandsetRigOptions& o) { o.connect = false; }));
    auto& d = *rig.driver;
    rig.handset.tracking_mode.store(tracking ? 2 : 0);
    d.set_connected(true);
    REQUIRE(d.get_tracking() == tracking);
    const auto before = rig.handset.command_snapshot();
    REQUIRE(std::count(before.begin(), before.end(), "t") == 1);  // the connect's poll; the case reads no other
    if (park) {
        start_endless(rig, [&] { d.park(); });
    } else {
        d.pulse_guide(0, 5000);  // North; its stop body waits out the pulse on the task clock
        // What a V4 handset answers while the Dec motor runs, whether it tracks or not.
        rig.handset.tracking_read_override.store(1);
        alpacacore::vendor::synscan::poll_status_now_for_testing(d);
        rig.handset.tracking_read_override.store(-1);
    }
    rig.server->reset_connections();
    alpacacore::vendor::synscan::poll_status_now_for_testing(d);
    REQUIRE_FALSE(d.get_connected());
    if (disconnect_first) d.set_connected(false);
    const int stops = rig.handset.command_count('M');
    const auto from = rig.handset.command_snapshot().size();
    alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); });
    REQUIRE(d.get_connected());
    CHECK(rig.handset.command_count('M') > stops);
    const auto commands = rig.handset.command_snapshot();
    const std::vector<std::string> sent(commands.begin() + static_cast<std::ptrdiff_t>(from), commands.end());
    CHECK(std::count(sent.begin(), sent.end(), std::string("T\x02")) == (tracking ? 1 : 0));
    CHECK(std::count_if(sent.begin(), sent.end(), [](const std::string& c) { return c[0] == 'T'; }) ==
          (tracking ? 1 : 0));
}

// #3739: a silent handset counts as lost only after 30 s with no answered poll. By then the command whose stop or GOTO
// got no answer has ended and dropped its motion state, but the mount may still move.
namespace {
// What the client does after the failure. On a working link the handset answers again before the 30 s are over.
enum class AfterFailure : std::uint8_t { LostThenConnect, LostThenDisconnect, WorkingLink };

// The poll is paused, so the held frame passes the bound and the next getter finds the link lost.
void pass_loss_bound(HandsetRig& rig) {
    rig.handset.silent.store(true);
    rig.clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    CHECK_THROWS(rig.driver->get_altitude());
    REQUIRE_FALSE(rig.driver->get_connected());
    rig.handset.silent.store(false);
}

// Whether the Connect after the failure sent the stops, and then the tracking mode that the RA stop ended.
void check_reconnect(HandsetRig& rig, AfterFailure after, bool owed, bool tracking = true) {
    auto& d = *rig.driver;
    if (after != AfterFailure::WorkingLink) pass_loss_bound(rig);
    if (after != AfterFailure::LostThenConnect) d.set_connected(false);
    rig.handset.goto_never_ends.store(false);
    const int stops = rig.handset.command_count('M');
    const int modes = rig.handset.command_count('T');
    const auto from = rig.handset.command_snapshot().size();
    alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); });
    REQUIRE(d.get_connected());
    CHECK((rig.handset.command_count('M') > stops) == owed);
    CHECK((rig.handset.command_count('T') > modes) == (owed && tracking));
    if (owed) check_stops_lead(rig, from);
}

// A GOTO that the handset takes and never answers. The async body has ended when this returns.
void fail_unanswered_goto(HandsetRig& rig, bool blocking) {
    auto& d = *rig.driver;
    rig.handset.reject_goto.store(true);
    if (blocking) {
        CHECK(alpacacore::test::error_code_of([&] { d.slew_to_coordinates(2.0, 46.0); }) != 0);
    } else {
        d.slew_to_coordinates_async(2.0, 46.0);
        REQUIRE(alpacacore::test::wait_until(
            [&] { return alpacacore::test::error_code_of([&] { (void)d.get_slewing(); }) != 0; }));
    }
    rig.handset.reject_goto.store(false);
    REQUIRE(d.get_connected());
}
}  // namespace

TEST_CASE("SynScan Link - a stop or GOTO without an answer owes the relink stop only when the link is lost",
          "[synscan][telescope][unit][link-lost][goto-safety]") {
    enum class Failure : std::uint8_t { Unpark, AsyncGoto, BlockingGoto };
    const auto failure = GENERATE(Failure::Unpark, Failure::AsyncGoto, Failure::BlockingGoto);
    const auto after =
        GENERATE(AfterFailure::LostThenConnect, AfterFailure::LostThenDisconnect, AfterFailure::WorkingLink);
    CAPTURE(failure, after);
    HandsetRig rig;
    auto& d = *rig.driver;
    d.set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(d, true);
    if (failure == Failure::Unpark) {
        rig.handset.goto_never_ends.store(true);
        d.park();
        REQUIRE(alpacacore::test::wait_until([&] { return rig.handset.goto_count.load() == 1; }));
        rig.handset.silent.store(true);  // the stops are blind, so they count as sent, and no check verifies them
        int code = 0;
        alpacacore::test::call_stepping(rig.clock,
                                        [&] { code = alpacacore::test::error_code_of([&] { d.unpark(); }); });
        rig.handset.silent.store(false);
        CHECK(code == alpacacore::AlpacaError::DriverException);
        REQUIRE(d.get_connected());
    } else {
        fail_unanswered_goto(rig, failure == Failure::BlockingGoto);
    }
    check_reconnect(rig, after, after != AfterFailure::WorkingLink);
}

TEST_CASE("SynScan Link - a GOTO without an answer owes no relink stop once polls show the mount at rest",
          "[synscan][telescope][unit][link-lost][goto-safety]") {
    enum class Then : std::uint8_t { EarlyPolls, LatePolls, NextGoto };
    const auto then = GENERATE(Then::EarlyPolls, Then::LatePolls, Then::NextGoto);
    CAPTURE(then);
    HandsetRig rig;
    auto& d = *rig.driver;
    d.set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(d, true);
    fail_unanswered_goto(rig, false);
    if (then == Then::NextGoto) {
        alpacacore::test::call_stepping(rig.clock, [&] { d.slew_to_coordinates(2.0, 46.0); });
        REQUIRE(rig.handset.goto_count.load() == 1);
    } else {
        // A mount at rest within the 8 s in which the handset may still report the GOTO proves nothing.
        for (int n = 0; n < (then == Then::EarlyPolls ? 5 : 12); ++n) {
            rig.clock.advance(std::chrono::seconds(1));
            alpacacore::vendor::synscan::poll_status_now_for_testing(d);
        }
    }
    check_reconnect(rig, AfterFailure::LostThenConnect, then == Then::EarlyPolls);
}

// #3739: a stop already on record when the link goes. Only a Disconnect took the tracking mode for it before.
TEST_CASE("SynScan Link - a stop owed before the link was lost restores the tracking mode at a direct Connect",
          "[synscan][telescope][unit][link-lost][goto-safety]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    d.set_tracking(true);
    start_endless(rig, [&] { d.slew_to_coordinates_async(2.0, 46.0); });
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(d, true);
    rig.handset.ignore_cancels.store(100);
    d.abort_slew();
    REQUIRE(
        advance_until(rig.clock, [&] { return alpacacore::test::error_code_of([&] { (void)d.get_slewing(); }) != 0; }));
    rig.handset.ignore_cancels.store(0);
    REQUIRE(d.get_connected());  // the stop check has given up on a working link
    check_reconnect(rig, AfterFailure::LostThenConnect, true);
}

// #3739: the handset need not answer the `P` that stops an axis, so a stop sent to a silent handset counts as sent and
// its motion state is dropped. Until the handset answers again, the axis may still run.
namespace {
enum class BlindStop : std::uint8_t {
    DecPulse,
    RaPulseUntracked,
    CancelledPulse,
    RefusedPulseTimer,
    DecJog,
    RaJogRestoreFails,
    RefusedCap
};

// Leaves the handset silent, with the stop of `kind` the last command sent to it.
void send_blind_stop(HandsetRig& rig, BlindStop kind) {
    namespace sc = alpacacore::vendor::synscan;
    auto& d = *rig.driver;
    const alpacacore::test::MotionWorker body;
    sc::set_pulse_spawn_for_testing(d, body.spawn());
    const auto refuse = [&](const std::function<void()>&) -> std::thread {
        rig.handset.silent.store(true);
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    };
    switch (kind) {
        case BlindStop::DecPulse:
        case BlindStop::RaPulseUntracked:
            d.pulse_guide(kind == BlindStop::DecPulse ? 0 : 3, 500);
            rig.handset.silent.store(true);
            REQUIRE(advance_until(rig.clock, [&] { return body.state->exited.load(); }));
            break;
        case BlindStop::CancelledPulse:
            d.pulse_guide(0, 5000);
            rig.handset.silent.store(true);
            d.move_axis(1, 0.0);
            break;
        case BlindStop::RefusedPulseTimer:
            sc::set_pulse_spawn_for_testing(d, refuse);
            CHECK_THROWS(d.pulse_guide(0, 5000));
            break;
        case BlindStop::DecJog:
            d.move_axis(1, 1.0);
            rig.handset.silent.store(true);
            d.move_axis(1, 0.0);
            break;
        case BlindStop::RaJogRestoreFails:
            d.move_axis(0, 1.0);
            rig.handset.silent.store(true);
            CHECK_THROWS(d.move_axis(0, 0.0));  // the tracking mode does get an answer from a working handset
            break;
        case BlindStop::RefusedCap:
            sc::set_move_axis_cap_spawn_for_testing(d, refuse);
            CHECK_THROWS(d.move_axis(1, 1.0));
            sc::set_move_axis_cap_spawn_for_testing(d, {});
            break;
    }
    sc::set_pulse_spawn_for_testing(d, {});
    REQUIRE(rig.handset.silent.load());
    REQUIRE(d.get_connected());
}
}  // namespace

TEST_CASE("SynScan Link - an axis stop sent to a silent handset is sent again by the next Connect",
          "[synscan][telescope][unit][link-lost][goto-safety]") {
    const auto kind =
        GENERATE(BlindStop::DecPulse, BlindStop::RaPulseUntracked, BlindStop::CancelledPulse,
                 BlindStop::RefusedPulseTimer, BlindStop::DecJog, BlindStop::RaJogRestoreFails, BlindStop::RefusedCap);
    CAPTURE(kind);
    HandsetRig rig;
    const bool tracking = kind != BlindStop::RaPulseUntracked;
    rig.driver->set_tracking(tracking);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*rig.driver, true);
    send_blind_stop(rig, kind);
    check_reconnect(rig, AfterFailure::LostThenConnect, true, tracking);
}

TEST_CASE("SynScan Link - an axis stop that a silent handset missed sends nothing over a working link",
          "[synscan][telescope][unit][link-lost]") {
    const auto kind = GENERATE(BlindStop::DecPulse, BlindStop::DecJog);
    const bool answered = GENERATE(true, false);  // a poll is answered and then the link is lost, or it never is
    CAPTURE(kind, answered);
    HandsetRig rig;
    rig.driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*rig.driver, true);
    send_blind_stop(rig, kind);
    rig.handset.silent.store(false);
    if (answered) {
        rig.clock.advance(std::chrono::seconds(3));  // past the time a stop keeps the poll off the line
        alpacacore::vendor::synscan::poll_status_now_for_testing(*rig.driver);
    }
    check_reconnect(rig, answered ? AfterFailure::LostThenConnect : AfterFailure::WorkingLink, false);
}

// The poll's answers were read before the stop went out, so they say nothing about the stop.
TEST_CASE("SynScan Link - a poll that began before an axis stop does not count as the answer to it",
          "[synscan][telescope][unit][link-lost][goto-safety]") {
    namespace sc = alpacacore::vendor::synscan;
    HandsetRig rig;
    auto& d = *rig.driver;
    d.set_tracking(true);
    sc::set_status_poll_paused_for_testing(d, true);
    d.move_axis(1, 1.0);
    auto stopped = std::make_shared<std::atomic<bool>>(false);
    sc::set_status_poll_after_sample_hook_for_testing(d, [&d, stopped] {
        if (!stopped->exchange(true)) d.move_axis(1, 0.0);
    });
    sc::poll_status_now_for_testing(d);
    sc::set_status_poll_after_sample_hook_for_testing(d, {});
    REQUIRE(stopped->load());
    check_reconnect(rig, AfterFailure::LostThenConnect, true);
}

// While the slot of a Park still runs, AbortSlew asks the handset for no mode: the polled one is what it restores.
TEST_CASE("SynScan Telescope Driver - an AbortSlew restores a mode that was first read after the Park began",
          "[synscan][telescope][unit][goto-safety]") {
    HandsetRig rig(rig_options([](HandsetRigOptions& o) { o.connect = false; }));
    auto& d = *rig.driver;
    rig.handset.tracking_mode.store(2);
    rig.handset.reject_tracking_read.store(true);
    d.set_connected(true);
    CHECK_THROWS(d.get_tracking());  // no mode is known
    start_endless(rig, [&] { d.park(); });
    rig.handset.reject_tracking_read.store(false);
    REQUIRE(advance_until(rig.clock,
                          [&] { return alpacacore::test::error_code_of([&] { (void)d.get_tracking(); }) == 0; }));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(d, true);  // every `t` from here is AbortSlew's
    // The body that AbortSlew ends keeps its slot until the first stop, which goes out after the mode was read.
    auto stopped = std::make_shared<std::promise<void>>();
    const std::shared_future<void> first_stop = stopped->get_future().share();
    alpacacore::vendor::synscan::set_slew_body_exit_hook_for_testing(
        d, [first_stop] { (void)first_stop.wait_for(std::chrono::seconds(10)); });
    {
        const std::lock_guard<std::mutex> lock(rig.handset.before_reply_mutex);
        rig.handset.before_reply = [stopped, once = std::make_shared<std::atomic<bool>>(false)](const std::string& c) {
            if (c == "M" && !once->exchange(true)) stopped->set_value();
        };
    }
    const int modes = rig.handset.command_count('T');
    const std::size_t from = rig.handset.command_snapshot().size();
    alpacacore::test::abort_slew_stepping(rig.clock, d);
    const auto commands = rig.handset.command_snapshot();
    REQUIRE(commands.size() > from);
    CHECK(commands[from] == "M");  // no `t` before the stop
    CHECK(rig.handset.command_count('T') > modes);
    CHECK(rig.handset.tracking_mode.load() == 2);
}

// #3739: the mode taken before a Dec pulse is the mount's at that moment only. An operator can change it at the hand
// controller, and nothing but the poll sees that.
TEST_CASE("SynScan Link - a mode taken before a Dec pulse is not kept once the hand controller changes it",
          "[synscan][telescope][unit][link-lost][goto-safety][tracking]") {
    enum class Case : std::uint8_t { AbortedPark, LostPulse, LostPulseAfterWrite };
    const auto kind = GENERATE(Case::AbortedPark, Case::LostPulse, Case::LostPulseAfterWrite);
    const bool tracking = GENERATE(false, true);  // the mode the operator changes to
    CAPTURE(kind, tracking);
    HandsetRig rig(rig_options([](HandsetRigOptions& o) { o.connect = false; }));
    auto& d = *rig.driver;
    rig.handset.tracking_mode.store(tracking ? 0 : 2);
    d.set_connected(true);
    if (kind == Case::LostPulseAfterWrite) {
        d.set_tracking(!tracking);
    } else {
        const alpacacore::test::MotionWorker body;
        alpacacore::vendor::synscan::set_pulse_spawn_for_testing(d, body.spawn());
        d.pulse_guide(0, 500);
        REQUIRE(advance_until(rig.clock, [&] { return body.state->exited && !d.get_is_pulse_guiding(); }));
    }
    REQUIRE(d.get_tracking() != tracking);
    rig.handset.tracking_mode.store(tracking ? 2 : 0);
    rig.clock.advance(std::chrono::seconds(5));  // past the time the handset's mode is not believed after a motion
    alpacacore::vendor::synscan::poll_status_now_for_testing(d);
    REQUIRE(d.get_tracking() == tracking);
    const int modes = rig.handset.command_count('T');
    if (kind == Case::AbortedPark) {  // over a working link
        start_endless(rig, [&] { d.park(); });
        alpacacore::test::abort_slew_stepping(rig.clock, d);
    } else {
        d.pulse_guide(0, 5000);
        rig.server->reset_connections();
        alpacacore::vendor::synscan::poll_status_now_for_testing(d);
        REQUIRE_FALSE(d.get_connected());
        alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); });
        REQUIRE(d.get_connected());
    }
    CHECK((rig.handset.command_count('T') > modes) == tracking);
    CHECK(d.get_tracking() == tracking);
}

// #3739: after an RA stop whose tracking restore failed the handset reads tracking off, but the driver still owes the
// mode. The polled frame is not what a Dec pulse then takes.
TEST_CASE("SynScan Link - the relink stop restores the tracking mode that a failed restore still owes",
          "[synscan][telescope][unit][link-lost][goto-safety][tracking]") {
    HandsetRig rig;
    auto& d = *rig.driver;
    d.set_tracking(true);
    d.move_axis(0, 1.0);
    rig.handset.reject_tracking.store(true);
    CHECK_THROWS(d.move_axis(0, 0.0));
    rig.handset.reject_tracking.store(false);
    rig.handset.tracking_mode.store(0);
    rig.clock.advance(std::chrono::seconds(5));  // past the time the handset's mode is not believed after a stop
    alpacacore::vendor::synscan::poll_status_now_for_testing(d);
    REQUIRE_FALSE(d.get_tracking());
    d.pulse_guide(0, 5000);
    rig.server->reset_connections();
    alpacacore::vendor::synscan::poll_status_now_for_testing(d);
    REQUIRE_FALSE(d.get_connected());
    const int modes = rig.handset.command_count('T');
    alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); });
    REQUIRE(d.get_connected());
    CHECK(rig.handset.command_count('T') == modes + 1);
    CHECK(rig.handset.tracking_mode.load() == 2);
}

// #3739: a mode that the driver writes or reads after a Dec pulse is newer than the one it took before that pulse.
TEST_CASE("SynScan Link - the relink stop restores the tracking mode written or read after a Dec pulse began",
          "[synscan][telescope][unit][link-lost][goto-safety][tracking]") {
    const bool written = GENERATE(true, false);   // by the client; else read by an RA pulse
    const bool tracking = GENERATE(false, true);  // the newer mode
    CAPTURE(written, tracking);
    HandsetRig rig(rig_options([](HandsetRigOptions& o) { o.connect = false; }));
    auto& d = *rig.driver;
    rig.handset.tracking_mode.store(tracking ? 0 : 2);
    d.set_connected(true);
    const alpacacore::test::MotionWorker body;
    alpacacore::vendor::synscan::set_pulse_spawn_for_testing(d, body.spawn());
    d.pulse_guide(0, 500);  // North
    if (written) {
        d.set_tracking(tracking);
    } else {
        REQUIRE(advance_until(rig.clock, [&] { return body.state->exited && !d.get_is_pulse_guiding(); }));
        rig.handset.tracking_mode.store(tracking ? 2 : 0);  // at the hand controller
        rig.clock.advance(std::chrono::seconds(5));
        alpacacore::vendor::synscan::poll_status_now_for_testing(d);  // the frame has the newer mode too
        REQUIRE(d.get_tracking() == tracking);
        d.pulse_guide(3, 5000);  // West: RA; its stop body waits out the pulse on the task clock
    }
    rig.server->reset_connections();
    alpacacore::vendor::synscan::poll_status_now_for_testing(d);
    REQUIRE_FALSE(d.get_connected());
    const int stops = rig.handset.command_count('M');
    const int modes = rig.handset.command_count('T');
    alpacacore::test::call_stepping(rig.clock, [&] { d.set_connected(true); });
    REQUIRE(d.get_connected());
    CHECK(rig.handset.command_count('M') > stops);
    CHECK(rig.handset.command_count('T') == modes + (tracking ? 1 : 0));
}
