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

// #3274: cases that pin CGX behaviour a Mull run of celestron_cgx_telescope_driver.cpp, celestron_cgx_geometry.cpp and
// celestron_cgx_protocol.cpp found unpinned. Every case runs the CGX fake on the fake task clock with the state poll
// held (cgx_clock_cleanup.h), so the only poll exchanges are the connect's first frame and the ones a case runs.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/client_utc_warning.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/vendor/celestron/celestron_cgx_geometry.h>
#include <alpacacore/vendor/celestron/celestron_cgx_protocol.h>
#include <alpacacore/vendor/celestron/celestron_cgx_protocol_wrapper.h>
#include <alpacacore/vendor/celestron/celestron_cgx_telescope_driver.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <numbers>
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

namespace {

using namespace std::chrono_literals;
namespace cel = alpacacore::vendor::celestron;
namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::error_code_of;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::wait_until;

constexpr std::uint8_t kRa = 0x10;
constexpr std::uint8_t kDec = 0x11;
constexpr double kLatitude = 45.0;
constexpr double kLongitude = -75.0;

cel::CelestronCgxConnectionInfo site_info(const std::string& port) {
    cel::CelestronCgxConnectionInfo info;
    info.port_path = port;
    info.site_latitude_degrees = kLatitude;
    info.site_longitude_degrees = kLongitude;
    return info;
}

std::string message_of(const std::function<void()>& fn) {
    std::string message;
    static_cast<void>(error_code_of(fn, &message));
    return message;
}

bool contains(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

// The CGX fake on the fake task clock with the poll held. With `sleeps_advance` every driver sleep (stop verification,
// encoder settling, the home start confirmation) moves the clock itself, so those loops run at once.
struct CbRig {
    alpacacore::test::FakeCelestronCgxMount mount;
    alpacacore::test::FakeTaskClock clock;
    std::atomic<std::int64_t> utc_seconds{1700000000};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    alpacacore::test::CgxClockCleanup cleanup{driver, clock};

    explicit CbRig(bool sleeps_advance = true,
                   const std::function<void(cel::CelestronCgxConnectionInfo&)>& edit = nullptr) {
        REQUIRE(mount.ok());
        mount.set_auto_complete_motions(true);
        clock.set_sleeps_advance(sleeps_advance);
        auto info = site_info(mount.slave_path());
        if (edit) edit(info);
        driver = alpacacore::test::create_cgx_telescope_poll_held(0, info, clock, [this] {
            return std::chrono::system_clock::time_point{std::chrono::seconds(utc_seconds.load())};
        });
    }

    void connect() { driver->set_connected(true); }
    void home() {
        driver->find_home();
        REQUIRE(wait_until([&] { return !driver->get_slewing(); }));
        REQUIRE(driver->get_at_home());
    }
    void connect_home_track() {
        connect();
        home();
        driver->set_tracking(true);
    }
    void poll() { cel::poll_state_now_for_testing(*driver); }
    // Slewing false; a raised stop or motion failure is not done.
    bool idle() const {
        try {
            return !driver->get_slewing();
        } catch (const alpacacore::AlpacaException&) {
            return false;
        }
    }
    bool slewing_raises() const {
        return error_code_of([&] { static_cast<void>(driver->get_slewing()); }) == AlpacaError::DriverException;
    }
    std::string slewing_message() const {
        return message_of([&] { static_cast<void>(driver->get_slewing()); });
    }
    // A target `hour_angle` hours west of the meridian (Normal pointing side for hour_angle >= 0).
    double ra_at_hour_angle(double hour_angle) const {
        return alpacacore::util::wrap_hours(driver->get_sidereal_time() - hour_angle);
    }
    void slew(double ra, double dec) {
        driver->slew_to_coordinates_async(ra, dec);
        REQUIRE(wait_until([&] { return idle(); }));
    }
};

// The 24-bit target of the newest `command` (0x02 MC_GOTO_FAST, 0x17 MC_GOTO_SLOW) the fake saw for `axis`.
std::uint32_t last_goto(const alpacacore::test::FakeCelestronCgxMount& mount, std::uint8_t axis, std::uint8_t command) {
    const auto requests = mount.requests();
    for (auto it = requests.rbegin(); it != requests.rend(); ++it) {
        if (it->destination == axis && it->command == command && it->payload.size() == 3)
            return (std::uint32_t{it->payload[0]} << 16) | (std::uint32_t{it->payload[1]} << 8) | it->payload[2];
    }
    FAIL("no GOTO seen");
    return 0;
}

std::uint32_t counts_from(std::uint32_t encoder, std::int64_t offset) {
    constexpr auto turn = static_cast<std::int64_t>(cel::kCgxEncoderStepsPerRevolution);
    return static_cast<std::uint32_t>(((static_cast<std::int64_t>(encoder) + offset) % turn + turn) % turn);
}

std::vector<std::int32_t> alternating(std::int32_t step, int count) {
    std::vector<std::int32_t> offsets;
    for (int i = 0; i < count; ++i) offsets.push_back(i % 2 == 0 ? 0 : step);
    return offsets;
}

// Meeus's low-precision nutation in longitude (Astronomical Algorithms, ch. 22) times cos(mean obliquity), in arcsec.
double meeus_equation_of_equinoxes_arcseconds(double centuries) {
    constexpr double k = std::numbers::pi / 180.0;
    const double sun = std::remainder(280.4665 + 36000.7698 * centuries, 360.0) * k;
    const double moon = std::remainder(218.3165 + 481267.8813 * centuries, 360.0) * k;
    const double node = std::remainder(125.04452 - 1934.136261 * centuries + 0.0020708 * centuries * centuries +
                                           centuries * centuries * centuries / 450000.0,
                                       360.0) *
                        k;
    const double psi = -17.20 * std::sin(node) - 1.32 * std::sin(2.0 * sun) - 0.23 * std::sin(2.0 * moon) +
                       0.21 * std::sin(2.0 * node);
    return psi * std::cos((23.439291 - 0.0130042 * centuries) * k);
}

}  // namespace

// ---------------------------------------------------------------------------------------------------------------------
// Geometry and frame codec
// ---------------------------------------------------------------------------------------------------------------------

TEST_CASE("Celestron CGX geometry - the sidereal time carries the low-precision equation of the equinoxes",
          "[celestron][cgx][geometry][mutation]") {
    // 1700, 2023 and 2250: the node's quadratic term needs a date far from J2000 to move the result.
    for (const std::int64_t seconds : {std::int64_t{-8520336000}, std::int64_t{1700000000}, std::int64_t{8836128000}}) {
        const std::chrono::system_clock::time_point utc{std::chrono::seconds(seconds)};
        const double centuries = (2440587.5 + static_cast<double>(seconds) / 86400.0 - 2451545.0) / 36525.0;
        const double lst_degrees = cel::cgx_local_sidereal_time_hours(utc, 0.0) * 15.0;
        const double equation_arcseconds =
            std::remainder(lst_degrees - alpacacore::util::gmst_degrees(utc), 360.0) * 3600.0;
        INFO("seconds " << seconds);
        CHECK(std::abs(equation_arcseconds - meeus_equation_of_equinoxes_arcseconds(centuries)) < 1e-5);
    }
}

TEST_CASE("Celestron CGX geometry - an encoder count of a whole turn is out of range on either side",
          "[celestron][cgx][geometry][mutation]") {
    CHECK_THROWS_AS(cel::signed_cgx_encoder_delta(cel::kCgxEncoderStepsPerRevolution, 0), std::invalid_argument);
    CHECK_THROWS_AS(cel::signed_cgx_encoder_delta(0, cel::kCgxEncoderStepsPerRevolution), std::invalid_argument);
    CHECK(cel::signed_cgx_encoder_delta(cel::kCgxEncoderStepsPerRevolution - 1, 0) == -1);
}

TEST_CASE("Celestron CGX geometry - the sky-to-encoder conversion refuses non-finite input and takes the range ends",
          "[celestron][cgx][geometry][mutation]") {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto convert = [](double ra, double dec, double lst) {
        static_cast<void>(
            cel::cgx_sky_position_to_encoders(ra, dec, lst, cel::CgxHemisphere::North, cel::CgxPointingSide::Normal));
    };
    CHECK_THROWS_AS(convert(nan, 10.0, 3.0), std::invalid_argument);
    CHECK_THROWS_AS(convert(1.0, nan, 3.0), std::invalid_argument);
    CHECK_THROWS_AS(convert(1.0, 10.0, nan), std::invalid_argument);
    CHECK_NOTHROW(convert(0.0, 10.0, 3.0));
    CHECK_NOTHROW(convert(1.0, -90.0, 3.0));
    CHECK_NOTHROW(convert(1.0, 90.0, 3.0));
}

TEST_CASE("Celestron CGX geometry - the pose guard checks the latitude, the side band and the meridian limit exactly",
          "[celestron][cgx][geometry][mutation]") {
    using cel::CgxHemisphere;
    using cel::CgxPointingSide;
    constexpr auto ra_home = cel::kCgxRaHomeEncoder;
    constexpr auto dec_home = cel::kCgxDecHomeEncoder;
    const auto refusal = [](std::uint32_t ra, std::uint32_t dec, CgxPointingSide side, double latitude,
                            double floor = 0.0) {
        return cel::cgx_encoder_target_refusal(ra, dec, CgxHemisphere::North, side, latitude, floor);
    };
    CHECK_THROWS_AS(refusal(ra_home, dec_home, CgxPointingSide::Normal, std::numeric_limits<double>::quiet_NaN()),
                    std::invalid_argument);
    CHECK_NOTHROW(refusal(ra_home, dec_home, CgxPointingSide::Normal, -90.0));
    CHECK_NOTHROW(refusal(ra_home, dec_home, CgxPointingSide::Normal, 90.0));
    // Four counts either side of the Dec home is still the home pose, on both sides.
    CHECK_FALSE(refusal(ra_home, dec_home + 4, CgxPointingSide::BeyondPole, kLatitude).has_value());
    CHECK_FALSE(refusal(ra_home, dec_home - 4, CgxPointingSide::Normal, kLatitude).has_value());
    CHECK(refusal(ra_home, dec_home + 5, CgxPointingSide::BeyondPole, kLatitude).has_value());
    CHECK(refusal(ra_home, dec_home - 5, CgxPointingSide::Normal, kLatitude).has_value());
    // One count of slack past six hours of RA axis.
    constexpr std::uint32_t quarter = cel::kCgxEncoderStepsPerRevolution / 4;
    CHECK_FALSE(refusal(ra_home + quarter + 1, dec_home, CgxPointingSide::Normal, kLatitude).has_value());
    CHECK(refusal(ra_home + quarter + 2, dec_home, CgxPointingSide::Normal, kLatitude).has_value());
}

TEST_CASE("Celestron CGX geometry - the pose guard reports the target altitude and takes one exactly at the floor",
          "[celestron][cgx][geometry][mutation]") {
    using cel::CgxHemisphere;
    using cel::CgxPointingSide;
    // Dec 0 at hour angle 3 h from latitude 45: altitude asin(cos 45 * cos 45) = 30 degrees.
    const auto low = cel::cgx_encoder_target_refusal(cel::kCgxRaHomeEncoder - cel::kCgxEncoderStepsPerRevolution / 8,
                                                     cel::kCgxDecHomeEncoder + cel::kCgxEncoderStepsPerRevolution / 4,
                                                     CgxHemisphere::North, CgxPointingSide::Normal, 45.0, 89.0);
    REQUIRE(low.has_value());
    CHECK(*low == "the target pose is at altitude 30.0 deg, below the 89.0 deg floor");
    // The pole from latitude 90 stands exactly at the floor asin(1): at the floor is not below it.
    const double floor = std::asin(1.0) / (std::numbers::pi / 180.0);
    CHECK_FALSE(cel::cgx_encoder_target_refusal(cel::kCgxRaHomeEncoder, cel::kCgxDecHomeEncoder, CgxHemisphere::North,
                                                CgxPointingSide::Normal, 90.0, floor)
                    .has_value());
    // The pole from latitude 45 is at 45 degrees, above a 10 degree floor.
    CHECK_FALSE(cel::cgx_encoder_target_refusal(cel::kCgxRaHomeEncoder, cel::kCgxDecHomeEncoder, CgxHemisphere::North,
                                                CgxPointingSide::Normal, 45.0, 10.0)
                    .has_value());
}

TEST_CASE("Celestron CGX protocol - a frame under the minimum or over the maximum size is refused as a size error",
          "[celestron][cgx][protocol][mutation]") {
    const std::vector<std::uint8_t> short_frame{0x3b, 0x03, 0x10, 0x00, 0x01};
    try {
        static_cast<void>(cel::decode_aux_frame(short_frame));
        FAIL("a five-byte frame decoded");
    } catch (const std::invalid_argument& error) {
        CHECK(contains(error.what(), "invalid size"));
    }
    // 33 bytes, otherwise well formed (length 30, valid checksum).
    std::vector<std::uint8_t> long_frame{0x3b, 30, 0x10, 0x00, 0x01};
    long_frame.resize(32, 0x00);
    unsigned int sum = 0;
    for (std::size_t i = 1; i < long_frame.size(); ++i) sum += long_frame[i];
    long_frame.push_back(static_cast<std::uint8_t>(0U - sum));
    REQUIRE(long_frame.size() == 33);
    CHECK_THROWS_AS(cel::decode_aux_frame(long_frame), std::invalid_argument);
}

// ---------------------------------------------------------------------------------------------------------------------
// Argument and connection checks
// ---------------------------------------------------------------------------------------------------------------------

TEST_CASE("Celestron CGX - members the other cases skip answer NotConnected while disconnected",
          "[celestron][cgx][telescope][mutation]") {
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, site_info("/dev/null"));
    constexpr double kSidereal = 15.0411 / 3600.0;
    auto& d = *driver;
    require_alpaca_error([&] { static_cast<void>(d.get_alignment_mode()); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { static_cast<void>(d.get_equatorial_system()); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { static_cast<void>(d.get_destination_side_of_pier(1.0, 10.0)); },
                         AlpacaError::NotConnected);
    require_alpaca_error([&] { d.set_guide_rate({kSidereal * 0.5, kSidereal * 0.5}); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.set_site_elevation(100.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.set_target_declination(10.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.set_utc_date(std::chrono::system_clock::now()); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { static_cast<void>(d.get_axis_rate_range(0)); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { static_cast<void>(d.get_axis_rate_ranges(0)); }, AlpacaError::NotConnected);
    // A driver without a site: the connection check still comes before the site check.
    cel::CelestronCgxConnectionInfo no_site;
    no_site.port_path = "/dev/null";
    auto unsited = alpacacore::test::create_cgx_telescope_poll_held(1, no_site);
    require_alpaca_error([&] { unsited->sync_to_coordinates(1.0, 10.0); }, AlpacaError::NotConnected);
}

TEST_CASE("Celestron CGX - an unknown motor model left from the last session never outranks NotConnected",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.mount.set_motor_identity(kRa, {7, 17, 0, 25}, {0x17, 0x89});
    rig.mount.set_motor_identity(kDec, {7, 17, 0, 25}, {0x17, 0x88});
    rig.connect();
    REQUIRE(rig.driver->get_name() == "Celestron Telescope");
    rig.driver->set_connected(false);
    auto& d = *rig.driver;
    require_alpaca_error([&] { d.set_tracking(true); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.pulse_guide(0, 100); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.find_home(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.slew_to_coordinates_async(1.0, 10.0); }, AlpacaError::NotConnected);
}

TEST_CASE("Celestron CGX - range checks take their end values and refuse the first value past them",
          "[celestron][cgx][telescope][mutation]") {
    auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, site_info("/dev/null"));
    auto& d = *driver;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    constexpr double kSidereal = 15.0411 / 3600.0;
    require_alpaca_error([&] { d.set_guide_rate({kSidereal * 0.5, -kSidereal}); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_guide_rate({-kSidereal, kSidereal * 0.5}); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_aperture_diameter(nan); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_aperture_diameter(0.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.set_focal_length(nan); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_focal_length(0.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.set_slew_settle_time(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.set_slew_settle_time(300); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.set_site_elevation(nan); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_site_elevation(-300.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.set_site_elevation(10000.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.move_axis(2, 0.0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.move_axis(1, 4.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.move_axis(1, 4.0001); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { static_cast<void>(d.get_axis_rate_range(2)); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { static_cast<void>(d.get_axis_rate_ranges(2)); }, AlpacaError::NotConnected);
    // The factory: elevation NaN and aperture NaN are refused, the elevation ends are taken.
    const auto create = [](const std::function<void(cel::CelestronCgxConnectionInfo&)>& edit) {
        auto info = site_info("/dev/null");
        edit(info);
        static_cast<void>(alpacacore::test::create_cgx_telescope_poll_held(0, info));
    };
    require_alpaca_error([&] { create([&](auto& info) { info.site_elevation_meters = nan; }); },
                         AlpacaError::InvalidValue);
    require_alpaca_error([&] { create([&](auto& info) { info.aperture_diameter_meters = nan; }); },
                         AlpacaError::InvalidValue);
    CHECK_NOTHROW(create([](auto& info) { info.site_elevation_meters = -300.0; }));
    CHECK_NOTHROW(create([](auto& info) { info.site_elevation_meters = 10000.0; }));
}

TEST_CASE("Celestron CGX - connected: the aperture is stored, unsupported writes refuse and only known actions are",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect();
    auto& d = *rig.driver;
    d.set_aperture_diameter(0.25);
    CHECK(d.get_aperture_diameter() == 0.25);
    require_alpaca_error([&] { d.set_declination_rate(0.0); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { d.slew_to_alt_az(45.0, 180.0); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { d.slew_to_alt_az_async(45.0, 180.0); }, AlpacaError::MethodNotImplemented);
    CHECK(d.can_action("findhomeissensorsearch"));
    CHECK_FALSE(d.can_action("bogus"));
}

TEST_CASE("Celestron CGX - an unknown motor model refuses motion naming the model, and the log names both IDs",
          "[celestron][cgx][telescope][mutation]") {
    alpacacore::test::CaseLog log;  // owns its lines, so a worker still holding the sink outlives no local
    const auto logged = [&](const std::string& part) { return log.count(part) > 0; };
    {
        CbRig rig;
        rig.mount.set_motor_identity(kRa, {7, 17, 0, 25}, {0x17, 0x89});
        rig.mount.set_motor_identity(kDec, {7, 17, 0, 25}, {0x17, 0x88});
        rig.connect();
        CHECK(logged("Motors report model RA 0x1789, Dec 0x1788"));
        for (const auto& motion : std::vector<std::function<void()>>{
                 [&] { rig.driver->set_tracking(true); },
                 [&] { rig.driver->pulse_guide(0, 100); },
                 [&] { rig.driver->slew_to_coordinates_async(1.0, 10.0); },
             }) {
            std::string message;
            CHECK(error_code_of(motion, &message) == AlpacaError::InvalidOperation);
            CHECK(contains(message, "unknown model"));
        }
    }
    {
        CbRig rig;
        rig.mount.set_motor_identity(kRa, {7, 17, 0, 25}, {0x17, 0x88});
        rig.mount.set_motor_identity(kDec, {7, 17, 0, 25}, {0x17, 0x88});
        rig.connect();
        CHECK_FALSE(logged("CGX-L model"));
    }
    {
        CbRig rig;
        rig.mount.set_motor_identity(kRa, {7, 17, 0, 25}, {0x18, 0x02});
        rig.mount.set_motor_identity(kDec, {7, 17, 0, 25}, {0x18, 0x02});
        rig.connect();
        CHECK(logged("Motors report CGX-L model RA 0x1802, Dec 0x1802"));
    }
}

TEST_CASE("Celestron CGX - a failed async connect is logged under the transport's tag",
          "[celestron][cgx][telescope][mutation]") {
    std::mutex mutex;
    std::vector<std::string> tags;
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Error,
        [&](alpacacore::logging::LogLevel, std::string_view tag, std::string_view message) {
            if (!contains(std::string(message), "Connection task failed")) return;
            std::lock_guard<std::mutex> lock(mutex);
            tags.emplace_back(tag);
        });
    auto usb = site_info("/dev/nonexistent-cgx-port");
    {
        auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, usb);
        driver->connect();
        REQUIRE(wait_until([&] {
            std::lock_guard<std::mutex> lock(mutex);
            return !tags.empty();
        }));
    }
    auto tcp = site_info("");
    tcp.host = "127.0.0.1";
    tcp.tcp_port = 1;
    {
        auto driver = alpacacore::test::create_cgx_telescope_poll_held(0, tcp);
        driver->connect();
        REQUIRE(wait_until([&] {
            std::lock_guard<std::mutex> lock(mutex);
            return tags.size() >= 2;
        }));
    }
    std::lock_guard<std::mutex> lock(mutex);
    CHECK(tags[0] == "Celestron CGX USB");
    CHECK(tags[1] == "Celestron CGX TCP");
}

// ---------------------------------------------------------------------------------------------------------------------
// Connect and disconnect
// ---------------------------------------------------------------------------------------------------------------------

TEST_CASE("Celestron CGX - Connect on a live link sends nothing, and a second Disconnect sends no stop",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect();
    rig.home();
    const int versions = rig.mount.count_command(kRa, 0xfe);
    rig.driver->set_connected(true);
    CHECK(rig.mount.count_command(kRa, 0xfe) == versions);
    CHECK(rig.driver->get_at_home());
    REQUIRE(rig.driver->get_device_firmware().has_value());
    rig.driver->set_connected(false);
    CHECK_FALSE(rig.driver->get_device_firmware().has_value());
    const int stops = rig.mount.count_command(kRa, 0x24);
    rig.driver->set_connected(false);
    CHECK(rig.mount.count_command(kRa, 0x24) == stops);
}

TEST_CASE("Celestron CGX - a fresh Connect asks for FindHome and keeps no client clock offset",
          "[celestron][cgx][telescope][mutation]") {
    alpacacore::test::CaseLog log;  // owns its lines, so a worker still holding the sink outlives no local
    CbRig rig;
    rig.connect();
    std::string message;
    CHECK(error_code_of([&] { static_cast<void>(rig.driver->get_right_ascension()); }, &message) ==
          AlpacaError::DriverException);
    CHECK(contains(message, "run FindHome"));
    CHECK(rig.driver->get_utc_date() == std::chrono::system_clock::time_point{std::chrono::seconds(1700000000)});
    CHECK(log.count("Host clock was stepped") == 0);
}

TEST_CASE("Celestron CGX - Disconnect ends the state poll before it closes the session",
          "[celestron][cgx][telescope][mutation]") {
    alpacacore::test::FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    clock.set_sleeps_advance(true);
    // The real poll, on the fake clock.
    std::unique_ptr<alpacacore::TelescopeDriver> driver =
        cel::create_celestron_cgx_telescope(0, site_info(mount.slave_path()), clock);
    alpacacore::test::CgxClockCleanup cleanup{driver, clock};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(1, 2s));
    driver->set_connected(false);
    const int reads = mount.count_command(kRa, 0x01);
    for (int i = 0; i < 4; ++i) {
        clock.advance(250ms);
        static_cast<void>(clock.wait_for_woken_settled(200ms));
    }
    CHECK(mount.count_command(kRa, 0x01) == reads);
}

TEST_CASE("Celestron CGX - a link lost to silence reports no poll answer, and Disconnect sends it no stop",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect();
    rig.home();
    rig.clock.advance(31s);
    require_alpaca_error([&] { static_cast<void>(rig.driver->get_right_ascension()); }, AlpacaError::NotConnected);
    CHECK(rig.driver->get_link_fault() == "no answer to the state poll");
    const int stops = rig.mount.count_command(kRa, 0x24);
    rig.driver->set_connected(false);
    CHECK(rig.mount.count_command(kRa, 0x24) == stops);
    CHECK(cel::consume_link_lost_at_for_testing(*rig.driver).has_value());
}

TEST_CASE("Celestron CGX - a Disconnect whose stop is not verified fails and releases the port",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect();
    rig.mount.set_stop_completion_reads(100000);
    require_alpaca_error([&] { rig.driver->set_connected(false); }, AlpacaError::DriverException);
    rig.mount.set_stop_completion_reads(0);
    cel::CelestronCgxProtocol next("second CGX");
    CHECK_NOTHROW(next.connect_serial(rig.mount.slave_path()));
}

TEST_CASE("Celestron CGX - a reconnect that keeps the reference owes no tracking restore to AbortSlew",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect();
    rig.home();
    rig.driver->set_connected(false);
    rig.connect();
    REQUIRE(rig.driver->get_at_home());  // the reference was kept
    REQUIRE_FALSE(rig.driver->get_tracking());
    rig.driver->abort_slew();
    REQUIRE(wait_until([&] { return rig.idle(); }));
    CHECK_FALSE(rig.driver->get_tracking());
}

TEST_CASE("Celestron CGX - the reconnect checkpoint settles on a two-count jitter and refuses a moving Dec",
          "[celestron][cgx][telescope][mutation]") {
    SECTION("a two-count jitter on both axes is still") {
        CbRig rig;
        rig.mount.set_label_read_offsets(kRa, alternating(2, 200));
        rig.mount.set_label_read_offsets(kDec, alternating(2, 200));
        rig.connect();
        rig.home();
        CHECK_NOTHROW(rig.driver->set_connected(false));
        rig.connect();
        CHECK(rig.driver->get_at_home());
    }
    SECTION("a Dec moving three counts a read never settles") {
        CbRig rig;
        std::vector<std::int32_t> moving;
        for (int i = 0; i < 200; ++i) moving.push_back(3 * i);
        rig.mount.set_label_read_offsets(kDec, moving);
        rig.connect();
        rig.home();
        std::string message;
        CHECK(error_code_of([&] { rig.driver->set_connected(false); }, &message) == AlpacaError::DriverException);
        CHECK(contains(message, "did not settle for reference continuity"));
    }
}

// ---------------------------------------------------------------------------------------------------------------------
// Served altitude and azimuth
// ---------------------------------------------------------------------------------------------------------------------

TEST_CASE("Celestron CGX - Altitude and Azimuth follow the served RA, Dec and sidereal time",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect();
    rig.home();
    constexpr double k = std::numbers::pi / 180.0;
    constexpr auto turn = static_cast<double>(cel::kCgxEncoderStepsPerRevolution);
    const auto pose = [&](double ra_axis_hours, double dec_axis_degrees) {
        rig.mount.set_encoder_position(
            kRa, static_cast<std::uint32_t>(std::llround(cel::kCgxRaHomeEncoder + ra_axis_hours / 24.0 * turn)));
        rig.mount.set_encoder_position(
            kDec, static_cast<std::uint32_t>(std::llround(cel::kCgxDecHomeEncoder + dec_axis_degrees / 360.0 * turn)));
        rig.poll();
    };
    // Normal side, hour angle 6 h + RA axis: east (-2 h) and west (+2 h) at Dec 30.
    for (const double ra_axis : {-8.0, -4.0}) {
        pose(ra_axis, 60.0);
        const double ra = rig.driver->get_right_ascension();
        const double dec = rig.driver->get_declination();
        const double ha = (rig.driver->get_sidereal_time() - ra) * 15.0 * k;
        const double expected_altitude = std::asin(std::sin(dec * k) * std::sin(kLatitude * k) +
                                                   std::cos(dec * k) * std::cos(kLatitude * k) * std::cos(ha)) /
                                         k;
        double expected_azimuth = std::atan2(-std::cos(dec * k) * std::sin(ha),
                                             std::sin(dec * k) * std::cos(kLatitude * k) -
                                                 std::cos(dec * k) * std::sin(kLatitude * k) * std::cos(ha)) /
                                  k;
        if (expected_azimuth < 0.0) expected_azimuth += 360.0;
        INFO("RA axis " << ra_axis << " h");
        CHECK(std::abs(rig.driver->get_altitude() - expected_altitude) < 1e-6);
        CHECK(std::abs(rig.driver->get_azimuth() - expected_azimuth) < 1e-6);
        CHECK(rig.driver->get_azimuth() >= 0.0);
        CHECK(rig.driver->get_azimuth() < 360.0);
    }
    // On the meridian (hour angle exactly 0) north of the zenith the azimuth is north, not 360.
    pose(-6.0, 30.0);
    CHECK(rig.driver->get_azimuth() < 1.0);
}

// ---------------------------------------------------------------------------------------------------------------------
// Tracking writes, stops and the tracking restore
// ---------------------------------------------------------------------------------------------------------------------

TEST_CASE("Celestron CGX - a tracking acknowledgement with a payload fails Tracking and leaves it off",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect();
    rig.home();
    rig.mount.ack_next_with_payload(kRa, 0x06, {0x01});
    require_alpaca_error([&] { rig.driver->set_tracking(true); }, AlpacaError::DriverException);
    CHECK_FALSE(rig.driver->get_tracking());
}

TEST_CASE("Celestron CGX - a stop acknowledgement with a payload is sent again",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect();
    rig.home();
    const int ra = rig.mount.count_command(kRa, 0x24);
    const int dec = rig.mount.count_command(kDec, 0x24);
    rig.mount.ack_next_with_payload(kRa, 0x24, {0x01});
    rig.driver->abort_slew();
    REQUIRE(wait_until([&] { return rig.idle(); }));
    CHECK(rig.mount.count_command(kRa, 0x24) == ra + 2);
    CHECK(rig.mount.count_command(kDec, 0x24) == dec + 2);
}

TEST_CASE("Celestron CGX - AtPark raises a stop whose tracking restore failed",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect_home_track();
    rig.mount.ack_next_with_payload(kRa, 0x06, {});      // the stop's zero rate (#3908), as usual
    rig.mount.ack_next_with_payload(kRa, 0x06, {0x01});  // the restore
    rig.driver->abort_slew();
    REQUIRE(wait_until([&] { return rig.slewing_raises(); }));
    require_alpaca_error([&] { static_cast<void>(rig.driver->get_at_park()); }, AlpacaError::DriverException);
}

TEST_CASE("Celestron CGX - AbortSlew restores tracking only when it was on or a slew owed it",
          "[celestron][cgx][telescope][mutation]") {
    const auto abort_and_wait = [](CbRig& rig) {
        rig.driver->abort_slew();
        REQUIRE(wait_until([&] { return rig.idle(); }));
    };
    SECTION("after FindHome") {
        CbRig rig;
        rig.connect();
        rig.home();
        abort_and_wait(rig);
        CHECK_FALSE(rig.driver->get_tracking());
    }
    SECTION("after a completed slew and Tracking off") {
        CbRig rig;
        rig.connect_home_track();
        rig.slew(rig.ra_at_hour_angle(1.0), 40.0);
        rig.driver->set_tracking(false);
        abort_and_wait(rig);
        CHECK_FALSE(rig.driver->get_tracking());
    }
    SECTION("after an AbortSlew that restored it and Tracking off") {
        CbRig rig;
        rig.connect_home_track();
        abort_and_wait(rig);
        REQUIRE(rig.driver->get_tracking());
        rig.driver->set_tracking(false);
        abort_and_wait(rig);
        CHECK_FALSE(rig.driver->get_tracking());
    }
    SECTION("after a slew whose GOTO was refused and Tracking off") {
        CbRig rig;
        rig.connect_home_track();
        rig.mount.ack_next_with_payload(kRa, 0x02, {0x01});
        require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(rig.ra_at_hour_angle(1.0), 40.0); },
                             AlpacaError::DriverException);
        REQUIRE(rig.driver->get_tracking());  // restored by the failed start
        rig.driver->set_tracking(false);
        abort_and_wait(rig);
        CHECK_FALSE(rig.driver->get_tracking());
    }
}

// ---------------------------------------------------------------------------------------------------------------------
// Sync
// ---------------------------------------------------------------------------------------------------------------------

TEST_CASE("Celestron CGX - Sync writes both labels and refuses a target past the bound",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect();
    rig.home();
    const double ra = rig.driver->get_right_ascension();
    require_alpaca_error([&] { rig.driver->sync_to_coordinates(ra, 80.0); }, AlpacaError::InvalidValue);
    const double target_ra = alpacacore::util::wrap_hours(ra + 0.5);
    rig.driver->sync_to_coordinates(target_ra, 88.0);
    CHECK(std::abs(rig.driver->get_declination() - 88.0) < 1e-3);
    CHECK(std::abs(std::remainder(rig.driver->get_right_ascension() - target_ra, 24.0)) < 1e-3);
}

TEST_CASE("Celestron CGX - Sync settles and verifies its labels through a two-count jitter on each axis",
          "[celestron][cgx][telescope][mutation]") {
    for (const std::uint8_t axis : {kRa, kDec}) {
        INFO("axis " << int(axis));
        CbRig rig;
        // Copied into the fake's reads at each label write: FindHome's, then Sync's own.
        rig.mount.set_label_read_offsets(axis, alternating(2, 200));
        rig.connect();
        rig.home();
        const double ra = rig.driver->get_right_ascension();
        CHECK_NOTHROW(rig.driver->sync_to_coordinates(alpacacore::util::wrap_hours(ra + 0.5), 89.0));
    }
}

TEST_CASE("Celestron CGX - after a Sync, a lost reference asks for FindHome; after a failed Sync, for a Sync",
          "[celestron][cgx][telescope][mutation]") {
    SECTION("a session fault after a good Sync") {
        CbRig rig;
        rig.connect();
        rig.home();
        rig.driver->sync_to_coordinates(alpacacore::util::wrap_hours(rig.driver->get_right_ascension() + 0.5), 89.0);
        rig.mount.corrupt_next_reply_checksum();
        rig.poll();  // fails: the session changes
        rig.poll();  // a matched reply: the link is healthy again
        std::string message;
        CHECK(error_code_of([&] { static_cast<void>(rig.driver->get_right_ascension()); }, &message) ==
              AlpacaError::DriverException);
        CHECK(contains(message, "run FindHome"));
    }
    SECTION("a Sync whose labels do not read back") {
        CbRig rig;
        rig.connect();
        rig.home();
        rig.mount.set_label_read_offsets(kRa, std::vector<std::int32_t>(200, 100));
        require_alpaca_error(
            [&] {
                rig.driver->sync_to_coordinates(alpacacore::util::wrap_hours(rig.driver->get_right_ascension() + 0.5),
                                                89.0);
            },
            AlpacaError::DriverException);
        std::string message;
        CHECK(error_code_of([&] { static_cast<void>(rig.driver->get_right_ascension()); }, &message) ==
              AlpacaError::DriverException);
        CHECK(contains(message, "needs SyncToCoordinates"));
    }
}

// ---------------------------------------------------------------------------------------------------------------------
// FindHome, Park and slews
// ---------------------------------------------------------------------------------------------------------------------

TEST_CASE("Celestron CGX - a FindHome in flight or cancelled leaves no reference and asks for FindHome",
          "[celestron][cgx][telescope][mutation]") {
    const auto asks_for_findhome = [](CbRig& rig) {
        std::string message;
        CHECK(error_code_of([&] { static_cast<void>(rig.driver->get_right_ascension()); }, &message) ==
              AlpacaError::DriverException);
        CHECK(contains(message, "run FindHome"));
    };
    CbRig rig;
    rig.connect();
    rig.home();
    rig.mount.set_auto_complete_motions(false);
    rig.driver->find_home();
    REQUIRE(rig.driver->get_slewing());
    asks_for_findhome(rig);
    rig.driver->abort_slew();
    REQUIRE(wait_until([&] { return rig.idle(); }));
    asks_for_findhome(rig);
}

TEST_CASE("Celestron CGX - FindHome at latitude 0 takes the northern frame", "[celestron][cgx][telescope][mutation]") {
    CbRig rig(true, [](auto& info) { info.site_latitude_degrees = 0.0; });
    rig.connect();
    rig.home();
    CHECK(rig.driver->get_declination() > 89.0);
}

TEST_CASE("Celestron CGX - AtHome reads false while a slew from home runs", "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect_home_track();
    rig.mount.set_auto_complete_motions(false);
    rig.driver->slew_to_coordinates_async(rig.ra_at_hour_angle(1.0), 40.0);
    REQUIRE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_home());
}

TEST_CASE("Celestron CGX - SlewToTargetAsync slews to the set target", "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect_home_track();
    rig.driver->set_target_right_ascension(rig.ra_at_hour_angle(1.0));
    rig.driver->set_target_declination(30.0);
    rig.driver->slew_to_target_async();
    REQUIRE(wait_until([&] { return rig.idle(); }));
    CHECK(rig.driver->get_target_declination() == 30.0);
    CHECK(std::abs(rig.driver->get_declination() - 30.0) < 1e-3);
}

TEST_CASE("Celestron CGX - Disconnect during a GOTO, its settle or a home settle stops the axes from the body too",
          "[celestron][cgx][telescope][mutation]") {
    SECTION("the GOTO") {
        CbRig rig;
        rig.connect_home_track();
        rig.mount.set_auto_complete_motions(false);
        rig.driver->slew_to_coordinates_async(rig.ra_at_hour_angle(1.0), 40.0);
        REQUIRE(rig.clock.wait_for_waiters(1, 2s));
        const int stops = rig.mount.count_command(kRa, 0x24);
        rig.driver->set_connected(false);
        CHECK(rig.mount.count_command(kRa, 0x24) == stops + 2);
    }
    SECTION("the slew settle") {
        CbRig rig;
        rig.connect_home_track();
        rig.driver->set_slew_settle_time(5);
        rig.driver->slew_to_coordinates_async(rig.ra_at_hour_angle(1.0), 40.0);
        REQUIRE(rig.clock.wait_for_waiters(1, 2s));
        const int stops = rig.mount.count_command(kRa, 0x24);
        rig.driver->set_connected(false);
        CHECK(rig.mount.count_command(kRa, 0x24) == stops + 2);
    }
    SECTION("the home settle") {
        CbRig rig;
        rig.connect();
        rig.driver->set_slew_settle_time(5);
        rig.driver->find_home();
        REQUIRE(rig.clock.wait_for_waiters(1, 2s));
        const int stops = rig.mount.count_command(kRa, 0x24);
        rig.driver->set_connected(false);
        CHECK(rig.mount.count_command(kRa, 0x24) == stops + 2);
    }
}

TEST_CASE("Celestron CGX - while Unpark is pending, AtPark reads the park state and Park returns at once",
          "[celestron][cgx][telescope][mutation]") {
    alpacacore::test::Latch latch;
    CbRig rig;
    alpacacore::test::ReleaseLatchOnExit release{latch};
    rig.connect();
    rig.driver->park();
    REQUIRE(wait_until([&] { return rig.idle() && rig.driver->get_at_park(); }));
    // An Unpark whose stop is never verified leaves the mount parked with unverified motion.
    rig.mount.set_stop_completion_reads(100000);
    rig.driver->unpark();
    REQUIRE(wait_until([&] { return rig.slewing_raises(); }));
    rig.mount.set_stop_completion_reads(0);
    cel::cgx_seams_for_testing(*rig.driver).stop_spawn.set(alpacacore::test::spawn_held_by(latch));
    rig.driver->unpark();
    CHECK(rig.driver->get_at_park());
    CHECK_NOTHROW(rig.driver->park());
    latch.release();
    REQUIRE(wait_until([&] { return rig.idle(); }));
    CHECK_FALSE(rig.driver->get_at_park());
}

// ---------------------------------------------------------------------------------------------------------------------
// Stop verification
// ---------------------------------------------------------------------------------------------------------------------

TEST_CASE("Celestron CGX - an unverified AbortSlew names the first busy axis and leaves Tracking writable",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect();
    rig.home();
    rig.mount.set_stop_completion_reads(100000);
    rig.driver->abort_slew();
    REQUIRE(wait_until([&] { return rig.slewing_raises(); }));
    CHECK(contains(rig.slewing_message(), "RA slew_done=0 home_done=1 guide_active=0"));
    rig.mount.set_stop_completion_reads(0);
    CHECK_NOTHROW(rig.driver->set_tracking(false));
}

TEST_CASE("Celestron CGX - an AbortSlew stop verifies through a one-count creep on both axes under the stillness bound",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect();
    rig.home();
    rig.mount.set_post_stop_motion_reads(kRa, 100000, 1);
    rig.mount.set_post_stop_motion_reads(kDec, 100000, 1);
    rig.driver->abort_slew();
    REQUIRE(wait_until([&] { return rig.idle() || rig.slewing_raises(); }));
    CHECK(rig.idle());
    rig.mount.set_post_stop_motion_reads(kRa, 0, 0);
    rig.mount.set_post_stop_motion_reads(kDec, 0, 0);
}

// A driver destroyed right after an AbortSlew: the destructor cancels the stop body, which takes the free transition
// lock and must leave the axes to the stop of the teardown.
// Falsified by: celestron_cgx_telescope_driver.cpp run_stop_operation() dropping the stop_reason() check after the
// transition lock, (the mount gets the abort's whole stop sequence on top of the disconnect's).
TEST_CASE("Celestron CGX - a stop body the destructor cancels before it runs sends no stop of its own",
          "[celestron][cgx][telescope][mutation]") {
    std::atomic<bool> held{false};
    CbRig rig;
    rig.connect();
    cel::cgx_seams_for_testing(*rig.driver).stop_start.set([&held](alpacacore::util::OperationContext& context) {
        held = true;
        CHECK_FALSE(context.wait_for(1h));
    });
    const int ra_stops = rig.mount.count_command(kRa, 0x24);
    const int dec_stops = rig.mount.count_command(kDec, 0x24);
    rig.driver->abort_slew();
    rig.driver.reset();
    CHECK(held);  // the body waited there, so the cancel came before its stop
    CHECK(rig.mount.count_command(kRa, 0x24) == ra_stops + 1);
    CHECK(rig.mount.count_command(kDec, 0x24) == dec_stops + 1);
}

// Falsified by: celestron_cgx_telescope_driver.cpp get_slewing() dropping both `|| stop_slot_.running()`, (Slewing
// reads false while the stop worker is still returning and every new motion is refused).
TEST_CASE("Celestron CGX - site writes are refused until the stop worker returns",
          "[celestron][cgx][telescope][mutation]") {
    alpacacore::test::Latch latch;
    CbRig rig;
    alpacacore::test::ReleaseLatchOnExit release{latch};
    rig.connect();
    rig.home();
    cel::cgx_seams_for_testing(*rig.driver).stop_completion.set([&] { latch.block(); });
    rig.driver->abort_slew();
    REQUIRE(latch.wait_entered());
    // The write gives the worker 100 ms to return (#3621).
    require_alpaca_error(
        [&] { alpacacore::test::call_stepping(rig.clock, [&] { rig.driver->set_site_latitude(46.0); }); },
        AlpacaError::InvalidOperation);
    CHECK(rig.driver->get_slewing());  // the stop is verified, its worker has not returned
    latch.release();
    REQUIRE(wait_until([&] { return rig.idle(); }));
    cel::cgx_seams_for_testing(*rig.driver).stop_completion.set(nullptr);
    CHECK_NOTHROW(rig.driver->set_site_latitude(46.0));
}

// Falsified by: celestron_cgx_telescope_driver.cpp MotionTransition() dropping `if (!supersede_motion &&
// ...running())`, (a Tracking write reaches the RA motor in the middle of a GOTO).
TEST_CASE("Celestron CGX - a Tracking write during a GOTO is refused and sends nothing",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect_home_track();
    rig.mount.set_auto_complete_motions(false);
    rig.driver->slew_to_coordinates_async(rig.ra_at_hour_angle(1.0), 40.0);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    const int writes = rig.mount.count_command(kRa, 0x06);
    std::string message;
    CHECK(error_code_of([&] { rig.driver->set_tracking(false); }, &message) == AlpacaError::InvalidOperation);
    CHECK(message == "Celestron CGX is already moving");
    CHECK(rig.mount.count_command(kRa, 0x06) == writes);
}

TEST_CASE("Celestron CGX - Tracking is unknown while an unacknowledged stop is verified",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig(false);
    rig.connect();
    rig.home();
    for (int attempt = 0; attempt < 3; ++attempt) {
        rig.mount.ack_next_with_payload(kRa, 0x24, {0x01});
        rig.mount.ack_next_with_payload(kDec, 0x24, {0x01});
    }
    rig.mount.set_stop_completion_reads(100000);
    rig.driver->abort_slew();
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));  // the verification's 20 ms sleep
    require_alpaca_error([&] { static_cast<void>(rig.driver->get_tracking()); }, AlpacaError::DriverException);
    rig.mount.set_stop_completion_reads(0);
    rig.clock.set_sleeps_advance(true);
    rig.clock.advance(20ms);
    REQUIRE(wait_until([&] { return rig.idle() || rig.slewing_raises(); }));
}

TEST_CASE("Celestron CGX - a stop verification keeps the first read failure, not the desync after it",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect();
    rig.home();
    alpacacore::test::MotionWorker stop;
    cel::cgx_seams_for_testing(*rig.driver).stop_spawn.set(stop.spawn());
    rig.mount.drop_next_reply(kRa, 0x13, true);
    rig.driver->abort_slew();
    REQUIRE(wait_until([&] { return stop.state->exited.load(); }, 5s));
    // Slewing raises the link fault first; a poll's matched reply clears it, and the stop's own failure shows.
    rig.poll();
    const std::string message = rig.slewing_message();
    INFO(message);
    CHECK(contains(message, "timed out"));
    CHECK_FALSE(contains(message, "previously"));
}

// ---------------------------------------------------------------------------------------------------------------------
// PulseGuide
// ---------------------------------------------------------------------------------------------------------------------

TEST_CASE("Celestron CGX - a pulse whose first packet lost its acknowledgement hands its axis back when it ends",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect_home_track();
    rig.mount.ack_next_with_payload(kDec, 0x26, {0x01});
    CHECK(error_code_of([&] { rig.driver->pulse_guide(0, 100); }) != 0);
    REQUIRE(wait_until([&] { return !rig.driver->get_is_pulse_guiding(); }));
    CHECK_NOTHROW(rig.driver->pulse_guide(0, 100));
}

TEST_CASE("Celestron CGX - a long pulse runs past five seconds and a failed one refuses each Tracking write alike",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect_home_track();
    rig.mount.set_auto_complete_motions(false);
    rig.mount.set_hold_guide_until_completed(true);
    rig.driver->pulse_guide(2, 25500);
    // The packet stays active: 6 s in, a 25.5 s pulse is still guiding.
    for (int step = 0; step < 60; ++step) {
        REQUIRE(rig.clock.wait_for_waiters(1, 2s));
        rig.clock.advance(100ms);
        REQUIRE(rig.clock.wait_for_woken_settled(2s));
    }
    CHECK(rig.driver->get_is_pulse_guiding());
    // Past its whole length plus 5 s the body gives up and keeps the failure.
    for (int step = 0; step < 80 && rig.clock.wait_for_waiters(1, 500ms); ++step) {
        rig.clock.advance(500ms);
        REQUIRE(rig.clock.wait_for_woken_settled(2s));
    }
    REQUIRE(wait_until([&] {
        return error_code_of([&] { static_cast<void>(rig.driver->get_is_pulse_guiding()); }) ==
               AlpacaError::DriverException;
    }));
    rig.mount.set_hold_guide_until_completed(false);
    rig.mount.complete_axis_guide(kRa);
    for (int call = 0; call < 2; ++call) {
        std::string message;
        CHECK(error_code_of([&] { rig.driver->set_tracking(false); }, &message) == AlpacaError::DriverException);
        CHECK(contains(message, "did not finish cleanly"));
    }
}

// ---------------------------------------------------------------------------------------------------------------------
// MotionTransition's guide handoff
// ---------------------------------------------------------------------------------------------------------------------

TEST_CASE("Celestron CGX - a PulseGuide during a Tracking write's guide handoff is refused",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect_home_track();
    int code = -1;
    std::string message;
    bool ran = false;
    cel::cgx_seams_for_testing(*rig.driver).drain.set([&] {
        if (ran) return;
        ran = true;
        code = error_code_of([&] { rig.driver->pulse_guide(0, 100); }, &message);
    });
    rig.driver->set_tracking(true);
    cel::cgx_seams_for_testing(*rig.driver).drain.set(nullptr);
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK(contains(message, "changing motion ownership"));
}

TEST_CASE("Celestron CGX - a guide handoff that throws leaves later commands accepted",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect_home_track();
    bool thrown = false;
    cel::cgx_seams_for_testing(*rig.driver).drain.set([&] {
        if (thrown) return;
        thrown = true;
        throw std::runtime_error("handoff failed");
    });
    CHECK_THROWS(rig.driver->set_tracking(false));
    cel::cgx_seams_for_testing(*rig.driver).drain.set(nullptr);
    CHECK_NOTHROW(rig.driver->set_tracking(false));
}

TEST_CASE("Celestron CGX - a guide handoff that throws after an AbortSlew keeps the stop's transition",
          "[celestron][cgx][telescope][mutation]") {
    alpacacore::test::Latch latch;
    CbRig rig;
    alpacacore::test::ReleaseLatchOnExit release{latch};
    rig.connect_home_track();
    cel::cgx_seams_for_testing(*rig.driver).stop_spawn.set(alpacacore::test::spawn_held_by(latch));
    bool thrown = false;
    cel::cgx_seams_for_testing(*rig.driver).drain.set([&] {
        if (thrown) return;
        thrown = true;
        rig.driver->abort_slew();
        throw std::runtime_error("handoff failed");
    });
    CHECK_THROWS(rig.driver->set_tracking(true));
    cel::cgx_seams_for_testing(*rig.driver).drain.set(nullptr);
    std::string message;
    CHECK(error_code_of([&] { rig.driver->pulse_guide(0, 100); }, &message) == AlpacaError::InvalidOperation);
    CHECK(contains(message, "changing motion ownership"));
    latch.release();
    REQUIRE(wait_until([&] { return rig.idle(); }));
}

// ---------------------------------------------------------------------------------------------------------------------
// Meridian flips and home searches
// ---------------------------------------------------------------------------------------------------------------------

TEST_CASE("Celestron CGX - a flip whose home route never starts asks for FindHome, or for Sync after one",
          "[celestron][cgx][telescope][mutation]") {
    const auto failed_flip = [](CbRig& rig) {
        rig.driver->set_tracking(true);
        rig.mount.set_inert_home_starts(kRa, 1);
        require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(rig.ra_at_hour_angle(-1.0), 40.0); },
                             AlpacaError::DriverException);
        std::string message;
        CHECK(error_code_of([&] { static_cast<void>(rig.driver->get_right_ascension()); }, &message) ==
              AlpacaError::DriverException);
        return message;
    };
    SECTION("after FindHome") {
        CbRig rig;
        rig.connect();
        rig.home();
        CHECK(contains(failed_flip(rig), "run FindHome"));
    }
    SECTION("after a Sync") {
        CbRig rig;
        rig.connect();
        rig.home();
        rig.driver->sync_to_coordinates(alpacacore::util::wrap_hours(rig.driver->get_right_ascension() + 0.5), 89.0);
        CHECK(contains(failed_flip(rig), "needs SyncToCoordinates"));
    }
}

TEST_CASE("Celestron CGX - Slewing reads true while FindHome or a flip waits for its home search to start",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig(false);
    rig.connect();
    for (const bool flip : {false, true}) {
        INFO((flip ? "flip" : "FindHome"));
        if (flip) {
            rig.home();
            rig.driver->set_tracking(true);
        }
        rig.mount.set_inert_home_starts(kRa, 1);
        auto start = std::async(std::launch::async, [&] {
            return error_code_of([&] {
                if (flip)
                    rig.driver->slew_to_coordinates_async(rig.ra_at_hour_angle(-1.0), 40.0);
                else
                    rig.driver->find_home();
            });
        });
        const bool parked = rig.clock.wait_for_waiters(1, 2s);  // the start confirmation's 20 ms sleep
        CHECK(parked);
        if (parked) CHECK(rig.driver->get_slewing());
        alpacacore::test::drain_cgx_clock_task(start, rig.clock);
        CHECK(start.get() == AlpacaError::DriverException);
    }
}

TEST_CASE("Celestron CGX - a flip reads AtHome only between its rebase and its GOTO",
          "[celestron][cgx][telescope][mutation]") {
    std::atomic<bool> sampling{false};
    std::atomic<bool> seen_home{false};
    CbRig rig;
    rig.connect_home_track();
    rig.mount.set_auto_complete_motions(false);
    rig.mount.set_before_request([&] {
        if (!sampling.load()) return;
        bool at_home = false;
        if (error_code_of([&] { at_home = rig.driver->get_at_home(); }) == 0 && at_home) seen_home.store(true);
    });
    rig.driver->slew_to_coordinates_async(rig.ra_at_hour_angle(-1.0), 40.0);
    REQUIRE(wait_until([&] { return rig.mount.axis_homing(kRa) && rig.mount.axis_homing(kDec); }));
    CHECK_FALSE(rig.driver->get_at_home());
    sampling.store(true);
    rig.mount.complete_axis_home(kRa);
    rig.mount.complete_axis_home(kDec);
    for (int step = 0; step < 20 && rig.mount.count_command(kDec, 0x02) == 0; ++step) {
        REQUIRE(rig.clock.wait_for_waiters(1, 2s));
        rig.clock.advance(200ms);
        static_cast<void>(rig.clock.wait_for_woken_settled(2s));
    }
    REQUIRE(rig.mount.count_command(kDec, 0x02) == 1);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));  // the flip GOTO's completion poll
    sampling.store(false);
    rig.mount.set_before_request(nullptr);
    CHECK(seen_home.load());
    CHECK_FALSE(rig.driver->get_at_home());
}

TEST_CASE("Celestron CGX - a flip whose target leaves the pose limits during the home route sends no GOTO",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect_home_track();
    rig.mount.set_auto_complete_motions(false);
    rig.driver->slew_to_coordinates_async(rig.ra_at_hour_angle(-1.0), 40.0);
    REQUIRE(wait_until([&] { return rig.mount.axis_homing(kRa) && rig.mount.axis_homing(kDec); }));
    rig.utc_seconds += 6 * 3600;  // six hours on: the target is 5 h west, past the BeyondPole side's limit
    rig.mount.complete_axis_home(kRa);
    rig.mount.complete_axis_home(kDec);
    // The body may meet the finished home on its first read, or wait a poll period for it.
    REQUIRE(wait_until([&] {
        if (rig.slewing_raises()) return true;
        if (rig.clock.wait_for_waiters(1, 1ms)) rig.clock.advance(200ms);
        return false;
    }));
    CHECK(contains(rig.slewing_message(), "GOTO refused"));
    CHECK(rig.mount.count_command(kRa, 0x02) == 0);
}

TEST_CASE("Celestron CGX - a flip route that fails before its rebase asks for FindHome",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect_home_track();
    rig.mount.set_auto_complete_motions(false);
    rig.driver->slew_to_coordinates_async(rig.ra_at_hour_angle(-1.0), 40.0);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    rig.mount.corrupt_next_reply_checksum();
    rig.clock.advance(200ms);
    // The link error can reach Slewing before the flip worker has finished its stop and reset the reference.
    REQUIRE(wait_until([&] { return rig.slewing_message().starts_with("Celestron CGX motion failed:"); }));
    CHECK(rig.slewing_raises());
    rig.poll();
    rig.poll();
    std::string message;
    CHECK(error_code_of([&] { static_cast<void>(rig.driver->get_right_ascension()); }, &message) ==
          AlpacaError::DriverException);
    CHECK(contains(message, "run FindHome"));
}

TEST_CASE("Celestron CGX - the home travel guard names its axis, takes 270 degrees and drops the reference",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect();
    rig.home();
    rig.mount.set_auto_complete_motions(false);
    rig.driver->find_home();
    // Four quarter turns of RA, one per home poll: 270 degrees is still inside the guard, 360 is not.
    std::uint32_t ra = rig.mount.axis_position(kRa);
    for (int step = 0; step < 4; ++step) {
        REQUIRE(rig.clock.wait_for_waiters(1, 2s));
        ra = (ra + cel::kCgxEncoderStepsPerRevolution / 4) % cel::kCgxEncoderStepsPerRevolution;
        rig.mount.set_encoder_position(kRa, ra);
        rig.clock.advance(200ms);
        static_cast<void>(rig.clock.wait_for_woken_settled(2s));
    }
    REQUIRE(wait_until([&] { return rig.slewing_raises(); }));
    CHECK(contains(rig.slewing_message(), "home travel guard: RA moved 360 deg"));
    std::string message;
    CHECK(error_code_of([&] { static_cast<void>(rig.driver->get_right_ascension()); }, &message) ==
          AlpacaError::DriverException);
    CHECK(contains(message, "run FindHome"));
}

TEST_CASE("Celestron CGX - a re-home is sent once at exactly 90 degrees of travel and a home-done axis is read once",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect();
    rig.home();
    rig.mount.set_auto_complete_motions(false);
    rig.driver->find_home();
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    rig.mount.set_encoder_position(kRa, (rig.mount.axis_position(kRa) + cel::kCgxEncoderStepsPerRevolution / 4) %
                                            cel::kCgxEncoderStepsPerRevolution);
    rig.mount.complete_axis_home(kDec);
    rig.clock.advance(200ms);
    static_cast<void>(rig.clock.wait_for_woken_settled(2s));
    const int dec_reads = rig.mount.count_command(kDec, 0x12);
    // Past the 60 s search bound: RA has gone exactly 90 degrees, so it is re-homed; Dec is home-done.
    for (int step = 0; step < 3; ++step) {
        REQUIRE(rig.clock.wait_for_waiters(1, 2s));
        rig.clock.advance(step == 0 ? 60s : 200ms);
        static_cast<void>(rig.clock.wait_for_woken_settled(2s));
    }
    CHECK_FALSE(rig.slewing_raises());
    CHECK(rig.mount.count_command(kRa, 0x0b) == 3);
    CHECK(rig.mount.count_command(kDec, 0x12) == dec_reads + 1);
}

// ---------------------------------------------------------------------------------------------------------------------
// GOTO arrival and the direction watchdog
// ---------------------------------------------------------------------------------------------------------------------

namespace {

// A slew from home with the GOTO left busy: the case lands each axis where it likes, then lets the body read it.
struct ArrivalRig : CbRig {
    std::uint32_t ra_target = 0;
    std::uint32_t dec_target = 0;
    std::uint32_t dec_zero = cel::kCgxDecHomeEncoder + cel::kCgxEncoderStepsPerRevolution / 4;  // Dec 0.0 exactly

    void start(double dec) {
        connect_home_track();
        start_at(ra_at_hour_angle(1.0), dec);
    }
    void start_at(double ra, double dec) {
        mount.set_auto_complete_motions(false);
        driver->slew_to_coordinates_async(ra, dec);
        ra_target = last_goto(mount, kRa, 0x02);
        dec_target = last_goto(mount, kDec, 0x02);
    }
    void land(std::uint32_t ra, std::uint32_t dec) {
        mount.complete_axis_slew_at(kRa, ra);
        mount.complete_axis_slew_at(kDec, dec);
    }
    // Steps the completion polls until `done`; the body may meet a landed axis before its first wait.
    bool step_until(const std::function<bool()>& done, std::chrono::milliseconds step = 200ms) {
        return alpacacore::test::step_until(clock, done, {.step = step, .limit = 10min, .rendezvous = 20s});
    }
};

}  // namespace

TEST_CASE("Celestron CGX - a Dec error of exactly 3 arcsec has arrived, and an RA-only correction reads only RA",
          "[celestron][cgx][telescope][mutation]") {
    ArrivalRig rig;
    rig.start(3.0 / 3600.0);
    // RA 100 counts (7.7") past its target, Dec exactly at the 3" tolerance (Dec 0.0 for a target of 3").
    rig.land(counts_from(rig.ra_target, 100), rig.dec_zero);
    REQUIRE(rig.step_until([&] { return rig.mount.count_command(kRa, 0x17) == 1; }));
    CHECK(rig.mount.count_command(kDec, 0x17) == 0);
    // While the RA correction runs, Dec has no GOTO in the leg and is not read.
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    const int dec_reads = rig.mount.count_command(kDec, 0x13);
    for (int poll = 0; poll < 3; ++poll) {
        REQUIRE(rig.clock.wait_for_waiters(1, 2s));
        rig.clock.advance(20ms);
        REQUIRE(rig.clock.wait_for_woken_settled(2s));
    }
    CHECK(rig.mount.count_command(kDec, 0x13) == dec_reads);
    rig.mount.complete_axis_slew(kRa);
    REQUIRE(rig.step_until([&] { return rig.idle() || rig.slewing_raises(); }, 20ms));
    CHECK(rig.idle());
    CHECK(rig.mount.count_command(kDec, 0x17) == 0);
}

TEST_CASE("Celestron CGX - a Dec error of exactly one degree is corrected with a slow Dec GOTO",
          "[celestron][cgx][telescope][mutation]") {
    ArrivalRig rig;
    rig.start(1.0);
    rig.land(rig.ra_target, rig.dec_zero);
    rig.mount.set_auto_complete_motions(true);  // the correction lands on its target
    REQUIRE(rig.step_until([&] { return rig.idle() || rig.slewing_raises(); }));
    CHECK(rig.idle());
    CHECK(rig.mount.count_command(kDec, 0x17) == 1);
    CHECK(std::abs(rig.driver->get_declination() - 1.0) < 1e-3);
}

TEST_CASE("Celestron CGX - a failed arrival reports both errors in arcseconds",
          "[celestron][cgx][telescope][mutation]") {
    ArrivalRig rig;
    rig.start(40.0);
    constexpr std::int64_t two_degrees = 93207;
    rig.land(counts_from(rig.ra_target, two_degrees), counts_from(rig.dec_target, two_degrees));
    REQUIRE(rig.step_until([&] { return rig.slewing_raises(); }));
    const auto message = rig.slewing_message();
    INFO(message);
    CHECK(contains(message, "RAErrorArcsec=720"));
    CHECK(contains(message, "DecErrorArcsec=720"));
}

TEST_CASE("Celestron CGX - the GOTO watchdog allows exactly 2000 counts of wrong-way travel",
          "[celestron][cgx][telescope][mutation]") {
    ArrivalRig rig;
    rig.start(40.0);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));  // the first completion poll read the RA distance
    const auto start = rig.mount.axis_position(kRa);
    const auto toward = cel::signed_cgx_encoder_delta(rig.ra_target, start) > 0 ? 1 : -1;
    const auto first = std::abs(cel::signed_cgx_encoder_delta(rig.ra_target, start));
    for (const std::int64_t away : {2000, 2001}) {
        rig.mount.set_encoder_position(kRa, counts_from(start, -toward * away));
        REQUIRE(rig.clock.wait_for_waiters(1, 2s));
        rig.clock.advance(200ms);
        static_cast<void>(rig.clock.wait_for_woken_settled(2s));
    }
    REQUIRE(wait_until([&] { return rig.slewing_raises(); }));
    const auto message = rig.slewing_message();
    INFO(message);
    CHECK(contains(message, std::to_string(first + 2001) + " counts from it"));
}

TEST_CASE("Celestron CGX - a retarget may coast through a still read before it closes on the new target",
          "[celestron][cgx][telescope][mutation]") {
    ArrivalRig rig;
    rig.start(40.0);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    const int reads = rig.mount.count_command(kRa, 0x01);
    rig.driver->slew_to_coordinates_async(rig.ra_at_hour_angle(1.5), 40.0);  // a retarget: the axes may coast
    const auto target = last_goto(rig.mount, kRa, 0x02);
    REQUIRE(wait_until([&] { return rig.mount.count_command(kRa, 0x01) > reads + 1; }));
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    const auto start = rig.mount.axis_position(kRa);
    const auto toward = cel::signed_cgx_encoder_delta(target, start) > 0 ? 1 : -1;
    // A read at the same distance, then 3000 counts away: still inside the 5 degree coast.
    for (const std::int64_t away : {0, 3000}) {
        rig.mount.set_encoder_position(kRa, counts_from(start, -toward * away));
        REQUIRE(rig.clock.wait_for_waiters(1, 2s));
        rig.clock.advance(200ms);
        static_cast<void>(rig.clock.wait_for_woken_settled(2s));
    }
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    CHECK_FALSE(rig.slewing_raises());
}

// ---------------------------------------------------------------------------------------------------------------------
// Odd paths: the clock, the tracking write's first failure, a second AbortSlew, teardown and relink
// ---------------------------------------------------------------------------------------------------------------------

TEST_CASE("Celestron CGX - a host clock step drops the client UTC offset once",
          "[celestron][cgx][telescope][mutation]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    alpacacore::test::CaseLog log;  // owns its lines, so a worker still holding the sink outlives no local
    CbRig rig;
    rig.connect();
    rig.driver->set_utc_date(std::chrono::system_clock::time_point{std::chrono::seconds(rig.utc_seconds.load())} + 2h);
    rig.utc_seconds += 10;  // the host clock steps; the task clock does not move
    const auto stepped_utc = std::chrono::system_clock::time_point{std::chrono::seconds(rig.utc_seconds.load())};
    CHECK(rig.driver->get_utc_date() == stepped_utc);
    CHECK(rig.driver->get_utc_date() == stepped_utc);
    CHECK(log.count("Host clock was stepped") == 1);
}

TEST_CASE("Celestron CGX - a tracking write raises its first failure, not a later one",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect();
    rig.home();
    rig.mount.ack_next_with_payload(kDec, 0x06, {0x01});  // the first send fails at once
    rig.mount.drop_next_reply(kRa, 0x06, true);           // the second times out
    std::string message;
    CHECK(error_code_of([&] { rig.driver->set_tracking(true); }, &message) == AlpacaError::DriverException);
    CHECK(contains(message, "unexpected payload"));
    rig.poll();
}

TEST_CASE("Celestron CGX - a second AbortSlew while the first is pending starts no second stop",
          "[celestron][cgx][telescope][mutation]") {
    std::atomic<int> spawns{0};
    alpacacore::test::Latch latch;
    CbRig rig;
    alpacacore::test::ReleaseLatchOnExit release{latch};
    rig.connect();
    rig.home();
    cel::cgx_seams_for_testing(*rig.driver).stop_spawn.set([&](std::function<void()> body) {
        ++spawns;
        return alpacacore::test::spawn_held_by(latch)(std::move(body));
    });
    rig.driver->abort_slew();
    rig.driver->abort_slew();
    CHECK(spawns.load() == 1);
    latch.release();
    REQUIRE(wait_until([&] { return rig.idle(); }));
}

TEST_CASE("Celestron CGX - AbortSlew during a Disconnect's join is refused as disconnecting",
          "[celestron][cgx][telescope][mutation]") {
    alpacacore::test::Latch stop_latch;
    std::atomic<bool> armed{true};
    alpacacore::test::Latch latch;
    CbRig rig;
    alpacacore::test::ReleaseLatchOnExit release{latch};
    alpacacore::test::ReleaseLatchOnExit release_stop{stop_latch};
    rig.connect_home_track();
    rig.mount.set_auto_complete_motions(false);
    rig.mount.set_hold_guide_until_completed(true);
    cel::cgx_seams_for_testing(*rig.driver).pulse_poll.set([&] {
        if (armed.exchange(false)) latch.block();
    });
    // An AbortSlew accepted before the Disconnect takes the axes must not run its worker first: that worker would take
    // the transition lock and wait for the held pulse, and the Disconnect would never start.
    cel::cgx_seams_for_testing(*rig.driver).stop_spawn.set(alpacacore::test::spawn_held_by(stop_latch));
    rig.driver->pulse_guide(0, 100);
    REQUIRE(latch.wait_entered());
    auto disconnect = std::async(std::launch::async, [&] { rig.driver->set_connected(false); });
    // Once the Disconnect holds the axes, every AbortSlew is refused; one before it may be accepted.
    CHECK(wait_until(
        [&] {
            std::string message;
            return error_code_of([&] { rig.driver->abort_slew(); }, &message) == AlpacaError::InvalidOperation &&
                   contains(message, "disconnecting");
        },
        2s));
    stop_latch.release();
    rig.mount.complete_axis_guide(kDec);
    latch.release();
    alpacacore::test::drain_cgx_clock_task(disconnect, rig.clock);
    disconnect.get();
    cel::cgx_seams_for_testing(*rig.driver).pulse_poll.set(nullptr);
}

TEST_CASE("Celestron CGX - a Connect over a link lost to silence ends the slew that was running",
          "[celestron][cgx][telescope][mutation]") {
    ArrivalRig rig;
    rig.start(40.0);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    rig.clock.advance(31s);
    static_cast<void>(rig.clock.wait_for_woken_settled(2s));
    require_alpaca_error([&] { static_cast<void>(rig.driver->get_right_ascension()); }, AlpacaError::NotConnected);
    rig.driver->set_connected(true);
    REQUIRE(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Celestron CGX - a fifth RA pulse over four still running is refused by the RA pulse slot",
          "[celestron][cgx][telescope][mutation]") {
    alpacacore::test::Latch latch;
    CbRig rig;
    alpacacore::test::ReleaseLatchOnExit release{latch};
    rig.connect_home_track();
    rig.mount.set_auto_complete_motions(false);
    rig.mount.set_hold_guide_until_completed(true);
    cel::cgx_seams_for_testing(*rig.driver).pulse_poll.set([&] { latch.block(); });
    for (int pulse = 0; pulse < 4; ++pulse) rig.driver->pulse_guide(2, 100);
    std::string message;
    auto fifth = std::async(std::launch::async, [&] {
        return alpacacore::test::worker_code_of([&] {
            std::string text;
            const int code = error_code_of([&] { rig.driver->pulse_guide(2, 100); }, &text);
            message = text;
            if (code != 0) throw alpacacore::AlpacaException(text, code);
        });
    });
    alpacacore::test::drain_cgx_clock_task(fifth, rig.clock);
    CHECK(fifth.get() == AlpacaError::InvalidOperation);
    CHECK(contains(message, "Celestron CGX pulse guide (RA)"));
    cel::cgx_seams_for_testing(*rig.driver).pulse_poll.set(nullptr);
    rig.mount.set_hold_guide_until_completed(false);
    rig.mount.complete_axis_guide(kRa);
    latch.release();
}

TEST_CASE("Celestron CGX - PulseGuide after an unverified cleanup stop refuses before it reads an axis",
          "[celestron][cgx][telescope][mutation]") {
    ArrivalRig rig;
    rig.start(40.0);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    // The GOTO runs away; the watchdog's cleanup stop never verifies.
    const auto start = rig.mount.axis_position(kRa);
    const auto toward = cel::signed_cgx_encoder_delta(rig.ra_target, start) > 0 ? 1 : -1;
    rig.mount.set_stop_completion_reads(100000);
    rig.mount.set_encoder_position(kRa, counts_from(start, -toward * 5000));
    rig.clock.advance(200ms);
    REQUIRE(wait_until([&] { return rig.slewing_raises(); }));
    rig.mount.set_stop_completion_reads(0);
    // Refused while the failed body still returns; then accepted with the reference kept.
    REQUIRE(wait_until([&] { return error_code_of([&] { rig.driver->set_tracking(true); }) == 0; }));
    const int reads = rig.mount.count_command(kRa, 0x01);
    std::string message;
    CHECK(error_code_of([&] { rig.driver->pulse_guide(2, 100); }, &message) == AlpacaError::DriverException);
    CHECK(contains(message, "motion may still be active"));
    CHECK(rig.mount.count_command(kRa, 0x01) == reads);
}

TEST_CASE("Celestron CGX - a tracking write that loses the link logs that its rollback failed too",
          "[celestron][cgx][telescope][mutation]") {
    std::atomic<int> both_failed{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Error,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (contains(std::string(message), "rollback both failed")) ++both_failed;
                                       });
    CbRig rig;
    rig.connect();
    rig.home();
    const int sent = rig.mount.count_command(kRa, 0x06);
    rig.mount.drop_next_reply(kRa, 0x06, true);
    auto write = std::async(std::launch::async,
                            [&] { return alpacacore::test::worker_code_of([&] { rig.driver->set_tracking(true); }); });
    REQUIRE(wait_until([&] { return rig.mount.count_command(kRa, 0x06) > sent; }));
    rig.mount.sever_link();  // while the RA write waits for its reply
    CHECK(write.get() == AlpacaError::NotConnected);
    CHECK(both_failed.load() == 1);
}

TEST_CASE("Celestron CGX - a flip leg that FindHome supersedes leaves FindHome's unknown reference alone",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig;
    rig.connect_home_track();
    rig.mount.set_auto_complete_motions(false);
    rig.driver->slew_to_coordinates_async(rig.ra_at_hour_angle(-1.0), 40.0);
    REQUIRE(wait_until([&] { return rig.mount.axis_homing(kRa) && rig.mount.axis_homing(kDec); }));
    rig.mount.complete_axis_home(kRa);
    rig.mount.complete_axis_home(kDec);
    // The rebase restores the reference and sends the flip GOTO, which stays busy.
    REQUIRE(wait_until([&] {
        if (rig.mount.count_command(kDec, 0x02) > 0) return true;
        if (rig.clock.wait_for_waiters(1, 1ms)) rig.clock.advance(200ms);
        return false;
    }));
    rig.driver->find_home();
    // The superseded flip body must not hand FindHome's cleared reference back.
    CHECK_FALSE(
        wait_until([&] { return error_code_of([&] { (void)rig.driver->get_right_ascension(); }) == 0; }, 500ms));
}

TEST_CASE("Celestron CGX - a cancelled pulse waits out a later chunk's whole packet",
          "[celestron][cgx][telescope][mutation]") {
    std::atomic<bool> cancelled{false};
    CbRig rig(false);
    rig.connect_home_track();
    rig.mount.set_auto_complete_motions(false);
    rig.mount.set_hold_guide_until_completed(true);
    rig.driver->pulse_guide(2, 5100);  // two 2.55 s packets
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    rig.mount.complete_axis_guide(kRa);
    REQUIRE(wait_until([&] {
        if (rig.mount.count_command(kRa, 0x26) == 2) return true;
        if (rig.clock.wait_for_waiters(1, 1ms)) rig.clock.advance(20ms);
        return false;
    }));
    // Tracking off cancels the pulse; its second packet still runs, and the body waits for it.
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    cel::cgx_seams_for_testing(*rig.driver).drain.set([&] { cancelled.store(true); });
    auto write = std::async(std::launch::async,
                            [&] { return alpacacore::test::worker_code_of([&] { rig.driver->set_tracking(false); }); });
    CHECK(wait_until([&] { return cancelled.load(); }));
    for (int step = 0; step < 6; ++step) {
        CHECK(rig.clock.wait_for_waiters(1, 2s));
        rig.clock.advance(100ms);
        CHECK(rig.clock.wait_for_woken_settled(2s));
    }
    rig.mount.complete_axis_guide(kRa);
    alpacacore::test::drain_cgx_clock_task(write, rig.clock);
    CHECK(write.get() == 0);
}

namespace {

// A landing count and a target RA whose arrival error is exactly `error_degrees`: the arrival check computes
// |remainder(served RA - target, 24)| * 15 from the same geometry calls at the case's fixed UTC. The landing serves an
// RA just above 0 h, so the difference to a target near it is exact on a fine grid and some target's error rounds to
// the constant exactly; one with RA near 12 h would leave every candidate on a 2^-49 grid that never hits it.
struct ExactRaError {
    std::uint32_t landing = 0;
    double target = 0.0;
};
std::optional<ExactRaError> exact_ra_error(double lst, std::uint32_t dec, double error_degrees) {
    constexpr auto turn = static_cast<double>(cel::kCgxEncoderStepsPerRevolution);
    const auto base = static_cast<std::int64_t>(std::floor((lst - 6.0) / 24.0 * turn));
    for (std::int64_t n = base - 4; n <= base + 4; ++n) {
        const auto landing = counts_from(cel::kCgxRaHomeEncoder, n);
        const double actual =
            cel::cgx_encoder_position_to_sky(landing, dec, lst, cel::CgxHemisphere::North).right_ascension_hours;
        if (!(actual > 0.0 && actual < 2e-6)) continue;
        double up = actual + error_degrees / 15.0;
        double down = up;
        for (int step = 0; step < 1000; ++step) {
            for (const double target : {up, down}) {
                if (std::abs(std::remainder(actual - target, 24.0)) * 15.0 == error_degrees)
                    return ExactRaError{landing, target};
            }
            up = std::nextafter(up, 24.0);
            down = std::nextafter(down, 0.0);
        }
    }
    return std::nullopt;
}

}  // namespace

TEST_CASE("Celestron CGX - an RA error of exactly 3 arcsec has arrived and one of exactly 1 degree is corrected",
          "[celestron][cgx][telescope][mutation]") {
    constexpr double kTolerance = 3.0 / 3600.0;
    const auto setup = [](ArrivalRig& rig, double error_degrees) {
        // A UTC with the sidereal time between 1 h and 5 h: a target near RA 0 h is then 1-5 h west, Normal side.
        const auto lst_at = [&] {
            return cel::cgx_local_sidereal_time_hours(
                std::chrono::system_clock::time_point{std::chrono::seconds(rig.utc_seconds.load())}, kLongitude);
        };
        while (lst_at() < 1.0 || lst_at() > 5.0) rig.utc_seconds += 1800;
        rig.connect_home_track();
        const double lst = lst_at();
        const auto dec =
            cel::cgx_sky_position_to_encoders(0.5, 40.0, lst, cel::CgxHemisphere::North, cel::CgxPointingSide::Normal)
                .second;
        const auto exact = exact_ra_error(lst, dec, error_degrees);
        REQUIRE(exact.has_value());
        rig.start_at(exact->target, 40.0);
        REQUIRE(rig.dec_target == dec);
        return exact->landing;
    };
    SECTION("3 arcsec on RA, Dec on target: arrived") {
        ArrivalRig rig;
        const auto landing = setup(rig, kTolerance);
        rig.land(landing, rig.dec_target);
        REQUIRE(
            rig.step_until([&] { return rig.idle() || rig.slewing_raises() || rig.mount.count_command(kRa, 0x17); }));
        CHECK(rig.idle());
        CHECK(rig.mount.count_command(kRa, 0x17) == 0);
    }
    SECTION("3 arcsec on RA, Dec 100 counts off: only Dec is corrected") {
        ArrivalRig rig;
        const auto landing = setup(rig, kTolerance);
        rig.land(landing, counts_from(rig.dec_target, 100));
        REQUIRE(rig.step_until([&] { return rig.mount.count_command(kDec, 0x17) == 1; }));
        CHECK(rig.mount.count_command(kRa, 0x17) == 0);
        rig.mount.complete_axis_slew(kDec);
        REQUIRE(rig.step_until([&] { return rig.idle() || rig.slewing_raises(); }, 20ms));
        CHECK(rig.idle());
    }
    SECTION("1 degree on RA: corrected, not failed") {
        ArrivalRig rig;
        const auto landing = setup(rig, 1.0);
        rig.land(landing, rig.dec_target);
        rig.mount.set_auto_complete_motions(true);
        REQUIRE(rig.step_until([&] { return rig.idle() || rig.slewing_raises(); }));
        CHECK(rig.idle());
        CHECK(rig.mount.count_command(kRa, 0x17) == 1);
    }
}

TEST_CASE("Celestron CGX - AbortSlew ends a re-home's start confirmation at its next read",
          "[celestron][cgx][telescope][mutation]") {
    CbRig rig(false);
    rig.connect();
    rig.home();
    rig.mount.set_auto_complete_motions(false);
    rig.driver->find_home();
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    rig.mount.complete_axis_home(kDec);
    // Past the 60 s bound RA is re-homed; that start is inert, so its confirmation keeps reading home-done.
    rig.mount.set_inert_home_starts(kRa, 1);
    const int starts = rig.mount.count_command(kRa, 0x0b);
    rig.clock.advance(60s);
    REQUIRE(wait_until([&] { return rig.mount.count_command(kRa, 0x0b) > starts; }));
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));  // the confirmation's 20 ms sleep
    const int stops = rig.mount.count_command(kRa, 0x24);
    rig.driver->abort_slew();
    rig.clock.advance(20ms);
    // The confirmation sees the cancel on its next read and the stop worker's stop goes out without more clock.
    CHECK(wait_until([&] { return rig.mount.count_command(kRa, 0x24) > stops; }, 2s));
    REQUIRE(wait_until([&] {
        if (rig.idle()) return true;
        if (rig.clock.wait_for_waiters(1, 1ms)) rig.clock.advance(20ms);
        return false;
    }));
}
