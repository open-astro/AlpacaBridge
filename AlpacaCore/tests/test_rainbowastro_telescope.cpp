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

// The Rainbow Astro RST/MC mount driver against fake_rainbowastro_mount.h, over TCP and over a pty: the required cases
// 1, 2 and 5-8 (cases 3 and 4, and part of 6, come from its contract_sweep.h entry) and the behaviour cases of DESIGN
// E.5. Every driver timer runs on a FakeTaskClock (decision 0005): a case steps the clock and never sleeps for a driver
// timer. The wire stays real time: the fake answers within its ack latency, and the driver waits up to 50 ms per reply.
// The fake's site is made up (the Sydney Opera House, southern hemisphere) and its virtual time 0 is
// 2026-01-01T00:00:00Z.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/alpacadriver.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/findhome_sensor_search.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_protocol_wrapper.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_telescope_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_rainbowastro_mount.h"
#include "fake_task_clock.h"
#include "rainbowastro_rig.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::DeviceType;
using alpacacore::TelescopeDriver;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeRainbowAstroMount;
using alpacacore::test::FakeRainbowAstroOptions;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
using Axis = FakeRainbowAstroMount::Axis;
namespace rainbow = alpacacore::vendor::rainbowastro;
using namespace std::chrono_literals;
using alpacacore::test::rainbowastro_rig::index_of;
using alpacacore::test::rainbowastro_rig::kMaxRate;
using alpacacore::test::rainbowastro_rig::kSidereal;
using alpacacore::test::rainbowastro_rig::kWireBound;
using alpacacore::test::rainbowastro_rig::mc_options;
using alpacacore::test::rainbowastro_rig::model_options;
using alpacacore::test::rainbowastro_rig::Rig;
using alpacacore::test::rainbowastro_rig::serial_options;
using alpacacore::test::rainbowastro_rig::throws;

// ── Required cases ──────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp get_can_find_home() returning true for the MC models, or
// get_name() dropping the "Rainbow Astro" brand.
TEST_CASE("Rainbow Astro Telescope Driver - Defaults", "[rainbowastro][telescope][unit]") {
    Rig rig;
    TelescopeDriver& d = rig.d();

    REQUIRE(d.get_device_type() == DeviceType::Telescope);
    REQUIRE(d.get_device_number() == 0);
    REQUIRE_FALSE(d.get_connected());
    CHECK(d.get_name() == "Rainbow Astro RST-135");

    // Static capabilities: answered with no connection (contract_sweep.h).
    CHECK(d.get_can_slew());
    CHECK(d.get_can_slew_async());
    CHECK(d.get_can_slew_alt_az());
    CHECK(d.get_can_slew_alt_az_async());
    CHECK(d.get_can_sync());
    CHECK_FALSE(d.get_can_sync_alt_az());
    CHECK(d.get_can_park());
    CHECK(d.get_can_unpark());
    CHECK(d.get_can_set_park());
    CHECK(d.get_can_find_home());
    CHECK(d.get_can_pulse_guide());
    CHECK(d.get_can_set_guide_rates());
    CHECK(d.get_can_set_tracking());
    CHECK_FALSE(d.get_can_set_pier_side());
    CHECK_FALSE(d.get_can_set_declination_rate());
    CHECK_FALSE(d.get_can_set_right_ascension_rate());
    CHECK(d.get_can_move_axis(0));
    CHECK(d.get_can_move_axis(1));
    CHECK_FALSE(d.get_can_move_axis(2));

    // The MC200GE-MC1300GE group has no home sensor (DECISIONS).
    Rig mc(mc_options(), model_options(rainbow::Model::Mc200Ge));
    CHECK(mc.d().get_name() == "Rainbow Astro MC200GE");
    CHECK_FALSE(mc.d().get_can_find_home());
    // The MC700GEII is the RST-series exception.
    Rig mc700(mc_options(), model_options(rainbow::Model::Mc700GeII));
    CHECK(mc700.d().get_can_find_home());
}

// Falsified by: rainbowastro_telescope_driver.cpp get_description() leaving out the endpoint or the ", firmware"
// part, or get_device_firmware() answering before the first connect.
TEST_CASE("Rainbow Astro Telescope Driver - Device metadata", "[rainbowastro][telescope][unit]") {
    SECTION("over WiFi") {
        Rig rig({}, {}, 3);
        TelescopeDriver& d = rig.d();
        CHECK(d.get_device_number() == 3);
        CHECK(d.get_description() == "Rainbow Astro RST-135 mount over WiFi 127.0.0.1:" +
                                         std::to_string(rig.mount.port()) + " (Rainbow protocol)");
        CHECK(d.get_driver_info() == "AlpacaCore Rainbow Astro RST/MC mount driver");
        CHECK(d.get_driver_version() == std::string(alpacacore::kVersion));
        CHECK(d.get_interface_version() == 4);
        CHECK(d.get_unique_id() == "RainbowAstro_3");
        CHECK_FALSE(d.get_device_firmware().has_value());

        rig.connect_paused();
        REQUIRE(d.get_device_firmware().has_value());
        CHECK(*d.get_device_firmware() == "260319");
        const std::string description = d.get_description();
        CHECK(description.rfind("Rainbow Astro RST-135 mount over WiFi ", 0) == 0);
        CHECK(description.find(", firmware 260319 (Rainbow protocol)") != std::string::npos);
        // Name stays brand + model; the endpoint and firmware go in Description only.
        CHECK(d.get_name() == "Rainbow Astro RST-135");
    }
    SECTION("over USB serial") {
        Rig rig(serial_options(), model_options(rainbow::Model::Rst300), 1);
        CHECK(rig.d().get_description() ==
              "Rainbow Astro RST-300 mount over USB serial " + rig.mount.slave_path() + " (Rainbow protocol)");
        CHECK(rig.d().get_unique_id() == "RainbowAstro_1");
    }
}

// Falsified by: rainbowastro_telescope_driver.cpp get_axis_rate_ranges() returning a range for the tertiary axis or
// one not ending at the CU3 preset; get_guide_rate() not scaling the :CU0# preset by sidereal.
TEST_CASE("Rainbow Astro Telescope Driver - Device-specific behavior", "[rainbowastro][telescope][unit]") {
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.connect_paused();

    // AxisRates: one continuous range per axis, from 0.1x sidereal to the handset Max speed (CU3 1500x).
    for (int axis = 0; axis < 2; ++axis) {
        const auto ranges = d.get_axis_rate_ranges(axis);
        REQUIRE(ranges.size() == 1);
        CHECK(ranges.front().first == Catch::Approx(0.1 * kSidereal));
        CHECK(ranges.front().second == Catch::Approx(kMaxRate));
    }
    CHECK(d.get_axis_rate_ranges(2).empty());

    // GuideRate: the CU0 preset (0.8x) on both axes; one shared rate on the wire.
    const auto guide = d.get_guide_rate();
    CHECK(guide.ra == Catch::Approx(0.8 * kSidereal));
    CHECK(guide.dec == Catch::Approx(0.8 * kSidereal));
    d.set_guide_rate_declination(0.5 * kSidereal);
    REQUIRE(rig.sent(":Cu0=0.5#"));
    CHECK(d.get_guide_rate().ra == Catch::Approx(0.5 * kSidereal));
    CHECK(rig.mount.preset(0) == Catch::Approx(0.5));

    CHECK(d.get_tracking_rates() == std::vector<int>{0, 1, 2});
    CHECK(d.get_alignment_mode() == alpacacore::AlignmentMode::GermanPolar);
    CHECK(d.get_equatorial_system() == alpacacore::EquatorialSystem::Topocentric);

    // The site the mount reports (:Gt#, :Gg# West positive), whole arcseconds on the wire.
    CHECK(d.get_site_latitude() == Catch::Approx(-33.856784).margin(1.0 / 3600.0));
    CHECK(d.get_site_longitude() == Catch::Approx(151.215297).margin(1.0 / 3600.0));
    // The mount stores no elevation: unset until a client writes one (0 m is a real place, decision 0019).
    require_alpaca_error([&] { (void)d.get_site_elevation(); }, AlpacaError::InvalidOperation);
    d.set_site_elevation(42.0);
    CHECK(d.get_site_elevation() == Catch::Approx(42.0));

    // Targets are independent and need no wire I/O.
    require_alpaca_error([&] { (void)d.get_target_right_ascension(); }, AlpacaError::InvalidOperation);
    d.set_target_declination(-45.5);
    require_alpaca_error([&] { (void)d.get_target_right_ascension(); }, AlpacaError::InvalidOperation);
    d.set_target_right_ascension(12.25);
    CHECK(d.get_target_right_ascension() == Catch::Approx(12.25));
    CHECK(d.get_target_declination() == Catch::Approx(-45.5));

    // The optics are stored, 0 when unset.
    CHECK(d.get_aperture_diameter() == Catch::Approx(0.0));
    d.set_aperture_diameter(0.2);
    CHECK(d.get_aperture_area() == Catch::Approx(3.14159265358979 * 0.01));
    d.set_focal_length(1.0);
    CHECK(d.get_focal_length() == Catch::Approx(1.0));
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp move_axis() dropping the 0.1x sidereal floor, or set_utc_date()
// checking the connection before the 2000-2099 window.
TEST_CASE("Rainbow Astro Telescope Driver - Value range validation", "[rainbowastro][telescope][unit]") {
    Rig rig;
    TelescopeDriver& d = rig.d();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto expect_invalid = [](const std::function<void()>& fn) {
        require_alpaca_error(fn, AlpacaError::InvalidValue);
    };

    // Disconnected: InvalidValue comes before NotConnected.
    expect_invalid([&] { d.set_target_right_ascension(24.0); });
    expect_invalid([&] { d.set_target_right_ascension(-0.1); });
    expect_invalid([&] { d.set_target_declination(90.1); });
    expect_invalid([&] { d.slew_to_coordinates_async(25.0, 0.0); });
    expect_invalid([&] { d.slew_to_coordinates_async(1.0, -91.0); });
    expect_invalid([&] { d.sync_to_coordinates(24.0, 0.0); });
    expect_invalid([&] { d.slew_to_alt_az_async(91.0, 10.0); });
    expect_invalid([&] { d.slew_to_alt_az_async(10.0, 360.1); });
    expect_invalid([&] { d.sync_to_alt_az(-91.0, 10.0); });
    expect_invalid([&] { (void)d.get_destination_side_of_pier(24.0, 0.0); });
    expect_invalid([&] { d.pulse_guide(4, 100); });
    expect_invalid([&] { d.pulse_guide(-1, 100); });
    expect_invalid([&] { d.pulse_guide(0, -1); });
    expect_invalid([&] { d.pulse_guide(0, alpacacore::kDefaultMaxPulseGuideMs + 1); });
    expect_invalid([&] { d.move_axis(2, 0.01); });
    expect_invalid([&] { d.move_axis(0, nan); });
    expect_invalid([&] { d.move_axis(0, 42.0); });    // over 9999 x 15"/s, the protocol's largest preset
    expect_invalid([&] { d.move_axis(1, 0.0001); });  // nonzero but under 0.1x sidereal
    expect_invalid([&] { d.set_tracking_rate(3); });
    expect_invalid([&] { d.set_tracking_rate(-1); });
    expect_invalid([&] { d.set_guide_rate_right_ascension(0.01 * kSidereal); });
    expect_invalid([&] { d.set_guide_rate_declination(1.5 * kSidereal); });
    expect_invalid([&] { d.set_guide_rate({1.0 * kSidereal, 0.2 * kSidereal}); });  // one rate for both axes
    expect_invalid([&] { d.set_site_latitude(90.5); });
    expect_invalid([&] { d.set_site_longitude(-180.5); });
    expect_invalid([&] { d.set_site_elevation(-301.0); });
    expect_invalid([&] { d.set_site_elevation(10001.0); });
    expect_invalid([&] { d.set_slew_settle_time(-1); });
    expect_invalid([&] { d.set_aperture_diameter(-0.1); });
    expect_invalid([&] { d.set_focal_length(-1.0); });
    expect_invalid([&] { (void)d.get_can_move_axis(3); });
    expect_invalid([&] { (void)d.get_axis_rate_ranges(-1); });
    // The mount stores a two-digit year.
    expect_invalid([&] { d.set_utc_date(std::chrono::sys_days{std::chrono::year{1999} / 12 / 31}); });
    expect_invalid([&] { d.set_utc_date(std::chrono::sys_days{std::chrono::year{2100} / 1 / 1}); });

    // The edges themselves pass the argument check and reach the connection check.
    require_alpaca_error([&] { d.pulse_guide(0, alpacacore::kDefaultMaxPulseGuideMs); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.slew_to_alt_az_async(10.0, 360.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.move_axis(0, 0.1 * kSidereal); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)d.get_axis_rate_ranges(2); }, AlpacaError::NotConnected);

    // Connected: a rate over the handset Max speed (CU3) is refused, the Max speed itself runs through its preset.
    rig.connect_paused();
    const std::string over = alpaca_error_message([&] { d.move_axis(0, 7.0); }, AlpacaError::InvalidValue);
    CHECK(over == "MoveAxis rate exceeds this mount's maximum speed of 6.2500 deg/s (handset Max speed)");
    d.move_axis(0, kMaxRate);
    REQUIRE(rig.sent(":Me#"));
    CHECK(rig.sent_exactly(":RS#", 1));
    CHECK(rig.mount.preset_writes().empty());
    d.move_axis(0, 0.0);
    REQUIRE(rig.sent(":Qw#"));
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp get_slewing() or get_is_pulse_guiding() returning a value while
// disconnected, or abort_slew() arming a stop check on an idle mount (Slewing would read true).
TEST_CASE("Rainbow Astro Telescope Driver - State machine", "[rainbowastro][telescope][unit]") {
    Rig rig;
    TelescopeDriver& d = rig.d();

    // Disconnected.
    require_alpaca_error([&] { (void)d.get_slewing(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)d.get_is_pulse_guiding(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)d.get_at_park(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)d.get_at_home(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)d.get_tracking(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)d.get_right_ascension(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.set_park(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.find_home(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.abort_slew(); }, AlpacaError::NotConnected);
    CHECK(d.get_device_state().empty());
    CHECK(d.get_supported_actions().empty());

    rig.connect_paused();
    CHECK_FALSE(d.get_slewing());
    CHECK_FALSE(d.get_is_pulse_guiding());
    CHECK_FALSE(d.get_at_park());
    CHECK_FALSE(d.get_at_home());
    CHECK_FALSE(d.get_tracking());  // the fake starts at home with tracking off
    CHECK(d.get_side_of_pier() != -1);
    const auto state = d.get_device_state();
    CHECK(std::any_of(state.begin(), state.end(), [](const auto& entry) { return entry.name == "Slewing"; }));
    CHECK(d.get_supported_actions().size() == 2);

    // SlewSettleTime is kept while connected.
    CHECK(d.get_slew_settle_time() == 0);
    d.set_slew_settle_time(3);
    CHECK(d.get_slew_settle_time() == 3);

    // An equatorial slew needs Tracking on (ITelescopeV4): refused before anything goes to the mount.
    CHECK(alpaca_error_message([&] { d.slew_to_coordinates_async(1.0, -60.0); }, AlpacaError::InvalidOperation) ==
          "SlewToCoordinatesAsync is not allowed while Tracking is false");
    CHECK(rig.mount.count(":Sr") == 0);
    CHECK(rig.mount.count(":MS#") == 0);

    // Tracking: :CtA# on, :CtL# off, written through.
    d.set_tracking(true);
    REQUIRE(rig.sent(":CtA#"));
    CHECK(d.get_tracking());
    CHECK(rig.mount.tracking());
    d.set_tracking(false);
    REQUIRE(rig.sent(":CtL#"));
    CHECK_FALSE(d.get_tracking());

    // A zero-length pulse passes the checks and sends nothing.
    d.pulse_guide(0, 0);
    CHECK_FALSE(d.get_is_pulse_guiding());
    CHECK(rig.mount.count(":RG#") == 0);

    // AbortSlew on an idle mount: :Q# goes out, no stop check, Slewing stays false.
    d.abort_slew();
    REQUIRE(rig.sent(":Q#"));
    CHECK_FALSE(d.get_slewing());

    d.set_connected(false);
    CHECK_FALSE(d.get_connected());
    require_alpaca_error([&] { (void)d.get_slewing(); }, AlpacaError::NotConnected);
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp set_side_of_pier() or sync_to_alt_az() throwing DriverException
// instead of the NotImplemented code, or find_home() on an MC model sending :Ch#.
TEST_CASE("Rainbow Astro Telescope Driver - Unsupported methods", "[rainbowastro][telescope][unit]") {
    Rig rig;
    TelescopeDriver& d = rig.d();

    // Disconnected: the connection check comes first for every member that has one.
    require_alpaca_error([&] { d.set_side_of_pier(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.sync_to_alt_az(45.0, 180.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)d.get_destination_side_of_pier(1.0, 0.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)d.get_does_refraction(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)d.action("nosuchaction", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { (void)d.action(std::string(alpacacore::util::kFindHomeSensorSearchAction), ""); },
                         AlpacaError::NotConnected);

    rig.connect_paused();
    require_alpaca_error([&] { d.set_side_of_pier(0); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { d.set_declination_rate(0.0); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { d.set_right_ascension_rate(0.0); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)d.get_does_refraction(); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { d.set_does_refraction(true); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { d.sync_to_alt_az(45.0, 180.0); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)d.get_destination_side_of_pier(1.0, 0.0); }, AlpacaError::MethodNotImplemented);
    CHECK(d.get_declination_rate() == 0.0);
    CHECK(d.get_right_ascension_rate() == 0.0);
    require_alpaca_error([&] { (void)d.action("nosuchaction", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { (void)d.command_blind(":GR#", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)d.command_bool(":AT#", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)d.command_string(":GR#", false); }, AlpacaError::MethodNotImplemented);

    // FindHome on a model without a home sensor: MethodNotImplemented once connected, nothing sent.
    Rig mc(mc_options(), model_options(rainbow::Model::Mc500Ge));
    require_alpaca_error([&] { mc.d().find_home(); }, AlpacaError::NotConnected);
    mc.connect_paused();
    const std::string text = alpaca_error_message([&] { mc.d().find_home(); }, AlpacaError::MethodNotImplemented);
    CHECK(text == "FindHome is not supported by the Rainbow Astro MC500GE (no home sensor)");
    CHECK(mc.mount.count(":Ch#") == 0);
    CHECK(rig.mount.protocol_violations().empty());
    CHECK(mc.mount.protocol_violations().empty());
}

// ── Connect: transports, firmware gate, identity ────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_protocol_wrapper.cpp connect() skipping the firmware gate (the fake then logs a gated
// :CU1# as a protocol violation), or `firmware < kMinimumFirmware` changed to `<=` (200625 is then refused).
TEST_CASE("Rainbow Astro Telescope Driver - firmware older than 200625 is refused with the update text",
          "[rainbowastro][telescope][unit]") {
    SECTION("200624 fails the Connect") {
        FakeRainbowAstroOptions options;
        options.firmware = 200624;
        Rig rig(options);
        std::string message;
        CHECK(error_code_of([&] { rig.d().set_connected(true); }, &message) == AlpacaError::DriverException);
        CHECK(message ==
              "Failed to connect to Rainbow Astro mount: Rainbow Astro mount firmware 200625 or newer is required "
              "(mount reports 200624); update the mount firmware");
        CHECK_FALSE(rig.d().get_connected());
        CHECK(rig.mount.count(":CU1#") == 0);
        CHECK(rig.mount.protocol_violations().empty());
    }
    SECTION("200625 connects") {
        FakeRainbowAstroOptions options;
        options.firmware = 200625;
        Rig rig(options);
        rig.connect_paused();
        CHECK(*rig.d().get_device_firmware() == "200625");
        CHECK(rig.mount.protocol_violations().empty());
    }
}

// Falsified by: rainbowastro_protocol_wrapper.cpp identify_locked() sending :AW# on a serial link (or :AU# on TCP),
// or skipping :AR#; the fake then stays silent and the Connect fails.
TEST_CASE("Rainbow Astro Telescope Driver - Connect identifies the mount and recovers its mode",
          "[rainbowastro][telescope][unit]") {
    const auto never_sent_the_handset_switches = [](const FakeRainbowAstroMount& mount) {
        CHECK(mount.count(":SPH#") == 0);
        CHECK(mount.count(":SPE#") == 0);
        CHECK(mount.protocol_violations().empty());
    };

    SECTION("an answering mount gets :AV# once, then the presets, the site, CG3 and the clock") {
        Rig rig;
        rig.connect_paused();
        const auto commands = rig.mount.commands();
        REQUIRE(commands.size() >= 8);
        const std::vector<std::string> head(commands.begin(), commands.begin() + 8);
        CHECK(head == std::vector<std::string>{":AV#", ":CU0#", ":CU1#", ":CU2#", ":CU3#", ":Gt#", ":Gg#", ":CG3#"});
        CHECK(rig.mount.count(":AW#") == 0);
        CHECK(rig.mount.count(":AR#") == 0);
        CHECK(rig.sent_exactly(":GC#", 2));  // the date is read on both sides of :GL# (midnight)
        CHECK(rig.sent_exactly(":GL#", 1));
        CHECK(rig.sent_exactly(":GG#", 1));
        never_sent_the_handset_switches(rig.mount);
    }
    SECTION("TCP with the WiFi interface inactive: :AW#, :AR#, then :AV# again") {
        FakeRainbowAstroOptions options;
        options.interface_active = false;
        Rig rig(options);
        rig.connect_paused();
        const auto commands = rig.mount.commands();
        REQUIRE(commands.size() >= 4);
        CHECK(std::vector<std::string>(commands.begin(), commands.begin() + 4) ==
              std::vector<std::string>{":AV#", ":AW#", ":AR#", ":AV#"});
        CHECK(rig.mount.count(":AU#") == 0);
        never_sent_the_handset_switches(rig.mount);
    }
    SECTION("USB serial with the handset in LX200 mode: :AU#, :AR#, then :AV# again") {
        FakeRainbowAstroOptions options = serial_options();
        options.rainbow_protocol = false;
        Rig rig(options);
        rig.connect_paused();
        const auto commands = rig.mount.commands();
        REQUIRE(commands.size() >= 4);
        CHECK(std::vector<std::string>(commands.begin(), commands.begin() + 4) ==
              std::vector<std::string>{":AV#", ":AU#", ":AR#", ":AV#"});
        CHECK(rig.mount.count(":AW#") == 0);
        CHECK(*rig.d().get_device_firmware() == "260319");
        never_sent_the_handset_switches(rig.mount);
    }
}

// ── GOTO ────────────────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp refuse_while_goto_locked() letting a second GOTO through, or
// goto_tick() not ending the GOTO on its MM0 (Slewing would stay true). The stillness gate on an MM0 short of the
// target is test_rainbowastro_motion.cpp's far-miss case.
TEST_CASE("Rainbow Astro Telescope Driver - a GOTO lands on its target and ends Slewing",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.connect();
    const auto target = rig.meridian_target();
    const double ra = target.first;
    const double dec = target.second;

    d.slew_to_coordinates_async(ra, dec);
    CHECK(d.get_slewing());
    REQUIRE(rig.sent(":MS#"));  // blind: the call returns once it is written
    CHECK(rig.mount.goto_active());
    // While it runs: GOTO while GOTO, a MoveAxis and a pulse are refused (DECISIONS).
    const std::string again =
        alpaca_error_message([&] { d.slew_to_coordinates_async(ra, dec); }, AlpacaError::InvalidOperation);
    CHECK(again == "SlewToCoordinatesAsync is not allowed while a GOTO is running");
    require_alpaca_error([&] { d.move_axis(0, 1.0); }, AlpacaError::InvalidOperation);
    require_alpaca_error([&] { d.pulse_guide(0, 100); }, AlpacaError::InvalidOperation);

    REQUIRE(rig.step_until([&] { return !d.get_slewing(); }));
    CHECK(d.get_right_ascension() == Catch::Approx(ra).margin(10.0 / 3600.0));
    CHECK(d.get_declination() == Catch::Approx(dec).margin(10.0 / 3600.0));
    CHECK(d.get_tracking());
    CHECK(rig.sent_exactly(":MS#", 1));
    CHECK(rig.mount.count(":Q#") == 0);
    CHECK_FALSE(rig.mount.goto_active());
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp goto_tick() mapping GotoEnd::BelowLimit / AboveLimit / Cancelled to
// Continue instead of a kept failure (Slewing would end false with no error), or get_slewing() not raising
// motion_error_. Also keep_motion_failure_locked() logging a refused target at WARN (a client could fill the log,
// decision 0007 rule 9), or a GOTO cancelled at the mount at INFO.
TEST_CASE("Rainbow Astro Telescope Driver - MML, MMU and MME end a GOTO as a kept error",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    std::string expected;

    SECTION("MML: under the lower altitude limit") {
        rig.mount.set_altitude_limits(80.0, 91.0);
        expected = "SlewToCoordinatesAsync failed: the mount refused the target (below the lower altitude limit)";
    }
    SECTION("MMU: over the upper altitude limit") {
        rig.mount.set_altitude_limits(0.0, 50.0);
        expected = "SlewToCoordinatesAsync failed: the mount refused the target (above the upper altitude limit)";
    }
    SECTION("MME: cancelled at the hand controller") {
        expected =
            "SlewToCoordinatesAsync failed: the GOTO was cancelled at the mount (hand controller or another "
            "program)";
    }
    rig.connect();
    const auto target = rig.meridian_target();
    const double ra = target.first;
    const double dec = target.second;
    std::mutex log_mutex;
    std::vector<std::pair<alpacacore::logging::LogLevel, std::string>> log_lines;
    std::optional<alpacacore::test::CaseLogSink> log_sink;
    log_sink.emplace(alpacacore::logging::LogLevel::Info,
                     [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                         const std::lock_guard<std::mutex> lock(log_mutex);
                         log_lines.emplace_back(level, std::string(message));
                     });
    d.slew_to_coordinates_async(ra, dec);
    if (expected.find("cancelled") != std::string::npos) {
        REQUIRE(rig.sent(":MS#"));
        REQUIRE(rig.mount.goto_active());
        rig.mount.end_goto_with('E');
    }

    REQUIRE(rig.step_until([&] { return throws([&] { return d.get_slewing(); }); }));
    log_sink.reset();
    CHECK(alpaca_error_message([&] { (void)d.get_slewing(); }, AlpacaError::DriverException) == expected);
    {
        // A refused target is the client's own: INFO. A GOTO cancelled at the mount is not: WARN.
        const auto wanted = expected.find("cancelled") != std::string::npos ? alpacacore::logging::LogLevel::Warn
                                                                            : alpacacore::logging::LogLevel::Info;
        const std::lock_guard<std::mutex> lock(log_mutex);
        const auto levels_of_expected = std::count_if(log_lines.begin(), log_lines.end(),
                                                      [&](const auto& line) { return line.second == expected; });
        const auto at_wanted = std::count_if(log_lines.begin(), log_lines.end(), [&](const auto& line) {
            return line.second == expected && line.first == wanted;
        });
        CHECK(levels_of_expected == 1);
        CHECK(at_wanted == 1);
    }
    // The error stays until the next command: more steps neither clear it nor re-send the GOTO.
    rig.run_for(2000ms);
    CHECK(throws([&] { return d.get_slewing(); }));
    CHECK(rig.sent_exactly(":MS#", 1));
    // A GOTO failure is not a Park or FindHome failure.
    CHECK_FALSE(d.get_at_park());
    CHECK_FALSE(d.get_at_home());
    // The next command clears it.
    d.abort_slew();
    CHECK_FALSE(throws([&] { return d.get_slewing(); }));
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp abort_slew() not arming the expected-MME token
// (`++expected_mme_`): the late MME its own :Q# causes would then cancel the GOTO that follows it.
TEST_CASE("Rainbow Astro Telescope Driver - AbortSlew stops a GOTO with :Q# and keeps no error",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.connect();
    const auto target = rig.meridian_target();
    const double ra = target.first;
    const double dec = target.second;

    SECTION("the GOTO stops and Slewing ends with no error") {
        d.slew_to_coordinates_async(ra, dec);
        REQUIRE(rig.step_until([&] { return rig.clock.now().time_since_epoch() >= 1s; }));
        REQUIRE(d.get_slewing());

        rig.abort_slew_stepping();
        CHECK(rig.sent(":Q#", 1));
        CHECK_FALSE(rig.mount.goto_active());
        CHECK_FALSE(d.get_slewing());
        // The MME the stop caused belongs to the driver's own :Q#: no kept error appears later.
        rig.run_for(3000ms);
        CHECK_FALSE(throws([&] { return d.get_slewing(); }));
        CHECK_FALSE(d.get_slewing());
    }
    SECTION("the stop's late MME does not cancel the GOTO that follows the AbortSlew") {
        // The MME of the :Q# arrives 100 ms (real time) after it, so after the next GOTO's :MS#.
        rig.mount.set_stop_event_delay(100ms);
        d.slew_to_coordinates_async(ra, dec);
        REQUIRE(rig.step_until([&] { return rig.clock.now().time_since_epoch() >= 1s; }));
        d.abort_slew();
        const auto second = rig.meridian_target(-50.0);
        d.slew_to_coordinates_async(second.first, second.second);
        REQUIRE(rig.sent(":MS#", 2));
        // The fake writes the delayed MME from its own scheduler thread 100 ms (real time) after the :Q#. Stepping
        // before it is out would land this short GOTO first and leave the MME nothing to cancel, so wait for it.
        REQUIRE(rig.mount.wait_for_scheduled_frames(1, kWireBound));
        REQUIRE(rig.step_until([&] { return !d.get_slewing(); }));
        CHECK(d.get_declination() == Catch::Approx(-50.0).margin(10.0 / 3600.0));
        CHECK(rig.sent_exactly(":MS#", 2));
    }
    CHECK(rig.mount.protocol_violations().empty());
}

// ── Park, Unpark, SetPark ───────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp land_motion() setting at_park_ without sending :CtL#, or
// abort_slew() checking at_park_ before it sends :Q#.
TEST_CASE("Rainbow Astro Telescope Driver - Park slews to the park position, stops tracking and Unpark resumes it",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    rainbow::TelescopeOptions telescope;
    telescope.park_altitude_degrees = 10.0;
    telescope.park_azimuth_degrees = 250.0;
    Rig rig({}, telescope);
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.connect();

    d.park();
    CHECK(d.get_slewing());
    REQUIRE(rig.step_until([&] { return d.get_at_park(); }));
    CHECK_FALSE(d.get_slewing());
    CHECK_FALSE(d.get_tracking());
    CHECK_FALSE(rig.mount.tracking());
    const auto park_target = rig.mount.target_horizontal();
    CHECK(park_target.first == Catch::Approx(10.0).margin(1e-3));
    CHECK(park_target.second == Catch::Approx(250.0).margin(1e-3));
    REQUIRE(rig.sent(":CtL#"));  // blind: wait for it before reading the log
    const auto commands = rig.mount.commands();
    const int goto_at = index_of(commands, ":MA#");
    const int stop_tracking_at = index_of(commands, ":CtL#");
    REQUIRE(goto_at >= 0);
    CHECK(stop_tracking_at > goto_at);
    CHECK(d.get_altitude() == Catch::Approx(10.0).margin(0.01));

    // Parked: motion is refused, AbortSlew still sends :Q# first, Park again does nothing.
    require_alpaca_error([&] { d.set_tracking(true); }, AlpacaError::InvalidWhileParked);
    require_alpaca_error([&] { d.move_axis(0, 1.0); }, AlpacaError::InvalidWhileParked);
    require_alpaca_error([&] { d.pulse_guide(0, 100); }, AlpacaError::InvalidWhileParked);
    require_alpaca_error([&] { d.slew_to_coordinates_async(1.0, -60.0); }, AlpacaError::InvalidWhileParked);
    const int stops_before = rig.mount.count(":Q#");
    const std::string parked = alpaca_error_message([&] { d.abort_slew(); }, AlpacaError::InvalidWhileParked);
    CHECK(parked == "AbortSlew is not allowed while the mount is parked");
    REQUIRE(rig.sent(":Q#", stops_before + 1));
    d.park();
    CHECK(rig.sent_exactly(":MA#", 1));
    CHECK(d.get_at_park());

    // Unpark: :CtA#, AtPark false, tracking on.
    d.unpark();
    REQUIRE(rig.sent(":CtA#"));
    CHECK_FALSE(d.get_at_park());
    CHECK(d.get_tracking());
    CHECK(rig.mount.tracking());
    // Unpark on an unparked mount sends nothing.
    const int resumes = rig.mount.count(":CtA#");
    d.unpark();
    CHECK(rig.mount.count(":CtA#") == resumes);
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp set_park() not storing the frame Alt/Az (Park would go to the
// configured 0/270 position), or sending anything to the mount.
TEST_CASE("Rainbow Astro Telescope Driver - SetPark keeps the current Alt/Az for the next Park",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    // Away from home and tracking off: the Alt/Az stands still.
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 22.0, 24.0), -50.0);
    rig.connect_paused();  // no poll: the only wire traffic below is the case's own
    const double alt = d.get_altitude();
    const double az = d.get_azimuth();
    REQUIRE(alt > 20.0);

    const std::size_t before = rig.mount.commands().size();
    rig.d().set_park();
    // Nothing is sent: SetPark is in memory (DECISIONS). A query after it is answered in order, so a blind command
    // SetPark wrote would reach the fake before it: the query is the first command after the mark.
    rig.poll(1);
    const auto after = rig.commands_from(before);
    REQUIRE_FALSE(after.empty());
    CHECK(after.front() == ":GR#");

    d.park();
    REQUIRE(rig.step_until([&] { return d.get_at_park(); }));
    const auto park_target = rig.mount.target_horizontal();
    CHECK(park_target.first == Catch::Approx(alt).margin(0.01));
    CHECK(park_target.second == Catch::Approx(az).margin(0.01));
    CHECK(rig.mount.protocol_violations().empty());
}

// ── FindHome ────────────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp home_tick() mapping HomeEnd::DecFailed to Land, or land_motion()
// not setting at_home_ after a CHO.
TEST_CASE("Rainbow Astro Telescope Driver - FindHome on an RST model searches the home switches",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);

    SECTION("CHO: AtHome turns true") {
        rig.connect();
        d.find_home();
        CHECK(d.get_slewing());
        REQUIRE(rig.step_until([&] { return d.get_at_home(); }));
        CHECK_FALSE(d.get_slewing());
        CHECK(rig.sent_exactly(":Ch#", 1));
        CHECK_FALSE(rig.mount.homing());
        // Any motion clears the latch.
        d.move_axis(0, 20 * kSidereal);
        CHECK_FALSE(d.get_at_home());
        d.move_axis(0, 0.0);
    }
    SECTION("CH<: the Dec search failed, kept on AtHome and Slewing") {
        rig.mount.set_home_outcome('<');
        rig.connect();
        d.find_home();
        REQUIRE(rig.step_until([&] { return throws([&] { return d.get_at_home(); }); }));
        const std::string text = "FindHome failed: the mount reports the Dec home search failed";
        CHECK(alpaca_error_message([&] { (void)d.get_at_home(); }, AlpacaError::DriverException) == text);
        CHECK(alpaca_error_message([&] { (void)d.get_slewing(); }, AlpacaError::DriverException) == text);
        CHECK_FALSE(d.get_at_park());  // a FindHome failure is not a Park failure
    }
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp sample_locked() polling :GH# or :CT# on an MC model (the fake never
// answers them there, and each read would cost a reply timeout every tick).
TEST_CASE("Rainbow Astro Telescope Driver - an MC model is never asked :GH#, :CT# or :Ch#",
          "[rainbowastro][telescope][unit]") {
    Rig mc(mc_options(), model_options(rainbow::Model::Mc1300Ge));
    mc.connect_paused();
    mc.poll(5);
    mc.poll(10);
    CHECK(mc.mount.count(":GH#") == 0);
    CHECK(mc.mount.count(":CT#") == 0);
    require_alpaca_error([&] { mc.d().find_home(); }, AlpacaError::MethodNotImplemented);
    CHECK(mc.mount.count(":Ch#") == 0);
    CHECK(mc.sent(":CY#", 2));  // the tick-5 reads still run

    Rig rst;
    rst.connect_paused();
    rst.poll(5);
    rst.poll(10);
    CHECK(rst.sent(":GH#", 2));
    CHECK(rst.sent_exactly(":CT#", 1));
    CHECK(mc.mount.protocol_violations().empty());
    CHECK(rst.mount.protocol_violations().empty());
}

// ── MoveAxis and PulseGuide ─────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp start_jog_locked() taking the planned slot when the other axis runs
// at another speed (no rate-conflict refusal), or move_axis_stop_locked() not calling
// restore_written_presets_locked().
TEST_CASE("Rainbow Astro Telescope Driver - MoveAxis writes a speed preset, refuses a second speed and restores it",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.connect_paused();
    REQUIRE(rig.mount.preset(1) == Catch::Approx(20.0));

    // 3x sidereal is no preset: written into the Center slot (CU1), selected, moved.
    d.move_axis(0, 3.0 * kSidereal);
    REQUIRE(rig.sent(":Me#"));
    CHECK(rig.sent_exactly(":Cu1=0003#", 1));
    CHECK(rig.sent_exactly(":RC#", 1));
    CHECK(rig.mount.jog_direction(Axis::Ra) == 1);
    const auto written = rainbow::rate_preset_for_testing(d, rainbow::RateSlot::Center);
    REQUIRE(written.has_value());
    CHECK(written->baseline == Catch::Approx(20.0));
    REQUIRE(written->written.has_value());
    CHECK(*written->written == Catch::Approx(3.0));
    CHECK(d.get_slewing());

    // The rate select is global: the other axis at another speed is refused, nothing written.
    const std::string conflict =
        alpaca_error_message([&] { d.move_axis(1, 5.0 * kSidereal); }, AlpacaError::InvalidOperation);
    CHECK(conflict.find("the mount has one speed select for both axes, and axis 0 is moving at") != std::string::npos);
    CHECK(rig.mount.preset_writes().size() == 1);
    CHECK(rig.mount.jog_direction(Axis::Dec) == 0);

    // The same speed shares the slot (Dec negative: :Mn#).
    d.move_axis(1, -3.0 * kSidereal);
    REQUIRE(rig.sent(":Mn#"));
    CHECK(rig.mount.preset_writes().size() == 1);
    CHECK(rig.mount.jog_direction(Axis::Dec) == -1);

    // Axis 0 stops with its per-axis stops; the slot is still in use by axis 1.
    d.move_axis(0, 0.0);
    REQUIRE(rig.sent(":Qw#"));
    CHECK(rig.sent_exactly(":Qe#", 1));
    CHECK(rig.mount.jog_direction(Axis::Ra) == 0);
    CHECK(rig.mount.jog_direction(Axis::Dec) == -1);
    CHECK(rig.mount.count(":Cu1=0020#") == 0);

    // Axis 1 stops: the slot goes back to its connect-time value.
    d.move_axis(1, 0.0);
    REQUIRE(rig.sent(":Cu1=0020#"));
    CHECK(rig.sent_exactly(":Qs#", 1));
    CHECK(rig.sent_exactly(":Qn#", 1));
    CHECK(rig.mount.preset(1) == Catch::Approx(20.0));
    const auto restored = rainbow::rate_preset_for_testing(d, rainbow::RateSlot::Center);
    REQUIRE(restored.has_value());
    CHECK_FALSE(restored->written.has_value());
    CHECK_FALSE(d.get_slewing());
    CHECK(rig.mount.count(":Q#") == 0);
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp run_pulse_body() sending stop_all (:Q#) instead of
// stop_axis(axis), or get_is_pulse_guiding() reading false while a pulse body runs. The hold before the body starts is
// test_rainbowastro_motion.cpp's IsPulseGuiding case.
TEST_CASE("Rainbow Astro Telescope Driver - PulseGuide stops only its own axis and IsPulseGuiding follows it",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.connect_paused();

    d.pulse_guide(0, 400);  // North: Dec, 400 ms
    d.pulse_guide(2, 200);  // East: RA, 200 ms
    // Both pulse bodies wait on the clock (the status poll is paused): the advance below lands on both deadlines.
    REQUIRE(rig.clock.wait_for_waiters(2, kWireBound));
    REQUIRE(rig.sent(":Ms#"));
    REQUIRE(rig.sent(":Me#"));
    CHECK(rig.sent_exactly(":RG#", 2));
    CHECK(d.get_is_pulse_guiding());
    CHECK_FALSE(d.get_slewing());  // ITelescopeV4: a pulse does not set Slewing
    CHECK(rig.mount.jog_direction(Axis::Ra) == 1);
    CHECK(rig.mount.jog_direction(Axis::Dec) == 1);

    // 250 ms: the RA pulse is over and stops RA only.
    rig.clock.advance(250ms);
    REQUIRE(rig.sent(":Qw#"));
    REQUIRE(rig.clock.wait_for_woken_settled(kWireBound));
    CHECK(rig.sent_exactly(":Qe#", 1));
    CHECK(rig.mount.jog_direction(Axis::Ra) == 0);
    CHECK(rig.mount.jog_direction(Axis::Dec) == 1);
    CHECK(rig.mount.count(":Qs#") == 0);
    CHECK(rig.mount.count(":Qn#") == 0);
    CHECK(d.get_is_pulse_guiding());

    // Then the Dec pulse ends, and IsPulseGuiding with it.
    REQUIRE(rig.step_until([&] { return !d.get_is_pulse_guiding(); }, 50ms));
    CHECK(rig.sent_exactly(":Qs#", 1));
    CHECK(rig.sent_exactly(":Qn#", 1));
    CHECK(rig.mount.jog_direction(Axis::Dec) == 0);
    CHECK(rig.mount.count(":Q#") == 0);
    CHECK(rig.mount.tracking());
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp pulse_guide() mapping direction 0 (North) to Direction::Negative,
// or start_jog_locked() choosing :Mn# for a positive axis-1 rate.
TEST_CASE("Rainbow Astro Telescope Driver - North is :Ms# and South is :Mn# for PulseGuide and MoveAxis",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    // TODO(rainbowastro-hw): the vendor and the protocol PDF say :Ms# is north (INDI swaps them); this pins the
    // driver to the vendor's mapping until a bare mount confirms it on both pier sides.
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.connect_paused();

    // MoveAxis at 20x runs through the Center preset as it is (no write).
    d.move_axis(1, 20.0 * kSidereal);
    REQUIRE(rig.sent(":Ms#"));
    CHECK(rig.mount.jog_direction(Axis::Dec) == 1);
    d.move_axis(1, 0.0);
    REQUIRE(rig.sent(":Qn#"));
    d.move_axis(1, -20.0 * kSidereal);
    REQUIRE(rig.sent(":Mn#"));
    CHECK(rig.mount.jog_direction(Axis::Dec) == -1);
    d.move_axis(1, 0.0);
    REQUIRE(rig.sent(":Qn#", 2));
    d.move_axis(0, 20.0 * kSidereal);
    REQUIRE(rig.sent(":Me#"));
    d.move_axis(0, 0.0);
    d.move_axis(0, -20.0 * kSidereal);
    REQUIRE(rig.sent(":Mw#"));
    d.move_axis(0, 0.0);
    REQUIRE(rig.sent(":Qw#", 2));
    CHECK(rig.mount.preset_writes().empty());

    // PulseGuide: 0 North :Ms#, 1 South :Mn#, 2 East :Me#, 3 West :Mw#.
    d.pulse_guide(1, 100);
    REQUIRE(rig.sent(":Mn#", 2));
    CHECK(rig.mount.jog_direction(Axis::Dec) == -1);
    d.pulse_guide(3, 100);
    REQUIRE(rig.sent(":Mw#", 2));
    CHECK(rig.mount.jog_direction(Axis::Ra) == -1);
    REQUIRE(rig.step_until([&] { return !d.get_is_pulse_guiding(); }, 50ms));
    d.pulse_guide(0, 100);
    REQUIRE(rig.sent(":Ms#", 2));
    CHECK(rig.mount.jog_direction(Axis::Dec) == 1);
    REQUIRE(rig.step_until([&] { return !d.get_is_pulse_guiding(); }, 50ms));
    CHECK(rig.sent_exactly(":Ms#", 2));
    CHECK(rig.sent_exactly(":Mn#", 2));
    CHECK(rig.mount.protocol_violations().empty());
}

// ── Status frame: CT collision, tracking rate, SideOfPier ───────────────────────────────────────────────────────

// Falsified by: rainbowastro_protocol_wrapper.cpp classify_frame() and parse_tracking_rate_code() taking a CT frame
// by its first digit (the P§5 CT collision): the temperature frame answered to :Ct?# below would then read as rate
// code 2, lunar.
TEST_CASE("Rainbow Astro Telescope Driver - the :CT# temperatures never read as the :Ct?# tracking rate",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_temperatures(2.0, 1.0, 0.0);  // "CT2.0|1.0|0.0" begins like "CT2" (lunar)
    rig.mount.set_tracking_rate_code(1);        // solar
    rig.connect_paused();
    CHECK(rig.mount.count(":CT#") == 0);  // the connect's seed reads no diagnostics
    CHECK(d.get_tracking_rate() == 2);    // CT1 is driveSolar (2)

    rig.poll(10);  // :Ct?# and, later in the same tick, :CT#
    CHECK(rig.sent_exactly(":CT#", 1));
    CHECK(d.get_tracking_rate() == 2);

    // A temperature-shaped CT frame where the rate reply belongs is dropped, never read as a rate.
    rig.mount.override_reply(":Ct?#", ":CT2.0|1.0|0.0#", 1);
    rig.poll(5);
    CHECK(d.get_tracking_rate() == 2);

    rig.mount.set_tracking_rate_code(2);  // lunar
    rig.poll(10);
    rig.poll(10);                       // the first may be eaten by the owed-reply fence of the dropped one
    CHECK(d.get_tracking_rate() == 1);  // CT2 is driveLunar (1)
    rig.mount.set_tracking_rate_code(0);
    rig.poll(5);
    CHECK(d.get_tracking_rate() == 0);
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp drive_rate_of() mapping CT3 to sidereal, or code_of_drive_rate()
// swapping lunar and solar (:CtS# for lunar).
TEST_CASE("Rainbow Astro Telescope Driver - TrackingRate refuses the CT3 user rate and writes :CtR#, :CtM#, :CtS#",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking_rate_code(3);
    rig.connect_paused();

    const std::string text = alpaca_error_message([&] { (void)d.get_tracking_rate(); }, AlpacaError::InvalidOperation);
    CHECK(text ==
          "the mount tracks at its user rate, which has no ASCOM DriveRates value; set TrackingRate to sidereal, "
          "lunar or solar");
    CHECK(d.get_tracking_rates() == std::vector<int>{0, 1, 2});

    d.set_tracking_rate(1);
    CHECK(rig.sent_exactly(":CtM#", 1));
    CHECK(rig.mount.tracking_rate_code() == 2);
    CHECK(d.get_tracking_rate() == 1);
    d.set_tracking_rate(2);
    CHECK(rig.sent_exactly(":CtS#", 1));
    CHECK(rig.mount.tracking_rate_code() == 1);
    CHECK(d.get_tracking_rate() == 2);
    d.set_tracking_rate(0);
    CHECK(rig.sent_exactly(":CtR#", 1));
    CHECK(rig.mount.tracking_rate_code() == 0);
    CHECK(d.get_tracking_rate() == 0);
    CHECK(rig.mount.count(":CtU#") == 0);
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp get_side_of_pier() comparing the :CY# angle without subtracting the
// :CG3# offset (the 70 degree offset below then puts the east-side Dec +30 at 100 degrees, read as pierWest), or
// answering a side while the :CG3# offset is unknown.
TEST_CASE("Rainbow Astro Telescope Driver - SideOfPier comes from :CY# less :CG3#", "[rainbowastro][telescope][unit]") {
    // TODO(rainbowastro-hw): the sign and the 90 degree split are seen on an RST-135 only (RST-protocol.md section
    // 5); confirm on both pier sides of a bare mount.
    SECTION("both sides of the meridian") {
        Rig rig;
        TelescopeDriver& d = rig.d();
        // A large offset, so a driver that forgets to subtract it reads the east side (:CY# 30 + 70) as pierWest.
        rig.mount.set_dec_axis_offset(70.0);
        rig.connect_paused();

        const double lst = rig.mount.motion().lst_hours();
        rig.mount.set_position(std::fmod(lst + 2.0, 24.0), 30.0);  // hour angle -2 h
        const int east_side = rig.mount.motion().state().pier_side;
        rig.poll(5);
        CHECK(d.get_side_of_pier() == east_side);

        rig.mount.set_position(std::fmod(lst + 22.0, 24.0), 30.0);  // hour angle +2 h
        const int west_side = rig.mount.motion().state().pier_side;
        rig.poll(5);
        CHECK(d.get_side_of_pier() == west_side);
        REQUIRE(east_side != west_side);
        CHECK(rig.mount.protocol_violations().empty());
    }
    SECTION("unknown (-1) when :CG3# did not answer") {
        Rig rig;
        rig.mount.go_silent(":CG3#");
        rig.connect_paused();
        CHECK(rig.d().get_side_of_pier() == -1);
    }
}

// ── Clock ───────────────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_protocol_wrapper.cpp parse of :GG# without inverting the sign (GMT+10 reads "-10"):
// UTCDate is then 20 hours off; or format_utc_offset() writing :SG+10# for GMT+10.
TEST_CASE("Rainbow Astro Telescope Driver - UTCDate is seeded from the mount clock with the inverted :GG# sign",
          "[rainbowastro][telescope][unit]") {
    const auto zero = std::chrono::sys_days{std::chrono::year{2026} / 1 / 1};
    const auto expected_utc = [&](const FakeTaskClock& clock) {
        return std::chrono::system_clock::time_point{zero} +
               std::chrono::duration_cast<std::chrono::system_clock::duration>(clock.now().time_since_epoch());
    };
    const auto near = [](std::chrono::system_clock::time_point a, std::chrono::system_clock::time_point b) {
        return (a > b ? a - b : b - a) <= std::chrono::seconds(2);
    };

    SECTION("GMT+10, read as GG-10, and a client write goes out as :SG-10#") {
        Rig rig;
        TelescopeDriver& d = rig.d();
        rig.connect_paused();
        CHECK(near(d.get_utc_date(), expected_utc(rig.clock)));
        // An untrusted host clock: nothing written at connect.
        CHECK(rig.mount.count(":SG") == 0);
        CHECK(rig.mount.count(":SC") == 0);
        CHECK(rig.mount.count(":SL") == 0);

        const auto written = std::chrono::sys_days{std::chrono::year{2026} / 6 / 15} + std::chrono::hours(12);
        d.set_utc_date(written);
        CHECK(rig.sent_exactly(":SG-10#", 1));
        CHECK(rig.sent_exactly(":SC06/15/26#", 1));
        CHECK(rig.sent_exactly(":SL22:00:00#", 1));
        CHECK(rig.mount.utc_offset_east_hours() == 10);
        CHECK(near(d.get_utc_date(), written));
        CHECK(rig.mount.protocol_violations().empty());
    }
    SECTION("GMT-5, read as GG+05") {
        Rig rig;
        rig.mount.set_utc_offset_east_hours(-5);
        rig.connect_paused();
        CHECK(near(rig.d().get_utc_date(), expected_utc(rig.clock)));
        rig.d().set_utc_date(std::chrono::sys_days{std::chrono::year{2026} / 3 / 1} + std::chrono::hours(2));
        CHECK(rig.sent_exactly(":SG+05#", 1));
        CHECK(rig.sent_exactly(":SC02/28/26#", 1));  // 21:00 the evening before, local
        CHECK(rig.sent_exactly(":SL21:00:00#", 1));
        CHECK(rig.mount.utc_offset_east_hours() == -5);
        CHECK(rig.mount.protocol_violations().empty());
    }
}

// ── Link loss ───────────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp finish_connect_locked() not running run_relink_stop_locked() when
// relink_stop_.stop_owed(), or reading the presets (step c) before restoring the written one (step b).
TEST_CASE("Rainbow Astro Telescope Driver - a link lost during a MoveAxis owes :Q# and the preset at the next Connect",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.connect();

    d.move_axis(0, 3.0 * kSidereal);
    REQUIRE(rig.sent(":Me#"));
    REQUIRE(rig.sent_exactly(":Cu1=0003#", 1));

    // A TCP reset: the poll sees the loss within a tick; Connected reads false.
    REQUIRE(rig.mount.drop_link());
    REQUIRE(rig.step_until([&] { return !d.get_connected(); }, 250ms));
    require_alpaca_error([&] { (void)d.get_slewing(); }, AlpacaError::NotConnected);
    REQUIRE(rig.mount.jog_direction(Axis::Ra) == 1);  // the mount is still moving

    // The next Connect stops the mount first (it sleeps on the clock while it verifies the stop), then puts the
    // preset back, then reads the presets.
    const std::size_t mark = rig.mount.commands().size();
    rig.call_stepping([&] { d.set_connected(true); });
    REQUIRE(d.get_connected());
    const auto commands = rig.commands_from(mark);
    const int identity = index_of(commands, ":AV#");
    const int stop = index_of(commands, ":Q#");
    const int restore = index_of(commands, ":Cu1=0020#");
    const int presets = index_of(commands, ":CU0#");
    REQUIRE(identity >= 0);
    CHECK(stop > identity);
    CHECK(restore > stop);
    CHECK(presets > restore);
    CHECK(rig.mount.jog_direction(Axis::Ra) == 0);
    CHECK(rig.mount.preset(1) == Catch::Approx(20.0));
    CHECK_FALSE(d.get_slewing());

    // Owed once: a later Connect after a clean Disconnect sends no :Q#.
    d.set_connected(false);
    const std::size_t clean = rig.mount.commands().size();
    rig.connect();
    const auto again = rig.commands_from(clean);
    CHECK(index_of(again, ":Q#") == -1);
    CHECK(rig.mount.protocol_violations().empty());
}

}  // namespace
