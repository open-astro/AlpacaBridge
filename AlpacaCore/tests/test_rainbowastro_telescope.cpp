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
#include <alpacacore/util/motion_safety.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_protocol_wrapper.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_telescope_driver.h>
#include <alpacacore/version.h>
#ifdef ALPACACORE_ENABLE_SYNSCAN
#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>
#endif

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
#include <string_view>
#include <thread>
#include <typeinfo>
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

// Falsified by: rainbowastro_telescope_driver.cpp get_description() leaving out the endpoint or adding the
// firmware, or get_device_firmware() answering before the first connect.
TEST_CASE("Rainbow Astro Telescope Driver - Device metadata", "[rainbowastro][telescope][unit]") {
    SECTION("over WiFi") {
        Rig rig({}, {}, 3);
        TelescopeDriver& d = rig.d();
        CHECK(d.get_device_number() == 3);
        const std::string description =
            "Rainbow Astro RST-135 mount over WiFi 127.0.0.1:" + std::to_string(rig.mount.port());
        CHECK(d.get_description() == description);
        CHECK(d.get_driver_info() == "AlpacaCore Rainbow Astro RST/MC mount driver");
        CHECK(d.get_driver_version() == std::string(alpacacore::kVersion));
        CHECK(d.get_interface_version() == 4);
        CHECK(d.get_unique_id() == "RainbowAstro_3");
        CHECK_FALSE(d.get_device_firmware().has_value());

        rig.connect_paused();
        REQUIRE(d.get_device_firmware().has_value());
        CHECK(*d.get_device_firmware() == "260319");
        CHECK(d.get_description() == description);
        // Name stays brand + model; the endpoint goes in Description only.
        CHECK(d.get_name() == "Rainbow Astro RST-135");
    }
    SECTION("over USB serial") {
        Rig rig(serial_options(), model_options(rainbow::Model::Rst300), 1);
        CHECK(rig.d().get_description() == "Rainbow Astro RST-300 mount over USB serial " + rig.mount.slave_path());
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
    // The mount stores no elevation and there is no configured elevation: unset until a client writes one (0 m is a
    // real place, decision 0019).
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

    // A zero-length pulse passes the checks and sends nothing.
    d.pulse_guide(0, 0);
    CHECK_FALSE(d.get_is_pulse_guiding());
    CHECK(rig.mount.count(":RG#") == 0);

    d.set_tracking(false);
    REQUIRE(rig.sent(":CtL#"));
    CHECK_FALSE(d.get_tracking());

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
    // Slewing ends last: AtPark turns true in the motion body, which Slewing counts until it returns (#4235).
    REQUIRE(rig.step_until([&] { return !d.get_slewing(); }));
    CHECK(d.get_at_park());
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
// not setting at_home_ after a CHO, or set_tracking(true) not clearing it.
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
        REQUIRE(rig.step_until([&] { return !d.get_slewing(); }));  // ends last, as for Park
        CHECK(d.get_at_home());
        CHECK(rig.sent_exactly(":Ch#", 1));
        CHECK_FALSE(rig.mount.homing());
        // Any motion clears the latch.
        d.move_axis(0, 20 * kSidereal);
        CHECK_FALSE(d.get_at_home());
        d.move_axis(0, 0.0);
    }
    SECTION("AtHome turns false once Tracking is turned on (#3921)") {
        rig.connect();
        d.find_home();
        REQUIRE(rig.step_until([&] { return d.get_at_home(); }));
        d.set_tracking(false);
        CHECK(d.get_at_home());
        d.set_tracking(true);
        CHECK_FALSE(d.get_at_home());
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

    // The same speed shares the slot (Dec negative, south: :Ms# on pierEast, where the fake starts on the meridian).
    d.move_axis(1, -3.0 * kSidereal);
    REQUIRE(rig.sent(":Ms#"));
    CHECK(rig.mount.preset_writes().size() == 1);
    CHECK(rig.mount.jog_direction(Axis::Dec) == 1);  // wire-signed: :Ms#

    // Axis 0 stops with its per-axis stops; the slot is still in use by axis 1.
    d.move_axis(0, 0.0);
    REQUIRE(rig.sent(":Qw#"));
    CHECK(rig.sent_exactly(":Qe#", 1));
    CHECK(rig.mount.jog_direction(Axis::Ra) == 0);
    CHECK(rig.mount.jog_direction(Axis::Dec) == 1);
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

    d.pulse_guide(0, 400);  // North: Dec, 400 ms (:Mn#: the fake starts on the meridian, pierEast)
    d.pulse_guide(2, 200);  // East: RA, 200 ms
    // Both pulse bodies wait on the clock (the status poll is paused): the advance below lands on both deadlines.
    REQUIRE(rig.clock.wait_for_waiters(2, kWireBound));
    REQUIRE(rig.sent(":Mn#"));
    REQUIRE(rig.sent(":Me#"));
    CHECK(rig.sent_exactly(":RG#", 2));
    CHECK(d.get_is_pulse_guiding());
    CHECK_FALSE(d.get_slewing());  // ITelescopeV4: a pulse does not set Slewing
    CHECK(rig.mount.jog_direction(Axis::Ra) == 1);
    CHECK(rig.mount.jog_direction(Axis::Dec) == -1);

    // 250 ms: the RA pulse is over and stops RA only.
    rig.clock.advance(250ms);
    REQUIRE(rig.sent(":Qw#"));
    REQUIRE(rig.clock.wait_for_woken_settled(kWireBound));
    CHECK(rig.sent_exactly(":Qe#", 1));
    CHECK(rig.mount.jog_direction(Axis::Ra) == 0);
    CHECK(rig.mount.jog_direction(Axis::Dec) == -1);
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

// Points the fake at hour angle @p ha (east negative) and Dec @p dec, then runs a status tick that reads :CY#, so the
// driver's served pier side follows. The model tracks when the driver turned tracking on (the hour angle holds).
void point_at_hour_angle(Rig& rig, double ha, double dec) {
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() - ha + 48.0, 24.0), dec);
    rig.poll(5);
}

// The model's sky change over a pulse of @p ms in @p direction (0 N, 1 S, 2 E, 3 W): Dec degrees for N/S, RA hours
// (wrapped) for E/W.
double pulse_sky_change(Rig& rig, int direction, int ms) {
    TelescopeDriver& d = rig.d();
    const auto& model = rig.mount.motion();
    const auto moves = [&] {
        return rig.mount.count(":Ms#") + rig.mount.count(":Mn#") + rig.mount.count(":Me#") + rig.mount.count(":Mw#");
    };
    const int moves_before = moves();
    const double before = direction < 2 ? model.dec_degrees() : model.ra_hours();
    d.pulse_guide(direction, ms);
    // The move is blind: the fake must have taken it before the clock steps, or the model would see the move and the
    // stop at one instant.
    REQUIRE(alpacacore::test::wait_until([&] { return moves() == moves_before + 1; }, kWireBound));
    REQUIRE(rig.step_until([&] { return !d.get_is_pulse_guiding(); }, 50ms));
    const double after = direction < 2 ? model.dec_degrees() : model.ra_hours();
    return direction < 2 ? after - before : std::remainder(after - before, 24.0);
}

// The RST-135 ConformU run (2026-12-21, firmware 260319, 46 N): PulseGuide North moved south at hour angles +9
// and +3 (pierEast) with the vendor's always-:Ms# mapping. North is :Ms# on pierWest and :Mn# on pierEast.
// Falsified by: rainbowastro_telescope_driver.cpp pulse_guide() sending :Ms# for North on both sides (the old
// mapping, fails at +9/+3), dec_wire_direction() inverted (fails at -9/-3), the branch taken from the :CY# angle
// without subtracting :CG3# (the 70 degree offset mislabels pierEast), or East/West flipped by the side too.
TEST_CASE("Rainbow Astro Telescope Driver - PulseGuide North raises Declination on both sides of the pier",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_dec_axis_offset(70.0);
    rig.connect_paused();
    d.set_tracking(true);
    const double guide_dec = d.get_guide_rate().dec;  // degrees per second
    const double guide_ra_hours = d.get_guide_rate().ra / 15.0;

    for (const double ha : {9.0, 3.0, -3.0, -9.0}) {
        CAPTURE(ha);
        point_at_hour_angle(rig, ha, 30.0);
        const int side = ha > 0 ? 0 : 1;  // pierEast west of the meridian, pierWest east of it
        REQUIRE(d.get_side_of_pier() == side);
        const std::string north = side == 0 ? ":Mn#" : ":Ms#";
        const std::string south = side == 0 ? ":Ms#" : ":Mn#";

        const int north_sent = rig.mount.count(north);
        const int south_sent = rig.mount.count(south);
        CHECK(pulse_sky_change(rig, 0, 1000) > 0.5 * guide_dec);
        CHECK(rig.mount.count(north) == north_sent + 1);
        CHECK(pulse_sky_change(rig, 1, 1000) < -0.5 * guide_dec);
        CHECK(rig.mount.count(south) == south_sent + 1);
        CHECK(rig.mount.count(north) == north_sent + 1);  // South sent no north command

        const int east_sent = rig.mount.count(":Me#");
        CHECK(pulse_sky_change(rig, 2, 1000) > 0.5 * guide_ra_hours);
        CHECK(rig.mount.count(":Me#") == east_sent + 1);
        const int west_sent = rig.mount.count(":Mw#");
        CHECK(pulse_sky_change(rig, 3, 1000) < -0.5 * guide_ra_hours);
        CHECK(rig.mount.count(":Mw#") == west_sent + 1);
    }
    CHECK(rig.mount.protocol_violations().empty());
}

// A mount that tracked past the meridian keeps its side (counterweight up): the hour angle says pierEast, :CY# says
// pierWest, and :CY# decides.
// Falsified by: rainbowastro_telescope_driver.cpp pulse_guide() deciding the Dec sense by
// util::pier_side_for_hour_angle(LST - RA) instead of dec_axis_past_pole() (it would send :Mn# here).
TEST_CASE("Rainbow Astro Telescope Driver - the Dec sense follows :CY#, not the hour angle",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_dec_axis_offset(70.0);
    rig.connect_paused();
    d.set_tracking(true);
    rig.mount.set_pier_side_override(1);
    point_at_hour_angle(rig, 0.5, 30.0);
    REQUIRE(d.get_side_of_pier() == 1);

    CHECK(pulse_sky_change(rig, 0, 1000) > 0.5 * d.get_guide_rate().dec);
    CHECK(rig.sent_exactly(":Ms#", 1));
    CHECK(rig.mount.count(":Mn#") == 0);
    CHECK(rig.mount.protocol_violations().empty());
}

// MoveAxis is sky-referenced (Sky-Watcher #297, iOptron #2424): a positive axis-1 rate raises Declination on both
// sides. ConformU checks only that the axis moves and stops; NINA's North button relies on the sign.
// Falsified by: rainbowastro_telescope_driver.cpp start_jog_locked() sending :Ms# for a positive axis-1 rate on
// both sides (not using dec_wire_direction()), or flipping the axis-0 direction by the side too.
TEST_CASE("Rainbow Astro Telescope Driver - MoveAxis axis 1 is sky-referenced on both pier sides",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.connect_paused();
    d.set_tracking(true);
    const auto& model = rig.mount.motion();
    // The sky change over 1 s of a jog at @p rate on @p axis, then the stop (MoveAxis at 20x runs through the Center
    // preset as it is: no write).
    const auto jog = [&](int axis, double rate, const std::string& expected) {
        const int sent = rig.mount.count(expected);
        const double before = axis == 1 ? model.dec_degrees() : model.ra_hours();
        d.move_axis(axis, rate);
        REQUIRE(rig.sent(expected, sent + 1));
        rig.clock.advance(1s);
        (void)rig.clock.wait_for_woken_settled(kWireBound);
        const double after = axis == 1 ? model.dec_degrees() : model.ra_hours();
        d.move_axis(axis, 0.0);
        REQUIRE(rig.step_until([&] { return !d.get_slewing(); }, 100ms));
        return axis == 1 ? after - before : std::remainder(after - before, 24.0);
    };

    point_at_hour_angle(rig, 3.0, 30.0);  // pierEast: north is :Mn#
    REQUIRE(d.get_side_of_pier() == 0);
    CHECK(jog(1, 20.0 * kSidereal, ":Mn#") > 0.01);
    CHECK(jog(1, -20.0 * kSidereal, ":Ms#") < -0.01);
    CHECK(jog(0, 20.0 * kSidereal, ":Me#") > 0.0);
    CHECK(jog(0, -20.0 * kSidereal, ":Mw#") < 0.0);

    point_at_hour_angle(rig, -3.0, 30.0);  // pierWest: north is :Ms#
    REQUIRE(d.get_side_of_pier() == 1);
    CHECK(jog(1, 20.0 * kSidereal, ":Ms#") > 0.01);
    CHECK(jog(1, -20.0 * kSidereal, ":Mn#") < -0.01);
    CHECK(jog(0, 20.0 * kSidereal, ":Me#") > 0.0);
    CHECK(jog(0, -20.0 * kSidereal, ":Mw#") < 0.0);

    CHECK(rig.mount.preset_writes().empty());
    CHECK(rig.mount.protocol_violations().empty());
}

// Unknown: no :CG3# (so no axis reading) and no site (so no hour-angle prediction either).
// Falsified by: rainbowastro_telescope_driver.cpp past_pole_or_throw_locked() falling back to :Ms# (or :Mn#) when
// neither the axis reading nor the hour-angle prediction is known, past_pole_locked() predicting without the site
// (the host clock or longitude 0), the refusal coming after the :RG# select or the preset write, or the RA pulses and
// jogs refused as well.
TEST_CASE("Rainbow Astro Telescope Driver - Dec motion is refused while the pier side is unknown",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    rig.mount.set_tracking(true);  // PulseGuide needs it
    TelescopeDriver& d = rig.d();
    rig.mount.go_silent(":CG3#");
    rig.mount.go_silent(":Gt#");
    rig.connect_paused();
    REQUIRE(d.get_side_of_pier() == -1);

    const std::size_t base = rig.mount.commands().size();
    for (const int direction : {0, 1}) {
        const std::string text =
            alpaca_error_message([&] { d.pulse_guide(direction, 100); }, AlpacaError::DriverException);
        CHECK(text.find("PulseGuide cannot move Declination") != std::string::npos);
        CHECK(text.find(":CY#") != std::string::npos);
    }
    CHECK_FALSE(d.get_is_pulse_guiding());
    const std::string jog_text =
        alpaca_error_message([&] { d.move_axis(1, 20.0 * kSidereal); }, AlpacaError::DriverException);
    CHECK(jog_text.find("MoveAxis cannot move Declination") != std::string::npos);
    CHECK_FALSE(d.get_slewing());
    for (const std::string& command : rig.commands_from(base)) {
        CAPTURE(command);
        CHECK(command != ":RG#");
        CHECK(command != ":RC#");
        CHECK(command != ":Ms#");
        CHECK(command != ":Mn#");
        CHECK(command != ":Qs#");
        CHECK(command != ":Qn#");
    }
    CHECK(rig.mount.preset_writes().empty());

    // A zero pulse, a Dec stop and the RA axis are unaffected.
    CHECK_NOTHROW(d.pulse_guide(0, 0));
    CHECK_NOTHROW(d.move_axis(1, 0.0));
    d.pulse_guide(2, 100);
    REQUIRE(rig.sent(":Me#"));
    REQUIRE(rig.step_until([&] { return !d.get_is_pulse_guiding(); }, 50ms));
    d.move_axis(0, 20.0 * kSidereal);
    REQUIRE(rig.sent(":Me#", 2));
    d.move_axis(0, 0.0);
    REQUIRE(rig.step_until([&] { return !d.get_slewing(); }, 100ms));
    CHECK(rig.mount.count(":Ms#") == 0);
    CHECK(rig.mount.count(":Mn#") == 0);
    CHECK(rig.mount.protocol_violations().empty());
}

// Counts the WARN lines (Rainbow Astro tag or not) whose text holds @p needle, for one case.
class WarnCounter {
public:
    explicit WarnCounter(std::string needle)
        : needle_(std::move(needle)),
          sink_(alpacacore::logging::LogLevel::Warn, [this](alpacacore::logging::LogLevel level,
                                                            std::string_view message) {
              if (level == alpacacore::logging::LogLevel::Warn && message.find(needle_) != std::string_view::npos) {
                  const std::lock_guard<std::mutex> lock(mutex_);
                  ++count_;
              }
          }) {}
    int count() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return count_;
    }

private:
    std::string needle_;
    mutable std::mutex mutex_;
    int count_ = 0;
    alpacacore::test::CaseLogSink sink_;
};

// Puts the fake at hour angle @p ha (east negative), Dec @p dec, without a status tick.
void place_at_hour_angle(Rig& rig, double ha, double dec) {
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() - ha + 48.0, 24.0), dec);
}

// One PulseGuide in @p direction (0 N, 1 S) that must go out as @p expected, run to its end.
void pulse_expecting(Rig& rig, int direction, const std::string& expected) {
    const int sent = rig.mount.count(expected);
    rig.d().pulse_guide(direction, 100);
    REQUIRE(rig.sent(expected, sent + 1));
    REQUIRE(rig.step_until([&] { return !rig.d().get_is_pulse_guiding(); }, 50ms));
}

// Runs a GOTO to hour angle @p ha (east negative), Dec @p dec, to its landing.
void goto_hour_angle(Rig& rig, double ha, double dec) {
    rig.d().slew_to_coordinates_async(std::fmod(rig.mount.motion().lst_hours() - ha + 48.0, 24.0), dec);
    REQUIRE(rig.step_until([&] { return !rig.d().get_slewing(); }));
}

// One MoveAxis on axis 1 at @p rate that must go out as @p expected, then its stop.
void jog_dec_expecting(Rig& rig, double rate, const std::string& expected) {
    const int sent = rig.mount.count(expected);
    rig.d().move_axis(1, rate);
    REQUIRE(rig.sent(expected, sent + 1));
    rig.d().move_axis(1, 0.0);
    REQUIRE(rig.step_until([&] { return !rig.d().get_slewing(); }, 100ms));
}

// An MC model that never answers :CG3# (RST-protocol.md section 9 item 16): the side and the Dec sense come from the
// hour angle on the mount clock, as DestinationSideOfPier predicts it, latched at the connect and predicted again at
// a GOTO landing; one WARN per connection says so.
// Falsified by: rainbowastro_telescope_driver.cpp past_pole_of_locked() returning nullopt without the axis reading (no
// fallback: SideOfPier -1 and the pulses refused), predicted_past_pole() passing shortest_ra_delta_hours(ra, lst) (the
// hour angle negated), latch_pier_side_locked() logging the WARN on every call (pier_side_fallback_warned_ never set),
// clear_session_state_locked() not resetting pier_side_fallback_warned_ (no WARN after the reconnect) or
// pier_side_latch_ (the pre-reconnect side 1 kept), or start_jog_locked() sending the axis-1 rate sign without
// dec_wire_direction() (`(rate > 0.0 ? Direction::Positive : Direction::Negative)`: a positive rate goes out as :Ms# on
// pierEast).
TEST_CASE("Rainbow Astro Telescope Driver - without :CY#/:CG3# the pier side is predicted from the hour angle",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig(mc_options(), model_options(rainbow::Model::Mc700Ge));
    TelescopeDriver& d = rig.d();
    rig.mount.go_silent(":CG3#");
    const WarnCounter warns("predicted from the hour angle at the last GOTO");
    place_at_hour_angle(rig, 2.0, -60.0);  // west of the meridian: pierEast
    rig.connect_paused();
    d.set_tracking(true);
    CHECK(warns.count() == 1);  // the connect's first frame took the prediction
    CHECK(d.get_side_of_pier() == 0);
    CHECK(d.get_side_of_pier() == d.get_destination_side_of_pier(d.get_right_ascension(), -60.0));
    pulse_expecting(rig, 0, ":Mn#");  // North on pierEast
    pulse_expecting(rig, 1, ":Ms#");
    jog_dec_expecting(rig, 20.0 * kSidereal, ":Mn#");  // sky-referenced: positive is north
    jog_dec_expecting(rig, -20.0 * kSidereal, ":Ms#");

    goto_hour_angle(rig, -2.0, -60.0);  // east of the meridian: the landing predicts pierWest
    CHECK(d.get_side_of_pier() == 1);
    pulse_expecting(rig, 0, ":Ms#");  // North on pierWest
    jog_dec_expecting(rig, 20.0 * kSidereal, ":Ms#");
    CHECK(warns.count() == 1);  // once per connection, however often the fallback runs

    // A slew the driver did not command (the handset's) is not seen: the side holds until a driver slew, a
    // reading or a reconnect (documented). The reconnect predicts again.
    place_at_hour_angle(rig, 2.0, -60.0);
    rig.poll(1);
    CHECK(d.get_side_of_pier() == 1);
    d.set_connected(false);
    rig.connect_paused();
    CHECK(d.get_side_of_pier() == 0);
    CHECK(warns.count() == 2);
    CHECK(rig.mount.protocol_violations().empty());
}

// A mount that never answers :CG3# tracks across the meridian and keeps its side (counterweight up, as the RST does
// up to its handset limit): the latched prediction holds, where predicting again would flip SideOfPier and the Dec
// guide sense at hour angle 0. A Sync moves no axis, so it keeps the side too; a GOTO landing predicts again; a
// :CY#/:CG3# reading always wins.
// Falsified by: rainbowastro_telescope_driver.cpp past_pole_of_locked() predicting on every call (`if
// (!pier_side_latch_)` made always true: the side reads 0 and North goes out as :Mn# at hour angle +0.5),
// sync_to() calling repredict_pier_side_locked() (the side reads 0 after the Sync), or past_pole_of_locked() answering
// the latch before the axis reading (the side stays 1 once :CG3# answers).
TEST_CASE("Rainbow Astro Telescope Driver - the predicted pier side holds while the mount tracks across the meridian",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(180));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_dec_axis_offset(70.0);
    rig.mount.go_silent(":CG3#");
    rig.mount.set_pier_side_override(1);  // the mount keeps pierWest while it tracks
    place_at_hour_angle(rig, -0.5, 30.0);
    rig.connect_paused();
    d.set_tracking(true);
    REQUIRE(d.get_side_of_pier() == 1);
    pulse_expecting(rig, 0, ":Ms#");  // North on pierWest

    // One hour of tracking in 20 s steps (each under util::kLinkStalenessBound), the poll's fast tier each step.
    const double ra = rig.mount.motion().ra_hours();
    for (int step = 0; step < 180; ++step) {
        rig.clock.advance(20s);
        rig.poll(1);
    }
    const double ha = std::remainder(rig.mount.motion().lst_hours() - ra, 24.0);
    REQUIRE(ha == Catch::Approx(0.5).margin(0.02));
    REQUIRE(d.get_right_ascension() == Catch::Approx(ra).margin(0.001));  // tracking held the RA
    CHECK(d.get_destination_side_of_pier(ra, 30.0) == 0);                 // a fresh prediction would say pierEast
    CHECK(d.get_side_of_pier() == 1);
    const int north_before = rig.mount.count(":Mn#");
    pulse_expecting(rig, 0, ":Ms#");
    CHECK(rig.mount.count(":Mn#") == north_before);

    // A re-centring Sync there keeps the side: no axis moved.
    rig.call_stepping([&] { d.sync_to_coordinates(ra, 30.0); });
    CHECK(d.get_side_of_pier() == 1);
    pulse_expecting(rig, 0, ":Ms#");
    CHECK(rig.mount.count(":Mn#") == north_before);

    // A GOTO landing predicts again: over to pierEast, then back.
    rig.mount.set_pier_side_override(std::nullopt);
    goto_hour_angle(rig, 2.0, 30.0);
    CHECK(d.get_side_of_pier() == 0);
    pulse_expecting(rig, 0, ":Mn#");
    goto_hour_angle(rig, -2.0, 30.0);
    CHECK(d.get_side_of_pier() == 1);
    pulse_expecting(rig, 0, ":Ms#");

    // The axis reading wins over the latch once :CG3# answers in the slow tier.
    rig.mount.set_pier_side_override(0);
    rig.mount.go_silent(":CG3#", 0);
    rig.poll(5);
    CHECK(d.get_side_of_pier() == 0);
    pulse_expecting(rig, 0, ":Mn#");
    CHECK(rig.mount.protocol_violations().empty());
}

// One Dec MoveAxis on a mount without :CG3#, @p seconds long at the maximum rate towards @p sign (+1 north), with one
// status tick a second. The jog still runs at the return.
void run_dec_jog(Rig& rig, int sign, int seconds) {
    const std::string move = rig.d().get_side_of_pier() == (sign > 0 ? 1 : 0) ? ":Ms#" : ":Mn#";
    const int sent = rig.mount.count(move);
    rig.d().move_axis(1, sign * kMaxRate);
    REQUIRE(rig.sent(move, sent + 1));
    for (int s = 0; s < seconds; ++s) {
        rig.clock.advance(1s);
        rig.poll(1);
    }
}

// The change of the reported Declination over one 1 s North pulse.
double north_pulse_dec_change(Rig& rig) {
    const double before = rig.mount.sky_position().second;
    const int moves = rig.mount.count(":Ms#") + rig.mount.count(":Mn#");
    rig.d().pulse_guide(0, 1000);
    REQUIRE(alpacacore::test::wait_until([&] { return rig.mount.count(":Ms#") + rig.mount.count(":Mn#") == moves + 1; },
                                         kWireBound));
    REQUIRE(rig.step_until([&] { return !rig.d().get_is_pulse_guiding(); }, 50ms));
    return rig.mount.sky_position().second - before;
}

// #3986: without :CG3# the driver follows its own Dec MoveAxis through the pole, where the reported RA goes to the
// other half of the hour circle. Each end of the jog leaves the right side and a North pulse that raises Dec, with no
// status tick in between, in both hemispheres.
// Falsified by: rainbowastro_telescope_driver.cpp follow_dec_jog_locked() not turning the side over at the RA jump, or
// pulse_guide() and start_jog_locked() not reading the position back first (refresh_dec_jog_side_locked()).
TEST_CASE("Rainbow Astro Telescope Driver - a Dec MoveAxis through the pole turns the unread pier side over",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    const int pole = GENERATE(+1, -1);  // the visible pole of a northern and of a southern site
    const double ha = GENERATE(2.0, -2.0);
    CAPTURE(pole, ha);
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.motion().set_site(pole * 46.0, 7.0);
    rig.mount.go_silent(":CG3#");
    place_at_hour_angle(rig, ha, pole * 80.0);
    d.set_move_axis_time_limit(std::chrono::seconds(4));
    rig.connect_paused();
    d.set_tracking(true);
    const int before = ha > 0.0 ? 0 : 1;
    REQUIRE(d.get_side_of_pier() == before);

    SECTION("a client stop, the last second of the jog unseen by the poll") {
        run_dec_jog(rig, pole, 1);
        CHECK(d.get_side_of_pier() == before);  // 86 degrees: not there yet
        rig.clock.advance(1s);                  // 92.5
        d.move_axis(1, 0.0);
    }
    SECTION("a client stop after the poll followed the jog") {
        run_dec_jog(rig, pole, 3);
        CHECK(d.get_side_of_pier() == 1 - before);  // while it still runs
        d.move_axis(1, 0.0);
    }
    SECTION("AbortSlew") {
        run_dec_jog(rig, pole, 1);
        rig.clock.advance(1s);
        rig.abort_slew_stepping();
    }
    SECTION("the MoveAxis cap") {
        run_dec_jog(rig, pole, 1);
        REQUIRE(rig.step_until([&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
    }
    SECTION("a MoveAxis the other way, over the running one") {
        run_dec_jog(rig, pole, 1);
        rig.clock.advance(1s);
        // The sky sense is reversed past the pole, so the reverse rate is the same mechanical direction.
        const std::string move = before == (pole > 0 ? 1 : 0) ? ":Ms#" : ":Mn#";
        const int sent = rig.mount.count(move);
        d.move_axis(1, -pole * kMaxRate);
        CHECK(rig.sent(move, sent + 1));
        d.move_axis(1, 0.0);
    }
    CHECK(north_pulse_dec_change(rig) > 0.001);
    CHECK(d.get_side_of_pier() == 1 - before);

    // And back over the pole, from where the axis is: a busy host can end the capped jog some clock steps late.
    const double past_pole = 90.0 - std::abs(rig.mount.sky_position().second);
    d.set_move_axis_time_limit(std::chrono::seconds(60));
    run_dec_jog(rig, pole, static_cast<int>(past_pole / kMaxRate) + 2);
    d.move_axis(1, 0.0);
    CHECK(north_pulse_dec_change(rig) > 0.001);
    CHECK(d.get_side_of_pier() == before);
    CHECK(rig.mount.protocol_violations().empty());
}

// A Rig without :CG3#, connected with the poll paused, Tracking on, at hour angle @p ha and Dec @p dec.
void connect_unread_side(Rig& rig, double ha, double dec) {
    rig.mount.go_silent(":CG3#");
    place_at_hour_angle(rig, ha, dec);
    rig.connect_paused();
    rig.d().set_tracking(true);
}

// #3986: the mount tracked past the meridian and kept pierWest, so the hour-angle rule is wrong there. A Dec jog that
// passes no pole keeps the side; one through the pole turns over the side the mount had, not the predicted one.
// Falsified by: rainbowastro_telescope_driver.cpp follow_dec_jog_locked() predicting the side from the hour angle
// (repredict_pier_side_locked()) instead of turning it over at the RA jump.
TEST_CASE("Rainbow Astro Telescope Driver - a Dec MoveAxis past the meridian keeps the side it had",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_pier_side_override(1);
    connect_unread_side(rig, -0.5, -80.0);
    place_at_hour_angle(rig, 0.5, -80.0);  // an hour later: the RA held, the hour angle passed 0
    rig.poll(1);
    REQUIRE(d.get_side_of_pier() == 1);

    run_dec_jog(rig, +1, 3);  // away from the pole
    d.move_axis(1, 0.0);
    CHECK(north_pulse_dec_change(rig) > 0.001);
    CHECK(d.get_side_of_pier() == 1);
    run_dec_jog(rig, -1, 6);  // through it
    d.move_axis(1, 0.0);
    CHECK(north_pulse_dec_change(rig) > 0.001);
    CHECK(d.get_side_of_pier() == 0);
}

// #3986: an RA MoveAxis beside the Dec one, with no position reading for 20 s: the RA axis alone moves the RA by more
// than 6 h, and no pole was passed.
// Falsified by: rainbowastro_telescope_driver.cpp follow_dec_jog_locked() not allowing for the RA jog (`jog_rate_[0] *
// elapsed` taken as 0): the side turns over.
TEST_CASE("Rainbow Astro Telescope Driver - an RA MoveAxis beside a Dec one does not turn the unread pier side over",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    connect_unread_side(rig, 2.0, -60.0);
    REQUIRE(d.get_side_of_pier() == 0);
    d.move_axis(0, -kMaxRate);
    d.move_axis(1, kMaxRate);
    REQUIRE(rig.sent(":Mn#"));
    rig.clock.advance(20s);  // 125 degrees on each axis: Dec -60 to +65
    rig.poll(1);
    CHECK(d.get_side_of_pier() == 0);
    d.move_axis(1, 0.0);
    d.move_axis(0, 0.0);
    CHECK(north_pulse_dec_change(rig) > 0.001);
}

// #3986: a slow Dec jog over a pole a pointing model does not put at Dec 90 exactly: the RA goes round in steps, none
// of them 6 h. TODO(rainbowastro-hw): whether the mount applies such a model to :GR#.
// Falsified by: rainbowastro_telescope_driver.cpp follow_dec_jog_locked() taking each reading near the pole as the
// new reference (`ra_settled` always true): the side stays.
TEST_CASE("Rainbow Astro Telescope Driver - a slow Dec MoveAxis over the pole adds the RA steps up",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    connect_unread_side(rig, 2.0, -89.9);
    REQUIRE(d.get_side_of_pier() == 0);
    rig.mount.override_reply(":GR#", ":GR02:00:00.0#", 1);
    rig.mount.override_reply(":GD#", ":GD-89*30:00.0#");
    rig.poll(1);
    d.move_axis(1, -20.0 * kSidereal);
    for (const auto& [reply, side] : std::vector<std::pair<std::string, int>>{
             {":GR06:00:00.0#", 0}, {":GR10:00:00.0#", 1}, {":GR14:00:00.0#", 1}, {":GR10:00:00.0#", 1}}) {
        CAPTURE(reply);
        rig.mount.override_reply(":GR#", reply, 1);
        rig.clock.advance(1s);
        rig.poll(1);
        CHECK(d.get_side_of_pier() == side);
    }
}

// #3986: the Dec axis may slow down through the pole after the stop, so it is watched for 5 s more; from then on an RA
// jump is not the driver's jog (the handset's slew, a Sync there), and the side stays.
// Falsified by: rainbowastro_telescope_driver.cpp follow_dec_jog_locked() ending the watch at the first reading after
// the stop (`else if (!watch.quiet_since)` branch resetting dec_jog_watch_), or never ending it.
TEST_CASE("Rainbow Astro Telescope Driver - a stopped Dec MoveAxis is watched for the pole until the axis rests",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    connect_unread_side(rig, 2.0, -80.0);
    run_dec_jog(rig, -1, 1);
    d.move_axis(1, 0.0);
    rig.poll(1);
    REQUIRE(d.get_side_of_pier() == 0);
    place_at_hour_angle(rig, -10.0, -89.0);  // the run-out took it through the pole
    rig.clock.advance(1s);
    rig.poll(1);
    CHECK(d.get_side_of_pier() == 1);
    rig.clock.advance(4s);
    rig.poll(1);  // 5 s after the first reading at rest: the last one followed
    place_at_hour_angle(rig, 2.0, -80.0);
    rig.clock.advance(1s);
    rig.poll(1);
    CHECK(d.get_side_of_pier() == 1);
}

// #3986: straight after a Dec jog through the pole, with no status tick in between, a command that moves the reported
// RA with no axis (a Sync, a UTCDate or a site write) must not lose the crossing or count as one.
// Falsified by: rainbowastro_telescope_driver.cpp sync_to(), write_mount_clock_locked() or write_site_coordinate() not
// calling end_dec_jog_watch_locked(), or end_dec_jog_watch_locked() dropping the watch without the last reading.
TEST_CASE("Rainbow Astro Telescope Driver - a Sync or a clock or site write after a Dec MoveAxis keeps the crossing",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    connect_unread_side(rig, 2.0, -80.0);
    run_dec_jog(rig, -1, 1);
    rig.clock.advance(1s);
    d.move_axis(1, 0.0);
    REQUIRE(d.get_side_of_pier() == 0);  // the crossing is not read yet
    SECTION("Sync") {
        const auto [ra, dec] = rig.mount.sky_position();
        rig.call_stepping([&] { d.sync_to_coordinates(ra, dec); });
    }
    SECTION("UTCDate") { d.set_utc_date(d.get_utc_date()); }
    SECTION("SiteLongitude") { d.set_site_longitude(d.get_site_longitude()); }
    CHECK(d.get_side_of_pier() == 1);
    // The write moved the reported RA by 12 h: no crossing.
    const auto [ra, dec] = rig.mount.sky_position();
    rig.mount.set_position(std::fmod(ra + 12.0, 24.0), dec);
    rig.poll(1);
    CHECK(d.get_side_of_pier() == 1);
}

// #3986: after a Dec jog the driver asks for the position before the next Dec command, and refuses the command when
// the mount does not answer: a guess would guide the wrong way.
// Falsified by: rainbowastro_telescope_driver.cpp refresh_dec_jog_side_locked() returning when the position read
// failed (`if (!position) return;`): the pulse goes out on the old side.
TEST_CASE("Rainbow Astro Telescope Driver - Dec motion is refused while a Dec MoveAxis has no position after it",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    connect_unread_side(rig, 2.0, -80.0);
    run_dec_jog(rig, -1, 1);
    rig.clock.advance(1s);
    d.move_axis(1, 0.0);
    const std::size_t base = rig.mount.commands().size();
    rig.mount.go_silent(":GR#", 2);
    const std::string pulse = alpaca_error_message([&] { d.pulse_guide(0, 100); }, AlpacaError::DriverException);
    CHECK(pulse.find("PulseGuide: the mount did not report its position") != std::string::npos);
    const std::string jog = alpaca_error_message([&] { d.move_axis(1, kMaxRate); }, AlpacaError::DriverException);
    CHECK(jog.find("MoveAxis: the mount did not report its position") != std::string::npos);
    for (const std::string& command : rig.commands_from(base)) {
        CAPTURE(command);
        CHECK(command.starts_with(":G"));
    }
    CHECK_FALSE(d.get_is_pulse_guiding());
    CHECK_FALSE(d.get_slewing());
    CHECK(north_pulse_dec_change(rig) > 0.001);  // the mount answers again
}

// #3986: a session that ends during a Dec jog through the pole forgets the side; the next Connect predicts it from
// where the mount stopped.
// Falsified by: rainbowastro_telescope_driver.cpp clear_session_state_locked() keeping dec_jog_watch_ and
// pier_side_latch_ (`pier_side_latch_.reset(); dec_jog_watch_.reset();` removed): the old side comes back.
TEST_CASE("Rainbow Astro Telescope Driver - a session that ends in a Dec MoveAxis through the pole reads the side anew",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    connect_unread_side(rig, 2.0, -80.0);
    run_dec_jog(rig, -1, 1);
    rig.clock.advance(1s);
    SECTION("Disconnect") {
        d.set_connected(false);
        place_at_hour_angle(rig, -1.0, -80.0);  // the handset's slew meanwhile, to the other side with no RA jump
        rig.connect_paused();
    }
    SECTION("the link is lost") {
        REQUIRE(rig.mount.drop_link());
        (void)rainbow::poll_status_tick_for_testing(d, 1);
        REQUIRE_FALSE(d.get_connected());
        rig.clock.advance(1s);  // the axis still turns
        rig.call_stepping([&] { d.set_connected(true); });
    }
    CHECK(rig.mount.jog_direction(Axis::Dec) == 0);
    CHECK(d.get_side_of_pier() == 1);
    CHECK(north_pulse_dec_change(rig) > 0.001);
}

// #3986: with :CY# and :CG3# read, a Dec jog drops the angle of an earlier tick, and the next Dec command reads it
// again; when that read fails the side followed through the pole answers. North of the equator, where the angle passes
// 90 degrees at the visible pole.
// Falsified by: rainbowastro_telescope_driver.cpp sample_locked() keeping the axis angle of an earlier tick during a
// Dec jog, or refresh_dec_jog_side_locked() not writing the :CY# reading to the frame.
TEST_CASE("Rainbow Astro Telescope Driver - a Dec MoveAxis through the pole drops the axis angle read before it",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.motion().set_site(46.0, 7.0);
    place_at_hour_angle(rig, 2.0, 80.0);
    rig.connect_paused();
    d.set_tracking(true);
    REQUIRE(d.get_side_of_pier() == 0);
    run_dec_jog(rig, +1, 3);
    CHECK(d.get_side_of_pier() == 1);
    d.move_axis(1, 0.0);
    const int asked = rig.mount.count(":CY#");
    SECTION(":CY# answers") {
        CHECK(north_pulse_dec_change(rig) > 0.001);
        CHECK(d.action("motionsafety", "").find("mechanical") != std::string::npos);
    }
    SECTION(":CY# does not answer") {
        rig.mount.go_silent(":CY#", 1);
        CHECK(north_pulse_dec_change(rig) > 0.001);
        CHECK(d.action("motionsafety", "").find("ha_model") != std::string::npos);
    }
    SECTION("the link drops at :CY#") {
        rig.mount.hang_up_on(":CY#");
        CHECK(error_code_of([&] { d.pulse_guide(0, 100); }) == AlpacaError::NotConnected);
        return;
    }
    CHECK(rig.mount.count(":CY#") == asked + 1);
    CHECK(d.get_side_of_pier() == 1);
}

// #3986: the slow tier read :CY# short of the pole, then the jog went through it and stopped before the next tick. That
// angle must not answer after the stop: SideOfPier keeps the crossing until the slow tier reads :CY# again, and the
// next Dec command guides the right way also when its own :CY# read fails.
// Falsified by: rainbowastro_telescope_driver.cpp sample_locked() dropping the axis angle of an earlier tick only while
// the jog runs (`if (jog_[1])`), not while it is still followed: the side goes back at the tick after the stop.
TEST_CASE("Rainbow Astro Telescope Driver - an axis angle read before the pole is not served after the MoveAxis stop",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    const bool answers_again = GENERATE(true, false);
    CAPTURE(answers_again);
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.motion().set_site(46.0, 7.0);
    place_at_hour_angle(rig, 2.0, 80.0);
    rig.connect_paused();
    d.set_tracking(true);
    REQUIRE(d.get_side_of_pier() == 0);
    d.move_axis(1, kMaxRate);
    REQUIRE(rig.sent(":Mn#"));
    rig.clock.advance(1s);
    const int asked = rig.mount.count(":CY#");
    rig.poll(5);  // 86 degrees
    REQUIRE(rig.mount.count(":CY#") == asked + 1);
    REQUIRE(d.get_side_of_pier() == 0);
    rig.clock.advance(1s);  // 92.5
    d.move_axis(1, 0.0);
    for (int tick = 6; tick <= 9; ++tick) {
        CAPTURE(tick);
        rig.poll(tick);
        CHECK(d.get_side_of_pier() == 1);
    }
    if (!answers_again) rig.mount.go_silent(":CY#", 1);
    CHECK(north_pulse_dec_change(rig) > 0.001);
    CHECK(d.get_side_of_pier() == 1);
    rig.poll(10);
    CHECK(d.get_side_of_pier() == 1);
    CHECK(d.action("motionsafety", "").find("mechanical") != std::string::npos);
}

// A Sync can move the :CG3# zero (the vendor V2.0.10 changelog; the fake shifts it by 100 degrees here). When the
// re-read after the Sync fails, the pre-sync offset is dropped, not kept: kept, the new :CY# angle less the old offset
// reads pierWest at hour angle +2. The side read before the Sync covers the gap and the slow tier reads :CG3# again.
// Falsified by: rainbowastro_telescope_driver.cpp sync_to() keeping dec_axis_offset_ when its :CG3# read fails (the
// `dec_axis_offset_.reset();` before the :Ck removed): the side reads 1 and North goes out as :Ms#.
TEST_CASE("Rainbow Astro Telescope Driver - a Sync whose :CG3# re-read fails drops the stale offset",
          "[rainbowastro][telescope][unit]") {
    namespace util = alpacacore::util;
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_sync_cg3_shift(100.0);
    place_at_hour_angle(rig, 2.0, 30.0);  // pierEast: :CY# 30, :CG3# 0
    rig.connect_paused();
    d.set_tracking(true);
    REQUIRE(d.get_side_of_pier() == 0);

    rig.mount.go_silent(":CG3#", 1);
    const int cg3_before = rig.mount.count(":CG3#");
    rig.call_stepping([&] { d.sync_to_coordinates(d.get_right_ascension(), d.get_declination()); });
    REQUIRE(rig.mount.count(":CG3#") == cg3_before + 1);  // the Sync asked, and got no reply
    CHECK(d.get_side_of_pier() == 0);                     // kept, not :CY# 130 less the stale 0
    CHECK(d.action("motionsafety", "") == util::format_motion_safety(true, util::PierSideSource::HaModel, false));
    pulse_expecting(rig, 0, ":Mn#");

    rig.poll(5);  // the slow tier reads :CG3# 100 again
    CHECK(rig.mount.count(":CG3#") == cg3_before + 2);
    CHECK(d.get_side_of_pier() == 0);
    CHECK(d.action("motionsafety", "") == util::format_motion_safety(true, util::PierSideSource::Mechanical, false));
    CHECK(rig.mount.protocol_violations().empty());
}

// A reading replaces the predicted side, and the side it gave stays when the reading is lost: the mount is on
// pierWest at hour angle +2 (it tracked past the meridian), so the connect's prediction (pierEast) and a fresh one are
// both wrong. A Sync shifts the :CG3# zero here, so the pre-sync :CY# angle does not go with the new zero either.
// Falsified by: rainbowastro_telescope_driver.cpp past_pole_of_locked() not recording the reading (`pier_side_latch_ =
// past;` removed: the connect's 0 comes back after the first Sync), or sync_to() keeping the held :CY# angle when its
// re-read fails (its reset before the :Ck removed: 150 less the new zero 100 reads pierEast after the second Sync).
TEST_CASE("Rainbow Astro Telescope Driver - a lost axis reading keeps the pier side it gave",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.go_silent(":CY#");
    rig.mount.set_pier_side_override(1);
    place_at_hour_angle(rig, 2.0, 30.0);
    rig.connect_paused();
    d.set_tracking(true);
    REQUIRE(d.get_side_of_pier() == 0);  // predicted: wrong, and nothing tells the driver so

    const auto read_axis_again = [&] {
        rig.mount.go_silent(":CY#", 0);
        rig.mount.go_silent(":CG3#", 0);
        rig.poll(5);
        REQUIRE(d.get_side_of_pier() == 1);
    };
    read_axis_again();

    // The :CG3# re-read after a Sync fails.
    rig.mount.go_silent(":CG3#");
    rig.call_stepping([&] { d.sync_to_coordinates(d.get_right_ascension(), d.get_declination()); });
    CHECK(d.get_side_of_pier() == 1);
    pulse_expecting(rig, 0, ":Ms#");
    read_axis_again();

    // The :CY# re-read after a Sync fails, with the zero moved by the Sync.
    rig.mount.set_sync_cg3_shift(100.0);
    rig.mount.go_silent(":CY#");
    rig.call_stepping([&] { d.sync_to_coordinates(d.get_right_ascension(), d.get_declination()); });
    CHECK(d.get_side_of_pier() == 1);
    pulse_expecting(rig, 0, ":Ms#");
    CHECK(rig.mount.protocol_violations().empty());
}

// Without :CY# a slew that ended short of its target may have changed the side, so it is predicted again; a stopped
// MoveAxis and a GOTO the mount refused changed nothing, so the side stays. place_at_hour_angle() then stands for
// tracking across the meridian (or the handset): the held side and a fresh prediction differ.
// Falsified by: rainbowastro_telescope_driver.cpp run_stop_check() not calling repredict_pier_side_locked() (1 after
// the aborted GOTO), or calling it whatever was stopped (`if (check.slew_moved)` made always true: 1 after the
// aborted MoveAxis); keep_motion_failure_locked() not calling it (1 after the cancelled GOTO), or calling it for a
// refused target (`if (moved)` made always true: 1 after the refused GOTO).
TEST_CASE(
    "Rainbow Astro Telescope Driver - a slew that ended early predicts the pier side again, a stopped jog keeps it",
    "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.go_silent(":CY#");
    const auto hour_angle = [&] {
        return std::remainder(rig.mount.motion().lst_hours() - rig.mount.motion().ra_hours(), 24.0);
    };
    const auto start_goto = [&](double ha) {
        const int sent = rig.mount.count(":MS#");
        d.slew_to_coordinates_async(std::fmod(rig.mount.motion().lst_hours() - ha + 48.0, 24.0), -30.0);
        REQUIRE(rig.sent(":MS#", sent + 1));
    };

    SECTION("a GOTO that ended early") {
        place_at_hour_angle(rig, -2.0, -30.0);
        rig.connect_paused();
        d.set_tracking(true);
        REQUIRE(d.get_side_of_pier() == 1);
        start_goto(4.0);
        REQUIRE(rig.step_until([&] { return hour_angle() > 1.0; }));
        REQUIRE(rig.mount.goto_active());
        SECTION("stopped by AbortSlew") { rig.abort_slew_stepping(); }
        SECTION("cancelled at the hand controller") {
            rig.poll(1);  // the RA the poll last read is what the failure predicts from
            rig.mount.end_goto_with('E');
            REQUIRE(rig.step_until([&] { return throws([&] { return d.get_slewing(); }); }));
        }
        CHECK(d.get_side_of_pier() == 0);
    }
    SECTION("nothing that can change the side moved") {
        place_at_hour_angle(rig, 2.0, -30.0);
        rig.connect_paused();
        d.set_tracking(true);
        REQUIRE(d.get_side_of_pier() == 0);
        place_at_hour_angle(rig, -1.0, -30.0);
        rig.poll(1);
        REQUIRE(d.get_side_of_pier() == 0);
        SECTION("a MoveAxis stopped by AbortSlew") {
            d.move_axis(0, 20.0 * kSidereal);
            REQUIRE(rig.sent(":Me#"));
            rig.abort_slew_stepping();
        }
        SECTION("a GOTO refused at the altitude limits") {
            rig.mount.set_altitude_limits(89.0, 91.0);
            start_goto(-1.5);
            REQUIRE(rig.step_until([&] { return throws([&] { return d.get_slewing(); }); }));
        }
        CHECK(d.get_side_of_pier() == 0);
    }
    CHECK(rig.mount.protocol_violations().empty());
}

// The connect missed :CG3# once: the poll's slow tier asks it again, with the optional-read back-off, until it
// answers, and never once it is known. The fake is pinned pierWest at hour angle +2 (a mount that tracked past the
// meridian), so the hour-angle fallback (pierEast) and the restored axis reading (pierWest) differ.
// Falsified by: rainbowastro_telescope_driver.cpp sample_locked() not re-reading :CG3# while dec_axis_offset_ is unset
// (the side stays predicted), re-reading it once known, reading it without optional_read()'s back-off, or re-reading it
// in the connect's seed.
TEST_CASE("Rainbow Astro Telescope Driver - a :CG3# the connect missed is asked again in the slow poll tier",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_dec_axis_offset(70.0);
    rig.mount.set_pier_side_override(1);
    rig.mount.go_silent(":CG3#", 4);  // the connect, then ticks 5, 10 and 15
    place_at_hour_angle(rig, 2.0, -60.0);
    rig.connect_paused();
    CHECK(rig.mount.count(":CG3#") == 1);  // the seed does not ask again
    CHECK(d.get_side_of_pier() == 0);      // predicted from the hour angle

    rig.poll(1);  // not the slow tier
    CHECK(rig.mount.count(":CG3#") == 1);
    for (const int tick : {5, 10, 15}) {
        rig.poll(tick);
    }
    CHECK(rig.mount.count(":CG3#") == 4);
    CHECK(d.get_side_of_pier() == 0);
    rig.poll(20);  // backed off after three misses
    CHECK(rig.mount.count(":CG3#") == 4);
    rig.poll(60);  // the back-off's every-60th tick asks, and it answers
    CHECK(rig.mount.count(":CG3#") == 5);
    CHECK(d.get_side_of_pier() == 1);  // the axis reading again
    d.set_tracking(true);
    pulse_expecting(rig, 0, ":Ms#");  // North on pierWest
    rig.poll(25);
    CHECK(rig.mount.count(":CG3#") == 5);  // known: not asked again
    CHECK(rig.mount.protocol_violations().empty());
}

// A failed :CY# re-read after a move drops the pre-move axis reading until the next slow-tick :CY# answers. After a
// GOTO the side and the Dec sense are the hour-angle prediction of where it ended (pierEast at hour angle +2), not the
// stale pierWest; after a stopped MoveAxis they stay as last read. The fake is pinned pierWest throughout, so the
// restored reading is pierWest again.
// Falsified by: rainbowastro_telescope_driver.cpp land_motion() keeping the stale angle when :CY# fails
// (`frame.axis_angles.reset();` removed after "A failed read leaves the branch unknown"), or run_stop_check() doing
// the same after AbortSlew (`frame.axis_angles.reset();  // as the landing` removed): SideOfPier would read 1 and
// North go out as :Ms# after the GOTO, and the motionsafety action would report the stale angle as mechanical after the
// MoveAxis.
TEST_CASE("Rainbow Astro Telescope Driver - a failed :CY# re-read after a move drops the stale pier side",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_dec_axis_offset(70.0);
    rig.mount.set_pier_side_override(1);
    place_at_hour_angle(rig, -2.0, -60.0);
    rig.connect_paused();
    d.set_tracking(true);
    REQUIRE(d.get_side_of_pier() == 1);  // the axis reading

    // A GOTO to hour angle +2 lands with :CY# silent.
    rig.mount.go_silent(":CY#");
    const double target_ra = std::fmod(rig.mount.motion().lst_hours() - 2.0 + 24.0, 24.0);
    const int cy_before_goto = rig.mount.count(":CY#");
    d.slew_to_coordinates_async(target_ra, -60.0);
    REQUIRE(rig.step_until([&] { return !d.get_slewing(); }));
    REQUIRE(rig.mount.count(":CY#") > cy_before_goto);  // the landing asked
    CHECK(d.get_side_of_pier() == 0);
    pulse_expecting(rig, 0, ":Mn#");

    // The next slow tick's :CY# restores the axis reading.
    rig.mount.go_silent(":CY#", 0);
    rig.poll(5);
    CHECK(d.get_side_of_pier() == 1);
    pulse_expecting(rig, 0, ":Ms#");

    // A Dec MoveAxis ended by AbortSlew, whose stop check meets a silent :CY# (a MoveAxis(1, 0) of a jog runs no stop
    // check and reads no :CY#: the next slow tick does).
    rig.mount.go_silent(":CY#");
    const int north = rig.mount.count(":Ms#");
    d.move_axis(1, 20.0 * kSidereal);
    REQUIRE(rig.sent(":Ms#", north + 1));
    const int cy_before_stop = rig.mount.count(":CY#");
    rig.abort_slew_stepping();
    REQUIRE(rig.mount.count(":CY#") > cy_before_stop);  // the stop check asked
    CHECK(d.action("motionsafety", "") ==
          alpacacore::util::format_motion_safety(true, alpacacore::util::PierSideSource::HaModel, false));
    CHECK(d.get_side_of_pier() == 1);
    pulse_expecting(rig, 0, ":Ms#");

    rig.mount.go_silent(":CY#", 0);
    rig.poll(10);
    CHECK(d.get_side_of_pier() == 1);
    CHECK(rig.mount.protocol_violations().empty());
}

// A client's southern SiteLatitude write logs at INFO (decision 0007 rule 9); the connect's WARN comes from the site
// the mount reports, so a client reaches it again only through a reconnect, once per Connect.
// Falsified by: rainbowastro_telescope_driver.cpp read_site_locked() not logging the southern-site WARN, or logging it
// for a northern site too; set_site_latitude() not logging the INFO for a negative latitude, logging it for a
// positive one, or logging it at WARN.
TEST_CASE("Rainbow Astro Telescope Driver - a southern site logs one WARN at connect",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;  // the fake's made-up site is at 33.9 S
    TelescopeDriver& d = rig.d();
    // The WARN and INFO lines that name the northern-only verification (one sink: the logger holds one).
    std::mutex count_mutex;
    int warn_lines = 0;
    int info_lines = 0;
    const alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel level, std::string_view message) {
            if (message.find("verified in the northern hemisphere only") == std::string_view::npos) return;
            const std::lock_guard<std::mutex> lock(count_mutex);
            if (level == alpacacore::logging::LogLevel::Warn) ++warn_lines;
            if (level == alpacacore::logging::LogLevel::Info) ++info_lines;
        });
    const auto warns = [&] {
        const std::lock_guard<std::mutex> lock(count_mutex);
        return warn_lines;
    };
    const auto infos = [&] {
        const std::lock_guard<std::mutex> lock(count_mutex);
        return info_lines;
    };
    rig.connect_paused();
    CHECK(warns() == 1);
    (void)d.get_side_of_pier();
    rig.poll(5);
    CHECK(warns() == 1);
    d.set_site_latitude(46.0);  // written to the mount (:St)
    CHECK(infos() == 0);
    d.set_connected(false);
    rig.connect_paused();
    CHECK(warns() == 1);  // the mount now reports a northern site
    d.set_site_latitude(-33.9);
    CHECK(infos() == 1);
    CHECK(warns() == 1);
    d.set_connected(false);
    rig.connect_paused();
    CHECK(warns() == 2);  // the mount reports the client's southern site
    CHECK(infos() == 1);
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
// answering a side while neither the :CG3# offset nor the site is known.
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
    SECTION("unknown (-1) when :CG3# did not answer and the mount reported no site") {
        Rig rig;
        rig.mount.go_silent(":CG3#");
        rig.mount.go_silent(":Gt#");
        rig.connect_paused();
        CHECK(rig.d().get_side_of_pier() == -1);
    }
}

// ConformU's extended SideOfPier test compares the prediction with the side the mount lands on.
// Falsified by: rainbowastro_telescope_driver.cpp get_destination_side_of_pier() passing shortest_ra_delta_hours(ra,
// lst) (the hour angle negated), answering 1 - side or skipping the command gate (no NotConnected), or
// local_sidereal_hours_locked() taking the longitude West-positive or the UTC from the host clock instead of
// utc_offset_ (the answer would not move with the UTCDate write).
TEST_CASE("Rainbow Astro Telescope Driver - DestinationSideOfPier is the hour-angle rule on the mount clock",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    TelescopeDriver& d = rig.d();
    require_alpaca_error([&] { (void)d.get_destination_side_of_pier(1.0, 0.0); }, AlpacaError::NotConnected);
    rig.connect_paused();
    // The fake mount's own sidereal time, not the driver's: a driver LST that is wrong (a West-positive longitude, the
    // host clock) then gives the wrong side instead of a self-consistent answer.
    const double lst = rig.mount.motion().lst_hours();
    CHECK(std::fabs(std::remainder(d.get_sidereal_time() - lst, 24.0)) < 0.01);
    const double east = std::fmod(lst + 2.0, 24.0);          // hour angle -2 h
    const double west = std::fmod(lst + 22.0, 24.0);         // hour angle +2 h
    CHECK(d.get_destination_side_of_pier(east, 30.0) == 1);  // pierWest, through the pole
    CHECK(d.get_destination_side_of_pier(west, 30.0) == 0);  // pierEast, normal
    // The mechanical SideOfPier agrees once the mount stands there.
    rig.mount.set_position(east, 30.0);
    rig.poll(5);
    CHECK(d.get_side_of_pier() == d.get_destination_side_of_pier(east, 30.0));
    rig.mount.set_position(west, 30.0);
    rig.poll(5);
    CHECK(d.get_side_of_pier() == d.get_destination_side_of_pier(west, 30.0));
    // A client UTCDate write 4 h ahead moves the meridian: the same RA is now west of it.
    d.set_utc_date(d.get_utc_date() + std::chrono::hours(4));
    CHECK(d.get_destination_side_of_pier(east, 30.0) == 0);
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp RainbowAstroTelescopeDriver() not seeding site_elevation_m_ from
// TelescopeOptions::site_elevation_m, or a connect that re-applies or resets it (OnStep's pattern; the client's 42 m
// would revert).
TEST_CASE("Rainbow Astro Telescope Driver - a configured site elevation is served until a client writes another",
          "[rainbowastro][telescope][unit]") {
    rainbow::TelescopeOptions options;
    options.site_elevation_m = 1234.5;
    Rig rig({}, options);
    TelescopeDriver& d = rig.d();
    require_alpaca_error([&] { (void)d.get_site_elevation(); }, AlpacaError::NotConnected);
    rig.connect();
    CHECK(d.get_site_elevation() == 1234.5);
    d.set_site_elevation(42.0);
    CHECK(d.get_site_elevation() == 42.0);
    d.set_connected(false);
    rig.connect();
    CHECK(d.get_site_elevation() == 42.0);  // a reconnect keeps the client's value
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp configured_site_elevation() passing a value outside -300..10000 m or
// a non-finite one (SiteElevation would serve a height the setter refuses).
TEST_CASE("Rainbow Astro Telescope Driver - a configured site elevation outside the setter range stays unset",
          "[rainbowastro][telescope][unit]") {
    const double configured =
        GENERATE(10000.5, -300.5, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN());
    CAPTURE(configured);
    rainbow::TelescopeOptions options;
    options.site_elevation_m = configured;
    Rig rig({}, options);
    rig.connect_paused();
    require_alpaca_error([&] { (void)rig.d().get_site_elevation(); }, AlpacaError::InvalidOperation);
}

// A client write issued while the status poll is inside an exchange (its :GD# reply held) reaches the wire right after
// that exchange, ahead of the rest of the tick (:CL#, :AT#), and the tick still finishes (ConformU 4.5.3 "Tracking
// Write" FAST timing on an RST-135, the #2165 shape).
// Falsified by: rainbowastro_telescope_driver.cpp sample_locked() between() not giving the I/O lock to a waiting
// ClientIo (the write waits out the whole tick), probe() passing yield=false on the poll thread, ClientIo::Waiting not
// counting the client in client_io_waiting_, or between() abandoning the tick instead of resuming it after the client.
TEST_CASE("Rainbow Astro Telescope Driver - a client write waits for at most one poll exchange",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    // The default 50 ms reply window would time out the held :GD# and end the tick.
    rig.replace_driver(rig.mount.connection_info(5000));
    rig.mount.set_tracking(true);
    rig.connect();  // the poll parked on the clock; its next tick reads :GR# :GD# :CL# :AT# first
    TelescopeDriver& d = rig.d();
    const std::size_t base = rig.mount.commands().size();
    const int gd = rig.mount.count(":GD#");
    const int at = rig.mount.count(":AT#");
    rig.mount.hold_reply(":GD#");
    rig.clock.advance(1000ms);          // kStatusPollPeriod: the poll runs its next tick
    REQUIRE(rig.sent(":GD#", gd + 1));  // logged means held (the fake's one lock)
    int code = -1;
    std::thread client([&] { code = error_code_of([&] { d.set_tracking(false); }); });
    // The client is queued behind the held exchange before the reply goes out: the order below is the locks', not a
    // race.
    const bool queued =
        alpacacore::test::wait_until([&] { return rainbow::client_io_waiting_for_testing(d) == 1; }, 10s);
    rig.mount.release_held();
    client.join();
    REQUIRE(queued);
    CHECK(code == 0);
    REQUIRE(rig.sent(":AT#", at + 1));
    const auto commands = rig.commands_from(base);
    REQUIRE(commands.size() >= 5);
    CHECK(std::vector<std::string>(commands.begin(), commands.begin() + 5) ==
          std::vector<std::string>{":GR#", ":GD#", ":CtL#", ":CL#", ":AT#"});
    CHECK_FALSE(rig.mount.tracking());
    CHECK(rig.mount.protocol_violations().empty());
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

#ifdef ALPACACORE_ENABLE_SYNSCAN
TEST_CASE("Rainbow Astro Telescope Driver - the test seams refuse another vendor's driver",
          "[rainbowastro][telescope][unit][test-seams]") {
    alpacacore::vendor::synscan::ConnectionInfo connection;
    connection.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    connection.port_path = "/dev/null";
    auto other = alpacacore::vendor::synscan::create_synscan_telescope(
        0, connection, alpacacore::vendor::synscan::SynScanVersion::Auto);
    CHECK_THROWS_AS(alpacacore::vendor::rainbowastro::seams_for_testing(*other), std::bad_cast);
}
#endif
