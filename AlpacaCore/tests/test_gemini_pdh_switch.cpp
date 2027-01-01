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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/gemini/gemini_pdh_protocol_wrapper.h>
#include <alpacacore/vendor/gemini/gemini_pdh_switch_driver.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_TEST_PDH_TIMED_WAIT
#include <pthread.h>
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <typeinfo>

#include "catch2_compat.h"
#include "driver_rig.h"

namespace {

using alpacacore::test::require_alpaca_error;

// Synthetic >G# frame in the vendor driver's positional layout (tag letters
// are only split points, so any letter from the D/U/A/T/M/B/C/S/H/V/P set
// works between fields):
//   DC2-5 "1010", USB A-F "111000", AHT20 1, DS18B20 1,
//   DEW6 enabled 1 / mode 0 (Auto), DEW7 enabled 0 / mode 2 (Switch),
//   DEW6 manual 25 %, DEW7 manual 60 %,
//   lens 12.5, ambient 21.3, humidity 45.2, dew point 8.9,
//   13.1 V, 0.85 A, 11.2 W
const char* const kSampleFrame = "*G1010U111000A1T1D1M0D0M2B25C60S12.5H21.3V45.2P8.9D13.1C0.85B11.2#";

}  // namespace

TEST_CASE("Gemini PDH Switch Driver - Defaults", "[gemini][switch][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, "/dev/null");

    REQUIRE(driver != nullptr);
    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Switch);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE_FALSE(driver->get_connected());
    CHECK(driver->get_name() == "Gemini Power & Data Hubs Advanced 3");
    CHECK(driver->get_max_switch() == 24);
    CHECK_FALSE(driver->get_connecting());
}

TEST_CASE("Gemini PDH Switch Driver - Device metadata", "[gemini][switch][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(3, "/dev/null");

    REQUIRE(driver != nullptr);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "Gemini Power & Data Hubs Advanced 3 Power Box Switch Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore Gemini Power & Data Hub Switch Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 3);
    CHECK(driver->get_unique_id() == "GEMINI_PDH_ADV3_3");
    // Firmware surfaces via the web UI only, and only once connected.
    CHECK_FALSE(driver->get_device_firmware().has_value());
}

TEST_CASE("Gemini PDH Switch Driver - Not connected throws", "[gemini][switch][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, "/dev/null");

    REQUIRE_FALSE(driver->get_connected());
    require_alpaca_error([&]() { driver->get_switch(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_switch(6, false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_switch(15, false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_switch_value(15, 1.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_switch(7, false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_switch_value(11, 50.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_async(7, false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_async_value(11, 0.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_state_change_complete(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_can_write(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_can_async(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_switch_name(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_switch_name(0, "x"); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_switch_description(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_min_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_max_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_switch_step(0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Gemini PDH Switch Driver - Unsupported actions", "[gemini][switch][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, "/dev/null");

    CHECK(driver->get_supported_actions().empty());
    CHECK_FALSE(driver->can_action("anything"));

    require_alpaca_error([&]() { driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("test", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("Gemini PDH Switch Driver - Value range validation", "[gemini][switch][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, "/dev/null");

    // ID validation must run before the connection check: an out-of-range ID
    // throws InvalidValue even while disconnected (ASCOM spec), not NotConnected.
    REQUIRE_FALSE(driver->get_connected());
    require_alpaca_error([&]() { driver->get_switch(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch(24); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch_value(24); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch(24, true); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch(-1, false); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch_value(24, 0.5); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_async_value(-1, 0.5); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_state_change_complete(24); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch_name(24); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_min_switch_value(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_max_switch_value(24); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch_step(24); }, alpacacore::AlpacaError::InvalidValue);
    // The ranges are static, so a bad value precedes the connection check too, on a read-only id as well.
    require_alpaca_error([&]() { driver->set_switch_value(11, 500.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch_value(0, -1.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch_value(15, 31.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch_value(0, std::nan("")); }, alpacacore::AlpacaError::InvalidValue);
    // Whether a DEW output takes 40 depends on its mode, which only the hub knows.
    require_alpaca_error([&]() { driver->set_switch_value(11, 40.0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Gemini PDH Switch Driver - Disconnected DeviceState", "[gemini][switch][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, "/dev/null");

    // DeviceState is the empty list while disconnected: the SwitchDriver base
    // builds it from the public getters, which throw NotConnected and are
    // omitted, and TimeStamp itself is withheld too (ASCOM read-all FAQ).
    const auto state = driver->get_device_state();
    REQUIRE(state.empty());
}

TEST_CASE("Gemini PDH Switch Driver - Connect failure on invalid port", "[gemini][switch][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, "/dev/nonexistent-gemini-hub-port");

    // Synchronous connect against a missing port must fail with NotConnected
    // and leave the driver disconnected.
    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    // set_connected(false) while already disconnected is an idempotent no-op.
    CHECK_NOTHROW(driver->set_connected(false));
}

TEST_CASE("Gemini PDH Switch Driver - Fixed baud rate", "[gemini][switch][unit]") {
    // The protocol is fixed at 19200: a different rate is rejected at connect
    // (InvalidValue) before any port is opened, not silently ignored.
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, "/dev/null", 9600);
    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("Gemini PDH Protocol Wrapper - Defaults and disconnected state", "[gemini][switch][unit]") {
    using namespace alpacacore::vendor::gemini;

    static_assert(kPdhBaudRate == 19200);
    static_assert(kPdhMinFirmware == 308);
    static_assert(kPdhDewPwmMax == 100);
    CHECK(std::string(kPdhHandshakeReply) == "*HGeminiPowerBoxPlusAdv3");

    GeminiPdhProtocolWrapper wrapper;
    CHECK_FALSE(wrapper.is_connected());
    CHECK_FALSE(wrapper.get_firmware().has_value());

    const auto state = wrapper.get_state();
    CHECK_FALSE(state.valid);
    CHECK_FALSE(state.input_voltage.has_value());
    CHECK_FALSE(state.usb[0]);
    CHECK(state.dew6.mode == PdhDewMode::Manual);

    // Operations on a disconnected wrapper report NotConnected; out-of-range
    // arguments report InvalidValue regardless of connection.
    require_alpaca_error([&]() { wrapper.set_output(2, true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { wrapper.set_dew_manual_pwm(6, 50); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { wrapper.set_dew_enabled(7, true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { wrapper.set_dew_mode(6, PdhDewMode::Auto); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { wrapper.request_status(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { wrapper.set_output(0, true); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { wrapper.set_output(12, true); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { wrapper.set_dew_manual_pwm(5, 50); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { wrapper.set_dew_manual_pwm(6, 101); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { wrapper.set_dew_manual_pwm(7, -1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { wrapper.set_dew_enabled(8, true); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { wrapper.set_dew_mode(5, PdhDewMode::Auto); }, alpacacore::AlpacaError::InvalidValue);

    PdhConnectionConfig bad_baud;
    bad_baud.serial_port = "/dev/null";
    bad_baud.baud_rate = 9600;
    require_alpaca_error([&]() { wrapper.connect(bad_baud); }, alpacacore::AlpacaError::InvalidValue);

    // Disconnect on a never-connected wrapper is a safe no-op.
    CHECK_NOTHROW(wrapper.disconnect());
}

TEST_CASE("Gemini PDH Protocol Wrapper - Handshake discrimination", "[gemini][switch][unit]") {
    using namespace alpacacore::vendor::gemini;

    CHECK(is_pdh_handshake_reply("*HGeminiPowerBoxPlusAdv3"));
    CHECK(is_pdh_handshake_reply("*HGeminiPowerBoxPlusAdv3#"));
    CHECK(is_pdh_handshake_reply("*HGeminiPowerBoxPlusAdv3#\r\n"));
    // Sibling Gemini devices on the same CH340 adapter family must be rejected.
    CHECK_FALSE(is_pdh_handshake_reply("*HGeminiFlatPanelLite#"));
    CHECK_FALSE(is_pdh_handshake_reply("*HGeminiFlatPanelPro#"));
    // The previous-generation PowerBox Plus V3 has a different frame layout.
    CHECK_FALSE(is_pdh_handshake_reply("*HGeminiPowerBoxPlusV3#"));
    // #2204: an unlisted power box answers the protocol; only a named other product is refused.
    CHECK(is_pdh_handshake_reply("*HGeminiPowerBoxPlusAdv4#"));
    CHECK_FALSE(is_pdh_handshake_reply("*H#"));
    CHECK_FALSE(is_pdh_handshake_reply(""));
    CHECK_FALSE(is_pdh_handshake_reply("#"));

    CHECK(format_pdh_firmware(100) == "1.0.0");
    CHECK(format_pdh_firmware(999) == "9.9.9");
    CHECK(format_pdh_firmware(308) == "3.0.8");
    CHECK(format_pdh_firmware(310) == "3.1.0");
    CHECK(format_pdh_firmware(1001) == "1001");
}

TEST_CASE("Gemini PDH Protocol Wrapper - Status frame parsing", "[gemini][switch][unit]") {
    using namespace alpacacore::vendor::gemini;

    const auto parsed = parse_pdh_status_frame(kSampleFrame);
    REQUIRE(parsed.has_value());
    const PdhState& s = *parsed;
    CHECK(s.valid);

    // DC2..DC5 = "1010"
    CHECK(s.dc[0]);
    CHECK_FALSE(s.dc[1]);
    CHECK(s.dc[2]);
    CHECK_FALSE(s.dc[3]);
    // USB A..F = "111000"
    CHECK(s.usb[0]);
    CHECK(s.usb[1]);
    CHECK(s.usb[2]);
    CHECK_FALSE(s.usb[3]);
    CHECK_FALSE(s.usb[4]);
    CHECK_FALSE(s.usb[5]);

    CHECK(s.aht20_attached);
    CHECK(s.ds18b20_attached);

    CHECK(s.dew6.enabled);
    CHECK(s.dew6.mode == PdhDewMode::Auto);
    CHECK(s.dew6.manual_pwm == 25);
    CHECK_FALSE(s.dew7.enabled);
    CHECK(s.dew7.mode == PdhDewMode::Switch);
    CHECK(s.dew7.manual_pwm == 60);

    CHECK(s.lens_temp == 12.5);
    CHECK(s.ambient_temp == 21.3);
    CHECK(s.humidity == 45.2);
    CHECK(s.dew_point == 8.9);
    CHECK(s.input_voltage == 13.1);
    CHECK(s.output_current == 0.85);
    CHECK(s.output_power == 11.2);

    const PdhState nonfinite =
        parse_pdh_status_frame("*G1010U111000A1T1D1M0D0M2B25C60SinfH21.3V45.2P8.9DnanC0.85B11.2#").value_or(PdhState{});
    REQUIRE(nonfinite.valid);
    CHECK_FALSE(nonfinite.lens_temp.has_value());
    CHECK_FALSE(nonfinite.input_voltage.has_value());
    CHECK(nonfinite.ambient_temp == 21.3);
    // An empty field, a number with trailing characters, and out-of-range readings.
    const PdhState bounded =
        parse_pdh_status_frame("*G1010U111000A1T1D1M0D0M2B25C60SH21.3V145.2P8.9D-1C0.85B11x#").value_or(PdhState{});
    REQUIRE(bounded.valid);
    CHECK_FALSE(bounded.lens_temp.has_value());
    CHECK_FALSE(bounded.output_power.has_value());
    CHECK(bounded.humidity == 100.0);
    CHECK(bounded.input_voltage == 0.0);
    CHECK_FALSE(parse_pdh_status_frame("*G10x0U111000A1T1D1M0D0M2B25C60S1H2V3P4D5C6B7#").has_value());

    // Absent sensors: no reading, whatever the firmware put in those fields (vendor shows NaN).
    const PdhState no_sensors =
        parse_pdh_status_frame("*G0000U000000A0T0D0M1D0M1B0C0S99.9H99.9V99.9P99.9D12.0C0.1B1.2#").value_or(PdhState{});
    REQUIRE(no_sensors.valid);
    CHECK_FALSE(no_sensors.aht20_attached);
    CHECK_FALSE(no_sensors.ds18b20_attached);
    CHECK_FALSE(no_sensors.lens_temp.has_value());
    CHECK_FALSE(no_sensors.ambient_temp.has_value());
    CHECK_FALSE(no_sensors.humidity.has_value());
    CHECK_FALSE(no_sensors.dew_point.has_value());
    CHECK_FALSE(no_sensors.dew6.enabled);
    CHECK(no_sensors.dew6.mode == PdhDewMode::Manual);
    CHECK(no_sensors.input_voltage == 12.0);

    // Frame captured from real hardware (firmware 3.0.9, 2026-09-08): the tags
    // are SUFFIXES and the numbers are fixed-width with leading spaces, which
    // the split-and-strtod parser must tolerate.
    const auto real =
        parse_pdh_status_frame("*G1111D111111U1A1T1A1M1B1M100C100C 24.06S 23.39T 42.04H  9.76D12.6V 0.11C  1.38P#");
    REQUIRE(real.has_value());
    CHECK(real->dc == std::array<bool, 4>{{true, true, true, true}});
    CHECK(real->usb == std::array<bool, 6>{{true, true, true, true, true, true}});
    CHECK(real->aht20_attached);
    CHECK(real->ds18b20_attached);
    CHECK(real->dew6.enabled);
    CHECK(real->dew6.mode == PdhDewMode::Manual);
    CHECK(real->dew6.manual_pwm == 100);
    CHECK(real->dew7.enabled);
    CHECK(real->dew7.mode == PdhDewMode::Manual);
    CHECK(real->dew7.manual_pwm == 100);
    CHECK(real->lens_temp == 24.06);
    CHECK(real->ambient_temp == 23.39);
    CHECK(real->humidity == 42.04);
    CHECK(real->dew_point == 9.76);
    CHECK(real->input_voltage == 12.6);
    CHECK(real->output_current == 0.11);
    CHECK(real->output_power == 1.38);

    // Non-status frames and malformed digit blocks are rejected, not misparsed.
    CHECK_FALSE(parse_pdh_status_frame("*V308#").has_value());
    CHECK_FALSE(parse_pdh_status_frame("*HGeminiPowerBoxPlusAdv3#").has_value());
    CHECK_FALSE(parse_pdh_status_frame("*G101U111000A1T1D1M0D0M2B25C60S1H2V3P4D5C6B7#").has_value());  // 3 DC digits
    CHECK_FALSE(parse_pdh_status_frame("*G1010U11100A1T1D1M0D0M2B25C60S1H2V3P4D5C6B7#").has_value());  // 5 USB digits
    CHECK_FALSE(parse_pdh_status_frame("*G1010U111000A1T1#").has_value());                             // truncated
    CHECK_FALSE(parse_pdh_status_frame("").has_value());
}

// ---------------------------------------------------------------------------
// Wire-level behaviour over a pty-backed fake hub (see fake_gemini_pdh.h):
// the connect handshake/firmware gate/first frame, the reader thread routing
// streamed frames vs. pending requests, and the commanded-value write paths.
// ---------------------------------------------------------------------------

#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/device_location_store.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <filesystem>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "device_location_test_dir.h"
#include "fake_gemini_pdh.h"
#include "fake_pty_write.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"
#include "foreign_driver_stubs.h"

namespace {

using alpacacore::test::FakeGeminiPdh;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::ReplugPort;

std::unique_ptr<alpacacore::SwitchDriver> connect_fake_hub(const FakeGeminiPdh& hub) {
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, hub.slave_path(), 19200);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    return driver;
}

using alpacacore::test::CaseLogSink;
using alpacacore::test::wait_until;
namespace gemini = alpacacore::vendor::gemini;

std::pair<int, std::string> error_of(const std::function<void()>& fn) {
    try {
        fn();
    } catch (const alpacacore::AlpacaException& e) {
        return {e.error_code(), e.what()};
    }
    return {0, ""};
}

gemini::PdhConnectionConfig hub_config(const FakeGeminiPdh& hub) {
    gemini::PdhConnectionConfig config;
    config.serial_port = hub.slave_path();
    return config;
}

// The wrapper's fd on the hub's port, given the fds open there before its connect.
int wrapper_fd(const FakeGeminiPdh& hub, const std::set<int>& before) {
    return alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(hub.slave_path()));
}

// Fail one read on the wrapper's own descriptor without consuming the queued byte.
std::atomic<int> pdh_invalid_read_fd{-1};
ssize_t pdh_invalid_read_once(int fd, void* buffer, std::size_t size) {
    int expected = fd;
    if (pdh_invalid_read_fd.compare_exchange_strong(expected, -1)) {
        errno = EINVAL;
        return -1;
    }
    return ::read(fd, buffer, size);
}

// Restores the real scan when a case ends, however it ends.
struct PdhScanReset {
    ~PdhScanReset() { gemini::set_gemini_pdh_scan_hooks_for_testing({}); }
};

struct PdhWrapperReset {
    ~PdhWrapperReset() { gemini::set_gemini_pdh_wrapper_hooks_for_testing({}); }
};

}  // namespace

TEST_CASE("Gemini PDH Switch Driver - Connects over a fake hub and serves the first frame",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    const auto t0 = std::chrono::steady_clock::now();
    auto driver = connect_fake_hub(hub);
    const auto connect_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
    // First handshake attempt goes out after 100 ms; a healthy hub connects well
    // inside the ASCOM client's 10 s budget.
    CHECK(connect_ms < 3000);

    CHECK(hub.received(">H#"));
    CHECK(hub.received(">V#"));
    CHECK(hub.received(">G#"));
    REQUIRE(driver->get_device_firmware().has_value());
    CHECK(*driver->get_device_firmware() == "3.0.8");

    // Fake defaults: every output on, both dew channels Manual at 0 %, sensors attached.
    for (int id = 0; id <= 5; ++id) CHECK(driver->get_switch(id));
    CHECK(driver->get_switch(6));  // DC1 always-on
    for (int id = 7; id <= 10; ++id) CHECK(driver->get_switch(id));
    CHECK(driver->get_switch_value(11) == 0.0);
    CHECK(driver->get_switch_value(13) == 1.0);  // Manual
    CHECK(driver->get_max_switch_value(11) == 100.0);
    CHECK(driver->get_max_switch_value(13) == 2.0);
    CHECK(driver->get_switch_value(15) == 13.1);
    CHECK(driver->get_switch_value(16) == 0.85);
    CHECK(driver->get_switch_value(17) == 11.2);
    CHECK(driver->get_switch_value(18) == 21.3);
    CHECK(driver->get_switch_value(19) == 45.2);
    CHECK(driver->get_switch_value(20) == 8.9);
    CHECK(driver->get_switch_value(21) == 12.5);
    CHECK(driver->get_switch(22));
    CHECK(driver->get_switch(23));
    CHECK_FALSE(driver->get_can_write(6));
    CHECK(driver->get_can_write(11));
    CHECK(driver->get_switch_name(0) == "USB A");
    CHECK(driver->get_switch_name(21) == "Lens Temperature");

    // Every id contributes GetSwitchN/GetSwitchValueN/StateChangeCompleteN, plus TimeStamp.
    const auto state = driver->get_device_state();
    CHECK(state.size() == 24 * 3 + 1);

    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(driver->get_device_firmware().has_value());
    // A reconnect on the same port works (HUPCL/registry bookkeeping released).
    driver->set_connected(true);
    CHECK(driver->get_connected());
}

TEST_CASE("Gemini PDH Switch Driver - Disconnect is never observed beside a stale firmware string",
          "[gemini][switch][unit][fake]") {
    // Issue #387 ordering: connected_ is stored false before the wrapper's
    // close, and that close clears the firmware cache only after joining a
    // reader that can sit in a 500 ms read. The getter relies on the cache
    // being empty while disconnected (driver-lifecycle.instructions.md), so the driver must clear it
    // before the store. A sampler reads (connected, firmware) pairs for the
    // whole disconnect; one pair of (false, present) is the defect. Red
    // without the clear_firmware() call (hundreds of stale samples), green
    // with it.
    FakeGeminiPdh hub;
    auto driver = connect_fake_hub(hub);
    REQUIRE(driver->get_device_firmware().has_value());

    std::atomic<bool> done{false};
    std::atomic<int> stale{0};
    std::thread sampler([&] {
        while (!done.load()) {
            const bool connected = driver->get_connected();
            const auto firmware = driver->get_device_firmware();
            if (!connected && firmware.has_value()) {
                stale.fetch_add(1);
            }
        }
    });
    driver->set_connected(false);
    done.store(true);
    sampler.join();

    CHECK(stale.load() == 0);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(driver->get_device_firmware().has_value());
}

TEST_CASE("Gemini PDH Switch Driver - Writes go on the wire and read back as commanded",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    auto driver = connect_fake_hub(hub);

    // USB A -> wire channel 6; DC4 -> wire channel 4.
    driver->set_switch(0, false);
    CHECK(wait_until([&] { return hub.received(">C6#"); }, std::chrono::milliseconds(500)));
    CHECK_FALSE(driver->get_switch(0));
    CHECK(wait_until([&] { return !hub.output(6); }, std::chrono::milliseconds(500)));
    driver->set_switch_value(9, 0.0);
    CHECK(wait_until([&] { return hub.received(">C4#"); }, std::chrono::milliseconds(500)));
    driver->set_switch(9, true);
    CHECK(wait_until([&] { return hub.received(">O4#"); }, std::chrono::milliseconds(500)));
    CHECK(driver->get_switch(9));

    // Manual mode: DEW6 value is a PWM percent via >X.
    driver->set_switch_value(11, 40.0);
    CHECK(wait_until([&] { return hub.received(">X40#"); }, std::chrono::milliseconds(500)));
    CHECK(driver->get_switch_value(11) == 40.0);
    CHECK(wait_until([&] { return hub.dew_manual_pwm(6) == 40; }, std::chrono::milliseconds(500)));
    // Quantised to the 1 % step before it goes on the wire.
    driver->set_switch_value(12, 33.4);
    CHECK(wait_until([&] { return hub.received(">Y33#"); }, std::chrono::milliseconds(500)));
    CHECK(driver->get_switch_value(12) == 33.0);

    // The numbered USB channels preserve their offset and include the top wire channel.
    for (const int id : {1, 3, 5}) {
        driver->set_switch(id, false);
        REQUIRE(wait_until([&] { return hub.received(">C" + std::to_string(id + 6) + "#"); },
                           std::chrono::milliseconds(500)));
        driver->set_switch(id, true);
        CHECK(wait_until([&] { return hub.received(">O" + std::to_string(id + 6) + "#"); },
                         std::chrono::milliseconds(500)));
        CHECK(driver->get_switch(id));
    }
    CHECK_NOTHROW(driver->set_switch_value(11, 0.0));
    CHECK(wait_until([&] { return hub.received(">X0#"); }, std::chrono::milliseconds(500)));
    CHECK_NOTHROW(driver->set_switch_value(12, 100.0));
    CHECK(wait_until([&] { return hub.received(">Y100#"); }, std::chrono::milliseconds(500)));

    // Switching DEW6 to Auto (>M10#) turns its output into an on/off enable (>Z1x#).
    driver->set_switch_value(13, 0.0);
    CHECK(wait_until([&] { return hub.received(">M10#"); }, std::chrono::milliseconds(500)));
    CHECK(driver->get_switch_value(13) == 0.0);
    CHECK(driver->get_max_switch_value(11) == 1.0);
    driver->set_switch(11, true);
    CHECK(wait_until([&] { return hub.received(">Z11#"); }, std::chrono::milliseconds(500)));
    CHECK(driver->get_switch(11));
    driver->set_switch(11, false);
    CHECK(wait_until([&] { return hub.received(">Z10#"); }, std::chrono::milliseconds(500)));
    // A PWM percent is now out of range for the Auto-mode on/off switch.
    require_alpaca_error([&]() { driver->set_switch_value(11, 40.0); }, alpacacore::AlpacaError::InvalidValue);

    // DEW7 to Switch mode (>M22#), back to Manual (>M21#).
    driver->set_switch_value(14, 2.0);
    CHECK(wait_until([&] { return hub.received(">M22#"); }, std::chrono::milliseconds(500)));
    CHECK(driver->get_max_switch_value(12) == 1.0);
    driver->set_switch_value(14, 1.0);
    CHECK(wait_until([&] { return hub.received(">M21#"); }, std::chrono::milliseconds(500)));
    CHECK(driver->get_max_switch_value(12) == 100.0);

    // Read-only ids reject writes with NotImplemented; the always-on rail never
    // produces a wire command.
    require_alpaca_error([&]() { driver->set_switch_value(6, 0.0); }, alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&]() { driver->set_switch(15, false); }, alpacacore::AlpacaError::NotImplemented);
    CHECK_FALSE(hub.received(">C1#"));
    CHECK_FALSE(hub.received(">O1#"));
}

TEST_CASE("Gemini PDH Switch Driver - commanded dew modes take precedence over stale status",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    // Both channels are Manual in the frame the driver holds.
    hub.set_reply_override(">G#", "*G1111U111111A1T1D1M1D1M1B0C0S12.5H21.3V45.2P8.9D13.1C0.85B11.2#");
    auto driver = connect_fake_hub(hub);
    REQUIRE(driver->get_max_switch_value(11) == 100.0);
    REQUIRE(driver->get_max_switch_value(12) == 100.0);

    hub.set_muted(true);                // the only frame the driver holds is older than the writes
    driver->set_switch_value(13, 0.0);  // DEW6 Auto
    driver->set_switch_value(14, 2.0);  // DEW7 Switch
    CHECK(driver->get_max_switch_value(11) == 1.0);
    CHECK(driver->get_max_switch_value(12) == 1.0);

    driver->set_switch(11, true);
    driver->set_switch(12, false);
    REQUIRE(wait_until([&] { return hub.received(">Z11#") && hub.received(">Z20#"); }, std::chrono::milliseconds(500)));
    CHECK_FALSE(hub.received(">X100#"));
    CHECK_FALSE(hub.received(">Y0#"));
}

namespace {

// One status frame with @p volts as the marker that says it has landed. DC2-DC5 and the USB outputs are on, the
// sensors attached. @p dew is the frame's DEW6/DEW7 enable, mode and manual PWM part.
bool land_frame(FakeGeminiPdh& hub, const alpacacore::SwitchDriver& driver, const std::string& volts,
                const std::string& dew = "D1M1D1M1B0C0") {
    hub.push_unsolicited("*G1111U111111A1T1" + dew + "S12.5H21.3V45.2P8.9D" + volts + "C0.85B11.2#");
    return wait_until([&] { return driver.get_switch_value(15) == std::stod(volts); }, std::chrono::seconds(5));
}

}  // namespace

TEST_CASE("Gemini PDH Switch Driver - a write reads back until the second frame after it, then the hub's state",
          "[gemini][switch][unit][fake]") {
    struct Write {
        int id;
        double written;
        double reported;  // what the hub's frames keep saying: it took no write
    };
    // DC2 off, DEW6 PWM 40 %, DEW7 Auto (the hub stays in Manual, as one without both sensors may).
    const auto write = GENERATE(Write{7, 0.0, 1.0}, Write{11, 40.0, 0.0}, Write{14, 0.0, 1.0});
    CAPTURE(write.id);
    FakeGeminiPdh hub;
    auto driver = connect_fake_hub(hub);
    hub.set_muted(true);  // only the pushed frames arrive
    driver->set_switch_value(write.id, write.written);
    CHECK(driver->get_switch_value(write.id) == write.written);

    REQUIRE(land_frame(hub, *driver, "12.01"));  // may have begun before the write
    CHECK(driver->get_switch_value(write.id) == write.written);
    CHECK(driver->get_max_switch_value(12) == (write.id == 14 ? 1.0 : 100.0));

    REQUIRE(land_frame(hub, *driver, "12.02"));  // began after it
    CHECK(driver->get_switch_value(write.id) == write.reported);
    CHECK(driver->get_max_switch_value(12) == 100.0);

    driver->set_switch_value(write.id, write.written);  // a new write is served at once again
    CHECK(driver->get_switch_value(write.id) == write.written);
    driver->set_connected(false);
}

TEST_CASE("Gemini PDH Switch Driver - the frames earlier writes asked for do not end a later write",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    auto driver = connect_fake_hub(hub);
    hub.set_muted(true);  // the frame each write asks for is still on its way
    driver->set_switch(8, false);
    driver->set_switch(9, false);
    driver->set_switch(7, false);
    REQUIRE(land_frame(hub, *driver, "12.01"));  // asked for by the write to 8
    REQUIRE(land_frame(hub, *driver, "12.02"));  // by the write to 9
    REQUIRE(land_frame(hub, *driver, "12.03"));  // by the write to 7, or one the hub streamed before it
    CHECK(driver->get_switch(8));
    CHECK_FALSE(driver->get_switch(7));
    REQUIRE(land_frame(hub, *driver, "12.04"));
    CHECK(driver->get_switch(7));
    driver->set_connected(false);
}

TEST_CASE("Gemini PDH Switch Driver - a mode write drops the DEW output value written in the old mode",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    const int heater = GENERATE(0, 1);
    CAPTURE(heater);
    const int output = 11 + heater;
    const int mode = 13 + heater;
    hub.set_reply_override(">G#", "*G1111U111111A1T1D1M1D1M1B55C55S12.5H21.3V45.2P8.9D13.1C0.85B11.2#");
    auto driver = connect_fake_hub(hub);
    hub.set_muted(true);  // no frame lands after the writes
    driver->set_switch_value(output, 80.0);
    CHECK(driver->get_switch_value(output) == 80.0);

    driver->set_switch_value(mode, 2.0);  // Switch: an on/off output
    CHECK(driver->get_max_switch_value(output) == 1.0);
    CHECK(driver->get_switch_value(output) == 1.0);  // the frame's enable flag

    driver->set_switch_value(output, 0.0);
    CHECK(driver->get_switch_value(output) == 0.0);
    driver->set_switch_value(mode, 1.0);  // Manual again: the frame's PWM percent
    CHECK(driver->get_max_switch_value(output) == 100.0);
    CHECK(driver->get_switch_value(output) == 55.0);
    driver->set_connected(false);
}

// Back in the first mode, the value from before the two mode writes is not served again.
TEST_CASE("Gemini PDH Switch Driver - a DEW mode that is changed and changed back does not bring an old value back",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    const int heater = GENERATE(0, 1);
    CAPTURE(heater);
    const int output = 11 + heater;
    const int mode = 13 + heater;
    hub.set_reply_override(">G#", "*G1111U111111A1T1D1M1D1M1B55C55S12.5H21.3V45.2P8.9D13.1C0.85B11.2#");
    auto driver = connect_fake_hub(hub);
    hub.set_muted(true);  // no frame lands after the writes
    driver->set_switch_value(output, 80.0);
    driver->set_switch_value(mode, 2.0);              // Switch: an on/off output
    driver->set_switch_value(mode, 1.0);              // Manual again
    CHECK(driver->get_switch_value(output) == 55.0);  // the frame's PWM percent
    driver->set_connected(false);
}

TEST_CASE("Gemini PDH Switch Driver - a DEW output stays inside its range when the hub changes the mode itself",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    auto driver = connect_fake_hub(hub);
    hub.set_muted(true);
    driver->set_switch_value(11, 80.0);
    REQUIRE(land_frame(hub, *driver, "12.01", "D1M2D1M1B0C0"));  // DEW6 now in Switch mode
    CHECK(driver->get_max_switch_value(11) == 1.0);
    CHECK(driver->get_switch_value(11) == 1.0);
    driver->set_connected(false);
}

TEST_CASE("Gemini PDH Switch Driver - writing the mode a DEW channel already has keeps its output value",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    const int heater = GENERATE(0, 1);
    CAPTURE(heater);
    auto driver = connect_fake_hub(hub);
    hub.set_muted(true);  // the frame stays the one from before the writes
    driver->set_switch_value(11 + heater, 80.0);
    driver->set_switch_value(13 + heater, 1.0);  // Manual, as the hub reports
    CHECK(driver->get_switch_value(11 + heater) == 80.0);
    driver->set_connected(false);
}

TEST_CASE(
    "Gemini PDH Switch Driver - a DEW value written in one scale is not served in the other after the hub's change",
    "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    const int heater = GENERATE(0, 1);
    CAPTURE(heater);
    const int output = 11 + heater;
    hub.set_reply_override(">G#", "*G1111U111111A1T1D1M2D1M2B55C55S12.5H21.3V45.2P8.9D13.1C0.85B11.2#");  // Switch mode
    auto driver = connect_fake_hub(hub);
    hub.set_muted(true);  // only the pushed frames land from here
    driver->set_switch_value(output, 1.0);
    REQUIRE(land_frame(hub, *driver, "12.01", "D1M1D1M1B55C55"));  // the hub goes to Manual itself
    CHECK(driver->get_max_switch_value(output) == 100.0);
    CHECK(driver->get_switch_value(output) == 55.0);  // not the "on" as 1 %

    driver->set_switch_value(output, 1.0);  // 1 %
    CHECK(driver->get_switch_value(output) == 1.0);
    REQUIRE(land_frame(hub, *driver, "12.02", "D0M2D0M2B1C1"));  // Switch mode again, both off
    CHECK(driver->get_max_switch_value(output) == 1.0);
    CHECK(driver->get_switch_value(output) == 0.0);  // not the 1 % as "on"
    driver->set_connected(false);
}

TEST_CASE("Gemini PDH Switch Driver - a sensor that is not there raises and leaves DeviceState without its id",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    std::set<int> missing;
    SECTION("no sensor attached") {
        hub.set_sensors_attached(false);
        missing = {18, 19, 20, 21};
    }
    SECTION("no lens probe") {
        hub.set_reply_override(">G#", "*G1111U111111A1T0D1M1D1M1B0C0S12.5H21.3V45.2P8.9D13.1C0.85B11.2#");
        missing = {21};
    }
    SECTION("no ambient sensor") {
        hub.set_reply_override(">G#", "*G1111U111111A0T1D1M1D1M1B0C0S12.5H21.3V45.2P8.9D13.1C0.85B11.2#");
        missing = {18, 19, 20};
    }
    SECTION("numbers that do not parse") {
        hub.set_reply_override(">G#", "*G1111U111111A1T1D1M1D1M1B0C0SnanHV--P8.9DnanCxB#");
        missing = {15, 16, 17, 18, 19, 21};
    }
    auto driver = connect_fake_hub(hub);
    const auto state = driver->get_device_state();
    const auto listed = [&](const std::string& name) {
        return std::any_of(state.begin(), state.end(), [&](const auto& entry) { return entry.name == name; });
    };
    for (int id = 0; id < 24; ++id) {
        INFO("switch " << id);
        const bool absent = missing.count(id) != 0;
        if (absent) {
            require_alpaca_error([&] { (void)driver->get_switch_value(id); }, alpacacore::AlpacaError::DriverException);
            require_alpaca_error([&] { (void)driver->get_switch(id); }, alpacacore::AlpacaError::DriverException);
        } else {
            CHECK_NOTHROW((void)driver->get_switch_value(id));
        }
        for (const char* member : {"GetSwitchValue", "GetSwitch", "StateChangeComplete"}) {
            CHECK(listed(member + std::to_string(id)) == !absent);
        }
    }
    driver->set_connected(false);
}

TEST_CASE("Gemini PDH Switch Driver - Reconnect reads each dew channel from the hub frame",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    auto driver = connect_fake_hub(hub);
    driver->set_connected(true);
    CHECK(hub.count(">H#") == 1);
    CHECK(driver->get_switch_value(12) == 0.0);
    CHECK_FALSE(driver->get_switch(12));

    driver->set_switch_value(13, 0.0);
    driver->set_switch_value(12, 55.0);
    REQUIRE(wait_until([&] { return hub.dew_manual_pwm(7) == 55; }, std::chrono::milliseconds(500)));
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(driver->get_max_switch_value(11) == 1.0);
    CHECK(driver->get_max_switch_value(12) == 100.0);
    CHECK(driver->get_switch_value(12) == 55.0);
}

TEST_CASE("Gemini PDH Switch Driver - Streamed status frames are routed to the cache, not the handshake",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    // Stream a frame every 30 ms from before connect: the handshake must still
    // find its *H reply among the interleaved *G frames.
    hub.set_stream_interval(std::chrono::milliseconds(30));
    auto driver = connect_fake_hub(hub);
    CHECK(driver->get_switch_value(15) == 13.1);

    // A change on the fake reaches the driver without any further >G# poll:
    // the count of >G# requests stays at what connect (and no writes) issued.
    const int polls_before = hub.count(">G#");
    hub.set_input_voltage(12.4);
    CHECK(wait_until([&] { return driver->get_switch_value(15) == 12.4; }, std::chrono::milliseconds(1000)));
    // Keep receiving fresh frames through the next serial poll opportunity.
    const auto next_poll = std::chrono::steady_clock::now() + std::chrono::milliseconds(2300);
    (void)wait_until([&] { return hub.count(">G#") > polls_before || std::chrono::steady_clock::now() >= next_poll; },
                     std::chrono::seconds(3));
    CHECK(hub.count(">G#") == polls_before);
}

TEST_CASE("Gemini PDH Switch Driver - Stale cache is re-polled when the hub does not stream",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    auto driver = connect_fake_hub(hub);
    const int polls_before = hub.count(">G#");
    // With a reply-only hub the reader re-polls >G# once the cache is older
    // than 2 s, so a change shows up within a few seconds and never blocks a read.
    hub.set_input_voltage(11.9);
    CHECK(wait_until([&] { return driver->get_switch_value(15) == 11.9; }, std::chrono::milliseconds(6000)));
    CHECK(hub.count(">G#") > polls_before);
}

// Issue #237: a hub that stops answering must not be served from the cache
// forever. Three silent polls (~6 s) latch a link fault: value reads and
// writes throw DriverException while Connected stays true (for up to
// util::kLinkStalenessBound, decision 0009), and the first frame to arrive
// again clears it without a reconnect.
TEST_CASE("Gemini PDH Switch Driver - Silent hub faults the link, and frames restore it",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    std::mutex logs_mutex;
    std::vector<std::string> silent_warnings;
    std::atomic<int> restored{0};
    std::atomic<int> silent_faults{0};
    std::atomic<bool> marker_seen{false};
    using alpacacore::logging::LogLevel;
    CaseLogSink sink(LogLevel::Trace, [&](LogLevel level, std::string_view message) {
        if (level == LogLevel::Info && message.starts_with("Power hub: serial link restored")) {
            ++restored;
        }
        if (level == LogLevel::Trace && message == "Power hub: unsolicited reply '*Zmarker'") {
            marker_seen.store(true);
        }
        if (level == LogLevel::Warn && message.find("Power hub: no status frame") != std::string_view::npos) {
            std::lock_guard<std::mutex> lock(logs_mutex);
            silent_warnings.emplace_back(message);
        }
        if (level == LogLevel::Error &&
            message.find("serial link faulted (no status frame after a >G# poll (3 consecutive failures))") !=
                std::string_view::npos) {
            ++silent_faults;
        }
    });

    auto driver = connect_fake_hub(hub);
    CHECK(restored.load() == 0);
    CHECK(driver->get_switch_value(15) == 13.1);
    hub.set_muted(true);
    // Reads keep answering (from cache) until the fault latches, then throw.
    auto value_read_throws = [&] {
        try {
            (void)driver->get_switch_value(19);
            return false;
        } catch (const alpacacore::AlpacaException&) {
            return true;
        }
    };
    CHECK(wait_until(value_read_throws, std::chrono::milliseconds(12000)));
    CHECK(driver->get_connected());  // a young fault keeps Connected (decision 0009 rule 1)
    CHECK_FALSE(driver->get_link_fault().empty());
    require_alpaca_error([&]() { (void)driver->get_switch_value(19); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&]() { (void)driver->get_switch(0); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&]() { driver->set_switch_value(0, 0.0); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&]() { (void)driver->get_max_switch_value(11); }, alpacacore::AlpacaError::DriverException);
    const int off_commands = hub.count(">C6#");
    require_alpaca_error([&]() { driver->set_switch(0, false); }, alpacacore::AlpacaError::DriverException);
    CHECK(hub.count(">C6#") == off_commands);
    CHECK(wait_until([&] { return silent_faults.load() == 1; }, std::chrono::milliseconds(500)));
    {
        std::lock_guard<std::mutex> lock(logs_mutex);
        REQUIRE(silent_warnings.size() == 1);
        CHECK(silent_warnings.front().ends_with("(2/3 before the link is faulted)"));
    }
    // Static metadata does not depend on the hub and keeps answering.
    CHECK(driver->get_switch_name(0) == "USB A");
    CHECK(driver->get_can_write(0));
    CHECK(driver->get_max_switch_value(15) == 30.0);
    // DeviceState omits the unavailable members rather than failing outright.
    const auto state = driver->get_device_state();
    CHECK(state.empty());

    // The marker can only be read after the preceding malformed status frame is dispatched.
    hub.push_unsolicited("*Gjunk#*Zmarker#");
    REQUIRE(wait_until([&] { return marker_seen.load(); }, std::chrono::seconds(2)));
    CHECK_FALSE(driver->get_link_fault().empty());
    CHECK(driver->get_device_state().empty());

    // The reader keeps polling; the next answered poll restores the link.
    hub.set_input_voltage(12.4);
    hub.set_muted(false);
    CHECK(wait_until([&] { return !value_read_throws(); }, std::chrono::milliseconds(6000)));
    CHECK(driver->get_switch_value(15) == 12.4);
    CHECK(driver->get_connected());
    CHECK(wait_until([&] { return restored.load() >= 1; }, std::chrono::milliseconds(500)));
    CHECK(restored.load() == 1);
    CHECK(driver->get_link_fault().empty());
}

// Decision 0009 point 2a (#1987): a hangup on the port is a lost link at once, with no clock advance and no
// wait for the poll: Connected false, members NotConnected, DeviceState empty, firmware gone, port released.
// Falsified by: gemini_pdh_protocol_wrapper.cpp reader_loop() calls read_frame() without &hangup (the reader
//   backs off as before), so only the next >G# poll write finds the hangup, about 2 s later.
TEST_CASE("Gemini PDH Switch Driver - A cable pulled with the hub streaming loses the link at once",
          "[gemini][switch][unit][fake][link-lost]") {
    FakeGeminiPdh hub;
    hub.set_stream_interval(std::chrono::milliseconds(30));  // frames flowing, so no poll is due
    auto driver = connect_fake_hub(hub);
    driver->set_switch_value(0, 0.0);  // a commanded value that must NOT survive the loss
    CHECK(driver->get_switch_value(0) == 0.0);
    const std::string port = hub.slave_path();  // sever_link() clears it
    REQUIRE(alpacacore::util::is_serial_port_in_use(port));

    hub.sever_link();  // master side closed: writes on the slave are EIO, reads return 0
    CHECK(wait_until([&] { return !driver->get_connected(); }, std::chrono::milliseconds(1000)));
    require_alpaca_error([&]() { (void)driver->get_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_switch_value(18); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_switch(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_switch(1, true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_switch_name(0); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_device_state().empty());
    CHECK_FALSE(driver->get_device_firmware().has_value());
    CHECK(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(port); }, std::chrono::milliseconds(1000)));
    CHECK(driver->get_link_fault() == "Serial link lost (errno 5)");
    // Disconnect is still clean with a dead fd.
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
}

// Decision 0009 point 2a on the write path (#1987): a set command to a pulled adapter is NotConnected, never the
// old DriverException "Serial write failed". Over a pty the reader sees the same hangup within microseconds, so
// this case pins what a client sees, whichever thread finds the loss first.
// Falsified by: gemini_pdh_switch_driver.cpp ensure_connected() drops its protocol_.link_alive() check (the write
//   then reaches ensure_link_up() and throws DriverException with the kept loss reason).
TEST_CASE("Gemini PDH Switch Driver - A write to a pulled adapter is NotConnected and drops Connected",
          "[gemini][switch][unit][fake][link-lost]") {
    FakeGeminiPdh hub;
    auto driver = connect_fake_hub(hub);
    hub.sever_link();
    require_alpaca_error([&]() { driver->set_switch(1, true); }, alpacacore::AlpacaError::NotConnected);
    CHECK(wait_until([&] { return !driver->get_connected(); }, std::chrono::milliseconds(1000)));
    require_alpaca_error([&]() { driver->set_switch_value(11, 10.0); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_link_fault().empty());
    CHECK_NOTHROW(driver->set_connected(false));
}

namespace {

// Waits until the reader has run at least one full pass on the clock's current time: it reads now() once per pass
// for the staleness check (and once per poll), so two more calls after an advance() include one such check.
void reader_pass(FakeTaskClock& clock) {
    const auto calls = clock.now_calls();
    REQUIRE(clock.wait_for_now_calls(calls + 2, std::chrono::seconds(3)));
}

bool value_read_refused(const alpacacore::SwitchDriver& driver) {
    try {
        (void)driver.get_switch_value(19);
        return false;
    } catch (const alpacacore::AlpacaException&) {
        return true;
    }
}

}  // namespace

// Decision 0009 point 2b (#1987): the #237 latch is stamped on the task clock, and a fault that has stood for
// util::kLinkStalenessBound is a lost link. Before the bound it is only a fault.
// Falsified by: gemini_pdh_protocol_wrapper.cpp reader_loop() drops its lose_link_if_fault_stale() call (the fault
//   stands for ever and Connected stays true).
TEST_CASE("Gemini PDH Switch Driver - A fault that stands past the staleness bound drops Connected",
          "[gemini][switch][unit][fake][link-lost]") {
    FakeTaskClock clock;
    FakeGeminiPdh hub;
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, hub.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string port = hub.slave_path();
    // The fake answered the connect's >G#, so it has already recorded it.
    const int polls_at_mute = hub.count(">G#");

    hub.set_muted(true);
    // Three unanswered >G# polls on the steady_clock cadence (about 6 s of real time) latch the fault.
    REQUIRE(wait_until([&] { return value_read_refused(*driver); }, std::chrono::milliseconds(12000)));
    // The latch needs three unanswered polls. The driver latches right after it writes the third, and the fake
    // records it only once its reader has read it from the pty, so wait for that (#2402). The bound is under the
    // 2 s poll cadence: a latch after two polls sees its third only a poll later, and fails here.
    CHECK(wait_until([&] { return hub.count(">G#") >= polls_at_mute + 3; }, std::chrono::milliseconds(1500)));
    require_alpaca_error([&]() { (void)driver->get_switch_value(19); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_connected());

    clock.advance(std::chrono::seconds(29));
    reader_pass(clock);
    CHECK(driver->get_connected());  // still only faulted
    require_alpaca_error([&]() { (void)driver->get_switch_value(19); }, alpacacore::AlpacaError::DriverException);

    clock.advance(std::chrono::seconds(1));
    CHECK(wait_until([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    require_alpaca_error([&]() { (void)driver->get_switch_value(19); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_switch(0, false); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_device_state().empty());
    CHECK_FALSE(driver->get_device_firmware().has_value());
    CHECK(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(port); }, std::chrono::milliseconds(1000)));
    // The loss reason is the shared wording, with the fault text the bound ended in it (#3776).
    CHECK(driver->get_link_fault().rfind("Gemini PDH gave no good status reply for 30 s (", 0) == 0);
    CHECK(driver->get_link_fault().find("no status frame after a >G# poll (3 consecutive failures)") !=
          std::string::npos);
    driver->set_connected(false);
}

// Falsified by: gemini_pdh_protocol_wrapper.cpp dispatch_frame() drops its health_.on_reply() call (a frame no longer
//   clears the latch, so the fault keeps standing).
TEST_CASE("Gemini PDH Switch Driver - A frame before the staleness bound clears the fault and keeps Connected",
          "[gemini][switch][unit][fake][link-lost]") {
    FakeTaskClock clock;
    FakeGeminiPdh hub;
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, hub.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    hub.set_muted(true);
    REQUIRE(wait_until([&] { return value_read_refused(*driver); }, std::chrono::milliseconds(12000)));
    clock.advance(std::chrono::seconds(29));
    reader_pass(clock);
    REQUIRE(driver->get_connected());

    hub.set_input_voltage(12.4);
    hub.set_muted(false);  // the next poll is answered
    CHECK(wait_until([&] { return !value_read_refused(*driver); }, std::chrono::milliseconds(6000)));
    clock.advance(std::chrono::seconds(5));  // 34 s after the stamp: a fault that was cleared does not age
    reader_pass(clock);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_switch_value(15) == 12.4);
    driver->set_connected(false);
}

// Decision 0009 rule 3 (#1987): the wrapper clears the firmware before link_alive() turns false, so the management
// listing never shows a disconnected hub beside a firmware string.
// Falsified by: gemini_pdh_protocol_wrapper.cpp latch_loss_locked() drops its firmware_.clear() (the string stays
//   until the next Disconnect).
TEST_CASE("Gemini PDH Switch Driver - A lost link is never observed beside a firmware string",
          "[gemini][switch][unit][fake][link-lost]") {
    FakeGeminiPdh hub;
    hub.set_stream_interval(std::chrono::milliseconds(30));
    auto driver = connect_fake_hub(hub);
    REQUIRE(driver->get_device_firmware().has_value());

    std::atomic<bool> done{false};
    std::atomic<int> stale{0};
    std::atomic<int> lost_samples{0};
    std::thread sampler([&] {
        while (!done.load()) {
            const bool connected = driver->get_connected();
            const auto firmware = driver->get_device_firmware();
            if (!connected) {
                lost_samples.fetch_add(1);
                if (firmware.has_value()) stale.fetch_add(1);
            }
        }
    });
    hub.sever_link();
    CHECK(wait_until([&] { return lost_samples.load() > 100; }, std::chrono::milliseconds(2000)));
    done.store(true);
    sampler.join();

    CHECK(stale.load() == 0);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(driver->get_device_firmware().has_value());
    driver->set_connected(false);
}

// Decision 0009 (#1987): a hangup while the connect still runs fails that connect with NotConnected and latches
// nothing, long before the handshake retry ladder (about 10 s) would have run out.
// Falsified by: gemini_pdh_protocol_wrapper.cpp request() waits only for pending_reply_ (drop the
//   connect_hangup_errno_ term), so the >H# request runs its whole 2.5 s timeout first.
TEST_CASE("Gemini PDH Switch Driver - A cable pulled during the handshake fails the Connect with NotConnected",
          "[gemini][switch][unit][fake][link-lost]") {
    FakeGeminiPdh hub;
    const std::string port = hub.slave_path();
    hub.hold_next_reply(std::chrono::milliseconds(500));  // the fake sits on the >H# reply while the cable is pulled
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, port, 19200);
    std::thread pull([&] {
        // Real time: the fake's reader records the >H# the connect sends.
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while (hub.count(">H#") == 0 && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        hub.sever_link();
    });
    const auto start = std::chrono::steady_clock::now();
    std::string what;
    int code = 0;
    try {
        driver->set_connected(true);
    } catch (const alpacacore::AlpacaException& e) {
        what = e.what();
        code = e.error_code();
    }
    const auto elapsed = std::chrono::steady_clock::now() - start;
    pull.join();
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(what == "Gemini power hub link lost during connect");
    CHECK(elapsed < std::chrono::seconds(2));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());  // a connect that never completed keeps no reason
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
}

// A hub that does not answer with the cable in is not a lost link: the connect keeps its handshake refusal (today
// NotConnected "handshake failed after 3 attempts") and latches nothing.
// Falsified by: gemini_pdh_protocol_wrapper.cpp request() stores connect_hangup_errno_ on a reply timeout (a silent
//   hub then reads as a pulled cable).
TEST_CASE("Gemini PDH Switch Driver - A hub that times out the handshake with the cable in is not a lost link",
          "[gemini][switch][unit][fake][link-lost]") {
    FakeGeminiPdh hub;
    hub.set_muted(true);
    std::atomic<int> premature_poll_logs{0};
    using alpacacore::logging::LogLevel;
    CaseLogSink sink(LogLevel::Warn, [&](LogLevel, std::string_view message) {
        if (message.find("no status frame after a >G# poll") != std::string_view::npos) {
            ++premature_poll_logs;
        }
    });
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, hub.slave_path(), 19200);
    std::string what;
    try {
        driver->set_connected(true);
    } catch (const alpacacore::AlpacaException& e) {
        what = e.what();
    }
    CHECK(what == "Gemini power hub handshake failed after 3 attempts");
    CHECK(premature_poll_logs.load() == 0);
    CHECK(hub.count(">G#") == 0);
    CHECK(hub.count(">H#") == 3);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(hub.slave_path()));
}

// Decision 0009 rule 5 (#1987): get_link_fault() keeps the loss reason, whatever the clock does, until the next
// Disconnect; a Disconnect over the lost link completes and clears it.
// Falsified by: gemini_pdh_protocol_wrapper.cpp teardown_locked_free() drops lost_reason_.clear() (the reason
//   outlives the Disconnect).
TEST_CASE("Gemini PDH Switch Driver - A Disconnect over a lost link completes and clears the kept reason",
          "[gemini][switch][unit][fake][link-lost]") {
    FakeTaskClock clock;
    FakeGeminiPdh hub;
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, hub.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string port = hub.slave_path();

    hub.sever_link();
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, std::chrono::milliseconds(1000)));
    CHECK(driver->get_link_fault() == "Serial link lost (errno 5)");
    clock.advance(std::chrono::minutes(5));
    CHECK(driver->get_link_fault() == "Serial link lost (errno 5)");

    const auto start = std::chrono::steady_clock::now();
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(1));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_device_state().empty());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
    require_alpaca_error([&]() { (void)driver->get_switch_value(15); }, alpacacore::AlpacaError::NotConnected);
}

// Decision 0009 rule 4 (#1987): only the client relinks, and its Connect over a lost link reopens the port and
// re-runs the handshake without a Disconnect first; the kept reason goes with the new session.
// Falsified by: gemini_pdh_switch_driver.cpp set_connected() idempotency check back to
//   `connected == connected_.load()` (a Connect over the lost link returns at once and Connected stays false).
TEST_CASE("Gemini PDH Switch Driver - A Connect over a lost link reopens without a Disconnect first",
          "[gemini][switch][unit][fake][link-lost]") {
    auto hub = std::make_unique<FakeGeminiPdh>();
    ReplugPort port(*hub);
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, port.path.string(), 19200);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    hub->sever_link();
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, std::chrono::milliseconds(1000)));
    CHECK_FALSE(driver->get_link_fault().empty());

    // Nothing reopens the port on its own.
    auto replugged = std::make_unique<FakeGeminiPdh>();
    replugged->set_input_voltage(12.2);
    port.replug(*replugged);
    std::this_thread::sleep_for(std::chrono::milliseconds(700));  // real time: more than one reader read window
    CHECK_FALSE(driver->get_connected());
    CHECK(replugged->commands().empty());

    // A working wire during the handshake must not publish Connected until the new session is ready.
    std::optional<bool> connected_during_handshake;
    {
        gemini::GeminiPdhWrapperHooks hooks;
        hooks.before_version_request = [&] { connected_during_handshake = driver->get_connected(); };
        gemini::set_gemini_pdh_wrapper_hooks_for_testing(std::move(hooks));
        struct Unhook {
            ~Unhook() { gemini::set_gemini_pdh_wrapper_hooks_for_testing({}); }
        } unhook;
        driver->set_connected(true);
    }
    CHECK(connected_during_handshake == std::optional<bool>{false});
    CHECK(driver->get_connected());
    CHECK(replugged->received(">H#"));  // the connect probe ran again
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_switch_value(15) == 12.2);
    CHECK(driver->get_device_firmware().has_value());
    driver->set_connected(false);
}

// Issue #772 (CC-18): once the master side is gone the slave is hung up, and
// a read on it returns at once instead of waiting out VTIME. The reader
// thread must not spin a full core on it: since #1987 the connected reader
// ends on the hangup (a lost link), and the probe backs off.
TEST_CASE("Gemini PDH Switch Driver - Reader does not spin on a hung-up serial link", "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    auto driver = connect_fake_hub(hub);
    auto process_cpu_s = [] {
        timespec ts{};
        clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts);
        return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) / 1e9;
    };

    hub.sever_link();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const double start = process_cpu_s();
    std::this_thread::sleep_for(std::chrono::seconds(2));
    const double used = process_cpu_s() - start;
    INFO("process CPU over 2 s after the cut: " << used << " s");
    CHECK(used < 0.5);
    CHECK_NOTHROW(driver->set_connected(false));
}

TEST_CASE("Gemini PDH Switch Driver - Old firmware is refused at connect", "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    hub.set_firmware(305);
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, hub.slave_path(), 19200);
    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(hub.received(">V#"));
    CHECK_FALSE(hub.received(">G#"));
}

// Falsified by: gemini_pdh_switch_driver.cpp set_switch / set_switch_value drop their write_mutex_ lock
//   (each alone, or both): the value write finishes while the mode write is still parked.
TEST_CASE("Gemini PDH Switch Driver - Concurrent DEW value and mode writes never disagree",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    hub.set_sensors_attached(false);
    auto driver = connect_fake_hub(hub);

    // The mode write to Auto logs a warning (sensors missing) from inside dispatch_write, under the driver's write
    // mutex and before the mode is recorded. Park the mode writer there: a value write must wait for it, because
    // its range is validated against the mode (PR #236 review).
    std::mutex gate_mutex;
    std::condition_variable gate_cv;
    bool parked = false;
    bool released = false;
    const auto previous = alpacacore::logging::get_log_sink();
    struct Restore {
        alpacacore::logging::LogSink sink;
        ~Restore() { alpacacore::logging::set_log_sink(sink); }
    } restore{previous};
    alpacacore::logging::set_log_sink([&](alpacacore::logging::LogLevel, std::string_view, std::string_view message) {
        if (message.find("Auto mode requested") == std::string_view::npos) return;
        std::unique_lock<std::mutex> lock(gate_mutex);
        parked = true;
        gate_cv.notify_all();
        gate_cv.wait(lock, [&] { return released; });
    });
    auto release = [&] {
        std::lock_guard<std::mutex> lock(gate_mutex);
        released = true;
        gate_cv.notify_all();
    };

    std::atomic<bool> done{false};
    std::atomic<int> errors{0};
    std::thread mode_writer([&] {
        try {
            driver->set_switch_value(13, 0.0);  // Auto
        } catch (const alpacacore::AlpacaException&) {
            errors.fetch_add(1);
        }
    });
    {
        std::unique_lock<std::mutex> lock(gate_mutex);
        if (!gate_cv.wait_for(lock, std::chrono::seconds(5), [&] { return parked; })) {
            lock.unlock();
            release();
            mode_writer.join();
            FAIL("mode writer never reached the Auto warning");
        }
    }
    std::thread value_writer([&] {
        try {
            driver->set_switch(11, true);
        } catch (const alpacacore::AlpacaException&) {
            errors.fetch_add(1);
        }
        done.store(true);
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const bool value_finished_early = done.load();
    release();
    mode_writer.join();
    value_writer.join();
    CHECK_FALSE(value_finished_early);
    CHECK(errors.load() == 0);
    CHECK(driver->get_switch_value(11) <= driver->get_max_switch_value(11));
    CHECK(driver->get_switch_value(11) >= 0.0);
}

// #508 item 1: a saved serial entry with an empty portPath is registered so it stays listed; its
// connect refuses in words the operator can act on instead of opening "" or auto-detecting.
TEST_CASE("Gemini PDH Switch Driver - Connect with empty serial port names portPath", "[gemini][switch][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, "");
    std::string message;
    try {
        driver->set_connected(true);
    } catch (const alpacacore::AlpacaException& e) {
        message = e.what();
        CHECK(e.error_code() == alpacacore::AlpacaError::NotConnected);
    }
    CHECK(message.find("portPath") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: gemini_pdh_switch_driver.cpp set_async/set_async_value return instead of throwing
//   MethodNotImplemented, or get_state_change_complete returns false.
TEST_CASE("Gemini PDH Switch Driver - Connected async pair and out-of-range ids", "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    auto driver = connect_fake_hub(hub);

    // Id 11 is writable (DEW6 value), id 6 is the read-only always-on rail.
    for (const int id : {11, 6}) {
        CHECK(driver->get_state_change_complete(id));
        require_alpaca_error([&]() { driver->set_async(id, true); }, alpacacore::AlpacaError::NotImplemented);
        require_alpaca_error([&]() { driver->set_async_value(id, 1.0); }, alpacacore::AlpacaError::NotImplemented);
    }
    // The ID check precedes the not-implemented answer, connected too.
    for (const int id : {-1, 24}) {
        require_alpaca_error([&]() { driver->set_async(id, true); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->set_async_value(id, 1.0); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)driver->get_state_change_complete(id); },
                             alpacacore::AlpacaError::InvalidValue);
    }
}

// Falsified by: gemini_pdh_switch_driver.cpp set_switch_name writes switch_names_[0] whatever the id,
//   or get_switch_description returns the name instead of the table description.
TEST_CASE("Gemini PDH Switch Driver - Connected names and descriptions", "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    auto driver = connect_fake_hub(hub);

    for (const int id : {11, 6}) {
        const std::string before = driver->get_switch_name(id);
        CHECK_FALSE(driver->get_switch_description(id).empty());
        driver->set_switch_name(id, "Renamed");
        CHECK(driver->get_switch_name(id) == "Renamed");
        // Only the addressed id changes, and the description does not follow the name.
        CHECK(driver->get_switch_name(0) == "USB A");
        CHECK(driver->get_switch_description(id) != "Renamed");
        CHECK(before != "Renamed");
    }
    CHECK(driver->get_switch_description(11) != driver->get_switch_description(6));

    for (const int id : {-1, 24}) {
        require_alpaca_error([&]() { (void)driver->get_switch_description(id); },
                             alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->set_switch_name(id, "x"); }, alpacacore::AlpacaError::InvalidValue);
    }
}

// Falsified by: gemini_pdh_switch_driver.cpp:539 (read-only throw in set_switch_value_locked) replaced with a
//   fall-through, or :318 get_can_write returning true, or get_switch_step returning a constant.
TEST_CASE("Gemini PDH Switch Driver - Connected capability and range members on writable and read-only ids",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    auto driver = connect_fake_hub(hub);

    for (const int id : {7, 11}) {  // DC2 on/off, DEW6 value
        CHECK(driver->get_can_write(id));
        CHECK_FALSE(driver->get_can_async(id));
        CHECK(driver->get_min_switch_value(id) == 0.0);
        CHECK(driver->get_switch_step(id) == 1.0);
    }
    CHECK(driver->get_max_switch_value(7) == 1.0);
    CHECK(driver->get_max_switch_value(11) >= 1.0);

    // DC1 (6) and Input Voltage (15) are read-only.
    CHECK_FALSE(driver->get_can_write(6));
    CHECK_FALSE(driver->get_can_async(6));
    CHECK(driver->get_max_switch_value(6) == 1.0);
    CHECK(driver->get_switch_step(6) == 1.0);
    CHECK_FALSE(driver->get_can_write(15));
    CHECK(driver->get_max_switch_value(15) == 30.0);
    CHECK(driver->get_switch_step(15) == 0.01);
    for (const int id : {6, 15}) {
        const double before = driver->get_switch_value(id);
        const bool before_on = driver->get_switch(id);
        require_alpaca_error([&]() { driver->set_switch(id, true); }, alpacacore::AlpacaError::NotImplemented);
        require_alpaca_error([&]() { driver->set_switch_value(id, 1.0); }, alpacacore::AlpacaError::NotImplemented);
        CHECK(driver->get_switch_value(id) == before);
        CHECK(driver->get_switch(id) == before_on);
    }

    for (const int id : {-1, 24}) {
        require_alpaca_error([&]() { (void)driver->get_can_write(id); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)driver->get_can_async(id); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)driver->get_min_switch_value(id); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)driver->get_switch_step(id); }, alpacacore::AlpacaError::InvalidValue);
    }
}

// #2204: Falsified by: gemini_pdh_protocol_wrapper.cpp is_pdh_handshake_reply() comparing to the one known reply.
TEST_CASE("Gemini PDH Switch - an unlisted power box connects under a generic name (#2204)", "[gemini][switch][unit]") {
    alpacacore::test::FakeGeminiPdh fake;
    fake.set_handshake("*HGeminiPowerBoxPlusAdv4#");
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, fake.slave_path());
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_name() == "Gemini Switch");
    driver->set_connected(false);
}

// #2204: Falsified by: gemini_pdh_protocol_wrapper.cpp is_pdh_handshake_reply() accepting any "*H" frame.
TEST_CASE("Gemini PDH Switch - a reply naming another product is refused (#2204)", "[gemini][switch][unit]") {
    const std::string reply = GENERATE("*HGeminiFlatPanelLite#", "*HGeminiPowerBoxPlusV3#", "*H#");
    alpacacore::test::FakeGeminiPdh fake;
    fake.set_handshake(reply);
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, fake.slave_path());
    CHECK_THROWS_AS(driver->set_connected(true), alpacacore::AlpacaException);
    CHECK_FALSE(driver->get_connected());
}

// Issue #2262: EBADF on the hub's own fd is a lost link, as on every serial vendor (the shared util::SerialLink
// verdict). Before #2262 the wrapper's comment said "EBADF is not one": the reader backed off and retried for ever,
// a set command failed with DriverException "Serial write failed", and Connected kept reading true.
TEST_CASE("Gemini PDH Switch Driver - EBADF on the hub's fd loses the link with the errno",
          "[gemini][switch][unit][fake][link-lost][issue2262]") {
    FakeGeminiPdh hub;
    const std::string port = hub.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    auto driver = connect_fake_hub(hub);
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::make_fd_unusable(fd));  // the reader's read and a command's write both meet EBADF

    CHECK(wait_until([&] { return !driver->get_connected(); }, std::chrono::milliseconds(1500)));
    require_alpaca_error([&]() { driver->set_switch(1, true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_device_state().empty());
    CHECK_FALSE(driver->get_device_firmware().has_value());
    CHECK(driver->get_link_fault() == "Serial link lost (errno 9)");
    CHECK(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(port); }, std::chrono::milliseconds(1000)));
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(driver->get_link_fault().empty());  // decision 0009 rule 5: a Disconnect clears the reason
}

TEST_CASE("Gemini PDH Protocol Wrapper - a second connect on a live wrapper is refused",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    REQUIRE(wrapper.connect(hub_config(hub)) == 308);
    require_alpaca_error([&] { wrapper.connect(hub_config(hub)); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(wrapper.is_connected());
    CHECK(hub.count(">H#") == 1);  // the refused connect never reached the wire
    wrapper.set_output(1, true);
    CHECK(wait_until([&] { return hub.received(">O1#"); }, std::chrono::milliseconds(500)));
    CHECK(wrapper.get_firmware() == "3.0.8");
    wrapper.disconnect();
    CHECK_FALSE(wrapper.get_firmware().has_value());
}

TEST_CASE("Gemini PDH Protocol Wrapper - an unparseable firmware or first status frame refuses the connect",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    hub.set_reply_override(">V#", "*Vabc#");
    auto [code, what] = error_of([&] { wrapper.connect(hub_config(hub)); });
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(what == "Gemini power hub returned an unparseable firmware version: *Vabc");
    CHECK_FALSE(wrapper.is_connected());

    hub.set_reply_override(">V#", "*V#");
    std::tie(code, what) = error_of([&] { wrapper.connect(hub_config(hub)); });
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(what == "Gemini power hub returned an unparseable firmware version: *V");

    hub.set_reply_override(">V#", "");
    hub.set_firmware(0);
    std::tie(code, what) = error_of([&] { wrapper.connect(hub_config(hub)); });
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(what ==
          "Gemini power hub firmware 0 is older than the minimum 3.0.8; upgrade with the vendor's FirmwareUpgradeTool");

    hub.set_firmware(308);
    hub.set_reply_override(">G#", "*Gbad#");
    std::tie(code, what) = error_of([&] { wrapper.connect(hub_config(hub)); });
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(what == "Gemini power hub returned an unparseable status frame: *Gbad");
    CHECK_FALSE(wrapper.is_connected());
    CHECK_FALSE(wrapper.get_firmware().has_value());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(hub.slave_path()));
}

TEST_CASE("Gemini PDH Protocol Wrapper - a connect write that fails without losing the port refuses the connect",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    hub.set_handshake("*HGeminiPowerBoxPlusAdv4#");  // an unlisted model: the connect warns about it
    const auto before = alpacacore::test::fds_open_on(hub.slave_path());
    std::atomic<bool> swapped{false};
    // The warning comes from the connect thread between the >H# reply and the >V# write: the >V# write meets an
    // eventfd (EINVAL for a 4-byte write, not a loss errno).
    CaseLogSink sink(alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel, std::string_view m) {
        if (m.rfind("Power hub reports an unlisted model", 0) == 0) {
            const int fd = wrapper_fd(hub, before);
            swapped.store(fd >= 0 && alpacacore::test::replace_fd_with_eventfd(fd));
        }
    });
    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    const auto [code, what] = error_of([&] { wrapper.connect(hub_config(hub)); });
    REQUIRE(swapped.load());
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(what == "Serial write failed: " + alpacacore::util::errno_string(EINVAL));
    CHECK_FALSE(hub.received(">V#"));
    CHECK_FALSE(wrapper.is_connected());
    CHECK(wrapper.link_alive());
}

// Falsified by: gemini_pdh_protocol_wrapper.cpp dispatch_frame() without its `frame[0] != '*'` check ('xy' is no longer
// refused as malformed).
TEST_CASE("Gemini PDH Protocol Wrapper - CR/LF, a stray reply and an unparseable status frame leave the cache alone",
          "[gemini][switch][unit][fake]") {
    std::atomic<bool> rejected_short_frame{false};
    std::atomic<bool> rejected_unmarked_frame{false};
    using alpacacore::logging::LogLevel;
    CaseLogSink sink(LogLevel::Trace, [&](LogLevel level, std::string_view message) {
        if (level != LogLevel::Trace) return;
        if (message == "Power hub: ignoring malformed frame '*'") rejected_short_frame.store(true);
        if (message == "Power hub: ignoring malformed frame 'xy'") rejected_unmarked_frame.store(true);
    });
    FakeGeminiPdh hub;
    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    REQUIRE(wrapper.connect(hub_config(hub)) == 308);
    REQUIRE(wrapper.get_state().input_voltage == 13.1);
    hub.set_input_voltage(12.4);
    hub.push_unsolicited("*Zack#");   // not a status frame, no request pending
    hub.push_unsolicited("*Gjunk#");  // a status frame that does not parse
    hub.push_unsolicited("x#");       // not a frame at all
    hub.push_unsolicited("xy#");      // long enough for one, but with no start marker
    hub.push_unsolicited("*#");       // a start marker with no command letter
    CHECK(wait_until([&] { return rejected_short_frame.load(); }, std::chrono::seconds(5)));
    CHECK(rejected_unmarked_frame.load());
    wrapper.request_status();  // the next good frame
    CHECK(wait_until([&] { return wrapper.get_state().input_voltage == 12.4; }, std::chrono::seconds(5)));
    hub.set_muted(true);  // from here only the pushed frame can carry 12.0 V: the 2 s re-polls go unanswered
    hub.push_unsolicited("\r\n*G1111U111111A1T1D0M1D0M1B0C0S12.5H21.3V45.2P8.9D12.00C0.85B11.2#\r\n");
    CHECK(wait_until([&] { return wrapper.get_state().input_voltage == 12.0; }, std::chrono::seconds(5)));
    CHECK(wrapper.get_state().valid);
    CHECK_FALSE(wrapper.link_fault().has_value());
    wrapper.disconnect();
}

TEST_CASE("Gemini PDH Protocol Wrapper - A transient read error does not drop the link",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    const auto before = alpacacore::test::fds_open_on(hub.slave_path());
    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    REQUIRE(wrapper.connect(hub_config(hub)) == 308);
    const int fd = wrapper_fd(hub, before);
    REQUIRE(fd >= 0);

    auto& read_syscall = alpacacore::util::tty_read_syscall_for_testing();
    struct RestoreRead {
        std::atomic<alpacacore::util::TtyReadFn>& syscall;
        alpacacore::util::TtyReadFn previous;
        ~RestoreRead() {
            syscall.store(previous);
            pdh_invalid_read_fd.store(-1);
        }
    } restore{read_syscall, read_syscall.exchange(pdh_invalid_read_once)};
    pdh_invalid_read_fd.store(fd);
    hub.push_unsolicited("*G1111U111111A1T1D0M1D0M1B0C0S12.5H21.3V45.2P8.9D12.0C0.85B11.2#");

    CHECK(wait_until([&] { return wrapper.get_state().input_voltage == 12.0; }, std::chrono::seconds(2)));
    CHECK(pdh_invalid_read_fd.load() == -1);
    CHECK(wrapper.link_alive());
    CHECK_FALSE(wrapper.link_fault().has_value());
    wrapper.disconnect();
}

TEST_CASE("Gemini PDH Protocol Wrapper - Accepts the longest status frame and resets overlong input",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    FakeTaskClock clock;
    gemini::GeminiPdhProtocolWrapper wrapper(clock);
    REQUIRE(wrapper.connect(hub_config(hub)) == 308);
    hub.set_muted(true);

    std::string boundary = "*G1111U111111A1T1D0M1D0M1B0C0S12.5H21.3V45.2P8.9D12.0C0.85B11.2#";
    boundary.insert(boundary.find("12.0"), 257 - boundary.size(), ' ');
    REQUIRE(boundary.size() == 257);  // 256 payload bytes followed by the terminator
    hub.push_unsolicited(boundary);
    REQUIRE(wait_until([&] { return wrapper.get_state().input_voltage == 12.0; }, std::chrono::seconds(2)));

    hub.push_unsolicited(std::string(257, 'x') + kSampleFrame);
    CHECK(wait_until([&] { return wrapper.get_state().input_voltage == 13.1; }, std::chrono::seconds(2)));
    CHECK(wrapper.get_state().valid);
    CHECK_FALSE(wrapper.link_fault().has_value());
    wrapper.disconnect();
}

TEST_CASE("Gemini PDH Protocol Wrapper - a status frame after a write lost the port is dropped and the port released",
          "[gemini][switch][unit][fake][link-lost]") {
    FakeGeminiPdh hub;
    const auto before = alpacacore::test::fds_open_on(hub.slave_path());
    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    REQUIRE(wrapper.connect(hub_config(hub)) == 308);
    const int fd = wrapper_fd(hub, before);
    REQUIRE(fd >= 0);
    // Read-only from here: the reader still reads the tty, a command write meets EBADF.
    REQUIRE(alpacacore::test::replace_fd_on_tty(fd, hub.slave_path(), O_RDONLY));

    // The reader has passed its link check and is about to read: a write loses the link right then, and a good
    // status frame is already on the line when the read starts.
    std::atomic<bool> armed{true};
    std::atomic<int> write_code{0};
    std::atomic<bool> reason_latched_during_write{false};
    gemini::GeminiPdhWrapperHooks hooks;
    hooks.reader_pass = [&] {
        if (!armed.exchange(false)) return;
        write_code.store(error_of([&] { wrapper.set_output(2, false); }).first);
        reason_latched_during_write.store(wrapper.link_fault() == "Serial link lost (errno 9)");
        hub.set_input_voltage(9.9);
        hub.push_unsolicited("*G1111U111111A1T1D0M1D0M1B0C0S12.5H21.3V45.2P8.9D9.90C0.85B11.2#");
    };
    gemini::set_gemini_pdh_wrapper_hooks_for_testing(std::move(hooks));
    struct Unhook {
        ~Unhook() { gemini::set_gemini_pdh_wrapper_hooks_for_testing({}); }
    } unhook;

    // The reader, the one thread that closes the port, releases it on its next pass.
    CHECK(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(hub.slave_path()); },
                     std::chrono::seconds(5)));
    CHECK(write_code.load() == alpacacore::AlpacaError::NotConnected);
    CHECK(reason_latched_during_write.load());
    CHECK_FALSE(wrapper.link_alive());
    CHECK_FALSE(wrapper.get_state().valid);  // the frame read after the loss was dropped
    CHECK_FALSE(wrapper.get_state().input_voltage.has_value());
    CHECK(wrapper.link_fault() == std::optional<std::string>("Serial link lost (errno 9)"));
    wrapper.disconnect();
}

TEST_CASE("Gemini PDH Protocol Wrapper - a status poll that meets a lost port loses the link",
          "[gemini][switch][unit][fake][link-lost]") {
    FakeGeminiPdh hub;  // reply-only: the reader polls >G# once the cache is 2 s old
    const auto before = alpacacore::test::fds_open_on(hub.slave_path());
    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    REQUIRE(wrapper.connect(hub_config(hub)) == 308);
    const int fd = wrapper_fd(hub, before);
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::replace_fd_on_tty(fd, hub.slave_path(), O_RDONLY));

    CHECK(wait_until([&] { return !wrapper.link_alive(); }, std::chrono::seconds(10)));
    CHECK_FALSE(wrapper.is_connected());
    CHECK(wrapper.link_fault() == std::optional<std::string>("Serial link lost (errno 9)"));
    CHECK(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(hub.slave_path()); },
                     std::chrono::seconds(5)));
    CHECK(hub.count(">G#") == 1);  // the connect's only: the poll never reached the hub
    wrapper.disconnect();
}

TEST_CASE("Gemini PDH Protocol Wrapper - status polls that fail without losing the port fault the link",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    const auto before = alpacacore::test::fds_open_on(hub.slave_path());
    std::mutex mutex;
    std::vector<std::pair<alpacacore::logging::LogLevel, std::string>> records;
    CaseLogSink sink(alpacacore::logging::LogLevel::Debug, [&](alpacacore::logging::LogLevel l, std::string_view m) {
        if (m.find("status poll write failed") == std::string_view::npos) return;
        std::lock_guard<std::mutex> lock(mutex);
        records.emplace_back(l, std::string(m));
    });
    const auto debug_seen = [&] {
        std::lock_guard<std::mutex> lock(mutex);
        for (const auto& [level, message] : records) {
            if (level == alpacacore::logging::LogLevel::Debug) return true;
        }
        return false;
    };
    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    REQUIRE(wrapper.connect(hub_config(hub)) == 308);
    const int fd = wrapper_fd(hub, before);
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));  // every ">G#\n" poll write is EINVAL

    // Three failed polls latch the fault; the fourth, past the latch, is only logged at debug.
    CHECK(wait_until([&] { return wrapper.link_fault().has_value(); }, std::chrono::seconds(15)));
    CHECK(wrapper.link_fault() ==
          std::optional<std::string>("status poll write failed: " + alpacacore::util::errno_string(EINVAL) +
                                     " (3 consecutive failures)"));
    {
        std::lock_guard<std::mutex> lock(mutex);
        REQUIRE_FALSE(records.empty());
        CHECK(records.front().first == alpacacore::logging::LogLevel::Warn);
        CHECK(records.front().second.ends_with("(1/3 before the link is faulted)"));
    }
    CHECK_FALSE(wrapper.get_state().valid);
    CHECK(wrapper.get_state().frames_due == 0);  // a poll that was not sent brings no frame
    CHECK(wait_until(debug_seen, std::chrono::seconds(6)));
    CHECK(wrapper.link_alive());  // a fault, not a loss
    CHECK(wrapper.is_connected());
    wrapper.disconnect();
}

TEST_CASE("Gemini PDH wire - an idle read window ends without read-error backoff", "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    alpacacore::test::Latch before_version;
    using Clock = std::chrono::steady_clock;
    std::mutex samples_mutex;
    std::vector<Clock::time_point> samples;
    std::atomic<bool> recording{false};
    gemini::GeminiPdhWrapperHooks hooks;
    hooks.before_version_request = [&] {
        recording.store(true);
        before_version.block();
    };
    hooks.reader_pass = [&] {
        if (recording.load()) {
            std::lock_guard<std::mutex> lock(samples_mutex);
            samples.push_back(Clock::now());
        }
    };
    gemini::set_gemini_pdh_wrapper_hooks_for_testing(std::move(hooks));
    PdhWrapperReset reset_hooks;

    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    std::atomic<int> connect_code{-1};
    std::jthread connect(
        [&] { connect_code.store(alpacacore::test::worker_code_of([&] { wrapper.connect(hub_config(hub)); })); });
    const bool reached_idle_reader = before_version.wait_entered();
    const bool captured = wait_until(
        [&] {
            std::lock_guard<std::mutex> lock(samples_mutex);
            return samples.size() >= 3;
        },
        std::chrono::seconds(4));
    recording.store(false);
    before_version.release();
    connect.join();
    wrapper.disconnect();

    REQUIRE(reached_idle_reader);
    REQUIRE(captured);
    REQUIRE(connect_code.load() == 0);
    // Connect is waiting for permission to send >V#, so there is no serial traffic.
    const auto average = (samples[2] - samples[0]) / 2;
    CAPTURE(std::chrono::duration_cast<std::chrono::milliseconds>(average).count());
    CHECK(average < std::chrono::milliseconds(535));
}

TEST_CASE("Gemini PDH wire - an identity after a failed query write is unsolicited", "[gemini][switch][unit][fake]") {
    const bool stage_prior_reply = GENERATE(false, true);
    FakeGeminiPdh hub;
    static FakeGeminiPdh* fixture;
    static bool failed_write;
    fixture = stage_prior_reply ? &hub : nullptr;
    failed_write = false;
    struct ResetWrite {
        alpacacore::util::TtyWriteFn previous;
        ~ResetWrite() { alpacacore::util::tty_write_syscall_for_testing().store(previous); }
    } reset_write{alpacacore::util::tty_write_syscall_for_testing().exchange(
        [](int fd, const void* data, std::size_t size) -> ssize_t {
            if (!failed_write && std::string_view(static_cast<const char*>(data), size) == ">H#\n") {
                failed_write = true;
                if (fixture) {
                    fixture->push_unsolicited("*HGeminiPowerBoxPlusAdv4#");
                    // The reader can consume the stale identity while the failing write still owns the I/O lock.
                    std::this_thread::sleep_for(std::chrono::milliseconds(75));
                }
                errno = EINVAL;
                return -1;
            }
            return ::write(fd, data, size);
        })};

    std::atomic<bool> unsolicited{false};
    std::atomic<bool> reached_marker{false};
    bool drained_late_reply = false;
    bool selected_unlisted = false;
    using alpacacore::logging::LogLevel;
    CaseLogSink sink(LogLevel::Trace, [&](LogLevel level, std::string_view message) {
        if (level == LogLevel::Warn && message.starts_with("Power hub handshake attempt 1 failed")) {
            hub.push_unsolicited("*HGeminiFlatPanelLite#*Zmarker#");
            drained_late_reply = wait_until([&] { return reached_marker.load(); }, std::chrono::seconds(2));
        } else if (level == LogLevel::Trace && message == "Power hub: unsolicited reply '*HGeminiFlatPanelLite'") {
            unsolicited.store(true);
        } else if (level == LogLevel::Warn && message.starts_with("Power hub reports an unlisted model")) {
            selected_unlisted = true;
        } else if (level == LogLevel::Trace && message == "Power hub: unsolicited reply '*Zmarker'") {
            reached_marker.store(true);
        }
    });

    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    REQUIRE(wrapper.connect(hub_config(hub)) == 308);
    REQUIRE(failed_write);
    REQUIRE(drained_late_reply);
    CHECK(unsolicited.load());
    CHECK_FALSE(selected_unlisted);
    CHECK(hub.count(">H#") == 1);
}

TEST_CASE("Gemini PDH wire - a second identity after a completed request is unsolicited",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    std::atomic<bool> unsolicited{false};
    std::atomic<bool> reached_marker{false};
    bool drained_late_reply = false;
    using alpacacore::logging::LogLevel;
    CaseLogSink sink(LogLevel::Trace, [&](LogLevel level, std::string_view message) {
        if (level == LogLevel::Trace && message == "Power hub: unsolicited reply '*HGeminiFlatPanelLite'") {
            unsolicited.store(true);
        } else if (level == LogLevel::Trace && message == "Power hub: unsolicited reply '*Zmarker'") {
            reached_marker.store(true);
        }
    });

    gemini::GeminiPdhWrapperHooks hooks;
    hooks.before_version_request = [&] {
        hub.push_unsolicited("*HGeminiFlatPanelLite#*Zmarker#");
        drained_late_reply = wait_until([&] { return reached_marker.load(); }, std::chrono::seconds(2));
    };
    gemini::set_gemini_pdh_wrapper_hooks_for_testing(std::move(hooks));
    PdhWrapperReset reset_hooks;

    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    REQUIRE(wrapper.connect(hub_config(hub)) == 308);
    REQUIRE(drained_late_reply);
    CHECK(unsolicited.load());
}

TEST_CASE("Gemini PDH wire - reconnect ignores a stale firmware reply before its first request",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    hub.set_firmware(305);
    require_alpaca_error([&] { wrapper.connect(hub_config(hub)); }, alpacacore::AlpacaError::NotConnected);
    hub.set_firmware(308);

    std::atomic<bool> sent{false};
    std::atomic<bool> unsolicited{false};
    std::atomic<bool> reached_marker{false};
    bool drained_late_reply = false;
    using alpacacore::logging::LogLevel;
    CaseLogSink sink(LogLevel::Trace, [&](LogLevel level, std::string_view message) {
        if (level == LogLevel::Trace && message == "Power hub: unsolicited reply '*V305'") {
            unsolicited.store(true);
        } else if (level == LogLevel::Trace && message == "Power hub: unsolicited reply '*Zmarker'") {
            reached_marker.store(true);
        }
    });

    gemini::GeminiPdhWrapperHooks hooks;
    hooks.reader_pass = [&] {
        if (!sent.exchange(true)) hub.push_unsolicited("*V305#*Zmarker#");
    };
    hooks.before_version_request = [&] {
        drained_late_reply = wait_until([&] { return reached_marker.load(); }, std::chrono::seconds(2));
    };
    gemini::set_gemini_pdh_wrapper_hooks_for_testing(std::move(hooks));
    PdhWrapperReset reset_hooks;

    const int firmware = wrapper.connect(hub_config(hub));
    wrapper.disconnect();
    REQUIRE(firmware == 308);
    REQUIRE(drained_late_reply);
    CHECK(unsolicited.load());
}

#ifdef ALPACACORE_TEST_PDH_TIMED_WAIT
namespace {

// Stop just one request's steady-clock condition wait while the fake hub's
// reader processes its responses normally. No other thread registers a pause.
// The connect thread's first timed condition wait must be in request().
// Boot delays use sleep_for and do not consume this pause.
struct PdhRequestWaitPause {
    static inline thread_local PdhRequestWaitPause* next = nullptr;
    alpacacore::test::Latch latch;
};

}  // namespace

extern "C" int __real_pthread_cond_clockwait(pthread_cond_t*, pthread_mutex_t*, clockid_t, const timespec*);

extern "C" int __wrap_pthread_cond_clockwait(pthread_cond_t* condition, pthread_mutex_t* mutex, clockid_t clock,
                                             const timespec* deadline) {
    if (auto* pause = PdhRequestWaitPause::next) {
        PdhRequestWaitPause::next = nullptr;
        // Follow the POSIX wait contract: release the lock while stopped, then
        // return with it held so the C++ wait can recheck its predicate.
        if (pthread_mutex_unlock(mutex) != 0) std::abort();
        pause->latch.block();
        if (pthread_mutex_lock(mutex) != 0) std::abort();
        return 0;
    }
    return __real_pthread_cond_clockwait(condition, mutex, clock, deadline);
}

TEST_CASE("Gemini PDH wire - the first pending identity cannot be overwritten", "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    hub.set_muted(true);
    PdhRequestWaitPause pause;
    std::atomic<bool> reached_marker{false};
    using alpacacore::logging::LogLevel;
    CaseLogSink sink(LogLevel::Trace, [&](LogLevel level, std::string_view message) {
        if (level == LogLevel::Trace && message == "Power hub: unsolicited reply '*Zmarker'") {
            reached_marker.store(true);
        }
    });

    gemini::GeminiPdhWrapperHooks hooks;
    hooks.before_version_request = [&] { hub.set_muted(false); };
    gemini::set_gemini_pdh_wrapper_hooks_for_testing(std::move(hooks));
    PdhWrapperReset reset_hooks;

    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    std::atomic<int> connect_code{-1};
    std::jthread connect([&] {
        PdhRequestWaitPause::next = &pause;
        connect_code.store(alpacacore::test::worker_code_of([&] { wrapper.connect(hub_config(hub)); }));
    });
    const bool waiting = pause.latch.wait_entered();
    bool both_read = false;
    if (waiting) {
        hub.push_unsolicited("*HGeminiPowerBoxPlusAdv3#*HGeminiFlatPanelLite#*Zmarker#");
        both_read = wait_until([&] { return reached_marker.load(); }, std::chrono::milliseconds(1000));
    }
    pause.latch.release();
    connect.join();

    REQUIRE(waiting);
    REQUIRE(both_read);
    CHECK(connect_code.load() == 0);
    CHECK(hub.count(">H#") == 1);
}

TEST_CASE("Gemini PDH wire - a complete firmware reply is evaluated even if the port then drops",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    const auto port = hub.slave_path();
    PdhRequestWaitPause pause;
    std::atomic<bool> reached_marker{false};
    using alpacacore::logging::LogLevel;
    CaseLogSink sink(LogLevel::Trace, [&](LogLevel level, std::string_view message) {
        if (level == LogLevel::Trace && message == "Power hub: unsolicited reply '*Zmarker'") {
            reached_marker.store(true);
        }
    });
    gemini::GeminiPdhWrapperHooks hooks;
    hooks.before_version_request = [&] {
        hub.set_muted(true);
        PdhRequestWaitPause::next = &pause;
    };
    gemini::set_gemini_pdh_wrapper_hooks_for_testing(std::move(hooks));
    PdhWrapperReset reset_hooks;

    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    std::pair<int, std::string> result;
    std::jthread connect([&] { result = error_of([&] { wrapper.connect(hub_config(hub)); }); });
    const bool waiting = pause.latch.wait_entered();
    bool reply_read = false;
    bool released_port = false;
    if (waiting) {
        hub.push_unsolicited("*V305#*Zmarker#");
        reply_read = wait_until([&] { return reached_marker.load(); }, std::chrono::milliseconds(750));
        hub.sever_link();
        released_port =
            wait_until([&] { return !alpacacore::util::is_serial_port_in_use(port); }, std::chrono::milliseconds(750));
    }
    pause.latch.release();
    connect.join();

    REQUIRE(waiting);
    REQUIRE(reply_read);
    REQUIRE(released_port);
    CHECK(result.first == alpacacore::AlpacaError::NotConnected);
    CHECK(result.second.starts_with("Gemini power hub firmware 3.0.5 is older than the minimum 3.0.8"));
}
#endif

TEST_CASE("Gemini PDH wire - a named hub is tried promptly and given time to boot before retry",
          "[gemini][switch][unit][fake]") {
    const bool retry = GENERATE(false, true);
    FakeGeminiPdh hub;
    if (retry) hub.set_handshake("*HGeminiFlatPanelLite#");
    using Clock = std::chrono::steady_clock;
    using alpacacore::logging::LogLevel;
    std::vector<Clock::time_point> queries;
    bool warned_unlisted = false;
    CaseLogSink sink(LogLevel::Trace, [&](LogLevel level, std::string_view message) {
        if (level == LogLevel::Trace && message == "Power hub command: >H#") {
            queries.push_back(Clock::now());
        } else if (level == LogLevel::Warn && message.starts_with("Power hub handshake attempt 1 got")) {
            hub.set_handshake("*HGeminiPowerBoxPlusAdv3#");
        } else if (level == LogLevel::Warn && message.starts_with("Power hub reports an unlisted model")) {
            warned_unlisted = true;
        }
    });

    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    const auto started = Clock::now();
    REQUIRE(wrapper.connect(hub_config(hub)) == 308);
    REQUIRE(queries.size() == (retry ? 2 : 1));
    CHECK(queries.front() - started < std::chrono::milliseconds(750));
    if (retry) CHECK(queries.back() - queries.front() >= std::chrono::milliseconds(1800));
    CHECK_FALSE(warned_unlisted);
}

TEST_CASE("Gemini PDH wire - opening the hub flushes only its own tty input", "[gemini][switch][unit][fake]") {
    const int fd = GENERATE(0, 42);
    alpacacore::test::PtyPair unrelated("Gemini PDH unrelated tty");
    struct termios mode {};
    REQUIRE(tcgetattr(unrelated.keepalive_fd(), &mode) == 0);
    cfmakeraw(&mode);
    REQUIRE(tcsetattr(unrelated.keepalive_fd(), TCSANOW, &mode) == 0);
    const alpacacore::test::ScopedTestFdAlias alias(fd, unrelated.keepalive_fd());

    const std::string queued = "unrelated reply";
    const std::atomic<bool> stop{false};
    REQUIRE(alpacacore::test::pty_write_bounded(unrelated.master_fd(), queued, stop) == queued.size());
    int ready = 0;
    REQUIRE(wait_until([&] { return ioctl(fd, FIONREAD, &ready) == 0 && ready == static_cast<int>(queued.size()); },
                       std::chrono::seconds(5)));

    FakeGeminiPdh hub;
    hub.push_unsolicited("partial boot chatter");
    int hub_ready = 0;
    REQUIRE(wait_until([&] { return ioctl(hub.keepalive_fd(), FIONREAD, &hub_ready) == 0 && hub_ready > 0; },
                       std::chrono::seconds(5)));

    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    REQUIRE(wrapper.connect(hub_config(hub)) == 308);
    CHECK(hub.count(">H#") == 1);
    REQUIRE(ioctl(fd, FIONREAD, &ready) == 0);
    CHECK(ready == static_cast<int>(queued.size()));
}

TEST_CASE("Gemini PDH scan - counts every held hub in a large by-id list", "[gemini][switch][unit][fake][scan]") {
    alpacacore::test::FakeUsbSerialTree tree;

    std::vector<alpacacore::util::SerialPortClaim> claims;
    std::set<std::string> expected;
    for (int i = 0; i < 64; ++i) {
        const auto index = std::to_string(i);
        const auto path = tree.add_port("hub" + index, "1a86", "", "USB Serial", "usb-CH340-hub-" + index);
        auto claim = alpacacore::util::SerialPortClaim::acquire(path, alpacacore::util::SerialClaimKind::Link,
                                                                "Gemini power hub");
        REQUIRE(claim.held());
        claims.push_back(std::move(claim));
        expected.insert(path);
    }

    const auto ports = gemini::enumerate_gemini_pdh_ports(tree.roots());
    REQUIRE(ports.size() == expected.size());
    for (const auto& port : ports) {
        CHECK(expected.erase(port.port_path) == 1);
    }
    CHECK(expected.empty());
}

TEST_CASE("Gemini PDH scan - by-id and raw nodes in order, a held port counted or skipped, the rest refused",
          "[gemini][switch][unit][fake][scan]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakeGeminiPdh found_by_id;    // by-id, and again as a raw node (probed once)
    FakeGeminiPdh found_raw;      // a raw node whose sysfs descriptor is a CH340
    FakeGeminiPdh other_box;      // answers as another Gemini power box
    FakeGeminiPdh sibling;        // a connected hub holds it
    FakeGeminiPdh other;          // another kind of device holds it
    FakeGeminiPdh pulled;         // unplugged while the probe waits for its reply
    FakeGeminiPdh not_candidate;  // a raw node with no USB descriptor
    FakeGeminiPdh other_vendor;
    FakeGeminiPdh high_port;
    std::atomic<int> rejected_box_warnings{0};
    std::atomic<bool> wrong_tag{false};
    std::atomic<int> logged_devices{0};
    std::atomic<bool> probed_dangling_link{false};
    using alpacacore::logging::LogLevel;
    CaseLogSink sink(LogLevel::Info, [&](LogLevel level, std::string_view tag, std::string_view message) {
        if (message.starts_with("Found ")) {
            if (tag != "Gemini") wrong_tag = true;
            ++logged_devices;
        }
        if (level == LogLevel::Warn && message.find("not the Advanced 3") != std::string_view::npos) {
            ++rejected_box_warnings;
        }
        if (level == LogLevel::Info && message.starts_with("Probing ") &&
            message.find("USB_Serial_B") != message.npos) {
            probed_dangling_link.store(true);
        }
    });
    other_box.set_handshake("*HGeminiPowerBoxPlusV3#");
    pulled.set_muted(true);
    const std::string pulled_path = pulled.slave_path();

    tree.add_by_id_link("usb-1a86_USB_Serial_A-if00-port0", found_by_id.slave_path());
    tree.add_by_id_link("usb-1a86_USB_Serial_B-if00-port0", (tree.dev() / "gone").string());
    tree.add_by_id_link("usb-1a86_USB_Serial_D-if00-port0", other_box.slave_path());
    tree.add_by_id_link("usb-1a86_USB_Serial_E-if00-port0", sibling.slave_path());
    tree.add_by_id_link("usb-1a86_USB_Serial_F-if00-port0", other.slave_path());
    tree.add_by_id_link("usb-1a86_USB_Serial_G-if00-port0", pulled_path);
    tree.add_by_id_link("usb-FTDI_FT232R_USB_UART-if00-port0", found_raw.slave_path());  // not a candidate name
    tree.add_linked_port("ttyUSB0", found_raw.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyUSB1", found_by_id.slave_path(), "1a86", "", "USB Serial");
    std::filesystem::create_symlink(not_candidate.slave_path(), tree.dev() / "ttyUSB2");
    tree.add_linked_port("ttyACM1", other_vendor.slave_path(), "2341", "Arduino", "Mega 2560");
    tree.add_linked_port("ttyUSB10", high_port.slave_path(), "1a86", "", "USB Serial");

    gemini::GeminiPdhProtocolWrapper holder(alpacacore::util::default_task_clock());
    REQUIRE(holder.connect(hub_config(sibling)) == 308);
    auto claim = alpacacore::util::SerialPortClaim::acquire(other.slave_path(), alpacacore::util::SerialClaimKind::Link,
                                                            "Other device");
    REQUIRE(claim.held());

    std::thread pull([&] {
        // The probe's >H# reached the muted hub and it reads for the reply: the hangup ends each read at once.
        if (wait_until([&] { return pulled.received(">H#"); }, std::chrono::seconds(10))) pulled.sever_link();
    });
    const auto ports = gemini::enumerate_gemini_pdh_ports(tree.roots());
    pull.join();

    CHECK_FALSE(wrong_tag.load());
    CHECK(logged_devices.load() == 3);
    CHECK_FALSE(probed_dangling_link.load());
    REQUIRE(ports.size() == 4);
    CHECK(ports[0].port_path == found_by_id.slave_path());
    CHECK(ports[0].device_id == "usb-1a86_USB_Serial_A-if00-port0");
    CHECK(ports[1].port_path == sibling.slave_path());  // counted, never probed
    CHECK(ports[2].port_path == found_raw.slave_path());
    CHECK(ports[2].device_id.empty());
    CHECK(found_by_id.count(">H#") == 1);  // the raw node of the same port was not probed again
    CHECK(found_raw.count(">H#") == 1);    // not through its FTDI-named by-id link
    CHECK(other_box.count(">H#") == 2);    // two attempts, each refused as another power box
    CHECK(ports[3].port_path == high_port.slave_path());
    CHECK(high_port.count(">H#") == 1);
    CHECK(rejected_box_warnings.load() == 2);
    CHECK(sibling.count(">H#") == 1);  // the holder's own handshake only
    CHECK(other.count(">H#") == 0);
    CHECK(not_candidate.count(">H#") == 0);
    CHECK(other_vendor.count(">H#") == 0);
    holder.disconnect();
}

TEST_CASE("Gemini PDH probe - allows the hub to boot and discards partial boot input", "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    PdhScanReset reset;
    gemini::set_gemini_pdh_scan_hooks_for_testing({});
    const auto before = alpacacore::test::fds_open_on(hub.slave_path());
    std::atomic<bool> queued_boot_input{false};
    std::jthread inject([&] {
        if (wait_until([&] { return alpacacore::test::fds_open_on(hub.slave_path()).size() > before.size(); })) {
            // Wait until the initial flush has finished, then simulate an incomplete boot message.
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
            hub.push_unsolicited("partial boot chatter");
            queued_boot_input.store(wait_until([&] {
                int waiting = 0;
                return ioctl(hub.keepalive_fd(), FIONREAD, &waiting) == 0 && waiting > 0;
            }));
        }
    });

    const auto started = std::chrono::steady_clock::now();
    const bool matched = gemini::probe_gemini_pdh_port(hub.slave_path());
    const auto elapsed = std::chrono::steady_clock::now() - started;
    inject.join();

    REQUIRE(queued_boot_input.load());
    CHECK(matched);
    CHECK(elapsed >= std::chrono::milliseconds(1800));
    CHECK(hub.count(">H#") == 1);
}

TEST_CASE("Gemini PDH Switch Driver - auto-detect refuses an empty scan and an index past it",
          "[gemini][switch][unit][fake]") {
    alpacacore::test::TempLocationDir store;
    FakeGeminiPdh hub;
    std::vector<gemini::GeminiPdhPortInfo> found;
    gemini::GeminiPdhScanHooks hooks;
    hooks.enumerate = [&] { return found; };
    gemini::set_gemini_pdh_scan_hooks_for_testing(std::move(hooks));
    PdhScanReset reset;

    auto driver = gemini::create_gemini_pdh_switch_by_index(0, 1);
    auto [code, what] = error_of([&] { driver->set_connected(true); });
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(what == alpacacore::util::serial_auto_detect_failed_message("Gemini Power & Data Hubs Advanced 3"));
    found.push_back({hub.slave_path(), ""});
    std::tie(code, what) = error_of([&] { driver->set_connected(true); });
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(what == "Hub index 1 out of range (detected 1)");
    CHECK_FALSE(driver->get_connected());
    CHECK(hub.commands().empty());
}

TEST_CASE(
    "Gemini PDH Switch Driver - a DEW output in Auto reads its enable flag, a read-only id or a NaN refuses a write",
    "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    hub.set_dew_enabled(6, true);  // Manual at 0 % reads 0; the same channel in Auto reads its enable flag, 1
    auto driver = connect_fake_hub(hub);
    require_alpaca_error([&] { driver->set_switch_value(15, 12.0); }, alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&] { driver->set_switch_value(11, std::nan("")); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_switch_value(11) == 0.0);

    driver->set_switch_value(13, 0.0);  // DEW6 mode Auto
    // No DEW6 output value was ever commanded, so the read is the frame's, in the mode just written.
    CHECK(driver->get_switch_value(11) == 1.0);
    CHECK(wait_until([&] { return hub.dew_mode(6) == 0; }, std::chrono::seconds(5)));
    driver->set_connected(false);
}

TEST_CASE("Gemini PDH Switch Driver - a post-write status request that fails keeps the write",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    const auto before = alpacacore::test::fds_open_on(hub.slave_path());
    auto driver = connect_fake_hub(hub);
    const int fd = wrapper_fd(hub, before);
    REQUIRE(fd >= 0);
    std::atomic<bool> swapped{false};
    // The >O2# write goes out; the >G# request right after it meets an eventfd (EINVAL, not a loss).
    CaseLogSink sink(alpacacore::logging::LogLevel::Trace, [&](alpacacore::logging::LogLevel, std::string_view m) {
        if (m == "Power hub command: >G#" && !swapped.load()) {
            swapped.store(alpacacore::test::replace_fd_with_eventfd(fd));
        }
    });
    CHECK_NOTHROW(driver->set_switch(7, false));  // DC2
    REQUIRE(swapped.load());
    CHECK(wait_until([&] { return !hub.output(2); }, std::chrono::seconds(5)));
    CHECK(driver->get_switch(7) == false);  // the commanded value
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// Issue #3922. Falsified by: gemini_pdh_protocol_wrapper.cpp request_status() without its forget_frame_request() call.
TEST_CASE("Gemini PDH Protocol Wrapper - a status request that fails to send leaves no frame due",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    const auto before = alpacacore::test::fds_open_on(hub.slave_path());
    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    REQUIRE(wrapper.connect(hub_config(hub)) == 308);
    const int fd = wrapper_fd(hub, before);
    REQUIRE(fd >= 0);
    REQUIRE(wrapper.get_state().frames_due == 0);
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));  // every write is EINVAL, not a loss
    require_alpaca_error([&] { wrapper.request_status(); }, alpacacore::AlpacaError::DriverException);
    CHECK(wrapper.get_state().frames_due == 0);
    wrapper.disconnect();
}

TEST_CASE("Gemini PDH Protocol Wrapper - a frame that lands is no longer due and one not answered stays due",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    REQUIRE(wrapper.connect(hub_config(hub)) == 308);
    const auto landed = [&](std::uint64_t frame) {
        return wait_until([&] { return wrapper.get_state().frame_number >= frame; }, std::chrono::seconds(15));
    };
    const auto first = wrapper.get_state().frame_number;
    REQUIRE(wrapper.get_state().frames_due == 0);
    wrapper.request_status();
    REQUIRE(landed(first + 1));
    CHECK(wrapper.get_state().frames_due == 0);
    REQUIRE(landed(first + 2));  // the answer to the wrapper's own poll
    CHECK(wrapper.get_state().frames_due == 0);

    hub.set_muted(true);
    REQUIRE(wait_until([&] { return wrapper.get_state().frames_due == 1; }, std::chrono::seconds(15)));
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    CHECK(wrapper.get_state().frames_due == 1);  // the poll went out, so its answer is still due
    wrapper.disconnect();
}

TEST_CASE("Gemini PDH Protocol Wrapper - a port the reader released before the version request fails the connect",
          "[gemini][switch][unit][fake][link-lost]") {
    FakeGeminiPdh hub;
    const std::string port = hub.slave_path();
    gemini::GeminiPdhWrapperHooks hooks;
    // After the handshake's last link check: pull the cable and wait for the reader to release the port, so the
    // >V# write finds it closed.
    hooks.before_version_request = [&] {
        hub.sever_link();
        CHECK(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(port); }, std::chrono::seconds(5)));
    };
    gemini::set_gemini_pdh_wrapper_hooks_for_testing(std::move(hooks));
    struct Unhook {
        ~Unhook() { gemini::set_gemini_pdh_wrapper_hooks_for_testing({}); }
    } unhook;
    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    gemini::PdhConnectionConfig config;
    config.serial_port = port;
    const auto [code, what] = error_of([&] { wrapper.connect(config); });
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(what == "Gemini power hub serial port is not open");
    CHECK_FALSE(wrapper.is_connected());
    CHECK(wrapper.link_alive());  // a connect that never completed keeps no loss
}

TEST_CASE("Gemini PDH Protocol Wrapper - Losing the port while waiting for firmware reports a lost link",
          "[gemini][switch][unit][fake][link-lost]") {
    FakeGeminiPdh hub;
    gemini::GeminiPdhWrapperHooks hooks;
    hooks.before_version_request = [&] { hub.set_muted(true); };
    gemini::set_gemini_pdh_wrapper_hooks_for_testing(std::move(hooks));
    struct Unhook {
        ~Unhook() { gemini::set_gemini_pdh_wrapper_hooks_for_testing({}); }
    } unhook;
    std::atomic<bool> pulled{false};
    std::jthread pull([&] {
        if (wait_until([&] { return hub.received(">V#"); }, std::chrono::seconds(5))) {
            hub.sever_link();
            pulled.store(true);
        }
    });
    gemini::GeminiPdhProtocolWrapper wrapper(alpacacore::util::default_task_clock());
    const auto [code, what] = error_of([&] { wrapper.connect(hub_config(hub)); });
    pull.join();
    REQUIRE(pulled.load());
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(what == "Gemini power hub link lost during connect");
    CHECK_FALSE(wrapper.is_connected());
}

TEST_CASE("Gemini PDH Switch Driver - Teardown is only called for a live configured link",
          "[gemini][switch][unit][fake]") {
    alpacacore::test::TempLocationDir store;
    FakeGeminiPdh hub;
    std::atomic<int> disconnects{0};
    gemini::GeminiPdhWrapperHooks hooks;
    hooks.on_disconnect = [&] { ++disconnects; };
    gemini::set_gemini_pdh_wrapper_hooks_for_testing(std::move(hooks));
    struct Unhook {
        ~Unhook() { gemini::set_gemini_pdh_wrapper_hooks_for_testing({}); }
    } unhook;

    auto driver = gemini::create_gemini_pdh_switch(0, hub.slave_path(), 19200);
    auto never_connected = gemini::create_gemini_pdh_switch(1, hub.slave_path(), 19200);
    never_connected.reset();
    CHECK(disconnects.load() == 0);

    driver->set_connected(false);
    CHECK(disconnects.load() == 0);
    driver->assign_unique_id("f2c8de77-b7cd-40fd-807c-504c4a2d5ffc");
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(disconnects.load() == 0);
    CHECK_FALSE(alpacacore::util::DeviceLocationStore::load(alpacacore::util::location_key(driver->get_unique_id(), -1))
                    .has_value());
    driver->set_connected(false);
    CHECK(disconnects.load() == 1);
    driver->set_connected(false);
    driver.reset();
    CHECK(disconnects.load() == 1);
}

TEST_CASE("Gemini PDH Switch Driver - Reconnect discards commanded values after interrupted disconnect",
          "[gemini][switch][unit][fake][link-lost]") {
    FakeGeminiPdh old_hub;
    FakeGeminiPdh replacement;
    ReplugPort port(old_hub);
    auto driver = gemini::create_gemini_pdh_switch(0, port.path.string(), 19200);
    driver->set_connected(true);
    driver->set_switch(0, false);
    REQUIRE_FALSE(driver->get_switch(0));

    {
        gemini::GeminiPdhWrapperHooks hooks;
        hooks.on_disconnect = [] { throw std::runtime_error("disconnect interrupted"); };
        gemini::set_gemini_pdh_wrapper_hooks_for_testing(std::move(hooks));
        struct Unhook {
            ~Unhook() { gemini::set_gemini_pdh_wrapper_hooks_for_testing({}); }
        } unhook;
        REQUIRE_THROWS_WITH(driver->set_connected(false), "disconnect interrupted");
    }
    REQUIRE_FALSE(driver->get_connected());
    const std::string old_path = old_hub.slave_path();
    old_hub.sever_link();
    REQUIRE(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(old_path); }, std::chrono::seconds(5)));

    port.replug(replacement);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_switch(0));  // the replacement hub reports USB A on
}

TEST_CASE("Gemini PDH Switch Driver - destroying a connected hub whose disconnect throws logs it and does not throw",
          "[gemini][switch][unit][fake]") {
    FakeGeminiPdh hub;
    auto driver = connect_fake_hub(hub);
    std::atomic<bool> thrown{false};
    gemini::GeminiPdhWrapperHooks hooks;
    hooks.on_disconnect = [&] {
        if (!thrown.exchange(true)) throw std::runtime_error("boom");
    };
    gemini::set_gemini_pdh_wrapper_hooks_for_testing(std::move(hooks));
    struct Unhook {
        ~Unhook() { gemini::set_gemini_pdh_wrapper_hooks_for_testing({}); }
    } unhook;
    std::mutex mutex;
    std::vector<std::string> warnings;
    {
        CaseLogSink sink(alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel, std::string_view m) {
            std::lock_guard<std::mutex> lock(mutex);
            warnings.emplace_back(m);
        });
        CHECK_NOTHROW(driver.reset());  // the wrapper's own destructor still tears the link down
    }
    CHECK(thrown.load());
    CHECK(std::find(warnings.begin(), warnings.end(), "Error during power hub destruction: boom") != warnings.end());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(hub.slave_path()));
}

TEST_CASE("Gemini PDH Switch Driver - a link lost as the wrapper's connect returns fails the Connect",
          "[gemini][switch][unit][fake][link-lost]") {
    FakeGeminiPdh hub;
    const std::string port = hub.slave_path();
    auto driver = gemini::create_gemini_pdh_switch(0, port, 19200);
    std::atomic<bool> pulled{false};
    // The wrapper logs its connect with no lock held, just before it returns: the cable goes there, and the
    // reader latches the loss and releases the port before the driver checks the link.
    CaseLogSink sink(alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel, std::string_view m) {
        if (m.rfind("Power & Data Hubs Advanced 3 connected on", 0) == 0 && !pulled.exchange(true)) {
            hub.sever_link();
            (void)wait_until([&] { return !alpacacore::util::is_serial_port_in_use(port); }, std::chrono::seconds(5));
        }
    });
    const auto [code, what] = error_of([&] { driver->set_connected(true); });
    CHECK(pulled.load());
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(what == "Gemini power hub link lost during connect");
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());  // a connect that never completed keeps no reason
}

TEST_CASE("Gemini PDH Switch Driver - a Disconnect recorded before the connect task runs keeps the hub down",
          "[gemini][switch][unit][fake]") {
    const bool initially_connected = GENERATE(false, true);
    FakeGeminiPdh hub;
    auto driver = gemini::create_gemini_pdh_switch(0, hub.slave_path(), 19200);
    if (initially_connected) {
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        REQUIRE(alpacacore::util::is_serial_port_in_use(hub.slave_path()));
    }
    const auto handshakes = hub.count(">H#");
    // Hold the connect task before it takes the transition lock. The
    // synchronous disconnect must close any live session before returning.
    alpacacore::test::Latch held;
    CaseLogSink sink(alpacacore::logging::LogLevel::Trace, [&](alpacacore::logging::LogLevel, std::string_view m) {
        if (m == "run_connection_task: entry connect=true") held.block();
    });
    driver->connect();
    REQUIRE(held.wait_entered());
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(hub.slave_path()));
    held.release();
    CHECK(wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());
    CHECK(hub.count(">H#") == handshakes);  // the pending Connect never reopens the port
}

// Falsified by: gemini_pdh_protocol_wrapper.cpp:736 delete the link_lost_at_.note(clock_.now()) call (no stamp at the
// loss); gemini_pdh_protocol_wrapper.cpp:492 delete the link_lost_at_.consume() call (the relink keeps the stamp).
TEST_CASE("Gemini PDH Switch Driver - a lost link is stamped once on the task clock and the next Connect clears it",
          "[gemini][switch][unit][fake][link-lost]") {
    FakeTaskClock clock;  // outlives the driver
    auto hub = std::make_unique<FakeGeminiPdh>();
    ReplugPort port(*hub);
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, port.path.string(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(alpacacore::vendor::gemini::consume_link_lost_at_for_testing(*driver).has_value());

    const auto lost_at = clock.now();
    hub->sever_link();
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, std::chrono::milliseconds(1000)));
    clock.advance(std::chrono::minutes(5));
    require_alpaca_error([&]() { driver->set_switch(1, true); }, alpacacore::AlpacaError::NotConnected);  // again
    CHECK(alpacacore::vendor::gemini::consume_link_lost_at_for_testing(*driver) == lost_at);

    // A loss that stands unconsumed is cleared by the relink's Connect.
    auto replugged = std::make_unique<FakeGeminiPdh>();
    port.replug(*replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    replugged->sever_link();
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, std::chrono::milliseconds(1000)));
    auto replugged_again = std::make_unique<FakeGeminiPdh>();
    port.replug(*replugged_again);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(alpacacore::vendor::gemini::consume_link_lost_at_for_testing(*driver).has_value());
    driver->set_connected(false);
}

// Decision 0009 rule 5: after a loss, a Disconnect that meets a held reconnect is recorded against it and still tears
// down, because the raw connected_ stays true over a lost link; the reconnect then finds it at entry and stays down.
// Falsified by: gemini_pdh_switch_driver.cpp set_connected passing `false` instead of `connected_.load()` to
//   record_disconnect_if_connect_in_flight, so the recorded Disconnect returns before the teardown.
TEST_CASE("Gemini PDH Switch Driver - A Disconnect recorded against a reconnect ends the kept fault",
          "[gemini][switch][unit][fake][link-lost]") {
    FakeTaskClock clock;
    FakeGeminiPdh hub;
    alpacacore::test::Latch held;  // before the driver: its task blocks on it
    auto driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, hub.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    hub.sever_link();
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, std::chrono::milliseconds(1000)));
    REQUIRE_FALSE(driver->get_link_fault().empty());

    alpacacore::vendor::gemini::seams_for_testing(*driver).connection_spawn.set([&held](std::function<void()> body) {
        return std::thread([&held, body = std::move(body)] {
            held.block();
            body();
        });
    });
    driver->connect();
    REQUIRE(held.wait_entered());  // the injected spawn runs the task, not the base's own thread
    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());
    held.release();
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }, std::chrono::milliseconds(5000)));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
}

// The seam documents std::bad_cast for a driver the factories did not build (Mull run 50470332417).
// Falsified by: gemini_pdh_switch_driver.cpp seams_for_testing() dropping the reference cast's bad_cast throw, so it
// reaches seams() through a null driver.
TEST_CASE("Gemini PDH Switch Driver - the connection spawn seam refuses another driver", "[gemini][switch][unit]") {
    alpacacore::test::ForeignSwitch foreign;
    CHECK_THROWS_AS(alpacacore::vendor::gemini::seams_for_testing(foreign), std::bad_cast);
}
