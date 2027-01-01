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

#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/device_location_store.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/gemini/gemini_flatpanel_driver.h>
#include <alpacacore/vendor/gemini/gemini_flatpanel_protocol_wrapper.h>
#include <alpacacore/version.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <termios.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <filesystem>
#include <functional>
#include <future>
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
#include <vector>

#include "catch2_compat.h"
#include "connect_hold_gate.h"
#include "device_location_test_dir.h"
#include "driver_rig.h"
#include "fake_gemini_flatpanel.h"
#include "fake_gemini_flatpanel_lite.h"
#include "fake_pty_write.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"
#include "foreign_driver_stubs.h"
#include "getter_stall_probe.h"

namespace {

using alpacacore::test::alpaca_error_message;
using alpacacore::test::require_alpaca_error;
namespace gemini = alpacacore::vendor::gemini;

// More than the wrapper's 32-byte reply cap, with no '#': the exchange throws at once.
const std::string kOverflowReply(40, 'x');

std::pair<int, std::string> error_of(const std::function<void()>& fn) {
    try {
        fn();
    } catch (const alpacacore::AlpacaException& e) {
        return {e.error_code(), e.what()};
    }
    return {0, ""};
}

gemini::FlatPanelConnectionConfig panel_config(const std::string& port, gemini::FlatPanelModel model) {
    gemini::FlatPanelConnectionConfig config;
    config.serial_port = port;
    config.model = model;
    return config;
}

// Restores the real scan when a case ends, however it ends.
struct PanelScanReset {
    ~PanelScanReset() { gemini::set_gemini_flatpanel_scan_hooks_for_testing({}); }
};

}  // namespace

// Guards the PR #143 auto-detect fix: probe_port() must require the "*H"
// reply prefix instead of accepting any well-formed '#'-terminated reply, or
// it can misidentify the Gemini focuser's port as the flat panel when both
// devices are plugged in (both enumerate under the same CH340/CH341/
// USB_Serial/1a86 by-id patterns).
TEST_CASE("Gemini Flat Panel - handshake reply discrimination", "[gemini][flatpanel][unit]") {
    using alpacacore::vendor::gemini::is_flatpanel_handshake_reply;

    SECTION("accepts the confirmed real-hardware reply") {
        REQUIRE(is_flatpanel_handshake_reply("*HGeminiFlatPanelLite#") == true);
    }
    SECTION("accepts a bare *H prefix (future firmware/model string)") {
        REQUIRE(is_flatpanel_handshake_reply("*H#") == true);
        CHECK(is_flatpanel_handshake_reply("*H"));
    }
    SECTION("rejects a well-formed but wrong-letter reply (e.g. this driver's own >V#/>S#)") {
        REQUIRE(is_flatpanel_handshake_reply("*V206#") == false);
        REQUIRE(is_flatpanel_handshake_reply("*S011#") == false);
    }
    SECTION(
        "rejects a plausible non-flat-panel '#'-terminated reply, e.g. from the Gemini "
        "focuser's MyFocuserPro2 firmware answering an unrelated query on a shared-looking port") {
        REQUIRE(is_flatpanel_handshake_reply(":FD0000500#") == false);
    }
    SECTION("rejects short/empty responses") {
        REQUIRE(is_flatpanel_handshake_reply("") == false);
        REQUIRE(is_flatpanel_handshake_reply("*") == false);
        REQUIRE(is_flatpanel_handshake_reply("H") == false);
    }
    SECTION("requires the '*' before 'H', not just an 'H' anywhere") {
        REQUIRE(is_flatpanel_handshake_reply("H*#") == false);
    }
}

TEST_CASE("Gemini Flat Panel Driver - Defaults", "[gemini][flatpanel][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, "/dev/ttyUSB0");

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::CoverCalibrator);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "Gemini Astro Flat Panel Cover Lite");
    // MaxBrightness is a property: disconnected it refuses (issue #1478), the value is read connected.
    require_alpaca_error([&]() { (void)driver->get_max_brightness(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Gemini Flat Panel Driver - Device metadata", "[gemini][flatpanel][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(3, "/dev/ttyUSB0");

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "Gemini Astro Flat Panel Cover Lite Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore Gemini Flat Panel Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 2);
    CHECK(driver->get_unique_id() == "GEMINI_FLATPANEL_3");
}

TEST_CASE("Gemini Flat Panel Driver - Firmware unavailable when disconnected", "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel panel;
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, panel.slave_path(), 9600);
    REQUIRE(driver->get_device_firmware() == std::nullopt);

    // Firmware is read from the panel at connect, so it is only known while
    // connected. Disconnected, the web UI shows no firmware row: the cached
    // string from the last connect must be gone.
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_device_firmware() == std::optional<std::string>("107"));

    driver->set_connected(false);
    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_device_firmware() == std::nullopt);
}

TEST_CASE("Gemini Flat Panel Driver - Not connected throws", "[gemini][flatpanel][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, "/dev/ttyUSB0");

    // Every property/method that needs a live link must throw NotConnected
    // (0x407) so ConformU sees the correct Alpaca error number.
    require_alpaca_error([&]() { driver->get_brightness(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_max_brightness(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_calibrator_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_calibrator_changing(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_cover_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_cover_moving(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->calibrator_off(); }, alpacacore::AlpacaError::NotConnected);
    // A valid-brightness CalibratorOn passes range validation, then trips on the
    // connection check.
    require_alpaca_error([&]() { driver->calibrator_on(128); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Gemini Flat Panel Driver - Unsupported actions", "[gemini][flatpanel][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, "/dev/ttyUSB0");

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);

    require_alpaca_error([&]() { driver->action("noop", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("Gemini Flat Panel Driver - No motorized cover, disconnected answers NotConnected",
          "[gemini][flatpanel][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, "/dev/ttyUSB0");

    // This model is light-only, but CoverState only reports NotPresent after a
    // connect, so OpenCover/CloseCover/HaltCover check the connection first
    // (issue #1919) and answer NotConnected while disconnected.
    require_alpaca_error([&]() { driver->open_cover(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->close_cover(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->halt_cover(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Gemini Flat Panel Driver - No motorized cover, connected answers MethodNotImplemented",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel panel;
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, panel.slave_path(), 9600);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // Connected, the cover is a structurally absent capability: CoverState is
    // NotPresent and the cover methods throw MethodNotImplemented.
    CHECK(driver->get_cover_state() == alpacacore::CoverState::NotPresent);
    require_alpaca_error([&]() { driver->open_cover(); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->close_cover(); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->halt_cover(); }, alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("Gemini Flat Panel Driver - Value range validation", "[gemini][flatpanel][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, "/dev/ttyUSB0");

    // Out-of-range brightness must throw InvalidValue (0x401), not normalize.
    require_alpaca_error([&]() { driver->calibrator_on(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->calibrator_on(256); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->calibrator_on(1000); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_brightness(-5); }, alpacacore::AlpacaError::InvalidValue);

    // In-range boundary values are accepted by validation, then hit NotConnected.
    require_alpaca_error([&]() { driver->calibrator_on(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->calibrator_on(255); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Gemini Flat Panel Driver - State machine", "[gemini][flatpanel][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, "/dev/ttyUSB0");

    // Not connecting and not connected at rest.
    REQUIRE(driver->get_connecting() == false);
    REQUIRE(driver->get_connected() == false);

    // Platform 7 DeviceState: while disconnected the operational getters throw
    // and are omitted, and TimeStamp itself is withheld too, leaving the
    // ASCOM-required empty list. The non-compliant "Connected"
    // entry must never appear.
    const auto state = driver->get_device_state();
    bool has_timestamp = false;
    for (const auto& entry : state) {
        REQUIRE(entry.name != "Connected");
        REQUIRE(entry.name != "CoverState");
        REQUIRE(entry.name != "CalibratorState");
        if (entry.name == "TimeStamp") {
            has_timestamp = true;
        }
    }
    REQUIRE_FALSE(has_timestamp);
}

TEST_CASE("Gemini Flat Panel Driver - Create by index for auto-detect", "[gemini][flatpanel][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_by_index(1, 0);

    REQUIRE(driver->get_device_number() == 1);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_unique_id() == "GEMINI_FLATPANEL_1");
}

// ---------------------------------------------------------------------------
// Operation slots (the Rev2/Pro driver class): the cover and calibrator
// background bodies run in util::AsyncOperation slots over the pty-backed
// fake Pro panel (fake_gemini_flatpanel.h).
// ---------------------------------------------------------------------------

namespace {

using alpacacore::CalibratorState;
using alpacacore::CoverState;
using alpacacore::test::FakeGeminiFlatPanel;
using std::chrono::milliseconds;

std::unique_ptr<alpacacore::CoverCalibratorDriver> connect_slot_pro(const FakeGeminiFlatPanel& panel) {
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_pro(0, panel.slave_path(), 9600);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    return driver;
}

template <typename Pred>
bool slot_wait_until(Pred pred, milliseconds limit) {
    const auto deadline = std::chrono::steady_clock::now() + limit;
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(milliseconds(5));
    }
    return pred();
}

// A reply the wrapper rejects at once: longer than its 32-character limit
// and never terminated.
const std::string kOverlongReply(40, 'X');

}  // namespace

TEST_CASE("Gemini Flat Panel Slots - calibrator commands queued behind a cover move return at once and run in order",
          "[gemini][flatpanel][unit][fake]") {
    FakeGeminiFlatPanel panel;
    panel.set_reply_delay(">O#", milliseconds(1500));  // a long "mechanical" open holds the port
    auto driver = connect_slot_pro(panel);

    const auto t_cover = std::chrono::steady_clock::now();
    driver->open_cover();
    CHECK(std::chrono::steady_clock::now() - t_cover < milliseconds(150));
    REQUIRE(slot_wait_until([&] { return panel.count(">O#") == 1; }, milliseconds(1000)));

    // More commands than the slot keeps replaced bodies (3): none may block
    // the caller for the slot's stale-reap wait or throw.
    for (int level = 10; level <= 70; level += 10) {
        const auto t0 = std::chrono::steady_clock::now();
        REQUIRE_NOTHROW(driver->calibrator_on(level));
        CHECK(std::chrono::steady_clock::now() - t0 < milliseconds(150));
    }
    CHECK(driver->get_calibrator_changing());
    CHECK(driver->get_calibrator_state() == CalibratorState::NotReady);

    REQUIRE(slot_wait_until([&] { return !driver->get_calibrator_changing(); }, milliseconds(6000)));
    CHECK(driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(driver->get_brightness() == 70);
    CHECK(panel.brightness() == 70);

    // Every queued pair reached the wire, after the cover command, in
    // submission order.
    int previous = panel.index_of(">O#");
    for (int level = 10; level <= 70; level += 10) {
        const int at = panel.index_of(">B" + std::to_string(level) + "#");
        REQUIRE(at > previous);
        previous = at;
    }
    CHECK(panel.count(">L#") == 7);
}

TEST_CASE("Gemini Flat Panel Slots - a cover body that fails reports Error until the next cover command",
          "[gemini][flatpanel][unit][fake]") {
    std::atomic<int> failed_commands{0};
    using Level = alpacacore::logging::LogLevel;
    alpacacore::test::CaseLogSink sink(Level::Warn, [&](Level level, std::string_view message) {
        if (level == Level::Warn && message.starts_with("Flat panel v2 cover command failed: ")) {
            ++failed_commands;
        }
    });
    FakeGeminiFlatPanel panel;
    panel.set_reply_override(">O#", "*?#");  // the firmware refuses the open
    auto driver = connect_slot_pro(panel);

    driver->open_cover();
    REQUIRE(slot_wait_until([&] { return driver->get_cover_state() != CoverState::Moving; }, milliseconds(3000)));
    CHECK(failed_commands.load() == 1);
    CHECK(alpaca_error_message([&] { (void)driver->get_cover_moving(); }, alpacacore::AlpacaError::DriverException)
              .starts_with("Gemini flat panel cover move failed: "));
    // Never a live >S# read in between: Error from the moment the body ends.
    for (int i = 0; i < 3; ++i) {
        CHECK(driver->get_cover_state() == CoverState::Error);
        std::this_thread::sleep_for(milliseconds(20));
    }
    // The TTL cache window does not heal it.
    std::this_thread::sleep_for(milliseconds(1100));
    CHECK(driver->get_cover_state() == CoverState::Error);

    // The next start of the family clears it; a command that succeeds leaves
    // the live state.
    driver->close_cover();
    REQUIRE(
        slot_wait_until([&] { return panel.count(">C#") == 1 && !driver->get_cover_moving(); }, milliseconds(3000)));
    CHECK(driver->get_cover_state() == CoverState::Closed);
}

TEST_CASE("Gemini Flat Panel Slots - a reconnect clears a failed cover move", "[gemini][flatpanel][unit][fake]") {
    FakeGeminiFlatPanel panel;
    panel.set_reply_override(">O#", "*?#");  // the firmware refuses the open
    auto driver = connect_slot_pro(panel);
    driver->open_cover();
    REQUIRE(slot_wait_until([&] { return driver->get_cover_state() == CoverState::Error; }, milliseconds(3000)));
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(driver->get_cover_state() != CoverState::Error);
    CHECK_FALSE(driver->get_cover_moving());
}

// A cover command whose reply never arrives is not a failed move: the cover may have travelled (issue #2181).
struct ShortCoverTimeout {
    ShortCoverTimeout() {
        alpacacore::vendor::gemini::set_gemini_flatpanel_cover_timeout_for_testing(milliseconds(150));
    }
    ~ShortCoverTimeout() { alpacacore::vendor::gemini::set_gemini_flatpanel_cover_timeout_for_testing({}); }
};

// Wait out the 150 ms cover timeout without reading CoverState (a read would fill the status cache).
void wait_for_missing_reply(const FakeGeminiFlatPanel& panel) {
    REQUIRE(slot_wait_until([&] { return panel.count(">O#") == 1; }, milliseconds(3000)));
    std::this_thread::sleep_for(milliseconds(350));
}

// The first CoverState read once the body is done, with no settle sleep before it.
CoverState first_settled_cover_state(alpacacore::CoverCalibratorDriver& driver) {
    CoverState state = CoverState::Moving;
    REQUIRE(slot_wait_until(
        [&] {
            state = driver.get_cover_state();
            return state != CoverState::Moving;
        },
        milliseconds(3000)));
    return state;
}

TEST_CASE("Gemini Flat Panel Slots - a cover reply that never arrives reports the live CoverState, not Error",
          "[gemini][flatpanel][unit][fake]") {
    ShortCoverTimeout short_timeout;
    FakeGeminiFlatPanel panel;
    panel.set_reply_delay(">O#", milliseconds(400));  // the cover moves, the ack comes after the read timeout
    auto driver = connect_slot_pro(panel);

    driver->open_cover();
    // The late "*O405#" lands while this first >S# is in flight; the wrapper drops it and reads the status reply.
    CHECK(first_settled_cover_state(*driver) == CoverState::Open);
    CHECK(driver->get_connected());  // a missing reply is not a link loss (decision 0009)
}

TEST_CASE("Gemini Flat Panel Slots - a close whose reply never arrives reports Closed",
          "[gemini][flatpanel][unit][fake]") {
    ShortCoverTimeout short_timeout;
    FakeGeminiFlatPanel panel;
    auto driver = connect_slot_pro(panel);
    driver->open_cover();
    REQUIRE(slot_wait_until([&] { return panel.cover() == 2 && !driver->get_cover_moving(); }, milliseconds(3000)));

    panel.set_silent(">C#");
    driver->close_cover();
    CHECK(first_settled_cover_state(*driver) == CoverState::Closed);
}

TEST_CASE("Gemini Flat Panel Slots - after a missing cover reply a TimedOut status is Error",
          "[gemini][flatpanel][unit][fake]") {
    ShortCoverTimeout short_timeout;
    FakeGeminiFlatPanel panel;
    panel.set_silent(">O#");
    auto driver = connect_slot_pro(panel);

    driver->open_cover();
    panel.set_reply_override(">S#", "*S0M0L3C0D76C405O#");  // the panel reports TimedOut
    CHECK(first_settled_cover_state(*driver) == CoverState::Error);
    CHECK(alpaca_error_message([&] { (void)driver->get_cover_moving(); }, alpacacore::AlpacaError::DriverException) ==
          "Gemini flat panel cover move failed: the panel reports that the cover timed out");
}

TEST_CASE("Gemini Flat Panel Slots - a late cover ack after a silent open does not disturb the next replies",
          "[gemini][flatpanel][unit][fake]") {
    ShortCoverTimeout short_timeout;
    FakeGeminiFlatPanel panel;
    panel.set_silent(">O#");
    auto driver = connect_slot_pro(panel);

    driver->open_cover();
    REQUIRE(slot_wait_until([&] { return !driver->get_cover_moving(); }, milliseconds(3000)));
    panel.push_unsolicited("*O405#");
    CHECK(driver->get_cover_state() == CoverState::Open);
    driver->calibrator_on(10);
    REQUIRE(
        slot_wait_until([&] { return driver->get_calibrator_state() == CalibratorState::Ready; }, milliseconds(3000)));
    CHECK(panel.light_on());
}

TEST_CASE("Gemini Flat Panel Slots - after a missing cover reply a failed status read is Error until the next start",
          "[gemini][flatpanel][unit][fake]") {
    ShortCoverTimeout short_timeout;
    FakeGeminiFlatPanel panel;
    panel.set_silent(">O#");
    auto driver = connect_slot_pro(panel);

    driver->open_cover();
    wait_for_missing_reply(panel);
    panel.set_reply_override(">S#", "*Z#");  // unparsable status
    CHECK(driver->get_cover_state() == CoverState::Error);
    require_alpaca_error([&] { (void)driver->get_cover_moving(); }, alpacacore::AlpacaError::DriverException);

    // The next start clears the record: the same bad status read is Unknown again.
    driver->close_cover();
    REQUIRE(slot_wait_until([&] { return panel.count(">C#") == 1 && driver->get_cover_state() != CoverState::Moving; },
                            milliseconds(3000)));
    CHECK(driver->get_cover_state() == CoverState::Unknown);
    // A cover that cannot be read back is not known to be still.
    CHECK(alpaca_error_message([&] { (void)driver->get_cover_moving(); }, alpacacore::AlpacaError::DriverException)
              .starts_with("Gemini flat panel cover status read failed: "));
}

TEST_CASE("Gemini Flat Panel Slots - a reconnect clears the missing cover reply record",
          "[gemini][flatpanel][unit][fake]") {
    ShortCoverTimeout short_timeout;
    FakeGeminiFlatPanel panel;
    panel.set_silent(">O#");
    auto driver = connect_slot_pro(panel);

    driver->open_cover();
    wait_for_missing_reply(panel);
    driver->set_connected(false);
    panel.set_reply_override(">S#", "*Z#");  // unparsable status; the connect seed read fails too, so nothing is cached
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_cover_state() == CoverState::Unknown);
}

TEST_CASE("Gemini Flat Panel Slots - a calibrator body that fails reports Error until the next calibrator command",
          "[gemini][flatpanel][unit][fake]") {
    std::atomic<int> failed_commands{0};
    using Level = alpacacore::logging::LogLevel;
    alpacacore::test::CaseLogSink sink(Level::Warn, [&](Level level, std::string_view message) {
        if (level == Level::Warn && message.starts_with("Flat panel v2 calibrator command failed: ")) {
            ++failed_commands;
        }
    });
    FakeGeminiFlatPanel panel;
    panel.set_reply_delay(">O#", milliseconds(300));
    panel.set_reply_override(">L#", kOverlongReply);
    auto driver = connect_slot_pro(panel);

    driver->open_cover();
    REQUIRE(slot_wait_until([&] { return panel.count(">O#") == 1; }, milliseconds(1000)));
    driver->calibrator_on(80);  // background path: the cover holds the port
    REQUIRE(slot_wait_until([&] { return driver->get_calibrator_state() != CalibratorState::NotReady; },
                            milliseconds(3000)));
    CHECK(driver->get_calibrator_state() == CalibratorState::Error);
    CHECK(
        alpaca_error_message([&] { (void)driver->get_calibrator_changing(); }, alpacacore::AlpacaError::DriverException)
            .starts_with("Gemini flat panel calibrator command failed: "));
    CHECK(failed_commands.load() == 1);
    CHECK(driver->get_brightness() == 0);  // the failed command was not committed

    SECTION("the next successful command clears the failure") {
        REQUIRE(slot_wait_until([&] { return !driver->get_cover_moving(); }, milliseconds(3000)));
        panel.set_reply_override(">L#", "");
        driver->calibrator_on(50);
        CHECK(driver->get_calibrator_state() == CalibratorState::Ready);
        CHECK_FALSE(driver->get_calibrator_changing());
        CHECK(driver->get_brightness() == 50);
    }
    SECTION("reconnect clears the failure before reporting the panel's state") {
        driver->set_connected(false);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        // The fake applies the light side effect even when its acknowledgement overflows.
        CHECK(driver->get_calibrator_state() == CalibratorState::Ready);
    }
    SECTION("after a disconnect the kept failure is NotConnected") {
        driver->set_connected(false);
        require_alpaca_error([&] { (void)driver->get_calibrator_state(); }, alpacacore::AlpacaError::NotConnected);
        require_alpaca_error([&] { (void)driver->get_calibrator_changing(); }, alpacacore::AlpacaError::NotConnected);
    }
}

TEST_CASE("Gemini Flat Panel Slots - disconnect drops queued commands, joins, and a reconnect starts clean",
          "[gemini][flatpanel][unit][fake]") {
    FakeGeminiFlatPanel panel;
    panel.set_reply_delay(">O#", milliseconds(700));
    auto driver = connect_slot_pro(panel);

    driver->open_cover();
    REQUIRE(slot_wait_until([&] { return panel.count(">O#") == 1; }, milliseconds(1000)));
    driver->calibrator_on(30);
    driver->calibrator_on(40);
    driver->calibrator_on(50);
    REQUIRE(driver->get_calibrator_changing());

    driver->set_connected(false);  // joins the cover body and drops the queued light commands
    CHECK_FALSE(driver->get_connected());
    // The first command may already be committed to the port when the
    // disconnect lands (its transaction then finishes); the other two never go out.
    CHECK(panel.count(">L#") <= 1);

    driver->set_connected(true);
    CHECK_FALSE(driver->get_calibrator_changing());
    CHECK(driver->get_calibrator_state() == (panel.light_on() ? CalibratorState::Ready : CalibratorState::Off));
    CHECK_FALSE(driver->get_cover_moving());
    alpacacore::test::ConnectHoldGate gate;
    panel.set_reply_delay(">C#", milliseconds(300));
    driver->close_cover();
    REQUIRE(gate.wait_entered(milliseconds(2000)));
    driver->calibrator_on(25);
    gate.release();
    REQUIRE(slot_wait_until([&] { return !driver->get_calibrator_changing(); }, milliseconds(3000)));
    CHECK(driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(panel.brightness() == 25);
    CHECK(panel.count(">C#") == 1);
    CHECK(panel.count(">B40#") == 0);
    CHECK(panel.count(">B50#") == 0);
}

TEST_CASE("Gemini Flat Panel Slots - disconnect cancels a cover body still waiting for a calibrator toggle",
          "[gemini][flatpanel][unit][fake]") {
    FakeGeminiFlatPanel panel;
    panel.set_reply_delay(">B", milliseconds(600));  // slow brightness ack holds the inline toggle
    auto driver = connect_slot_pro(panel);

    std::thread toggler([&] { driver->calibrator_on(200); });
    REQUIRE(slot_wait_until([&] { return panel.count(">L#") == 1; }, milliseconds(1000)));
    driver->open_cover();  // its body waits for the toggle to release the port
    driver->set_connected(false);
    toggler.join();

    CHECK_FALSE(driver->get_connected());
    CHECK(panel.count(">O#") == 0);  // cancelled before it reached the wire
    driver->set_connected(true);
    CHECK_FALSE(driver->get_cover_moving());
}

TEST_CASE("Gemini Flat Panel Slots - the idle CoverState cache ages on the injected clock",
          "[gemini][flatpanel][unit][fake]") {
    FakeGeminiFlatPanel panel;
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_pro(0, panel.slave_path(), 9600, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    const int seeded = panel.count(">S#");
    REQUIRE(seeded >= 1);
    std::this_thread::sleep_for(milliseconds(1100));  // real time passing changes nothing
    CHECK(driver->get_cover_state() == CoverState::Closed);
    CHECK(panel.count(">S#") == seeded);

    clock.advance(milliseconds(1100));
    CHECK(driver->get_cover_state() == CoverState::Closed);
    CHECK(panel.count(">S#") == seeded + 1);
}

// ---------------------------------------------------------------------------
// Lite (v1) class: Brightness / CalibratorState are published state and must
// not wait for a CalibratorOn / CalibratorOff serial exchange (decision 0016).
// ---------------------------------------------------------------------------

namespace {

std::unique_ptr<alpacacore::CoverCalibratorDriver> connect_lite(const FakeGeminiFlatPanel& panel) {
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, panel.slave_path(), 9600);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    return driver;
}

}  // namespace

TEST_CASE("Gemini Flat Panel Lite - Brightness and CalibratorState do not wait for a calibrator command",
          "[gemini][flatpanel][unit][fake]") {
    FakeGeminiFlatPanel panel;
    auto driver = connect_lite(panel);

    SECTION("CalibratorOn in flight") {
        panel.set_reply_delay(">L#", milliseconds(300));
        std::jthread caller([&] { driver->calibrator_on(40); });
        REQUIRE(slot_wait_until([&] { return panel.count(">L#") == 1; }, milliseconds(1000)));

        CHECK(alpacacore::test::answers_while_held(
            [&] {
                (void)driver->get_brightness();
                (void)driver->get_calibrator_state();
            },
            milliseconds(300)));
        caller.join();
        CHECK(driver->get_brightness() == 40);
        CHECK(driver->get_calibrator_state() == CalibratorState::Ready);
    }

    SECTION("CalibratorOff in flight") {
        driver->calibrator_on(40);
        panel.set_reply_delay(">D#", milliseconds(300));
        std::jthread caller([&] { driver->calibrator_off(); });
        REQUIRE(slot_wait_until([&] { return panel.count(">D#") == 1; }, milliseconds(1000)));

        CHECK(alpacacore::test::answers_while_held(
            [&] {
                (void)driver->get_brightness();
                (void)driver->get_calibrator_state();
            },
            milliseconds(300)));
        caller.join();
        CHECK(driver->get_brightness() == 0);
        CHECK(driver->get_calibrator_state() == CalibratorState::Off);
    }
}

TEST_CASE("Gemini Flat Panel Lite - a failed calibrator command restores the published state",
          "[gemini][flatpanel][unit][fake]") {
    FakeGeminiFlatPanel panel;
    auto driver = connect_lite(panel);
    driver->calibrator_on(40);

    panel.set_reply_override(">B", kOverlongReply);
    CHECK_THROWS(driver->calibrator_on(90));
    CHECK(driver->get_brightness() == 40);
    CHECK(driver->get_calibrator_state() == CalibratorState::Ready);
}

TEST_CASE("Gemini Flat Panel Lite - set_connected(false) returns promptly with a command in flight",
          "[gemini][flatpanel][unit][fake]") {
    FakeGeminiFlatPanel panel;
    auto driver = connect_lite(panel);
    panel.set_reply_delay(">L#", milliseconds(300));
    std::jthread caller([&] {
        try {
            driver->calibrator_on(40);
        } catch (const std::exception&) {
        }
    });
    REQUIRE(slot_wait_until([&] { return panel.count(">L#") == 1; }, milliseconds(1000)));

    const auto t0 = std::chrono::steady_clock::now();
    driver->set_connected(false);
    CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(5));
    CHECK_FALSE(driver->get_connected());
    caller.join();
}

TEST_CASE("Gemini Flat Panel Lite - a command finishing during a disconnect does not republish its state",
          "[gemini][flatpanel][unit][fake]") {
    FakeGeminiFlatPanel panel;
    auto driver = connect_lite(panel);
    panel.set_reply_delay(">L#", milliseconds(300));
    std::jthread caller([&] { driver->calibrator_on(40); });
    REQUIRE(slot_wait_until([&] { return panel.count(">L#") == 1; }, milliseconds(1000)));

    driver->set_connected(false);
    caller.join();

    // A failing seed read leaves the cleared state in place on reconnect.
    panel.set_reply_override(">S", kOverlongReply);
    driver->set_connected(true);
    CHECK(driver->get_brightness() == 0);
    CHECK(driver->get_calibrator_state() == CalibratorState::Off);
}

TEST_CASE("Gemini Flat Panel Driver - connected, MaxBrightness is 255 and Brightness is 0 while the light is off",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel panel;
    // The panel remembers a level while its light is off; ICoverCalibratorV2 wants Brightness 0 then (issue #1478).
    panel.set_reply_override(">J#", "*J128#");
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, panel.slave_path(), 9600);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    CHECK(driver->get_max_brightness() == 255);
    REQUIRE(driver->get_calibrator_state() == alpacacore::CalibratorState::Off);
    CHECK(driver->get_brightness() == 0);
}

// A device that drops off the bus between the command and its reply: the wrapper reports the hangup and the
// errno at once, not a read timeout after serial_timeout_s.
// Falsified by: gemini_flatpanel_protocol_wrapper.cpp:842 read_response() sending ReadOutcome::LinkDead to the timeout
// branch (the message reads "Read timeout" and the call takes the full serial_timeout_s).
TEST_CASE("Gemini flat panel protocol wrapper - a hangup before the reply throws serial link lost with the errno",
          "[gemini][flatpanel][unit][link-dead]") {
    FakeGeminiFlatPanel panel;
    alpacacore::vendor::gemini::GeminiFlatPanelProtocolWrapper wrapper;
    alpacacore::vendor::gemini::FlatPanelConnectionConfig config;
    config.serial_port = panel.slave_path();
    wrapper.connect(config);
    panel.set_reply_delay(">S#",
                          std::chrono::milliseconds(300));  // the panel sits on the >S# reply while the cable is pulled
    const int asked = panel.count(">S#");
    std::thread pull([&] {
        static_cast<void>(alpacacore::test::wait_until([&] { return panel.count(">S#") > asked; }));
        panel.unplug();
    });
    const auto start = std::chrono::steady_clock::now();
    std::string what;
    try {
        wrapper.get_light_on();
        FAIL("a hung-up port must not return a value");
    } catch (const alpacacore::AlpacaException& ex) {
        what = ex.what();
    }
    pull.join();
    CHECK(what == "Serial link lost (errno 5)");
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(2));
    try {
        wrapper.disconnect();
    } catch (...) {
    }
}

// ---------------------------------------------------------------------------
// Decision 0009 rule 2 (issue #1723): a pulled adapter loses the link at once.
// Connected reads false, every member throws NotConnected, DeviceState is
// empty, the port is released, and only a client Connect reopens it.
// ---------------------------------------------------------------------------

namespace {

using alpacacore::test::ReplugPort;

constexpr int kNotConnected = static_cast<int>(alpacacore::AlpacaError::NotConnected);

// The members a lost link refuses, Lite and Rev2/Pro alike.
void require_lost(alpacacore::CoverCalibratorDriver& driver, const std::string& old_pts) {
    CHECK_FALSE(driver.get_connected());
    CHECK(driver.get_device_state().empty());
    require_alpaca_error([&] { (void)driver.get_brightness(); }, kNotConnected);
    require_alpaca_error([&] { (void)driver.get_calibrator_state(); }, kNotConnected);
    require_alpaca_error([&] { (void)driver.get_cover_state(); }, kNotConnected);
    require_alpaca_error([&] { driver.calibrator_on(10); }, kNotConnected);
    require_alpaca_error([&] { driver.calibrator_off(); }, kNotConnected);
    // The wrapper released the port: no claim is left on the dead node. Connected reads the link's lock-free lost()
    // latch, which the read sets before the thread that met the hangup (a cover body, for one) closes the port, so
    // wait for the release (#2402).
    CHECK(slot_wait_until([&] { return !alpacacore::util::is_serial_port_in_use(old_pts); }, milliseconds(1000)));
}

}  // namespace

TEST_CASE("Gemini Flat Panel Lite - a cable pulled during a command loses the link at once and Connect reopens",
          "[gemini][flatpanel][unit][fake][link-lost]") {
    FakeGeminiFlatPanel panel;
    FakeGeminiFlatPanel replugged;
    ReplugPort port(panel);
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, port.path.string(), 9600);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string old_pts = panel.slave_path();
    REQUIRE(alpacacore::util::is_serial_port_in_use(old_pts));

    panel.set_reply_delay(">L#", milliseconds(300));  // the panel sits on the >L# reply while the cable is pulled
    std::atomic<int> code{0};
    std::jthread caller([&] { code.store(alpacacore::test::worker_code_of([&] { driver->calibrator_on(40); })); });
    REQUIRE(slot_wait_until([&] { return panel.count(">L#") == 1; }, milliseconds(1000)));
    const auto pulled = std::chrono::steady_clock::now();
    panel.unplug();
    // Real time: the wait is for the driver's read to see the hangup on the wire.
    REQUIRE(slot_wait_until([&] { return !driver->get_connected(); }, milliseconds(5000)));
    CHECK(std::chrono::steady_clock::now() - pulled < std::chrono::seconds(5));  // one exchange timeout
    caller.join();
    CHECK(code.load() == kNotConnected);
    require_lost(*driver, old_pts);
    // Decision 0009 rule 5: the loss reason is kept while the link stays lost.
    CHECK(driver->get_link_fault().find("Serial link lost") != std::string::npos);
    require_alpaca_error([&] { driver->calibrator_on(40); }, kNotConnected);
    CHECK(driver->get_link_fault().find("Serial link lost") != std::string::npos);

    // Nothing reopens it on its own; a client Connect over the lost link does.
    require_alpaca_error([&] { driver->set_connected(true); }, kNotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_firmware() == std::nullopt);
    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->calibrator_on(30);
    CHECK(driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(replugged.count(">L#") == 1);
    REQUIRE_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("Gemini Flat Panel Lite - a write to a pulled adapter loses the link at once",
          "[gemini][flatpanel][unit][fake][link-lost]") {
    FakeGeminiFlatPanel panel;
    ReplugPort port(panel);
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, port.path.string(), 9600);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string old_pts = panel.slave_path();

    panel.unplug();  // idle: the next command's node check finds the pull before any write
    require_alpaca_error([&] { driver->calibrator_on(40); }, kNotConnected);
    require_lost(*driver, old_pts);
    CHECK(driver->get_link_fault().find("Serial link lost") != std::string::npos);
    REQUIRE_NOTHROW(driver->set_connected(false));
    CHECK(driver->get_link_fault().empty());  // a Disconnect clears the reason
}

// Falsified by: gemini_flatpanel_protocol_wrapper.cpp link_alive() returning !link_.lost() without
// link_.note_unplugged() (an idle panel keeps Connected true until the next command, issue #3481)
TEST_CASE("Gemini Flat Panel Lite - an idle pull reads Connected false before any command",
          "[gemini][flatpanel][unit][fake][link-lost][issue3481]") {
    FakeGeminiFlatPanel panel;
    FakeGeminiFlatPanel replugged;
    ReplugPort port(panel);
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, port.path.string(), 9600);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string old_pts = panel.slave_path();

    panel.unplug();  // nothing is on the wire: only the node goes
    // The kernel removes the node once the fake's last hold on the pty master is gone: wait for that, not for I/O.
    REQUIRE(slot_wait_until([&] { return !driver->get_connected(); }, milliseconds(2000)));
    require_lost(*driver, old_pts);
    CHECK(driver->get_link_fault() == alpacacore::util::serial_link_unplugged_text());

    // Only a client Connect reopens it, with no Disconnect first.
    port.replug(replugged);
    CHECK_FALSE(driver->get_connected());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// Falsified by: gemini_flatpanel_protocol_wrapper.cpp link_alive() returning !link_.lost() without
// link_.note_unplugged() (the Pro/v2 driver's Connected and members, issue #3481)
TEST_CASE("Gemini Flat Panel Slots - an idle pull reads Connected false before any command",
          "[gemini][flatpanel][unit][fake][link-lost][issue3481]") {
    alpacacore::test::FakeTaskClock clock;  // before the driver, which waits on it
    FakeGeminiFlatPanel panel;
    FakeGeminiFlatPanel replugged;
    ReplugPort port(panel);
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_pro(0, port.path.string(), 9600, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string old_pts = panel.slave_path();

    panel.unplug();
    REQUIRE(slot_wait_until([&] { return !driver->get_connected(); }, milliseconds(2000)));
    require_lost(*driver, old_pts);
    require_alpaca_error([&] { driver->open_cover(); }, kNotConnected);
    require_alpaca_error([&] { driver->halt_cover(); }, kNotConnected);
    CHECK(driver->get_link_fault() == alpacacore::util::serial_link_unplugged_text());

    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_cover_state() == CoverState::Closed);
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// Falsified by: gemini_flatpanel_protocol_wrapper.cpp lose_unplugged_link() catching only std::exception (the sink's
// int escapes the noexcept handler and terminates the run)
TEST_CASE("Gemini Flat Panel Lite - an idle pull whose loss log throws still reads lost and frees the port",
          "[gemini][flatpanel][unit][fake][link-lost][issue3481]") {
    FakeGeminiFlatPanel panel;
    FakeGeminiFlatPanel replugged;
    ReplugPort port(panel);
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, port.path.string(), 9600);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string old_pts = panel.slave_path();

    {
        // The getter that latches the loss logs it: that log throws a non-std exception inside the no-throw handler,
        // before the handler releases the port.
        const alpacacore::test::ThrowingLogSink sink(alpacacore::test::ThrowingLogSink::Kind::NonStd);
        panel.unplug();
        REQUIRE(slot_wait_until([&] { return !driver->get_connected(); }, milliseconds(2000)));
        CHECK(sink.thrown() == 1);
        for (const auto& message : sink.messages()) {
            CHECK(message.find("link lost") == std::string::npos);  // the loss log was the one that threw
        }
        // The handler left the port held; the next getter that finds the I/O lock free releases it.
        require_lost(*driver, old_pts);
        CHECK(driver->get_link_fault() == alpacacore::util::serial_link_unplugged_text());
    }

    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// Falsified by: gemini_flatpanel_protocol_wrapper.cpp lose_unplugged_link() taking mutex_ with a blocking lock instead
// of std::try_to_lock (the getter waits on the held exchange, and releases the port itself)
TEST_CASE("Gemini Flat Panel Lite - a pull a getter finds during an exchange leaves the port to that exchange",
          "[gemini][flatpanel][unit][fake][link-lost][issue3481]") {
    FakeGeminiFlatPanel panel;
    FakeGeminiFlatPanel replugged;
    ReplugPort port(panel);
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, port.path.string(), 9600);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string old_pts = panel.slave_path();

    // The exchange's command log runs with the wrapper's I/O lock held and before any byte goes out: hold it there.
    alpacacore::test::Latch exchange;
    std::atomic<bool> armed{false};
    std::mutex errors_mutex;
    std::vector<std::string> errors;
    {
        const alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Trace, [&](alpacacore::logging::LogLevel level, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Error) {
                    const std::lock_guard<std::mutex> lock(errors_mutex);
                    errors.emplace_back(message);
                }
                if (message.starts_with("Flat panel command: ") && armed.exchange(false)) {
                    exchange.block();
                }
            });
        armed.store(true);
        std::atomic<int> code{0};
        std::jthread caller([&] { code.store(alpacacore::test::worker_code_of([&] { driver->calibrator_on(10); })); });
        REQUIRE(exchange.wait_entered());

        panel.unplug();
        const auto started = std::chrono::steady_clock::now();
        REQUIRE(slot_wait_until([&] { return !driver->get_connected(); }, milliseconds(2000)));
        CHECK(std::chrono::steady_clock::now() - started < milliseconds(1500));  // never waited on the exchange
        CHECK(alpacacore::util::is_serial_port_in_use(old_pts));                 // the exchange still holds it
        {
            const std::lock_guard<std::mutex> lock(errors_mutex);
            CHECK(std::count_if(errors.begin(), errors.end(), [](const std::string& m) {
                      return m.find("(port released when free)") != std::string::npos;
                  }) == 1);
        }

        exchange.release();
        caller.join();
        CHECK(code.load() == kNotConnected);  // the exchange met the dead port and released it
    }
    require_lost(*driver, old_pts);
    CHECK(driver->get_link_fault() == alpacacore::util::serial_link_unplugged_text());

    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// Issue #3808: a loss already released, and the next check goes to release it again: it is held before it tries the
// I/O lock, while a Disconnect and a Connect to another panel run. Its re-check under the lock finds the new link up.
// Falsified by: gemini_flatpanel_protocol_wrapper.cpp:607 release_lost_port() re-checking `link_.lost()` as true (the
// old loss disconnects the new panel and closes its port)
TEST_CASE("Gemini flat panel wrapper - a lost link released before a reconnect never closes the new panel's port",
          "[gemini][flatpanel][unit][fake][link-lost][issue3808]") {
    FakeGeminiFlatPanel pulled;
    FakeGeminiFlatPanel next;
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    (void)wrapper.connect(panel_config(pulled.slave_path(), gemini::FlatPanelModel::Pro));
    pulled.unplug();
    REQUIRE(alpacacore::test::wait_until([&] { return !wrapper.link_alive(); }, milliseconds(2000)));
    REQUIRE_FALSE(wrapper.is_connected());  // released by that check

    const auto next_config = panel_config(next.slave_path(), gemini::FlatPanelModel::Pro);
    REQUIRE(alpacacore::test::hold_in_link_loss_gap([&] { (void)wrapper.link_alive(); },
                                                    [&] {
                                                        wrapper.disconnect();
                                                        (void)wrapper.connect(next_config);
                                                    }));
    CHECK(alpacacore::util::is_serial_port_in_use(next.slave_path()));
    CHECK(wrapper.is_connected());
    CHECK(wrapper.link_alive());
}

// #3922: Falsified by: gemini_flatpanel_protocol_wrapper.cpp lose_unplugged_link() not re-checking link_.lost() once it
// has tried the I/O lock, so a late unplug handler closes, or stamps, the session that replaced the lost one.
TEST_CASE("Gemini flat panel wrapper - a late unplug handler leaves the session that replaced the lost one alone",
          "[gemini][flatpanel][unit][fake][link-lost]") {
    const bool busy = GENERATE(false, true);  // the new session has a command on the wire, or none
    alpacacore::test::ConnectHoldGate gate;
    FakeGeminiFlatPanel pulled;
    FakeGeminiFlatPanel next;
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    (void)wrapper.connect(panel_config(pulled.slave_path(), gemini::FlatPanelModel::Pro));
    const auto next_config = panel_config(next.slave_path(), gemini::FlatPanelModel::Pro);
    std::jthread exchange;
    pulled.unplug();
    REQUIRE(alpacacore::test::hold_in_link_loss_gap(
        [&] { (void)wrapper.link_alive(); },
        [&] {
            wrapper.disconnect();
            (void)wrapper.connect(next_config);
            if (!busy) return;
            next.set_reply_delay(">J#", milliseconds(1));  // the gate holds the reply
            exchange =
                std::jthread([&] { (void)alpacacore::test::worker_code_of([&] { (void)wrapper.get_brightness(); }); });
            REQUIRE(gate.wait_entered(std::chrono::seconds(4)));
        }));
    gate.release();
    if (exchange.joinable()) exchange.join();
    CHECK(alpacacore::util::is_serial_port_in_use(next.slave_path()));
    CHECK(wrapper.is_connected());
    CHECK(wrapper.link_alive());
    CHECK_FALSE(wrapper.consume_link_lost_at().has_value());
    CHECK(wrapper.get_brightness() == 0);
}

TEST_CASE("Gemini flat panel wrapper - a late unplug handler reports a loss that a command already reported only once",
          "[gemini][flatpanel][unit][fake][link-lost]") {
    std::atomic<int> reports{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Error,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.find("Flat panel link lost on ") != std::string_view::npos)
                                               ++reports;
                                       });
    FakeGeminiFlatPanel panel;
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    (void)wrapper.connect(panel_config(panel.slave_path(), gemini::FlatPanelModel::Pro));
    panel.unplug();
    REQUIRE(alpacacore::test::hold_in_link_loss_gap([&] { (void)wrapper.link_alive(); },
                                                    [&] {
                                                        require_alpaca_error([&] { (void)wrapper.get_brightness(); },
                                                                             alpacacore::AlpacaError::NotConnected);
                                                        CHECK(reports.load() == 1);
                                                    }));
    CHECK(reports.load() == 1);
}

// #3922: Falsified by: gemini_flatpanel_driver.cpp GeminiFlatPanelV2Driver::teardown_locked() keeping the calibrator
// state, so a reconnect whose state read fails serves the last session's.
TEST_CASE("Gemini Flat Panel Slots - a reconnect whose state read fails does not serve the last session's calibrator",
          "[gemini][flatpanel][unit][fake]") {
    FakeGeminiFlatPanel panel;
    auto driver = connect_slot_pro(panel);
    driver->calibrator_on(120);
    REQUIRE(driver->get_calibrator_state() == CalibratorState::Ready);
    driver->set_connected(false);
    panel.set_reply_override(">S", kOverlongReply);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_calibrator_state() == CalibratorState::Off);
    CHECK(driver->get_brightness() == 0);
    driver->set_connected(false);
}

// #3922: Falsified by: gemini_flatpanel_driver.cpp GeminiFlatPanelV2Driver::run_calibrator_command() publishing its
// result while disconnected.
TEST_CASE("Gemini Flat Panel Slots - a command finishing during a disconnect does not republish its state",
          "[gemini][flatpanel][unit][fake]") {
    FakeGeminiFlatPanel panel;
    auto driver = connect_slot_pro(panel);
    alpacacore::test::ConnectHoldGate gate;
    panel.set_reply_delay(">B40#", milliseconds(1));  // the gate holds the reply
    std::jthread caller([&] { driver->calibrator_on(40); });
    REQUIRE(gate.wait_entered(std::chrono::seconds(4)));
    std::jthread disconnecting([&] { driver->set_connected(false); });
    REQUIRE(slot_wait_until([&] { return !driver->get_connected(); }, milliseconds(3000)));
    gate.release();
    caller.join();
    disconnecting.join();

    panel.set_reply_override(">S", kOverlongReply);
    driver->set_connected(true);
    CHECK(driver->get_brightness() == 0);
    CHECK(driver->get_calibrator_state() == CalibratorState::Off);
    driver->set_connected(false);
}

// #3922: Falsified by: gemini_flatpanel_driver.cpp read_cover() not checking cover_in_flight_ again under the status
// read lock, so the read waits behind the whole cover travel.
TEST_CASE("Gemini Flat Panel Slots - a CoverState read overtaken by OpenCover reads Moving at once",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    FakeGeminiFlatPanel panel;
    auto driver = gemini::create_gemini_flatpanel_pro(0, panel.slave_path(), 9600, clock);
    driver->set_connected(true);
    clock.advance(milliseconds(1100));  // the connect's cover reading is no longer fresh
    alpacacore::test::ConnectHoldGate travel;
    panel.set_reply_delay(">O#", milliseconds(1));  // the cover travels until the gate lets it go

    alpacacore::test::Latch reading;
    auto& seams = gemini::flatpanel_motorized_seams_for_testing(*driver);
    seams.cover_read_started.set([&] { reading.block(); });
    std::atomic<bool> returned{false};
    std::atomic<CoverState> state{CoverState::Unknown};
    std::jthread reader([&] {
        state.store(driver->get_cover_state());
        returned.store(true);
    });
    REQUIRE(reading.wait_entered());
    driver->open_cover();
    REQUIRE(travel.wait_entered(std::chrono::seconds(4)));  // the open holds the port
    reading.release();
    CHECK(slot_wait_until([&] { return returned.load(); }, milliseconds(2000)));
    CHECK(panel.cover() == 1);  // still travelling
    travel.release();
    reader.join();
    CHECK(state.load() == CoverState::Moving);
    CHECK(slot_wait_until([&] { return driver->get_cover_state() == CoverState::Open; }, milliseconds(3000)));
    driver->set_connected(false);
}

// #3922: Falsified by: gemini_flatpanel_driver.cpp start_cover_task()'s body sending the cover command without waiting
// for a status read that has already claimed the wire.
TEST_CASE("Gemini Flat Panel Slots - OpenCover lets a cover read already claimed reach the panel first",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    FakeGeminiFlatPanel panel;
    auto driver = gemini::create_gemini_flatpanel_pro(0, panel.slave_path(), 9600, clock);
    driver->set_connected(true);
    clock.advance(milliseconds(1100));  // the connect's cover reading is no longer fresh

    alpacacore::test::Latch claimed;
    gemini::flatpanel_motorized_seams_for_testing(*driver).cover_read_claimed.set([&] { claimed.block(); });
    std::atomic<CoverState> state{CoverState::Unknown};
    std::jthread reader([&] { state.store(driver->get_cover_state()); });
    REQUIRE(claimed.wait_entered());
    const int reads = panel.count(">S#");
    driver->open_cover();  // returns at once
    CHECK(driver->get_cover_state() == CoverState::Moving);
    CHECK_FALSE(slot_wait_until([&] { return panel.count(">O#") > 0; }, milliseconds(200)));
    claimed.release();
    reader.join();
    CHECK(state.load() == CoverState::Closed);  // asked before the move
    CHECK(slot_wait_until([&] { return driver->get_cover_state() == CoverState::Open; }, milliseconds(3000)));
    CHECK(panel.count(">S#") >= reads + 1);
    driver->set_connected(false);
}

// Falsified by: gemini_flatpanel_driver.cpp body_failure() returning e.what() for a link loss too: CoverMoving then
// raises DriverException "cover move failed: Gemini flat panel not connected".
TEST_CASE("Gemini Flat Panel Slots - a cover command that a Disconnect overtakes is not a failed move",
          "[gemini][flatpanel][unit][fake]") {
    const bool open = GENERATE(true, false);
    FakeGeminiFlatPanel panel;
    auto driver = connect_slot_pro(panel);
    auto& seams = gemini::flatpanel_motorized_seams_for_testing(*driver);
    std::promise<void> body_ended;
    seams.cover_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            body();
            body_ended.set_value();
        });
    });
    seams.cover_checked.set([&] { driver->set_connected(false); });
    // The read passes its connection check first. Then the whole of the overtaken command runs.
    std::atomic<bool> overtaken{false};
    seams.cover_read_started.set([&] {
        if (overtaken.exchange(true)) return;
        open ? driver->open_cover() : driver->close_cover();
        CHECK(body_ended.get_future().wait_for(std::chrono::seconds(10)) == std::future_status::ready);
    });
    require_alpaca_error([&] { (void)driver->get_cover_moving(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(overtaken.load());
    CHECK(panel.count(open ? ">O#" : ">C#") == 0);

    seams.cover_checked.set({});
    driver->set_connected(true);
    CHECK(driver->get_cover_state() == CoverState::Closed);
    CHECK_FALSE(driver->get_cover_moving());
    driver->set_connected(false);
}

namespace {

// #4098: hold a calibrator getter in the calibrator_read_started hook -- it has passed its connection check -- and end
// the link under a background calibrator command. Returns the Alpaca error code the getter then raised, 0 when it
// returned. Leaves the panel unplugged and the seams cleared; the caller reconnects.
template <typename Read>
int calibrator_getter_while_a_background_command_loses_the_link(alpacacore::CoverCalibratorDriver& driver,
                                                                FakeGeminiFlatPanel& panel, Read read) {
    auto& seams = gemini::flatpanel_motorized_seams_for_testing(driver);
    // The command must take the background path so that its link loss ends in body_failure() and not at the inline
    // caller: a cover move holds the port when the light command is queued.
    std::promise<void> body_ended;
    seams.calibrator_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            body();
            body_ended.set_value();
        });
    });

    alpacacore::test::Latch reading;
    seams.calibrator_read_started.set([&] { reading.block(); });
    std::atomic<int> code{0};
    std::jthread reader([&] { code.store(alpacacore::test::worker_code_of([&] { (void)read(); })); });
    REQUIRE(reading.wait_entered());  // the read passed its connection check and sits in the hook

    panel.set_reply_delay(">O#", milliseconds(2000));  // the cover move holds the port while the light command queues
    driver.open_cover();
    REQUIRE(slot_wait_until([&] { return panel.count(">O#") == 1; }, milliseconds(2000)));  // the port is held
    driver.calibrator_on(40);  // queued behind the cover move: the drain body runs off the calling thread
    panel.unplug();            // the cover's reply dies, then the light command finds the link gone
    REQUIRE(body_ended.get_future().wait_for(std::chrono::seconds(10)) == std::future_status::ready);

    reading.release();
    reader.join();
    seams.calibrator_read_started.set({});
    seams.calibrator_spawn.set({});
    return code.load();
}

}  // namespace

// #4098: Falsified by: gemini_flatpanel_driver.cpp get_calibrator_changing() answering false from the state it read
// when the link ended under it (no second connection check), or drain_calibrator_queue() keeping e.what() for a link
// loss, so the read raises DriverException (0x500) instead of NotConnected (0x407).
TEST_CASE(
    "Gemini Flat Panel Slots - a calibrator command that ends with the link is not a failed one for "
    "CalibratorChanging",
    "[gemini][flatpanel][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // before the driver, which waits on it
    FakeGeminiFlatPanel panel;
    FakeGeminiFlatPanel replugged;
    ReplugPort port(panel);
    auto driver = gemini::create_gemini_flatpanel_pro(0, port.path.string(), 9600, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    const int code = calibrator_getter_while_a_background_command_loses_the_link(
        *driver, panel, [&] { return driver->get_calibrator_changing(); });
    CHECK(code == kNotConnected);

    // A reconnect starts clean: the overtaken command left nothing pending and no failure behind.
    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(driver->get_calibrator_changing());
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// #4098: Falsified by: gemini_flatpanel_driver.cpp get_calibrator_state() answering Ready/Off from the state it read
// when the link ended under it (no second connection check), or drain_calibrator_queue() keeping e.what() for a link
// loss, so the read raises DriverException (0x500) or reports Error instead of NotConnected (0x407).
TEST_CASE(
    "Gemini Flat Panel Slots - a calibrator command that ends with the link is not a failed one for "
    "CalibratorState",
    "[gemini][flatpanel][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // before the driver, which waits on it
    FakeGeminiFlatPanel panel;
    FakeGeminiFlatPanel replugged;
    ReplugPort port(panel);
    auto driver = gemini::create_gemini_flatpanel_pro(0, port.path.string(), 9600, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    const int code = calibrator_getter_while_a_background_command_loses_the_link(
        *driver, panel, [&] { return driver->get_calibrator_state(); });
    CHECK(code == kNotConnected);

    // A reconnect starts clean: the lost command is not kept as a failed one, so the state is not Error.
    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_calibrator_state() != CalibratorState::Error);
    CHECK(driver->get_calibrator_state() == CalibratorState::Off);
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// Falsified by: gemini_flatpanel_driver.cpp start_calibrator_task() dropping release_calibrator_claim() from the
// inline path's catch (the failed command keeps CalibratorChanging true and the next command off the fast path)
TEST_CASE("Gemini Flat Panel Slots - an inline calibrator command the panel garbles throws and frees its claim",
          "[gemini][flatpanel][unit][fake]") {
    FakeGeminiFlatPanel panel;
    auto driver = connect_slot_pro(panel);
    driver->calibrator_on(40);
    REQUIRE(driver->get_calibrator_state() == CalibratorState::Ready);

    // The node is still there: the exchange itself fails, with no link loss for the precheck to find first.
    panel.set_reply_override(">L#", kOverlongReply);
    require_alpaca_error([&] { driver->calibrator_on(90); }, alpacacore::AlpacaError::DriverException);
    REQUIRE_FALSE(driver->get_calibrator_changing());  // the inline claim was released
    CHECK(driver->get_connected());
    CHECK(driver->get_brightness() == 40);  // the failed command was not committed

    // The next command takes the fast path again and returns with its state already published.
    panel.set_reply_override(">L#", "");
    driver->calibrator_on(70);
    CHECK_FALSE(driver->get_calibrator_changing());
    CHECK(driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(driver->get_brightness() == 70);
    CHECK(panel.count(">B70#") == 1);
}

TEST_CASE("Gemini Flat Panel Slots - a cable pulled during a cover move loses the link and a reconnect starts clean",
          "[gemini][flatpanel][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // before the driver, which waits on it
    FakeGeminiFlatPanel panel;
    FakeGeminiFlatPanel replugged;
    ReplugPort port(panel);
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_pro(0, port.path.string(), 9600, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string old_pts = panel.slave_path();

    panel.set_reply_delay(">O#", milliseconds(300));  // the cover is travelling when the cable is pulled
    driver->open_cover();
    REQUIRE(slot_wait_until([&] { return panel.count(">O#") == 1; }, milliseconds(1000)));
    const auto pulled = std::chrono::steady_clock::now();
    panel.unplug();
    // Real time: the cover body's read sees the hangup on the wire.
    REQUIRE(slot_wait_until([&] { return !driver->get_connected(); }, milliseconds(5000)));
    CHECK(std::chrono::steady_clock::now() - pulled < std::chrono::seconds(5));  // well inside the 30 s cover wait
    require_lost(*driver, old_pts);
    // Decision 0009 rule 5: the loss reason is kept while the link stays lost.
    CHECK(driver->get_link_fault().find("Serial link lost") != std::string::npos);
    require_alpaca_error([&] { driver->open_cover(); }, kNotConnected);
    CHECK(driver->get_link_fault().find("Serial link lost") != std::string::npos);
    require_alpaca_error([&] { driver->halt_cover(); }, kNotConnected);

    // Disconnect after the loss joins the failed body and closes nothing twice.
    REQUIRE_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());  // a Disconnect clears the reason

    // The reconnect clears the body's kept failure: the cover reads its live state.
    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_cover_state() == CoverState::Closed);
    CHECK(driver->get_calibrator_state() == CalibratorState::Off);
    REQUIRE_NOTHROW(driver->set_connected(false));
}

TEST_CASE("Gemini Flat Panel Slots - an idle CoverState read that finds the cable gone throws NotConnected",
          "[gemini][flatpanel][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // before the driver, which waits on it
    FakeGeminiFlatPanel panel;
    ReplugPort port(panel);
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_pro(0, port.path.string(), 9600, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    clock.advance(milliseconds(1100));  // the cached status is stale: the next CoverState read goes to the wire
    panel.unplug();
    require_alpaca_error([&] { (void)driver->get_cover_state(); }, kNotConnected);
    CHECK_FALSE(driver->get_connected());
    REQUIRE_NOTHROW(driver->set_connected(false));
}

TEST_CASE("Gemini Flat Panel Lite - a cable pulled during the connect state seed fails the Connect",
          "[gemini][flatpanel][unit][fake][link-lost]") {
    FakeGeminiFlatPanel panel;
    ReplugPort port(panel);
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, port.path.string(), 9600);

    panel.set_reply_delay(">S#", milliseconds(300));  // the seed's first read sits on the reply while the cable goes
    std::atomic<int> code{0};
    std::jthread connecting(
        [&] { code.store(alpacacore::test::worker_code_of([&] { driver->set_connected(true); })); });
    REQUIRE(slot_wait_until([&] { return panel.count(">S#") == 1; }, milliseconds(2000)));
    panel.unplug();
    connecting.join();
    CHECK(code.load() == kNotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_firmware() == std::nullopt);
    CHECK(driver->get_link_fault().empty());
}

TEST_CASE("Gemini Flat Panel Slots - a cable pulled during the connect state seed fails the Connect",
          "[gemini][flatpanel][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // before the driver, which waits on it
    FakeGeminiFlatPanel panel;
    ReplugPort port(panel);
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_pro(0, port.path.string(), 9600, clock);

    panel.set_reply_delay(">S#", milliseconds(300));  // the seed's first read sits on the reply while the cable goes
    std::atomic<int> code{0};
    std::jthread connecting(
        [&] { code.store(alpacacore::test::worker_code_of([&] { driver->set_connected(true); })); });
    REQUIRE(slot_wait_until([&] { return panel.count(">S#") == 1; }, milliseconds(2000)));
    panel.unplug();
    connecting.join();
    CHECK(code.load() == kNotConnected);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("Gemini Flat Panel Slots - a Connect over a lost link reopens without a Disconnect first",
          "[gemini][flatpanel][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // before the driver, which waits on it
    FakeGeminiFlatPanel panel;
    FakeGeminiFlatPanel replugged;
    ReplugPort port(panel);
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_pro(0, port.path.string(), 9600, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    panel.unplug();  // the command's node check finds the pull before any write
    require_alpaca_error([&] { driver->calibrator_on(10); }, kNotConnected);
    REQUIRE_FALSE(driver->get_connected());

    // No Disconnect: a Connect while the raw flag is still set must not be taken as already connected.
    require_alpaca_error([&] { driver->set_connected(true); }, kNotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_firmware() == std::nullopt);
    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_cover_state() == CoverState::Closed);
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// Issue #1757 slice 2a: the V1 Cover Lite driver has no tier-2 contract sweep host (that row creates the Pro), so the
// sweep's "Disconnect during a connect returns at once" case is repeated here. Before, disconnect() joined the
// connect thread and tore down before it returned (commit 3ded11bd), so it blocked for the rest of the held handshake
// and Connecting read false on return.
// Falsified by: gemini_flatpanel_driver.cpp GeminiFlatPanelDriver::disconnect() going back to stop_connection_thread()
// plus set_connected(false).
TEST_CASE("Gemini Flat Panel Driver - a Disconnect during a connect returns at once (#1757)",
          "[gemini][flatpanel][unit][issue1757]") {
    alpacacore::test::FakeGeminiFlatPanel panel;
    // The held handshake reply ends at gate.release(), not after a fixed time: a timed hold could end in a
    // scheduler pause before disconnect() ran (connect_hold_gate.h). The handshake read timeout is 2 s.
    alpacacore::test::ConnectHoldGate gate;
    panel.set_reply_delay(">H#", std::chrono::milliseconds(300));
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, panel.slave_path());
    driver->connect();
    REQUIRE(driver->get_connecting());
    REQUIRE(gate.wait_entered(std::chrono::seconds(10)));  // inside the held handshake, past every cancel point
    const auto t0 = std::chrono::steady_clock::now();
    driver->disconnect();
    const auto call = std::chrono::steady_clock::now() - t0;
    const bool connecting_on_return = driver->get_connecting();
    gate.release();
    CHECK(call < std::chrono::milliseconds(100));
    CHECK(connecting_on_return);  // the disconnect is queued behind the held connect
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (driver->get_connecting() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    CHECK_FALSE(driver->get_connecting());
    CHECK_FALSE(driver->get_connected());
}

// Issue #2262: EBADF on the panel's own fd is a lost link, as on every serial vendor (the shared
// util::SerialLink verdict). Before #2262 this wrapper's comment said "EBADF is not one": the write failed with
// DriverException "Write failed", link_alive() stayed true and Connected kept reading true over a dead fd.
TEST_CASE("Gemini flat panel protocol wrapper - EBADF on a command write is a lost link with the errno",
          "[gemini][flatpanel][unit][link-lost][issue2262]") {
    FakeGeminiFlatPanel panel;
    alpacacore::vendor::gemini::GeminiFlatPanelProtocolWrapper wrapper;
    alpacacore::vendor::gemini::FlatPanelConnectionConfig config;
    config.serial_port = panel.slave_path();
    const auto before = alpacacore::test::fds_open_on(panel.slave_path());
    wrapper.connect(config);
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(panel.slave_path()));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::make_fd_unwritable(fd));

    std::string what;
    require_alpaca_error(
        [&]() {
            try {
                (void)wrapper.get_light_on();
            } catch (const alpacacore::AlpacaException& ex) {
                what = ex.what();
                throw;
            }
        },
        kNotConnected);
    CHECK(what == "Serial link lost (errno 9)");
    CHECK_FALSE(wrapper.link_alive());
    CHECK(wrapper.link_fault() == "Serial link lost (errno 9)");
    // The port was released at the loss (the fd number now names nothing of ours); the reason stays.
    CHECK(alpacacore::test::fds_open_on(panel.slave_path()) == before);

    wrapper.disconnect();
    CHECK(wrapper.link_alive());
    CHECK(wrapper.link_fault().empty());  // decision 0009 rule 5: a Disconnect clears the reason
}

// The Lite firmware of the fake (fake_gemini_flatpanel_lite.h, the Cover Lite's fake ConformU row): its own identity
// and firmware, and ">S#" in the Lite layout "*S<light>11#", so the connect's state seed reads the light the fake
// holds. The Pro layout would read light 0 at the digit after 'S' (parse_light_flag) whatever the light is.
TEST_CASE("Gemini Flat Panel Driver - FakeGeminiFlatPanelLite answers as the Cover Lite",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanelLite panel;
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, panel.slave_path(), 9600);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_device_firmware() == std::optional<std::string>("206"));

    driver->calibrator_on(100);
    REQUIRE(panel.light_on());
    driver->set_connected(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_calibrator_state() == alpacacore::CalibratorState::Ready);
    CHECK(driver->get_brightness() == 100);

    driver->calibrator_off();
    REQUIRE_FALSE(panel.light_on());
    driver->set_connected(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_calibrator_state() == alpacacore::CalibratorState::Off);
    CHECK(panel.commands().front() == ">H#");
}

TEST_CASE("Gemini flat panel wrapper - Lite replies use the trailing digit run and the light flag",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel fake(alpacacore::test::GeminiPanelFirmware::Lite);
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(panel_config(fake.slave_path(), gemini::FlatPanelModel::Lite)) == "206");

    for (const char* reply : {"*J1x50#", "*J50x#"}) {
        INFO(reply);
        fake.set_reply_override(">J#", reply);
        CHECK(wrapper.get_brightness() == 50);
    }
    fake.set_reply_override(">S#", "S1#");
    CHECK(wrapper.get_light_on());
}

TEST_CASE("Gemini flat panel wrapper - motorized replies retain their individual flags",
          "[gemini][flatpanel][unit][fake]") {
    using alpacacore::test::GeminiPanelFirmware;
    using gemini::FlatPanelCoverState;
    using gemini::FlatPanelModel;
    struct ReplyPair {
        GeminiPanelFirmware firmware;
        FlatPanelModel model;
        const char* moving;
        const char* stopped;
    };
    const std::array replies = {
        ReplyPair{GeminiPanelFirmware::Rev2, FlatPanelModel::Rev2, "*S19113#", "*S99001#"},
        ReplyPair{GeminiPanelFirmware::Pro, FlatPanelModel::Pro, "*S1M1L3C0D#", "*S0M0L1C0D#"},
    };
    for (const auto& pair : replies) {
        INFO(pair.moving);
        alpacacore::test::FakeGeminiFlatPanel fake(pair.firmware);
        gemini::GeminiFlatPanelProtocolWrapper wrapper;
        wrapper.connect(panel_config(fake.slave_path(), pair.model));

        fake.set_reply_override(">S#", pair.moving);
        const auto moving = wrapper.get_motorized_status();
        CHECK(moving.motor_running);
        CHECK(moving.light_on);
        CHECK(moving.cover_state == FlatPanelCoverState::TimedOut);

        fake.set_reply_override(">S#", pair.stopped);
        const auto stopped = wrapper.get_motorized_status();
        CHECK_FALSE(stopped.motor_running);
        CHECK_FALSE(stopped.light_on);
        CHECK(stopped.cover_state == FlatPanelCoverState::Closed);
    }
}

TEST_CASE("Gemini flat panel wrapper - each status parser refuses a malformed reply",
          "[gemini][flatpanel][unit][fake]") {
    using gemini::FlatPanelModel;
    struct Bad {
        alpacacore::test::GeminiPanelFirmware firmware;
        FlatPanelModel model;
        const char* reply;
    };
    const std::vector<Bad> bad = {
        {alpacacore::test::GeminiPanelFirmware::Lite, FlatPanelModel::Lite, "*X1#"},      // no 'S'
        {alpacacore::test::GeminiPanelFirmware::Lite, FlatPanelModel::Lite, "*Sx1#"},     // light flag not a digit
        {alpacacore::test::GeminiPanelFirmware::Rev2, FlatPanelModel::Rev2, "*S1#"},      // too short
        {alpacacore::test::GeminiPanelFirmware::Rev2, FlatPanelModel::Rev2, "*S18012#"},  // device id not 19/99
        {alpacacore::test::GeminiPanelFirmware::Rev2, FlatPanelModel::Rev2, "*S19x12#"},  // flag not a digit
        {alpacacore::test::GeminiPanelFirmware::Rev2, FlatPanelModel::Rev2, "*S19014#"},  // cover 4
        {alpacacore::test::GeminiPanelFirmware::Pro, FlatPanelModel::Pro, "*S1#"},        // too short
        {alpacacore::test::GeminiPanelFirmware::Pro, FlatPanelModel::Pro, "*SxM0L0C#"},   // motor not a digit
        {alpacacore::test::GeminiPanelFirmware::Pro, FlatPanelModel::Pro, "*S2M0L0C#"},   // motor 2
        {alpacacore::test::GeminiPanelFirmware::Rev2, FlatPanelModel::Rev2, "*S0C001#"},  // nondecimal ID
        {alpacacore::test::GeminiPanelFirmware::Rev2, FlatPanelModel::Rev2, "*S190x0#"},  // light not a digit
        {alpacacore::test::GeminiPanelFirmware::Pro, FlatPanelModel::Pro, "*S M0L0C#"},   // motor space
        {alpacacore::test::GeminiPanelFirmware::Pro, FlatPanelModel::Pro, "*S0M L0C#"},   // light space
        {alpacacore::test::GeminiPanelFirmware::Pro, FlatPanelModel::Pro, "*S0M0L C#"},   // cover space
    };
    for (const auto& b : bad) {
        INFO(b.reply);
        alpacacore::test::FakeGeminiFlatPanel fake(b.firmware);
        gemini::GeminiFlatPanelProtocolWrapper wrapper;
        wrapper.connect(panel_config(fake.slave_path(), b.model));
        fake.set_reply_override(">S#", b.reply);
        const auto [code, what] = error_of([&] {
            if (b.model == FlatPanelModel::Lite) {
                (void)wrapper.get_light_on();
            } else {
                (void)wrapper.get_motorized_status();
            }
        });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(what.find(b.reply) != std::string::npos);
        wrapper.disconnect();
    }

    // A brightness reply with no digits at all.
    alpacacore::test::FakeGeminiFlatPanel lite(alpacacore::test::GeminiPanelFirmware::Lite);
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    wrapper.connect(panel_config(lite.slave_path(), FlatPanelModel::Lite));
    lite.set_reply_override(">J#", "*J#");
    const auto [code, what] = error_of([&] { (void)wrapper.get_brightness(); });
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(what == "Failed to parse brightness: *J#");
    wrapper.disconnect();
}

TEST_CASE("Gemini flat panel wrapper - a handshake that never names a flat panel fails after three attempts",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel fake(alpacacore::test::GeminiPanelFirmware::Lite);
    for (const char* reply : {"*XNotAPanel#", kOverflowReply.c_str()}) {  // a wrong identity, then a throw
        INFO(reply);
        fake.set_reply_override(">H#", reply);
        const int before = fake.count(">H#");
        gemini::GeminiFlatPanelProtocolWrapper wrapper;
        const auto [code, what] =
            error_of([&] { wrapper.connect(panel_config(fake.slave_path(), gemini::FlatPanelModel::Lite)); });
        CHECK(code == alpacacore::AlpacaError::NotConnected);
        CHECK(what == "Gemini flat panel handshake failed after 3 attempts");
        CHECK(fake.count(">H#") - before == 3);
        CHECK_FALSE(wrapper.is_connected());
        CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    }
}

TEST_CASE("Gemini flat panel wrapper - the minimum firmware warning applies to Rev2 below 402",
          "[gemini][flatpanel][unit][fake]") {
    using alpacacore::test::GeminiPanelFirmware;
    constexpr auto warn = alpacacore::logging::LogLevel::Warn;
    struct FirmwareReply {
        GeminiPanelFirmware firmware;
        gemini::FlatPanelModel model;
        std::string reply;
        int expected_warnings;
    };
    const std::array replies = {
        FirmwareReply{GeminiPanelFirmware::Rev2, gemini::FlatPanelModel::Rev2, "*V401#", 1},
        FirmwareReply{GeminiPanelFirmware::Rev2, gemini::FlatPanelModel::Rev2, "*V402#", 0},
        FirmwareReply{GeminiPanelFirmware::Rev2, gemini::FlatPanelModel::Rev2, "*V408#", 0},
        FirmwareReply{GeminiPanelFirmware::Rev2, gemini::FlatPanelModel::Rev2, kOverflowReply, 0},
        FirmwareReply{GeminiPanelFirmware::Pro, gemini::FlatPanelModel::Pro, "*V107#", 0},
    };
    for (const auto& item : replies) {
        INFO(item.reply);
        alpacacore::test::FakeGeminiFlatPanel fake(item.firmware);
        fake.set_reply_override(">V#", item.reply);
        std::atomic<int> firmware_warnings{0};
        alpacacore::test::CaseLogSink sink(warn, [&](auto level, std::string_view message) {
            if (level == warn && message.find("older than the minimum (402)") != std::string_view::npos) {
                ++firmware_warnings;
            }
        });
        gemini::GeminiFlatPanelProtocolWrapper wrapper;
        wrapper.connect(panel_config(fake.slave_path(), item.model));
        CHECK(firmware_warnings.load() == item.expected_warnings);
    }
}

TEST_CASE("Gemini flat panel wrapper - Rev2 rejects a Pro cover acknowledgement", "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel fake(alpacacore::test::GeminiPanelFirmware::Rev2);
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(panel_config(fake.slave_path(), gemini::FlatPanelModel::Rev2)) == "408");
    fake.set_reply_override(">O#", "*O405#");
    const auto [code, message] = error_of([&] { wrapper.open_cover(); });
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(message == "Unexpected open cover reply: *O405#");
}

TEST_CASE("Gemini Flat Panel Driver - explicit factories keep the port baud and connection identity",
          "[gemini][flatpanel][unit][fake]") {
    using alpacacore::test::GeminiPanelFirmware;
    const auto firmware = GENERATE(GeminiPanelFirmware::Lite, GeminiPanelFirmware::Rev2, GeminiPanelFirmware::Pro);
    const bool injected_clock = GENERATE(false, true);
    alpacacore::test::TempLocationDir store;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeGeminiFlatPanel fake(firmware);
    const std::string port = fake.slave_path();
    std::unique_ptr<alpacacore::CoverCalibratorDriver> driver;
    switch (firmware) {
        case GeminiPanelFirmware::Lite:
            driver = injected_clock ? gemini::create_gemini_flatpanel(0, port, 19200, clock)
                                    : gemini::create_gemini_flatpanel(0, port, 19200);
            break;
        case GeminiPanelFirmware::Rev2:
            driver = injected_clock ? gemini::create_gemini_flatpanel_v2(0, port, 19200, clock)
                                    : gemini::create_gemini_flatpanel_v2(0, port, 19200);
            break;
        case GeminiPanelFirmware::Pro:
            driver = injected_clock ? gemini::create_gemini_flatpanel_pro(0, port, 19200, clock)
                                    : gemini::create_gemini_flatpanel_pro(0, port, 19200);
            break;
    }
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    struct termios tty {};
    REQUIRE(tcgetattr(fake.keepalive_fd(), &tty) == 0);
    CHECK(cfgetospeed(&tty) == B19200);

    const int initial_handshakes = fake.count(">H#");
    REQUIRE(initial_handshakes == 1);
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(fake.count(">H#") == initial_handshakes);
    const auto key = alpacacore::util::location_key(driver->get_unique_id(), -1);
    CHECK_FALSE(alpacacore::util::DeviceLocationStore::load(key).has_value());
}

TEST_CASE("Gemini Flat Panel Driver - each Rev2 factory keeps the Rev2 firmware check",
          "[gemini][flatpanel][unit][fake]") {
    const int factory = GENERATE(0, 1, 2);
    alpacacore::test::TempLocationDir store;
    FakeGeminiFlatPanel panel(alpacacore::test::GeminiPanelFirmware::Rev2);
    panel.set_reply_override(">V#", "*V401#");
    alpacacore::test::FakeTaskClock clock;
    gemini::GeminiFlatPanelScanHooks hooks;
    hooks.enumerate = [&] { return std::vector<gemini::GeminiFlatPanelPortInfo>{{panel.slave_path(), ""}}; };
    gemini::set_gemini_flatpanel_scan_hooks_for_testing(std::move(hooks));
    PanelScanReset reset;

    using Level = alpacacore::logging::LogLevel;
    int old_firmware_warnings = 0;
    int wrong_model_warnings = 0;
    alpacacore::test::CaseLogSink sink(Level::Warn, [&](Level level, std::string_view message) {
        if (level == Level::Warn && message.find("older than the minimum (402)") != std::string_view::npos) {
            ++old_firmware_warnings;
        }
        if (level == Level::Warn && message.find("does not match the configured model") != std::string_view::npos) {
            ++wrong_model_warnings;
        }
    });
    std::unique_ptr<alpacacore::CoverCalibratorDriver> driver;
    if (factory == 0) {
        driver = gemini::create_gemini_flatpanel_v2(0, panel.slave_path());
    } else if (factory == 1) {
        driver = gemini::create_gemini_flatpanel_v2(0, panel.slave_path(), 9600, clock);
    } else {
        driver = gemini::create_gemini_flatpanel_v2_by_index(0, 0);
    }
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_device_firmware() == std::optional<std::string>("401"));
    CHECK(old_firmware_warnings == 1);
    CHECK(wrong_model_warnings == 0);
}

TEST_CASE("Gemini flat panel wrapper - a pending late cover acknowledgement is discarded only once",
          "[gemini][flatpanel][unit][fake]") {
    const bool timed_out = GENERATE(false, true);
    ShortCoverTimeout short_timeout;
    FakeGeminiFlatPanel panel;
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    auto config = panel_config(panel.slave_path(), gemini::FlatPanelModel::Pro);
    config.serial_timeout_s = 1;
    REQUIRE(wrapper.connect(config) == "107");
    if (timed_out) {
        panel.set_silent(">O#");
        REQUIRE_THROWS_AS(wrapper.open_cover(), gemini::FlatPanelReplyTimeout);
        // Put both frames on the wire as the query is answered, after its input flush.
        panel.set_reply_override(">J#", "*O405#*J77#");
        CHECK(wrapper.get_brightness() == 77);
    } else {
        REQUIRE_NOTHROW(wrapper.open_cover());
    }
    panel.set_reply_override(">J#", "*C#");
    const auto [code, message] = error_of([&] { (void)wrapper.get_brightness(); });
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(message == "Failed to parse brightness: *C#");
}

TEST_CASE("Gemini flat panel wrapper - handshake retry waits for the firmware to settle",
          "[gemini][flatpanel][unit][fake]") {
    const bool retry = GENERATE(false, true);
    FakeGeminiFlatPanel panel;
    if (retry) {
        panel.set_reply_override(">H#", "*XBooting#");
    }
    bool queued_chatter = false;
    int pending_before_retry = -1;
    const std::string chatter = "partial boot chatter";
    using Level = alpacacore::logging::LogLevel;
    alpacacore::test::CaseLogSink sink(Level::Trace, [&](Level level, std::string_view message) {
        if (level == Level::Warn && message.starts_with("Flat panel handshake attempt 1 got a non-flat-panel reply")) {
            panel.set_reply_override(">H#", "");
            panel.push_unsolicited(chatter);
            queued_chatter = slot_wait_until(
                [&] {
                    int waiting = 0;
                    return ioctl(panel.keepalive_fd(), FIONREAD, &waiting) == 0 &&
                           waiting == static_cast<int>(chatter.size());
                },
                milliseconds(1000));
        } else if (queued_chatter && level == Level::Trace && message == "Flat panel command: >H#") {
            (void)ioctl(panel.keepalive_fd(), FIONREAD, &pending_before_retry);
        }
    });
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    const auto config = panel_config(panel.slave_path(), gemini::FlatPanelModel::Pro);
    const auto started = std::chrono::steady_clock::now();
    REQUIRE(wrapper.connect(config) == "107");
    const auto elapsed = std::chrono::steady_clock::now() - started;
    CHECK(panel.count(">H#") == (retry ? 2 : 1));
    // These bounds measure the real serial startup delays rather than a driver task-clock timer.
    if (retry) {
        CHECK(elapsed >= milliseconds(1900));
        REQUIRE(queued_chatter);
        CHECK(pending_before_retry == 0);
    } else {
        CHECK(elapsed < milliseconds(750));
    }
}

TEST_CASE("Gemini flat panel wrapper - handshake flushes leave unrelated tty input untouched",
          "[gemini][flatpanel][unit][fake]") {
    const int fd = GENERATE(0, 42);
    alpacacore::test::PtyPair unrelated("Gemini flat panel unrelated tty");
    struct termios mode {};
    REQUIRE(tcgetattr(unrelated.keepalive_fd(), &mode) == 0);
    cfmakeraw(&mode);
    REQUIRE(tcsetattr(unrelated.keepalive_fd(), TCSANOW, &mode) == 0);
    const alpacacore::test::ScopedTestFdAlias alias(fd, unrelated.keepalive_fd());

    const std::string queued = "unrelated reply";
    const std::atomic<bool> stop{false};
    REQUIRE(alpacacore::test::pty_write_bounded(unrelated.master_fd(), queued, stop) == queued.size());
    int ready = 0;
    REQUIRE(
        slot_wait_until([&] { return ioctl(fd, FIONREAD, &ready) == 0 && ready == static_cast<int>(queued.size()); },
                        std::chrono::seconds(5)));

    FakeGeminiFlatPanel panel;
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(panel_config(panel.slave_path(), gemini::FlatPanelModel::Pro)) == "107");
    REQUIRE(ioctl(fd, FIONREAD, &ready) == 0);
    CHECK(ready == static_cast<int>(queued.size()));
}

TEST_CASE("Gemini flat panel wrapper - a silent first handshake uses the short timeout",
          "[gemini][flatpanel][unit][fake]") {
    FakeGeminiFlatPanel panel;
    panel.set_reply_delay(">H#", milliseconds(300));
    alpacacore::test::ConnectHoldGate gate;
    using Level = alpacacore::logging::LogLevel;
    using Clock = std::chrono::steady_clock;
    std::optional<Clock::time_point> first_query;
    std::optional<Clock::duration> first_wait;
    alpacacore::test::CaseLogSink sink(Level::Trace, [&](Level level, std::string_view message) {
        if (level == Level::Trace && message == "Flat panel command: >H#" && !first_query) {
            first_query = Clock::now();
        } else if (level == Level::Warn && message.starts_with("Flat panel handshake attempt 1 failed: ")) {
            if (first_query) first_wait = Clock::now() - *first_query;
            gate.release();
        }
    });
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    auto config = panel_config(panel.slave_path(), gemini::FlatPanelModel::Pro);
    config.serial_timeout_s = 10;
    REQUIRE(wrapper.connect(config) == "107");
    // The fake's gate has a longer cap, so the first query receives no reply within the handshake budget.
    CHECK(panel.count(">H#") == 2);
    REQUIRE(first_wait.has_value());
    // The PTY reply deadline is real time. Allow scheduling slack around
    // two seconds while still rejecting a three-second handshake budget.
    CHECK(*first_wait >= milliseconds(1900));
    CHECK(*first_wait < milliseconds(2800));
}

TEST_CASE("Gemini flat panel wrapper - only the Lite status command has the fixed serial settle",
          "[gemini][flatpanel][unit][fake]") {
    const bool pro = GENERATE(false, true);
    FakeGeminiFlatPanel panel(pro ? alpacacore::test::GeminiPanelFirmware::Pro
                                  : alpacacore::test::GeminiPanelFirmware::Lite);
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    const auto config =
        panel_config(panel.slave_path(), pro ? gemini::FlatPanelModel::Pro : gemini::FlatPanelModel::Lite);
    wrapper.connect(config);
    const auto elapsed = alpacacore::test::timed([&] {
        for (int i = 0; i < 10; ++i) {
            if (pro) {
                CHECK(wrapper.get_motorized_status().cover_state == gemini::FlatPanelCoverState::Closed);
            } else {
                CHECK_FALSE(wrapper.get_light_on());
            }
        }
    });
    if (pro) {
        CHECK(elapsed < milliseconds(350));
    } else {
        CHECK(elapsed >= milliseconds(450));
    }
}

TEST_CASE("Gemini flat panel wrapper - a successful handshake retry clears the transient loss",
          "[gemini][flatpanel][unit][fake]") {
    struct RestoreWrite {
        ~RestoreWrite() { alpacacore::util::tty_write_syscall_for_testing().store(nullptr); }
    } restore;
    FakeGeminiFlatPanel panel;
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    const auto config = panel_config(panel.slave_path(), gemini::FlatPanelModel::Pro);
    alpacacore::util::tty_write_syscall_for_testing().store([](int, const void*, std::size_t) -> ssize_t {
        alpacacore::util::tty_write_syscall_for_testing().store(nullptr);
        errno = EBADF;  // Only the first handshake write fails, while the wrapper still owns the port.
        return -1;
    });
    REQUIRE(wrapper.connect(config) == "107");
    CHECK(panel.count(">H#") == 1);
    CHECK(wrapper.is_connected());
    CHECK(wrapper.link_alive());
    CHECK(wrapper.link_fault().empty());
}

TEST_CASE("Gemini flat panel wrapper - a successful handshake restores the configured reply timeout",
          "[gemini][flatpanel][unit][fake]") {
    FakeGeminiFlatPanel panel;
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    auto config = panel_config(panel.slave_path(), gemini::FlatPanelModel::Pro);
    config.serial_timeout_s = 1;
    REQUIRE(wrapper.connect(config) == "107");
    panel.set_reply_delay(">S#", milliseconds(1300));  // Between the 1 s setting and the 2 s handshake limit.
    CHECK_THROWS_AS(wrapper.get_motorized_status(), gemini::FlatPanelReplyTimeout);
}

TEST_CASE("Gemini flat panel wrapper - an unplug during the handshake never publishes a link fault",
          "[gemini][flatpanel][unit][fake]") {
    FakeGeminiFlatPanel panel;
    panel.set_reply_delay(">H#", milliseconds(300));
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    const auto config = panel_config(panel.slave_path(), gemini::FlatPanelModel::Pro);
    std::atomic<int> code{0};
    std::jthread connecting(
        [&] { code.store(alpacacore::test::worker_code_of([&] { (void)wrapper.connect(config); })); });
    const bool started = slot_wait_until([&] { return panel.count(">H#") == 1; }, milliseconds(2000));
    panel.unplug();
    connecting.join();
    REQUIRE(started);
    CHECK(code.load() == kNotConnected);
    CHECK_FALSE(wrapper.is_connected());
    CHECK(wrapper.link_alive());
    CHECK(wrapper.link_fault().empty());
}

TEST_CASE("Gemini flat panel wrapper - the cover motion deadline is thirty seconds",
          "[gemini][flatpanel][unit][fake][slow]") {
    alpacacore::test::FakeGeminiFlatPanel fake(alpacacore::test::GeminiPanelFirmware::Pro);
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    auto config = panel_config(fake.slave_path(), gemini::FlatPanelModel::Pro);
    REQUIRE(wrapper.connect(config) == "107");
    // Leave the short test override off: the reply must land between the
    // production 30-second deadline and the 31-second mutation.
    fake.set_reply_delay(">O#", milliseconds(30500));
    REQUIRE_THROWS_AS(wrapper.open_cover(), gemini::FlatPanelReplyTimeout);
    CHECK(fake.count(">O#") == 1);
}

TEST_CASE("Gemini flat panel wrapper - a cover exchange restores the ordinary reply timeout",
          "[gemini][flatpanel][unit][fake]") {
    using gemini::FlatPanelModel;
    const int outcome = GENERATE(0, 1, 2);
    CAPTURE(outcome);
    ShortCoverTimeout short_timeout;
    alpacacore::test::FakeGeminiFlatPanel fake(alpacacore::test::GeminiPanelFirmware::Pro);
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    auto config = panel_config(fake.slave_path(), FlatPanelModel::Pro);
    config.serial_timeout_s = 1;
    REQUIRE(wrapper.connect(config) == "107");
    if (outcome == 0) {
        REQUIRE_NOTHROW(wrapper.open_cover());
    } else if (outcome == 1) {
        fake.set_silent(">O#");
        REQUIRE_THROWS_AS(wrapper.open_cover(), gemini::FlatPanelReplyTimeout);
    } else {
        fake.set_reply_override(">O#", kOverflowReply);
        const auto [code, message] = error_of([&] { wrapper.open_cover(); });
        REQUIRE(code == alpacacore::AlpacaError::DriverException);
        REQUIRE(message == "Response too long");
    }

    // Real wire delays straddle the configured deadline and the shorter cover seam.
    fake.set_reply_override(">J#", "*J77#");
    fake.set_reply_delay(">J#", milliseconds(250));
    CHECK(wrapper.get_brightness() == 77);
    // The fake applies the first delay registered for each command, so use a different query.
    fake.set_reply_delay(">S#", milliseconds(1300));
    CHECK_THROWS_AS(wrapper.get_motorized_status(), gemini::FlatPanelReplyTimeout);
}

// Falsified by: gemini_flatpanel_protocol_wrapper.cpp cover_command() setting cover_timeout_ms_ to 42 instead of
// the override; set_gemini_flatpanel_cover_timeout_for_testing() storing 42 instead of its argument.
TEST_CASE("Gemini flat panel wrapper - a cover move waits for the configured cover deadline",
          "[gemini][flatpanel][unit][fake]") {
    const ShortCoverTimeout restore_default;
    gemini::set_gemini_flatpanel_cover_timeout_for_testing(milliseconds(5000));
    alpacacore::test::FakeGeminiFlatPanel fake(alpacacore::test::GeminiPanelFirmware::Pro);
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(panel_config(fake.slave_path(), gemini::FlatPanelModel::Pro)) == "107");
    fake.set_reply_delay(">O#", milliseconds(300));
    REQUIRE_NOTHROW(wrapper.open_cover());
}

namespace {

// Every watched serial node reads as removed while this lives; the pty itself stays usable.
struct NodesGone {
    alpacacore::util::NodeStatFn previous =
        alpacacore::util::node_stat_syscall_for_testing().exchange([](const char*, struct stat*) -> int {
            errno = ENOENT;
            return -1;
        });
    NodesGone() = default;
    NodesGone(const NodesGone&) = delete;
    NodesGone& operator=(const NodesGone&) = delete;
    ~NodesGone() { alpacacore::util::node_stat_syscall_for_testing().store(previous); }
};

}  // namespace

// Falsified by: gemini_flatpanel_protocol_wrapper.cpp fail_link_locked() or lose_unplugged_link() without
// disconnect_locked()
TEST_CASE("Gemini flat panel wrapper - the call that finds a lost link releases the port",
          "[gemini][flatpanel][unit][fake][link-lost]") {
    alpacacore::test::FakeGeminiFlatPanel fake;
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(panel_config(fake.slave_path(), gemini::FlatPanelModel::Pro)) == "107");
    SECTION("a command meets the dead port") {
        fake.unplug();
        CHECK(error_of([&] { wrapper.light_on(); }).first == alpacacore::AlpacaError::NotConnected);
        CHECK_FALSE(wrapper.is_connected());
    }
    SECTION("link_alive() finds the node gone") {
        const NodesGone gone;
        CHECK_FALSE(wrapper.link_alive());
        CHECK_FALSE(wrapper.is_connected());
    }
}

// Falsified by: gemini_flatpanel_protocol_wrapper.cpp release_lost_port() dropping the lock.owns_lock() test
TEST_CASE("Gemini flat panel wrapper - link_alive() leaves the port to a running exchange",
          "[gemini][flatpanel][unit][fake][link-lost]") {
    alpacacore::test::FakeGeminiFlatPanel fake;
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(panel_config(fake.slave_path(), gemini::FlatPanelModel::Pro)) == "107");
    fake.set_reply_delay(">J#", milliseconds(500));  // the exchange holds the port
    auto exchange =
        std::async(std::launch::async, [&] { return error_of([&] { (void)wrapper.get_brightness(); }).first; });
    REQUIRE(slot_wait_until([&] { return fake.count(">J#") == 1; }, milliseconds(3000)));
    const NodesGone gone;
    CHECK_FALSE(wrapper.link_alive());  // latches the loss
    CHECK_FALSE(wrapper.link_alive());  // and the next getter sees it latched
    CHECK(exchange.get() == 0);         // neither closed the port under the read
    CHECK_FALSE(wrapper.link_alive());  // the port is free now
    CHECK_FALSE(wrapper.is_connected());
}

TEST_CASE("Gemini flat panel wrapper - the reply cap includes the terminator", "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel fake(alpacacore::test::GeminiPanelFirmware::Lite);
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(panel_config(fake.slave_path(), gemini::FlatPanelModel::Lite)) == "206");
    fake.set_reply_override(">J#", "*J" + std::string(28, 'x') + "5#");
    CHECK(wrapper.get_brightness() == 5);
    fake.set_reply_override(">J#", "*J" + std::string(29, 'x') + "5#");
    const auto [code, message] = error_of([&] { (void)wrapper.get_brightness(); });
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(message == "Response too long");
}

TEST_CASE("Gemini flat panel wrapper - a firmware query that fails still connects, with no firmware",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel fake(alpacacore::test::GeminiPanelFirmware::Lite);
    fake.set_reply_override(">V#", kOverflowReply);
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    CHECK(wrapper.connect(panel_config(fake.slave_path(), gemini::FlatPanelModel::Lite)).empty());
    CHECK(wrapper.is_connected());
    wrapper.disconnect();
}

TEST_CASE("Gemini flat panel wrapper - each listed baud rate sets the line, any other falls back to 9600",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel fake(alpacacore::test::GeminiPanelFirmware::Lite);
    const std::vector<std::pair<int, speed_t>> rates = {{9600, B9600},   {19200, B19200},   {38400, B38400},
                                                        {57600, B57600}, {115200, B115200}, {4800, B9600}};
    for (const auto& [rate, speed] : rates) {
        INFO(rate);
        gemini::GeminiFlatPanelProtocolWrapper wrapper;
        auto config = panel_config(fake.slave_path(), gemini::FlatPanelModel::Lite);
        config.baud_rate = rate;
        CHECK(wrapper.connect(config) == "206");
        struct termios tty {};
        REQUIRE(tcgetattr(fake.keepalive_fd(), &tty) == 0);  // the keep-alive fd shares the driver's termios
        CHECK(cfgetospeed(&tty) == speed);
        wrapper.disconnect();
    }
}

TEST_CASE("Gemini flat panel wrapper - a call before connect throws NotConnected", "[gemini][flatpanel][unit]") {
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    require_alpaca_error([&] { (void)wrapper.get_light_on(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Gemini flat panel wrapper - a write or read error that is not a lost link throws DriverException",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel fake(alpacacore::test::GeminiPanelFirmware::Lite);
    gemini::GeminiFlatPanelProtocolWrapper wrapper;
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    REQUIRE(wrapper.connect(panel_config(fake.slave_path(), gemini::FlatPanelModel::Lite)) == "206");
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));

    // ">S#" is 3 bytes: the eventfd refuses the write with EINVAL.
    auto [code, what] = error_of([&] { (void)wrapper.get_light_on(); });
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(what == "Write failed: " + alpacacore::util::errno_string(EINVAL));
    // ">B10000#" is 8 bytes: the write goes in and sets the counter, so the 1-byte reply read is EINVAL.
    std::tie(code, what) = error_of([&] { wrapper.set_brightness(10000); });
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(what == "Read failed: " + alpacacore::util::errno_string(EINVAL));
    CHECK(wrapper.link_alive());
    CHECK(wrapper.is_connected());
    wrapper.disconnect();
}

TEST_CASE("Gemini flat panel scan - by-id and raw nodes in order, a held port counted or skipped, the rest refused",
          "[gemini][flatpanel][unit][fake][scan]") {
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::FakeGeminiFlatPanel found_by_id;  // Espressif by-id name, and again as a raw ttyACM node
    alpacacore::test::FakeGeminiFlatPanel found_raw;    // a raw node whose sysfs descriptor is a CH340
    alpacacore::test::FakeGeminiFlatPanel garbage;      // answers the probe as something else
    alpacacore::test::FakeGeminiFlatPanel sibling;      // a connected flat panel holds it
    alpacacore::test::FakeGeminiFlatPanel other;        // another kind of device holds it
    alpacacore::test::FakeGeminiFlatPanel pulled;       // unplugged while the probe waits for the boot
    alpacacore::test::FakeGeminiFlatPanel not_candidate;
    alpacacore::test::FakeGeminiFlatPanel other_vendor;
    garbage.set_reply_override(">H#", "*XNotAPanel#");

    tree.add_by_id_link("usb-1a86_USB_Serial_B-if00-port0", (tree.dev() / "gone").string());
    tree.add_by_id_link("usb-1a86_USB_Serial_D-if00-port0", garbage.slave_path());
    tree.add_by_id_link("usb-1a86_USB_Serial_E-if00-port0", sibling.slave_path());
    tree.add_by_id_link("usb-1a86_USB_Serial_F-if00-port0", other.slave_path());
    tree.add_by_id_link("usb-1a86_USB_Serial_G-if00-port0", pulled.slave_path());
    tree.add_by_id_link("usb-Espressif_USB_JTAG_serial_debug_unit_A-if00", found_by_id.slave_path());
    tree.add_by_id_link("usb-FTDI_FT232R_USB_UART-if00-port0", found_raw.slave_path());  // not a candidate name
    tree.add_linked_port("ttyACM0", found_by_id.slave_path(), "303a", "", "USB JTAG/serial debug unit");
    tree.add_linked_port("ttyUSB1", found_raw.slave_path(), "1a86", "", "USB Serial");
    std::filesystem::create_symlink(not_candidate.slave_path(), tree.dev() / "ttyUSB2");
    tree.add_linked_port("ttyACM1", other_vendor.slave_path(), "2341", "Arduino", "Mega 2560");

    gemini::GeminiFlatPanelProtocolWrapper holder;
    REQUIRE(holder.connect(panel_config(sibling.slave_path(), gemini::FlatPanelModel::Pro)) == "107");
    auto claim = alpacacore::util::SerialPortClaim::acquire(other.slave_path(), alpacacore::util::SerialClaimKind::Link,
                                                            "Other device");
    REQUIRE(claim.held());

    const auto pulled_before = alpacacore::test::fds_open_on(pulled.slave_path());
    std::thread pull([&] {
        // The probe has the port open and sleeps out the boot; its handshake write then meets the hangup.
        if (alpacacore::test::wait_until(
                [&] { return alpacacore::test::fds_open_on(pulled.slave_path()).size() > pulled_before.size(); },
                std::chrono::seconds(10))) {
            pulled.unplug();
        }
    });
    std::atomic<bool> wrong_tag{false};
    std::atomic<int> logged_devices{0};
    std::atomic<bool> probed_dangling_link{false};
    using Level = alpacacore::logging::LogLevel;
    alpacacore::test::CaseLogSink sink(Level::Info, [&](Level level, std::string_view tag, std::string_view message) {
        if (message.starts_with("Found ")) {
            if (tag != "Gemini") wrong_tag = true;
            ++logged_devices;
        }
        if (level == Level::Info && message.starts_with("Probing ") && message.find("USB_Serial_B") != message.npos) {
            probed_dangling_link.store(true);
        }
    });
    const auto ports = gemini::enumerate_gemini_flatpanel_ports(tree.roots());
    pull.join();

    CHECK_FALSE(wrong_tag.load());
    CHECK(logged_devices.load() == 2);
    CHECK_FALSE(probed_dangling_link.load());
    REQUIRE(ports.size() == 3);
    CHECK(ports[0].port_path == sibling.slave_path());  // counted, never probed
    CHECK(ports[1].port_path == found_by_id.slave_path());
    CHECK(ports[1].device_id == "usb-Espressif_USB_JTAG_serial_debug_unit_A-if00");
    CHECK(ports[2].port_path == found_raw.slave_path());
    CHECK(ports[2].device_id.empty());
    CHECK(found_by_id.count(">H#") == 1);  // the raw node of the same port was not probed again
    CHECK(found_raw.count(">H#") == 1);    // not through its FTDI-named by-id link
    CHECK(garbage.count(">H#") == 2);      // two attempts, neither a flat panel
    CHECK(sibling.count(">H#") == 1);      // the holder's own handshake only
    CHECK(other.count(">H#") == 0);
    CHECK(not_candidate.count(">H#") == 0);
    CHECK(other_vendor.count(">H#") == 0);
    holder.disconnect();
}

TEST_CASE("Gemini flat panel scan - the direct probe retunes the line and discards boot input",
          "[gemini][flatpanel][unit][fake][scan]") {
    PanelScanReset reset;
    gemini::set_gemini_flatpanel_scan_hooks_for_testing({});  // Exercise the default probe without a hook.
    FakeGeminiFlatPanel panel;
    struct termios tty {};
    REQUIRE(tcgetattr(panel.keepalive_fd(), &tty) == 0);
    REQUIRE(cfsetispeed(&tty, B38400) == 0);
    REQUIRE(cfsetospeed(&tty, B38400) == 0);
    tty.c_cflag |= HUPCL;
    REQUIRE(tcsetattr(panel.keepalive_fd(), TCSANOW, &tty) == 0);

    const auto before = alpacacore::test::fds_open_on(panel.slave_path());
    const auto started = std::chrono::steady_clock::now();
    std::atomic<bool> saw_open{false};
    std::atomic<bool> queued_boot_input{false};
    static std::atomic<int> pending_at_first_handshake{-1};
    pending_at_first_handshake.store(-1);
    struct RestoreWrite {
        alpacacore::util::TtyWriteFn previous;
        ~RestoreWrite() { alpacacore::util::tty_write_syscall_for_testing().store(previous); }
    } restore{alpacacore::util::tty_write_syscall_for_testing().exchange(
        [](int fd, const void* bytes, std::size_t size) -> ssize_t {
            int waiting = -1;
            if (::ioctl(fd, FIONREAD, &waiting) == 0) {
                int unset = -1;
                pending_at_first_handshake.compare_exchange_strong(unset, waiting);
            }
            return ::write(fd, bytes, size);
        })};
    std::jthread inject([&] {
        saw_open.store(
            slot_wait_until([&] { return alpacacore::test::fds_open_on(panel.slave_path()).size() > before.size(); },
                            milliseconds(1000)));
        if (saw_open.load()) {
            // The probe waits two seconds for the controller to boot; put its chatter inside that window.
            std::this_thread::sleep_for(milliseconds(250));
            panel.push_unsolicited("*XBooting#");
            queued_boot_input.store(slot_wait_until(
                [&] {
                    int waiting = 0;
                    return ::ioctl(panel.keepalive_fd(), FIONREAD, &waiting) == 0 && waiting >= 10;
                },
                milliseconds(500)));
        }
    });
    const bool matched = gemini::probe_gemini_flatpanel_port(panel.slave_path());
    const auto elapsed = std::chrono::steady_clock::now() - started;
    inject.join();

    REQUIRE(saw_open.load());
    REQUIRE(queued_boot_input.load());
    CHECK(pending_at_first_handshake.load() == 0);
    CHECK(matched);
    CHECK(elapsed >= milliseconds(1800));
    CHECK(panel.count(">H#") == 1);
    REQUIRE(tcgetattr(panel.keepalive_fd(), &tty) == 0);
    CHECK(cfgetospeed(&tty) == B9600);
    CHECK((tty.c_cflag & HUPCL) == 0);
}

TEST_CASE("Gemini flat panel scan - consumes the terminator of a full-length identity reply",
          "[gemini][flatpanel][unit][fake][scan]") {
    alpacacore::test::FakeGeminiFlatPanel panel;
    std::string identity = "*HGeminiFlatPanel";
    identity.resize(30, 'X');
    identity += '#';  // the probe's 31-byte reply budget includes the terminator
    panel.set_reply_override(">H#", identity);

    CHECK(gemini::probe_gemini_flatpanel_port(panel.slave_path()));
    CHECK(panel.count(">H#") == 1);
    int waiting = -1;
    REQUIRE(ioctl(panel.keepalive_fd(), FIONREAD, &waiting) == 0);
    CHECK(waiting == 0);
}

TEST_CASE("Gemini flat panel scan - includes raw port zero and port ten", "[gemini][flatpanel][unit][fake][scan]") {
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::FakeGeminiFlatPanel first;
    alpacacore::test::FakeGeminiFlatPanel high_port;
    tree.add_linked_port("ttyUSB0", first.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyUSB10", high_port.slave_path(), "1a86", "", "USB Serial");

    const auto ports = gemini::enumerate_gemini_flatpanel_ports(tree.roots());
    REQUIRE(ports.size() == 2);
    CHECK(ports.front().port_path == first.slave_path());
    CHECK(first.count(">H#") == 1);
    CHECK(ports[1].port_path == high_port.slave_path());
    CHECK(high_port.count(">H#") == 1);
}

TEST_CASE("Gemini flat panel scan - counts every held panel in a large by-id list",
          "[gemini][flatpanel][unit][fake][scan]") {
    alpacacore::test::FakeUsbSerialTree tree;

    // A held sibling is counted without opening or probing its serial port.
    std::vector<alpacacore::util::SerialPortClaim> claims;
    std::set<std::string> expected;
    for (int i = 0; i < 64; ++i) {
        const auto index = std::to_string(i);
        const auto path = tree.add_port("panel" + index, "1a86", "", "USB Serial", "usb-CH340-panel-" + index);
        auto claim = alpacacore::util::SerialPortClaim::acquire(path, alpacacore::util::SerialClaimKind::Link,
                                                                "Gemini flat panel");
        REQUIRE(claim.held());
        claims.push_back(std::move(claim));
        expected.insert(path);
    }

    const auto ports = gemini::enumerate_gemini_flatpanel_ports(tree.roots());
    REQUIRE(ports.size() == expected.size());
    for (const auto& port : ports) {
        CHECK(expected.erase(port.port_path) == 1);
    }
    CHECK(expected.empty());
}

TEST_CASE("Gemini Flat Panel Driver - auto-detect refuses an empty scan and an index past it",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::TempLocationDir store;
    alpacacore::test::FakeGeminiFlatPanel panel(alpacacore::test::GeminiPanelFirmware::Lite);
    std::vector<gemini::GeminiFlatPanelPortInfo> found;
    gemini::GeminiFlatPanelScanHooks hooks;
    hooks.enumerate = [&] { return found; };
    gemini::set_gemini_flatpanel_scan_hooks_for_testing(std::move(hooks));
    PanelScanReset reset;

    for (const bool v2 : {false, true}) {
        INFO(v2);
        auto driver =
            v2 ? gemini::create_gemini_flatpanel_v2_by_index(0, 1) : gemini::create_gemini_flatpanel_by_index(0, 1);
        found.clear();
        auto [code, what] = error_of([&] { driver->set_connected(true); });
        CHECK(code == alpacacore::AlpacaError::NotConnected);
        CHECK(what == alpacacore::util::serial_auto_detect_failed_message("Gemini flat panel"));
        found.push_back({panel.slave_path(), ""});
        std::tie(code, what) = error_of([&] { driver->set_connected(true); });
        CHECK(code == alpacacore::AlpacaError::NotConnected);
        CHECK(what == "Flat panel index 1 out of range (detected 1)");
        CHECK_FALSE(driver->get_connected());
    }
    CHECK(panel.commands().empty());
}

TEST_CASE("Gemini Flat Panel Driver - a repeated Connected value changes nothing, set_brightness lights the panel",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel panel(alpacacore::test::GeminiPanelFirmware::Lite);
    auto driver = gemini::create_gemini_flatpanel(0, panel.slave_path());
    driver->set_connected(false);  // already disconnected: nothing to do
    CHECK(panel.commands().empty());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const int handshakes = panel.count(">H#");
    driver->set_connected(true);  // already connected: no second handshake
    CHECK(panel.count(">H#") == handshakes);

    driver->set_brightness(40);
    CHECK(alpacacore::test::wait_until([&] { return panel.light_on() && panel.brightness() == 40; }));
    driver->set_connected(false);
}

TEST_CASE("Gemini Flat Panel Driver - a clean connection only reports its actual disconnect",
          "[gemini][flatpanel][unit][fake]") {
    const bool pro = GENERATE(false, true);
    FakeGeminiFlatPanel panel(pro ? alpacacore::test::GeminiPanelFirmware::Pro
                                  : alpacacore::test::GeminiPanelFirmware::Lite);
    auto driver = pro ? gemini::create_gemini_flatpanel_pro(0, panel.slave_path())
                      : gemini::create_gemini_flatpanel(0, panel.slave_path());
    int disconnects = 0;
    using Level = alpacacore::logging::LogLevel;
    alpacacore::test::CaseLogSink sink(Level::Info, [&](Level level, std::string_view message) {
        if (level == Level::Info && (message == "Flat panel disconnected" || message == "Flat panel v2 disconnected")) {
            ++disconnects;
        }
    });

    driver->set_connected(false);
    CHECK(disconnects == 0);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(disconnects == 0);
    driver->set_connected(false);
    CHECK(disconnects == 1);
    driver->set_connected(false);
    CHECK(disconnects == 1);
}

TEST_CASE("Gemini Flat Panel Driver - a pending connect cannot defer disconnect of a live panel",
          "[gemini][flatpanel][unit][fake]") {
    const bool pro = GENERATE(false, true);
    FakeGeminiFlatPanel panel(pro ? alpacacore::test::GeminiPanelFirmware::Pro
                                  : alpacacore::test::GeminiPanelFirmware::Lite);
    alpacacore::test::Latch held;
    using Level = alpacacore::logging::LogLevel;
    alpacacore::test::CaseLogSink sink(Level::Trace, [&](Level, std::string_view message) {
        if (message == "run_connection_task: entry connect=true") held.block();
    });
    auto driver = pro ? gemini::create_gemini_flatpanel_pro(0, panel.slave_path())
                      : gemini::create_gemini_flatpanel(0, panel.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(alpacacore::util::is_serial_port_in_use(panel.slave_path()));

    driver->connect();
    REQUIRE(held.wait_entered());
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(panel.slave_path()));
    held.release();

    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());
    CHECK(panel.count(">H#") == 1);
}

TEST_CASE("Gemini Flat Panel Driver - calibrator commands refuse while the handshake is held",
          "[gemini][flatpanel][unit][fake]") {
    const bool pro = GENERATE(false, true);
    const bool turn_on = GENERATE(false, true);
    FakeGeminiFlatPanel panel(pro ? alpacacore::test::GeminiPanelFirmware::Pro
                                  : alpacacore::test::GeminiPanelFirmware::Lite);
    panel.set_reply_delay(">H#", milliseconds(300));
    auto driver = pro ? gemini::create_gemini_flatpanel_pro(0, panel.slave_path())
                      : gemini::create_gemini_flatpanel(0, panel.slave_path());
    alpacacore::test::ConnectHoldGate gate;
    std::atomic<int> connection_code{kNotConnected};
    std::jthread connecting(
        [&] { connection_code.store(alpacacore::test::worker_code_of([&] { driver->set_connected(true); })); });
    const bool handshake_held = gate.wait_entered(std::chrono::seconds(10));
    auto result = std::async(std::launch::async, [&] {
        return alpacacore::test::worker_code_of([&] {
            if (turn_on) {
                driver->calibrator_on(10);
            } else {
                driver->calibrator_off();
            }
        });
    });
    const bool returned_while_held = result.wait_for(milliseconds(250)) == std::future_status::ready;
    gate.release();
    connecting.join();

    REQUIRE(handshake_held);
    CHECK(connection_code.load() == 0);
    CHECK(returned_while_held);
    CHECK(result.get() == kNotConnected);
    CHECK(panel.count(">L#") == 0);
    CHECK(panel.count(">D#") == 0);
}

TEST_CASE("Gemini Flat Panel Driver - a Disconnect recorded before the connect task runs keeps the panel down",
          "[gemini][flatpanel][unit][fake]") {
    for (const bool v2 : {false, true}) {
        INFO(v2);
        alpacacore::test::FakeGeminiFlatPanel panel(v2 ? alpacacore::test::GeminiPanelFirmware::Rev2
                                                       : alpacacore::test::GeminiPanelFirmware::Lite);
        auto driver = v2 ? gemini::create_gemini_flatpanel_v2(0, panel.slave_path())
                         : gemini::create_gemini_flatpanel(0, panel.slave_path());
        // Hold the connect task at its entry log line, before it reaches set_connected(true), so the synchronous
        // disconnect below runs while the task is in flight and finds the panel down (no thread-start race).
        alpacacore::test::Latch held;
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                           [&](alpacacore::logging::LogLevel, std::string_view message) {
                                               if (message == "run_connection_task: entry connect=true") held.block();
                                           });

        driver->connect();
        REQUIRE(held.wait_entered());
        driver->set_connected(false);  // recorded for the task in flight, nothing to tear down
        held.release();
        CHECK(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
        CHECK_FALSE(driver->get_connected());
        CHECK(panel.commands().empty());  // the task consumed the disconnect and never opened the port
    }
}

TEST_CASE("Gemini Flat Panel Driver - destroying a connected panel whose disconnect throws logs it and does not throw",
          "[gemini][flatpanel][unit][fake]") {
    struct Model {
        bool v2;
        const char* disconnected;
        const char* warning;
    };
    for (const Model& m : {Model{false, "Flat panel disconnected", "Error during flat panel destruction: boom"},
                           Model{true, "Flat panel v2 disconnected", "Error during flat panel v2 destruction: boom"}}) {
        INFO(m.v2);
        alpacacore::test::FakeGeminiFlatPanel panel(m.v2 ? alpacacore::test::GeminiPanelFirmware::Rev2
                                                         : alpacacore::test::GeminiPanelFirmware::Lite);
        auto driver = m.v2 ? gemini::create_gemini_flatpanel_v2(0, panel.slave_path())
                           : gemini::create_gemini_flatpanel(0, panel.slave_path());
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        std::vector<std::string> warnings;
        bool thrown = false;
        {
            // The teardown has run when it logs; a throw there leaves the destructor's catch to report it.
            alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                               [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                                   if (message == m.disconnected && !thrown) {
                                                       thrown = true;
                                                       throw std::runtime_error("boom");
                                                   }
                                                   if (level == alpacacore::logging::LogLevel::Warn) {
                                                       warnings.emplace_back(message);
                                                   }
                                               });
            CHECK_NOTHROW(driver.reset());
        }
        CHECK(thrown);
        CHECK(std::find(warnings.begin(), warnings.end(), m.warning) != warnings.end());
        CHECK_FALSE(alpacacore::util::is_serial_port_in_use(panel.slave_path()));
    }
}

TEST_CASE("Gemini Flat Panel Slots - a cover body that throws a non-standard exception reports Error",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel panel;
    auto driver = gemini::create_gemini_flatpanel_pro(0, panel.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    std::atomic<bool> thrown{false};
    // The >O# command's trace line, on the cover body's thread, throws an int: no std::exception reaches the body.
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "Flat panel command: >O#" && !thrown.exchange(true)) {
                                               throw 7;
                                           }
                                       });
    driver->open_cover();
    CHECK(alpacacore::test::wait_until([&] { return driver->get_cover_state() == alpacacore::CoverState::Error; },
                                       std::chrono::seconds(5)));
    CHECK(thrown.load());
    CHECK(panel.count(">O#") == 0);  // the command never reached the wire
    driver->set_connected(false);
}

TEST_CASE("Gemini Flat Panel Slots - a calibrator body that throws a non-standard exception reports Error",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel panel;
    auto driver = gemini::create_gemini_flatpanel_pro(0, panel.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    alpacacore::test::ConnectHoldGate gate;  // holds the >O# reply, so the calibrator command takes the slot path
    panel.set_reply_delay(">O#", std::chrono::milliseconds(300));
    driver->open_cover();
    REQUIRE(gate.wait_entered(std::chrono::seconds(10)));
    std::atomic<bool> thrown{false};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "Flat panel command: >L#" && !thrown.exchange(true)) {
                                               throw 7;
                                           }
                                       });
    driver->calibrator_on(50);
    CHECK(driver->get_calibrator_state() == alpacacore::CalibratorState::NotReady);
    gate.release();
    CHECK(alpacacore::test::wait_until(
        [&] { return driver->get_calibrator_state() == alpacacore::CalibratorState::Error; }, std::chrono::seconds(5)));
    CHECK(thrown.load());
    CHECK_FALSE(panel.light_on());
    driver->set_connected(false);
}

TEST_CASE("Gemini Flat Panel Slots - HaltCover is not implemented and leaves a cover move reported",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel panel;
    auto driver = gemini::create_gemini_flatpanel_pro(0, panel.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    panel.set_reply_delay(">O#", milliseconds(300));
    panel.set_reply_delay(">C#", milliseconds(300));
    {
        alpacacore::test::ConnectHoldGate gate;
        driver->open_cover();
        REQUIRE(gate.wait_entered(std::chrono::seconds(10)));
        CHECK(driver->get_cover_state() == alpacacore::CoverState::Moving);

        require_alpaca_error([&] { driver->halt_cover(); }, alpacacore::AlpacaError::MethodNotImplemented);
        // The motor still runs: Moving until the panel answers that it stopped.
        CHECK(driver->get_cover_state() == alpacacore::CoverState::Moving);
        CHECK(driver->get_cover_moving());
        gate.release();
        REQUIRE(alpacacore::test::wait_until([&] { return driver->get_cover_state() == alpacacore::CoverState::Open; },
                                             std::chrono::seconds(5)));
    }
    {
        alpacacore::test::ConnectHoldGate gate;
        driver->close_cover();
        REQUIRE(gate.wait_entered(std::chrono::seconds(10)));
        CHECK(driver->get_cover_state() == alpacacore::CoverState::Moving);
        CHECK(driver->get_cover_moving());
        gate.release();
        CHECK(alpacacore::test::wait_until([&] { return driver->get_cover_state() == alpacacore::CoverState::Closed; },
                                           std::chrono::seconds(5)));
    }
    driver->set_connected(false);
}

namespace {
// Starts the cover and calibrator bodies of @p driver through @p spawn, which gets the slot's name. Call before the
// first cover or light command.
void set_slot_spawn(alpacacore::CoverCalibratorDriver& driver,
                    const std::function<std::thread(std::string_view slot, std::function<void()> body)>& spawn) {
    auto& seams = gemini::flatpanel_motorized_seams_for_testing(driver);
    seams.cover_spawn.set([spawn](std::function<void()> body) { return spawn("cover", std::move(body)); });
    seams.calibrator_spawn.set([spawn](std::function<void()> body) { return spawn("calibrator", std::move(body)); });
}
// A spawn that refuses the next thread for @p refused_slot once, as the OS does at its thread limit.
// @p skip starts of that slot run first.
void refuse_next_spawn(alpacacore::CoverCalibratorDriver& driver, const std::string& refused_slot,
                       std::atomic<int>& refusals, int skip = 0) {
    set_slot_spawn(driver, [refused_slot, &refusals, skip](std::string_view slot, std::function<void()> body) {
        if (slot == refused_slot && refusals.fetch_add(1) == skip) {
            throw std::system_error(EAGAIN, std::generic_category(), "thread refused");
        }
        return std::thread(std::move(body));
    });
}
}  // namespace

TEST_CASE("Gemini Flat Panel Slots - a cover start the OS refuses rolls back and the next start runs",
          "[gemini][flatpanel][unit][fake]") {
    std::atomic<int> refusals{0};
    alpacacore::test::FakeGeminiFlatPanel panel;
    auto driver = gemini::create_gemini_flatpanel_pro(0, panel.slave_path());
    refuse_next_spawn(*driver, "cover", refusals);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    require_alpaca_error([&] { driver->open_cover(); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_cover_moving());  // no phantom move in flight
    driver->open_cover();                     // not "already in progress"
    CHECK(alpacacore::test::wait_until([&] { return driver->get_cover_state() == alpacacore::CoverState::Open; },
                                       std::chrono::seconds(5)));
    CHECK(panel.count(">O#") == 1);
    driver->set_connected(false);
}

TEST_CASE("Gemini Flat Panel Slots - a calibrator start the OS refuses takes its command back",
          "[gemini][flatpanel][unit][fake]") {
    std::atomic<int> refusals{0};
    alpacacore::test::FakeGeminiFlatPanel panel;
    auto driver = gemini::create_gemini_flatpanel_pro(0, panel.slave_path());
    refuse_next_spawn(*driver, "calibrator", refusals);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    alpacacore::test::ConnectHoldGate gate;  // holds the >O# reply, so the calibrator command takes the slot path
    panel.set_reply_delay(">O#", std::chrono::milliseconds(300));
    driver->open_cover();
    REQUIRE(gate.wait_entered(std::chrono::seconds(10)));

    require_alpaca_error([&] { driver->calibrator_on(50); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_calibrator_changing());  // the pending count was rolled back
    gate.release();
    CHECK(alpacacore::test::wait_until([&] { return driver->get_cover_state() == alpacacore::CoverState::Open; },
                                       std::chrono::seconds(5)));
    CHECK(panel.count(">L#") == 0);  // the command never went out
    CHECK(refusals.load() == 1);
    driver->set_connected(false);
}

TEST_CASE("Gemini Flat Panel Slots - superseded drains retire while an inline command holds the wire",
          "[gemini][flatpanel][unit][fake]") {
    std::atomic<int> entered{0};
    std::atomic<int> exited{0};
    FakeGeminiFlatPanel panel;
    auto driver = connect_slot_pro(panel);
    set_slot_spawn(*driver, [&](std::string_view slot, std::function<void()> body) {
        if (slot != "calibrator") return std::thread(std::move(body));
        return std::thread([&, fn = std::move(body)] {
            entered.fetch_add(1);
            fn();
            exited.fetch_add(1);
        });
    });
    panel.set_reply_delay(">B10#", milliseconds(300));
    alpacacore::test::ConnectHoldGate gate;
    std::atomic<int> inline_code{kNotConnected};
    std::jthread inline_call(
        [&] { inline_code.store(alpacacore::test::worker_code_of([&] { driver->calibrator_on(10); })); });
    REQUIRE(gate.wait_entered(milliseconds(1500)));
    driver->calibrator_on(20);
    REQUIRE(slot_wait_until([&] { return entered.load() == 1; }, milliseconds(1000)));
    // Give the first worker time to enter its condition wait before replacing it.
    std::this_thread::sleep_for(milliseconds(75));
    driver->calibrator_on(30);
    const bool first_retired = slot_wait_until([&] { return exited.load() > 0; }, milliseconds(400));
    gate.release();
    inline_call.join();

    CHECK(first_retired);
    CHECK(inline_code.load() == 0);
    REQUIRE(slot_wait_until([&] { return !driver->get_calibrator_changing(); }, milliseconds(3000)));
    CHECK(panel.count(">B20#") == 1);
    CHECK(panel.count(">B30#") == 1);
}

TEST_CASE("Gemini Flat Panel Slots - disconnect drops a drain queued behind an inline light command",
          "[gemini][flatpanel][unit][fake]") {
    std::atomic<bool> entered{false};
    FakeGeminiFlatPanel panel;
    auto driver = connect_slot_pro(panel);
    set_slot_spawn(*driver, [&](std::string_view slot, std::function<void()> body) {
        if (slot != "calibrator") return std::thread(std::move(body));
        return std::thread([&, fn = std::move(body)] {
            entered.store(true);
            fn();
        });
    });
    panel.set_reply_delay(">B10#", milliseconds(300));
    alpacacore::test::ConnectHoldGate gate;
    std::atomic<int> inline_code{kNotConnected};
    std::jthread inline_call(
        [&] { inline_code.store(alpacacore::test::worker_code_of([&] { driver->calibrator_on(10); })); });
    REQUIRE(gate.wait_entered(milliseconds(1500)));
    driver->calibrator_on(20);
    REQUIRE(slot_wait_until([&] { return entered.load(); }, milliseconds(1000)));
    // The claimed command holds the wire; give the queued worker time to wait.
    std::this_thread::sleep_for(milliseconds(75));
    std::atomic<int> disconnect_code{kNotConnected};
    std::jthread disconnecting(
        [&] { disconnect_code.store(alpacacore::test::worker_code_of([&] { driver->set_connected(false); })); });
    const bool marked_disconnected = slot_wait_until([&] { return !driver->get_connected(); }, milliseconds(1000));
    gate.release();
    inline_call.join();
    disconnecting.join();

    CHECK(marked_disconnected);
    CHECK(disconnect_code.load() == 0);
    CHECK(inline_code.load() == 0);
    CHECK(panel.count(">B10#") == 1);
    CHECK(panel.count(">B20#") == 0);
}

TEST_CASE("Gemini Flat Panel Slots - destruction stops a waiting cover before joining Connect",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::Latch cover_worker;
    alpacacore::test::Latch light_worker;
    alpacacore::test::Latch connect_worker;
    std::atomic<bool> cover_exited{false};
    using Level = alpacacore::logging::LogLevel;
    alpacacore::test::CaseLogSink sink(Level::Trace, [&](Level, std::string_view message) {
        if (message == "run_connection_task: entry connect=true") connect_worker.block();
    });
    FakeGeminiFlatPanel panel;
    auto driver = gemini::create_gemini_flatpanel_pro(0, panel.slave_path(), 9600, clock);
    set_slot_spawn(*driver, [&](std::string_view slot, std::function<void()> body) {
        return std::thread([&, cover = slot == "cover", fn = std::move(body)] {
            (cover ? cover_worker : light_worker).block();
            fn();
            if (cover) cover_exited.store(true);
        });
    });
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    driver->open_cover();
    const bool cover_started = cover_worker.wait_entered();
    driver->calibrator_on(10);
    const bool light_started = light_worker.wait_entered();
    cover_worker.release();
    const bool cover_waited = clock.wait_for_waiters(1, milliseconds(1000));
    driver->connect();
    const bool connect_held = connect_worker.wait_entered();

    std::jthread destroy([owned = std::move(driver)]() mutable { owned.reset(); });
    const bool cover_stopped_before_connect = slot_wait_until([&] { return cover_exited.load(); }, milliseconds(1000));
    connect_worker.release();
    clock.advance(milliseconds(10000));
    light_worker.release();
    destroy.join();

    REQUIRE(cover_started);
    REQUIRE(light_started);
    REQUIRE(cover_waited);
    REQUIRE(connect_held);
    CHECK(cover_stopped_before_connect);
    CHECK(panel.count(">O#") == 0);
}

TEST_CASE("Gemini Flat Panel Slots - disconnect wakes a cover waiting for the inline light command",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    std::atomic<bool> cover_exited{false};
    FakeGeminiFlatPanel panel;
    auto driver = gemini::create_gemini_flatpanel_pro(0, panel.slave_path(), 9600, clock);
    set_slot_spawn(*driver, [&](std::string_view slot, std::function<void()> body) {
        return std::thread([&, cover = slot == "cover", fn = std::move(body)] {
            fn();
            if (cover) cover_exited.store(true);
        });
    });
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    alpacacore::test::ConnectHoldGate inline_gate;
    panel.set_reply_delay(">B10#", milliseconds(300));
    std::atomic<int> inline_code{kNotConnected};
    std::jthread inline_call(
        [&] { inline_code.store(alpacacore::test::worker_code_of([&] { driver->calibrator_on(10); })); });
    REQUIRE(inline_gate.wait_entered(milliseconds(1500)));
    driver->open_cover();
    const bool cover_waited = clock.wait_for_waiters(1, milliseconds(1000));

    std::atomic<int> disconnect_code{kNotConnected};
    std::jthread disconnecting(
        [&] { disconnect_code.store(alpacacore::test::worker_code_of([&] { driver->set_connected(false); })); });
    const bool woke_during_disconnect = slot_wait_until([&] { return cover_exited.load(); }, milliseconds(1000));
    inline_gate.release();
    clock.advance(milliseconds(10000));  // Also release the fake clock's wait after a failed assertion.
    inline_call.join();
    disconnecting.join();

    CHECK(cover_waited);
    CHECK(woke_during_disconnect);
    CHECK(inline_code.load() == 0);
    CHECK(disconnect_code.load() == 0);
    CHECK(panel.count(">O#") == 0);
}

TEST_CASE("Gemini Flat Panel Slots - disconnect fences the queued drain before joining the cover",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::Latch cover_worker;
    alpacacore::test::Latch calibrator_worker;
    std::atomic<bool> calibrator_exited{false};
    FakeGeminiFlatPanel panel;
    auto driver = connect_slot_pro(panel);
    set_slot_spawn(*driver, [&](std::string_view slot, std::function<void()> body) {
        const bool calibrator = slot == "calibrator";
        return std::thread([&, calibrator, fn = std::move(body)] {
            if (calibrator) {
                calibrator_worker.block();
                fn();
                calibrator_exited.store(true);
            } else {
                cover_worker.block();
                fn();
            }
        });
    });
    driver->open_cover();
    REQUIRE(cover_worker.wait_entered());
    driver->calibrator_on(20);
    REQUIRE(calibrator_worker.wait_entered());

    std::atomic<int> disconnect_code{kNotConnected};
    std::jthread disconnecting(
        [&] { disconnect_code.store(alpacacore::test::worker_code_of([&] { driver->set_connected(false); })); });
    const bool disconnected = slot_wait_until([&] { return !driver->get_connected(); }, milliseconds(750));
    // Cover cancellation is joining the held worker, so the light slot has
    // not been cancelled yet. It must exit because the driver is stopping.
    calibrator_worker.release();
    const bool exited_during_cover_join = slot_wait_until([&] { return calibrator_exited.load(); }, milliseconds(500));
    cover_worker.release();
    disconnecting.join();

    REQUIRE(disconnected);
    CHECK(exited_during_cover_join);
    CHECK(disconnect_code.load() == 0);
    CHECK(panel.count(">B20#") == 0);
}

TEST_CASE("Gemini Flat Panel Slots - disconnect drops a drain queued behind an active drain",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::Latch first_worker;
    std::atomic<int> entered{0};
    FakeGeminiFlatPanel panel;
    auto driver = connect_slot_pro(panel);
    set_slot_spawn(*driver, [&](std::string_view slot, std::function<void()> body) {
        if (slot != "calibrator") return std::thread(std::move(body));
        return std::thread([&, fn = std::move(body)] {
            if (entered.fetch_add(1) == 0) first_worker.block();
            fn();
        });
    });
    panel.set_reply_delay(">B5#", milliseconds(300));
    panel.set_reply_delay(">B10#", milliseconds(300));
    {
        alpacacore::test::ConnectHoldGate inline_gate;
        std::atomic<int> inline_code{kNotConnected};
        std::jthread inline_call(
            [&] { inline_code.store(alpacacore::test::worker_code_of([&] { driver->calibrator_on(5); })); });
        REQUIRE(inline_gate.wait_entered(milliseconds(1500)));
        // Queue the first worker behind the held inline light command. Once
        // queued, its own latch keeps it from taking the wire until B5 finishes.
        driver->calibrator_on(10);
        REQUIRE(first_worker.wait_entered());
        inline_gate.release();
        inline_call.join();
        REQUIRE(inline_code.load() == 0);
    }
    alpacacore::test::ConnectHoldGate gate;
    first_worker.release();
    REQUIRE(gate.wait_entered(milliseconds(1500)));

    driver->calibrator_on(20);
    REQUIRE(slot_wait_until([&] { return entered.load() == 2; }, milliseconds(1000)));
    std::this_thread::sleep_for(milliseconds(75));  // The second worker reaches the drain wait.
    std::atomic<int> disconnect_code{kNotConnected};
    std::jthread disconnecting(
        [&] { disconnect_code.store(alpacacore::test::worker_code_of([&] { driver->set_connected(false); })); });
    const bool disconnected = slot_wait_until([&] { return !driver->get_connected(); }, milliseconds(1000));
    gate.release();
    disconnecting.join();

    REQUIRE(disconnected);
    CHECK(disconnect_code.load() == 0);
    CHECK(panel.count(">B10#") == 1);
    CHECK(panel.count(">B20#") == 0);
}

TEST_CASE("Gemini Flat Panel Slots - a refused calibrator start rolls back only its own command",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::Latch first_worker;
    std::atomic<int> starts{0};
    FakeGeminiFlatPanel panel;
    auto driver = connect_slot_pro(panel);
    set_slot_spawn(*driver, [&](std::string_view slot, std::function<void()> body) {
        if (slot != "calibrator") return std::thread(std::move(body));
        if (starts.fetch_add(1) != 0) {
            throw std::system_error(EAGAIN, std::generic_category(), "thread refused");
        }
        return std::thread([&, fn = std::move(body)] {
            first_worker.block();  // Keep both entries queued until the second start is refused.
            fn();
        });
    });
    alpacacore::test::ConnectHoldGate gate;
    panel.set_reply_delay(">O#", milliseconds(300));
    driver->open_cover();
    REQUIRE(gate.wait_entered(std::chrono::seconds(10)));

    driver->calibrator_on(10);
    REQUIRE(first_worker.wait_entered());
    const auto [code, message] = error_of([&] { driver->calibrator_on(20); });
    first_worker.release();
    gate.release();

    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(message.find("thread refused") != std::string::npos);
    REQUIRE(slot_wait_until([&] { return !driver->get_calibrator_changing(); }, milliseconds(3000)));
    CHECK(driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(driver->get_brightness() == 10);
    CHECK(panel.count(">B10#") == 1);
    CHECK(panel.count(">B20#") == 0);
}

TEST_CASE("Gemini Flat Panel Slots - a refused calibrator start wakes the waiting cover",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::Latch cover_worker;
    alpacacore::test::FakeTaskClock clock;
    FakeGeminiFlatPanel panel;
    auto driver = gemini::create_gemini_flatpanel_pro(0, panel.slave_path(), 9600, clock);
    set_slot_spawn(*driver, [&](std::string_view slot, std::function<void()> body) {
        if (slot == "calibrator") {
            throw std::system_error(EAGAIN, std::generic_category(), "thread refused");
        }
        return std::thread([&, fn = std::move(body)] {
            cover_worker.block();
            fn();
        });
    });
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->open_cover();
    REQUIRE(cover_worker.wait_entered());

    bool cover_parked = false;
    gemini::flatpanel_motorized_seams_for_testing(*driver).calibrator_queued.set([&] {
        cover_worker.release();
        // The cover parks on the task clock while the calibrator entry is pending.
        cover_parked = clock.wait_for_waiters(1, milliseconds(1000));
    });
    const auto [code, message] = error_of([&] { driver->calibrator_on(20); });
    const bool woke_without_tick = slot_wait_until([&] { return panel.count(">O#") == 1; }, milliseconds(1000));
    clock.advance(milliseconds(5000));  // Let the mutated waiter exit before destruction.

    REQUIRE(cover_parked);
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(message.find("thread refused") != std::string::npos);
    CHECK(woke_without_tick);
    CHECK(panel.count(">L#") == 0);
}

TEST_CASE("Gemini Flat Panel Slots - a refused calibrator start whose command a running drain took succeeds",
          "[gemini][flatpanel][unit][fake]") {
    std::atomic<int> calibrator_starts{0};
    alpacacore::test::FakeGeminiFlatPanel panel;
    auto driver = gemini::create_gemini_flatpanel_pro(0, panel.slave_path());
    refuse_next_spawn(*driver, "calibrator", calibrator_starts,
                      /*skip=*/1);  // the first body starts, the second is refused
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    alpacacore::test::ConnectHoldGate gate;  // holds the >O# reply, so both commands take the slot path
    panel.set_reply_delay(">O#", std::chrono::milliseconds(300));
    driver->open_cover();
    REQUIRE(gate.wait_entered(std::chrono::seconds(10)));
    driver->calibrator_on(10);  // queued; its body waits for the port

    // The second command is queued and its start not yet made: let the cover finish, so the running body
    // drains both commands, then the start is refused with nothing left in the queue to take back.
    std::atomic<bool> drained{false};
    gemini::flatpanel_motorized_seams_for_testing(*driver).calibrator_queued.set([&] {
        gate.release();
        drained.store(alpacacore::test::wait_until([&] { return panel.count(">B20#") == 1; }, std::chrono::seconds(5)));
    });
    CHECK_NOTHROW(driver->calibrator_on(20));
    CHECK(drained.load());
    CHECK(calibrator_starts.load() == 2);
    CHECK(alpacacore::test::wait_until(
        [&] { return driver->get_calibrator_state() == alpacacore::CalibratorState::Ready; }, std::chrono::seconds(5)));
    CHECK(panel.brightness() == 20);
    driver->set_connected(false);
}

TEST_CASE("Gemini Flat Panel Slots - a replaced calibrator worker leaves the next command for its successor",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel panel;
    alpacacore::test::Latch first_write;
    std::thread::id first_writer, second_writer;
    std::atomic<bool> false_calibrator_warning{false};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "Flat panel command: >B10#") {
                                               first_writer = std::this_thread::get_id();
                                               first_write.block();
                                           }
                                           if (message == "Flat panel command: >B20#") {
                                               second_writer = std::this_thread::get_id();
                                           } else if (message.starts_with("Flat panel v2 calibrator command failed:")) {
                                               false_calibrator_warning.store(true);
                                           }
                                       });
    auto driver = connect_slot_pro(panel);
    alpacacore::test::ConnectHoldGate cover;
    panel.set_reply_delay(">O#", std::chrono::milliseconds(300));
    driver->open_cover();
    REQUIRE(cover.wait_entered(std::chrono::seconds(5)));
    driver->calibrator_on(10);  // the cover owns the port, so this command needs a worker
    cover.release();
    REQUIRE(first_write.wait_entered());
    driver->calibrator_on(20);  // replace the worker while it is sending the first command
    first_write.release();
    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_calibrator_changing(); }));
    CHECK(panel.brightness() == 20);
    driver.reset();  // join both workers before reading their identities
    REQUIRE(first_writer != std::thread::id{});
    REQUIRE(second_writer != std::thread::id{});
    CHECK(first_writer != second_writer);
    CHECK_FALSE(false_calibrator_warning.load());
}

// Falsified by: gemini_flatpanel_protocol_wrapper.cpp:691 delete the link_lost_at_.note(clock_.now()) call (no stamp
// at the loss); gemini_flatpanel_protocol_wrapper.cpp:412 delete the link_lost_at_.consume() call (the relink keeps the
// stamp). Both the Lite and the Pro driver run the case.
TEST_CASE("Gemini Flat Panel - a lost link is stamped once on the task clock and the next Connect clears it",
          "[gemini][flatpanel][unit][fake][link-lost]") {
    const bool pro = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;  // before the driver, which waits on it
    FakeGeminiFlatPanel panel;
    FakeGeminiFlatPanel replugged;
    FakeGeminiFlatPanel replugged_again;
    ReplugPort port(panel);
    auto driver = pro ? alpacacore::vendor::gemini::create_gemini_flatpanel_pro(0, port.path.string(), 9600, clock)
                      : alpacacore::vendor::gemini::create_gemini_flatpanel(0, port.path.string(), 9600, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(alpacacore::vendor::gemini::consume_link_lost_at_for_testing(*driver).has_value());

    const auto lost_at = clock.now();
    panel.unplug();  // the command's node check finds the pull before any write
    require_alpaca_error([&] { driver->calibrator_on(10); }, kNotConnected);
    REQUIRE_FALSE(driver->get_connected());
    clock.advance(std::chrono::minutes(5));
    require_alpaca_error([&] { driver->calibrator_on(10); }, kNotConnected);  // a second failure while lost
    CHECK(alpacacore::vendor::gemini::consume_link_lost_at_for_testing(*driver) == lost_at);

    // A loss that stands unconsumed is cleared by the relink's Connect.
    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    replugged.unplug();
    require_alpaca_error([&] { driver->calibrator_on(10); }, kNotConnected);
    REQUIRE_FALSE(driver->get_connected());
    port.replug(replugged_again);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(alpacacore::vendor::gemini::consume_link_lost_at_for_testing(*driver).has_value());
    REQUIRE_NOTHROW(driver->set_connected(false));
}

namespace {

// Decision 0009 rule 5: after a loss, a Disconnect that meets a held reconnect is recorded against it and still tears
// down, because the raw connected_ stays true over a lost link; the reconnect then finds it at entry and stays down.
void require_recorded_disconnect_ends_fault(alpacacore::CoverCalibratorDriver& driver,
                                            const alpacacore::util::TestSpawn& connection_spawn,
                                            FakeGeminiFlatPanel& panel) {
    alpacacore::test::Latch held;
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    panel.unplug();
    require_alpaca_error([&] { driver.calibrator_on(10); }, kNotConnected);  // the write meets the dead port
    REQUIRE_FALSE(driver.get_connected());
    REQUIRE_FALSE(driver.get_link_fault().empty());

    connection_spawn.set([&held](std::function<void()> body) {
        return std::thread([&held, body = std::move(body)] {
            held.block();
            body();
        });
    });
    driver.connect();
    REQUIRE(held.wait_entered());  // the injected spawn runs the task, not the base's own thread
    driver.set_connected(false);
    CHECK(driver.get_link_fault().empty());
    held.release();
    REQUIRE(alpacacore::test::wait_until([&] { return !driver.get_connecting(); }));
    CHECK_FALSE(driver.get_connected());
    CHECK(driver.get_link_fault().empty());
}

}  // namespace

// Falsified by: gemini_flatpanel_driver.cpp GeminiFlatPanelDriver::set_connected passing `false` instead of
// `connected_.load()` to record_disconnect_if_connect_in_flight, so the recorded Disconnect returns before the
// teardown.
TEST_CASE("Gemini Flat Panel Lite - a Disconnect recorded against a reconnect ends the kept fault",
          "[gemini][flatpanel][unit][fake][link-lost]") {
    FakeGeminiFlatPanel panel;
    ReplugPort port(panel);
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, port.path.string(), 9600);
    require_recorded_disconnect_ends_fault(
        *driver, alpacacore::vendor::gemini::flatpanel_lite_seams_for_testing(*driver).connection_spawn, panel);
}

// Falsified by: gemini_flatpanel_driver.cpp GeminiFlatPanelV2Driver::set_connected passing `false` instead of
// `connected_.load()` to record_disconnect_if_connect_in_flight, so the recorded Disconnect returns before the
// teardown.
TEST_CASE("Gemini Flat Panel Slots - a Disconnect recorded against a reconnect ends the kept fault",
          "[gemini][flatpanel][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // before the driver, which waits on it
    FakeGeminiFlatPanel panel;
    ReplugPort port(panel);
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_pro(0, port.path.string(), 9600, clock);
    require_recorded_disconnect_ends_fault(
        *driver, alpacacore::vendor::gemini::flatpanel_motorized_seams_for_testing(*driver).connection_spawn, panel);
}

// Each access function documents std::bad_cast for any other driver (Mull run 50470332417), the other panel included.
// Falsified by: gemini_flatpanel_driver.cpp flatpanel_lite_seams_for_testing() or
// flatpanel_motorized_seams_for_testing() dropping the reference cast's bad_cast throw, so it reaches seams() through a
// null driver.
TEST_CASE("Gemini flat panel - the connection spawn seam refuses another driver", "[gemini][flatpanel][unit]") {
    alpacacore::test::ForeignCoverCalibrator foreign;
    CHECK_THROWS_AS(alpacacore::vendor::gemini::flatpanel_lite_seams_for_testing(foreign), std::bad_cast);
    CHECK_THROWS_AS(alpacacore::vendor::gemini::flatpanel_motorized_seams_for_testing(foreign), std::bad_cast);
    const auto lite = alpacacore::vendor::gemini::create_gemini_flatpanel(0, "/dev/null", 9600);
    const auto pro = alpacacore::vendor::gemini::create_gemini_flatpanel_pro(0, "/dev/null", 9600);
    CHECK_THROWS_AS(alpacacore::vendor::gemini::flatpanel_lite_seams_for_testing(*pro), std::bad_cast);
    CHECK_THROWS_AS(alpacacore::vendor::gemini::flatpanel_motorized_seams_for_testing(*lite), std::bad_cast);
}
