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
#include <alpacacore/vendor/wandererastro/wandererastro_covercalibrator_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <functional>
#include <optional>
#include <string_view>
#include <variant>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "pty_responder.h"

namespace {

using alpacacore::test::require_alpaca_error;

}  // namespace

TEST_CASE("WandererAstro CoverCalibrator Driver - Defaults", "[wandererastro][covercalibrator][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, "/dev/ttyUSB0");

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::CoverCalibrator);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "WandererAstro WandererCover V4");
    // MaxBrightness is a property: disconnected it refuses (issue #1478), the value is read connected.
    require_alpaca_error([&]() { (void)driver->get_max_brightness(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("WandererAstro CoverCalibrator Driver - Device metadata", "[wandererastro][covercalibrator][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(3, "/dev/ttyUSB0");

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "WandererAstro WandererCover V4 CoverCalibrator Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore WandererAstro CoverCalibrator Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 2);
    CHECK(driver->get_unique_id() == "WANDERERASTRO_COVERCALIBRATOR_3");
}

TEST_CASE("WandererAstro CoverCalibrator Driver - Firmware unavailable when disconnected",
          "[wandererastro][covercalibrator][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, "/dev/ttyUSB0");

    // Firmware is read from the streamed status frame, so it is only known while
    // connected. Disconnected, the web UI shows no firmware row.
    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_device_firmware() == std::nullopt);
}

TEST_CASE("WandererAstro CoverCalibrator Driver - Not connected throws", "[wandererastro][covercalibrator][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, "/dev/ttyUSB0");

    // Every property/method that needs a live link must throw NotConnected
    // (0x407) so ConformU sees the correct Alpaca error number.
    require_alpaca_error([&]() { driver->get_brightness(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_calibrator_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_calibrator_changing(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_cover_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_cover_moving(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->calibrator_off(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->open_cover(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->close_cover(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->halt_cover(); }, alpacacore::AlpacaError::NotConnected);
    // A valid-brightness CalibratorOn passes range validation, then trips on the
    // connection check.
    require_alpaca_error([&]() { driver->calibrator_on(128); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("WandererAstro CoverCalibrator Driver - Unsupported actions", "[wandererastro][covercalibrator][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, "/dev/ttyUSB0");

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&]() { (void)driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { (void)driver->command_bool("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { (void)driver->command_string("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);

    require_alpaca_error([&]() { driver->action("noop", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("WandererAstro CoverCalibrator Driver - Calibrator capabilities", "[wandererastro][covercalibrator][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(2, "/dev/ttyUSB0");

    // MaxBrightness reflects the WandererCover PWM range, but a disconnected read refuses (issue #1478).
    require_alpaca_error([&]() { (void)driver->get_max_brightness(); }, alpacacore::AlpacaError::NotConnected);

    // set_brightness shares CalibratorOn's validation: a valid value falls
    // through to the connection check, an invalid one is rejected up front.
    require_alpaca_error([&]() { driver->set_brightness(10); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_brightness(-5); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("WandererAstro CoverCalibrator Driver - Value range validation", "[wandererastro][covercalibrator][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, "/dev/ttyUSB0");

    // Out-of-range brightness must throw InvalidValue (0x401), not normalize.
    require_alpaca_error([&]() { driver->calibrator_on(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->calibrator_on(256); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->calibrator_on(1000); }, alpacacore::AlpacaError::InvalidValue);

    // In-range boundary values are accepted by validation, then hit NotConnected.
    require_alpaca_error([&]() { driver->calibrator_on(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->calibrator_on(255); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("WandererAstro CoverCalibrator Driver - State machine", "[wandererastro][covercalibrator][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, "/dev/ttyUSB0");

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

TEST_CASE("WandererAstro CoverCalibrator Driver - HaltCover is implemented", "[wandererastro][covercalibrator][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, "/dev/ttyUSB0");

    // ASCOM requires HaltCover to function on a cover-capable device, so it must
    // NOT throw NotImplemented. With no hardware it requires a connection and
    // therefore reports NotConnected (0x407) rather than MethodNotImplemented.
    require_alpaca_error([&]() { driver->halt_cover(); }, alpacacore::AlpacaError::NotConnected);
}

// ---------------------------------------------------------------------------
// Issue #237: a device that stops streaming must not be served from the cache
// forever. Wire-level over a pty-backed streamer (fake_serial_streamer.h).
// ---------------------------------------------------------------------------

#include <chrono>
#include <thread>

#include "fake_serial_streamer.h"
#include "fake_task_clock.h"
#include "wandererastro_streamer_helpers.h"

namespace {

using alpacacore::test::wanderer::advance_one_pass;
using alpacacore::test::wanderer::drain_after_mute;

template <typename Pred>
bool wait_until_cover(Pred pred, std::chrono::milliseconds limit) {
    const auto deadline = std::chrono::steady_clock::now() + limit;
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return pred();
}

}  // namespace

// <model>A<fw>A<closePos>A<openPos>A<curPos>A<voltage>A<brightness>A<dew>A<asiair>
const char* const kCoverFrame = "WandererCoverV4ProA20240301A10.0A270.0A10.0A12.5A0A0A0\n";

TEST_CASE("WandererAstro CoverCalibrator Driver - Silent link reads Unknown and refuses commands (issue #237)",
          "[wandererastro][covercalibrator][unit][fake]") {
    using alpacacore::CalibratorState;
    using alpacacore::CoverState;
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(300));
    std::atomic<int> restorations{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.starts_with("WandererCover: serial link restored"))
                                               ++restorations;
                                       });
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, cover.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_cover_state() == CoverState::Closed);
    CHECK(driver->get_calibrator_state() == CalibratorState::Off);
    CHECK(driver->get_brightness() == 0);
    CHECK(driver->get_max_brightness() == 255);
    driver->calibrator_on(100);
    CHECK(driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(driver->get_brightness() == 100);

    cover.set_muted(true);
    REQUIRE(drain_after_mute(cover, clock));
    // The 10 s limit is inclusive: exactly 10 s of silence still serves the cache.
    REQUIRE(advance_one_pass(clock, std::chrono::seconds(10)));
    CHECK(driver->get_cover_state() == CoverState::Closed);
    CHECK(driver->get_brightness() == 100);
    // One millisecond more latches the fault.
    REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(1)));
    const auto sent_before = cover.commands().size();
    CHECK(driver->get_cover_state() == CoverState::Unknown);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault() == "no status frame for 10 s");
    CHECK_FALSE(driver->get_cover_moving());
    // The panel is unreachable: its commanded state is no longer known to hold.
    CHECK(driver->get_calibrator_state() == CalibratorState::Unknown);
    require_alpaca_error([&]() { (void)driver->get_brightness(); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&]() { driver->open_cover(); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&]() { driver->close_cover(); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&]() { driver->halt_cover(); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&]() { driver->calibrator_on(50); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&]() { driver->calibrator_off(); }, alpacacore::AlpacaError::DriverException);
    // Nothing went on the wire while faulted, across all six refused calls.
    REQUIRE(cover.wait_for_quiet(std::chrono::seconds(5)));  // the streamer has read whatever was written
    CHECK_FALSE(cover.received("1001"));
    CHECK(cover.commands().size() == sent_before);

    CHECK(restorations.load() == 0);
    cover.set_muted(false);
    CHECK(wait_until_cover([&] { return driver->get_cover_state() == CoverState::Closed; },
                           std::chrono::milliseconds(3000)));
    CHECK(driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(driver->get_brightness() == 100);
    CHECK(driver->get_link_fault().empty());
    CHECK(restorations.load() == 1);

    cover.set_muted(true);
    REQUIRE(drain_after_mute(cover, clock));
    REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(10001)));
    REQUIRE_FALSE(driver->get_link_fault().empty());
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(driver->get_link_fault().empty());
}

// #508 item 1: a saved serial entry with an empty portPath is registered so it stays listed; its
// connect refuses in words the operator can act on instead of opening "" or auto-detecting.
TEST_CASE("WandererAstro CoverCalibrator Driver - Connect with empty serial port names portPath",
          "[wandererastro][covercalibrator][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, "");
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

// ---------------------------------------------------------------------------
// Issue #1202: the cover opens its port through util::SerialLink, so a port
// another device holds is refused untouched, its own claim is released on
// disconnect, a retuned port cannot hang Disconnect, and a link-fault latch
// puts back line settings another program changed.
// ---------------------------------------------------------------------------

#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>

#include "wandererastro_serial_ownership_helpers.h"

TEST_CASE("WandererAstro CoverCalibrator Driver - Refuses a port another device holds (issue #1202)",
          "[wandererastro][covercalibrator][serial][issue1202]") {
    namespace util = alpacacore::util;
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(300));
    const speed_t before = alpacacore::test::wanderer::line_speed(cover.keepalive_fd());
    auto claim = util::SerialPortClaim::acquire(cover.slave_path(), util::SerialClaimKind::Link, "Other device");
    REQUIRE(claim);

    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, cover.slave_path());
    const std::string error = alpacacore::test::wanderer::connect_error([&] { driver->set_connected(true); });
    CHECK(error.find("Other device") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    // Refused before the open: the holder's line settings are untouched.
    CHECK(alpacacore::test::wanderer::line_speed(cover.keepalive_fd()) == before);
}

TEST_CASE("WandererAstro CoverCalibrator Driver - Holds its port while connected and releases it (issue #1202)",
          "[wandererastro][covercalibrator][serial][issue1202]") {
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(300));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, cover.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(alpacacore::util::is_serial_port_in_use(cover.slave_path()));
    driver->set_connected(false);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(cover.slave_path()));
    // TIOCEXCL and the claim are both gone: the same port connects again.
    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("WandererAstro CoverCalibrator Driver - Disconnect returns after the port is retuned to VMIN=1 (issue #1202)",
          "[wandererastro][covercalibrator][serial][issue1202]") {
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(300));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, cover.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // A silent link under a blocking-read retune: a VTIME-paced reader would
    // park in read() and never see its stop flag.
    cover.set_muted(true);
    REQUIRE(cover.wait_for_quiet(std::chrono::seconds(5)));
    alpacacore::test::wanderer::retune_to_blocking_read(cover.keepalive_fd());
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));

    CHECK(alpacacore::test::wanderer::returns_within([&] { driver->set_connected(false); }, std::chrono::seconds(3),
                                                     [&] { cover.set_muted(false); }));
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("WandererAstro CoverCalibrator Driver - Link fault restores retuned line settings (issue #1202)",
          "[wandererastro][covercalibrator][serial][issue1202]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(50));
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, cover.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(alpacacore::test::wanderer::line_speed(cover.keepalive_fd()) == B19200);

    // Bytes keep arriving but no frame parses (the wrong baud's garbage), so no
    // read ever times out and tty_read()'s own restore never runs.
    cover.set_frame("garbage\n");
    REQUIRE(alpacacore::test::wanderer::wait_for_frames(cover, 1));
    alpacacore::test::wanderer::set_line_speed(cover.keepalive_fd(), B9600);
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    REQUIRE(alpacacore::test::wanderer::line_speed(cover.keepalive_fd()) == B9600);

    REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(10001)));
    CHECK(wait_until_cover([&] { return !driver->get_link_fault().empty(); }, std::chrono::milliseconds(2000)));
    CHECK(wait_until_cover([&] { return alpacacore::test::wanderer::line_speed(cover.keepalive_fd()) == B19200; },
                           std::chrono::milliseconds(2000)));
    driver->set_connected(false);
}

// #2204: Falsified by: wandererastro_protocol_wrapper.cpp kModelPrefix naming only the V4 cover.
TEST_CASE("WandererAstro CoverCalibrator Driver - another cover version connects under a generic name (#2204)",
          "[wandererastro][covercalibrator][unit][fake]") {
    alpacacore::test::FakeSerialStreamer cover("WandererCoverV5A20240301A10.0A270.0A10.0A12.5A0A0A0\n",
                                               std::chrono::milliseconds(50));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, cover.slave_path());
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_name() == "WandererAstro Cover Calibrator");
    driver->set_connected(false);
}

// #2204: Falsified by: wandererastro_protocol_wrapper.cpp parse_status_line() dropping the family prefix check.
TEST_CASE("WandererAstro CoverCalibrator Driver - a frame from another product is refused (#2204)",
          "[wandererastro][covercalibrator][unit][fake]") {
    alpacacore::test::FakeSerialStreamer other("OtherDeviceA20240301A10.0A270.0A10.0A12.5A0A0A0\n",
                                               std::chrono::milliseconds(50));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, other.slave_path());
    CHECK_THROWS_AS(driver->set_connected(true), alpacacore::AlpacaException);
    CHECK_FALSE(driver->get_connected());
}

// ---------------------------------------------------------------------------
// Issue #3380: a cover move that never arrives is a failed move (ascom-contract.instructions.md, "A failed async
// operation body keeps its error"): CoverState Error and CoverMoving false after kMoveTimeout (120 s), kept until the
// next cover command or a reconnect. The fake keeps streaming the closed angle, so an Open never arrives.
// ---------------------------------------------------------------------------

namespace {

const char* const kCoverOpenFrame = "WandererCoverV4ProA20240301A10.0A270.0A270.0A12.5A0A0A0\n";

// Steps virtual time by @p total in 5 s steps (under the 10 s silence limit), letting fresh frames land at each
// new time so the link stays healthy and only the stuck move is under test.
void step_with_frames(alpacacore::test::FakeTaskClock& clock, std::chrono::seconds total) {
    for (auto t = std::chrono::seconds(0); t < total; t += std::chrono::seconds(5)) {
        REQUIRE(advance_one_pass(clock, std::chrono::seconds(5)));
        std::this_thread::sleep_for(std::chrono::milliseconds(100));  // frames every 50 ms
    }
}

// Connects, opens, and waits out the move bound: the driver reads Error.
void fail_an_open(alpacacore::CoverCalibratorDriver& driver, alpacacore::test::FakeTaskClock& clock) {
    driver.set_connected(true);
    REQUIRE(driver.get_cover_state() == alpacacore::CoverState::Closed);
    driver.open_cover();
    step_with_frames(clock, std::chrono::seconds(125));
    REQUIRE(driver.get_link_fault().empty());
    REQUIRE(driver.get_cover_state() == alpacacore::CoverState::Error);
}

}  // namespace

// #3380: Falsified by: wandererastro_covercalibrator_driver.cpp cover_state_locked() returning Moving for an
// Opening target that has not arrived, with no time bound.
TEST_CASE("WandererAstro CoverCalibrator Driver - an Open the cover never carries out ends in CoverState Error",
          "[wandererastro][covercalibrator][unit][fake]") {
    using alpacacore::CoverState;
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(50));
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, cover.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_cover_state() == CoverState::Closed);

    driver->open_cover();
    step_with_frames(clock, std::chrono::seconds(115));
    CHECK(driver->get_cover_state() == CoverState::Moving);  // inside the bound
    CHECK(driver->get_cover_moving());
    step_with_frames(clock, std::chrono::seconds(10));
    REQUIRE(driver->get_link_fault().empty());
    CHECK(driver->get_cover_state() == CoverState::Error);
    CHECK_FALSE(driver->get_cover_moving());

    // The failure is kept even if the cover turns up at the open angle later.
    cover.set_frame(kCoverOpenFrame);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    CHECK(driver->get_cover_state() == CoverState::Error);

    // The next cover command clears it: a Close from the open angle is a fresh move.
    driver->close_cover();
    CHECK(driver->get_cover_state() == CoverState::Moving);
    driver->set_connected(false);
}

// #3380: Falsified by: wandererastro_covercalibrator_driver.cpp halt_cover() not clearing move_failed_.
TEST_CASE("WandererAstro CoverCalibrator Driver - HaltCover clears a failed cover move",
          "[wandererastro][covercalibrator][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(50));
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, cover.slave_path(), 19200, clock);
    fail_an_open(*driver, clock);
    driver->halt_cover();
    CHECK(driver->get_cover_state() == alpacacore::CoverState::Closed);
    CHECK_FALSE(driver->get_cover_moving());
    driver->set_connected(false);
}

// #3380: Falsified by: wandererastro_covercalibrator_driver.cpp set_connected(true) not clearing move_failed_.
TEST_CASE("WandererAstro CoverCalibrator Driver - reconnect clears a failed cover move",
          "[wandererastro][covercalibrator][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(50));
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, cover.slave_path(), 19200, clock);
    fail_an_open(*driver, clock);
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(driver->get_cover_state() == alpacacore::CoverState::Closed);
    driver->set_connected(false);
}

// #3380: Falsified by: wandererastro_covercalibrator_driver.cpp open_cover() not clearing move_failed_.
TEST_CASE("WandererAstro CoverCalibrator Driver - an Open clears a failed Close",
          "[wandererastro][covercalibrator][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer cover(kCoverOpenFrame, std::chrono::milliseconds(50));
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, cover.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_cover_state() == alpacacore::CoverState::Open);
    driver->close_cover();  // the fake keeps streaming the open angle, so the Close never arrives
    step_with_frames(clock, std::chrono::seconds(125));
    REQUIRE(driver->get_link_fault().empty());
    REQUIRE(driver->get_cover_state() == alpacacore::CoverState::Error);
    driver->open_cover();
    CHECK(driver->get_cover_state() == alpacacore::CoverState::Open);
    CHECK_FALSE(driver->get_cover_moving());
    driver->set_connected(false);
}

// #3380: Falsified by: wandererastro_covercalibrator_driver.cpp open_cover() not stamping command_at_ with the
// clock time of the command.
TEST_CASE("WandererAstro CoverCalibrator Driver - the move bound counts from the Open, not from the clock start",
          "[wandererastro][covercalibrator][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(50));
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, cover.slave_path(), 19200, clock);
    driver->set_connected(true);
    step_with_frames(clock, std::chrono::seconds(300));  // the clock is well past the bound before the Open
    REQUIRE(driver->get_link_fault().empty());
    driver->open_cover();
    CHECK(driver->get_cover_state() == alpacacore::CoverState::Moving);
    CHECK(driver->get_cover_moving());
    driver->set_connected(false);
}

// ---------------------------------------------------------------------------
// Decision 0009 (issue #1988): a hangup is a lost link at once, a silence fault
// standing for util::kLinkStalenessBound is one too, the loss reason is the one
// fault text until the next Connect or Disconnect, and only the client relinks.
// ---------------------------------------------------------------------------

#include <alpacacore/util/link_health.h>

namespace {

// kCoverFrame with the cover at its open angle, so a reconnect shows which cover answered.
const char* const kReplugCoverFrame = "WandererCoverV4ProA20240301A10.0A270.0A270.0A12.5A0A0A0\n";

// Every operational member answers NotConnected over a lost link, before any
// cache or fault check; the name is static and keeps answering, and
// DeviceState is the empty list.
void require_cover_lost(alpacacore::CoverCalibratorDriver& driver) {
    CHECK_FALSE(driver.get_connected());
    require_alpaca_error([&]() { (void)driver.get_cover_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver.get_cover_moving(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver.get_calibrator_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver.get_brightness(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver.get_max_brightness(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver.open_cover(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver.halt_cover(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver.calibrator_on(10); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver.get_name() == "WandererAstro WandererCover V4");
    CHECK(driver.get_device_state().empty());
}

}  // namespace

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp read_pass treating a hangup
// errno as a plain read error for the silence latch (no end of the link).
TEST_CASE(
    "WandererAstro CoverCalibrator Driver - a cable pulled with the stream running loses the link at once "
    "(#1988)",
    "[wandererastro][covercalibrator][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // never advanced: only the hangup can end the link
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(300));
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, cover.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_cover_state() == alpacacore::CoverState::Closed);
    const std::string port = cover.slave_path();  // emptied by the cut

    cover.sever_link();
    // Real time: the reader meets the hangup on its next read.
    CHECK(wait_until_cover([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    require_cover_lost(*driver);
    CHECK(driver->get_link_fault().find("Serial link lost") != std::string::npos);
    CHECK_FALSE(driver->get_device_firmware().has_value());  // the cached firmware date went with the link
    CHECK(wait_until_cover([&] { return !alpacacore::util::is_serial_port_in_use(port); },
                           std::chrono::milliseconds(2000)));
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_covercalibrator_driver.cpp get_connected returning
// connected_.load() alone.
TEST_CASE("WandererAstro CoverCalibrator Driver - a command on a pulled cable fails NotConnected (#1988)",
          "[wandererastro][covercalibrator][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // never advanced
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(300));
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, cover.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    cover.sever_link();
    // The write meets the dead port, or the reader already has: either way
    // the command is NotConnected, never DriverException.
    require_alpaca_error([&]() { driver->open_cover(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(driver->get_link_fault().empty());
    CHECK_NOTHROW(driver->set_connected(false));
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp check_link_silence never
// asking health_.fault_stale(now), so the fault stands with Connected true.
TEST_CASE("WandererAstro CoverCalibrator Driver - a silence fault standing 30 s loses the link (#1988)",
          "[wandererastro][covercalibrator][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(300));
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, cover.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string port = cover.slave_path();

    cover.set_muted(true);
    REQUIRE(drain_after_mute(cover, clock));
    REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(10001)));
    // Faulted, not lost: Connected stays true, CoverState is Unknown and commands refuse with DriverException.
    CHECK(driver->get_connected());
    CHECK(driver->get_cover_state() == alpacacore::CoverState::Unknown);
    require_alpaca_error([&]() { driver->open_cover(); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(advance_one_pass(clock, alpacacore::util::kLinkStalenessBound - std::chrono::milliseconds(1)));
    CHECK(driver->get_connected());
    require_alpaca_error([&]() { driver->open_cover(); }, alpacacore::AlpacaError::DriverException);
    CHECK(alpacacore::util::is_serial_port_in_use(port));

    // The fault has now stood for the bound: the link is lost.
    REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(1)));
    CHECK(wait_until_cover([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    require_cover_lost(*driver);
    CHECK(driver->get_link_fault().find("no status frame") != std::string::npos);
    CHECK(wait_until_cover([&] { return !alpacacore::util::is_serial_port_in_use(port); },
                           std::chrono::milliseconds(2000)));
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(driver->get_link_fault().empty());
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp disconnect not clearing
// loss_reason_, so the reason outlives the Disconnect.
TEST_CASE("WandererAstro CoverCalibrator Driver - the loss reason stays until the next Disconnect or Connect (#1988)",
          "[wandererastro][covercalibrator][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(300));
    alpacacore::test::FakeSerialStreamer replugged(kReplugCoverFrame, std::chrono::milliseconds(300));
    alpacacore::test::ReplugPort port(cover);
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, port.path.string(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_link_fault().empty());

    cover.sever_link();
    REQUIRE(wait_until_cover([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    const std::string reason = driver->get_link_fault();
    CHECK(reason.find("Serial link lost") != std::string::npos);
    clock.advance(std::chrono::minutes(5));  // nothing ages the kept reason away
    CHECK(driver->get_link_fault() == reason);

    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());

    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_covercalibrator_driver.cpp set_connected keeping
// the idempotency check `connected == connected_.load()`, so a Connect over a lost link returns as already connected.
TEST_CASE("WandererAstro CoverCalibrator Driver - a Connect over a lost link reopens without a Disconnect (#1988)",
          "[wandererastro][covercalibrator][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(300));
    alpacacore::test::FakeSerialStreamer replugged(kReplugCoverFrame, std::chrono::milliseconds(300));
    alpacacore::test::ReplugPort port(cover);
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, port.path.string(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_cover_state() == alpacacore::CoverState::Closed);

    cover.sever_link();
    REQUIRE(wait_until_cover([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));

    // No Disconnect: a Connect while the raw flag is still set must not be taken as already connected.
    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_cover_state() == alpacacore::CoverState::Open);  // the replugged cover's frame
    CHECK(driver->get_link_fault().empty());

    // A Disconnect over a lost link completes and clears the reason.
    const std::string replugged_port = replugged.slave_path();
    replugged.sever_link();
    REQUIRE(wait_until_cover([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    CHECK_FALSE(driver->get_link_fault().empty());
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(replugged_port));
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp handshake() going on past a
// pass that ended the link, so it waits out serial_timeout_s.
TEST_CASE("WandererAstro CoverCalibrator Driver - Connect fails at once when the port hangs up mid-wait (#1988)",
          "[wandererastro][covercalibrator][unit][fake][link-lost]") {
    // No frame for 60 s; the master closes 300 ms in. The connect waits up to
    // serial_timeout_s (3 s), so a connect that returns well before it saw the hangup.
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(300), std::chrono::seconds(60));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, cover.slave_path(), 19200);
    std::thread severer([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(300));  // real time: the cut lands mid-wait
        cover.sever_link();
    });
    const auto started = std::chrono::steady_clock::now();
    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    const auto elapsed = std::chrono::steady_clock::now() - started;
    severer.join();
    CHECK(elapsed < std::chrono::milliseconds(2500));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());  // a connect that never completed is not a lost session
}

namespace {
// Real time: what the case waits for is the reader thread meeting the dead fd.
template <typename Pred>
bool wait_for_2262(Pred pred, std::chrono::milliseconds limit) {
    const auto deadline = std::chrono::steady_clock::now() + limit;
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return pred();
}
}  // namespace

// Issue #2262: EBADF on the device's own fd is a lost link, as on every serial vendor (the shared util::SerialLink
// verdict). Before #2262 the wrapper said "EBADF is not one": its reader counted the read as a silent one and
// Connected kept reading true until the silence fault, then the staleness bound, caught up.
TEST_CASE("WandererAstro CoverCalibrator Driver - EBADF on the device's fd loses the link at once",
          "[wandererastro][covercalibrator][unit][fake][link-lost][issue2262]") {
    alpacacore::test::FakeTaskClock clock;  // never advanced: only the EBADF can end the link
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(300));
    const std::string port = cover.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, port, 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::make_fd_unusable(fd));  // the reader's read and a command's write both meet EBADF

    CHECK(wait_for_2262([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    CHECK(driver->get_link_fault() == "Serial link lost (errno 9)");
    CHECK(
        wait_for_2262([&] { return !alpacacore::util::is_serial_port_in_use(port); }, std::chrono::milliseconds(2000)));
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(driver->get_link_fault().empty());  // decision 0009 rule 5: a Disconnect clears the reason
}

// FakeSerialStreamer WandererCover mode (#2694): the opt-in cover_deg_per_s argument moves the frame's angle toward
// the commanded end at that rate. The ConformU factory uses the bench rate (conformu_covercalibrator_factories.h);
// this case runs ten times faster. kCoverFrame is closed at 10 degrees and opens at 270, and the driver calls either
// end reached within 10 degrees: the open travels 250 degrees before CoverState reads Open. The close may start before
// the fake reaches 270 (anywhere from 260), so it travels at least 240 degrees before CoverState reads Closed.
TEST_CASE("FakeSerialStreamer - cover mode opens and closes the cover after the travel time",
          "[wandererastro][covercalibrator][unit][fake]") {
    using std::chrono::milliseconds;
    constexpr double kDegPerSecond = 200.0;
    constexpr auto kOpenTravel = milliseconds(1250);   // 250 degrees at kDegPerSecond
    constexpr auto kCloseTravel = milliseconds(1200);  // 240 degrees at kDegPerSecond
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, milliseconds(20), milliseconds(0), milliseconds(0),
                                               kDegPerSecond);
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, cover.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_cover_state() == alpacacore::CoverState::Closed);

    // Real time: what each wait waits for is the fake's angle, which moves on the steady clock.
    auto start = std::chrono::steady_clock::now();
    driver->open_cover();
    CHECK(driver->get_cover_state() == alpacacore::CoverState::Moving);
    CHECK(wait_until_cover([&] { return driver->get_cover_state() == alpacacore::CoverState::Open; },
                           milliseconds(5000)));
    CHECK(std::chrono::steady_clock::now() - start >= kOpenTravel);

    start = std::chrono::steady_clock::now();
    driver->close_cover();
    CHECK(driver->get_cover_state() == alpacacore::CoverState::Moving);
    CHECK(wait_until_cover([&] { return driver->get_cover_state() == alpacacore::CoverState::Closed; },
                           milliseconds(5000)));
    CHECK(std::chrono::steady_clock::now() - start >= kCloseTravel);
    CHECK_NOTHROW(driver->set_connected(false));
}

// ---------------------------------------------------------------------------
// Issue #2893: every line of the WandererCover wrapper and driver, through
// fakes: the auto-detect scan over a fake /dev and sysfs tree, the wrapper's
// own guards, writes and reads that fail without losing the port, and the
// loss and connect races held at a test seam instead of a timing window.
// ---------------------------------------------------------------------------

#include <alpacacore/util/serial_io.h>
#include <alpacacore/vendor/wandererastro/wandererastro_protocol_wrapper.h>
#include <fcntl.h>
#include <unistd.h>

#include <atomic>
#include <cstdint>
#include <future>
#include <set>

#include "deferred_connect_cases.h"

namespace {

namespace wanderer = alpacacore::vendor::wandererastro;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::wait_until;

// A WandererCover frame with another firmware and a lit panel: brightness 120.
const char* const kLitCoverFrame = "WandererCoverV4ProA20250504A10.0A270.0A10.0A12.5A120A0A0\n";

wanderer::ConnectionConfig cover_config(const std::string& port, int timeout_s = 3) {
    wanderer::ConnectionConfig config;
    config.serial_port = port;
    config.serial_timeout_s = timeout_s;
    return config;
}

// The fd a connect just opened on @p port, from the fds taken before it.
int wrapper_fd(const std::string& port, const std::set<int>& before) {
    return alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
}

// Gives an eventfd stand-in a count, so the reader's next read fails with EINVAL (not a lost link).
bool make_eventfd_readable(int fd) {
    const std::uint64_t one = 1;
    return ::write(fd, &one, sizeof(one)) == static_cast<ssize_t>(sizeof(one));
}

}  // namespace

// Falsified by: treating an overlong line as the end of the Cover probe.
TEST_CASE("WandererAstro Cover scan - discovery resumes after an overlong status line",
          "[wandererastro][covercalibrator][autodetect]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeUsbSerialTree tree;
    const alpacacore::test::wanderer::ScopedScanRoots roots(wanderer::set_wanderer_cover_scan_roots_for_testing, tree);
    alpacacore::test::FakeSerialStreamer cover(std::string(257, 'x') + kCoverFrame, 20ms);
    tree.add_linked_port("ttyUSB0", cover.slave_path(), "1a86", "", "USB Serial");

    const auto found = wanderer::enumerate_wanderer_ports();
    REQUIRE(found.size() == 1);
    CHECK(found[0].port_path == cover.slave_path());
    CHECK(found[0].firmware_version == 20240301);
}

// Falsified by: wandererastro_protocol_wrapper.cpp enumerate_wanderer_ports() not adding a by-id port to `probed`,
// so its raw node is probed again and the cover is listed twice.
TEST_CASE("WandererAstro Cover scan - lists covers by-id and by raw node and skips what it must not open",
          "[wandererastro][covercalibrator][autodetect]") {
    namespace util = alpacacore::util;
    alpacacore::test::FakeUsbSerialTree tree;
    const alpacacore::test::wanderer::ScopedScanRoots roots(wanderer::set_wanderer_cover_scan_roots_for_testing, tree);
    std::string max_line = "WandererCoverV4ProA20240301A100000.0A270000.0A100000.0A12.5A0A0A0";
    max_line.resize(256, 'A');
    max_line += '\n';
    alpacacore::test::FakeSerialStreamer by_id(max_line, std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer raw(kCoverFrame, std::chrono::milliseconds(20));
    REQUIRE(alpacacore::test::wanderer::stage_stale_frame(raw,
                                                          "WandererCoverV4ProA20250504A10.0A270.0A10.0A12.5A120A0A\n"));
    alpacacore::test::FakeSerialStreamer no_descriptor(kCoverFrame, std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer unnamed(kCoverFrame, std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer ftdi(kCoverFrame, std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer wheel("WSFW368A20260124A2ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n",
                                               std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer other_held(kCoverFrame, std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer sibling(kCoverFrame, std::chrono::milliseconds(20));

    // By-id: a cover; a candidate name on a node that is no tty; a dangling link; a name that is no CH340.
    tree.add_linked_port("ttyUSB0", by_id.slave_path(), "1a86", "", "USB Serial", "usb-1a86_USB_Serial-if00-port0");
    const std::string not_a_tty = tree.add_port("ttyUSB2", "1a86", "", "USB Serial", "usb-1a86_CH340_file-if00");
    tree.add_by_id_link("usb-1a86_USB_Serial_gone-if00", (tree.dev() / "ttyUSB_gone").string());
    tree.add_by_id_link("usb-FTDI_FT232R_USB_UART-if00", unnamed.slave_path());
    // Raw nodes: another cover; an FTDI adapter; a wheel; a port another kind holds; one a connected cover holds.
    // Both endpoints respond, but the raw fallback stops before ttyUSB10.
    tree.add_linked_port("ttyUSB1", raw.slave_path(), "1a86", "", "USB2.0-Serial");
    tree.add_linked_port("ttyUSB10", unnamed.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyUSB3", ftdi.slave_path(), "0403", "FTDI", "FT232R USB UART");
    tree.add_linked_port("ttyUSB4", wheel.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyUSB5", other_held.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyUSB6", sibling.slave_path(), "1a86", "", "USB Serial");
    std::filesystem::create_symlink(no_descriptor.slave_path(), tree.dev() / "ttyUSB7");
    auto claim = util::SerialPortClaim::acquire(other_held.slave_path(), util::SerialClaimKind::Link, "Other device");
    REQUIRE(claim);
    auto connected = wanderer::create_wandererastro_covercalibrator(1, sibling.slave_path());
    connected->set_connected(true);
    REQUIRE(connected->get_connected());

    std::atomic<bool> probed_dangling{false};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (message.starts_with("Probing ") && message.find("USB_Serial_gone") != std::string_view::npos) {
                probed_dangling.store(true);
            }
        });
    const auto found = wanderer::enumerate_wanderer_ports();
    CHECK_FALSE(probed_dangling.load());
    REQUIRE(found.size() == 3);
    CHECK(found[0].port_path == by_id.slave_path());
    CHECK(found[0].device_id == "usb-1a86_USB_Serial-if00-port0");
    CHECK(found[0].model == "WandererCoverV4Pro");
    CHECK(found[0].firmware_version == 20240301);
    CHECK(found[1].port_path == raw.slave_path());
    CHECK(found[1].device_id.empty());
    CHECK(found[1].firmware_version == 20250504);
    // The connected cover keeps its place unprobed: port only.
    CHECK(found[2].port_path == sibling.slave_path());
    CHECK(found[2].model.empty());
    CHECK(found[2].firmware_version == 0);
    CHECK_FALSE(util::is_serial_port_in_use(not_a_tty));
    CHECK(connected->get_connected());  // the scan never touched the connected cover's stream
    connected->set_connected(false);
}

// Falsified by: treating a non-hangup read error as the probe's final timeout.
TEST_CASE("WandererAstro Cover scan - a transient read error does not end the probe",
          "[wandererastro][covercalibrator][autodetect]") {
    namespace util = alpacacore::util;
    alpacacore::test::FakeUsbSerialTree tree;
    const alpacacore::test::wanderer::ScopedScanRoots roots(wanderer::set_wanderer_cover_scan_roots_for_testing, tree);
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(20));
    tree.add_linked_port("ttyUSB0", cover.slave_path(), "1a86", "", "USB Serial");

    static std::atomic<int> reads{0};
    reads.store(0);
    struct RestoreRead {
        util::TtyReadFn previous;
        ~RestoreRead() { util::tty_read_syscall_for_testing().store(previous); }
    } restore{util::tty_read_syscall_for_testing().exchange([](int fd, void* buffer, std::size_t size) -> ssize_t {
        if (reads.fetch_add(1) < 2) {
            errno = EINVAL;
            return -1;
        }
        return ::read(fd, buffer, size);
    })};

    const auto found = wanderer::enumerate_wanderer_ports();
    REQUIRE(found.size() == 1);
    CHECK(reads.load() > 2);
    CHECK(found[0].port_path == cover.slave_path());
    CHECK(found[0].model == "WandererCoverV4Pro");
}

// A read the probe counts, whatever it answers: the back-off is a pace, so only a count can see it.
namespace {
std::atomic<int> g_cover_probe_reads{0};
std::atomic<bool> g_cover_probe_read_fails{false};
ssize_t counting_probe_read(int fd, void* buffer, std::size_t size) {
    g_cover_probe_reads.fetch_add(1);
    if (g_cover_probe_read_fails.load()) {
        errno = EINVAL;
        return -1;
    }
    return ::read(fd, buffer, size);
}
}  // namespace

// Falsified by: wandererastro_protocol_wrapper.cpp probe_port() breaking out on a LinkDead read instead of backing
// off until its deadline.
TEST_CASE("WandererAstro Cover scan - a port that hangs up mid-probe is read until the probe's deadline",
          "[wandererastro][covercalibrator][autodetect]") {
    namespace util = alpacacore::util;
    alpacacore::test::FakeUsbSerialTree tree;
    const alpacacore::test::wanderer::ScopedScanRoots roots(wanderer::set_wanderer_cover_scan_roots_for_testing, tree);
    // A line that is no status keeps the probe reading, so the first counted read says it is past open().
    alpacacore::test::FakeSerialStreamer cover("noise\n", std::chrono::milliseconds(20));
    const std::string port = cover.slave_path();
    tree.add_linked_port("ttyUSB0", port, "1a86", "", "USB Serial");
    g_cover_probe_reads.store(0);
    g_cover_probe_read_fails.store(false);
    struct RestoreRead {
        util::TtyReadFn previous;
        ~RestoreRead() { util::tty_read_syscall_for_testing().store(previous); }
    } restore{util::tty_read_syscall_for_testing().exchange(counting_probe_read)};

    const auto started = std::chrono::steady_clock::now();
    auto scan = std::async(std::launch::async, [] { return wanderer::enumerate_wanderer_ports(); });
    // Not the registry claim: a cut between the claim and open() leaves the probe nothing to read.
    REQUIRE(wait_until([] { return g_cover_probe_reads.load() > 0; }, std::chrono::seconds(5)));
    cover.sever_link();  // every later read of the probe fails with EIO
    const auto found = scan.get();
    CHECK(found.empty());
    // A read error is no verdict: the probe keeps its 2.5 s window open, in case the stream comes back.
    CHECK(std::chrono::steady_clock::now() - started >= std::chrono::milliseconds(2500));
}

// Falsified by: wandererastro_protocol_wrapper.cpp:154 probe_port() not backing off after a LinkDead read (`==` to `!=`
// on the LinkDead test): the loop spins on the hung-up port until the deadline.
TEST_CASE("WandererAstro Cover scan - a port that hangs up mid-probe is read at a back-off pace, not in a spin",
          "[wandererastro][covercalibrator][autodetect]") {
    namespace util = alpacacore::util;
    alpacacore::test::FakeUsbSerialTree tree;
    const alpacacore::test::wanderer::ScopedScanRoots roots(wanderer::set_wanderer_cover_scan_roots_for_testing, tree);
    // A line that is no status keeps the probe reading, so the first counted read says it is past open().
    alpacacore::test::FakeSerialStreamer cover("noise\n", std::chrono::milliseconds(20));
    const std::string port = cover.slave_path();
    tree.add_linked_port("ttyUSB0", port, "1a86", "", "USB Serial");
    g_cover_probe_reads.store(0);
    g_cover_probe_read_fails.store(false);
    struct RestoreRead {
        util::TtyReadFn previous;
        ~RestoreRead() { util::tty_read_syscall_for_testing().store(previous); }
    } restore{util::tty_read_syscall_for_testing().exchange(counting_probe_read)};

    auto scan = std::async(std::launch::async, [] { return wanderer::enumerate_wanderer_ports(); });
    // Not the registry claim: a cut between the claim and open() leaves the probe nothing to read.
    REQUIRE(wait_until([] { return g_cover_probe_reads.load() > 0; }, std::chrono::seconds(5)));
    cover.sever_link();
    CHECK(scan.get().empty());
    // A 50 ms pause per failed read over the 2.5 s window is about 50 reads; a spin makes tens of thousands.
    CHECK(g_cover_probe_reads.load() > 5);
    CHECK(g_cover_probe_reads.load() < 200);
}

// Falsified by: wandererastro_protocol_wrapper.cpp:155 probe_port() not backing off after a read error that is not a
// hangup (`==` to `!=` on the Timeout test, or `!=` to `==` on its err test): the loop spins until the deadline.
TEST_CASE("WandererAstro Cover scan - a read error that persists is retried at a back-off pace, not in a spin",
          "[wandererastro][covercalibrator][autodetect]") {
    namespace util = alpacacore::util;
    alpacacore::test::FakeUsbSerialTree tree;
    const alpacacore::test::wanderer::ScopedScanRoots roots(wanderer::set_wanderer_cover_scan_roots_for_testing, tree);
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(20));
    tree.add_linked_port("ttyUSB0", cover.slave_path(), "1a86", "", "USB Serial");
    g_cover_probe_reads.store(0);
    g_cover_probe_read_fails.store(true);
    struct RestoreRead {
        util::TtyReadFn previous;
        ~RestoreRead() { util::tty_read_syscall_for_testing().store(previous); }
    } restore{util::tty_read_syscall_for_testing().exchange(counting_probe_read)};

    CHECK(wanderer::enumerate_wanderer_ports().empty());
    CHECK(g_cover_probe_reads.load() > 5);
    CHECK(g_cover_probe_reads.load() < 200);
}

// Falsified by: wandererastro_covercalibrator_driver.cpp set_connected not assigning the auto-detected port to
// effective.serial_port, so the connect refuses an empty portPath.
TEST_CASE("WandererAstro CoverCalibrator Driver - auto-detect picks the indexed cover and names what it found",
          "[wandererastro][covercalibrator][autodetect]") {
    alpacacore::test::FakeUsbSerialTree tree;
    const alpacacore::test::wanderer::ScopedScanRoots roots(wanderer::set_wanderer_cover_scan_roots_for_testing, tree);
    auto none = wanderer::create_wandererastro_covercalibrator_by_index(0, 0);
    none->connect();
    REQUIRE(alpacacore::test::wait_connect_task_done(*none));
    CHECK(none->get_last_connect_error().find("No WandererCover found on any serial port.") != std::string::npos);
    CHECK_FALSE(none->get_connected());

    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(20));
    tree.add_linked_port("ttyUSB0", cover.slave_path(), "1a86", "", "USB Serial");
    auto second = wanderer::create_wandererastro_covercalibrator_by_index(0, 1);
    CHECK(alpaca_error_message([&] { second->set_connected(true); }, alpacacore::AlpacaError::NotConnected) ==
          "Cover index 1 out of range (detected 1)");
    auto first = wanderer::create_wandererastro_covercalibrator_by_index(0, 0);
    first->set_connected(true);
    CHECK(first->get_connected());
    CHECK(alpacacore::util::is_serial_port_in_use(cover.slave_path()));
    first->set_connected(false);
}

// Falsified by: wandererastro_protocol_wrapper.cpp land() formatting an implausible firmware date as YYYY-MM-DD.
TEST_CASE("WandererAstro Cover Protocol Wrapper - guards, a second connect and the firmware date",
          "[wandererastro][covercalibrator][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    wanderer::WandererProtocolWrapper wrapper(clock);
    // Disconnected: a command is refused by the wrapper itself, a negative brightness before anything.
    require_alpaca_error([&] { wrapper.open_cover(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { wrapper.set_brightness(-1); }, alpacacore::AlpacaError::InvalidValue);
    CHECK_FALSE(wrapper.is_connected());

    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(20));
    CHECK(wrapper.connect(cover_config(cover.slave_path())) == "WandererCoverV4Pro");
    CHECK(wrapper.is_connected());
    REQUIRE(wait_until([&] { return wrapper.get_firmware_date().has_value(); }, std::chrono::seconds(5)));
    CHECK(*wrapper.get_firmware_date() == "2024-03-01");
    require_alpaca_error([&] { wrapper.connect(cover_config(cover.slave_path())); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(wrapper.is_connected());
    wrapper.set_brightness(0);  // 0 is the off command
    REQUIRE(wait_until([&] { return cover.received("9999"); }, std::chrono::seconds(5)));
    wrapper.disconnect();
    CHECK_FALSE(wrapper.get_firmware_date().has_value());

    // A firmware integer that is no date is shown as it came.
    alpacacore::test::FakeSerialStreamer odd("WandererCoverV4ProA20241399A10.0A270.0A10.0A12.5A0A0A0\n",
                                             std::chrono::milliseconds(20));
    wrapper.connect(cover_config(odd.slave_path()));
    REQUIRE(wait_until([&] { return wrapper.get_firmware_date().has_value(); }, std::chrono::seconds(5)));
    CHECK(*wrapper.get_firmware_date() == "20241399");
    wrapper.disconnect();

    alpacacore::test::FakeSerialStreamer january("WandererCoverV4ProA20240101A10.0A270.0A10.0A12.5A0A0A0\n",
                                                 std::chrono::milliseconds(20));
    wrapper.connect(cover_config(january.slave_path()));
    CHECK(wrapper.get_firmware_date() == "2024-01-01");
    wrapper.disconnect();

    alpacacore::test::FakeSerialStreamer unset("WandererCoverV4ProA0A10.0A270.0A10.0A12.5A0A0A0\n",
                                               std::chrono::milliseconds(20));
    wrapper.connect(cover_config(unset.slave_path()));
    CHECK(wrapper.get_status().valid);
    CHECK_FALSE(wrapper.get_firmware_date().has_value());
    wrapper.disconnect();
}

// Falsified by: wandererastro_protocol_wrapper.cpp parse_status_line requiring more than the five mandatory fields.
TEST_CASE("WandererAstro Cover Protocol Wrapper - accepts optional status fields one at a time",
          "[wandererastro][covercalibrator][unit][fake]") {
    const auto optional_fields = GENERATE(0, 1, 2, 3, 4, 5);
    const std::array<std::string_view, 4> fields{"12.5", "55", "100", optional_fields == 5 ? "0" : "1"};
    std::string line = "WandererCoverV4ProA20240331A10.0A270.0A20.0";
    for (int i = 0; i < std::min(optional_fields, 4); ++i) {
        line += 'A';
        line += fields[i];
    }
    line += '\n';

    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer cover(line, std::chrono::milliseconds(20));
    {
        wanderer::WandererProtocolWrapper wrapper(clock);
        REQUIRE(wrapper.connect(cover_config(cover.slave_path(), 1)) == "WandererCoverV4Pro");
        const auto status = wrapper.get_status();
        REQUIRE(status.valid);
        CHECK(status.current_position == 20.0);
        CHECK(status.voltage == (optional_fields >= 1 ? 12.5 : 0.0));
        CHECK(status.brightness == (optional_fields >= 2 ? 55 : 0));
        CHECK(status.dew_heater == (optional_fields >= 3 ? 100 : 0));
        CHECK(status.asiair_control == (optional_fields == 4));
        CHECK(wrapper.get_firmware_date() == "2024-03-31");
    }
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(cover.slave_path()));
}

// Falsified by: wandererastro_protocol_wrapper.cpp line_parser() clearing an exactly 256-byte status line.
TEST_CASE("WandererAstro Cover Protocol Wrapper - accepts the maximum line and resynchronizes after overflow",
          "[wandererastro][covercalibrator][unit][fake]") {
    const bool overflow = GENERATE(false, true);
    std::string line = "WandererCoverV4ProA20241201A10.0A270.0A20.0A12.5A55A100A1";
    if (overflow) {
        line = std::string(257, 'X') + line;
    } else {
        line.resize(256, 'A');
    }
    line += '\n';

    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer cover(line, std::chrono::milliseconds(20));
    wanderer::WandererProtocolWrapper wrapper(clock);
    REQUIRE(wrapper.connect(cover_config(cover.slave_path(), 1)) == "WandererCoverV4Pro");
    CHECK(wrapper.get_status().brightness == 55);
    CHECK(wrapper.get_status().dew_heater == 100);
    CHECK(wrapper.get_firmware_date() == "2024-12-01");

    cover.set_frame(kCoverFrame);
    REQUIRE(wait_until([&] { return wrapper.get_status().firmware_version == 20240301; }, std::chrono::seconds(5)));
    CHECK(wrapper.get_firmware_date() == "2024-12-01");
    wrapper.disconnect();
}

// Falsified by: wandererastro_stream_session.cpp handshake() leaving an older cover status queued.
TEST_CASE("WandererAstro Cover Protocol Wrapper - Connect flushes the previous cover status",
          "[wandererastro][covercalibrator][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(20));
    REQUIRE(alpacacore::test::wanderer::stage_stale_frame(cover, kLitCoverFrame));
    wanderer::WandererProtocolWrapper wrapper(clock);
    REQUIRE(wrapper.connect(cover_config(cover.slave_path())) == "WandererCoverV4Pro");
    CHECK(wrapper.get_firmware_date() == "2025-05-04");
    CHECK(wrapper.get_status().brightness == 120);
    wrapper.disconnect();
}

// Falsified by: wandererastro_protocol_wrapper.cpp line_parser() keeping the previous line in the receive buffer.
TEST_CASE("WandererAstro Cover Protocol Wrapper - adjacent status lines publish independently",
          "[wandererastro][covercalibrator][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer cover("\n", std::chrono::milliseconds(20));
    std::atomic<bool> reading{false};
    std::atomic<int> observed_firmware{0};
    wanderer::WandererProtocolWrapper wrapper(clock);
    wrapper.set_byte_hook_for_testing([&](char byte) {
        if (byte == '\n') reading.store(true);
        if (byte == '!' && observed_firmware.load() == 0) {
            observed_firmware.store(wrapper.get_status().firmware_version);
        }
    });
    auto connected = std::async(std::launch::async, [&] { return wrapper.connect(cover_config(cover.slave_path())); });
    REQUIRE(wait_until([&] { return reading.load(); }, std::chrono::seconds(5)));
    // The marker is received after the second newline was already processed.
    cover.set_frame(std::string(kCoverFrame) + kLitCoverFrame + "!\n");
    REQUIRE(connected.get() == "WandererCoverV4Pro");
    REQUIRE(wait_until([&] { return observed_firmware.load() != 0; }, std::chrono::seconds(5)));
    CHECK(observed_firmware.load() == 20250504);
    wrapper.disconnect();
}

// Falsified by: wandererastro_protocol_wrapper.cpp parse_status_line reading the firmware with std::atoi, so a
// malformed numeric field passes as a frame.
TEST_CASE("WandererAstro Cover Protocol Wrapper - a frame with a malformed number is no status",
          "[wandererastro][covercalibrator][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    wanderer::WandererProtocolWrapper wrapper(clock);
    alpacacore::test::FakeSerialStreamer cover("WandererCoverV4ProAx20240301A10.0A270.0A10.0A12.5A0A0A0\n",
                                               std::chrono::milliseconds(20));
    CHECK(alpaca_error_message([&] { wrapper.connect(cover_config(cover.slave_path(), 1)); },
                               alpacacore::AlpacaError::NotConnected) ==
          "No WandererCover status detected on " + cover.slave_path());
    CHECK_FALSE(wrapper.get_status().valid);
    cover.set_frame(kCoverFrame);
    CHECK(wrapper.connect(cover_config(cover.slave_path())) == "WandererCoverV4Pro");
    wrapper.disconnect();
}

// Falsified by: wandererastro_covercalibrator_driver.cpp calibrator_on's catch not restoring commanded_brightness_.
TEST_CASE("WandererAstro CoverCalibrator Driver - a write or read that fails on a live port changes nothing it reports",
          "[wandererastro][covercalibrator][unit][fake]") {
    using alpacacore::CalibratorState;
    using alpacacore::CoverState;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(300));
    const std::string port = cover.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    auto driver = wanderer::create_wandererastro_covercalibrator(0, port, 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->calibrator_on(100);
    REQUIRE(driver->get_cover_state() == CoverState::Closed);
    const int fd = wrapper_fd(port, before);
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));  // a 5-byte write fails with EINVAL, a healthy port's

    const std::string failed = "Serial write failed: " + alpacacore::util::errno_string(EINVAL);
    CHECK(alpaca_error_message([&] { driver->open_cover(); }, alpacacore::AlpacaError::DriverException) == failed);
    CHECK(alpaca_error_message([&] { driver->close_cover(); }, alpacacore::AlpacaError::DriverException) == failed);
    CHECK(alpaca_error_message([&] { driver->calibrator_on(50); }, alpacacore::AlpacaError::DriverException) == failed);
    CHECK(alpaca_error_message([&] { driver->set_brightness(10); }, alpacacore::AlpacaError::DriverException) ==
          failed);
    CHECK(alpaca_error_message([&] { driver->calibrator_off(); }, alpacacore::AlpacaError::DriverException) == failed);
    CHECK(driver->get_cover_state() == CoverState::Closed);  // no move was commanded
    CHECK(driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(driver->get_brightness() == 100);
    CHECK(driver->get_connected());

    // A read that fails the same way is named in the silence fault, and the link stays up.
    REQUIRE(make_eventfd_readable(fd));
    REQUIRE(clock.wait_for_now_calls(clock.now_calls() + 2, std::chrono::seconds(5)));
    REQUIRE(alpacacore::test::wanderer::advance_one_pass(clock, std::chrono::milliseconds(10001)));
    CHECK(driver->get_link_fault().find("last read error: " + alpacacore::util::errno_string(EINVAL)) !=
          std::string::npos);
    CHECK(driver->get_connected());
    CHECK_NOTHROW(driver->set_connected(false));
}

// Falsified by: wandererastro_stream_session.cpp lose_link_locked() not clearing the cache (the frame is complete
// before the hangup, so the session publishes and its reader loses the link). Red on main for the cover: its
// failed Connect kept the frame and the firmware date.
TEST_CASE("WandererAstro Cover Protocol Wrapper - a hangup after the first frame of a Connect leaves no status behind",
          "[wandererastro][covercalibrator][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(20));
    const std::string port = cover.slave_path();
    wanderer::WandererProtocolWrapper wrapper(clock);
    std::string line;
    std::atomic<bool> cut{false};
    // On the last byte of the first whole frame, before the wrapper parses it: pull the cable.
    wrapper.set_byte_hook_for_testing([&](char ch) {
        if (cut.load()) return;
        if (ch != '\n') {
            line += ch;
            return;
        }
        if (line + '\n' == kCoverFrame) {
            cover.sever_link();
            cut.store(true);
        }
        line.clear();
    });
    // A wrapper that publishes on that frame loses the link from its reader: wait for that before Connect returns.
    std::atomic<bool> lost{false};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (!message.starts_with("Connected to WandererCoverV4Pro")) return;
            lost.store(wait_until([&] { return !wrapper.link_alive(); }, std::chrono::seconds(5)));
        });
    int code = 0;
    try {
        wrapper.connect(cover_config(port));
    } catch (const alpacacore::AlpacaException& error) {
        code = error.error_code();
    }
    CHECK((code == 0 ? lost.load() : code == alpacacore::AlpacaError::NotConnected));
    CHECK(cut.load());
    CHECK_FALSE((wrapper.is_connected() && wrapper.link_alive()));
    if (code != 0) CHECK_FALSE(wrapper.link_fault().has_value());  // a session that never started is not lost
    CHECK_FALSE(wrapper.get_status().valid);
    CHECK_FALSE(wrapper.get_firmware_date().has_value());
    wrapper.disconnect();
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
}

// Falsified by: wandererastro_covercalibrator_driver.cpp setting an invalid cover target or engaging the panel
// after a command write fails.
TEST_CASE("WandererAstro CoverCalibrator Driver - failed commands preserve an active move and an off panel",
          "[wandererastro][covercalibrator][unit][fake]") {
    const bool opening = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer cover("WandererCoverV4ProA20240301A10.0A270.0A140.0A12.5A0A0A0\n",
                                               std::chrono::milliseconds(20));
    const auto port = cover.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    auto driver = wanderer::create_wandererastro_covercalibrator(0, port, 19200, clock);
    driver->set_connected(true);
    if (opening)
        driver->open_cover();
    else
        driver->close_cover();
    REQUIRE(driver->get_cover_state() == alpacacore::CoverState::Moving);
    REQUIRE(driver->get_calibrator_state() == alpacacore::CalibratorState::Off);

    const int fd = wrapper_fd(port, before);
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));
    require_alpaca_error(
        [&] {
            if (opening)
                driver->close_cover();
            else
                driver->open_cover();
        },
        alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_cover_state() == alpacacore::CoverState::Moving);
    CHECK(driver->get_cover_moving());
    require_alpaca_error([&] { driver->calibrator_on(50); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_calibrator_state() == alpacacore::CalibratorState::Off);
    require_alpaca_error([&] { driver->calibrator_off(); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_calibrator_state() == alpacacore::CalibratorState::Off);
    CHECK(driver->get_brightness() == 0);
    driver->set_connected(false);
}

// Falsified by: wandererastro_covercalibrator_driver.cpp always or never logging its unlisted model warning.
TEST_CASE("WandererAstro CoverCalibrator Driver - only unlisted models warn at connect",
          "[wandererastro][covercalibrator][unit][fake]") {
    const bool unknown = GENERATE(false, true);
    const std::string model = unknown ? "WandererCoverV5" : "WandererCoverV4Pro";
    alpacacore::test::FakeSerialStreamer cover(model + "A20240301A10.0A270.0A10.0A12.5A0A0A0\n",
                                               std::chrono::milliseconds(20));
    std::atomic<int> warnings{0};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn &&
                message.find("unlisted model '" + model + "'") != std::string_view::npos) {
                ++warnings;
            }
        });
    auto driver = wanderer::create_wandererastro_covercalibrator(0, cover.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(warnings.load() == (unknown ? 1 : 0));
}

// Falsified by: wandererastro_stream_session.cpp read_pass not re-checking link_lost_ before a frame lands,
// so a frame read across a write's loss refills the cleared cache.
TEST_CASE("WandererAstro Cover Protocol Wrapper - a frame read across a write's loss leaves the cache cleared",
          "[wandererastro][covercalibrator][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(20));
    const std::string port = cover.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    wanderer::WandererProtocolWrapper wrapper(clock);
    std::atomic<int> fd{-1};
    std::atomic<bool> armed{false};
    std::atomic<int> write_code{0};
    std::atomic<bool> fired{false};
    // On a frame's last byte: the fd keeps reading but no longer writes, and a command meets that as a loss.
    wrapper.set_byte_hook_for_testing([&](char ch) {
        if (ch != '\n' || !armed.exchange(false)) return;
        alpacacore::test::replace_fd_on_tty(fd.load(), port, O_RDONLY);
        write_code.store(alpacacore::test::worker_code_of([&] { wrapper.open_cover(); }));
        fired.store(true);
    });
    wrapper.connect(cover_config(port));
    fd.store(wrapper_fd(port, before));
    REQUIRE(fd.load() >= 0);
    armed.store(true);

    REQUIRE(wait_until([&] { return fired.load(); }, std::chrono::seconds(5)));
    CHECK(write_code.load() == alpacacore::AlpacaError::NotConnected);
    REQUIRE(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(port); }, std::chrono::seconds(5)));
    CHECK_FALSE(wrapper.link_alive());
    CHECK_FALSE(wrapper.get_status().valid);
    CHECK(wrapper.link_fault() == "Serial link lost (errno 9)");
    CHECK(alpaca_error_message([&] { wrapper.close_cover(); }, alpacacore::AlpacaError::NotConnected) ==
          "WandererCover link lost; Connect again once the cover is back");
    wrapper.disconnect();
    CHECK(wrapper.link_alive());
}

// Falsified by: wandererastro_stream_session.cpp end_link_from_reader not returning when a write already latched
// the loss, so the stale fault's reason replaces the write's.
TEST_CASE("WandererAstro Cover Protocol Wrapper - a write's loss keeps its reason when the fault goes stale after it",
          "[wandererastro][covercalibrator][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(20));
    const std::string port = cover.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    wanderer::WandererProtocolWrapper wrapper(clock);
    std::atomic<int> fd{-1};
    std::atomic<bool> armed{false};
    std::atomic<bool> fired{false};
    // On the first byte after the silence: the write latches a loss, and in the same pass the fault is stale.
    wrapper.set_byte_hook_for_testing([&](char) {
        if (!armed.exchange(false)) return;
        alpacacore::test::replace_fd_on_tty(fd.load(), port, O_RDONLY);
        (void)alpacacore::test::worker_code_of([&] { wrapper.open_cover(); });
        clock.advance(alpacacore::util::kLinkStalenessBound);
        fired.store(true);
    });
    wrapper.connect(cover_config(port));
    fd.store(wrapper_fd(port, before));
    REQUIRE(fd.load() >= 0);
    REQUIRE(wrapper.get_status().valid);
    cover.set_muted(true);
    REQUIRE(alpacacore::test::wanderer::drain_after_mute(cover, clock));
    REQUIRE(alpacacore::test::wanderer::advance_one_pass(clock, std::chrono::milliseconds(10001)));
    REQUIRE(wrapper.link_fault().has_value());  // faulted, not lost
    CHECK_FALSE(wrapper.get_status().valid);
    armed.store(true);
    cover.set_muted(false);

    REQUIRE(wait_until([&] { return fired.load(); }, std::chrono::seconds(5)));
    REQUIRE(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(port); }, std::chrono::seconds(5)));
    CHECK_FALSE(wrapper.link_alive());
    CHECK(wrapper.link_fault() == "Serial link lost (errno 9)");
    wrapper.disconnect();
    CHECK(wrapper.link_alive());
    CHECK_FALSE(wrapper.link_fault().has_value());
}

// Falsified by: wandererastro_covercalibrator_driver.cpp set_connected not checking protocol_.link_alive() after the
// wrapper connect, so a session that died on the way up is published.
TEST_CASE("WandererAstro CoverCalibrator Driver - a link lost between the wrapper connect and the publish fails it",
          "[wandererastro][covercalibrator][unit][fake][link-lost]") {
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(20));
    const std::string port = cover.slave_path();
    auto driver = wanderer::create_wandererastro_covercalibrator(0, port);
    std::atomic<bool> cut{false};
    // The wrapper logs its connect on the connect thread before the driver checks the link: pull the cable there.
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (message.rfind("Connected to WandererCoverV4Pro", 0) != 0) return;
            cover.sever_link();
            cut.store(wait_until([&] { return !driver->get_link_fault().empty(); }, std::chrono::seconds(5)));
        });
    CHECK(alpaca_error_message([&] { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected) ==
          "WandererCover link lost during connect");
    CHECK(cut.load());
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());  // a connect that never completed is not a lost session
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
}

// Falsified by: wandererastro_covercalibrator_driver.cpp accepting an open command before Connected is published.
TEST_CASE("WandererAstro CoverCalibrator Driver - commands wait for a published connection",
          "[wandererastro][covercalibrator][unit][fake]") {
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(20));
    alpacacore::test::Latch established;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.starts_with("Connected to WandererCoverV4Pro"))
                                               established.block();
                                       });
    auto driver = wanderer::create_wandererastro_covercalibrator(0, cover.slave_path());
    driver->connect();
    REQUIRE(established.wait_entered());

    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { driver->open_cover(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->close_cover(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->calibrator_on(50); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->calibrator_off(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(cover.wait_for_quiet(std::chrono::seconds(5)));
    CHECK(cover.commands().empty());

    established.release();
    CHECK(wait_until([&] { return driver->get_connected(); }, std::chrono::seconds(5)));
    driver->set_connected(false);
}

// Falsified by: wandererastro_covercalibrator_driver.cpp set_connected not seeding calibrator_engaged_ from a lit
// panel's first frame.
TEST_CASE("WandererAstro CoverCalibrator Driver - a panel already lit connects Ready at its brightness",
          "[wandererastro][covercalibrator][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer cover(kLitCoverFrame, std::chrono::milliseconds(20));
    auto driver = wanderer::create_wandererastro_covercalibrator(0, cover.slave_path(), 19200, clock);
    driver->set_connected(true);
    CHECK(driver->get_calibrator_state() == alpacacore::CalibratorState::Ready);
    CHECK(driver->get_brightness() == 120);
    driver->set_brightness(75);
    CHECK(driver->get_brightness() == 75);
    CHECK_FALSE(driver->get_calibrator_changing());
    CHECK(driver->get_device_firmware() == "2025-05-04");
    driver->calibrator_off();
    CHECK(driver->get_calibrator_state() == alpacacore::CalibratorState::Off);
    CHECK(driver->get_brightness() == 0);
    driver->set_connected(false);
}

// Falsified by: wandererastro_covercalibrator_driver.cpp cover_state_locked excluding exactly ten degrees.
TEST_CASE("WandererAstro CoverCalibrator Driver - the ten degree end tolerance is inclusive",
          "[wandererastro][covercalibrator][unit][fake]") {
    const bool near_open = GENERATE(false, true);
    const auto expected = near_open ? alpacacore::CoverState::Open : alpacacore::CoverState::Closed;
    const std::string line =
        std::string("WandererCoverV4ProA20240301A10.0A270.0A") + (near_open ? "260.0" : "20.0") + "A12.5A0A0A0\n";
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer cover(line, std::chrono::milliseconds(20));
    auto driver = wanderer::create_wandererastro_covercalibrator(0, cover.slave_path(), 19200, clock);
    driver->set_connected(true);
    CHECK(driver->get_cover_state() == expected);
    CHECK_FALSE(driver->get_cover_moving());
    driver->set_connected(false);
}

// Falsified by: wandererastro_covercalibrator_driver.cpp cover_state_locked reporting Closed for an idle cover at
// neither end.
TEST_CASE("WandererAstro CoverCalibrator Driver - an idle cover between its ends reads Unknown",
          "[wandererastro][covercalibrator][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer cover("WandererCoverV4ProA20240301A10.0A270.0A140.0A12.5A0A0A0\n",
                                               std::chrono::milliseconds(20));
    auto driver = wanderer::create_wandererastro_covercalibrator(0, cover.slave_path(), 19200, clock);
    driver->set_connected(true);
    CHECK(driver->get_cover_state() == alpacacore::CoverState::Unknown);
    CHECK_FALSE(driver->get_cover_moving());
    driver->open_cover();
    REQUIRE(driver->get_cover_moving());
    driver->halt_cover();
    CHECK_FALSE(driver->get_cover_moving());
    CHECK(driver->get_cover_state() == alpacacore::CoverState::Unknown);
    driver->set_connected(false);
}

// Falsified by: wandererastro_covercalibrator_driver.cpp set_connected not returning when the connect task consumes a
// pending disconnect.
TEST_CASE("WandererAstro CoverCalibrator Driver - a Disconnect recorded before the connect task runs keeps it down",
          "[wandererastro][covercalibrator][unit][fake]") {
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(20));
    const bool initially_connected = GENERATE(false, true);
    alpacacore::test::Latch held;
    auto driver = wanderer::create_wandererastro_covercalibrator(0, cover.slave_path());
    if (initially_connected) {
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
    }
    // Hold the new Connect at entry while the synchronous Disconnect runs. A live session must tear down now,
    // while an idle session records the disconnect for the held task without opening a port.
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") held.block();
                                       });
    driver->connect();
    const bool entered = held.wait_entered();
    driver->set_connected(false);
    const bool still_connected = driver->get_connected();
    const bool port_held = alpacacore::util::is_serial_port_in_use(cover.slave_path());
    held.release();
    REQUIRE(entered);
    CHECK_FALSE(still_connected);
    CHECK_FALSE(port_held);
    CHECK(wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(cover.slave_path()));
    CHECK(cover.commands().empty());
}

TEST_CASE("WandererAstro CoverCalibrator Driver - Only a real disconnect logs teardown",
          "[wandererastro][covercalibrator][unit]") {
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(20));
    std::atomic<int> disconnects{0};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Info && message == "Cover disconnected") {
                ++disconnects;
            }
        });
    auto driver = wanderer::create_wandererastro_covercalibrator(0, cover.slave_path());
    driver->set_connected(false);
    CHECK(disconnects.load() == 0);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_connected(false);
    driver->set_connected(false);
    CHECK(disconnects.load() == 1);
}

TEST_CASE("WandererAstro Cover Protocol Wrapper - A read timeout does not insert a byte into a partial frame",
          "[wandererastro][covercalibrator][unit][fake]") {
    alpacacore::test::PtyResponder cover([](const std::string&) { return std::string{}; });
    alpacacore::test::FakeTaskClock clock;
    wanderer::WandererProtocolWrapper wrapper(clock);
    auto connected = std::async(std::launch::async, [&] { return wrapper.connect(cover_config(cover.slave_path())); });
    REQUIRE(wait_until(
        [&] {
            if (connected.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
                return true;
            }
            cover.push(kCoverFrame);
            return false;
        },
        std::chrono::seconds(5)));
    REQUIRE(connected.get() == "WandererCoverV4Pro");
    REQUIRE(wrapper.get_status().firmware_version == 20240301);

    const std::string frame = kLitCoverFrame;
    constexpr auto split = 5;
    alpacacore::test::wanderer::set_line_speed(cover.keepalive_fd(), B9600);
    cover.push(frame.substr(0, split));
    // The tty read's timeout restores B19200 even while the first part of the frame is buffered.
    REQUIRE(wait_until([&] { return alpacacore::test::wanderer::line_speed(cover.keepalive_fd()) == B19200; },
                       std::chrono::seconds(3)));
    cover.push(frame.substr(split));
    CHECK(wait_until([&] { return wrapper.get_status().firmware_version == 20250504; }, std::chrono::seconds(3)));
}

TEST_CASE("WandererAstro Cover Protocol Wrapper - A normal disconnect retains the serial claim until cache reset",
          "[wandererastro][covercalibrator][unit][fake]") {
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(20));
    const auto port = cover.slave_path();
    class DisconnectClock final : public alpacacore::util::TaskClock {
    public:
        clock::time_point now() const override {
            if (std::this_thread::get_id() == caller_ && during_disconnect) {
                during_disconnect();
            }
            return real_.now();
        }
        bool wait_for(std::unique_lock<std::mutex>& lock, std::condition_variable& cv, std::chrono::nanoseconds timeout,
                      const std::function<bool()>& pred) override {
            return real_.wait_for(lock, cv, timeout, pred);
        }
        void sleep_for(std::chrono::nanoseconds duration) override { real_.sleep_for(duration); }

        std::function<void()> during_disconnect;

    private:
        const std::thread::id caller_ = std::this_thread::get_id();
        alpacacore::util::RealTaskClock real_;
    } clock;
    wanderer::WandererProtocolWrapper wrapper(clock);
    wrapper.connect(cover_config(port));
    REQUIRE(alpacacore::util::is_serial_port_in_use(port));

    std::optional<bool> claimed_at_reset;
    clock.during_disconnect = [&] { claimed_at_reset = alpacacore::util::is_serial_port_in_use(port); };
    wrapper.disconnect();
    clock.during_disconnect = {};
    REQUIRE(claimed_at_reset.has_value());
    CHECK(*claimed_at_reset);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
}

// Falsified by: wandererastro_stream_session.cpp lose_link_locked delete the link_lost_at_.note(clock_.now()) call (no
// stamp at the loss); wandererastro_stream_session.cpp handshake delete the link_lost_at_.consume() call (the relink
// keeps the stamp).
TEST_CASE(
    "WandererAstro CoverCalibrator Driver - a lost link is stamped once on the task clock and the next Connect clears "
    "it",
    "[wandererastro][covercalibrator][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer cover(kCoverFrame, std::chrono::milliseconds(300));
    alpacacore::test::FakeSerialStreamer replugged(kReplugCoverFrame, std::chrono::milliseconds(300));
    alpacacore::test::FakeSerialStreamer replugged_again(kReplugCoverFrame, std::chrono::milliseconds(300));
    alpacacore::test::ReplugPort port(cover);
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, port.path.string(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(alpacacore::vendor::wandererastro::consume_link_lost_at_for_testing(*driver).has_value());

    const auto lost_at = clock.now();
    cover.sever_link();
    REQUIRE(wait_until_cover([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    clock.advance(std::chrono::minutes(5));
    require_alpaca_error([&]() { driver->open_cover(); }, alpacacore::AlpacaError::NotConnected);  // a second failure
    CHECK(alpacacore::vendor::wandererastro::consume_link_lost_at_for_testing(*driver) == lost_at);

    // A loss that stands unconsumed is cleared by the relink's Connect.
    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    replugged.sever_link();
    REQUIRE(wait_until_cover([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    port.replug(replugged_again);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(alpacacore::vendor::wandererastro::consume_link_lost_at_for_testing(*driver).has_value());
    driver->set_connected(false);
}

// A stream that never goes quiet: terminated lines, none a valid status, and the writer keeps the line full, so the
// reader never finds it empty. The probe must still end at its 2.5 s deadline.
TEST_CASE("WandererAstro Cover scan - a line stream that never goes quiet ends the probe at its deadline",
          "[wandererastro][covercalibrator][autodetect]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeUsbSerialTree tree;
    const alpacacore::test::wanderer::ScopedScanRoots roots(wanderer::set_wanderer_cover_scan_roots_for_testing, tree);
    std::string flood;
    while (flood.size() < 256 * 1024) flood += "garbage\n";
    alpacacore::test::FakeSerialStreamer cover(flood, 0ms);
    tree.add_linked_port("ttyUSB0", cover.slave_path(), "1a86", "", "USB Serial");

    auto scan = std::async(std::launch::async, [] { return wanderer::enumerate_wanderer_ports(); });
    const bool ended = scan.wait_for(20s) == std::future_status::ready;
    if (!ended) cover.sever_link();  // unblock the hung probe so the case can fail instead of hanging
    CHECK(ended);
    CHECK(scan.get().empty());
}
