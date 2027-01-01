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

// Deep Sky Dad FP1/FP2 flat panel. The sweep entry (contract_sweep.h) covers the
// NotConnected and unsupported Action/Command codes (cases 3 and 4); this file
// carries cases 1, 2 and 5-8 over FakeDeepSkyDadFlatPanel on a FakeTaskClock.

#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/deepskydad/deepskydad_covercalibrator_driver.h>
#include <alpacacore/vendor/deepskydad/deepskydad_flatpanel_protocol_wrapper.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_covercalibrator_driver.h>
#endif

#include <atomic>
#include <chrono>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <typeinfo>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_deepskydad_flatpanel.h"
#include "fake_pty_write.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::CalibratorState;
using alpacacore::CoverState;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::FakeDeepSkyDadFlatPanel;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
namespace dsd = alpacacore::vendor::deepskydad;

constexpr auto kPeriod = std::chrono::milliseconds(500);
constexpr auto kBound = std::chrono::milliseconds(5000);

// A fake panel and a driver on a fake clock, connected and with its poll parked.
struct Rig {
    explicit Rig(bool fp2 = true) : panel(fp2) {
        panel.set_manual_moves(true);
        driver = dsd::create_deepskydad_covercalibrator(0, panel.slave_path(), clock);
    }
    ~Rig() {
        try {
            if (driver && driver->get_connected()) driver->set_connected(false);
        } catch (...) {  // a destructor must not throw
        }
    }
    bool connect() { return alpacacore::test::connect_and_park(*driver, clock, kBound); }
    void tick(int n = 1, std::chrono::milliseconds bound = kBound) {
        for (int i = 0; i < n; ++i) alpacacore::test::tick(clock, kPeriod, bound);
    }
    FakeTaskClock clock;
    FakeDeepSkyDadFlatPanel panel;
    std::unique_ptr<alpacacore::CoverCalibratorDriver> driver;
};

// Restores the real port scan when a case that set the scan hooks ends.
struct ScanHooksReset {
    ~ScanHooksReset() { dsd::set_deepskydad_flatpanel_scan_hooks_for_testing({}); }
};

dsd::FlatPanelConnectionConfig port_config(const std::string& port) {
    dsd::FlatPanelConnectionConfig cfg;
    cfg.serial_port = port;
    cfg.reply_timeout_ms = 300;
    return cfg;
}

}  // namespace

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - Defaults", "[deepskydad][covercalibrator][unit]") {
    auto driver = dsd::create_deepskydad_covercalibrator(0, "/dev/ttyACM0");
    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::CoverCalibrator);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "Deep Sky Dad Flat Panel");  // no [GFRM] reply has named the model yet
    CHECK(driver->get_connecting() == false);
    CHECK(driver->get_device_firmware() == std::nullopt);
    // MaxBrightness is a property: disconnected it refuses, the value is read connected.
    require_alpaca_error([&]() { (void)driver->get_max_brightness(); }, AlpacaError::NotConnected);
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - Device metadata", "[deepskydad][covercalibrator][unit]") {
    auto driver = dsd::create_deepskydad_covercalibrator(3, "/dev/ttyACM0");
    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "Deep Sky Dad flat panel (motorized flap and LED panel)");
    CHECK(driver->get_driver_info() == "AlpacaCore Deep Sky Dad CoverCalibrator Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 2);
    CHECK(driver->get_unique_id() == "DEEPSKYDAD_COVERCALIBRATOR_3");
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - Protocol parsing", "[deepskydad][covercalibrator][unit]") {
    std::string payload;
    CHECK(dsd::parse_deepskydad_reply("(OK)", payload));
    CHECK(payload == "OK");
    CHECK(dsd::parse_deepskydad_reply("\r(270)", payload));
    CHECK(payload == "270");
    CHECK_FALSE(dsd::parse_deepskydad_reply("OK", payload));
    CHECK_FALSE(dsd::parse_deepskydad_reply("(OK", payload));

    dsd::FlatPanelModel model{};
    REQUIRE(dsd::parse_deepskydad_firmware("Board=DeepSkyDad.FP2, Version=2.1.0", model));
    CHECK(model == dsd::FlatPanelModel::FP2);
    REQUIRE(dsd::parse_deepskydad_firmware("Board=DeepSkyDad.FP1, Version=1.3.0", model));
    CHECK(model == dsd::FlatPanelModel::FP1);
    CHECK_FALSE(dsd::parse_deepskydad_firmware("Board=DeepSkyDad.AF3", model));

    CHECK(dsd::cover_end_for(dsd::FlatPanelModel::FP2, 0) == dsd::FlatPanelCoverEnd::Closed);
    CHECK(dsd::cover_end_for(dsd::FlatPanelModel::FP2, 1) == dsd::FlatPanelCoverEnd::Open);
    CHECK(dsd::cover_end_for(dsd::FlatPanelModel::FP2, 2) == dsd::FlatPanelCoverEnd::Neither);
    CHECK(dsd::cover_end_for(dsd::FlatPanelModel::FP1, 270) == dsd::FlatPanelCoverEnd::Closed);
    CHECK(dsd::cover_end_for(dsd::FlatPanelModel::FP1, 0) == dsd::FlatPanelCoverEnd::Open);
    CHECK(dsd::cover_end_for(dsd::FlatPanelModel::FP1, 135) == dsd::FlatPanelCoverEnd::Neither);
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - Value range validation", "[deepskydad][covercalibrator][unit]") {
    // InvalidValue precedes the connection check.
    auto driver = dsd::create_deepskydad_covercalibrator(0, "/dev/ttyACM0");
    require_alpaca_error([&]() { driver->calibrator_on(-1); }, AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->calibrator_on(dsd::kDeepSkyDadMaxBrightness + 1); },
                         AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->calibrator_on(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->calibrator_on(dsd::kDeepSkyDadMaxBrightness); }, AlpacaError::NotConnected);

    Rig rig;
    REQUIRE(rig.connect());
    require_alpaca_error([&]() { rig.driver->calibrator_on(-1); }, AlpacaError::InvalidValue);
    require_alpaca_error([&]() { rig.driver->calibrator_on(4097); }, AlpacaError::InvalidValue);
    CHECK(rig.panel.count("[SLBR-001]") == 0);
    CHECK(rig.driver->get_max_brightness() == 4096);
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - Unsupported methods", "[deepskydad][covercalibrator][unit]") {
    auto driver = dsd::create_deepskydad_covercalibrator(0, "/dev/ttyACM0");
    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&]() { driver->action("test", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("test", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("test", false); }, AlpacaError::MethodNotImplemented);
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - State machine", "[deepskydad][covercalibrator][unit]") {
    auto driver = dsd::create_deepskydad_covercalibrator(0, "/dev/ttyACM0");
    require_alpaca_error([&]() { (void)driver->get_cover_state(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_calibrator_state(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_cover_moving(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_brightness(); }, AlpacaError::NotConnected);
    CHECK(driver->get_device_state().empty());

    Rig rig;
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_name() == "Deep Sky Dad FP2");  // the [GFRM] reply named the model
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
    CHECK_FALSE(rig.driver->get_cover_moving());
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
    CHECK_FALSE(rig.driver->get_calibrator_changing());
    CHECK(rig.driver->get_brightness() == 0);
    CHECK_FALSE(rig.driver->get_device_state().empty());
    REQUIRE(rig.driver->get_device_firmware().has_value());
    CHECK(rig.driver->get_device_firmware()->find("DeepSkyDad.FP2") != std::string::npos);

    rig.driver->set_connected(false);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_device_firmware() == std::nullopt);
    CHECK(rig.driver->get_name() == "Deep Sky Dad FP2");  // the model stays known after a disconnect
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - Open and close the flap", "[deepskydad][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.panel.clear_commands();

    rig.driver->open_cover();
    const auto sent = rig.panel.commands();
    REQUIRE(sent.size() >= 2);
    CHECK(sent[0] == "[STRG0]");
    CHECK(sent[1] == "[SMOV]");
    // Moving at once, before any poll has seen the motor.
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    CHECK(rig.driver->get_cover_moving());
    rig.tick(2);
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);

    rig.panel.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Open);
    CHECK_FALSE(rig.driver->get_cover_moving());

    rig.panel.clear_commands();
    rig.driver->close_cover();
    CHECK(rig.panel.count("[STRG270]") == 1);
    CHECK(rig.panel.count("[SMOV]") == 1);
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    rig.panel.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - A flap that stops short is an Error until the next command",
          "[deepskydad][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.panel.set_jam(true);
    rig.driver->open_cover();
    rig.panel.finish_move();  // stops part-way
    rig.tick();
    // Inside the start grace the stop can still be the motor not yet reporting.
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    rig.tick(7);  // past the 3 s grace
    CHECK(rig.driver->get_cover_state() == CoverState::Error);
    rig.tick(2);
    CHECK(rig.driver->get_cover_state() == CoverState::Error);  // kept, not re-derived
    CHECK(alpaca_error_message([&] { (void)rig.driver->get_cover_moving(); }, AlpacaError::DriverException) ==
          "Deep Sky Dad flat panel cover move failed: the flap stopped before reaching its end");

    rig.panel.set_jam(false);
    rig.driver->close_cover();  // a new command clears it
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    CHECK(rig.driver->get_cover_moving());
    rig.panel.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
}

// Falsified by: deepskydad_covercalibrator_driver.cpp cover_state_locked() measuring the start grace on the clock and
// not on the frame, so the frame of an early poll fails the move while later polls go unanswered.
TEST_CASE("Deep Sky Dad CoverCalibrator Driver - Missed polls after an early frame do not fail the move",
          "[deepskydad][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.panel.set_jam(true);
    rig.driver->open_cover();
    rig.panel.finish_move();
    rig.tick();
    rig.panel.set_muted(true);
    alpacacore::test::tick(rig.clock, std::chrono::seconds(3), std::chrono::seconds(10));  // one missed poll
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    rig.panel.set_muted(false);
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Error);
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - A move past its time limit is an Error",
          "[deepskydad][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick(178);  // 89 s: still moving
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    rig.tick(4);  // past 90 s
    // CoverMoving is the first read that sees the failure here.
    CHECK(alpaca_error_message([&] { (void)rig.driver->get_cover_moving(); }, AlpacaError::DriverException) ==
          "Deep Sky Dad flat panel cover move failed: the flap did not reach its end within 90 s");
    CHECK(rig.driver->get_cover_state() == CoverState::Error);
}

// Falsified by: deepskydad_covercalibrator_driver.cpp note_settled() keeping the target once a poll finds the flap
// still at its end, so a move outside the driver more than 90 s after the command reads Error instead of Moving.
TEST_CASE("Deep Sky Dad CoverCalibrator Driver - A finished move does not claim a later outside move",
          "[deepskydad][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    const bool open = GENERATE(true, false);
    if (!open) {
        rig.panel.set_cover_open(true);
        rig.tick();
    }
    open ? rig.driver->open_cover() : rig.driver->close_cover();
    rig.panel.finish_move();
    rig.tick(182);  // past the 90 s limit, the flap at its end and still, with no read in between

    rig.panel.start_external_move(open ? 270 : 0);
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    CHECK(rig.driver->get_cover_moving());
    rig.panel.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == (open ? CoverState::Closed : CoverState::Open));
    CHECK_FALSE(rig.driver->get_cover_moving());
    CHECK(rig.panel.count("[SMOV]") == 1);  // the driver sent only its own move
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - HaltCover is not implemented and leaves the move reported",
          "[deepskydad][covercalibrator][fake]") {
    Rig rig;
    require_alpaca_error([&] { rig.driver->halt_cover(); }, AlpacaError::NotConnected);
    REQUIRE(rig.connect());
    require_alpaca_error([&] { rig.driver->halt_cover(); }, AlpacaError::MethodNotImplemented);
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);

    rig.driver->open_cover();
    rig.tick();
    REQUIRE(rig.driver->get_cover_state() == CoverState::Moving);
    require_alpaca_error([&] { rig.driver->halt_cover(); }, AlpacaError::MethodNotImplemented);
    // The motor still runs: Moving until a poll finds it stopped.
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    CHECK(rig.driver->get_cover_moving());
    rig.tick(3);
    CHECK(rig.driver->get_cover_moving());
    rig.panel.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Open);
    CHECK_FALSE(rig.driver->get_cover_moving());
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - Calibrator on, zero and off", "[deepskydad][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());

    rig.driver->calibrator_on(1500);
    CHECK(rig.panel.count("[SLBR1500]") == 1);
    CHECK(rig.panel.count("[SLON1]") == 1);
    CHECK(rig.panel.light_on());
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(rig.driver->get_brightness() == 1500);

    // CalibratorOn(0) is Ready at zero; the panel is dark.
    rig.driver->calibrator_on(0);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(rig.driver->get_brightness() == 0);
    CHECK_FALSE(rig.panel.light_on());

    rig.driver->calibrator_on(4096);
    CHECK(rig.panel.count("[SLBR4096]") == 1);
    rig.tick();
    CHECK(rig.driver->get_brightness() == 4096);

    rig.driver->calibrator_off();
    CHECK(rig.panel.count("[SLON0]") >= 1);
    CHECK_FALSE(rig.panel.light_on());
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
    CHECK(rig.driver->get_brightness() == 0);
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - A refused brightness throws and keeps the state",
          "[deepskydad][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.panel.set_brightness_reply("ERR");
    require_alpaca_error([&]() { rig.driver->calibrator_on(800); }, AlpacaError::DriverException);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
    CHECK(rig.driver->get_brightness() == 0);
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - A lit panel reads Ready from the first frame",
          "[deepskydad][covercalibrator][fake]") {
    Rig rig;
    rig.panel.set_light(true, 2000);
    rig.panel.set_cover_open(true);
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(rig.driver->get_brightness() == 2000);
    CHECK(rig.driver->get_cover_state() == CoverState::Open);
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - A light switched outside the driver is served after a poll",
          "[deepskydad][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    REQUIRE(rig.driver->get_calibrator_state() == CalibratorState::Off);

    // Lit outside the driver (the vendor's app): the next poll serves it.
    rig.panel.set_light(true, 900);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);  // not polled yet
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(rig.driver->get_brightness() == 900);

    // A commanded level, then a change outside the driver: the panel wins after the poll.
    rig.driver->calibrator_on(1500);
    CHECK(rig.driver->get_brightness() == 1500);  // write-through, before any poll
    rig.panel.set_light(true, 300);
    rig.tick();
    CHECK(rig.driver->get_brightness() == 300);

    // The panel went dark (a power cycle): Off, not the commanded Ready.
    rig.panel.set_light(false, 300);
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
    CHECK(rig.driver->get_brightness() == 0);
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - Ready at zero holds while the panel stays dark",
          "[deepskydad][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->calibrator_on(0);
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);  // a dark frame keeps it
    CHECK(rig.driver->get_brightness() == 0);

    rig.panel.set_light(true, 700);  // lit outside the driver
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(rig.driver->get_brightness() == 700);

    rig.driver->calibrator_off();
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);

    // A reconnect forgets Ready at zero: a dark panel reads Off.
    rig.driver->calibrator_on(0);
    rig.driver->set_connected(false);
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - FP1 reads the flap angle", "[deepskydad][covercalibrator][fake]") {
    Rig rig(/*fp2=*/false);
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_name() == "Deep Sky Dad FP1");
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
    CHECK(rig.panel.count("[GPOS]") >= 1);
    CHECK(rig.panel.count("[GOPS]") == 0);
    rig.driver->open_cover();
    rig.panel.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Open);
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - A silent panel faults, then recovers",
          "[deepskydad][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.panel.set_muted(true);
    // Each muted poll waits out the 3 s reply timeout; three in a row latch the fault.
    rig.tick(3, std::chrono::milliseconds(10000));
    CHECK(rig.driver->get_connected());  // a young fault keeps Connected
    CHECK(rig.driver->get_cover_state() == CoverState::Unknown);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Unknown);
    require_alpaca_error([&]() { (void)rig.driver->get_brightness(); }, AlpacaError::DriverException);
    require_alpaca_error([&]() { (void)rig.driver->get_cover_moving(); }, AlpacaError::DriverException);
    require_alpaca_error([&]() { (void)rig.driver->get_calibrator_changing(); }, AlpacaError::DriverException);
    CHECK(alpacacore::test::device_state_names(*rig.driver) ==
          std::vector<std::string>{"CalibratorState", "CoverState", "TimeStamp"});  // the raising members are left out
    require_alpaca_error([&]() { rig.driver->open_cover(); }, AlpacaError::DriverException);
    require_alpaca_error([&]() { rig.driver->halt_cover(); }, AlpacaError::MethodNotImplemented);
    CHECK(rig.driver->get_max_brightness() == 4096);  // static metadata still answers

    rig.panel.set_muted(false);
    rig.tick(1, std::chrono::milliseconds(10000));
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - An unplugged panel loses the link",
          "[deepskydad][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.panel.unplug();
    rig.clock.advance(kPeriod);
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    CHECK_FALSE(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_link_fault().empty());
    require_alpaca_error([&]() { (void)rig.driver->get_cover_state(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { rig.driver->calibrator_off(); }, AlpacaError::NotConnected);
    rig.driver->set_connected(false);  // the teardown over a lost link does not throw
    CHECK_FALSE(rig.driver->get_connected());
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - A port with no panel refuses the connect",
          "[deepskydad][covercalibrator][fake]") {
    auto driver = dsd::create_deepskydad_covercalibrator(0, "/dev/alpacacore-deepskydad-absent");
    require_alpaca_error([&]() { driver->set_connected(true); }, AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - Deferred connect resolves the port at connect",
          "[deepskydad][covercalibrator][fake]") {
    FakeDeepSkyDadFlatPanel panel;
    int scans = 0;
    auto driver = dsd::create_deepskydad_covercalibrator_deferred(0, [&] {
        ++scans;
        dsd::FlatPanelConnectionConfig cfg;
        cfg.serial_port = panel.slave_path();
        cfg.auto_detect_index = 0;
        return cfg;
    });
    CHECK(scans == 0);  // construction touches no port
    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(scans == 1);  // the resolved port is reused across a reconnect
    driver->set_connected(false);

    auto refused = dsd::create_deepskydad_covercalibrator_deferred(0, []() -> dsd::FlatPanelConnectionConfig {
        throw alpacacore::AlpacaException("no panel found", AlpacaError::NotConnected);
    });
    std::string message;
    CHECK(alpacacore::test::error_code_of([&]() { refused->set_connected(true); }, &message) ==
          static_cast<int>(AlpacaError::NotConnected));
    CHECK(message == "no panel found");
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - SetBrightness lights the panel",
          "[deepskydad][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->set_brightness(700);
    CHECK(rig.panel.count("[SLBR0700]") == 1);
    CHECK(rig.panel.light_on());
    CHECK(rig.driver->get_brightness() == 700);
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - A deferred driver needs a resolver and a port",
          "[deepskydad][covercalibrator][unit]") {
    require_alpaca_error([] { (void)dsd::create_deepskydad_covercalibrator_deferred(0, {}); },
                         AlpacaError::InvalidValue);

    auto driver = dsd::create_deepskydad_covercalibrator_deferred(0, [] { return dsd::FlatPanelConnectionConfig{}; });
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) ==
          static_cast<int>(AlpacaError::NotConnected));
    CHECK(message.find("set portPath") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - A port that answers as another device refuses the connect",
          "[deepskydad][covercalibrator][fake]") {
    FakeDeepSkyDadFlatPanel panel;
    panel.set_firmware("Board=DeepSkyDad.AF3, Version=1.0.0");
    auto driver = dsd::create_deepskydad_covercalibrator(0, panel.slave_path());
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) ==
          static_cast<int>(AlpacaError::NotConnected));
    CHECK(message.find("No Deep Sky Dad flat panel answered [GFRM]") != std::string::npos);
    CHECK(panel.count("[GFRM]") == 3);  // every handshake attempt
    CHECK_FALSE(driver->get_connected());

    // A port that never answers: each attempt times out, and the connect is refused the same way.
    FakeDeepSkyDadFlatPanel silent;
    silent.set_muted(true);
    dsd::DeepSkyDadFlatPanelProtocolWrapper wrapper;
    require_alpaca_error([&] { (void)wrapper.connect(port_config(silent.slave_path())); }, AlpacaError::NotConnected);
    CHECK(silent.count("[GFRM]") == 3);
    CHECK(wrapper.link_alive());  // a refused handshake closes the port; it is not a lost link
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - A panel that fails the first status poll refuses the connect",
          "[deepskydad][covercalibrator][fake]") {
    Rig rig;
    rig.panel.set_raw_reply("[GMOV]", "(moving)");  // not a number
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->set_connected(true); }, &message) ==
          static_cast<int>(AlpacaError::DriverException));
    CHECK(message == "Deep Sky Dad flat panel did not answer the first status poll");
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_device_firmware() == std::nullopt);
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - A connect after a lost link starts from a clean driver",
          "[deepskydad][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.panel.unplug();
    rig.clock.advance(kPeriod);
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    REQUIRE_FALSE(rig.driver->get_connected());
    // The lost driver is torn down first; the pulled port then refuses the new connect.
    require_alpaca_error([&] { rig.driver->set_connected(true); }, AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_device_firmware() == std::nullopt);
}

// Falsified by: deepskydad_covercalibrator_driver.cpp delete the link_lost_at_.note(clock_.now()) call in the
// on_lost callback (no stamp at the loss).
TEST_CASE("Deep Sky Dad CoverCalibrator Driver - A lost link is stamped once on the task clock",
          "[deepskydad][covercalibrator][fake][link-lost]") {
    Rig rig;
    REQUIRE(rig.connect());
    CHECK_FALSE(dsd::consume_link_lost_at_for_testing(*rig.driver).has_value());

    rig.panel.unplug();
    rig.clock.advance(kPeriod);
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    REQUIRE_FALSE(rig.driver->get_connected());
    const auto lost_at = rig.clock.now();
    // get_connected() drops when the wrapper sees the port gone, a beat before the poll thread runs on_lost.
    std::optional<std::chrono::steady_clock::time_point> stamp;
    for (auto give_up = std::chrono::steady_clock::now() + kBound;
         !stamp && std::chrono::steady_clock::now() < give_up;)
        if (!(stamp = dsd::consume_link_lost_at_for_testing(*rig.driver))) std::this_thread::yield();
    CHECK(stamp == lost_at);
    rig.clock.advance(std::chrono::minutes(5));
    require_alpaca_error([&] { rig.driver->calibrator_off(); }, AlpacaError::NotConnected);  // a later call
    CHECK_FALSE(dsd::consume_link_lost_at_for_testing(*rig.driver).has_value());             // stamped once, not again
}

// Falsified by: deepskydad_covercalibrator_driver.cpp delete the link_lost_at_.consume() call in set_connected (the
// relink keeps the stamp).
TEST_CASE("Deep Sky Dad CoverCalibrator Driver - The next Connect clears a loss stamp left unconsumed",
          "[deepskydad][covercalibrator][fake][link-lost]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.panel.unplug();
    rig.clock.advance(kPeriod);
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    REQUIRE_FALSE(rig.driver->get_connected());
    // The relink consumes the stamp before it opens the port, so even a Connect the pulled port refuses clears it.
    require_alpaca_error([&] { rig.driver->set_connected(true); }, AlpacaError::NotConnected);
    CHECK_FALSE(dsd::consume_link_lost_at_for_testing(*rig.driver).has_value());
}

TEST_CASE("Deep Sky Dad CoverCalibrator Driver - Auto-detect by index refuses an empty scan and an index past it",
          "[deepskydad][covercalibrator][fake]") {
    FakeDeepSkyDadFlatPanel panel;
    std::vector<dsd::FlatPanelPortInfo> found;
    dsd::DeepSkyDadFlatPanelScanHooks hooks;
    hooks.enumerate = [&] { return found; };
    dsd::set_deepskydad_flatpanel_scan_hooks_for_testing(std::move(hooks));
    ScanHooksReset reset;

    auto driver = dsd::create_deepskydad_covercalibrator_by_index(0, 1);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) ==
          static_cast<int>(AlpacaError::NotConnected));
    CHECK(message == alpacacore::util::serial_auto_detect_failed_message("Deep Sky Dad flat panel"));
    found.push_back({panel.slave_path(), "Board=DeepSkyDad.FP2, Version=2.1.0"});
    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) ==
          static_cast<int>(AlpacaError::NotConnected));
    CHECK(message == "Flat panel index 1 out of range (detected 1)");
    CHECK_FALSE(driver->get_connected());
    CHECK(panel.commands().empty());

    auto first = dsd::create_deepskydad_covercalibrator_by_index(0, 0);
    first->set_connected(true);
    CHECK(first->get_connected());
    first->set_connected(false);
}

TEST_CASE("Deep Sky Dad flat panel wrapper - Refuses commands before a connect and a brightness out of range",
          "[deepskydad][covercalibrator][fake]") {
    FakeDeepSkyDadFlatPanel panel;
    dsd::DeepSkyDadFlatPanelProtocolWrapper wrapper;
    require_alpaca_error([&] { (void)wrapper.get_status(); }, AlpacaError::NotConnected);
    REQUIRE(wrapper.connect(port_config(panel.slave_path())).find("DeepSkyDad.FP2") != std::string::npos);
    require_alpaca_error([&] { wrapper.set_light(true, dsd::kDeepSkyDadMaxBrightness + 1); },
                         AlpacaError::InvalidValue);
    CHECK(panel.count("[SLBR4097]") == 0);
    wrapper.disconnect();
}

TEST_CASE("Deep Sky Dad flat panel wrapper - A malformed, non-numeric or overlong reply is a DriverException",
          "[deepskydad][covercalibrator][fake]") {
    FakeDeepSkyDadFlatPanel panel;
    dsd::DeepSkyDadFlatPanelProtocolWrapper wrapper;
    REQUIRE_FALSE(wrapper.connect(port_config(panel.slave_path())).empty());
    std::string message;

    panel.set_raw_reply("[GMOV]", "0)");  // no opening bracket
    CHECK(alpacacore::test::error_code_of([&] { (void)wrapper.get_status(); }, &message) ==
          static_cast<int>(AlpacaError::DriverException));
    CHECK(message == "Flat panel sent a malformed reply to [GMOV]");

    panel.set_raw_reply("[GMOV]", "(stopped)");
    CHECK(alpacacore::test::error_code_of([&] { (void)wrapper.get_status(); }, &message) ==
          static_cast<int>(AlpacaError::DriverException));
    CHECK(message == "Flat panel sent a non-numeric reply to [GMOV]");

    panel.set_raw_reply("[GMOV]", "(" + std::string(120, '1'));  // past the reply buffer, no closing bracket
    CHECK(alpacacore::test::error_code_of([&] { (void)wrapper.get_status(); }, &message) ==
          static_cast<int>(AlpacaError::DriverException));
    CHECK(message == "Flat panel reply to [GMOV] too long");

    CHECK(wrapper.link_alive());  // none of these is a lost link
    wrapper.disconnect();
}

TEST_CASE("Deep Sky Dad flat panel wrapper - A write that fails without a loss keeps the link",
          "[deepskydad][covercalibrator][fake]") {
    FakeDeepSkyDadFlatPanel panel;
    dsd::DeepSkyDadFlatPanelProtocolWrapper wrapper;
    const auto before = alpacacore::test::fds_open_on(panel.slave_path());
    REQUIRE_FALSE(wrapper.connect(port_config(panel.slave_path())).empty());
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(panel.slave_path()));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));

    // "[GMOV]" is 6 bytes: the eventfd refuses the write with EINVAL, which is not a lost port.
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)wrapper.get_status(); }, &message) ==
          static_cast<int>(AlpacaError::DriverException));
    CHECK(message == "Flat panel write failed");
    CHECK(wrapper.link_alive());
    wrapper.disconnect();
}

TEST_CASE("Deep Sky Dad flat panel wrapper - A port pulled during a reply loses the link",
          "[deepskydad][covercalibrator][fake]") {
    FakeDeepSkyDadFlatPanel panel;
    dsd::DeepSkyDadFlatPanelProtocolWrapper wrapper;
    REQUIRE_FALSE(wrapper.connect(port_config(panel.slave_path())).empty());
    panel.set_unplug_on("[GMOV]");  // the write goes in; the read meets the hangup
    require_alpaca_error([&] { (void)wrapper.get_status(); }, AlpacaError::NotConnected);
    CHECK_FALSE(wrapper.link_alive());
    CHECK_FALSE(wrapper.link_fault().empty());
    // Released: the next command is refused without touching the port.
    require_alpaca_error([&] { wrapper.move_cover(true); }, AlpacaError::NotConnected);
}

TEST_CASE("Deep Sky Dad flat panel scan - By-id and raw nodes, a held port counted or skipped, the rest refused",
          "[deepskydad][covercalibrator][fake][scan]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakeDeepSkyDadFlatPanel by_id_panel;    // a Deep Sky Dad by-id name, and again as a raw ttyACM node
    FakeDeepSkyDadFlatPanel usb_panel;      // no by-id name, on a high-numbered USB port
    FakeDeepSkyDadFlatPanel raw_panel;      // a raw node whose sysfs descriptor names Deep Sky Dad
    FakeDeepSkyDadFlatPanel other_kind;     // answers [GFRM] as another product
    FakeDeepSkyDadFlatPanel sibling;        // a connected flat panel holds it
    FakeDeepSkyDadFlatPanel held;           // another kind of device holds it
    FakeDeepSkyDadFlatPanel not_candidate;  // a raw node whose descriptor is another vendor's
    FakeDeepSkyDadFlatPanel unrelated;      // a by-id name that is not Deep Sky Dad
    other_kind.set_firmware("Board=Other, Version=1");
    const auto not_a_tty = tree.dev() / "not-a-tty";
    std::filesystem::create_directory(not_a_tty);

    tree.add_by_id_link("usb-Deep_Sky_Dad_FP2_A-if00", by_id_panel.slave_path());
    tree.add_by_id_link("usb-Deep_Sky_Dad_FP2_B-if00", (tree.dev() / "gone").string());
    tree.add_by_id_link("usb-Deep_Sky_Dad_FP2_C-if00", other_kind.slave_path());
    tree.add_by_id_link("usb-Deep_Sky_Dad_FP2_D-if00", sibling.slave_path());
    tree.add_by_id_link("usb-Deep_Sky_Dad_FP2_E-if00", held.slave_path());
    tree.add_by_id_link("usb-Deep_Sky_Dad_FP2_F-if00", not_a_tty.string());
    tree.add_by_id_link("usb-FTDI_FT232R_USB_UART-if00-port0", unrelated.slave_path());
    tree.add_linked_port("ttyUSB12", usb_panel.slave_path(), "", "DeepSkyDad", "FP2");
    tree.add_linked_port("ttyACM0", raw_panel.slave_path(), "", "Deep Sky Dad", "FP2");
    tree.add_linked_port("ttyACM1", by_id_panel.slave_path(), "", "Deep Sky Dad", "FP2");
    tree.add_linked_port("ttyACM2", not_candidate.slave_path(), "1a86", "", "USB Serial");

    dsd::DeepSkyDadFlatPanelProtocolWrapper holder;
    REQUIRE_FALSE(holder.connect(port_config(sibling.slave_path())).empty());
    auto claim = alpacacore::util::SerialPortClaim::acquire(held.slave_path(), alpacacore::util::SerialClaimKind::Link,
                                                            "Other device");
    REQUIRE(claim.held());

    std::atomic<int> found_lines{0};
    std::atomic<bool> wrong_tag{false};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info,
        [&](alpacacore::logging::LogLevel, std::string_view tag, std::string_view message) {
            if (message.starts_with("Found ")) {
                ++found_lines;
                if (tag != "DeepSkyDad") wrong_tag = true;
            }
        });
    const auto ports = dsd::enumerate_deepskydad_flatpanel_ports(tree.roots());
    CHECK(found_lines.load() == 3);
    CHECK_FALSE(wrong_tag.load());
    REQUIRE(ports.size() == 4);
    CHECK(ports[0].port_path == by_id_panel.slave_path());
    CHECK(ports[0].firmware.find("DeepSkyDad.FP2") != std::string::npos);
    CHECK(ports[1].port_path == sibling.slave_path());  // counted, never probed
    CHECK(ports[1].firmware.empty());
    CHECK(ports[2].port_path == usb_panel.slave_path());
    CHECK(ports[2].firmware.find("DeepSkyDad.FP2") != std::string::npos);
    CHECK(ports[3].port_path == raw_panel.slave_path());
    CHECK(by_id_panel.count("[GFRM]") == 1);  // its raw node was not probed again
    CHECK(other_kind.count("[GFRM]") == 2);   // two attempts, neither a Deep Sky Dad panel
    CHECK(sibling.count("[GFRM]") == 1);      // the holder's own handshake only
    CHECK(held.count("[GFRM]") == 0);
    CHECK(not_candidate.count("[GFRM]") == 0);
    CHECK(unrelated.count("[GFRM]") == 0);

    std::string firmware;
    CHECK_FALSE(dsd::probe_deepskydad_flatpanel_port((tree.dev() / "absent").string(), firmware));
    holder.disconnect();
}

// A synchronous Disconnect that lands while a Connect is in flight but has not reached its transition yet is
// recorded against that Connect and returns at once (AsyncConnectable obligation 4); the Connect then stays down and
// sends nothing. The spawn seam holds the connect task, so the Disconnect always lands in that window.
TEST_CASE("Deep Sky Dad CoverCalibrator Driver - A synchronous Disconnect before an in-flight Connect keeps it down",
          "[deepskydad][covercalibrator][fake]") {
    FakeDeepSkyDadFlatPanel panel;
    auto held = std::make_shared<alpacacore::test::Latch>();
    auto driver = dsd::create_deepskydad_covercalibrator(0, panel.slave_path());
    dsd::seams_for_testing(*driver).connection_spawn.set([held](std::function<void()> body) {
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
    CHECK(panel.commands().empty());  // the Connect never opened the port
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("Deep Sky Dad CoverCalibrator Driver - the test seams refuse another vendor's driver",
          "[deepskydad][covercalibrator][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_covercalibrator(0, config);
    CHECK_THROWS_AS(alpacacore::vendor::deepskydad::seams_for_testing(*other), std::bad_cast);
}
#endif
