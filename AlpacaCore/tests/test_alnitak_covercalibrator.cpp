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

// Alnitak protocol flat panels and dust covers. The sweep entry (contract_sweep.h) covers the NotConnected and
// unsupported Action/Command codes (cases 3 and 4); this file carries cases 1, 2 and 5-8 over FakeAlnitakFlatPanel on
// a FakeTaskClock.

#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/alnitak/alnitak_covercalibrator_driver.h>
#include <alpacacore/vendor/alnitak/alnitak_protocol_wrapper.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_covercalibrator_driver.h>
#endif

#include <atomic>
#include <chrono>
#include <filesystem>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <typeinfo>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_alnitak_flatpanel.h"
#include "fake_pty_write.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
namespace aln = alpacacore::vendor::alnitak;
using alpacacore::CalibratorState;
using alpacacore::CoverState;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeAlnitakFlatPanel;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::fds_open_on;
using alpacacore::test::require_alpaca_error;
using alpacacore::util::is_serial_port_in_use;

constexpr auto kPeriod = std::chrono::milliseconds(500);
constexpr auto kBound = std::chrono::milliseconds(5000);
constexpr int kNotConnected = static_cast<int>(AlpacaError::NotConnected);

// A fake panel and a driver on a fake clock.
struct Rig {
    explicit Rig(int product = 99) : panel(product) {
        panel.set_manual_moves(true);
        driver = aln::create_alnitak_covercalibrator(0, panel.slave_path(), clock);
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
    void unplug_and_poll() {
        panel.unplug();
        clock.advance(kPeriod);
        REQUIRE(clock.wait_for_woken_settled(kBound));
    }
    FakeTaskClock clock;
    FakeAlnitakFlatPanel panel;
    std::unique_ptr<alpacacore::CoverCalibratorDriver> driver;
};

aln::AlnitakConnectionConfig port_config(const std::string& port) {
    aln::AlnitakConnectionConfig config;
    config.serial_port = port;
    return config;
}

// Logs every WARN of the driver while it lives.
struct WarnLog {
    std::atomic<int> cover_warnings{0};
    alpacacore::test::CaseLogSink sink{
        alpacacore::logging::LogLevel::Warn,
        [this](alpacacore::logging::LogLevel, std::string_view, std::string_view message) {
            if (message.find("close it by hand") != std::string_view::npos) ++cover_warnings;
        }};
};

}  // namespace

TEST_CASE("Alnitak CoverCalibrator Driver - Defaults", "[alnitak][covercalibrator][unit]") {
    auto driver = aln::create_alnitak_covercalibrator(0, "/dev/ttyACM0");
    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::CoverCalibrator);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "Alnitak CoverCalibrator");  // no >P reply has named the model yet
    CHECK(driver->get_connecting() == false);
    CHECK(driver->get_device_firmware() == std::nullopt);
    CHECK(driver->get_link_fault().empty());
    require_alpaca_error([&]() { (void)driver->get_max_brightness(); }, AlpacaError::NotConnected);
}

TEST_CASE("Alnitak CoverCalibrator Driver - Device metadata", "[alnitak][covercalibrator][unit]") {
    auto driver = aln::create_alnitak_covercalibrator(3, "/dev/ttyACM0");
    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "Alnitak protocol flat panel or dust cover over USB serial");
    CHECK(driver->get_driver_info() == "AlpacaCore Alnitak CoverCalibrator Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 2);
    CHECK(driver->get_unique_id() == "ALNITAK_COVERCALIBRATOR_3");
}

TEST_CASE("Alnitak CoverCalibrator Driver - Protocol parsing", "[alnitak][covercalibrator][unit]") {
    int id = 0;
    CHECK(aln::parse_alnitak_reply("*P99OOO\n", 'P', id) == "OOO");
    CHECK(id == 99);
    CHECK(aln::parse_alnitak_reply("boot noise*S19012\n", 'S', id) == "012");
    CHECK(id == 19);
    CHECK_FALSE(aln::parse_alnitak_reply("*S19012\n", 'P', id));  // the reply to another command
    CHECK_FALSE(aln::parse_alnitak_reply("*P99OOO", 'P', id));    // no LF
    CHECK_FALSE(aln::parse_alnitak_reply("*P9\n", 'P', id));      // short
    CHECK_FALSE(aln::parse_alnitak_reply("#P99OOO\n", 'P', id));  // wrong start
    CHECK_FALSE(aln::parse_alnitak_reply("*PX9OOO\n", 'P', id));  // the id is not a number
    CHECK_FALSE(aln::parse_alnitak_reply("*P9XOOO\n", 'P', id));

    CHECK(aln::parse_alnitak_number("042") == 42);
    CHECK_FALSE(aln::parse_alnitak_number("OOO"));

    const auto parts = [](int product) {
        const auto* model = aln::find_alnitak_model(product);
        REQUIRE(model != nullptr);
        return std::string(model->name) + (model->has_cover ? " cover" : "") + (model->has_light ? " light" : "");
    };
    CHECK(parts(10) == "Alnitak Flat-Man XL light");
    CHECK(parts(15) == "Alnitak Flat-Man L light");
    CHECK(parts(19) == "Alnitak Flat-Man light");
    CHECK(parts(98) == "Alnitak Dust Cover cover");
    CHECK(parts(99) == "Alnitak Flip-Flat cover light");
    CHECK(aln::find_alnitak_model(42) == nullptr);
}

TEST_CASE("Alnitak CoverCalibrator Driver - Value range validation", "[alnitak][covercalibrator][unit]") {
    // InvalidValue precedes the connection check.
    auto driver = aln::create_alnitak_covercalibrator(0, "/dev/ttyACM0");
    require_alpaca_error([&]() { driver->calibrator_on(-1); }, AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->calibrator_on(256); }, AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->calibrator_on(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->calibrator_on(255); }, AlpacaError::NotConnected);

    Rig rig;
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_max_brightness() == 255);
    rig.panel.clear_commands();
    require_alpaca_error([&]() { rig.driver->calibrator_on(-1); }, AlpacaError::InvalidValue);
    require_alpaca_error([&]() { rig.driver->calibrator_on(256); }, AlpacaError::InvalidValue);
    CHECK(rig.panel.commands().empty());
}

TEST_CASE("Alnitak CoverCalibrator Driver - State machine", "[alnitak][covercalibrator][unit]") {
    auto driver = aln::create_alnitak_covercalibrator(0, "/dev/ttyACM0");
    require_alpaca_error([&]() { (void)driver->get_cover_state(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_calibrator_state(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_cover_moving(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_calibrator_changing(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_brightness(); }, AlpacaError::NotConnected);
    CHECK(driver->get_device_state().empty());

    Rig rig;
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_name() == "Alnitak Flip-Flat");
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
    CHECK_FALSE(rig.driver->get_cover_moving());
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
    CHECK_FALSE(rig.driver->get_calibrator_changing());
    CHECK(rig.driver->get_brightness() == 0);
    CHECK_FALSE(rig.driver->get_device_state().empty());
    CHECK(rig.driver->get_device_firmware() == "003");

    rig.driver->set_connected(false);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_device_firmware() == std::nullopt);
    CHECK(rig.driver->get_name() == "Alnitak Flip-Flat");  // the model stays known after a disconnect
    rig.driver->set_connected(false);                      // a repeat does nothing
    CHECK_FALSE(rig.driver->get_connected());
}

TEST_CASE("Alnitak CoverCalibrator Driver - Open and close the cover", "[alnitak][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());

    rig.driver->open_cover();
    CHECK(rig.panel.count(">O000") == 1);
    // Moving at once, before any poll has seen the motor.
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    CHECK(rig.driver->get_cover_moving());
    rig.tick(20);
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    rig.panel.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Open);
    CHECK_FALSE(rig.driver->get_cover_moving());

    rig.driver->close_cover();
    CHECK(rig.panel.count(">C000") == 1);
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    rig.panel.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
    CHECK(rig.panel.physical_angle() == 0);
}

TEST_CASE("Alnitak CoverCalibrator Driver - A cover that stops short is an Error until the next command",
          "[alnitak][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    const int jam = GENERATE(0, 3);
    rig.panel.set_jam(jam);
    rig.driver->open_cover();
    rig.panel.finish_move();
    rig.tick();
    // Inside the start grace the stop can still be the motor not yet reporting.
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    rig.tick(7);  // past the 3 s grace
    CHECK(rig.driver->get_cover_state() == CoverState::Error);
    rig.tick(2);
    CHECK(rig.driver->get_cover_state() == CoverState::Error);  // kept, not derived again
    CHECK(alpaca_error_message([&] { (void)rig.driver->get_cover_moving(); }, AlpacaError::DriverException) ==
          (jam == 3 ? "Alnitak cover move failed: the device reports that the cover did not reach its end"
                    : "Alnitak cover move failed: the cover stopped before reaching its end"));

    rig.panel.set_jam(-1);
    if (GENERATE(false, true)) {  // a reconnect clears it; the cover was freed and closed by hand
        rig.panel.start_external_move(false);
        rig.panel.finish_move();
        rig.driver->set_connected(false);
        REQUIRE(rig.connect());
    } else {  // so does a new command
        rig.driver->close_cover();
        CHECK(rig.driver->get_cover_moving());
        rig.panel.finish_move();
        rig.tick();
    }
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
    CHECK_FALSE(rig.driver->get_cover_moving());
}

// Falsified by: alnitak_covercalibrator_driver.cpp cover_state_locked() measuring the start grace on the clock and not
// on the frame, so the frame of an early poll fails the move while later polls go unanswered.
TEST_CASE("Alnitak CoverCalibrator Driver - Missed polls after an early frame do not fail the move",
          "[alnitak][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.panel.set_jam(0);
    rig.driver->open_cover();
    rig.panel.finish_move();
    rig.tick();  // not running yet, 0.5 s after the command
    rig.panel.set_muted(true);
    alpacacore::test::tick(rig.clock, std::chrono::seconds(3), kBound);  // one missed poll
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    rig.panel.set_muted(false);
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Error);
}

TEST_CASE("Alnitak CoverCalibrator Driver - A cover at rest away from its ends before any command",
          "[alnitak][covercalibrator][fake]") {
    Rig rig;
    rig.panel.set_raw_reply('S', "*S99000\n");
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_cover_state() == CoverState::Unknown);
    CHECK_FALSE(rig.driver->get_cover_moving());

    rig.panel.set_raw_reply('S', "*S99003\n");  // timed out on a move from outside the driver
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Error);
    CHECK(alpaca_error_message([&] { (void)rig.driver->get_cover_moving(); }, AlpacaError::DriverException) ==
          "Alnitak cover move failed: the device reports that the cover did not reach its end");
}

TEST_CASE("Alnitak CoverCalibrator Driver - A move past its time limit is an Error",
          "[alnitak][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick(178);  // 89 s: still moving
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    rig.tick(4);  // past 90 s
    CHECK(alpaca_error_message([&] { (void)rig.driver->get_cover_moving(); }, AlpacaError::DriverException) ==
          "Alnitak cover move failed: the cover did not reach its end within 90 s");
    CHECK(rig.driver->get_cover_state() == CoverState::Error);
}

TEST_CASE("Alnitak CoverCalibrator Driver - A finished move does not claim a later outside move",
          "[alnitak][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.panel.finish_move();
    rig.tick(182);  // past the 90 s limit, the cover at its end and still, with no read in between

    rig.panel.start_external_move(false);
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    CHECK(rig.driver->get_cover_moving());
    rig.panel.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
    CHECK(rig.panel.count(">C000") == 0);  // the driver sent only its own move
}

TEST_CASE("Alnitak CoverCalibrator Driver - A cover command with no reply still reports the move",
          "[alnitak][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.panel.set_drop_reply('O');  // the cover moves, the reply is lost
    require_alpaca_error([&] { rig.driver->open_cover(); }, AlpacaError::DriverException);
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    rig.tick();
    CHECK(rig.driver->get_cover_moving());
    rig.panel.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Open);
}

TEST_CASE("Alnitak CoverCalibrator Driver - HaltCover is not implemented and leaves the move reported",
          "[alnitak][covercalibrator][fake]") {
    Rig rig;
    require_alpaca_error([&] { rig.driver->halt_cover(); }, AlpacaError::NotConnected);
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    require_alpaca_error([&] { rig.driver->halt_cover(); }, AlpacaError::MethodNotImplemented);
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);  // the motor still runs
    rig.tick(3);
    CHECK(rig.driver->get_cover_moving());
    rig.panel.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Open);
}

TEST_CASE("Alnitak CoverCalibrator Driver - Calibrator on, zero and off", "[alnitak][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.panel.set_light(false, 200);  // the level a device remembers while it is dark
    rig.tick();
    CHECK(rig.driver->get_brightness() == 0);
    rig.panel.clear_commands();

    rig.driver->calibrator_on(42);
    // The level first: the panel never lights at the 200 it remembers.
    CHECK(rig.panel.commands() == std::vector<std::string>{">B042", ">L000"});
    CHECK(rig.panel.light_on());
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(rig.driver->get_brightness() == 42);

    rig.driver->calibrator_on(0);  // Ready at zero, and the next poll agrees
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(rig.driver->get_brightness() == 0);

    rig.driver->set_brightness(255);
    rig.tick();
    CHECK(rig.driver->get_brightness() == 255);

    rig.driver->calibrator_off();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);  // before any poll
    CHECK(rig.driver->get_brightness() == 0);
    CHECK_FALSE(rig.panel.light_on());
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
}

TEST_CASE("Alnitak CoverCalibrator Driver - A wrong brightness echo throws and leaves the light off",
          "[alnitak][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.panel.set_raw_reply('B', GENERATE(as<std::string>{}, "*B99099\n", "*B99OOO\n"));
    CHECK(alpaca_error_message([&]() { rig.driver->calibrator_on(80); }, AlpacaError::DriverException) ==
          "The Alnitak device sent an unexpected reply to >B080");
    CHECK(rig.panel.count(">L000") == 0);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
}

TEST_CASE("Alnitak CoverCalibrator Driver - A light switched outside the driver is served after a poll",
          "[alnitak][covercalibrator][fake]") {
    Rig rig;
    rig.panel.set_light(true, 200);
    rig.panel.set_cover_open();
    REQUIRE(rig.connect());  // the first frame is the state
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(rig.driver->get_brightness() == 200);
    CHECK(rig.driver->get_cover_state() == CoverState::Open);

    rig.panel.set_light(false, 200);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);  // not polled yet
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
    CHECK(rig.driver->get_brightness() == 0);
}

TEST_CASE("Alnitak CoverCalibrator Driver - A light-only product has no cover", "[alnitak][covercalibrator][fake]") {
    Rig rig(GENERATE(10, 15, 19));
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_name().starts_with("Alnitak Flat-Man"));
    CHECK(rig.driver->get_cover_state() == CoverState::NotPresent);
    CHECK_FALSE(rig.driver->get_cover_moving());
    require_alpaca_error([&] { rig.driver->open_cover(); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { rig.driver->close_cover(); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { rig.driver->halt_cover(); }, AlpacaError::MethodNotImplemented);
    CHECK(rig.panel.count(">O000") + rig.panel.count(">C000") == 0);

    rig.driver->calibrator_on(120);
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(rig.driver->get_brightness() == 120);
}

TEST_CASE("Alnitak CoverCalibrator Driver - A cover-only product has no light", "[alnitak][covercalibrator][fake]") {
    Rig rig(98);
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_name() == "Alnitak Dust Cover");
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::NotPresent);
    CHECK_FALSE(rig.driver->get_calibrator_changing());
    require_alpaca_error([&] { (void)rig.driver->get_brightness(); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)rig.driver->get_max_brightness(); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { rig.driver->calibrator_on(1); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { rig.driver->calibrator_off(); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { rig.driver->calibrator_on(256); }, AlpacaError::InvalidValue);
    rig.tick(2);
    CHECK(rig.panel.count(">J000") == 0);  // never asked for a level it has not

    rig.driver->open_cover();
    rig.panel.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Open);
}

TEST_CASE("Alnitak CoverCalibrator Driver - A device that fills its replies with zeros connects",
          "[alnitak][covercalibrator][fake]") {
    Rig rig;
    rig.panel.set_filler('0');
    REQUIRE(rig.connect());
    rig.driver->calibrator_on(10);
    rig.driver->open_cover();
    CHECK(rig.driver->get_cover_moving());
}

TEST_CASE("Alnitak CoverCalibrator Driver - A silent device faults, then recovers",
          "[alnitak][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.panel.set_muted(true);
    rig.tick(3, std::chrono::milliseconds(10000));  // three missed polls in a row latch the fault
    CHECK(rig.driver->get_connected());             // a young fault keeps Connected
    CHECK_FALSE(rig.driver->get_link_fault().empty());
    CHECK(rig.driver->get_cover_state() == CoverState::Unknown);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Unknown);
    require_alpaca_error([&]() { (void)rig.driver->get_brightness(); }, AlpacaError::DriverException);
    require_alpaca_error([&]() { (void)rig.driver->get_cover_moving(); }, AlpacaError::DriverException);
    require_alpaca_error([&]() { (void)rig.driver->get_calibrator_changing(); }, AlpacaError::DriverException);
    require_alpaca_error([&]() { rig.driver->open_cover(); }, AlpacaError::DriverException);
    require_alpaca_error([&]() { rig.driver->calibrator_on(5); }, AlpacaError::DriverException);
    require_alpaca_error([&]() { rig.driver->halt_cover(); }, AlpacaError::MethodNotImplemented);
    CHECK(rig.panel.count(">O000") == 0);
    CHECK(rig.driver->get_max_brightness() == 255);  // static metadata still answers

    rig.panel.set_muted(false);
    rig.tick(1, std::chrono::milliseconds(10000));
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
}

TEST_CASE("Alnitak CoverCalibrator Driver - An unplugged device loses the link and frees the port",
          "[alnitak][covercalibrator][fake][link-lost]") {
    Rig rig;
    const std::string port = rig.panel.slave_path();
    REQUIRE(rig.connect());
    CHECK_FALSE(aln::consume_link_lost_at_for_testing(*rig.driver).has_value());
    REQUIRE(is_serial_port_in_use(port));
    rig.unplug_and_poll();
    CHECK_FALSE(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_link_fault().empty());
    require_alpaca_error([&]() { (void)rig.driver->get_cover_state(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { rig.driver->calibrator_off(); }, AlpacaError::NotConnected);
    // on_lost runs a beat after get_connected() drops.
    std::optional<std::chrono::steady_clock::time_point> stamp;
    CHECK(alpacacore::test::wait_until(
        [&] { return (stamp = aln::consume_link_lost_at_for_testing(*rig.driver)).has_value(); }, kBound));
    CHECK(stamp == rig.clock.now());
    CHECK_FALSE(is_serial_port_in_use(port));

    rig.driver->set_connected(false);  // the teardown over a lost link does not throw
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());
}

TEST_CASE("Alnitak CoverCalibrator Driver - A connect after a lost link starts from a clean driver",
          "[alnitak][covercalibrator][fake][link-lost]") {
    FakeTaskClock clock;
    FakeAlnitakFlatPanel panel;
    FakeAlnitakFlatPanel replugged;
    alpacacore::test::ReplugPort port(panel);
    auto driver = aln::create_alnitak_covercalibrator(0, port.path.string(), clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    panel.unplug();
    clock.advance(kPeriod);
    REQUIRE(clock.wait_for_woken_settled(kBound));
    REQUIRE_FALSE(driver->get_connected());

    // The loss is torn down first; the pulled port then refuses, and the refused Connect clears the stamp.
    require_alpaca_error([&] { driver->set_connected(true); }, AlpacaError::NotConnected);
    CHECK_FALSE(aln::consume_link_lost_at_for_testing(*driver).has_value());
    CHECK(driver->get_device_firmware() == std::nullopt);

    port.replug(replugged);
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_cover_state() == CoverState::Closed);
    driver->set_connected(false);
}

TEST_CASE("Alnitak CoverCalibrator Driver - A reconnect reuses the open port, so the board does not restart",
          "[alnitak][covercalibrator][fake][held-port]") {
    Rig rig;
    const std::string port = rig.panel.slave_path();
    const auto before = fds_open_on(port);
    WarnLog log;
    REQUIRE(rig.connect());
    CHECK(log.cover_warnings.load() == 1);  // the open may have restarted the board
    const int fd = alpacacore::test::new_fd(before, fds_open_on(port));
    REQUIRE(fd >= 0);
    rig.driver->open_cover();
    rig.panel.finish_move();
    rig.tick();

    rig.driver->set_connected(false);
    CHECK(is_serial_port_in_use(port));  // reserved across the Disconnect
    rig.panel.clear_commands();
    require_alpaca_error([&] { rig.driver->close_cover(); }, AlpacaError::NotConnected);
    rig.clock.advance(std::chrono::minutes(1));
    CHECK(rig.panel.commands().empty());  // open, and nothing is sent on it

    REQUIRE(rig.connect());
    CHECK(alpacacore::test::new_fd(before, fds_open_on(port)) == fd);
    CHECK(rig.driver->get_cover_state() == CoverState::Open);
    CHECK(log.cover_warnings.load() == 1);  // not opened again, so no second warning

    rig.driver.reset();
    CHECK_FALSE(is_serial_port_in_use(port));
}

TEST_CASE("Alnitak CoverCalibrator Driver - A device pulled and replugged while disconnected is opened again",
          "[alnitak][covercalibrator][fake][held-port]") {
    FakeAlnitakFlatPanel panel;
    FakeAlnitakFlatPanel replugged;
    alpacacore::test::ReplugPort port(panel);
    auto driver = aln::create_alnitak_covercalibrator(0, port.path.string());
    const std::string old_port = panel.slave_path();
    driver->set_connected(true);
    driver->set_connected(false);
    REQUIRE(is_serial_port_in_use(old_port));

    panel.unplug();
    port.replug(replugged);
    driver->set_connected(true);  // the first Connect, not a retry
    CHECK(driver->get_connected());
    CHECK_FALSE(is_serial_port_in_use(old_port));
    CHECK(replugged.count(">P000") >= 1);
    driver->set_connected(false);
}

TEST_CASE("Alnitak CoverCalibrator Driver - A restarted board reports a closed cover",
          "[alnitak][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.panel.finish_move();
    rig.tick();
    REQUIRE(rig.driver->get_cover_state() == CoverState::Open);
    rig.panel.reset_board();  // a power cut on the panel: the cover is open, the board remembers closed
    rig.tick(5);
    // The driver cannot tell. It never moves the cover on its own, so nothing is driven past its end.
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
    CHECK(rig.panel.physical_angle() == 90);
    CHECK(rig.panel.count(">O000") == 1);
    CHECK(rig.panel.count(">C000") == 0);
}

TEST_CASE("Alnitak CoverCalibrator Driver - Connect waits for a board that restarts",
          "[alnitak][covercalibrator][fake]") {
    Rig rig;
    rig.panel.reset_board(std::chrono::milliseconds(2500));
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
}

TEST_CASE("Alnitak CoverCalibrator Driver - Connect gets past bytes another program left in the board",
          "[alnitak][covercalibrator][fake]") {
    Rig rig;
    rig.panel.leave_in_buffer(":GVP#");  // the first ping joins it and is not understood
    REQUIRE(rig.connect());
    CHECK(rig.panel.count(":GVP#>P000") == 1);
    CHECK(rig.panel.count(">P000") >= 1);
}

// Falsified by: alnitak_protocol_wrapper.cpp kPing ending in the letter O (a cut ping then opens the cover), or
// handshake() never sending kResyncPing (no later ping is read from its start).
TEST_CASE("Alnitak CoverCalibrator Driver - A ping cut by the board's boot neither moves the cover nor blocks Connect",
          "[alnitak][covercalibrator][fake]") {
    for (const int lost : {1, 2, 3, 4, 5}) {
        CAPTURE(lost);
        Rig rig;
        rig.panel.cut_next_line(lost);
        REQUIRE(rig.connect());
        CHECK(rig.driver->get_cover_state() == CoverState::Closed);  // a move would run until finish_move()
    }
    for (const char* left : {"\r", "AT\r", ":e1\r", "12345"}) {  // the end of another program's line
        CAPTURE(left);
        Rig rig;
        rig.panel.leave_in_buffer(left);
        REQUIRE(rig.connect());
        CHECK(rig.driver->get_cover_state() == CoverState::Closed);
    }
}

TEST_CASE("Alnitak CoverCalibrator Driver - A refused connect keeps no port", "[alnitak][covercalibrator][fake]") {
    auto absent = aln::create_alnitak_covercalibrator(0, "/dev/alpacacore-alnitak-absent");
    require_alpaca_error([&]() { absent->set_connected(true); }, AlpacaError::NotConnected);
    CHECK_FALSE(absent->get_connected());

    auto no_port = aln::create_alnitak_covercalibrator(0, "");  // a saved manual entry with no port never scans
    CHECK(alpaca_error_message([&] { no_port->set_connected(true); }, AlpacaError::NotConnected) ==
          "Alnitak flat panel: set portPath, or choose auto-detect with a panel index");

    FakeAlnitakFlatPanel unknown(42);
    auto other = aln::create_alnitak_covercalibrator(0, unknown.slave_path());
    CHECK(alpaca_error_message([&] { other->set_connected(true); }, AlpacaError::NotConnected)
              .find("reports Alnitak product id 42") != std::string::npos);
    CHECK_FALSE(is_serial_port_in_use(unknown.slave_path()));
    CHECK(other->get_link_fault().empty());

    Rig rig;
    rig.panel.set_raw_reply('S', "*S99OOO\n");  // not digits
    CHECK(alpaca_error_message([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException) ==
          "The Alnitak device did not answer the first status poll");
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_device_firmware() == std::nullopt);
    CHECK_FALSE(is_serial_port_in_use(rig.panel.slave_path()));
}

TEST_CASE("Alnitak CoverCalibrator Driver - A device pulled during the first status poll is NotConnected",
          "[alnitak][covercalibrator][fake]") {
    Rig rig;
    rig.panel.set_unplug_on('S');
    CHECK(alpaca_error_message([&] { rig.driver->set_connected(true); }, AlpacaError::NotConnected) ==
          "Alnitak device link lost during connect");
    CHECK_FALSE(rig.driver->get_connected());
}

TEST_CASE("Alnitak CoverCalibrator Driver - A Disconnect refuses the command it overtook",
          "[alnitak][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    alpacacore::test::Latch held;
    aln::seams_for_testing(*rig.driver).before_send.set([&held] { held.block(); });
    auto code = std::async(std::launch::async, [&] { return error_code_of([&] { rig.driver->open_cover(); }); });
    const bool entered = held.wait_entered();
    rig.driver->set_connected(false);  // does not wait for the command
    held.release();
    CHECK(entered);
    CHECK(code.get() == kNotConnected);
    CHECK(rig.panel.count(">O000") == 0);
}

// Falsified by: alnitak_covercalibrator_driver.cpp dropping ensure_connected() after before_send, so a command held
// across a Disconnect and a new Connect is sent in the new session.
TEST_CASE("Alnitak CoverCalibrator Driver - A command held across a reconnect is not sent in the new session",
          "[alnitak][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    alpacacore::test::Latch held;
    aln::seams_for_testing(*rig.driver).before_send.set([&held] { held.block(); });
    auto code = std::async(std::launch::async, [&] { return error_code_of([&] { rig.driver->open_cover(); }); });
    const bool entered = held.wait_entered();
    rig.driver->set_connected(false);
    rig.panel.clear_commands();
    auto connected = std::async(std::launch::async, [&] { return rig.connect(); });
    // The wrapper's new session is up; the driver's Connect then waits for the held command.
    const bool reopened =
        alpacacore::test::wait_until([&] { return rig.panel.count(">V000") > 0; }, std::chrono::seconds(5));
    held.release();
    CHECK(entered);
    CHECK(reopened);
    CHECK(code.get() == kNotConnected);
    REQUIRE(connected.get());
    CHECK(rig.panel.count(">O000") == 0);
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
}

TEST_CASE("Alnitak CoverCalibrator Driver - Deferred connect resolves the port at connect",
          "[alnitak][covercalibrator][fake]") {
    FakeAlnitakFlatPanel panel;
    int scans = 0;
    auto driver = aln::create_alnitak_covercalibrator_deferred(0, [&] {
        ++scans;
        return port_config(panel.slave_path());
    });
    CHECK(scans == 0);  // construction touches no port
    driver->set_connected(true);
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(scans == 1);  // the resolved port is reused across a reconnect
    driver->set_connected(false);

    auto refused = aln::create_alnitak_covercalibrator_deferred(0, []() -> aln::AlnitakConnectionConfig {
        throw alpacacore::AlpacaException("no panel found", AlpacaError::NotConnected);
    });
    CHECK(alpaca_error_message([&] { refused->set_connected(true); }, AlpacaError::NotConnected) == "no panel found");
    require_alpaca_error([] { (void)aln::create_alnitak_covercalibrator_deferred(0, {}); }, AlpacaError::InvalidValue);
}

TEST_CASE("Alnitak CoverCalibrator Driver - Auto-detect scans again only when its port has gone",
          "[alnitak][covercalibrator][fake]") {
    FakeAlnitakFlatPanel first;
    FakeAlnitakFlatPanel second;
    alpacacore::test::ReplugPort port(first);
    std::string answer = port.path.string();
    int scans = 0;
    auto driver = aln::create_alnitak_covercalibrator_deferred(0, [&] {
        ++scans;
        return port_config(answer);
    });
    driver->set_connected(true);
    driver->set_connected(false);

    first.set_muted(true);  // there, but silent: a scan would restart other boards
    require_alpaca_error([&] { driver->set_connected(true); }, AlpacaError::NotConnected);
    CHECK(scans == 1);
    CHECK_FALSE(is_serial_port_in_use(first.slave_path()));

    std::filesystem::remove(port.path);  // gone: the device is on another name now
    answer = second.slave_path();
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(scans == 2);
    driver->set_connected(false);
}

TEST_CASE("Alnitak flat panel wrapper - Refuses commands outside a session, and another port closes the first",
          "[alnitak][covercalibrator][fake]") {
    FakeAlnitakFlatPanel panel;
    FakeAlnitakFlatPanel other(19);
    aln::AlnitakProtocolWrapper wrapper;
    require_alpaca_error([&] { (void)wrapper.get_status(); }, AlpacaError::NotConnected);
    CHECK(wrapper.connect(port_config(panel.slave_path())).opened_port);
    wrapper.disconnect();
    require_alpaca_error([&] { wrapper.move_cover(true); }, AlpacaError::NotConnected);
    CHECK(panel.count(">O000") == 0);
    CHECK_FALSE(wrapper.connect(port_config(panel.slave_path())).opened_port);  // reused

    const auto identity = wrapper.connect(port_config(other.slave_path()));
    CHECK(identity.opened_port);
    CHECK(identity.model->product_id == 19);
    CHECK_FALSE(is_serial_port_in_use(panel.slave_path()));
    wrapper.release_port();
    CHECK_FALSE(is_serial_port_in_use(other.slave_path()));
}

TEST_CASE("Alnitak flat panel wrapper - A device with no version answer connects without one",
          "[alnitak][covercalibrator][fake]") {
    FakeAlnitakFlatPanel panel;
    panel.set_drop_reply('V');
    aln::AlnitakProtocolWrapper wrapper;
    const auto identity = wrapper.connect(port_config(panel.slave_path()));
    CHECK(identity.firmware.empty());
    CHECK(wrapper.link_alive());
}

TEST_CASE("Alnitak flat panel wrapper - A bad status reply is a DriverException and keeps the link",
          "[alnitak][covercalibrator][fake]") {
    FakeAlnitakFlatPanel panel;
    aln::AlnitakProtocolWrapper wrapper;
    (void)wrapper.connect(port_config(panel.slave_path()));
    for (const char* bad : {"*S99201\n", "*S99021\n", "*S99004\n", "*S99OOO\n"}) {
        panel.set_raw_reply('S', bad);
        CHECK(alpaca_error_message([&] { (void)wrapper.get_status(); }, AlpacaError::DriverException) ==
              "The Alnitak device sent an unexpected reply to >S000");
    }
    panel.set_raw_reply('S', std::string(40, 'x') + "*S99012\r\n");  // noise past the line limit, then the reply
    CHECK(wrapper.get_status().light_on);
    panel.set_raw_reply('S', "");
    panel.set_raw_reply('J', "*J99OOO\n");
    CHECK(alpaca_error_message([&] { (void)wrapper.get_status(); }, AlpacaError::DriverException) ==
          "The Alnitak device sent an unexpected reply to >J000");
    panel.set_raw_reply('J', "*S99010\n");  // the reply to another command is no answer
    CHECK(alpaca_error_message([&] { (void)wrapper.get_status(); }, AlpacaError::DriverException) ==
          "The Alnitak device did not answer >J000");
    CHECK(wrapper.link_alive());
}

TEST_CASE("Alnitak flat panel wrapper - A write that fails without a loss keeps the link",
          "[alnitak][covercalibrator][fake]") {
    FakeAlnitakFlatPanel panel;
    aln::AlnitakProtocolWrapper wrapper;
    (void)wrapper.connect(port_config(panel.slave_path()));
    {
        const alpacacore::test::WriteSeam seam(alpacacore::test::write_einval);
        CHECK(alpaca_error_message([&] { (void)wrapper.get_status(); }, AlpacaError::DriverException) ==
              "Could not send >S000 to the Alnitak device");
        // The handshake does not spin on it, and gives up at its bound.
        require_alpaca_error([&] { (void)wrapper.connect(port_config(panel.slave_path())); },
                             AlpacaError::NotConnected);
    }
    CHECK(wrapper.link_alive());
    (void)wrapper.connect(port_config(panel.slave_path()));
    CHECK_FALSE(wrapper.get_status().light_on);
}

TEST_CASE("Alnitak flat panel wrapper - A port pulled during an exchange loses the link and is released",
          "[alnitak][covercalibrator][fake][link-lost]") {
    FakeAlnitakFlatPanel panel;
    const std::string port = panel.slave_path();
    aln::AlnitakProtocolWrapper wrapper;
    (void)wrapper.connect(port_config(port));
    CHECK(wrapper.disconnect());  // a healthy port is kept
    (void)wrapper.connect(port_config(port));
    panel.set_unplug_on('S');
    require_alpaca_error([&] { (void)wrapper.get_status(); }, AlpacaError::NotConnected);
    CHECK_FALSE(wrapper.link_alive());
    CHECK_FALSE(wrapper.link_fault().empty());
    CHECK_FALSE(is_serial_port_in_use(port));
    require_alpaca_error([&] { wrapper.move_cover(true); }, AlpacaError::NotConnected);
    CHECK_FALSE(wrapper.disconnect());  // no port left to keep
    CHECK(wrapper.link_fault().empty());

    // Pulled during the handshake, then during the version query, where silence is accepted but a pull is not.
    for (const char letter : {'P', 'V'}) {
        CAPTURE(letter);
        FakeAlnitakFlatPanel pulled;
        const auto config = port_config(pulled.slave_path());  // read before the fake cuts its own cable
        pulled.set_unplug_on(letter);
        require_alpaca_error([&] { (void)wrapper.connect(config); }, AlpacaError::NotConnected);
        CHECK(wrapper.link_alive());  // a refused connect is not a lost link
        CHECK(wrapper.link_fault().empty());
        CHECK_FALSE(is_serial_port_in_use(config.serial_port));
    }
}

TEST_CASE("Alnitak flat panel scan - Genuine Arduino ports only, a sibling counted, the rest left alone",
          "[alnitak][covercalibrator][fake][scan]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakeAlnitakFlatPanel by_id_panel;
    FakeAlnitakFlatPanel raw_panel(19);      // no by-id name; the descriptor is Arduino's
    FakeAlnitakFlatPanel unknown(42);        // answers with a product id that is not a panel
    FakeAlnitakFlatPanel silent;             // another Arduino sketch
    FakeAlnitakFlatPanel sibling;            // a connected panel holds it
    FakeAlnitakFlatPanel held;               // another kind of device holds it
    FakeAlnitakFlatPanel clone;              // a CH340 clone, shared with mounts and power boxes
    FakeAlnitakFlatPanel serial_digits;      // 2341 inside a serial number
    const std::string no_tty = "/dev/null";  // a node that cannot be opened as a serial port
    silent.set_muted(true);

    tree.add_by_id_link("usb-Arduino__www.arduino.cc__0043_A-if00", by_id_panel.slave_path());
    tree.add_by_id_link("usb-Arduino__www.arduino.cc__0043_B-if00", unknown.slave_path());
    tree.add_by_id_link("usb-Arduino__www.arduino.cc__0043_C-if00", silent.slave_path());
    tree.add_by_id_link("usb-Arduino__www.arduino.cc__0043_D-if00", sibling.slave_path());
    tree.add_by_id_link("usb-Arduino__www.arduino.cc__0043_E-if00", held.slave_path());
    tree.add_by_id_link("usb-Arduino__www.arduino.cc__0043_F-if00", no_tty);
    tree.add_by_id_link("usb-FTDI_FT232R_USB_UART_A2341X-if00-port0", serial_digits.slave_path());
    tree.add_linked_port("ttyACM0", raw_panel.slave_path(), "2a03", "", "");
    tree.add_linked_port("ttyUSB0", clone.slave_path(), "1a86", "", "USB Serial");

    aln::AlnitakProtocolWrapper holder;
    (void)holder.connect(port_config(sibling.slave_path()));
    auto claim = alpacacore::util::SerialPortClaim::acquire(held.slave_path(), alpacacore::util::SerialClaimKind::Link,
                                                            "Other device");
    REQUIRE(claim.held());

    std::atomic<int> restart_warnings{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                       [&](alpacacore::logging::LogLevel, std::string_view, std::string_view message) {
                                           if (message.find("can restart the board") != std::string_view::npos)
                                               ++restart_warnings;
                                       });
    const int holder_pings = sibling.count(">P000");
    raw_panel.reset_board(std::chrono::milliseconds(1200));  // the probe's open restarted it
    const auto ports = aln::enumerate_alnitak_ports(tree.roots());
    CHECK(restart_warnings.load() == 1);
    REQUIRE(ports.size() == 3);
    CHECK(ports[0].port_path == by_id_panel.slave_path());
    CHECK(ports[0].product_id == 99);
    CHECK(ports[1].port_path == sibling.slave_path());  // counted, never probed
    CHECK(ports[1].product_id == 0);
    CHECK(ports[2].port_path == raw_panel.slave_path());
    CHECK(ports[2].product_id == 19);
    CHECK(sibling.count(">P000") == holder_pings);
    CHECK(held.commands().empty());
    CHECK(clone.commands().empty());
    CHECK(serial_digits.commands().empty());
    CHECK_FALSE(is_serial_port_in_use(by_id_panel.slave_path()));  // a probe keeps no port
    for (const auto* probed : {&by_id_panel, &raw_panel, &unknown, &silent}) {
        for (const auto& command : probed->commands()) {
            CHECK((command == ">P000" || command == "000000>P000"));  // nothing else before it is known
        }
    }

    CHECK(aln::resolve_alnitak_by_index(2, tree.roots()).serial_port == raw_panel.slave_path());
    CHECK(alpaca_error_message([&] { (void)aln::resolve_alnitak_by_index(3, tree.roots()); },
                               AlpacaError::NotConnected) == "Panel index 3 out of range (detected 3)");
    require_alpaca_error([&] { (void)aln::resolve_alnitak_by_index(-1, tree.roots()); }, AlpacaError::NotConnected);
    const alpacacore::test::FakeUsbSerialTree empty;
    CHECK(
        alpaca_error_message([&] { (void)aln::resolve_alnitak_by_index(0, empty.roots()); }, AlpacaError::NotConnected)
            .starts_with(alpacacore::util::serial_auto_detect_failed_message("Alnitak flat panel")));
}

// A synchronous Disconnect that lands while a Connect is in flight but has not reached its transition yet is
// recorded against that Connect (AsyncConnectable obligation 4); the Connect then stays down and sends nothing.
TEST_CASE("Alnitak CoverCalibrator Driver - A synchronous Disconnect before an in-flight Connect keeps it down",
          "[alnitak][covercalibrator][fake]") {
    alpacacore::test::Latch held;
    auto driver = aln::create_alnitak_covercalibrator_by_index(0, 0);  // and never scans this machine
    const alpacacore::test::ReleaseLatchOnExit release{held};
    aln::seams_for_testing(*driver).connection_spawn.set(alpacacore::test::spawn_held_by(held));
    driver->connect();
    REQUIRE(held.wait_entered());
    REQUIRE(driver->get_connecting());
    driver->set_connected(false);  // recorded against the held Connect
    held.release();
    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_last_connect_error().empty());  // the Connect never ran the scan
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("Alnitak CoverCalibrator Driver - the test seams refuse another vendor's driver",
          "[alnitak][covercalibrator][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_covercalibrator(0, config);
    CHECK_THROWS_AS(aln::seams_for_testing(*other), std::bad_cast);
}
#endif
