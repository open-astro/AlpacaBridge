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

// PrimaLuceLab ALTO cover motor. The sweep entry (contract_sweep.h) covers the NotConnected and unsupported
// Action/Command codes (cases 3 and 4); this file carries cases 1, 2 and 5-8 over FakePrimaLuceAlto on a
// FakeTaskClock.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/primalucelab/primalucelab_alto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_alto_link.h>
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "connect_hold_gate.h"
#include "driver_rig.h"
#include "fake_primalucelab.h"
#include "fake_primalucelab_alto.h"
#include "fake_pty_write.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::CalibratorState;
using alpacacore::CoverState;
using alpacacore::test::FakePrimaLuceAlto;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
namespace pll = alpacacore::vendor::primalucelab;

constexpr auto kPeriod = std::chrono::milliseconds(500);
constexpr auto kBound = std::chrono::milliseconds(5000);
// A silent poll waits out its reply timeouts (a first try and a retry) before it fails.
constexpr auto kSilentBound = std::chrono::milliseconds(10000);

// A fake ALTO and a driver on a fake clock, connected and with its poll parked.
struct Rig {
    Rig() {
        alto.set_manual_moves(true);
        driver = pll::create_primalucelab_alto(0, alto.slave_path(), clock);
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
    FakePrimaLuceAlto alto;
    std::unique_ptr<alpacacore::CoverCalibratorDriver> driver;
};

pll::PrimaLuceConnectionConfig port_config(const std::string& port) {
    pll::PrimaLuceConnectionConfig cfg;
    cfg.serial_port = port;
    return cfg;
}

bool contains(const std::string& s, const std::string& needle) { return s.find(needle) != std::string::npos; }

}  // namespace

TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - Defaults", "[primalucelab][covercalibrator][unit]") {
    auto driver = pll::create_primalucelab_alto(0, "/dev/ttyUSB0");
    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::CoverCalibrator);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "PrimaLuceLab ALTO");  // no MODNAME reply has named the model yet
    CHECK(driver->get_connecting() == false);
    CHECK(driver->get_device_firmware() == std::nullopt);
    CHECK(driver->get_link_fault().empty());
}

TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - Device metadata", "[primalucelab][covercalibrator][unit]") {
    auto driver = pll::create_primalucelab_alto(3, "/dev/ttyUSB0");
    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "PrimaLuceLab ALTO telescope cover motor over USB serial");
    CHECK(driver->get_driver_info() == "AlpacaCore PrimaLuceLab ALTO CoverCalibrator Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 2);
    CHECK(driver->get_unique_id() == "PRIMALUCELAB_ALTO_3");
}

// Falsified by: primalucelab_alto_link.cpp primalucelab_is_alto() taking a GIOTTO or focuser MODNAME, or
// refusing a spelling of ALTO.
TEST_CASE("PrimaLuceLab ALTO - MODNAME names an ALTO in each spelling", "[primalucelab][covercalibrator][unit]") {
    CHECK(pll::primalucelab_is_alto("ALTO1"));  // the rig's ALTO-1 and ALTO-2
    CHECK(pll::primalucelab_is_alto("ALTO2"));
    CHECK(pll::primalucelab_is_alto("ALTO"));
    CHECK(pll::primalucelab_is_alto("ALTO-2"));
    CHECK(pll::primalucelab_is_alto("ALTO 3L"));
    CHECK(pll::primalucelab_is_alto("Alto_1"));
    CHECK_FALSE(pll::primalucelab_is_alto("GIOTTO"));
    CHECK_FALSE(pll::primalucelab_is_alto("ESATTO2"));
    CHECK_FALSE(pll::primalucelab_is_alto(""));
}

TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - Device specifics once connected",
          "[primalucelab][covercalibrator][unit]") {
    Rig rig;
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_name() == "PrimaLuceLab ALTO2");  // the MODNAME reply named the model
    REQUIRE(rig.driver->get_device_firmware().has_value());
    CHECK(*rig.driver->get_device_firmware() == "1.03.11");
    const auto description = rig.driver->get_description();
    CHECK(contains(description, " on " + rig.alto.slave_path()));
    CHECK(contains(description, ", SN ALTO200042"));
    CHECK(rig.alto.count("CAL_ALTO") == 0);  // calibration is never sent
    CHECK(rig.alto.count("\"set\"") == 0);   // nothing is written to the unit at connect

    rig.driver->set_connected(false);
    CHECK(rig.driver->get_device_firmware() == std::nullopt);
    CHECK(rig.driver->get_name() == "PrimaLuceLab ALTO2");  // the model stays known after a disconnect
}

// Falsified by: primalucelab_alto_link.cpp move_to() sending a position outside 0..100, or status() taking a
// value far outside it as a position.
TEST_CASE("PrimaLuceLab ALTO - Value range validation", "[primalucelab][covercalibrator][unit]") {
    FakePrimaLuceAlto alto;
    alto.set_polls(0);
    pll::AltoLink link;
    require_alpaca_error([&] { (void)link.status(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)link.move_to(100); }, AlpacaError::NotConnected);
    (void)link.connect(port_config(alto.slave_path()));

    CHECK(link.move_to(150) == pll::PrimaLuceAck::Accepted);
    CHECK(alto.moves_to(100) == 1);
    CHECK(link.status().position == 100);
    CHECK(link.move_to(-5) == pll::PrimaLuceAck::Accepted);
    CHECK(alto.moves_to(0) == 1);
    CHECK(link.status().position == 0);

    alto.override_value("POSITION", "5000");
    require_alpaca_error([&] { (void)link.status(); }, AlpacaError::DriverException);
    link.disconnect();
}

TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - Unsupported members", "[primalucelab][covercalibrator][unit]") {
    auto driver = pll::create_primalucelab_alto(0, "/dev/ttyUSB0");
    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&]() { driver->action("test", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("test", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("test", false); }, AlpacaError::MethodNotImplemented);
}

// Falsified by: primalucelab_alto_driver.cpp calibrator members answering before the connection check, or with
// another code than PropertyNotImplemented / MethodNotImplemented once connected.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - The calibrator is not present",
          "[primalucelab][covercalibrator][unit]") {
    auto driver = pll::create_primalucelab_alto(0, "/dev/ttyUSB0");
    require_alpaca_error([&]() { (void)driver->get_max_brightness(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_brightness(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_calibrator_state(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_calibrator_changing(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->calibrator_on(1); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->calibrator_off(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_brightness(1); }, AlpacaError::NotConnected);

    Rig rig;
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::NotPresent);
    CHECK_FALSE(rig.driver->get_calibrator_changing());
    require_alpaca_error([&]() { (void)rig.driver->get_max_brightness(); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&]() { (void)rig.driver->get_brightness(); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&]() { rig.driver->calibrator_on(1); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { rig.driver->calibrator_off(); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { rig.driver->set_brightness(1); }, AlpacaError::MethodNotImplemented);
    CHECK(rig.alto.count("BRIGHTNESS") == 0);
}

TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - State machine", "[primalucelab][covercalibrator][unit]") {
    auto driver = pll::create_primalucelab_alto(0, "/dev/ttyUSB0");
    require_alpaca_error([&]() { (void)driver->get_cover_state(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_cover_moving(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->open_cover(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->halt_cover(); }, AlpacaError::NotConnected);
    CHECK(driver->get_device_state().empty());

    Rig rig;
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
    CHECK_FALSE(rig.driver->get_cover_moving());
    CHECK_FALSE(rig.driver->get_device_state().empty());

    rig.driver->set_connected(false);
    CHECK_FALSE(rig.driver->get_connected());
    require_alpaca_error([&]() { (void)rig.driver->get_cover_state(); }, AlpacaError::NotConnected);
}

// Falsified by: primalucelab_alto_driver.cpp start_cover_move() sending another position than 100 / 0, or not
// reporting Moving before the first poll after the command.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - Open and close the cover",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());

    rig.driver->open_cover();
    CHECK(rig.alto.moves_to(100) == 1);
    // Moving at once, before any poll has seen the motor.
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    CHECK(rig.driver->get_cover_moving());
    rig.tick(2);
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);

    rig.alto.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Open);
    CHECK_FALSE(rig.driver->get_cover_moving());

    rig.driver->close_cover();
    CHECK(rig.alto.moves_to(0) == 1);
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    rig.alto.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
}

// Falsified by: primalucelab_alto_driver.cpp end_of() taking a part-way position as an end.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A cover at rest part-way is Unknown",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    rig.alto.set_position(55);
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_cover_state() == CoverState::Unknown);
    rig.alto.set_position(100);
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Open);
}

// Falsified by: primalucelab_alto_driver.cpp cover_state_locked() reporting a stop short of the end as Open or
// Closed, or failing it inside the start grace.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A cover that stops short is an Error until the next command",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.alto.set_stop_short(40);
    rig.driver->open_cover();
    rig.alto.finish_move();  // stops part-way
    rig.tick();
    // Inside the start grace the stop can still be the motor not yet reporting.
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    rig.tick(7);  // past the 3 s grace
    CHECK(rig.driver->get_cover_state() == CoverState::Error);
    rig.tick(2);
    CHECK(rig.driver->get_cover_state() == CoverState::Error);  // kept, not re-derived

    rig.driver->close_cover();  // a new command clears it
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    rig.alto.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
}

// Falsified by: primalucelab_alto_driver.cpp kMoveTimeout not bounding a move.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A move past its time limit is an Error",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick(238);  // 119 s: still moving
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    rig.tick(4);  // past 120 s
    CHECK(rig.driver->get_cover_state() == CoverState::Error);
}

// Falsified by: primalucelab_alto_driver.cpp halt_cover() not sending MOT_STOP, or still reporting Moving after it.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - HaltCover stops the motor and the Moving report",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    REQUIRE(rig.driver->get_cover_state() == CoverState::Moving);
    rig.driver->halt_cover();
    CHECK(rig.alto.count("\"MOT_STOP\"") == 1);
    CHECK_FALSE(rig.alto.moving());
    CHECK(rig.driver->get_cover_state() == CoverState::Unknown);  // part-way, no longer Moving
    CHECK_FALSE(rig.driver->get_cover_moving());
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Unknown);

    rig.driver->halt_cover();  // at rest: a second stop is harmless
    CHECK(rig.driver->get_cover_state() == CoverState::Unknown);
}

// Issue #3914: one lost MOT_STOP, and HaltCover returned as done with the arm still moving.
// Falsified by: primalucelab_alto_driver.cpp halt_cover() sending MOT_STOP once (kStopTries 1).
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A lost stop is sent again",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    rig.alto.silence("\"MOT_STOP\"", 2);
    rig.driver->halt_cover();
    CHECK(rig.alto.count("\"MOT_STOP\"") == 3);
    CHECK_FALSE(rig.alto.moving());
    CHECK_FALSE(rig.driver->get_cover_moving());
}

// Falsified by: primalucelab_alto_driver.cpp halt_cover() returning when no MOT_STOP was answered.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A stop never answered throws and the cover stays Moving",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    rig.alto.silence("\"MOT_STOP\"");
    const auto why =
        alpacacore::test::alpaca_error_message([&] { rig.driver->halt_cover(); }, AlpacaError::DriverException);
    CHECK(contains(why, "did not answer the stop"));
    CHECK(rig.alto.count("\"MOT_STOP\"") == 3);  // bounded
    CHECK(rig.alto.moving());
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    CHECK(rig.driver->get_cover_moving());
}

// No source shows the reply of a real ALTO to MOT_STOP, only that one comes within 20 ms (ConformU). A unit that stops
// and says so in other words must not get an error.
// Falsified by: primalucelab_transport.cpp command() reading an answer without "done", or one with no "res", as Silent.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - Any answer to the stop that is not a refusal counts",
          "[primalucelab][covercalibrator][fake]") {
    const std::string line = GENERATE(std::string(R"({"res":{"cmd":{"MOT1":{"MOT_STOP":"done"}}}})"),
                                      std::string(R"({"res":{"cmd":{"MOT1":{"MOT_STOP":""}}}})"),
                                      std::string(R"({"res":{"cmd":{"MOT_STOP":"done"}}})"),
                                      std::string(R"({"res":{"cmd":{"MOT1":"stop"}}})"), std::string("stopped"));
    CAPTURE(line);
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    rig.alto.answer_with("\"MOT_STOP\"", line);
    CHECK_NOTHROW(rig.driver->halt_cover());
    CHECK(rig.alto.count("\"MOT_STOP\"") == 1);  // answered: not sent again
    CHECK_FALSE(rig.driver->get_cover_moving());
}

// Such a line is also what a late answer to an earlier command looks like, so it is waited past first (issue #3598).
// Falsified by: primalucelab_transport.cpp command() answering Silent although a line was skipped (three stops, then an
// error).
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - An answer to the stop that names another key counts",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    rig.alto.answer_with("\"MOT_STOP\"", R"({"res":{"cmd":{"MOT1":{"STATUS":{"MST":"stop"}}}}})");
    CHECK_NOTHROW(rig.driver->halt_cover());
    CHECK(rig.alto.count("\"MOT_STOP\"") == 1);
    CHECK_FALSE(rig.driver->get_cover_moving());
}

// The rig's ALTO writes "ERROR" where the GIOTTO writes "Error:". Where it sits in a refused command is not on record.
// Falsified by: primalucelab_transport.cpp command() looking for the ERROR only under res.<verb>.<node> (HaltCover
// returns as done with the arm still moving).
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - An ERROR outside the node refuses the stop too",
          "[primalucelab][covercalibrator][fake]") {
    const std::string line = GENERATE(std::string(R"({"res":{"cmd":{"ERROR":"invalid command"}}})"),
                                      std::string(R"({"res":{"ERROR":"invalid command"}})"),
                                      std::string("ERROR: Obj's name not found or invalid command"));
    CAPTURE(line);
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    rig.alto.answer_with("\"MOT_STOP\"", line);
    require_alpaca_error([&] { rig.driver->halt_cover(); }, AlpacaError::DriverException);
    CHECK(rig.alto.count("\"MOT_STOP\"") == 1);
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
}

// The stop is held at the log line of its answer, inside the exchange, for as long as the test needs.
// Falsified by: primalucelab_alto_driver.cpp halt_cover() holding mutex_ over the stop exchange.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A stop waiting for its answer does not block CoverState",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    rig.alto.answer_with("\"MOT_STOP\"", R"({"res":{"cmd":{"MOT1":{"MOT_STOP":"ok"}}}})");
    alpacacore::test::Latch answer;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message.find("No \"done\"") == 0) answer.block();
                                             });
    auto halt = std::async(std::launch::async,
                           [&] { return alpacacore::test::worker_code_of([&] { rig.driver->halt_cover(); }); });
    const bool waiting = answer.wait_entered();
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);  // no stop has been accepted yet
    answer.release();
    CHECK(halt.get() == 0);
    CHECK(waiting);
    CHECK_FALSE(rig.driver->get_cover_moving());
}

// Issue #3914. Falsified by: primalucelab_alto_driver.cpp halt_cover() refusing on a latched fault before it sends the
// stop.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - The stop is sent while the status poll is faulted",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    rig.alto.silence("\"POSITION\"");
    rig.tick(3, kSilentBound);
    REQUIRE_FALSE(rig.driver->get_link_fault().empty());
    rig.driver->halt_cover();
    CHECK(rig.alto.count("\"MOT_STOP\"") == 1);
    CHECK_FALSE(rig.alto.moving());
}

// Falsified by: primalucelab_alto_driver.cpp teardown_locked() clearing connected_ without command_mutex_.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A Disconnect waits for a stop in flight",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    rig.alto.silence("\"MOT_STOP\"", 2);  // the first two stops wait out their reply timeouts, the third is answered
    auto halt = std::async(std::launch::async,
                           [&] { return alpacacore::test::worker_code_of([&] { rig.driver->halt_cover(); }); });
    REQUIRE(alpacacore::test::wait_until([&] { return rig.alto.count("\"MOT_STOP\"") >= 1; }));
    rig.driver->set_connected(false);
    CHECK(rig.alto.count("\"MOT_STOP\"") == 3);
    CHECK(halt.get() == 0);
    CHECK_FALSE(rig.alto.moving());
}

// The command passes its connection check, and a Disconnect comes in before it takes the command lock. The Disconnect
// is still joining the poll, whose reply is held, so the port is open and the ALTO would take the move.
// Falsified by: primalucelab_alto_driver.cpp start_cover_move() without the connection check under command_mutex_ (the
// cover moves after the Disconnect).
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A cover move a Disconnect overtakes is not sent",
          "[primalucelab][covercalibrator][fake]") {
    const bool open = GENERATE(true, false);
    CAPTURE(open);
    alpacacore::test::TaskClockWithReadHook clock;
    FakePrimaLuceAlto alto;
    alto.set_manual_moves(true);
    auto driver = pll::create_primalucelab_alto(0, alto.slave_path(), clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock.inner, kBound));
    alto.clear_requests();

    alpacacore::test::ConnectHoldGate reply;
    alto.hold_next_reply(std::chrono::milliseconds(1));
    clock.inner.advance(kPeriod);
    REQUIRE(reply.wait_entered(kBound));  // the poll is on the wire

    std::future<void> disconnect;
    bool down = false;
    clock.on_now = [&] {  // inside the command's connection check, on this thread
        clock.on_now = {};
        disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
        down = alpacacore::test::wait_until([&] { return !driver->get_connected(); });
    };
    const int code = alpacacore::test::error_code_of([&] { open ? driver->open_cover() : driver->close_cover(); });
    reply.release();
    REQUIRE(disconnect.valid());
    disconnect.get();
    CHECK(down);
    CHECK(code == static_cast<int>(AlpacaError::NotConnected));
    CHECK(alto.count("\"set\"") == 0);
}

// Falsified by: primalucelab_alto_driver.cpp start_cover_move() / halt_cover() ignoring a refusal.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A refused move or stop throws and keeps the state",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.alto.refuse("\"POSITION\":100");
    const auto why =
        alpacacore::test::alpaca_error_message([&] { rig.driver->open_cover(); }, AlpacaError::DriverException);
    CHECK(contains(why, "calibrated"));
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);

    rig.alto.set_text_errors(true);
    rig.alto.refuse("\"MOT_STOP\"");
    require_alpaca_error([&] { rig.driver->halt_cover(); }, AlpacaError::DriverException);
    CHECK(rig.alto.count("\"MOT_STOP\"") == 1);  // a refusal is an answer: not sent again
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
}

// Falsified by: primalucelab_alto_driver.cpp cover_state_locked() reporting a move started outside the driver as
// anything but Moving, or its end as anything but that end.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A move started outside the driver reads Moving",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.alto.start_external_move(100);
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    rig.alto.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Open);
    CHECK(rig.alto.count("\"set\"") == 0);
}

// Falsified by: primalucelab_alto_driver.cpp note_settled() keeping the target once a poll finds the cover still at
// its end, so a move outside the driver more than 120 s after the command reads Error instead of Moving.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A finished move does not claim a later outside move",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    rig.alto.finish_move();
    rig.tick(242);  // past the 120 s limit, the cover open and still
    CHECK(rig.driver->get_cover_state() == CoverState::Open);

    rig.alto.start_external_move(0);
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    rig.alto.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
    CHECK(rig.alto.moves_to(0) == 0);  // the driver sent no close
}

// Falsified by: primalucelab_alto_driver.cpp probe() / PolledState config not faulting after three silent polls,
// or not recovering once the unit answers again.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A silent ALTO faults, then recovers",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.alto.set_silent(true);
    rig.tick(3, kSilentBound);
    CHECK(rig.driver->get_connected());  // a young fault keeps Connected
    CHECK(rig.driver->get_cover_state() == CoverState::Unknown);
    CHECK_FALSE(rig.driver->get_link_fault().empty());
    require_alpaca_error([&]() { rig.driver->open_cover(); }, AlpacaError::DriverException);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::NotPresent);  // static: still answers

    rig.alto.set_silent(false);
    rig.tick(1, kSilentBound);
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);
}

// Falsified by: primalucelab_alto_driver.cpp on_lost / probe() not losing the link on a port gone.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - An unplugged ALTO loses the link",
          "[primalucelab][covercalibrator][link-lost]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.alto.unplug();
    rig.clock.advance(kPeriod);
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    CHECK_FALSE(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_link_fault().empty());
    require_alpaca_error([&]() { (void)rig.driver->get_cover_state(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { rig.driver->open_cover(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { rig.driver->calibrator_off(); }, AlpacaError::NotConnected);
    rig.driver->set_connected(false);  // the teardown over a lost link does not throw
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());  // decision 0009 rule 5
}

// Falsified by: primalucelab_alto_driver.cpp probe() and the PolledState on_lost callback not calling
// link_lost_at_.note(), or a Connect not consuming the stamp.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A lost link stamps its loss time once; a Connect consumes it",
          "[primalucelab][covercalibrator][fake][link-lost]") {
    using namespace std::chrono_literals;
    {
        Rig rig;  // a port gone: the probe stamps the loss
        REQUIRE(rig.connect());
        CHECK_FALSE(pll::consume_primalucelab_alto_link_lost_at_for_testing(*rig.driver).has_value());
        rig.alto.unplug();
        rig.clock.advance(kPeriod);
        const auto lost_at = rig.clock.now();
        REQUIRE(rig.clock.wait_for_woken_settled(kBound));
        REQUIRE_FALSE(rig.driver->get_connected());
        rig.clock.advance(5s);  // a later read keeps the first detection's time
        CHECK(pll::consume_primalucelab_alto_link_lost_at_for_testing(*rig.driver) == lost_at);
        CHECK_FALSE(pll::consume_primalucelab_alto_link_lost_at_for_testing(*rig.driver).has_value());
    }
    {
        Rig rig;  // a silent unit past the staleness bound: the on_lost callback stamps it, a Connect consumes it
        const auto lose = [&] {
            rig.alto.set_silent(true);
            rig.tick(3, kSilentBound);
            rig.clock.advance(31s);
            const auto lost_at = rig.clock.now();
            REQUIRE(rig.clock.wait_for_woken_settled(kSilentBound));
            REQUIRE_FALSE(rig.driver->get_connected());
            rig.alto.set_silent(false);
            return lost_at;
        };
        REQUIRE(rig.connect());
        lose();
        REQUIRE(rig.connect());
        CHECK_FALSE(pll::consume_primalucelab_alto_link_lost_at_for_testing(*rig.driver).has_value());

        const auto lost_at = lose();
        CHECK(pll::consume_primalucelab_alto_link_lost_at_for_testing(*rig.driver) == lost_at);
    }
}

// Falsified by: primalucelab_alto_link.cpp connect() taking a unit whose MODNAME is not an ALTO.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A port with no ALTO refuses the connect",
          "[primalucelab][covercalibrator][fake]") {
    auto absent = pll::create_primalucelab_alto(0, "/dev/alpacacore-primalucelab-alto-absent");
    require_alpaca_error([&]() { absent->set_connected(true); }, AlpacaError::NotConnected);
    CHECK_FALSE(absent->get_connected());

    FakePrimaLuceAlto giotto;
    giotto.set_modname("GIOTTO");
    auto driver = pll::create_primalucelab_alto(0, giotto.slave_path());
    const auto why =
        alpacacore::test::alpaca_error_message([&] { driver->set_connected(true); }, AlpacaError::NotConnected);
    CHECK(contains(why, "GIOTTO"));
    CHECK_FALSE(driver->get_connected());
    CHECK(giotto.count("\"set\"") == 0);
}

// Falsified by: primalucelab_alto_link.cpp connect() opening an empty port path, or taking a unit that refused
// every MODNAME get as an ALTO.
TEST_CASE("PrimaLuceLab ALTO link - connect refuses an empty port and a unit that never names itself",
          "[primalucelab][covercalibrator][fake]") {
    pll::AltoLink link;
    const auto empty =
        alpacacore::test::alpaca_error_message([&] { (void)link.connect(port_config("")); }, AlpacaError::NotConnected);
    CHECK(contains(empty, "no serial port"));

    FakePrimaLuceAlto alto;
    alto.refuse("\"MODNAME\"");
    const auto why = alpacacore::test::alpaca_error_message([&] { (void)link.connect(port_config(alto.slave_path())); },
                                                            AlpacaError::NotConnected);
    CHECK(contains(why, "No PrimaLuceLab ALTO answered"));
    CHECK(alto.count("\"MODNAME\"") == 3);  // every handshake attempt was sent
    CHECK(link.link_fault().empty());       // nothing was held
}

// Falsified by: primalucelab_alto_driver.cpp set_connected(true) taking Connected when PolledState::start() published
// no frame (the first status poll read no usable position).
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A first status with no usable position refuses the connect",
          "[primalucelab][covercalibrator][fake]") {
    FakePrimaLuceAlto alto;
    alto.override_value("POSITION", "5000");
    auto driver = pll::create_primalucelab_alto(0, alto.slave_path());
    const auto why =
        alpacacore::test::alpaca_error_message([&] { driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK(contains(why, "first status poll"));
    CHECK_FALSE(driver->get_connected());
    CHECK(alto.count("\"set\"") == 0);
}

// An ALTO without its 12 V supply answers every MOT1 get with {"ERROR":"12V_PowerSupply_Error"}. Connect said only
// "did not answer the first status poll", which reads as a dead link (fork rig, 2026-12-12, #3601).
// Falsified by: primalucelab_alto_driver.cpp set_connected(true) refusing without the last failed poll's reason.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - Connect without 12 V names the missing supply",
          "[primalucelab][covercalibrator][fake]") {
    FakePrimaLuceAlto alto;
    alto.refuse("\"MOT1\"", "12V_PowerSupply_Error");
    auto driver = pll::create_primalucelab_alto(0, alto.slave_path());
    const auto why =
        alpacacore::test::alpaca_error_message([&] { driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK(contains(why, "first status poll"));
    CHECK(contains(why, "no 12 V power"));
    CHECK(contains(why, "plug in its 12 V supply"));
    CHECK_FALSE(driver->get_connected());
}

// An ALTO that answers the handshake and then leaves the MOT1 status get unanswered (hung firmware) fails Connect with
// the transport's own "did not answer" reason, not the bare "did not answer the first status poll" (#3601).
// Falsified by: primalucelab_alto_driver.cpp probe() not recording a silent poll's reason for set_connected(true).
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - Connect to an ALTO that never answers the status poll says so",
          "[primalucelab][covercalibrator][fake]") {
    FakePrimaLuceAlto alto;
    alto.silence("\"MOT1\"");
    auto driver = pll::create_primalucelab_alto(0, alto.slave_path());
    const auto why =
        alpacacore::test::alpaca_error_message([&] { driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK(contains(why, "first status poll failed"));
    CHECK(contains(why, "did not answer"));
    CHECK(contains(why, "MOT1"));
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: primalucelab_alto_link.cpp connect() refusing a unit that does not answer SN or SWVERS.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A unit that answers no SN or firmware still connects",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    rig.alto.refuse("\"SN\"");
    rig.alto.refuse("\"SWVERS\"");
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_device_firmware() == std::nullopt);
    CHECK_FALSE(contains(rig.driver->get_description(), "SN"));
}

// Falsified by: primalucelab_alto_link.cpp status() requiring the two-key get.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A unit that answers one key a get still reads its state",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    rig.alto.set_two_key_gets(false);
    rig.alto.set_position(100);
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_cover_state() == CoverState::Open);
}

TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A deferred driver needs a resolver; it resolves at connect",
          "[primalucelab][covercalibrator][fake]") {
    FakeTaskClock clock;
    require_alpaca_error([&] { (void)pll::create_primalucelab_alto_deferred(0, {}, clock); },
                         AlpacaError::InvalidValue);

    FakePrimaLuceAlto alto;
    int resolved = 0;
    auto driver = pll::create_primalucelab_alto_deferred(
        0,
        [&] {
            ++resolved;
            return port_config(alto.slave_path());
        },
        clock);
    CHECK(resolved == 0);  // nothing is scanned at construction
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    CHECK(resolved == 1);
    driver->set_connected(false);

    auto empty = pll::create_primalucelab_alto_deferred(0, [] { return pll::PrimaLuceConnectionConfig{}; }, clock);
    require_alpaca_error([&] { empty->set_connected(true); }, AlpacaError::NotConnected);
}

// Falsified by: primalucelab_alto_driver.cpp resolve_primalucelab_alto_by_index() taking an index past the units
// found, or an empty scan, as a port.
TEST_CASE("PrimaLuceLab ALTO - Auto-detect by index refuses an empty scan and an index past it",
          "[primalucelab][covercalibrator][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakePrimaLuceAlto alto;
    tree.add_linked_port("ttyUSB0", alto.slave_path(), "10c4", "Silicon Labs", "CP2102N USB to UART Bridge Controller");
    CHECK(pll::resolve_primalucelab_alto_by_index(0, tree.roots()).serial_port ==
          std::filesystem::canonical(alto.slave_path()).string());
    require_alpaca_error([&] { (void)pll::resolve_primalucelab_alto_by_index(1, tree.roots()); },
                         AlpacaError::InvalidValue);
    alpacacore::test::FakeUsbSerialTree empty;
    require_alpaca_error([&] { (void)pll::resolve_primalucelab_alto_by_index(0, empty.roots()); },
                         AlpacaError::NotConnected);
    auto by_index = pll::create_primalucelab_alto_by_index(0, 0);
    CHECK(by_index->get_device_type() == alpacacore::DeviceType::CoverCalibrator);
}

// Falsified by: primalucelab_alto_link.cpp kAltoOwner equal to the focuser's owner name (the focuser scan would
// count a connected ALTO's port as its own sibling), or enumerate_primalucelab_alto_ports() probing a port a
// connected ALTO holds or counting a focuser.
TEST_CASE("PrimaLuceLab ALTO scan - finds ALTO units only; a connected ALTO's port is skipped by the focuser scan",
          "[primalucelab][covercalibrator][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakePrimaLuceAlto free_alto;
    FakePrimaLuceAlto connected_alto;
    alpacacore::test::FakePrimaLuceLab focuser;  // an ESATTO on a CP210x: the ALTO scan refuses it
    const char* cp210x = "Silicon Labs";
    const char* bridge = "CP2102N USB to UART Bridge Controller";
    tree.add_linked_port("ttyUSB0", free_alto.slave_path(), "10c4", cp210x, bridge);
    tree.add_linked_port("ttyUSB1", connected_alto.slave_path(), "10c4", cp210x, bridge);
    tree.add_linked_port("ttyUSB2", focuser.slave_path(), "10c4", cp210x, bridge);

    FakeTaskClock clock;
    auto driver = pll::create_primalucelab_alto(0, connected_alto.slave_path(), clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    const int handshakes = connected_alto.count("\"MODNAME\"");
    const auto canonical = [](const std::string& path) { return std::filesystem::canonical(path).string(); };

    const auto altos = pll::enumerate_primalucelab_alto_ports(tree.roots());
    std::vector<std::string> found;
    for (const auto& p : altos) found.push_back(p.port_path);
    CHECK(altos.size() == 2);
    CHECK(std::count(found.begin(), found.end(), canonical(free_alto.slave_path())) == 1);
    CHECK(std::count(found.begin(), found.end(), canonical(connected_alto.slave_path())) == 1);  // kept its place

    const auto focusers = pll::enumerate_primalucelab_ports(tree.roots());
    REQUIRE(focusers.size() == 1);
    CHECK(focusers[0].port_path == canonical(focuser.slave_path()));
    CHECK(connected_alto.count("\"MODNAME\"") == handshakes);  // neither scan probed the held port
    CHECK(driver->get_connected());
    driver->set_connected(false);
    pll::reset_primalucelab_link_registry_for_testing();
}

TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A connect after a lost link starts from a clean driver",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.alto.set_stop_short(30);
    rig.driver->open_cover();
    rig.alto.finish_move();
    rig.tick(8);
    REQUIRE(rig.driver->get_cover_state() == CoverState::Error);
    rig.alto.set_silent(true);
    rig.tick(3, kSilentBound);
    rig.clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver->get_connected(); }, kBound));

    rig.alto.set_silent(false);
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_cover_state() == CoverState::Unknown);  // at rest part-way; the old failure is gone
    CHECK(rig.driver->get_link_fault().empty());
}

TEST_CASE(
    "PrimaLuceLab ALTO CoverCalibrator Driver - A synchronous Disconnect before an in-flight Connect keeps it "
    "down",
    "[primalucelab][covercalibrator][fake]") {
    FakePrimaLuceAlto alto;
    auto held = std::make_shared<alpacacore::test::Latch>();
    auto driver = pll::create_primalucelab_alto(0, alto.slave_path());
    pll::set_connection_spawn_for_testing(*driver, [held](std::function<void()> body) {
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
    CHECK(alto.requests().empty());  // the Connect never opened the port
}
