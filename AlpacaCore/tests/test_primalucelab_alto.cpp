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
// Action/Command codes (cases 3 and 4), test_primalucelab_units.cpp the cases it shares with the GIOTTO;
// this file carries its own, over FakePrimaLuceAlto on a FakeTaskClock.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/vendor/primalucelab/primalucelab_alto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_alto_link.h>
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <thread>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_primalucelab_alto.h"
#include "fake_task_clock.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::CalibratorState;
using alpacacore::CoverState;
using alpacacore::test::alpaca_error_message;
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

// Falsified by: primalucelab_alto_driver.cpp cover_state_locked() measuring the start grace on the clock and not on the
// frame, so the frame of an early poll fails the move while later polls go unanswered.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - Missed polls after an early frame do not fail the move",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.alto.set_stop_short(40);
    rig.driver->open_cover();
    rig.alto.finish_move();
    rig.tick();
    rig.alto.set_silent(true);
    alpacacore::test::tick(rig.clock, std::chrono::seconds(3), std::chrono::seconds(10));  // one missed poll
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    rig.alto.set_silent(false);
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Error);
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
    CHECK(alpaca_error_message([&] { (void)rig.driver->get_cover_moving(); }, AlpacaError::DriverException) ==
          "ALTO cover move failed: the ALTO stopped at position 40 before reaching its end");

    rig.driver->close_cover();  // a new command clears it
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    CHECK(rig.driver->get_cover_moving());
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
    // CoverMoving is the first read that sees the failure here.
    CHECK(alpaca_error_message([&] { (void)rig.driver->get_cover_moving(); }, AlpacaError::DriverException) ==
          "ALTO cover move failed: the ALTO did not reach its end within 120 s");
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

// Falsified by: primalucelab_alto_driver.cpp poll_frame() dropping the halt while the motor still runs down.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A halted motor running down reads Unknown, not Moving",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    rig.alto.set_coast_on_stop(true);
    rig.driver->halt_cover();
    REQUIRE(rig.alto.moving());
    for (int i = 0; i < 3; ++i) {
        CHECK(rig.driver->get_cover_state() == CoverState::Unknown);
        CHECK_FALSE(rig.driver->get_cover_moving());
        rig.tick();
    }
    rig.alto.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Open);
}

// Falsified by: primalucelab_alto_driver.cpp poll_frame() carrying the halt past the first stopped frame.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A move from outside after a halt reads Moving",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    rig.driver->halt_cover();
    rig.tick();
    REQUIRE(rig.driver->get_cover_state() == CoverState::Unknown);

    rig.alto.start_external_move(0);
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    CHECK(rig.driver->get_cover_moving());
    rig.alto.finish_move();
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Closed);

    rig.driver->halt_cover();  // at rest: it claims no later movement either
    rig.alto.start_external_move(100);
    rig.tick();
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
}

// Falsified by: primalucelab_alto_driver.cpp halt_cover() sending MOT_STOP once.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A lost stop is sent again",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    rig.alto.ignore("\"MOT_STOP\"", 2);
    rig.driver->halt_cover();
    CHECK(rig.alto.count("\"MOT_STOP\"") == 3);
    CHECK_FALSE(rig.alto.moving());
    CHECK_FALSE(rig.driver->get_cover_moving());
}

// Issue #3922: a stop that the port did not take ended the tries, so the cover ran on.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A stop that was never written is sent again",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    SECTION("the last try goes out") {
        const alpacacore::test::RefusedWrite refused("\"MOT_STOP\"", 2);
        rig.driver->halt_cover();
        CHECK(rig.alto.count("\"MOT_STOP\"") == 1);
        CHECK_FALSE(rig.alto.moving());
        CHECK_FALSE(rig.driver->get_cover_moving());
    }
    SECTION("no try goes out") {
        const alpacacore::test::RefusedWrite refused("\"MOT_STOP\"", 3);
        require_alpaca_error([&] { rig.driver->halt_cover(); }, AlpacaError::DriverException);
        CHECK(rig.alto.count("\"MOT_STOP\"") == 0);  // bounded: a fourth try would go out
        CHECK(rig.alto.moving());
        CHECK(rig.driver->get_cover_moving());
    }
}

// Falsified by: primalucelab_alto_driver.cpp halt_cover() returning when no MOT_STOP was answered.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A stop never answered throws and the cover stays Moving",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    rig.alto.ignore("\"MOT_STOP\"");
    const auto why = alpaca_error_message([&] { rig.driver->halt_cover(); }, AlpacaError::DriverException);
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

// Falsified by: primalucelab_alto_driver.cpp halt_cover() holding mutex_ over the stop exchange.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A stop waiting for its answer does not block CoverState",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    rig.alto.ignore("\"MOT_STOP\"");
    std::atomic<bool> halted{false};
    std::atomic<int> code{0};
    std::jthread halter([&] {
        code.store(alpacacore::test::error_code_of([&] { rig.driver->halt_cover(); }));
        halted.store(true);
    });
    REQUIRE(alpacacore::test::wait_until([&] { return rig.alto.count("\"MOT_STOP\"") >= 1; }, kBound));
    CHECK(rig.driver->get_cover_state() == CoverState::Moving);
    CHECK(rig.driver->get_cover_moving());
    CHECK_FALSE(halted.load());  // both reads answered while the stop still waited
    halter.join();
    CHECK(code.load() == AlpacaError::DriverException);
}

// Falsified by: primalucelab_alto_driver.cpp teardown_locked() unpublishing the unit without command_mutex_.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A Disconnect waits for a stop in flight",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    rig.alto.ignore("\"MOT_STOP\"", 2);  // the first two stops wait out their reply timeouts, the third is answered
    std::atomic<int> code{-1};
    std::jthread halter([&] { code.store(alpacacore::test::error_code_of([&] { rig.driver->halt_cover(); })); });
    REQUIRE(alpacacore::test::wait_until([&] { return rig.alto.count("\"MOT_STOP\"") >= 1; }, kBound));
    std::jthread disconnecter([&] { rig.driver->set_connected(false); });
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver->get_connected(); }, kSilentBound));
    CHECK(rig.alto.count("\"MOT_STOP\"") == 3);  // Connected read true until the stop had its answer
    disconnecter.join();
    halter.join();
    CHECK(code.load() == 0);
    CHECK_FALSE(rig.alto.moving());
}

// Falsified by: primalucelab_alto_driver.cpp halt_cover() refusing on a latched fault before it sends the stop.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - The stop is sent while the status poll is faulted",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->open_cover();
    rig.tick();
    rig.alto.ignore("\"POSITION\"");
    rig.tick(3, kSilentBound);
    REQUIRE_FALSE(rig.driver->get_link_fault().empty());
    rig.driver->halt_cover();
    CHECK_FALSE(rig.alto.moving());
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

// Issue #3922: a failed write read as an unanswered command, so OpenCover returned and CoverState read Moving.
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A move that was never written throws and is not reported",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    const alpacacore::test::RefusedWrite refused("\"POSITION\":100");
    require_alpaca_error([&]() { rig.driver->open_cover(); }, AlpacaError::DriverException);
    CHECK(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_cover_moving());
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

// The command passed its connection check before the Disconnect and takes the command lock after it. The held poll
// keeps the port open meanwhile, so the ALTO would still take the move.
// #3922: Falsified by: primalucelab_alto_driver.cpp start_cover_move() without the connection check under
// command_mutex_ (the cover moves after the Disconnect, and the exchange keeps the port from an immediate Connect).
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - A cover command a Disconnect overtakes is refused",
          "[primalucelab][covercalibrator][fake]") {
    const bool open = GENERATE(true, false);
    alpacacore::test::Latch poll_held;
    alpacacore::test::Latch command_held;
    std::atomic<int> reads{0};
    Rig rig;
    std::future<void> command;
    std::future<void> disconnect;
    const alpacacore::test::ReleaseLatchOnExit release_poll{poll_held};
    const alpacacore::test::ReleaseLatchOnExit release_command{command_held};
    REQUIRE(rig.connect());

    // The poll at its cycle's first clock read: off the wire, with no lock held. The Disconnect joins it.
    const auto test_thread = std::this_thread::get_id();
    rig.clock.set_before_now([&] {
        if (std::this_thread::get_id() != test_thread) poll_held.block();
    });
    rig.clock.advance(kPeriod);
    REQUIRE(poll_held.wait_entered());
    // The command at the second clock read of its connection check (the frame's age), with no lock held.
    rig.clock.set_before_now([&] {
        if (std::this_thread::get_id() != test_thread && reads.fetch_add(1) == 1) command_held.block();
    });
    command = std::async(std::launch::async, [&] { open ? rig.driver->open_cover() : rig.driver->close_cover(); });
    REQUIRE(command_held.wait_entered());
    disconnect = std::async(std::launch::async, [&] { rig.driver->set_connected(false); });
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver->get_connected(); }, kBound));

    command_held.release();
    CHECK(alpacacore::test::error_code_of([&] { command.get(); }) == AlpacaError::NotConnected);
    CHECK(rig.alto.moves_to(open ? 100 : 0) == 0);
    poll_held.release();
    disconnect.get();
    rig.clock.set_before_now(nullptr);
}

// An ALTO without its 12 V supply answers every MOT1 get with {"ERROR":"12V_PowerSupply_Error"}. Connect said only
// "did not answer the first status poll", which reads as a dead link (fork rig, 2026-12-12, #3601).
// Falsified by: primalucelab_unit.h UnitHolder::open() refusing without the last failed poll's reason.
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
// Falsified by: primalucelab_unit.h UnitHolder::probe() not recording a silent poll's reason for open().
TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - Connect to an ALTO that never answers the status poll says so",
          "[primalucelab][covercalibrator][fake]") {
    FakePrimaLuceAlto alto;
    alto.ignore("\"MOT1\"");
    auto driver = pll::create_primalucelab_alto(0, alto.slave_path());
    const auto why =
        alpacacore::test::alpaca_error_message([&] { driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK(contains(why, "first status poll failed"));
    CHECK(contains(why, "did not answer"));
    CHECK(contains(why, "MOT1"));
    CHECK_FALSE(driver->get_connected());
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
