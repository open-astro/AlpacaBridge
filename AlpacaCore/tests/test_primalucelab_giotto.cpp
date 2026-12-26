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

// PrimaLuceLab GIOTTO flat field panel. The sweep entry (contract_sweep.h) covers the NotConnected and unsupported
// Action/Command codes (cases 3 and 4), test_primalucelab_units.cpp the cases it shares with the ALTO;
// this file carries its own, over FakePrimaLuceGiotto on a FakeTaskClock.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/primalucelab/primalucelab_giotto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_giotto_link.h>
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <thread>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_primalucelab_giotto.h"
#include "fake_task_clock.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::CalibratorState;
using alpacacore::CoverState;
using alpacacore::test::FakePrimaLuceGiotto;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
namespace pll = alpacacore::vendor::primalucelab;

constexpr auto kPeriod = std::chrono::milliseconds(500);
constexpr auto kBound = std::chrono::milliseconds(5000);
// A silent poll waits out its reply timeouts (a first try and a retry) before it fails.
constexpr auto kSilentBound = std::chrono::milliseconds(10000);

// A fake GIOTTO and a driver on a fake clock, connected and with its poll parked.
struct Rig {
    Rig() { driver = pll::create_primalucelab_giotto(0, giotto.slave_path(), clock); }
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
    FakePrimaLuceGiotto giotto;
    std::unique_ptr<alpacacore::CoverCalibratorDriver> driver;
};

pll::PrimaLuceConnectionConfig port_config(const std::string& port) {
    pll::PrimaLuceConnectionConfig cfg;
    cfg.serial_port = port;
    return cfg;
}

bool contains(const std::string& s, const std::string& needle) { return s.find(needle) != std::string::npos; }

// The position of the first request containing @p needle, or the request count when none does.
std::size_t first_request(const FakePrimaLuceGiotto& giotto, const std::string& needle) {
    const auto requests = giotto.requests();
    for (std::size_t i = 0; i < requests.size(); ++i) {
        if (contains(requests[i], needle)) return i;
    }
    return requests.size();
}

}  // namespace

// Falsified by: primalucelab_giotto_link.cpp status() reading LIGHT as on for a value other than 1, level_of()
// taking a level outside 0..65535, or LIGHT and BRIGHTNESS not read in one request.
TEST_CASE("PrimaLuceLab GIOTTO link - status reads LIGHT and BRIGHTNESS and refuses a level out of range",
          "[primalucelab][covercalibrator][unit]") {
    FakePrimaLuceGiotto giotto;
    pll::GiottoLink link;
    require_alpaca_error([&] { (void)link.status(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)link.set_light(true); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)link.set_brightness(1); }, AlpacaError::NotConnected);
    const auto info = link.connect(port_config(giotto.slave_path()));
    CHECK(info.max_brightness == 114);  // the rig's GIOTTO 150

    giotto.set_panel(true, 100);
    giotto.clear_requests();
    auto s = link.status();
    CHECK(s.light);
    CHECK(s.brightness == 100);
    CHECK(giotto.count("{\"LIGHT\":\"\",\"BRIGHTNESS\":\"\"}") == 1);  // one request, as the rig answers it
    giotto.set_panel(false, 120);
    s = link.status();
    CHECK_FALSE(s.light);
    CHECK(s.brightness == 120);  // the level the panel keeps while dark

    CHECK(link.set_brightness(42) == pll::PrimaLuceAck::Accepted);
    CHECK(giotto.sets("BRIGHTNESS", 42) == 1);
    CHECK(link.set_light(true) == pll::PrimaLuceAck::Accepted);
    CHECK(giotto.sets("LIGHT", 1) == 1);
    CHECK(link.set_light(false) == pll::PrimaLuceAck::Accepted);
    CHECK(giotto.sets("LIGHT", 0) == 1);

    giotto.override_value("LIGHT", "2");
    CHECK_FALSE(link.status().light);  // only 1 is on
    giotto.override_value("BRIGHTNESS", "70000");
    require_alpaca_error([&] { (void)link.status(); }, AlpacaError::DriverException);
    link.disconnect();
}

// Falsified by: primalucelab_giotto_driver.cpp cover members answering before the connection check, or with another
// code than MethodNotImplemented once connected.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - The cover is not present",
          "[primalucelab][covercalibrator][unit]") {
    auto driver = pll::create_primalucelab_giotto(0, "/dev/ttyUSB0");
    require_alpaca_error([&]() { (void)driver->get_cover_state(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_cover_moving(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->open_cover(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->close_cover(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->halt_cover(); }, AlpacaError::NotConnected);

    Rig rig;
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_cover_state() == CoverState::NotPresent);
    CHECK_FALSE(rig.driver->get_cover_moving());
    require_alpaca_error([&]() { rig.driver->open_cover(); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { rig.driver->close_cover(); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { rig.driver->halt_cover(); }, AlpacaError::MethodNotImplemented);
    CHECK(rig.giotto.count("\"set\"") == 0);
}

// Falsified by: primalucelab_giotto_driver.cpp calibrator_on() checking the connection before a negative level, or
// a calibrator getter answering while disconnected.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - Calibrator members while disconnected",
          "[primalucelab][covercalibrator][unit]") {
    auto driver = pll::create_primalucelab_giotto(0, "/dev/ttyUSB0");
    require_alpaca_error([&]() { (void)driver->get_max_brightness(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_brightness(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_calibrator_state(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_calibrator_changing(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->calibrator_on(1); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->calibrator_off(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_brightness(1); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->calibrator_on(-1); }, AlpacaError::InvalidValue);  // range first
}

// Falsified by: primalucelab_giotto_driver.cpp calibrator_on() sending LIGHT before BRIGHTNESS, not writing the lit
// frame (state_.write) after the commands, or not marking it fading.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - CalibratorOn sets the level, then lights the panel",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
    CHECK(rig.driver->get_brightness() == 0);
    CHECK_FALSE(rig.driver->get_calibrator_changing());

    rig.driver->calibrator_on(100);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::NotReady);  // at once, before a poll: the fade
    CHECK(rig.driver->get_calibrator_changing());
    CHECK(rig.driver->get_brightness() == 100);  // the new level, as the panel reports it during the fade
    CHECK(rig.giotto.light());
    CHECK(rig.giotto.brightness() == 100);
    CHECK(first_request(rig.giotto, "\"BRIGHTNESS\":100") < first_request(rig.giotto, "\"LIGHT\":1"));

    rig.tick();  // the poll reads LIGHT_STATUS "fading"
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::NotReady);
    rig.tick();  // and then "lighting"
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK_FALSE(rig.driver->get_calibrator_changing());
    CHECK(rig.driver->get_brightness() == 100);

    rig.driver->set_brightness(10);  // the base's setter is CalibratorOn: a level change fades too
    CHECK(rig.giotto.brightness() == 10);
    CHECK(rig.driver->get_brightness() == 10);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::NotReady);
    rig.tick(2);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
}

// Falsified by: primalucelab_giotto_driver.cpp get_brightness() reporting the dark panel's kept level instead of 0,
// or calibrator_off() not writing the dark frame.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - CalibratorOff darkens the panel and Brightness reads 0",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->calibrator_on(110);
    rig.driver->calibrator_off();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
    CHECK(rig.driver->get_brightness() == 0);
    CHECK_FALSE(rig.giotto.light());
    CHECK(rig.giotto.sets("LIGHT", 0) == 1);
    CHECK(rig.giotto.brightness() == 110);  // the panel keeps its level; the driver sends no BRIGHTNESS 0
    rig.tick();
    CHECK(rig.driver->get_brightness() == 0);
}

// Falsified by: primalucelab_giotto_driver.cpp calibrator_on() treating a level of 0 as off (sending LIGHT 0).
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - CalibratorOn(0) is on at zero, Ready",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->calibrator_on(0);
    rig.tick(2);  // past the fade
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(rig.driver->get_brightness() == 0);
    CHECK(rig.giotto.light());
    CHECK(rig.giotto.sets("LIGHT", 1) == 1);
}

// Falsified by: primalucelab_giotto_driver.cpp calibrator_on() not refusing a level above max_brightness_, or
// sending it before the check.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A level above MaxBrightness is InvalidValue",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    const int max = rig.driver->get_max_brightness();
    require_alpaca_error([&]() { rig.driver->calibrator_on(max + 1); }, AlpacaError::InvalidValue);
    require_alpaca_error([&]() { rig.driver->calibrator_on(-1); }, AlpacaError::InvalidValue);
    CHECK(rig.giotto.count("\"set\"") == 0);
    rig.driver->calibrator_on(max);
    CHECK(rig.driver->get_brightness() == max);
}

// Falsified by: primalucelab_giotto_driver.cpp calibrator_on() or calibrator_off() ignoring a Refused answer, or
// writing the frame before the commands.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A refused command throws and keeps the state",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.giotto.refuse("\"BRIGHTNESS\":50");
    require_alpaca_error([&]() { rig.driver->calibrator_on(50); }, AlpacaError::DriverException);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
    CHECK(rig.giotto.sets("LIGHT", 1) == 0);  // nothing lit after the refused level

    rig.giotto.refuse("\"LIGHT\":1");
    require_alpaca_error([&]() { rig.driver->calibrator_on(60); }, AlpacaError::DriverException);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);

    rig.giotto.set_panel(true, 80);
    rig.tick();
    REQUIRE(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    rig.giotto.set_text_errors(false);  // the {"ERROR":...} shape is a refusal too
    rig.giotto.refuse("\"LIGHT\":0");
    require_alpaca_error([&]() { rig.driver->calibrator_off(); }, AlpacaError::DriverException);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(rig.driver->get_brightness() == 80);
}

// Issue #3922: a failed write read as an unanswered command, so the call returned.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A command that was never written throws and keeps the state",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    rig.giotto.set_panel(true, 80);
    REQUIRE(rig.connect());
    const std::string lost = GENERATE("\"BRIGHTNESS\":50", "\"LIGHT\":1", "\"LIGHT\":0");
    CAPTURE(lost);
    const alpacacore::test::RefusedWrite refused(lost);
    const bool off = lost == "\"LIGHT\":0";
    require_alpaca_error([&] { off ? rig.driver->calibrator_off() : rig.driver->calibrator_on(50); },
                         AlpacaError::DriverException);
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
}

// Falsified by: primalucelab_giotto_driver.cpp calibrator_on() refusing a Silent answer to the LIGHT set.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - An unanswered LIGHT set still lights the panel",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    rig.giotto.set_light_replies(false);
    REQUIRE(rig.connect());
    rig.driver->calibrator_on(90);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::NotReady);
    rig.tick(2);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);  // the poll reads the lit panel
    CHECK(rig.driver->get_brightness() == 90);
    rig.driver->calibrator_off();
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
}

// #3922: Falsified by: primalucelab_giotto_driver.cpp check_unanswered() not keeping a failure when the panel does not
// show the unanswered command, which then ends Off, or Ready at the old level, with no error.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A CalibratorOn that never reached the panel ends in Error",
          "[primalucelab][covercalibrator][fake]") {
    const bool light_lost = GENERATE(true, false);  // the LIGHT set is lost, or the BRIGHTNESS set
    CAPTURE(light_lost);
    Rig rig;
    if (!light_lost) rig.giotto.set_panel(true, 30);
    REQUIRE(rig.connect());
    rig.giotto.ignore(light_lost ? "\"LIGHT\":1" : "\"BRIGHTNESS\":90", 1);
    rig.driver->calibrator_on(90);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::NotReady);
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Error);
    CHECK(alpacacore::test::alpaca_error_message([&] { (void)rig.driver->get_calibrator_changing(); },
                                                 AlpacaError::DriverException) ==
          std::string("PrimaLuceLab GIOTTO calibrator command failed: the panel did not answer CalibratorOn 90 and ") +
              (light_lost ? "is off" : "is lit at 30"));
    CHECK(rig.driver->get_brightness() == (light_lost ? 0 : 30));  // what the panel holds
    rig.tick(3);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Error);  // kept

    rig.driver->calibrator_on(90);  // a new command clears it
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::NotReady);
    CHECK(rig.driver->get_calibrator_changing());
    rig.tick(3);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(rig.driver->get_brightness() == 90);
}

// #3922: Falsified by: primalucelab_giotto_driver.cpp calibrator_off() not noting an unanswered LIGHT 0, so a panel
// still lit reads Ready with no error; or teardown_locked() keeping the failure for the next connection.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A CalibratorOff that never reached the panel ends in Error",
          "[primalucelab][covercalibrator][fake]") {
    const bool reconnect = GENERATE(false, true);  // what clears the failure
    Rig rig;
    rig.giotto.set_panel(true, 60);
    REQUIRE(rig.connect());
    rig.giotto.ignore("\"LIGHT\":0", 1);
    rig.driver->calibrator_off();
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Error);
    CHECK(alpacacore::test::alpaca_error_message([&] { (void)rig.driver->get_calibrator_changing(); },
                                                 AlpacaError::DriverException) ==
          "PrimaLuceLab GIOTTO calibrator command failed: the panel did not answer CalibratorOff and is lit at 60");
    CHECK(rig.driver->get_brightness() == 60);
    if (reconnect) {
        rig.driver->set_connected(false);
        REQUIRE(rig.connect());
        CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    } else {
        rig.driver->calibrator_off();
        rig.tick();
        CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
    }
    CHECK_FALSE(rig.driver->get_calibrator_changing());
}

// #3922: Falsified by: primalucelab_giotto_driver.cpp check_unanswered() keeping the unanswered command once a poll has
// seen it on the panel, so a later outside change reads Error.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - An outside change after an unanswered command is no Error",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    rig.giotto.set_light_replies(false);
    REQUIRE(rig.connect());
    rig.driver->calibrator_on(90);
    rig.tick(2);
    REQUIRE(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    rig.giotto.set_panel(true, 33);  // the Wi-Fi Virtual HandPad
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(rig.driver->get_brightness() == 33);
}

// #3922: Falsified by: primalucelab_giotto_driver.cpp calibrator_on() serving an unanswered command as Ready before a
// poll has seen it, on a unit that reports no fade.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - An unanswered CalibratorOn is not Ready before a poll sees it",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    rig.giotto.refuse("\"LIGHT_STATUS\"", "unknown key");
    rig.giotto.set_light_replies(false);
    REQUIRE(rig.connect());
    rig.driver->calibrator_on(90);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::NotReady);
    CHECK(rig.driver->get_calibrator_changing());
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK_FALSE(rig.driver->get_calibrator_changing());
}

// The poll reads the panel, then the client's command goes out unanswered, then the poll ends: its reading is older
// than the command and says nothing about it.
// #3922: Falsified by: primalucelab_giotto_driver.cpp check_unanswered() judging a command by a poll asked before it.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A poll older than an unanswered command does not fail it",
          "[primalucelab][covercalibrator][fake]") {
    alpacacore::test::Latch poll_held;
    std::atomic<int> before{0};
    Rig rig;
    const alpacacore::test::ReleaseLatchOnExit release_poll{poll_held};
    rig.giotto.set_light_replies(false);
    REQUIRE(rig.connect());
    before.store(rig.giotto.count("\"LIGHT_STATUS\""));
    rig.giotto.set_panel(true, 30, true);  // an outside fade: the poll reads the clock once it is off the wire
    const auto test_thread = std::this_thread::get_id();
    rig.clock.set_before_now([&] {
        if (std::this_thread::get_id() != test_thread && rig.giotto.count("\"LIGHT_STATUS\"") > before.load()) {
            poll_held.block();
        }
    });
    rig.clock.advance(kPeriod);
    REQUIRE(poll_held.wait_entered());
    rig.clock.advance(std::chrono::milliseconds(1));
    rig.driver->calibrator_on(90);  // the panel takes it and does not answer
    REQUIRE(rig.giotto.brightness() == 90);
    poll_held.release();
    rig.tick(3);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(rig.driver->get_brightness() == 90);
    rig.clock.set_before_now(nullptr);
}

// Falsified by: primalucelab_giotto_driver.cpp serving a commanded state instead of the polled frame.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A change made outside the driver shows at the next poll",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.giotto.set_panel(true, 33);  // the Wi-Fi Virtual HandPad
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(rig.driver->get_brightness() == 33);
    rig.giotto.set_panel(false, 33);
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
}

// Falsified by: primalucelab_giotto_driver.cpp probe() restarting fading_since on every poll of one fade, or in_fade()
// ignoring kFadeLimit.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A fade that does not end is served Ready after 5 s",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.giotto.set_fade_reads(-1);  // the panel reads "fading" from here on
    rig.driver->calibrator_on(50);
    rig.tick(9);  // 4.5 s
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::NotReady);
    CHECK(rig.driver->get_calibrator_changing());
    rig.tick();  // 5 s
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK_FALSE(rig.driver->get_calibrator_changing());
    CHECK(rig.driver->get_brightness() == 50);
}

// Falsified by: primalucelab_giotto_driver.cpp probe() not stamping fading_since for a fade it reads first.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - An outside fade is NotReady; CalibratorOff ends a fade at once",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.tick(12);  // past kFadeLimit from the fake clock's start, so an unstamped fade would read as over
    rig.giotto.set_panel(true, 40, true);  // the Wi-Fi Virtual HandPad, fading to 40
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::NotReady);
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);

    rig.giotto.set_fade_reads(-1);
    rig.driver->calibrator_on(70);
    REQUIRE(rig.driver->get_calibrator_state() == CalibratorState::NotReady);
    rig.driver->calibrator_off();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);  // the rig's GIOTTO goes dark at once
    CHECK_FALSE(rig.driver->get_calibrator_changing());
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
}

// Falsified by: primalucelab_giotto_driver.cpp poll_frame() not stamping fading_since when no frame is held yet (the
// fade the Connect's first frame reads would be over before it was seen, so CalibratorState reads Ready).
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A panel that fades at Connect is NotReady until the fade ends",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    rig.clock.advance(std::chrono::seconds(6));  // past kFadeLimit from the fake clock's start
    rig.giotto.set_panel(true, 40, true);
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::NotReady);
    CHECK(rig.driver->get_calibrator_changing());
    CHECK(rig.driver->get_brightness() == 40);
    rig.tick();
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
}

// Falsified by: primalucelab_giotto_link.cpp read_fading() faulting a unit that refuses LIGHT_STATUS at its first
// frame, or asking it again; primalucelab_giotto_driver.cpp calibrator_on() marking a fade the unit cannot report.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A unit without LIGHT_STATUS is Ready at once",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    rig.giotto.refuse("\"LIGHT_STATUS\"");
    REQUIRE(rig.connect());
    CHECK(rig.giotto.count("\"LIGHT_STATUS\"") == 1);  // the first frame asked once
    rig.driver->calibrator_on(30);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);  // as INDI serves it
    CHECK_FALSE(rig.driver->get_calibrator_changing());
    rig.tick(2);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Ready);
    CHECK(rig.driver->get_brightness() == 30);
    CHECK(rig.giotto.count("\"LIGHT_STATUS\"") == 1);  // and never again
}

// Falsified by: primalucelab_giotto_link.cpp read_fading() taking a LIGHT_STATUS that stops answering, or one that is
// no text, as "not fading" once the unit reported it.
TEST_CASE("PrimaLuceLab GIOTTO link - LIGHT_STATUS reads the fade; one that stops answering faults the frame",
          "[primalucelab][covercalibrator][unit]") {
    {
        FakePrimaLuceGiotto giotto;
        pll::GiottoLink link;
        (void)link.connect(port_config(giotto.slave_path()));
        CHECK_FALSE(link.reports_fading());  // no frame read yet
        CHECK_FALSE(link.status().fading);
        CHECK(link.reports_fading());
        REQUIRE(link.set_light(true) == pll::PrimaLuceAck::Accepted);
        CHECK(link.status().fading);
        CHECK_FALSE(link.status().fading);  // one read of it, as the fake's default
        giotto.refuse("\"LIGHT_STATUS\"");
        require_alpaca_error([&] { (void)link.status(); }, AlpacaError::DriverException);
        link.disconnect();
    }
    {
        FakePrimaLuceGiotto giotto;
        giotto.override_value("LIGHT_STATUS", "{}");  // no text at the first frame: not reported
        pll::GiottoLink link;
        (void)link.connect(port_config(giotto.slave_path()));
        CHECK_FALSE(link.status().fading);
        CHECK_FALSE(link.reports_fading());
        link.disconnect();
    }
}

// Falsified by: primalucelab_giotto_link.cpp read_fading() latching "not reported" on a first LIGHT_STATUS get that
// is only unanswered (primalucelab_transport.cpp exchange_locked() not throwing NoReply on silence).
TEST_CASE("PrimaLuceLab GIOTTO link - an unanswered first LIGHT_STATUS is asked again, not taken as not reported",
          "[primalucelab][covercalibrator][unit]") {
    FakePrimaLuceGiotto giotto;
    pll::GiottoLink link;
    (void)link.connect(port_config(giotto.slave_path()));
    giotto.ignore("\"LIGHT_STATUS\"");
    const auto first = link.status();  // LIGHT and BRIGHTNESS answer; LIGHT_STATUS does not
    CHECK_FALSE(first.fading);
    CHECK_FALSE(link.reports_fading());
    const auto asked = giotto.count("\"LIGHT_STATUS\"");
    CHECK(asked >= 1);
    giotto.clear_ignored();
    REQUIRE(link.set_light(true) == pll::PrimaLuceAck::Accepted);
    CHECK(link.status().fading);  // asked again, and the fade is read
    CHECK(link.reports_fading());
    CHECK(giotto.count("\"LIGHT_STATUS\"") > asked);
    link.disconnect();
}

// Falsified by: primalucelab_giotto_link.cpp read_fading() asking a LIGHT_STATUS that never answers on every frame
// (no kLightStatusSilentFrames bound), or latching before the third silent frame.
TEST_CASE("PrimaLuceLab GIOTTO link - a LIGHT_STATUS that never answers is given up after three frames",
          "[primalucelab][covercalibrator][unit]") {
    FakePrimaLuceGiotto giotto;
    pll::GiottoLink link;
    (void)link.connect(port_config(giotto.slave_path()));
    giotto.ignore("\"LIGHT_STATUS\"");
    CHECK_FALSE(link.status().fading);
    CHECK_FALSE(link.status().fading);
    const auto after_two = giotto.count("\"LIGHT_STATUS\"");
    CHECK_FALSE(link.status().fading);  // the third silent frame gives up
    const auto after_three = giotto.count("\"LIGHT_STATUS\"");
    CHECK(after_three > after_two);  // the third frame still asked
    CHECK_FALSE(link.reports_fading());
    giotto.clear_ignored();
    REQUIRE(link.set_light(true) == pll::PrimaLuceAck::Accepted);
    CHECK_FALSE(link.status().fading);  // not asked again, so no fade is read
    CHECK(giotto.count("\"LIGHT_STATUS\"") == after_three);
    CHECK_FALSE(link.reports_fading());
    link.disconnect();
}

// Falsified by: primalucelab_giotto_link.cpp read_max_brightness() taking a refused, missing or zero
// MAX_BRIGHTNESS.
TEST_CASE("PrimaLuceLab GIOTTO link - a unit with no usable MAX_BRIGHTNESS refuses the connect",
          "[primalucelab][covercalibrator][fake]") {
    pll::GiottoLink link;
    {
        FakePrimaLuceGiotto giotto;
        giotto.refuse("\"MAX_BRIGHTNESS\"");
        const auto why = alpacacore::test::alpaca_error_message(
            [&] { (void)link.connect(port_config(giotto.slave_path())); }, AlpacaError::NotConnected);
        CHECK(contains(why, "did not report its MAX_BRIGHTNESS"));
    }
    {
        FakePrimaLuceGiotto giotto;
        giotto.set_max_brightness(0);
        const auto why = alpacacore::test::alpaca_error_message(
            [&] { (void)link.connect(port_config(giotto.slave_path())); }, AlpacaError::NotConnected);
        CHECK(contains(why, "no usable MAX_BRIGHTNESS"));
    }
    {
        FakePrimaLuceGiotto giotto;
        giotto.override_value("MAX_BRIGHTNESS", "\"bright\"");
        const auto why = alpacacore::test::alpaca_error_message(
            [&] { (void)link.connect(port_config(giotto.slave_path())); }, AlpacaError::NotConnected);
        CHECK(contains(why, "no usable MAX_BRIGHTNESS"));
    }
    CHECK(link.link_fault().empty());
}

// Falsified by: primalucelab_giotto_driver.cpp set_connected(false) sending LIGHT 0 (INDI's Disconnect does).
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A Disconnect leaves the light as it is",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->calibrator_on(112);
    rig.driver->set_connected(false);
    CHECK(rig.giotto.light());
    CHECK(rig.giotto.sets("LIGHT", 0) == 0);
}

// The command passed its connection check before the Disconnect and takes the command lock after it. The held poll
// keeps the port open meanwhile, so the panel still answers the command.
// #3922: Falsified by: primalucelab_giotto_driver.cpp calibrator_on() or calibrator_off() without the connection check
// under command_mutex_ (the command changes the light of a unit its client has disconnected, and its exchange keeps the
// port from an immediate Connect).
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A command a Disconnect overtakes is refused",
          "[primalucelab][covercalibrator][fake]") {
    const bool on = GENERATE(true, false);
    CAPTURE(on);
    const alpacacore::test::CaseLog log("PrimaLuceLab");
    alpacacore::test::Latch poll_held;
    alpacacore::test::Latch command_held;
    std::atomic<int> reads{0};
    Rig rig;
    std::future<void> command;
    std::future<void> disconnect;
    const alpacacore::test::ReleaseLatchOnExit release_poll{poll_held};
    const alpacacore::test::ReleaseLatchOnExit release_command{command_held};
    rig.giotto.set_panel(!on, 80);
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
    command =
        std::async(std::launch::async, [&] { on ? rig.driver->calibrator_on(60) : rig.driver->calibrator_off(); });
    REQUIRE(command_held.wait_entered());
    disconnect = std::async(std::launch::async, [&] { rig.driver->set_connected(false); });
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver->get_connected(); }, kBound));

    command_held.release();
    CHECK(alpacacore::test::error_code_of([&] { command.get(); }) == AlpacaError::NotConnected);
    CHECK(rig.giotto.light() != on);  // nothing went to the panel
    poll_held.release();
    disconnect.get();
    CHECK(log.count("GIOTTO light") == 0);
    CHECK(log.count("GIOTTO disconnected") == 1);
    require_alpaca_error([&] { (void)rig.driver->get_calibrator_state(); }, AlpacaError::NotConnected);
    rig.clock.set_before_now(nullptr);
}
