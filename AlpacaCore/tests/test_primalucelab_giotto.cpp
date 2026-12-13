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
// Action/Command codes (cases 3 and 4); this file carries cases 1, 2 and 5-8 over FakePrimaLuceGiotto on a
// FakeTaskClock.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/vendor/primalucelab/primalucelab_alto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_alto_link.h>
#include <alpacacore/vendor/primalucelab/primalucelab_giotto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_giotto_link.h>
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_primalucelab_alto.h"
#include "fake_primalucelab_giotto.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::CalibratorState;
using alpacacore::CoverState;
using alpacacore::test::FakePrimaLuceAlto;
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

// Falsified by: primalucelab_giotto_driver.cpp get_name() not falling back to "PrimaLuceLab GIOTTO" before a MODNAME.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - Defaults", "[primalucelab][covercalibrator][unit]") {
    auto driver = pll::create_primalucelab_giotto(0, "/dev/ttyUSB0");
    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::CoverCalibrator);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "PrimaLuceLab GIOTTO");  // no MODNAME reply has named the model yet
    CHECK(driver->get_connecting() == false);
    CHECK(driver->get_device_firmware() == std::nullopt);
    CHECK(driver->get_link_fault().empty());
}

// Falsified by: primalucelab_giotto_driver.cpp fallback_unique_id() returning the ALTO's prefix.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - Device metadata", "[primalucelab][covercalibrator][unit]") {
    auto driver = pll::create_primalucelab_giotto(3, "/dev/ttyUSB0");
    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "PrimaLuceLab GIOTTO flat field panel over USB serial");
    CHECK(driver->get_driver_info() == "AlpacaCore PrimaLuceLab GIOTTO CoverCalibrator Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 2);
    CHECK(driver->get_unique_id() == "PRIMALUCELAB_GIOTTO_3");
}

// Falsified by: primalucelab_giotto_link.cpp primalucelab_is_giotto() taking an ALTO or focuser MODNAME, or
// refusing a spelling of GIOTTO.
TEST_CASE("PrimaLuceLab GIOTTO - MODNAME names a GIOTTO in each spelling", "[primalucelab][covercalibrator][unit]") {
    CHECK(pll::primalucelab_is_giotto("GIOTTO"));  // the rig's unit behind the ALTO-1
    CHECK(pll::primalucelab_is_giotto("Giotto"));
    CHECK(pll::primalucelab_is_giotto("GIOTTO-240"));
    CHECK(pll::primalucelab_is_giotto("giotto 300"));
    CHECK_FALSE(pll::primalucelab_is_giotto("ALTO1"));
    CHECK_FALSE(pll::primalucelab_is_giotto("ESATTO2"));
    CHECK_FALSE(pll::primalucelab_is_giotto(""));
    CHECK_FALSE(pll::primalucelab_is_alto("GIOTTO"));  // and the ALTO driver refuses a GIOTTO
}

// Falsified by: primalucelab_giotto_driver.cpp set_connected() not storing info.max_brightness, or the link
// writing to the unit at connect.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - Device specifics once connected",
          "[primalucelab][covercalibrator][unit]") {
    Rig rig;
    rig.giotto.set_max_brightness(4095);
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_name() == "PrimaLuceLab GIOTTO");  // the MODNAME reply, branded
    REQUIRE(rig.driver->get_device_firmware().has_value());
    CHECK(*rig.driver->get_device_firmware() == "1.03.09");
    const auto description = rig.driver->get_description();
    CHECK(contains(description, " on " + rig.giotto.slave_path()));
    CHECK(contains(description, ", SN GIOTTO15000042"));
    CHECK(rig.driver->get_max_brightness() == 4095);
    CHECK(rig.giotto.count("\"set\"") == 0);  // nothing is written to the unit at connect

    rig.driver->set_connected(false);
    CHECK(rig.driver->get_device_firmware() == std::nullopt);
    CHECK(rig.driver->get_name() == "PrimaLuceLab GIOTTO");  // the model stays known after a disconnect
}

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

// Falsified by: primalucelab_giotto_driver.cpp action/command members answering anything but the base's
// not-implemented codes.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - Unsupported members", "[primalucelab][covercalibrator][unit]") {
    auto driver = pll::create_primalucelab_giotto(0, "/dev/ttyUSB0");
    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&]() { driver->action("test", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("test", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("test", false); }, AlpacaError::MethodNotImplemented);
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

// Falsified by: primalucelab_giotto_driver.cpp get_calibrator_state() throwing DriverException on a faulted frame
// instead of Unknown.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A silent GIOTTO faults, then recovers",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.giotto.set_silent(true);
    rig.tick(3, kSilentBound);
    CHECK(rig.driver->get_connected());  // a young fault keeps Connected
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Unknown);
    CHECK_FALSE(rig.driver->get_calibrator_changing());  // a faulted frame is no fade
    require_alpaca_error([&]() { (void)rig.driver->get_brightness(); }, AlpacaError::DriverException);
    require_alpaca_error([&]() { rig.driver->calibrator_on(1); }, AlpacaError::DriverException);
    CHECK_FALSE(rig.driver->get_link_fault().empty());
    CHECK(rig.driver->get_cover_state() == CoverState::NotPresent);  // static: still answers

    rig.giotto.set_silent(false);
    rig.tick(1, kSilentBound);
    CHECK(rig.driver->get_calibrator_state() == CalibratorState::Off);
}

// Falsified by: primalucelab_giotto_driver.cpp probe() not losing the link on a port gone.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - An unplugged GIOTTO loses the link",
          "[primalucelab][covercalibrator][link-lost]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.giotto.unplug();
    rig.clock.advance(kPeriod);
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    CHECK_FALSE(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_link_fault().empty());
    require_alpaca_error([&]() { (void)rig.driver->get_calibrator_state(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { rig.driver->calibrator_off(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)rig.driver->get_cover_state(); }, AlpacaError::NotConnected);
    rig.driver->set_connected(false);  // the teardown over a lost link does not throw
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());  // decision 0009 rule 5
}

// Falsified by: primalucelab_giotto_driver.cpp probe() and the PolledState on_lost callback not calling
// link_lost_at_.note(), or a Connect not consuming the stamp.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A lost link stamps its loss time once; a Connect consumes it",
          "[primalucelab][covercalibrator][fake][link-lost]") {
    using namespace std::chrono_literals;
    {
        Rig rig;  // a port gone: the probe stamps the loss
        REQUIRE(rig.connect());
        CHECK_FALSE(pll::consume_primalucelab_giotto_link_lost_at_for_testing(*rig.driver).has_value());
        rig.giotto.unplug();
        rig.clock.advance(kPeriod);
        const auto lost_at = rig.clock.now();
        REQUIRE(rig.clock.wait_for_woken_settled(kBound));
        REQUIRE_FALSE(rig.driver->get_connected());
        rig.clock.advance(5s);  // a later read keeps the first detection's time
        CHECK(pll::consume_primalucelab_giotto_link_lost_at_for_testing(*rig.driver) == lost_at);
        CHECK_FALSE(pll::consume_primalucelab_giotto_link_lost_at_for_testing(*rig.driver).has_value());
    }
    {
        Rig rig;  // a silent unit past the staleness bound: the on_lost callback stamps it, a Connect consumes it
        const auto lose = [&] {
            rig.giotto.set_silent(true);
            rig.tick(3, kSilentBound);
            rig.clock.advance(31s);
            const auto lost_at = rig.clock.now();
            REQUIRE(rig.clock.wait_for_woken_settled(kSilentBound));
            REQUIRE_FALSE(rig.driver->get_connected());
            rig.giotto.set_silent(false);
            return lost_at;
        };
        REQUIRE(rig.connect());
        lose();
        REQUIRE(rig.connect());
        CHECK_FALSE(pll::consume_primalucelab_giotto_link_lost_at_for_testing(*rig.driver).has_value());

        const auto lost_at = lose();
        CHECK(pll::consume_primalucelab_giotto_link_lost_at_for_testing(*rig.driver) == lost_at);
    }
}

// Falsified by: primalucelab_giotto_link.cpp connect() taking a unit whose MODNAME is not a GIOTTO.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A port with no GIOTTO refuses the connect",
          "[primalucelab][covercalibrator][fake]") {
    auto absent = pll::create_primalucelab_giotto(0, "/dev/alpacacore-primalucelab-giotto-absent");
    require_alpaca_error([&]() { absent->set_connected(true); }, AlpacaError::NotConnected);
    CHECK_FALSE(absent->get_connected());

    FakePrimaLuceGiotto alto;
    alto.set_modname("ALTO1");
    auto driver = pll::create_primalucelab_giotto(0, alto.slave_path());
    const auto why =
        alpacacore::test::alpaca_error_message([&] { driver->set_connected(true); }, AlpacaError::NotConnected);
    CHECK(contains(why, "ALTO1"));
    CHECK(contains(why, "GIOTTO only"));
    CHECK_FALSE(driver->get_connected());
    CHECK(alto.count("\"set\"") == 0);
}

// Falsified by: primalucelab_giotto_link.cpp connect() opening an empty port path, or taking a unit that refused
// every MODNAME get as a GIOTTO.
TEST_CASE("PrimaLuceLab GIOTTO link - connect refuses an empty port and a unit that never names itself",
          "[primalucelab][covercalibrator][fake]") {
    pll::GiottoLink link;
    const auto empty =
        alpacacore::test::alpaca_error_message([&] { (void)link.connect(port_config("")); }, AlpacaError::NotConnected);
    CHECK(contains(empty, "no serial port"));

    FakePrimaLuceGiotto giotto;
    giotto.refuse("\"MODNAME\"");
    const auto why = alpacacore::test::alpaca_error_message(
        [&] { (void)link.connect(port_config(giotto.slave_path())); }, AlpacaError::NotConnected);
    CHECK(contains(why, "No PrimaLuceLab GIOTTO answered"));
    CHECK(giotto.count("\"MODNAME\"") == 3);  // every handshake attempt was sent
    CHECK(link.link_fault().empty());         // nothing was held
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

// Falsified by: primalucelab_giotto_driver.cpp set_connected(true) taking Connected when PolledState::start()
// published no frame (the first status poll read no usable LIGHT).
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A first status with no usable state refuses the connect",
          "[primalucelab][covercalibrator][fake]") {
    FakePrimaLuceGiotto giotto;
    giotto.override_value("LIGHT", "\"on\"");
    auto driver = pll::create_primalucelab_giotto(0, giotto.slave_path());
    const auto why =
        alpacacore::test::alpaca_error_message([&] { driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK(contains(why, "first status poll"));
    CHECK_FALSE(driver->get_connected());
    CHECK(giotto.count("\"set\"") == 0);
}

// Falsified by: primalucelab_giotto_link.cpp connect() refusing a unit that does not answer SN or SWVERS.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A unit that answers no SN or firmware still connects",
          "[primalucelab][covercalibrator][fake]") {
    Rig rig;
    rig.giotto.refuse("\"SN\"");
    rig.giotto.refuse("\"SWVERS\"");
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_device_firmware() == std::nullopt);
    CHECK_FALSE(contains(rig.driver->get_description(), "SN"));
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

// Falsified by: primalucelab_giotto_driver.cpp create_primalucelab_giotto_deferred() accepting an empty resolver, or
// resolving at construction.
TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - A deferred driver needs a resolver; it resolves at connect",
          "[primalucelab][covercalibrator][fake]") {
    FakeTaskClock clock;
    require_alpaca_error([&] { (void)pll::create_primalucelab_giotto_deferred(0, {}, clock); },
                         AlpacaError::InvalidValue);

    FakePrimaLuceGiotto giotto;
    int resolved = 0;
    auto driver = pll::create_primalucelab_giotto_deferred(
        0,
        [&] {
            ++resolved;
            return port_config(giotto.slave_path());
        },
        clock);
    CHECK(resolved == 0);  // nothing is scanned at construction
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    CHECK(resolved == 1);
    driver->set_connected(false);

    auto empty = pll::create_primalucelab_giotto_deferred(0, [] { return pll::PrimaLuceConnectionConfig{}; }, clock);
    require_alpaca_error([&] { empty->set_connected(true); }, AlpacaError::NotConnected);
}

// Falsified by: primalucelab_giotto_driver.cpp resolve_primalucelab_giotto_by_index() taking an index past the units
// found, or an empty scan, as a port.
TEST_CASE("PrimaLuceLab GIOTTO - Auto-detect by index refuses an empty scan and an index past it",
          "[primalucelab][covercalibrator][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakePrimaLuceGiotto giotto;
    tree.add_linked_port("ttyUSB0", giotto.slave_path(), "10c4", "Silicon Labs",
                         "CP2102N USB to UART Bridge Controller");
    CHECK(pll::resolve_primalucelab_giotto_by_index(0, tree.roots()).serial_port ==
          std::filesystem::canonical(giotto.slave_path()).string());
    require_alpaca_error([&] { (void)pll::resolve_primalucelab_giotto_by_index(1, tree.roots()); },
                         AlpacaError::InvalidValue);
    alpacacore::test::FakeUsbSerialTree empty;
    require_alpaca_error([&] { (void)pll::resolve_primalucelab_giotto_by_index(0, empty.roots()); },
                         AlpacaError::NotConnected);
    auto by_index = pll::create_primalucelab_giotto_by_index(0, 0);
    CHECK(by_index->get_device_type() == alpacacore::DeviceType::CoverCalibrator);
}

// Falsified by: primalucelab_giotto_link.cpp kGiottoOwner equal to the ALTO's owner name (the ALTO scan would keep a
// connected GIOTTO's port as one of its own), or enumerate_primalucelab_giotto_ports() counting an ALTO.
TEST_CASE("PrimaLuceLab GIOTTO scan - finds GIOTTO units only; each scan skips the other's connected port",
          "[primalucelab][covercalibrator][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakePrimaLuceGiotto free_giotto;
    FakePrimaLuceGiotto connected_giotto;
    FakePrimaLuceAlto alto;  // the ALTO-1 the GIOTTO sits behind, on the same CP2102N bridge
    const char* cp210x = "Silicon Labs";
    const char* bridge = "CP2102N USB to UART Bridge Controller";
    tree.add_linked_port("ttyUSB0", free_giotto.slave_path(), "10c4", cp210x, bridge);
    tree.add_linked_port("ttyUSB1", connected_giotto.slave_path(), "10c4", cp210x, bridge);
    tree.add_linked_port("ttyUSB2", alto.slave_path(), "10c4", cp210x, bridge);

    FakeTaskClock clock;
    auto driver = pll::create_primalucelab_giotto(0, connected_giotto.slave_path(), clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    const int handshakes = connected_giotto.count("\"MODNAME\"");
    const auto canonical = [](const std::string& path) { return std::filesystem::canonical(path).string(); };

    std::atomic<int> probing_lines{0};
    std::atomic<bool> other_tag{false};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info,
        [&](alpacacore::logging::LogLevel, std::string_view tag, std::string_view message) {
            if (!message.starts_with("Probing ")) return;
            ++probing_lines;
            if (tag != "PrimaLuceLab") other_tag.store(true);
        });
    const auto giottos = pll::enumerate_primalucelab_giotto_ports(tree.roots());
    CHECK(probing_lines.load() > 0);
    CHECK_FALSE(other_tag.load());  // under the vendor tag, not the owner name "PrimaLuceLab GIOTTO"
    std::vector<std::string> found;
    for (const auto& p : giottos) found.push_back(p.port_path);
    CHECK(giottos.size() == 2);
    CHECK(std::count(found.begin(), found.end(), canonical(free_giotto.slave_path())) == 1);
    CHECK(std::count(found.begin(), found.end(), canonical(connected_giotto.slave_path())) == 1);  // kept its place

    const auto altos = pll::enumerate_primalucelab_alto_ports(tree.roots());
    REQUIRE(altos.size() == 1);
    CHECK(altos[0].port_path == canonical(alto.slave_path()));
    CHECK(connected_giotto.count("\"MODNAME\"") == handshakes);  // neither scan probed the held port
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// Falsified by: primalucelab_giotto_driver.cpp set_giotto_connection_spawn_for_testing() not reaching the driver,
// or set_connected(false) not recording against an in-flight Connect.
TEST_CASE(
    "PrimaLuceLab GIOTTO CoverCalibrator Driver - A synchronous Disconnect before an in-flight Connect keeps it "
    "down",
    "[primalucelab][covercalibrator][fake]") {
    FakePrimaLuceGiotto giotto;
    auto held = std::make_shared<alpacacore::test::Latch>();
    auto driver = pll::create_primalucelab_giotto(0, giotto.slave_path());
    pll::set_giotto_connection_spawn_for_testing(*driver, [held](std::function<void()> body) {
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
    CHECK(giotto.requests().empty());  // the Connect never opened the port
}
