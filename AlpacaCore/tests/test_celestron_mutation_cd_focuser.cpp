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

// Issue #3274: cases that kill Mull survivors in the Celestron focus motor driver, against the PTY fake on a fake
// task clock. Each case names the mutation it falsifies.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/celestron/celestron_focuser_driver.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_celestron_focuser.h"
#include "fake_task_clock.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
namespace celestron = alpacacore::vendor::celestron;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::FakeCelestronFocuser;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
using namespace std::chrono_literals;

constexpr auto kTick = 300ms;  // longer than the 250 ms poll period
constexpr auto kBound = 5000ms;

// The driver on a PTY fake and a fake clock, not yet connected.
struct FocuserRig : alpacacore::test::PolledRig<FakeCelestronFocuser, alpacacore::FocuserDriver> {
    FocuserRig()
        : PolledRig({kTick, kBound}, [](FakeCelestronFocuser& fake, FakeTaskClock& clock) {
              return celestron::create_celestron_focuser(0, fake.slave_path(), clock);
          }) {}
};

// Calibrate from an uncalibrated motor, then poll past the 1 s start grace so the status is being read.
void calibrating(FocuserRig& rig) {
    rig.fake().set_limits(0, 0);
    rig.fake().set_raw_position(30000);
    REQUIRE(rig.connect());
    REQUIRE(rig.driver().action("Calibrate", "") == "");
    rig.tick(5);
    REQUIRE(rig.driver().action("CalibrationStatus", "") == "Calibrating");
}

}  // namespace

// Falsified by: celestron_focuser_driver.cpp:99 matching any action name of the same length (std::equal read as true).
TEST_CASE("Celestron Focuser Driver - an action name is matched letter by letter, in any case",
          "[celestron][focuser][unit][mutation]") {
    auto driver = celestron::create_celestron_focuser(0, "/dev/ttyUSB-focuser-cd");
    CHECK(driver->can_action("calibrate"));
    CHECK_FALSE(driver->can_action("Calibratx"));
    CHECK_FALSE(driver->can_action("AbortCalibratiox"));
    require_alpaca_error([&] { (void)driver->action("Calibratx", ""); }, AlpacaError::ActionNotImplemented);
}

// Falsified by: celestron_focuser_driver.cpp:182 reading a connected motor as not live (connected_ read as false), so
// a Connect while connected tears the link down and connects again.
TEST_CASE("Celestron Focuser Driver - Connect while connected does nothing", "[celestron][focuser][fake][mutation]") {
    FocuserRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    const auto before = rig.fake().requests().size();
    rig.driver().set_connected(true);
    CHECK(rig.fake().requests().size() == before);
    CHECK(rig.driver().get_connected());
}

// Falsified by: celestron_focuser_driver.cpp:189 tearing down a focuser that is already disconnected (!connected_
// read as false), which logs a disconnect that never happened.
TEST_CASE("Celestron Focuser Driver - a Disconnect while disconnected does nothing",
          "[celestron][focuser][unit][mutation]") {
    alpacacore::test::CaseLog log;
    auto driver = celestron::create_celestron_focuser(0, "/dev/ttyUSB-focuser-cd");
    driver->set_connected(false);
    CHECK(log.count("Focuser disconnected") == 0);
}

// Falsified by: celestron_focuser_driver.cpp:194 skipping the teardown before a reconnect over a lost link, so a
// reconnect that then fails leaves the driver marked connected and the next Disconnect tears it down again.
TEST_CASE("Celestron Focuser Driver - a failed reconnect over a lost link leaves it disconnected",
          "[celestron][focuser][fake][link-lost][mutation]") {
    FakeTaskClock clock;
    auto fake = std::make_unique<FakeCelestronFocuser>();
    REQUIRE(fake->ok());
    alpacacore::test::ReplugPort port(*fake);
    auto driver = celestron::create_celestron_focuser(0, port.path.string(), clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    fake->sever_link();
    clock.advance(kTick);
    REQUIRE(clock.wait_for_woken_settled(kBound));
    REQUIRE_FALSE(driver->get_connected());
    std::filesystem::remove(port.path);  // nothing to reopen

    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }) != 0);
    alpacacore::test::CaseLog log;
    driver->set_connected(false);
    CHECK(log.count("Focuser disconnected") == 0);
}

// Falsified by: celestron_focuser_driver.cpp:234 reporting a cable pulled during the connect's first poll as a silent
// motor (DriverException) instead of a lost link (!link_alive() read as false).
TEST_CASE("Celestron Focuser Driver - a cable pulled during the first poll fails the Connect with NotConnected",
          "[celestron][focuser][fake][link-lost][mutation]") {
    FocuserRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().gate_next(0x13);  // the first poll's slew-done read
    auto connect = std::async(
        std::launch::async, [&] { return alpacacore::test::error_code_of([&] { rig.driver().set_connected(true); }); });
    REQUIRE(rig.fake().wait_gate_reached(kBound));
    rig.fake().sever_link();
    REQUIRE(connect.wait_for(kBound) == std::future_status::ready);
    CHECK(connect.get() == AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver().get_connected());
}

// Falsified by: celestron_focuser_driver.cpp:257 dropping the poll join from the disconnect, so the poll thread is
// still parked on the clock after Disconnect returns.
TEST_CASE("Celestron Focuser Driver - Disconnect joins the state poll", "[celestron][focuser][fake][mutation]") {
    FocuserRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    REQUIRE(rig.clock().waiter_count() == 1);
    rig.driver().set_connected(false);
    CHECK(rig.clock().waiter_count() == 0);
}

// Falsified by: celestron_focuser_driver.cpp:272 and :346 dropping ensure_connected() from AbortCalibration and Halt,
// so a disconnected focuser answers from its wrapper ("Celestron AUX link is not connected") or not at all.
TEST_CASE("Celestron Focuser Driver - AbortCalibration and Halt refuse a disconnected focuser as the driver",
          "[celestron][focuser][unit][mutation]") {
    auto driver = celestron::create_celestron_focuser(0, "/dev/ttyUSB-focuser-cd");
    CHECK(alpaca_error_message([&] { (void)driver->action("AbortCalibration", ""); }, AlpacaError::NotConnected) ==
          "Focuser not connected");
    CHECK(alpaca_error_message([&] { driver->halt(); }, AlpacaError::NotConnected) == "Focuser not connected");
}

// Falsified by: celestron_focuser_driver.cpp:273 dropping the resync before AbortCalibration's exchange, so after a
// lost poll reply the abort is refused instead of sent.
TEST_CASE("Celestron Focuser Driver - AbortCalibration after a lost poll reply still aborts",
          "[celestron][focuser][fake][mutation]") {
    FocuserRig rig;
    REQUIRE(rig.fake().ok());
    calibrating(rig);
    rig.fake().drop_next_reply(0x13);
    rig.tick();  // the poll times out: the stream needs a resync
    CHECK(rig.driver().action("AbortCalibration", "") == "");
    CHECK_FALSE(rig.fake().calibrating());
}

// Falsified by: celestron_focuser_driver.cpp:478 dropping the resync before Calibrate's exchange, so after a lost
// poll reply the start is refused instead of sent.
TEST_CASE("Celestron Focuser Driver - Calibrate after a lost poll reply still starts",
          "[celestron][focuser][fake][mutation]") {
    FocuserRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_limits(0, 0);
    REQUIRE(rig.connect());
    rig.fake().drop_next_reply(0x13);
    rig.tick();  // the poll times out: the stream needs a resync
    CHECK(rig.driver().action("Calibrate", "") == "");
    CHECK(rig.fake().calibrating());
}

// Falsified by: celestron_focuser_driver.cpp:372 shifting the target's high byte left instead of right, which sends 0
// for a raw target of 65536 or more.
TEST_CASE("Celestron Focuser Driver - a Move sends all three bytes of a large raw target",
          "[celestron][focuser][fake][mutation]") {
    FocuserRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_limits(1000, 200000);
    REQUIRE(rig.connect());
    rig.driver().move(0);
    REQUIRE(rig.fake().last_goto().has_value());
    CHECK(*rig.fake().last_goto() == 200000U);
}

// Falsified by: celestron_focuser_driver.cpp:391 refusing a high limit of exactly 0xFFFFFF (<= to <).
TEST_CASE("Celestron Focuser Driver - a high limit at the 24-bit maximum is calibrated",
          "[celestron][focuser][fake][mutation]") {
    FocuserRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_limits(1000, 0xFFFFFFU);
    REQUIRE(rig.connect());
    CHECK(rig.driver().get_max_step() == 0xFFFFFF - 1000);
    CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrated");
}

// Falsified by: celestron_focuser_driver.cpp:525 reading a short calibration status reply at connect as long enough
// (reply.size() read as 42), which reads bytes that are not there.
TEST_CASE("Celestron Focuser Driver - a short calibration status at connect is read as idle",
          "[celestron][focuser][fake][mutation]") {
    FocuserRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().truncate_next_reply(0x2b, 1);
    REQUIRE(rig.connect());
    CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrated");
}

// Falsified by: celestron_focuser_driver.cpp:578 not reading the limits in the poll that saw the calibration end
// (state.refresh_limits = true to false), so the status stays Calibrating for a poll longer.
TEST_CASE("Celestron Focuser Driver - the poll that sees a calibration end reads the new limits",
          "[celestron][focuser][fake][mutation]") {
    FocuserRig rig;
    REQUIRE(rig.fake().ok());
    calibrating(rig);
    const auto limits_reads = rig.fake().count(0x2c);
    rig.fake().complete_calibration(2000, 52000);
    rig.tick();
    CHECK(rig.fake().count(0x2c) == limits_reads + 1);
    CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrated");
    CHECK(rig.driver().get_max_step() == 50000);
}

// Falsified by: celestron_focuser_driver.cpp:577 clearing the refresh flag before the limits are read, so a lost limit
// reply serves the old limits and the next poll never reads them again.
TEST_CASE("Celestron Focuser Driver - a lost limit reply after a calibration is read again next poll",
          "[celestron][focuser][fake][mutation]") {
    FocuserRig rig;
    REQUIRE(rig.fake().ok());
    calibrating(rig);
    rig.fake().complete_calibration(2000, 52000);
    rig.fake().drop_next_reply(0x2c);
    rig.tick();
    CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrating");
    rig.tick();
    CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrated");
    CHECK(rig.driver().get_max_step() == 50000);
}

// Falsified by: celestron_focuser_driver.cpp:606 reading a short version reply as long enough (reply.size() read as
// 42) or refusing a two-byte one (>= 2 to > 2), and :608 reading a two-byte one as four bytes long.
TEST_CASE("Celestron Focuser Driver - short version replies give what they hold",
          "[celestron][focuser][fake][mutation]") {
    FocuserRig rig;
    REQUIRE(rig.fake().ok());
    std::optional<std::string> expected;
    SECTION("one byte: no version") { rig.fake().truncate_next_reply(0xfe, 1); }
    SECTION("two bytes: major.minor") {
        rig.fake().truncate_next_reply(0xfe, 2);
        expected = "7.11";
    }
    REQUIRE(rig.connect());
    CHECK(rig.driver().get_device_firmware() == expected);
}
