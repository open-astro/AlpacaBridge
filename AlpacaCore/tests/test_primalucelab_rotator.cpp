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

// The PrimaLuceLab ARCO rotator over FakePrimaLuceLab (fake_primalucelab.h). Cases 3 and 4 and the disconnected
// out-of-range probe of case 6 come from the contract sweep entry (contract_sweep.h, primalucelab_rotator).

#include <alpacacore/rotator_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/rotator_sync_offset_store.h>
#include <alpacacore/vendor/primalucelab/primalucelab_focuser_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_rotator_driver.h>
#include <alpacacore/version.h>

#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <typeinfo>
#include <utility>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_primalucelab.h"
#include "fake_task_clock.h"
#include "foreign_driver_stubs.h"
#include "rotator_sync_offset_test_dir.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::FakePrimaLuceLab;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::TempSyncOffsetDir;
namespace pll = alpacacore::vendor::primalucelab;

constexpr auto kPastTtl = std::chrono::milliseconds(200);

std::unique_ptr<alpacacore::RotatorDriver> connected_rotator(FakePrimaLuceLab& fake, FakeTaskClock& clock,
                                                             int device_number = 0) {
    auto driver = pll::create_primalucelab_rotator(device_number, fake.slave_path(), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    return driver;
}

void next_poll(FakeTaskClock& clock) { clock.advance(kPastTtl); }

// Polls until the move is over, at most @p polls times.
void settle(alpacacore::RotatorDriver& driver, FakeTaskClock& clock, int polls = 20) {
    for (int i = 0; i < polls && driver.get_is_moving(); ++i) next_poll(clock);
}

}  // namespace

TEST_CASE("PrimaLuceLab ARCO Rotator Driver - Defaults", "[primalucelab][rotator][unit]") {
    auto driver = pll::create_primalucelab_rotator(0, "/dev/ttyUSB0");
    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Rotator);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "PrimaLuceLab ARCO");
    CHECK(driver->get_can_reverse() == true);
}

TEST_CASE("PrimaLuceLab ARCO Rotator Driver - Device metadata", "[primalucelab][rotator][unit]") {
    auto driver = pll::create_primalucelab_rotator(3, "/dev/ttyUSB0");
    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "PrimaLuceLab ARCO rotator");
    CHECK(driver->get_driver_info() == "AlpacaCore PrimaLuceLab ARCO Rotator Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "PRIMALUCELAB_ROTATOR_3");
}

TEST_CASE("PrimaLuceLab ARCO Rotator Driver - Device specifics once connected", "[primalucelab][rotator][unit]") {
    TempSyncOffsetDir dir;
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    fake.set_rotator_angle(-30.0);
    auto driver = connected_rotator(fake, clock);

    CHECK(driver->get_mechanical_position() == Catch::Approx(330.0));  // -30 in the ARCO's frame
    CHECK(driver->get_position() == Catch::Approx(330.0));             // no Sync yet
    CHECK(driver->get_step_size() == Catch::Approx(1.0 / 3600.0));     // 1 arcsec per step
    CHECK(driver->get_reverse() == false);
    CHECK(driver->get_is_moving() == false);
    CHECK(driver->get_description() == "PrimaLuceLab ARCO rotator on ESATTO (" + fake.slave_path() + "), SN ARC00042");

    const auto state = driver->get_device_state();
    bool has_position = false;
    for (const auto& s : state) has_position = has_position || s.name == "Position";
    CHECK(has_position);
}

// Issue #4020: ASCOM allows 64 characters. The focuser, the port and the serial number together are longer.
// Falsified by: primalucelab_rotator_driver.cpp get_description() appending every part without describe_device().
TEST_CASE("PrimaLuceLab ARCO Rotator Driver - Description leaves out the part that does not fit",
          "[primalucelab][rotator][unit]") {
    TempSyncOffsetDir dir;
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    fake.set_modname("SESTOSENSO3");
    fake.set_firmware("1.0.9");
    auto driver = connected_rotator(fake, clock);
    CHECK(driver->get_description() == "PrimaLuceLab ARCO rotator on SESTO SENSO 3 (" + fake.slave_path() + ")");
}

TEST_CASE("PrimaLuceLab ARCO Rotator Driver - Value range validation", "[primalucelab][rotator][unit]") {
    TempSyncOffsetDir dir;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    auto offline = pll::create_primalucelab_rotator(0, "/dev/ttyUSB0");
    // InvalidValue precedes NotConnected.
    require_alpaca_error([&] { offline->move_absolute(nan); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { offline->move(inf); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { offline->move_mechanical(nan); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { offline->sync(nan); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { offline->set_target_position(nan); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { offline->move_absolute(90.0); }, AlpacaError::NotConnected);

    // A finite angle outside 0..360 is wrapped, never sent past the ARCO's travel.
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    fake.set_rotator_polls(0);
    auto driver = connected_rotator(fake, clock);
    driver->move_absolute(450.0);
    CHECK(fake.last_rotator_command() == Catch::Approx(90.0));
    driver->move_absolute(181.0);
    CHECK(fake.last_rotator_command() == Catch::Approx(-179.0));  // inside -180..+180, not through the stop
}

TEST_CASE("PrimaLuceLab ARCO Rotator Driver - State machine", "[primalucelab][rotator][unit]") {
    TempSyncOffsetDir dir;
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    fake.set_rotator_polls(2);
    auto driver = connected_rotator(fake, clock);
    CHECK(driver->get_is_moving() == false);

    driver->move_absolute(100.0);
    CHECK(fake.last_rotator_command() == Catch::Approx(100.0));
    CHECK(driver->get_is_moving() == true);
    next_poll(clock);
    CHECK(driver->get_is_moving() == false);
    CHECK(driver->get_position() == Catch::Approx(100.0));
    CHECK(driver->get_target_position() == Catch::Approx(100.0));

    SECTION("a relative Move is from the current Position") {
        driver->move(-40.0);
        CHECK(fake.last_rotator_command() == Catch::Approx(60.0));
        settle(*driver, clock);
        CHECK(driver->get_position() == Catch::Approx(60.0));
    }

    SECTION("an ARCO that stops short is moving until it settles (INDI: up to 3 s)") {
        fake.set_rotator_stop_short(0.5, 3);
        driver->move_absolute(150.0);
        CHECK(driver->get_is_moving() == true);  // running
        next_poll(clock);
        CHECK(driver->get_is_moving() == true);  // stopped 0.5 deg short: settling
        CHECK(fake.rotator_moving() == false);
        CHECK(driver->get_position() == Catch::Approx(149.5));
        next_poll(clock);
        CHECK(driver->get_is_moving() == true);
        next_poll(clock);
        CHECK(driver->get_is_moving() == true);
        next_poll(clock);  // the ARCO creeps onto the target
        CHECK(driver->get_is_moving() == false);
        CHECK(driver->get_position() == Catch::Approx(150.0));
    }

    // Falsified by: get_is_moving() returning false at the end of the settle window instead of raising the miss
    // (#3913).
    SECTION("a move that never settles fails after the settle window") {
        fake.set_rotator_stop_short(0.5, 1 << 20);
        driver->move_absolute(150.0);
        CHECK(driver->get_is_moving() == true);
        next_poll(clock);
        CHECK(driver->get_is_moving() == true);  // stopped short: the settle window opens
        clock.advance(std::chrono::milliseconds(3100));
        require_alpaca_error([&] { (void)driver->get_is_moving(); }, AlpacaError::DriverException);
        CHECK(driver->get_position() == Catch::Approx(149.5));
    }

    SECTION("the hold keeps IsMoving true until the motor starts, and Halt ends it") {
        fake.set_start_delay_polls(1 << 20);
        driver->move_absolute(200.0);
        CHECK(fake.last_rotator_command() == Catch::Approx(-160.0));
        CHECK(driver->get_is_moving() == true);
        driver->halt();
        CHECK(fake.count("{\"req\":{\"cmd\":{\"MOT2\":{\"MOT_STOP\":\"\"}}}}") == 1);
        CHECK(driver->get_is_moving() == false);
    }
}

// Issue #3913: a move that stopped off its target read IsMoving false.
// Falsified by: primalucelab_rotator_driver.cpp get_is_moving() not keeping move_failure_ (the second read is false),
// or halt(), start_move() or teardown_locked() not clearing it (that section still raises), or a move that never starts
// reading as complete once the start hold ends.
TEST_CASE("PrimaLuceLab ARCO Rotator Driver - IsMoving raises a missed target until the next Move, Halt or reconnect",
          "[primalucelab][rotator][unit][missed-target]") {
    TempSyncOffsetDir dir;
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    fake.set_rotator_polls(1);
    auto driver = connected_rotator(fake, clock);
    const auto miss = [&] {
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_is_moving(); }, &message) ==
              AlpacaError::DriverException);
        return message;
    };

    SECTION("kept, then cleared") {
        fake.set_rotator_stop_short(0.5, 1 << 20);
        driver->move_absolute(150.0);
        clock.advance(std::chrono::milliseconds(2100));
        CHECK(driver->get_is_moving() == true);  // stopped short: the settle window opens
        clock.advance(std::chrono::milliseconds(3100));
        CHECK(miss().rfind("ARCO stopped -0.5", 0) == 0);
        clock.advance(std::chrono::seconds(60));
        CHECK(miss().rfind("ARCO stopped -0.5", 0) == 0);
        CHECK(driver->get_position() == Catch::Approx(149.5));
        CHECK(driver->get_target_position() == Catch::Approx(150.0));
        CHECK(driver->get_link_fault().empty());

        SECTION("by a Move") {
            driver->move_absolute(100.0);
            next_poll(clock);
            CHECK(driver->get_is_moving() == false);
            CHECK(driver->get_position() == Catch::Approx(100.0));
        }
        SECTION("by a Halt") {
            driver->halt();
            CHECK(driver->get_is_moving() == false);
        }
        SECTION("by a reconnect") {
            driver->set_connected(false);
            driver->set_connected(true);
            CHECK(driver->get_is_moving() == false);
        }
    }
    SECTION("a move that never starts is a miss") {
        fake.set_start_delay_polls(1 << 20);
        driver->move_absolute(150.0);
        clock.advance(std::chrono::milliseconds(1900));
        CHECK(driver->get_is_moving() == true);
        clock.advance(std::chrono::milliseconds(200));
        CHECK(driver->get_is_moving() == true);
        clock.advance(std::chrono::milliseconds(3100));
        CHECK(miss().rfind("ARCO stopped -140", 0) == 0);
    }
    SECTION("a Halt, a superseding Move and a Disconnect are not misses") {
        fake.set_start_delay_polls(1 << 20);
        driver->move_absolute(150.0);
        SECTION("Halt") { driver->halt(); }
        SECTION("Move") {
            fake.set_start_delay_polls(0);
            driver->move_absolute(60.0);
        }
        SECTION("Disconnect") {
            driver->set_connected(false);
            driver->set_connected(true);
        }
        for (int i = 0; i < 40; ++i) {
            next_poll(clock);
            REQUIRE_NOTHROW(driver->get_is_moving());
        }
        CHECK(driver->get_is_moving() == false);
    }
}

// Falsified by: primalucelab_rotator_driver.cpp get_is_moving() judging the arrival by Position against TargetPosition
// (each section then raises a miss for a move that landed), or set_reverse() ending the move it finds under way.
TEST_CASE("PrimaLuceLab ARCO Rotator Driver - a frame change during a move does not make it miss",
          "[primalucelab][rotator][unit][missed-target]") {
    TempSyncOffsetDir dir;
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    fake.set_rotator_polls(4);
    auto driver = connected_rotator(fake, clock);
    driver->move_absolute(150.0);
    CHECK(driver->get_is_moving() == true);
    SECTION("Reverse") { driver->set_reverse(true); }
    SECTION("Sync") { driver->sync(20.0); }
    SECTION("a TargetPosition write") { driver->set_target_position(33.0); }
    for (int i = 0; i < 40; ++i) {
        next_poll(clock);
        REQUIRE_NOTHROW(driver->get_is_moving());
    }
    CHECK(driver->get_is_moving() == false);
    CHECK(fake.rotator_angle() == Catch::Approx(150.0));
}

// Falsified by: primalucelab_rotator_driver.cpp set_reverse() ending the move it finds under way (IsMoving reads false
// with the motor not yet started).
TEST_CASE("PrimaLuceLab ARCO Rotator Driver - a Reverse change keeps the start hold of a move under way",
          "[primalucelab][rotator][unit][missed-target]") {
    TempSyncOffsetDir dir;
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    fake.set_start_delay_polls(3);
    auto driver = connected_rotator(fake, clock);
    driver->move_absolute(150.0);
    driver->set_reverse(true);
    CHECK(driver->get_is_moving() == true);
    settle(*driver, clock);
    CHECK(fake.rotator_angle() == Catch::Approx(150.0));
}

TEST_CASE("PrimaLuceLab ARCO Rotator Driver - Sync is a stored offset, never sent to the ARCO",
          "[primalucelab][rotator][unit]") {
    TempSyncOffsetDir dir;
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    fake.set_rotator_polls(0);
    auto driver = connected_rotator(fake, clock);  // the ARCO at 10

    driver->sync(50.0);
    CHECK(driver->get_position() == Catch::Approx(50.0));
    CHECK(driver->get_mechanical_position() == Catch::Approx(10.0));
    CHECK(fake.count("SYNC_POS") == 0);  // the ARCO's frame, and its travel, is never moved
    CHECK(alpacacore::util::RotatorSyncOffsetStore::load(driver->get_unique_id()) == Catch::Approx(40.0));

    driver->move_absolute(90.0);  // Position 90 is mechanical 50
    CHECK(fake.last_rotator_command() == Catch::Approx(50.0));
    driver->move_mechanical(0.0);  // mechanical 0 whatever the offset
    CHECK(fake.last_rotator_command() == Catch::Approx(0.0));

    // The offset survives a reconnect and a new driver instance (decision 0008).
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(driver->get_position() == Catch::Approx(40.0));
    driver->set_connected(false);
    auto again = connected_rotator(fake, clock);
    CHECK(again->get_position() == Catch::Approx(40.0));
    again->set_connected(false);
}

TEST_CASE("PrimaLuceLab ARCO Rotator Driver - Sync that cannot save throws and keeps the offset",
          "[primalucelab][rotator][unit]") {
    TempSyncOffsetDir dir;
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    auto driver = connected_rotator(fake, clock);
    driver->sync(30.0);
    REQUIRE(driver->get_position() == Catch::Approx(30.0));

    const auto blocker = dir.file().parent_path().parent_path() / "blocker";
    { std::ofstream(blocker) << "x"; }
    alpacacore::util::RotatorSyncOffsetStore::set_default_path((blocker / "offsets.json").string());
    require_alpaca_error([&] { driver->sync(50.0); }, AlpacaError::DriverException);
    CHECK(driver->get_position() == Catch::Approx(30.0));
}

TEST_CASE("PrimaLuceLab ARCO Rotator Driver - Reverse mirrors the angle in the driver",
          "[primalucelab][rotator][unit]") {
    TempSyncOffsetDir dir;
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    fake.set_rotator_polls(0);
    auto driver = connected_rotator(fake, clock);  // the ARCO at 10

    driver->set_reverse(true);
    CHECK(driver->get_reverse() == true);
    CHECK(driver->get_mechanical_position() == Catch::Approx(350.0));
    CHECK(fake.count("REVERSE") == 0);  // INDI: the native REVERSE has bugs; it is never sent

    driver->move_absolute(20.0);  // mechanical 20, reversed: the ARCO turns to -20
    CHECK(fake.last_rotator_command() == Catch::Approx(-20.0));
    CHECK(driver->get_position() == Catch::Approx(20.0));

    driver->set_reverse(false);
    CHECK(driver->get_position() == Catch::Approx(340.0));
}

TEST_CASE("PrimaLuceLab ARCO Rotator Driver - Unsupported members", "[primalucelab][rotator][unit]") {
    TempSyncOffsetDir dir;
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    auto driver = connected_rotator(fake, clock);
    require_alpaca_error([&] { driver->action("Calibrate", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { driver->command_string("{}", true); }, AlpacaError::MethodNotImplemented);
    CHECK(fake.count("CAL_STATUS") == 0);
}

// Falsified by: primalucelab_rotator_driver.cpp move_absolute_device() not clearing the holds and rethrowing when
// the ARCO refuses a move or the cable is pulled mid-command, or halt() swallowing a standing status fault.
TEST_CASE("PrimaLuceLab ARCO Rotator Driver - a refused or failed command keeps its error",
          "[primalucelab][rotator][unit]") {
    FakeTaskClock clock;
    SECTION("a refused move throws and leaves the ARCO stopped") {
        FakePrimaLuceLab fake;
        auto driver = connected_rotator(fake, clock);
        fake.set_rotator_move_refused(true);
        require_alpaca_error([&] { driver->move_absolute(90.0); }, AlpacaError::DriverException);
        next_poll(clock);
        CHECK_FALSE(driver->get_is_moving());
    }
    SECTION("a standing status fault fails Halt after the stop is sent") {
        FakePrimaLuceLab fake;
        auto driver = connected_rotator(fake, clock);
        fake.set_silent(true);
        for (int i = 0; i < 3; ++i) {
            next_poll(clock);
            require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::DriverException);
        }
        CHECK_FALSE(driver->get_link_fault().empty());  // the status fault, the link still up
        require_alpaca_error([&] { driver->halt(); }, AlpacaError::DriverException);
        fake.set_silent(false);
    }
    SECTION("a pulled cable fails a move and a halt") {
        FakePrimaLuceLab fake;
        auto driver = connected_rotator(fake, clock);
        fake.unplug();
        require_alpaca_error([&] { driver->move_absolute(90.0); }, AlpacaError::NotConnected);
        FakePrimaLuceLab fake2;
        auto driver2 = connected_rotator(fake2, clock, 1);
        fake2.unplug();
        require_alpaca_error([&] { driver2->halt(); }, AlpacaError::NotConnected);
    }
}

// Falsified by: primalucelab_rotator_driver.cpp halt() or start_move() swallowing the NotConnected of a command
// whose own exchange met the hangup (the rethrow in either catch removed).
TEST_CASE(
    "PrimaLuceLab ARCO Rotator Driver - a hangup inside the MoveAbsolute or Halt command fails it with "
    "NotConnected",
    "[primalucelab][rotator][link-lost]") {
    FakeTaskClock clock;
    FakePrimaLuceLab fake;
    auto driver = connected_rotator(fake, clock);
    // The node is still there when the member starts, so the node check passes it and the command's own exchange
    // finds the loss: the cable pulled while the command is on the wire.
    fake.hang_up_on_next_request();
    SECTION("MoveAbsolute") {
        require_alpaca_error([&] { driver->move_absolute(90.0); }, AlpacaError::NotConnected);
        CHECK(fake.count("\"MOVE_ABS\"") == 1);
    }
    SECTION("Halt") {
        require_alpaca_error([&] { driver->halt(); }, AlpacaError::NotConnected);
        CHECK(fake.count("\"MOT_STOP\"") == 1);
    }
    CHECK_FALSE(driver->get_connected());
    // The exchange's errno text, not the node check's: the loss came from the command.
    CHECK(driver->get_link_fault().find("errno") != std::string::npos);
    driver->set_connected(false);
}

// Falsified by: primalucelab_rotator_driver.cpp set_target_position() not storing the target once connected, or
// get_is_moving() keeping the start hold for a move to the angle the ARCO already stands at.
TEST_CASE("PrimaLuceLab ARCO Rotator Driver - a target is stored and a move to where it stands ends at once",
          "[primalucelab][rotator][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    auto driver = connected_rotator(fake, clock);
    driver->set_target_position(30.0);
    CHECK(driver->get_target_position() == Catch::Approx(30.0));
    const double here = driver->get_position();
    fake.set_rotator_polls(0);
    driver->move_absolute(here);
    next_poll(clock);
    CHECK_FALSE(driver->get_is_moving());
}

// Falsified by: primalucelab_rotator_driver.cpp lose_link_if_fault_stale() never losing the link from the ARCO's side.
TEST_CASE("PrimaLuceLab ARCO Rotator Driver - a unit that stops answering loses the link through the ARCO too",
          "[primalucelab][rotator][link-lost]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    auto driver = connected_rotator(fake, clock);
    fake.set_silent(true);
    for (int i = 0; i < 3; ++i) {
        next_poll(clock);
        require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::DriverException);
    }
    clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().rfind("PrimaLuceLab ARCO gave no good status reply for 30 s (", 0) == 0);
}

// Falsified by: primalucelab_rotator_driver.cpp create_primalucelab_rotator_deferred() accepting an empty resolver,
// or ALPACA_EXPOSE_CONNECT_ERROR() removed so an asynchronous Connect drops its reason.
TEST_CASE("PrimaLuceLab ARCO Rotator Driver - factories and the reason an asynchronous Connect failed",
          "[primalucelab][rotator][unit]") {
    FakeTaskClock clock;
    require_alpaca_error([&] { (void)pll::create_primalucelab_rotator_deferred(0, {}, clock); },
                         AlpacaError::InvalidValue);
    auto driver = pll::create_primalucelab_rotator_deferred(
        0,
        []() -> pll::PrimaLuceConnectionConfig {
            throw alpacacore::AlpacaException("no unit here", AlpacaError::NotConnected);
        },
        clock);
    driver->connect();
    for (int i = 0; i < 200 && driver->get_connecting(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    CHECK_FALSE(driver->get_connecting());
    CHECK(driver->get_last_connect_error().find("no unit here") != std::string::npos);
    (void)driver->get_connecting_error();
    auto by_index = pll::create_primalucelab_rotator_by_index(0, 0, clock);
    CHECK(by_index->get_name() == "PrimaLuceLab ARCO");
}

// Falsified by: primalucelab_rotator_driver.cpp halt() clearing has_target_position_ (TargetPosition reads 0 after
// a Halt), or move_absolute() without its PrimaLuceSessionHolder::LossStamp (a move that loses the link leaves no
// stamp until some later call finds the session lost).
TEST_CASE("PrimaLuceLab ARCO Rotator Driver - Halt keeps TargetPosition and a move that loses the link stamps it",
          "[primalucelab][rotator][unit]") {
    TempSyncOffsetDir dir;
    FakeTaskClock clock;
    SECTION("TargetPosition stays the halted move's target") {
        FakePrimaLuceLab fake;
        fake.set_rotator_polls(5);
        auto driver = connected_rotator(fake, clock);
        driver->move_absolute(120.0);
        CHECK(driver->get_is_moving() == true);
        driver->halt();
        CHECK(driver->get_target_position() == Catch::Approx(120.0));
        next_poll(clock);
        CHECK(driver->get_is_moving() == false);  // stopped short of the target: no settle window after a Halt
        CHECK(driver->get_target_position() == Catch::Approx(120.0));
    }
    SECTION("MoveAbsolute stamps the loss when it happens") {
        FakePrimaLuceLab fake;
        auto driver = connected_rotator(fake, clock);
        clock.advance(std::chrono::seconds(1));
        const auto lost_at = clock.now();
        fake.unplug();
        require_alpaca_error([&] { driver->move_absolute(90.0); }, AlpacaError::NotConnected);
        clock.advance(std::chrono::seconds(10));
        CHECK(pll::consume_primalucelab_rotator_link_lost_at_for_testing(*driver) == lost_at);
    }
}

// Issue #3922, the focuser's rule.
// Falsified by: primalucelab_rotator_driver.cpp start_move() dropping its motion_generation_ check, reading the
// generation after initiator_mutex_, or halt() or teardown_locked() not counting it up (MOVE_ABS goes out).
TEST_CASE("PrimaLuceLab ARCO Rotator Driver - a Halt or a Disconnect cancels a move that was not sent yet",
          "[primalucelab][rotator][unit][halt-race]") {
    TempSyncOffsetDir dir;
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    fake.set_rotator_polls(0);
    auto driver = connected_rotator(fake, clock);
    auto focuser = pll::create_primalucelab_focuser(0, fake.slave_path(), clock);
    focuser->set_connected(true);  // keeps the session open, so only the ARCO's own check can stop the move
    driver->set_target_position(12.0);
    auto& seams = pll::seams_for_testing(*driver);
    SECTION("Halt while the move waits for a Sync or another move") {
        seams.move_before_lock.set([&] { driver->halt(); });
        require_alpaca_error([&] { driver->move_absolute(90.0); }, AlpacaError::InvalidOperation);
        CHECK(driver->get_target_position() == 12.0);
        CHECK_FALSE(driver->get_is_moving());
    }
    SECTION("Halt after the angle was worked out") {
        seams.move_before_send.set([&] { driver->halt(); });
        require_alpaca_error([&] { driver->move(20.0); }, AlpacaError::InvalidOperation);
        CHECK(driver->get_target_position() == 12.0);
        CHECK_FALSE(driver->get_is_moving());
    }
    SECTION("Disconnect") {
        seams.move_before_send.set([&] { driver->set_connected(false); });
        require_alpaca_error([&] { driver->move_mechanical(90.0); }, AlpacaError::NotConnected);
    }
    SECTION("Disconnect and Connect") {
        seams.move_before_send.set([&] {
            driver->set_connected(false);
            driver->set_connected(true);
        });
        require_alpaca_error([&] { driver->move_absolute(90.0); }, AlpacaError::InvalidOperation);
    }
    CHECK(fake.count("\"MOVE_ABS\"") == 0);

    seams.move_before_lock.set({});
    seams.move_before_send.set({});
    if (!driver->get_connected()) driver->set_connected(true);
    driver->move_absolute(90.0);  // the next move is not affected
    CHECK(fake.rotator_angle() == Catch::Approx(90.0));
}

// Issue #3922: Sync and the relative moves read the angle, the offset and Reverse in separate steps.
// Falsified by: primalucelab_rotator_driver.cpp set_reverse(), sync() or start_move() not taking initiator_mutex_ (the
// other call returns inside the hook, and the angle or the offset is taken in two frames).
TEST_CASE("PrimaLuceLab ARCO Rotator Driver - a Sync, a Reverse change and a move run one at a time",
          "[primalucelab][rotator][unit][frame-lock]") {
    TempSyncOffsetDir dir;
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    fake.set_rotator_polls(0);
    auto driver = connected_rotator(fake, clock);  // mechanical 10, no offset
    auto& seams = pll::seams_for_testing(*driver);
    std::future<void> other;
    bool early = false;
    const auto during = [&](std::function<void()> call) {
        return [&, call = std::move(call)] {
            other = std::async(std::launch::async, call);
            early = other.wait_for(std::chrono::milliseconds(150)) == std::future_status::ready;
        };
    };
    double angle = 10.0;
    double position = 0.0;
    SECTION("Reverse during a Sync") {
        seams.sync_before_apply.set(during([&] { driver->set_reverse(true); }));
        driver->sync(50.0);  // offset 40, then mirrored: 350 + 40
        position = 30.0;
    }
    SECTION("a move during a Sync") {
        seams.sync_before_apply.set(during([&] { driver->move_absolute(60.0); }));
        driver->sync(50.0);
        angle = 20.0;
        position = 60.0;
    }
    SECTION("a Sync during a relative move") {
        seams.move_before_send.set(during([&] { driver->sync(100.0); }));
        driver->move(5.0);  // to 15, which the Sync then calls 100
        angle = 15.0;
        position = 100.0;
    }
    SECTION("Reverse during a mechanical move") {
        seams.move_before_send.set(during([&] { driver->set_reverse(true); }));
        driver->move_mechanical(20.0);
        angle = 20.0;
        position = 340.0;
    }
    REQUIRE(other.valid());
    other.get();
    CHECK_FALSE(early);
    next_poll(clock);
    CHECK(fake.rotator_angle() == Catch::Approx(angle));
    CHECK(driver->get_position() == Catch::Approx(position));
}

// Falsified by: primalucelab_rotator_driver.cpp halt() taking initiator_mutex_ (it returns only once the Sync has
// ended).
TEST_CASE("PrimaLuceLab ARCO Rotator Driver - Halt does not wait for a Sync",
          "[primalucelab][rotator][unit][frame-lock]") {
    TempSyncOffsetDir dir;
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    auto driver = connected_rotator(fake, clock);
    std::future<void> halt;
    bool returned = false;
    pll::seams_for_testing(*driver).sync_before_apply.set([&] {
        halt = std::async(std::launch::async, [&] { driver->halt(); });
        returned = halt.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    });
    driver->sync(50.0);
    halt.get();
    CHECK(returned);
    CHECK(driver->get_position() == Catch::Approx(50.0));
}

// Issue #3922, the focuser's rule.
// Falsified by: primalucelab_rotator_driver.cpp start_move() not putting `replaced` back on a refusal, or putting it
// back after a Halt.
TEST_CASE("PrimaLuceLab ARCO Rotator Driver - a refused superseding move leaves the earlier one judged",
          "[primalucelab][rotator][unit][missed-target]") {
    TempSyncOffsetDir dir;
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    fake.set_start_delay_polls(1 << 20);  // the motor never starts
    auto driver = connected_rotator(fake, clock);
    driver->move_absolute(90.0);
    fake.set_rotator_move_refused(true);
    SECTION("the earlier move misses") {
        require_alpaca_error([&] { driver->move_absolute(120.0); }, AlpacaError::DriverException);
        CHECK(driver->get_is_moving());
        clock.advance(std::chrono::milliseconds(2100));
        CHECK(driver->get_is_moving());
        clock.advance(std::chrono::milliseconds(3100));
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_is_moving(); }, &message) ==
              static_cast<int>(AlpacaError::DriverException));
        CHECK(message.find("(90.0") != std::string::npos);
    }
    SECTION("a Halt while the refusal is on its way ends it") {
        auto held = std::make_shared<alpacacore::test::Latch>();
        fake.hold_reply_to("\"MOVE_ABS\"", held);
        alpacacore::test::Latch halting;
        pll::seams_for_testing(*driver).halt_before_stop.set([&] { halting.block(); });
        auto move = std::async(std::launch::async,
                               [&] { return alpacacore::test::error_code_of([&] { driver->move_absolute(120.0); }); });
        const bool sent = held->wait_entered();
        auto halt = std::async(std::launch::async, [&] { driver->halt(); });
        const bool halted = halting.wait_entered();
        held->release();
        CHECK(move.get() == static_cast<int>(AlpacaError::DriverException));
        halting.release();
        halt.get();
        REQUIRE(sent);
        REQUIRE(halted);
        CHECK_FALSE(driver->get_is_moving());
    }
}

// Issue #3922: a failed write read as an unanswered command, so the move returned and IsMoving read true.
TEST_CASE("PrimaLuceLab ARCO Rotator Driver - a move that was never written throws and does not read moving",
          "[primalucelab][rotator][unit]") {
    TempSyncOffsetDir dir;
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    auto driver = connected_rotator(fake, clock);
    const alpacacore::test::RefusedWrite refused("\"MOVE_ABS\"");
    require_alpaca_error([&] { driver->move_absolute(90.0); }, AlpacaError::DriverException);
    CHECK(driver->get_connected());
    CHECK_FALSE(driver->get_is_moving());
}

// Falsified by: primalucelab_rotator_driver.cpp seams_for_testing() casting without a check.
TEST_CASE("PrimaLuceLab ARCO Rotator Driver - the test seams refuse another vendor's rotator",
          "[primalucelab][rotator][unit]") {
    alpacacore::test::ForeignRotator other;
    CHECK_THROWS_AS(pll::seams_for_testing(other), std::bad_cast);
}
