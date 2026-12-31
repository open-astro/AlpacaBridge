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

// The PrimaLuceLab focuser (ESATTO, SESTO SENSO 3), and the serial session it shares with an ARCO, over
// FakePrimaLuceLab (fake_primalucelab.h). Cases 3 and 4 and the disconnected out-of-range probe of case 6 come
// from the contract sweep entry (contract_sweep.h, primalucelab_focuser).

#include <alpacacore/focuser_driver.h>
#include <alpacacore/rotator_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/primalucelab/primalucelab_focuser_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>
#include <alpacacore/vendor/primalucelab/primalucelab_rotator_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <typeinfo>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_primalucelab.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"
#include "foreign_driver_stubs.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::FakePrimaLuceLab;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
namespace pll = alpacacore::vendor::primalucelab;

// Past the 150 ms status cache, inside the 2 s move hold.
constexpr auto kPastTtl = std::chrono::milliseconds(200);

std::unique_ptr<alpacacore::FocuserDriver> connected_focuser(FakePrimaLuceLab& fake, FakeTaskClock& clock) {
    auto driver = pll::create_primalucelab_focuser(0, fake.slave_path(), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    return driver;
}

void next_poll(FakeTaskClock& clock) { clock.advance(kPastTtl); }

// The refusal text of a connect, which must be NotConnected.
std::string refusal(alpacacore::AlpacaDriver& driver) {
    try {
        driver.set_connected(true);
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::NotConnected);
        CHECK_FALSE(driver.get_connected());
        return e.what();
    }
    FAIL("Expected the connect to be refused");
    return {};
}

bool contains(const std::string& s, const std::string& needle) { return s.find(needle) != std::string::npos; }

}  // namespace

TEST_CASE("PrimaLuceLab Focuser Driver - Defaults", "[primalucelab][focuser][unit]") {
    auto driver = pll::create_primalucelab_focuser(0, "/dev/ttyUSB0");

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Focuser);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "PrimaLuceLab Focuser");  // brand and device type until the unit names its model
    CHECK(driver->get_absolute() == true);
}

TEST_CASE("PrimaLuceLab Focuser Driver - Device metadata", "[primalucelab][focuser][unit]") {
    auto driver = pll::create_primalucelab_focuser(3, "/dev/ttyUSB0");

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "PrimaLuceLab focuser over USB serial");
    CHECK(driver->get_driver_info() == "AlpacaCore PrimaLuceLab Focuser Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "PRIMALUCELAB_FOCUSER_3");
    CHECK_FALSE(driver->get_device_firmware().has_value());
}

TEST_CASE("PrimaLuceLab Focuser Driver - Device specifics once connected", "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    auto driver = connected_focuser(fake, clock);

    CHECK(driver->get_name() == "PrimaLuceLab ESATTO2");
    CHECK(driver->get_max_step() == 60000);  // CAL_MAXPOS, the vendor driver's MaxStep
    CHECK(driver->get_max_increment() == 60000);
    CHECK(driver->get_step_size() == Catch::Approx(0.03417));  // the vendor driver's table
    CHECK(driver->get_temperature() == Catch::Approx(18.25));  // EXT_T "NC": the motor's NTC_T
    CHECK(driver->get_temp_comp_available() == false);
    CHECK(driver->get_temp_comp() == false);
    CHECK(driver->get_position() == 1000);
    CHECK(driver->get_device_firmware() == std::optional<std::string>("3.05.28"));
    CHECK(driver->get_description() == "PrimaLuceLab focuser on " + fake.slave_path() + ", SN ESA01234");

    const auto state = driver->get_device_state();
    bool has_position = false;
    for (const auto& s : state) has_position = has_position || s.name == "Position";
    CHECK(has_position);

    // The name stays the model after a disconnect, so the device list does not flip back (the iEAF lesson).
    driver->set_connected(false);
    CHECK(driver->get_name() == "PrimaLuceLab ESATTO2");
}

TEST_CASE("PrimaLuceLab Focuser Driver - Temperature prefers the external probe", "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    fake.set_external_temperature("-3.50");
    auto driver = connected_focuser(fake, clock);
    CHECK(driver->get_temperature() == Catch::Approx(-3.5));

    // Below -120 is no probe (the vendor driver's rule): the motor sensor answers again.
    fake.set_external_temperature("-127.00");
    clock.advance(std::chrono::seconds(3));
    CHECK(driver->get_temperature() == Catch::Approx(18.25));
}

TEST_CASE("PrimaLuceLab Focuser Driver - DeviceState after Connect uses the reading Connect took",
          "[primalucelab][focuser][unit]") {
    // A SESTO SENSO 3 SC answers each get in about 35 ms: a cold DeviceState's status frame, EXT_T and NTC_T took
    // 0.10-0.135 s, past ConformU's 0.1 s target (#3620). Connect reads the temperature, so the probe check is behind.
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    fake.set_modname("SESTOSENSO3");
    auto driver = connected_focuser(fake, clock);
    const int ext_t = fake.count("\"EXT_T\"");
    const int ntc_t = fake.count("\"NTC_T\"");

    SECTION("right after Connect: all of it from the frame and the reading Connect took") {
        const auto before = fake.requests().size();
        CHECK_FALSE(driver->get_device_state().empty());
        CHECK(fake.requests().size() == before);
    }
    SECTION("past the status cache: the status frame, no temperature exchange") {
        next_poll(clock);
        CHECK_FALSE(driver->get_device_state().empty());
        CHECK(fake.count("\"EXT_T\"") == ext_t);
        CHECK(fake.count("\"NTC_T\"") == ntc_t);
    }
    SECTION("past the temperature cache too: the motor sensor only, no EXT_T") {
        clock.advance(std::chrono::seconds(3));
        CHECK_FALSE(driver->get_device_state().empty());
        CHECK(fake.count("\"EXT_T\"") == ext_t);
        CHECK(fake.count("\"NTC_T\"") == ntc_t + 1);
    }
}

TEST_CASE("PrimaLuceLab Focuser Driver - StepSize only where the vendor publishes one",
          "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    SECTION("the ESATTO 3.5\" LP") {
        fake.set_modname("ESATTO35LP");
        auto driver = connected_focuser(fake, clock);
        CHECK(driver->get_step_size() == Catch::Approx(0.010547));
    }
    SECTION("the 2\" LP is not in the vendor's table") {
        fake.set_modname("ESATTO2LP");
        auto driver = connected_focuser(fake, clock);
        require_alpaca_error([&] { (void)driver->get_step_size(); }, AlpacaError::PropertyNotImplemented);
    }
    SECTION("the SESTO SENSO 3 connects, with no step size") {
        fake.set_modname("SESTOSENSO3");
        fake.set_firmware("1.02.04");
        auto driver = connected_focuser(fake, clock);
        CHECK(driver->get_name() == "PrimaLuceLab SESTOSENSO3");
        require_alpaca_error([&] { (void)driver->get_step_size(); }, AlpacaError::PropertyNotImplemented);
    }
}

// ConformU moves below 0 and above MaxStep and expects the focuser at that limit (issue #2028).
TEST_CASE("PrimaLuceLab Focuser Driver - A move outside 0..MaxStep goes to that limit",
          "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    fake.set_focuser_polls(0);
    auto driver = connected_focuser(fake, clock);

    driver->move(-1);
    CHECK(fake.count("{\"req\":{\"cmd\":{\"MOT1\":{\"GOTO\":0}}}}") == 1);  // the limit, not the request
    driver->move(60001);
    CHECK(fake.count("{\"req\":{\"cmd\":{\"MOT1\":{\"GOTO\":60000}}}}") == 1);
    CHECK(fake.count("\"GOTO\"") == 2);

    auto offline = pll::create_primalucelab_focuser(0, "/dev/ttyUSB0");
    require_alpaca_error([&] { offline->move(60001); }, AlpacaError::NotConnected);
}

TEST_CASE("PrimaLuceLab Focuser Driver - State machine", "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    fake.set_focuser_polls(2);
    auto driver = connected_focuser(fake, clock);
    CHECK(driver->get_is_moving() == false);  // idle after connect

    driver->move(3000);
    CHECK(driver->get_is_moving() == true);
    next_poll(clock);
    CHECK(driver->get_is_moving() == false);
    CHECK(driver->get_position() == 3000);

    SECTION("a motor still braking (BUSY 0, MST dec) is moving") {
        fake.set_braking_polls(2);
        driver->move(5000);
        CHECK(driver->get_is_moving() == true);
        next_poll(clock);
        CHECK(driver->get_is_moving() == true);  // BUSY 0, MST "dec"
        next_poll(clock);
        CHECK(driver->get_is_moving() == true);
        next_poll(clock);
        CHECK(driver->get_is_moving() == false);
    }

    SECTION("the hold keeps IsMoving true until the motor starts") {
        fake.set_start_delay_polls(2);
        driver->move(4000);
        CHECK(driver->get_is_moving() == true);
        CHECK(driver->get_position() == 3000);  // stopped at the old place: the hold answers
        next_poll(clock);
        CHECK(driver->get_is_moving() == true);
        next_poll(clock);
        CHECK(driver->get_is_moving() == true);
        next_poll(clock);
        CHECK(driver->get_is_moving() == false);
        CHECK(driver->get_position() == 4000);
    }

    // Falsified by: get_is_moving() returning false at the end of the settle window instead of raising the miss
    // (#3913).
    SECTION("a move that never starts fails after the start hold and the settle window") {
        fake.set_start_delay_polls(1 << 20);
        driver->move(4000);
        CHECK(driver->get_is_moving() == true);
        clock.advance(std::chrono::milliseconds(2100));
        CHECK(driver->get_is_moving() == true);  // stopped short: settling
        clock.advance(std::chrono::milliseconds(1600));
        require_alpaca_error([&] { (void)driver->get_is_moving(); }, AlpacaError::DriverException);
        CHECK(driver->get_position() == 3000);
    }

    // ConformU "Move - TempComp False" on an ESATTO 2" LP (fork rig, 2026-12-05): the move from 176726 to 217418
    // stopped at 216884, read stopped for under 0.2 s, then reached 217418; IsMoving answered false at 216884 and
    // ConformU logged "Move ended at 215055, 2363 steps away". Falsified by: get_is_moving() answering a stop short
    // of the target as the end of the move.
    SECTION("the ESATTO's pause short of the target is not the end of the move") {
        fake.set_focuser_pause(534, 2);
        driver->move(5000);
        CHECK(driver->get_is_moving() == true);  // running
        next_poll(clock);
        CHECK(driver->get_position() == 4466);  // stopped 534 short
        CHECK(fake.focuser_moving() == false);
        CHECK(driver->get_is_moving() == true);  // the pause, not the end
        next_poll(clock);
        CHECK(driver->get_is_moving() == true);
        next_poll(clock);  // the final approach
        CHECK(driver->get_is_moving() == false);
        CHECK(driver->get_position() == 5000);
    }

    SECTION("a stop short of the target fails the move after the settle window") {
        fake.set_focuser_pause(534, 1 << 20);
        driver->move(5000);
        next_poll(clock);
        CHECK(driver->get_is_moving() == true);
        clock.advance(std::chrono::milliseconds(2100));  // past the start hold: the settle window arms
        CHECK(driver->get_is_moving() == true);
        clock.advance(std::chrono::milliseconds(1600));
        require_alpaca_error([&] { (void)driver->get_is_moving(); }, AlpacaError::DriverException);
        CHECK(driver->get_position() == 4466);
    }

    SECTION("Halt ends the hold, stops the motor, and IsMoving waits for the stopped position to hold") {
        fake.set_start_delay_polls(1 << 20);
        driver->move(4000);
        driver->halt();
        CHECK(fake.count("{\"req\":{\"cmd\":{\"MOT1\":{\"MOT_STOP\":\"\"}}}}") == 1);
        CHECK(driver->get_is_moving() == true);  // stopped at 3000, not held for 500 ms yet
        clock.advance(std::chrono::milliseconds(600));
        CHECK(driver->get_is_moving() == false);
        CHECK(driver->get_position() == 3000);
    }

    SECTION("Halt with no move of ours in flight answers stopped at once") {
        driver->halt();
        CHECK(fake.count("\"MOT_STOP\"") == 1);
        CHECK(driver->get_is_moving() == false);
    }

    SECTION("a move after a Halt is watched as a move, not as the halt") {
        fake.set_start_delay_polls(1 << 20);
        driver->move(4000);
        driver->halt();
        CHECK(driver->get_is_moving() == true);
        fake.set_start_delay_polls(0);
        driver->move(3500);
        CHECK(driver->get_is_moving() == true);  // running
        next_poll(clock);
        CHECK(driver->get_is_moving() == false);  // arrived: no halt wait left over
        CHECK(driver->get_position() == 3500);
    }

    SECTION("braking frames after a Halt keep IsMoving true and the 500 ms counts from the first stopped frame") {
        // Falsified by: get_is_moving() taking a braking frame after a Halt (MST "dec") as stopped.
        fake.set_braking_polls(2);
        driver->move(9000);
        next_poll(clock);
        REQUIRE(driver->get_is_moving() == true);
        const auto at_halt = driver->get_position();
        driver->halt();
        CHECK(driver->get_is_moving() == true);  // MST "dec"
        clock.advance(std::chrono::milliseconds(600));
        CHECK(driver->get_is_moving() == true);  // MST "dec", 600 ms after the Halt
        next_poll(clock);
        CHECK(driver->get_is_moving() == true);  // the first stopped frame: the ABS_POS get, then 500 ms to hold
        CHECK(fake.count("\"ABS_POS\"") == 1);
        clock.advance(std::chrono::milliseconds(600));
        CHECK(driver->get_is_moving() == false);
        CHECK(driver->get_position() == at_halt);
    }
}

// Issue #3913: a move that stopped off its target read IsMoving false, so an autofocus run measured there.
// Falsified by: primalucelab_focuser_driver.cpp get_is_moving() not keeping move_failure_ (the second read is false),
// or halt(), move() or teardown_locked() not clearing it (that section still raises), or kMissSteps raised or lowered.
TEST_CASE("PrimaLuceLab Focuser Driver - IsMoving raises a missed target until the next Move, Halt or reconnect",
          "[primalucelab][focuser][unit][missed-target]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);
    fake.set_focuser_polls(1);
    auto driver = connected_focuser(fake, clock);
    // A move to @p target that ends @p short_by steps before it, polled to just past the settle window.
    const auto run_short = [&](int target, int short_by) {
        fake.set_focuser_pause(short_by, 1 << 20);
        driver->move(target);
        clock.advance(std::chrono::milliseconds(2100));
        CHECK(driver->get_is_moving() == true);  // stopped short: the settle window opens
        clock.advance(std::chrono::milliseconds(1600));
    };
    const auto miss = [&] {
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_is_moving(); }, &message) ==
              AlpacaError::DriverException);
        return message;
    };

    SECTION("ten steps off is logged, not raised") {
        run_short(5000, 10);
        CHECK(driver->get_is_moving() == false);
        CHECK(driver->get_position() == 4990);
    }
    SECTION("eleven steps off is raised") {
        run_short(5000, 11);
        CHECK(contains(miss(), "4989"));
    }
    SECTION("kept, then cleared") {
        run_short(5000, 534);
        CHECK(miss() == "Focuser stopped at 4466, 534 steps from the target 5000");
        clock.advance(std::chrono::seconds(60));
        CHECK(miss() == "Focuser stopped at 4466, 534 steps from the target 5000");
        CHECK(driver->get_position() == 4466);
        CHECK(driver->get_connected());
        CHECK(driver->get_link_fault().empty());

        SECTION("by a Move") {
            driver->move(6000);
            next_poll(clock);
            CHECK(driver->get_is_moving() == false);
            CHECK(driver->get_position() == 6000);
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
    SECTION("a Halt, a superseding Move and a Disconnect are not misses") {
        fake.set_start_delay_polls(1 << 20);  // the motor never gets anywhere near the target
        driver->move(5000);
        SECTION("Halt") { driver->halt(); }
        SECTION("Move") {
            fake.set_start_delay_polls(0);
            driver->move(7000);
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
    SECTION("a unit unplugged after a miss still becomes a lost link") {
        run_short(5000, 534);
        REQUIRE_FALSE(miss().empty());
        fake.unplug();
        next_poll(clock);
        require_alpaca_error([&] { (void)driver->get_is_moving(); }, AlpacaError::NotConnected);
        CHECK_FALSE(driver->get_connected());
    }
}

// An ESATTO 2" LP and an ESATTO 2 (firmware 3.05.28) halted mid-move: every position key (ABS_POS_STEP,
// POSITION_STEP, alone or with STATUS) stayed on a stale value, the start of a short move included, until one get of
// ABS_POS after the motor stopped; from then on all read the real stop (fork rig 2026-12-19, #3599). Falsified by:
// primalucelab_focuser_driver.cpp get_is_moving() not sending the ABS_POS get on the first stopped frame after a Halt,
// or answering false before stopped frames have shown one position for 500 ms.
TEST_CASE("PrimaLuceLab Focuser Driver - Position after a Halt is the real stop", "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);
    fake.set_focuser_polls(4);
    auto driver = connected_focuser(fake, clock);
    CHECK(fake.count("\"POSITION_STEP\"") >= 1);
    CHECK(fake.count("\"ABS_POS_STEP\"") == 0);

    driver->move(9000);  // from 1000
    next_poll(clock);
    REQUIRE(driver->get_is_moving() == true);
    const int at_halt = driver->get_position();
    REQUIRE(at_halt > 1000);
    REQUIRE(at_halt < 9000);
    CHECK(fake.count("\"ABS_POS\"") == 0);  // a move reads no ABS_POS

    SECTION("the first stopped frame sends one ABS_POS get, and the real stop holds") {
        fake.set_halt_stale(534);
        driver->halt();
        CHECK(driver->get_is_moving() == true);  // the real stop just came in: its 500 ms start now
        CHECK(fake.count("\"ABS_POS\"") == 1);
        CHECK(driver->get_position() == at_halt + 534);
        next_poll(clock);
        CHECK(driver->get_is_moving() == true);
        clock.advance(std::chrono::milliseconds(400));
        CHECK(driver->get_is_moving() == false);
        CHECK(driver->get_position() == at_halt + 534);
        CHECK(fake.focuser_position() == at_halt + 534);
        CHECK(fake.count("\"ABS_POS\"") == 1);  // once per Halt
    }

    SECTION("a refused ABS_POS get leaves the stale position, and the Halt still ends") {
        fake.set_halt_stale(534);
        fake.refuse_key("ABS_POS");
        driver->halt();
        CHECK(driver->get_is_moving() == true);
        clock.advance(std::chrono::milliseconds(600));
        CHECK(driver->get_is_moving() == false);
        CHECK(driver->get_position() == at_halt);
    }

    SECTION("a position still changing 5 s after the Halt is reported stopped") {
        const auto halted_at = clock.now();
        driver->halt();
        bool moving = true;
        for (int i = 1; i <= 30 && moving; ++i) {
            fake.set_focuser_position(at_halt + i);  // stopped, but a new position every read
            next_poll(clock);
            moving = driver->get_is_moving();
        }
        CHECK(moving == false);
        CHECK(clock.now() - halted_at >= std::chrono::milliseconds(5000));
        CHECK(clock.now() - halted_at < std::chrono::milliseconds(5500));
    }
}

// A SESTO SENSO 3 SC took a GOTO sent 14 ms after the frame that showed it at the last target, and ran the whole
// move at its final-approach creep speed (about 14 steps/s; fork rig 2026-12-12, ConformU "Moving back to starting
// position", #3600). A move that follows an arrival waits until kArrivalQuiet (250 ms) has passed since it.
// Falsified by: primalucelab_focuser_driver.cpp move() sending the GOTO without waiting out the rest of the window.
TEST_CASE("PrimaLuceLab Focuser Driver - a move right after an arrival waits out the quiet window",
          "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    fake.set_focuser_polls(2);
    auto driver = connected_focuser(fake, clock);
    driver->move(3000);
    CHECK(driver->get_is_moving() == true);
    next_poll(clock);
    REQUIRE(driver->get_is_moving() == false);  // the frame at the target: the arrival
    const auto arrived = clock.now();

    SECTION("at once: the GOTO waits until 250 ms after the arrival") {
        clock.advance(std::chrono::milliseconds(14));
        driver->move(5000);
        CHECK(clock.now() - arrived == std::chrono::milliseconds(250));
        CHECK(fake.count("{\"req\":{\"cmd\":{\"MOT1\":{\"GOTO\":5000}}}}") == 1);
    }
    SECTION("past the window: no wait") {
        clock.advance(std::chrono::milliseconds(300));
        const auto before = clock.now();
        driver->move(5000);
        CHECK(clock.now() == before);
    }
    SECTION("only the move after the arrival waits") {
        driver->move(5000);
        const auto before = clock.now();
        driver->move(6000);  // a retarget while the first is under way: no arrival in between
        CHECK(clock.now() == before);
    }
}

TEST_CASE("PrimaLuceLab Focuser Driver - Unsupported members", "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    auto driver = connected_focuser(fake, clock);

    require_alpaca_error([&] { driver->set_temp_comp(true); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_temp_comp(false); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->action("Calibrate", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { driver->command_blind("{}", true); }, AlpacaError::MethodNotImplemented);
    CHECK(fake.count("CAL_STATUS") == 0);  // calibration is never started from here
}

TEST_CASE("PrimaLuceLab Focuser Driver - the vendor driver's connect checks", "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    auto driver = pll::create_primalucelab_focuser(0, fake.slave_path(), clock);

    SECTION("firmware below 3.05.21 is refused, and the message names the minimum") {
        fake.set_firmware("3.05.20");
        const std::string why = refusal(*driver);
        CHECK(contains(why, "3.05.20"));
        CHECK(contains(why, "3.05.21"));
    }
    SECTION("a prototype firmware (10901..10998) is accepted") {
        fake.set_firmware("1.09.05");
        driver->set_connected(true);
        CHECK(driver->get_connected());
    }
    SECTION("a SESTO SENSO 3 below 1.00.00 is refused") {
        fake.set_modname("SESTOSENSO3");
        fake.set_firmware("0.99.00");
        CHECK(contains(refusal(*driver), "1.00.00"));
    }
    SECTION("a focuser that needs calibration is refused") {
        fake.set_led_status("calrestart_1");
        CHECK(contains(refusal(*driver), "needs calibration"));
    }
    SECTION("a focuser with no calibrated travel is refused") {
        fake.set_max_position(0);
        CHECK(contains(refusal(*driver), "CAL_MAXPOS 0"));
    }
    SECTION("another PrimaLuceLab product is refused") {
        fake.set_modname("GIOTTO");
        CHECK(contains(refusal(*driver), "GIOTTO"));
    }
}

TEST_CASE("PrimaLuceLab Focuser Driver - the vendor's reply markers and firmware warnings",
          "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    fake.set_markers(true);
    fake.set_err_lines(true);
    fake.set_focuser_polls(0);
    auto driver = connected_focuser(fake, clock);
    CHECK(driver->get_position() == 1000);
    driver->move(2500);
    next_poll(clock);
    CHECK(driver->get_position() == 2500);
    // Every request is one CRLF-terminated JSON line rooted at "req".
    for (const auto& r : fake.requests()) CHECK(r.rfind("{\"req\":{", 0) == 0);
}

TEST_CASE("PrimaLuceLab - the focuser and the ARCO share one session", "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    auto focuser = pll::create_primalucelab_focuser(0, fake.slave_path(), clock);
    auto rotator = pll::create_primalucelab_rotator(0, fake.slave_path(), clock);

    focuser->set_connected(true);
    rotator->set_connected(true);
    REQUIRE(focuser->get_connected());
    REQUIRE(rotator->get_connected());
    CHECK(fake.handshakes() == 1);  // the rotator joined the open session

    focuser->set_connected(false);
    CHECK(rotator->get_connected());
    CHECK(rotator->get_mechanical_position() == Catch::Approx(10.0));

    rotator->set_connected(false);
    focuser->set_connected(true);
    CHECK(fake.handshakes() == 2);
    focuser->set_connected(false);
}

TEST_CASE("PrimaLuceLab - a disabled ARCO port refuses the rotator, not the focuser", "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    fake.set_arco_enabled(false);
    auto focuser = pll::create_primalucelab_focuser(0, fake.slave_path(), clock);
    auto rotator = pll::create_primalucelab_rotator(0, fake.slave_path(), clock);

    focuser->set_connected(true);
    CHECK(focuser->get_connected());
    CHECK(contains(refusal(*rotator), "ARCO port disabled"));
    CHECK(fake.count("\"set\"") == 0);  // nothing written to the unit
    CHECK(focuser->get_connected());    // the rotator's refusal leaves the shared session open
    CHECK(focuser->get_position() == 1000);
    focuser->set_connected(false);
}

TEST_CASE("PrimaLuceLab - a pulled cable loses the link for both devices", "[primalucelab][focuser][link-lost]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    auto focuser = pll::create_primalucelab_focuser(0, fake.slave_path(), clock);
    auto rotator = pll::create_primalucelab_rotator(0, fake.slave_path(), clock);
    focuser->set_connected(true);
    rotator->set_connected(true);

    fake.unplug();
    require_alpaca_error([&] { focuser->move(2000); }, AlpacaError::NotConnected);
    CHECK(focuser->get_connected() == false);
    CHECK(rotator->get_connected() == false);
    CHECK_FALSE(focuser->get_link_fault().empty());
    CHECK(focuser->get_link_fault() == rotator->get_link_fault());
    require_alpaca_error([&] { (void)rotator->get_position(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)focuser->get_position(); }, AlpacaError::NotConnected);
    CHECK(focuser->get_device_state().empty());
    CHECK_FALSE(focuser->get_device_firmware().has_value());

    focuser->set_connected(false);
    CHECK(focuser->get_link_fault().empty());  // decision 0009 rule 5
}

// Falsified by: primalucelab_protocol_wrapper.cpp PrimaLuceLink::link_alive() returning impl_->io.link_alive()
// without impl_->io.note_unplugged() (an idle unit keeps Connected true until the next command, issue #3481)
TEST_CASE("PrimaLuceLab - an idle pull reads Connected false for both devices before any command",
          "[primalucelab][focuser][rotator][link-lost][issue3481]") {
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    FakePrimaLuceLab fake;
    FakePrimaLuceLab replugged;
    alpacacore::test::ReplugPort port(fake);
    auto focuser = pll::create_primalucelab_focuser(0, port.path.string(), clock);
    auto rotator = pll::create_primalucelab_rotator(0, port.path.string(), clock);
    focuser->set_connected(true);
    rotator->set_connected(true);
    REQUIRE(focuser->get_connected());
    REQUIRE(rotator->get_connected());
    const std::string old_pts = fake.slave_path();
    REQUIRE(alpacacore::util::is_serial_port_in_use(old_pts));
    clock.advance(std::chrono::seconds(1));
    const auto lost_at = clock.now();

    fake.unplug();  // nothing is on the wire: only the node is gone
    // devpts removes /dev/pts/N once the last reference to the master is gone, which can lag the sever a little.
    CHECK(alpacacore::test::wait_until([&] { return !focuser->get_connected(); }, std::chrono::seconds(2)));
    CHECK_FALSE(rotator->get_connected());  // one session: the ARCO reads the same verdict
    // Only the node check sets this text: an exchange that met the dead fd would have kept its errno text.
    CHECK(focuser->get_link_fault() == alpacacore::util::serial_link_unplugged_text());
    CHECK(rotator->get_link_fault() == alpacacore::util::serial_link_unplugged_text());
    // The getter released the port: no exchange held the I/O lock, so no claim is left on the dead node.
    CHECK(alpacacore::test::wait_until([&] { return !alpacacore::util::is_serial_port_in_use(old_pts); },
                                       std::chrono::milliseconds(1000)));
    clock.advance(std::chrono::seconds(5));
    require_alpaca_error([&] { (void)focuser->get_position(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { focuser->move(2000); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)rotator->get_position(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { rotator->move_absolute(90.0); }, AlpacaError::NotConnected);
    CHECK(focuser->get_device_state().empty());
    CHECK(rotator->get_device_state().empty());
    // Each device stamped the loss when its Connected read found it, not when a later member failed.
    CHECK(pll::consume_primalucelab_focuser_link_lost_at_for_testing(*focuser) == lost_at);
    CHECK(pll::consume_primalucelab_rotator_link_lost_at_for_testing(*rotator) == lost_at);

    // Only a client Connect reopens it, with no Disconnect first; the ARCO joins the new session.
    port.replug(replugged);
    CHECK_FALSE(focuser->get_connected());
    focuser->set_connected(true);
    rotator->set_connected(true);
    REQUIRE(focuser->get_connected());
    REQUIRE(rotator->get_connected());
    CHECK(replugged.handshakes() == 1);
    CHECK(focuser->get_link_fault().empty());
    CHECK(rotator->get_link_fault().empty());
    focuser->set_connected(false);
    rotator->set_connected(false);
    pll::reset_primalucelab_link_registry_for_testing();
}

// A Connected read finds the pull, and a Disconnect drops the session before that read stamps the loss: a session the
// device no longer holds is not stamped, or the next Connect would find the old loss.
// Falsified by: primalucelab_session.h alive() noting the loss without its `link_.load() == link` check.
TEST_CASE("PrimaLuceLab - a Disconnect that overtakes the read that finds a pull leaves no loss stamp",
          "[primalucelab][focuser][link-lost][issue3371]") {
    using alpacacore::logging::LogLevel;
    FakeTaskClock clock;
    FakePrimaLuceLab fake;
    auto focuser = pll::create_primalucelab_focuser(0, fake.slave_path(), clock);
    focuser->set_connected(true);
    REQUIRE(focuser->get_connected());
    const std::string node = fake.slave_path();

    alpacacore::test::Latch found;
    bool connected = true;
    {
        // The session logs the loss inside that read, after it has judged the link lost.
        const alpacacore::test::CaseLogSink sink(LogLevel::Error, [&](LogLevel, std::string_view message) {
            if (message.find("ink lost") != std::string_view::npos) found.block();
        });
        fake.unplug();
        // devpts removes the node once the last reference to the master is gone, which can lag the sever a little.
        REQUIRE(alpacacore::test::wait_until([&] { return !std::filesystem::exists(node); }, std::chrono::seconds(2)));
        std::jthread reader([&] { connected = focuser->get_connected(); });
        const alpacacore::test::ReleaseLatchOnExit release{found};
        REQUIRE(found.wait_entered());
        focuser->set_connected(false);
        found.release();
        reader.join();
    }
    CHECK_FALSE(connected);
    CHECK_FALSE(pll::consume_primalucelab_focuser_link_lost_at_for_testing(*focuser).has_value());
    pll::reset_primalucelab_link_registry_for_testing();
}

TEST_CASE("PrimaLuceLab - a unit that stops answering faults, then loses the link for both devices",
          "[primalucelab][focuser][link-lost]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    auto focuser = pll::create_primalucelab_focuser(0, fake.slave_path(), clock);
    auto rotator = pll::create_primalucelab_rotator(0, fake.slave_path(), clock);
    focuser->set_connected(true);
    rotator->set_connected(true);

    fake.set_silent(true);
    for (int i = 0; i < 3; ++i) {
        next_poll(clock);
        require_alpaca_error([&] { (void)focuser->get_position(); }, AlpacaError::DriverException);
    }
    CHECK(focuser->get_connected());
    CHECK(rotator->get_connected());
    CHECK_FALSE(focuser->get_link_fault().empty());
    require_alpaca_error([&] { focuser->move(2000); }, AlpacaError::DriverException);

    clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    require_alpaca_error([&] { (void)focuser->get_position(); }, AlpacaError::NotConnected);
    CHECK_FALSE(focuser->get_connected());
    CHECK_FALSE(rotator->get_connected());
    CHECK(focuser->get_link_fault().rfind("PrimaLuceLab focuser gave no good status reply for 30 s (", 0) == 0);
    CHECK(focuser->get_link_fault() == rotator->get_link_fault());

    fake.set_silent(false);
    focuser->set_connected(true);
    CHECK(focuser->get_connected());
    CHECK(focuser->get_link_fault().empty());
    CHECK(fake.handshakes() == 2);
    focuser->set_connected(false);
    rotator->set_connected(false);
}

TEST_CASE("PrimaLuceLab - firmware versions pack as the vendor driver packs them", "[primalucelab][unit]") {
    CHECK(pll::primalucelab_pack_firmware("3.05.21") == std::optional<std::int32_t>(30521));
    CHECK(pll::primalucelab_pack_firmware("1.9.5") == std::optional<std::int32_t>(10905));
    CHECK_FALSE(pll::primalucelab_pack_firmware("3.05").has_value());
    CHECK_FALSE(pll::primalucelab_pack_firmware("3.05.21b").has_value());
    const auto esatto = pll::primalucelab_model_for("ESATTO3");
    REQUIRE(esatto.has_value());
    CHECK(pll::primalucelab_firmware_accepted(*esatto, 30521));
    CHECK_FALSE(pll::primalucelab_firmware_accepted(*esatto, 30520));
    CHECK(pll::primalucelab_firmware_accepted(*esatto, 10998));  // a prototype
    CHECK_FALSE(pll::primalucelab_model_for("SESTOSENSO2").has_value());
}

// The vendor driver moves with GOTO; INDI moves the ESATTO with MOVE_ABS. A unit that refuses GOTO is moved with
// MOVE_ABS, and keeps getting it. Falsified by: primalucelab_protocol_wrapper.cpp focuser_goto() returning the
// refused GOTO without trying MOVE_ABS.
TEST_CASE("PrimaLuceLab Focuser Driver - a unit that refuses GOTO is moved with MOVE_ABS",
          "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    fake.set_goto_refused(true);
    fake.set_focuser_polls(0);
    auto driver = connected_focuser(fake, clock);

    driver->move(2000);
    next_poll(clock);
    CHECK(driver->get_position() == 2000);
    CHECK(fake.count("{\"req\":{\"cmd\":{\"MOT1\":{\"MOVE_ABS\":{\"STEP\":2000}}}}}") == 1);
    driver->move(3000);
    next_poll(clock);
    CHECK(driver->get_position() == 3000);
    CHECK(fake.count("\"GOTO\"") == 1);  // tried once, never again this session
}

// Falsified by: primalucelab_focuser_driver.cpp set_connected() naming the focuser by MODNAME alone.
TEST_CASE("PrimaLuceLab Focuser Driver - a SESTO SENSO 3 is named by its submodel", "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    fake.set_modname("SESTOSENSO3");
    fake.set_firmware("1.02.04");
    fake.set_submodel("SESTOSENSO3SC");
    auto driver = connected_focuser(fake, clock);
    CHECK(driver->get_name() == "PrimaLuceLab SESTOSENSO3SC");
    CHECK(fake.count("GET_MODEL_SUBMODEL") == 1);

    // An ESATTO is never asked.
    FakePrimaLuceLab esatto;
    auto other = connected_focuser(esatto, clock);
    CHECK(esatto.count("GET_MODEL_SUBMODEL") == 0);
}

// One request a status frame where the unit answers a two-key get (DeviceState inside ConformU's 0.1 s), one a key
// where it does not. Falsified by: primalucelab_protocol_wrapper.cpp get_pair() always sending two requests, or not
// falling back when the unit answers one key.
TEST_CASE("PrimaLuceLab Focuser Driver - a status frame is one request where the unit allows it",
          "[primalucelab][focuser][unit]") {
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    SECTION("a unit that answers both keys") {
        FakePrimaLuceLab fake;
        fake.set_two_key_gets(true);
        auto driver = connected_focuser(fake, clock);
        const int before = fake.count("\"MOT1\"");
        next_poll(clock);
        CHECK(driver->get_position() == 1000);
        CHECK(fake.count("\"MOT1\"") == before + 1);
    }
    SECTION("a unit that answers the first key only") {
        FakePrimaLuceLab fake;
        auto driver = connected_focuser(fake, clock);
        const int before = fake.count("\"MOT1\"");
        next_poll(clock);
        CHECK(driver->get_position() == 1000);
        CHECK(fake.count("\"MOT1\"") == before + 2);
        CHECK(fake.count("{\"POSITION_STEP\":\"\",\"STATUS\":\"\"}") == 1);  // tried once, at connect
    }
}

// Falsified by: focuser_temperature() reading EXT_T on every refill while no probe is plugged in.
TEST_CASE("PrimaLuceLab Focuser Driver - no external probe is looked for on every reading",
          "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    auto driver = connected_focuser(fake, clock);
    for (int i = 0; i < 5; ++i) {
        clock.advance(std::chrono::seconds(3));
        CHECK(driver->get_temperature() == Catch::Approx(18.25));
    }
    CHECK(fake.count("\"EXT_T\"") == 1);
    CHECK(fake.count("\"NTC_T\"") == 6);  // the reading Connect takes (#3620), then one a refill
}

// ESATTO 2 on the fork rig (2026-12-06): a status get came back with its first 65 bytes missing, the read failed and
// DeviceState left IsMoving out (ConformU 0.127 s, "IsMoving was not included"). Falsified by:
// primalucelab_protocol_wrapper.cpp exchange_get_locked() not asking a get again after a reply that is not JSON.
TEST_CASE("PrimaLuceLab Focuser Driver - a garbled reply is asked again", "[primalucelab][focuser][unit]") {
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    for (const bool two_key : {true, false}) {
        FakePrimaLuceLab fake;
        fake.set_two_key_gets(two_key);
        auto driver = connected_focuser(fake, clock);
        next_poll(clock);
        const int before = fake.count("\"POSITION_STEP\"");
        fake.garble_next_reply(65);
        const auto state = driver->get_device_state();
        bool has_is_moving = false;
        for (const auto& s : state) has_is_moving = has_is_moving || s.name == "IsMoving";
        CHECK(has_is_moving);
        CHECK(driver->get_position() == 1000);
        CHECK(fake.count("\"POSITION_STEP\"") == before + 2);  // the garbled get, then the same get again
    }
}

// ESATTO 2 on the fork rig (2026-12-06): one status get during a move was never answered and the position read failed
// after 1 s (ConformU "Move: did not answer"); every other get came back in under 50 ms. Falsified by:
// primalucelab_protocol_wrapper.cpp exchange_get_locked() not asking an unanswered get again.
TEST_CASE("PrimaLuceLab Focuser Driver - an unanswered get is asked again", "[primalucelab][focuser][unit]") {
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    for (const bool two_key : {true, false}) {
        FakePrimaLuceLab fake;
        fake.set_two_key_gets(two_key);
        auto driver = connected_focuser(fake, clock);
        driver->move(1500);
        next_poll(clock);
        const int before = fake.count("\"POSITION_STEP\"");
        fake.drop_next_reply();
        const auto started = std::chrono::steady_clock::now();
        CHECK_NOTHROW(driver->get_position());
        CHECK(std::chrono::steady_clock::now() - started < std::chrono::milliseconds(900));  // not the 1 s wait
        CHECK(fake.count("\"POSITION_STEP\"") == before + 2);
        CHECK(driver->get_connected());
    }
}

// SESTO SENSO 3 SC on the fork rig (2026-12-06): a get answered after the 400 ms first wait was asked again, both
// answers came, and the second was read as the next get's answer (CAL_MAXPOS answered with SWVERS). Falsified by:
// primalucelab_protocol_wrapper.cpp exchange_or_silence_locked() returning a reply that answers another request.
TEST_CASE("PrimaLuceLab Focuser Driver - a late reply to an earlier request is skipped",
          "[primalucelab][focuser][unit]") {
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    FakePrimaLuceLab fake;
    auto driver = connected_focuser(fake, clock);
    clock.advance(std::chrono::seconds(3));
    fake.hold_next_reply(std::chrono::milliseconds(600));  // past the 400 ms first wait: asked twice, answered twice
    CHECK(driver->get_temperature() == Catch::Approx(18.25));
    next_poll(clock);
    CHECK_NOTHROW(driver->get_position());
    CHECK(driver->get_position() == 1000);
    CHECK(driver->get_is_moving() == false);
}

// Falsified by: set_connected() publishing the new unit's identity only after a connect succeeds.
TEST_CASE("PrimaLuceLab Focuser Driver - a failed connect still names the unit it found",
          "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    fake.set_max_position(0);
    fake.set_modname("SESTOSENSO3");
    fake.set_firmware("1.0.3");
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    auto driver = pll::create_primalucelab_focuser(0, fake.slave_path(), clock);
    CHECK_THROWS(driver->set_connected(true));
    CHECK(driver->get_name().find("SESTO") != std::string::npos);
}

// Falsified by: primalucelab_focuser_driver.cpp get_temperature() returning a value when neither sensor reads, or
// halt() and get_temperature() swallowing a failed exchange.
TEST_CASE("PrimaLuceLab Focuser Driver - temperature and halt failures keep their error",
          "[primalucelab][focuser][unit]") {
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    SECTION("no probe and no motor sensor") {
        FakePrimaLuceLab fake;
        fake.set_motor_temperature("NC");
        auto driver = connected_focuser(fake, clock);
        require_alpaca_error([&] { (void)driver->get_temperature(); }, AlpacaError::DriverException);
    }
    SECTION("a pulled cable") {
        FakePrimaLuceLab fake;
        auto driver = connected_focuser(fake, clock);
        fake.unplug();
        clock.advance(std::chrono::seconds(3));  // past the reading Connect took (#3620)
        require_alpaca_error([&] { (void)driver->get_temperature(); }, AlpacaError::NotConnected);
    }
    SECTION("a pulled cable with an external probe plugged in") {
        // EXT_T is read on every reading, so the pulled cable shows on EXT_T, not NTC_T.
        FakePrimaLuceLab fake;
        fake.set_external_temperature("-3.50");
        auto driver = connected_focuser(fake, clock);
        fake.unplug();
        clock.advance(std::chrono::seconds(3));  // past the reading Connect took (#3620)
        require_alpaca_error([&] { (void)driver->get_temperature(); }, AlpacaError::NotConnected);
    }
    SECTION("a refused EXT_T falls back to the motor's NTC_T") {
        FakePrimaLuceLab fake;
        fake.set_motor_temperature("18.25");
        fake.refuse_key("EXT_T");
        auto driver = connected_focuser(fake, clock);
        CHECK(driver->get_temperature() == Catch::Approx(18.25));
    }
    SECTION("a pulled cable during halt") {
        FakePrimaLuceLab fake2;
        auto driver2 = connected_focuser(fake2, clock);
        fake2.unplug();
        require_alpaca_error([&] { driver2->halt(); }, AlpacaError::NotConnected);
    }
}

// Falsified by: primalucelab_focuser_driver.cpp halt() or move() swallowing the NotConnected of a command whose own
// exchange met the hangup (the rethrow in either catch removed).
TEST_CASE("PrimaLuceLab Focuser Driver - a hangup inside the Move or Halt command fails it with NotConnected",
          "[primalucelab][focuser][link-lost]") {
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    FakePrimaLuceLab fake;
    auto driver = connected_focuser(fake, clock);
    // The node is still there when the member starts, so the node check passes it and the command's own exchange
    // finds the loss: the cable pulled while the command is on the wire.
    fake.hang_up_on_next_request();
    SECTION("Move") {
        require_alpaca_error([&] { driver->move(2000); }, AlpacaError::NotConnected);
        CHECK(fake.count("\"GOTO\"") == 1);
    }
    SECTION("Halt") {
        require_alpaca_error([&] { driver->halt(); }, AlpacaError::NotConnected);
        CHECK(fake.count("\"MOT_STOP\"") == 1);
    }
    CHECK_FALSE(driver->get_connected());
    // The exchange's errno text, not the node check's: the loss came from the command.
    CHECK(contains(driver->get_link_fault(), "errno"));
    driver->set_connected(false);
}

// Falsified by: primalucelab_focuser_driver.cpp move() treating an unanswered GOTO as refused, or throwing for a
// refused GOTO while the focuser already stands at the target.
TEST_CASE("PrimaLuceLab Focuser Driver - an unanswered GOTO is watched, a refused one at the target is no error",
          "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    auto driver = connected_focuser(fake, clock);
    fake.garble_next_reply(8);
    REQUIRE_NOTHROW(driver->move(1500));  // no readable "done": the move is watched through the status frame
    for (int i = 0; i < 40 && driver->get_is_moving(); ++i) next_poll(clock);
    CHECK(driver->get_position() == 1500);
    fake.set_goto_refused(true);  // MOVE_ABS then refused too: GOTO is refused, MOVE_ABS is the fallback
    next_poll(clock);
    REQUIRE_NOTHROW(driver->move(1500));  // refused, but already there
}

// Falsified by: primalucelab_focuser_driver.cpp create_primalucelab_focuser_deferred() accepting an empty resolver,
// resolve_primalucelab_by_index() picking a port outside the scan, or ALPACA_EXPOSE_CONNECT_ERROR() removed.
TEST_CASE("PrimaLuceLab Focuser Driver - factories, the index resolver and the reason an asynchronous Connect failed",
          "[primalucelab][focuser][unit]") {
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    require_alpaca_error([&] { (void)pll::create_primalucelab_focuser_deferred(0, {}, clock); },
                         AlpacaError::InvalidValue);
    auto driver = pll::create_primalucelab_focuser_deferred(
        0,
        []() -> pll::PrimaLuceConnectionConfig {
            throw alpacacore::AlpacaException("no unit here", AlpacaError::NotConnected);
        },
        clock);
    driver->connect();
    for (int i = 0; i < 200 && driver->get_connecting(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    CHECK(driver->get_last_connect_error().find("no unit here") != std::string::npos);
    (void)driver->get_connecting_error();

    alpacacore::test::FakeUsbSerialTree tree;
    FakePrimaLuceLab unit;
    tree.add_linked_port("ttyUSB0", unit.slave_path(), "10c4", "Silicon Labs", "CP2102N USB to UART Bridge Controller");
    CHECK(pll::resolve_primalucelab_by_index(0, tree.roots()).serial_port ==
          std::filesystem::canonical(unit.slave_path()).string());
    require_alpaca_error([&] { (void)pll::resolve_primalucelab_by_index(1, tree.roots()); }, AlpacaError::InvalidValue);
    alpacacore::test::FakeUsbSerialTree empty;
    require_alpaca_error([&] { (void)pll::resolve_primalucelab_by_index(0, empty.roots()); },
                         AlpacaError::NotConnected);
    auto by_index = pll::create_primalucelab_focuser_by_index(0, 0, clock);
    CHECK(by_index->get_device_type() == alpacacore::DeviceType::Focuser);
}

// Falsified by: primalucelab_protocol_wrapper.cpp enumerate_primalucelab_ports() probing a port another device
// holds, probing the port of a connected PrimaLuceLab session, or counting a unit whose MODNAME it does not drive.
TEST_CASE("PrimaLuceLab scan - finds units by by-id name and raw node, counts a session's port without a probe",
          "[primalucelab][focuser][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakePrimaLuceLab by_id_unit;
    FakePrimaLuceLab raw_unit;
    FakePrimaLuceLab foreign;  // a PrimaLuceLab unit this vendor does not drive
    foreign.set_modname("GIOTTO");
    FakePrimaLuceLab session;  // an open session holds it: counted, never probed
    FakePrimaLuceLab held;     // another device's link: never opened
    FakePrimaLuceLab mute;     // a CP210x that never answers
    mute.set_silent(true);
    FakePrimaLuceLab marked;  // answers with markers and a firmware warning line first
    marked.set_markers(true);
    marked.set_err_lines(true);
    FakePrimaLuceLab garbled;  // answers MODNAME with a line that is no reply
    garbled.garble_next_reply(10);
    const char* cp210x = "Silicon Labs";
    const char* bridge = "CP2102N USB to UART Bridge Controller";
    tree.add_linked_port("ttyUSB4", by_id_unit.slave_path(), "10c4", cp210x, bridge,
                         "usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_A1-if00-port0");
    tree.add_linked_port("ttyUSB12", raw_unit.slave_path(), "10c4", cp210x, bridge);
    tree.add_linked_port("ttyUSB2", foreign.slave_path(), "10c4", cp210x, bridge);
    tree.add_linked_port("ttyUSB3", session.slave_path(), "10c4", cp210x, bridge);
    tree.add_linked_port("ttyUSB5", held.slave_path(), "10c4", cp210x, bridge);
    tree.add_linked_port("ttyUSB6", mute.slave_path(), "10c4", cp210x, bridge);
    tree.add_linked_port("ttyACM0", marked.slave_path(), "10c4", cp210x, bridge);
    tree.add_linked_port("ttyUSB7", garbled.slave_path(), "10c4", cp210x, bridge);
    tree.add_port("ttyUSB8", "0403", "FTDI", "FT232R USB UART", "usb-FTDI_FT232R_UART_B2-if00-port0");  // no token
    tree.add_port("ttyUSB9", "10c4", cp210x, bridge);  // a plain file: the probe cannot open it
    tree.add_by_id_link("usb-Silicon_Labs_gone-if00-port0", (tree.dev() / "ttyUSB_gone").string());  // dangling

    auto link = pll::PrimaLuceLink::acquire({session.slave_path()});
    auto other_claim =
        alpacacore::util::SerialPortClaim::acquire(held.slave_path(), alpacacore::util::SerialClaimKind::Link, "Other");
    REQUIRE(other_claim.held());

    const auto ports = pll::enumerate_primalucelab_ports(tree.roots());
    const auto canonical = [](const std::string& path) { return std::filesystem::canonical(path).string(); };
    std::vector<std::string> found;
    for (const auto& p : ports) found.push_back(p.port_path + "|" + p.modname);
    INFO(found.size());
    CHECK(std::count(found.begin(), found.end(), canonical(by_id_unit.slave_path()) + "|ESATTO2") == 1);
    CHECK(std::count(found.begin(), found.end(), canonical(raw_unit.slave_path()) + "|ESATTO2") == 1);
    CHECK(std::count(found.begin(), found.end(), canonical(session.slave_path()) + "|") == 1);
    CHECK(std::count(found.begin(), found.end(), canonical(marked.slave_path()) + "|ESATTO2") == 1);
    CHECK(std::count(found.begin(), found.end(), canonical(garbled.slave_path()) + "|ESATTO2") == 1);  // 2nd try
    CHECK(ports.size() == 5);
    CHECK(held.count("MODNAME") == 0);
    link.reset();
    pll::reset_primalucelab_link_registry_for_testing();
}

// Falsified by: primalucelab_focuser_driver.cpp move() returning without an error when the unit refused both GOTO
// and MOVE_ABS while the focuser stands elsewhere.
TEST_CASE("PrimaLuceLab Focuser Driver - a move refused by both commands is an error away from the target",
          "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    auto driver = connected_focuser(fake, clock);
    fake.set_goto_refused(true);
    fake.refuse_key("MOVE_ABS");
    require_alpaca_error([&] { driver->move(2500); }, AlpacaError::DriverException);
    next_poll(clock);
    CHECK_FALSE(driver->get_is_moving());
}

// Decision 0009 rule 3 (#3251): the stamp is set at the loss, a second failure while lost does not move it, and the
// next Connect clears it. Each Connect here gets a fresh fake behind the same path. The ARCO of the same unit holds
// its own stamp: it stamps when it finds the shared session lost.
// Falsified by: primalucelab_session.h:LossStamp::~LossStamp delete the session.note_if_lost() call (no stamp at the
// loss); the (void)session_.consume_link_lost_at() call in primalucelab_focuser_driver.cpp or
// primalucelab_rotator_driver.cpp set_connected() (the stamp survives the Connect).
TEST_CASE("PrimaLuceLab - a lost link is stamped once on the task clock and the next Connect clears it",
          "[primalucelab][focuser][rotator][link-lost]") {
    const auto one = std::chrono::seconds(1);
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);  // a move right after an arrival sleeps on it (#3600)
    FakePrimaLuceLab first;
    FakePrimaLuceLab second;
    FakePrimaLuceLab third;
    for (FakePrimaLuceLab* f : {&first, &second, &third}) f->set_arco_enabled(true);
    alpacacore::test::ReplugPort port(first);
    auto driver = pll::create_primalucelab_focuser(0, port.path.string(), clock);
    auto rotator = pll::create_primalucelab_rotator(0, port.path.string(), clock);
    driver->set_connected(true);
    rotator->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(rotator->get_connected());
    CHECK_FALSE(pll::consume_primalucelab_focuser_link_lost_at_for_testing(*driver).has_value());  // live: no stamp

    clock.advance(one);
    const auto lost_at = clock.now();
    first.unplug();
    require_alpaca_error([&] { driver->move(2000); }, AlpacaError::NotConnected);
    clock.advance(10 * one);
    require_alpaca_error([&] { driver->halt(); }, AlpacaError::NotConnected);  // fails again, lost
    CHECK(pll::consume_primalucelab_focuser_link_lost_at_for_testing(*driver) == lost_at);
    // The ARCO shares the session but not the stamp: it stamps when it first finds the session lost.
    CHECK_FALSE(rotator->get_connected());
    CHECK(pll::consume_primalucelab_rotator_link_lost_at_for_testing(*rotator) == clock.now());

    port.replug(second);
    driver->set_connected(true);
    rotator->set_connected(true);
    REQUIRE(driver->get_connected());
    clock.advance(one);
    second.unplug();
    require_alpaca_error([&] { driver->halt(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { rotator->halt(); }, AlpacaError::NotConnected);
    port.replug(third);
    driver->set_connected(true);  // the stamps of the second loss are still held: each Connect consumes its own
    rotator->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(rotator->get_connected());
    CHECK_FALSE(pll::consume_primalucelab_focuser_link_lost_at_for_testing(*driver).has_value());
    CHECK_FALSE(pll::consume_primalucelab_rotator_link_lost_at_for_testing(*rotator).has_value());
    driver->set_connected(false);
    rotator->set_connected(false);
    pll::reset_primalucelab_link_registry_for_testing();
}

// Issue #3922: a Halt could send its MOT_STOP ahead of a GOTO that was still waiting, and the focuser then moved.
// Falsified by: primalucelab_focuser_driver.cpp move() dropping its motion_generation_ check, reading the generation
// after initiator_mutex_ or after the arrival-quiet sleep, or halt() or teardown_locked() not counting it up (GOTO goes
// out).
TEST_CASE("PrimaLuceLab Focuser Driver - a Halt or a Disconnect cancels a move that was not sent yet",
          "[primalucelab][focuser][unit][halt-race]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);
    fake.set_focuser_polls(0);
    auto driver = connected_focuser(fake, clock);
    auto arco = pll::create_primalucelab_rotator(0, fake.slave_path(), clock);
    arco->set_connected(true);  // keeps the session open, so only the focuser's own check can stop the move
    auto& seams = pll::seams_for_testing(*driver);
    int gotos = 0;
    SECTION("Halt while the move waits for another move") {
        seams.move_before_lock.set([&] { driver->halt(); });
        require_alpaca_error([&] { driver->move(5000); }, AlpacaError::InvalidOperation);
        CHECK_FALSE(driver->get_is_moving());
    }
    SECTION("Halt before the move has the wire") {
        seams.move_before_send.set([&] { driver->halt(); });
        require_alpaca_error([&] { driver->move(5000); }, AlpacaError::InvalidOperation);
        CHECK_FALSE(driver->get_is_moving());
    }
    SECTION("Halt while the move waits out the last arrival") {
        driver->move(3000);
        next_poll(clock);
        REQUIRE_FALSE(driver->get_is_moving());
        gotos = 1;
        clock.set_before_sleep([&] { driver->halt(); });
        require_alpaca_error([&] { driver->move(5000); }, AlpacaError::InvalidOperation);
        clock.set_before_sleep({});
        CHECK(driver->get_position() == 3000);
    }
    SECTION("Disconnect") {
        seams.move_before_send.set([&] { driver->set_connected(false); });
        require_alpaca_error([&] { driver->move(5000); }, AlpacaError::NotConnected);
    }
    SECTION("Disconnect and Connect") {
        seams.move_before_send.set([&] {
            driver->set_connected(false);
            driver->set_connected(true);
        });
        require_alpaca_error([&] { driver->move(5000); }, AlpacaError::InvalidOperation);
    }
    CHECK(fake.count("\"GOTO\"") == gotos);

    seams.move_before_lock.set({});
    seams.move_before_send.set({});
    if (!driver->get_connected()) driver->set_connected(true);
    driver->move(6000);  // the next move is not affected
    CHECK(fake.count("\"GOTO\":6000") == 1);
    CHECK(fake.focuser_position() == 6000);
}

// Falsified by: primalucelab_focuser_driver.cpp halt() counting motion_generation_ up only after its MOT_STOP, or
// primalucelab_protocol_wrapper.cpp focuser_goto() sending MOVE_ABS without before_send (the focuser ends at 5000).
TEST_CASE("PrimaLuceLab Focuser Driver - a Halt between a refused GOTO and its MOVE_ABS stops the second command",
          "[primalucelab][focuser][unit][halt-race]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);
    fake.set_focuser_polls(0);
    fake.set_goto_refused(true);
    auto driver = connected_focuser(fake, clock);
    auto held = std::make_shared<alpacacore::test::Latch>();
    fake.hold_reply_to("\"GOTO\"", held);
    alpacacore::test::Latch halting;
    pll::seams_for_testing(*driver).halt_before_stop.set([&] { halting.block(); });
    auto move =
        std::async(std::launch::async, [&] { return alpacacore::test::error_code_of([&] { driver->move(5000); }); });
    const bool sent = held->wait_entered();
    auto halt = std::async(std::launch::async, [&] { driver->halt(); });
    const bool cancelled = halting.wait_entered();
    held->release();
    const int code = move.get();
    halting.release();
    halt.get();
    REQUIRE(sent);
    REQUIRE(cancelled);
    CHECK(code == static_cast<int>(AlpacaError::InvalidOperation));
    CHECK(fake.count("\"MOVE_ABS\"") == 0);
    CHECK(fake.count("\"MOT_STOP\"") == 1);
    CHECK(fake.focuser_position() == 1000);
}

// A Halt has to cancel a waiting move before it asks for the wire itself, or the move goes out first.
// Falsified by: primalucelab_focuser_driver.cpp or primalucelab_rotator_driver.cpp halt() calling
// lose_link_if_fault_stale() with no stale fault (it waits for the I/O lock, and the seam is not reached).
TEST_CASE("PrimaLuceLab - a Halt cancels a waiting move while another exchange has the wire",
          "[primalucelab][focuser][rotator][unit][halt-race]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);
    auto focuser = connected_focuser(fake, clock);
    auto arco = pll::create_primalucelab_rotator(0, fake.slave_path(), clock);
    arco->set_connected(true);
    const bool of_focuser = GENERATE(true, false);
    CAPTURE(of_focuser);
    alpacacore::test::Latch halting;
    pll::seams_for_testing(*focuser).halt_before_stop.set([&] { halting.block(); });
    pll::seams_for_testing(*arco).halt_before_stop.set([&] { halting.block(); });
    auto held = std::make_shared<alpacacore::test::Latch>();
    fake.hold_reply_to("\"NTC_T\"", held);
    clock.advance(std::chrono::seconds(3));  // past the temperature cache
    auto reader = std::async(std::launch::async, [&] {
        return alpacacore::test::error_code_of([&] { static_cast<void>(focuser->get_temperature()); });
    });
    const bool busy = held->wait_entered();
    auto halt = std::async(std::launch::async, [&] {
        if (of_focuser) {
            focuser->halt();
        } else {
            arco->halt();
        }
    });
    const bool cancelled = halting.wait_entered(std::chrono::seconds(5));
    held->release();
    halting.release();
    REQUIRE(busy);
    CHECK(cancelled);
    // The held read still got its reply: the Halt was at its stop before that read timed out and left the wire.
    CHECK(reader.get() == 0);
    halt.get();
    CHECK(fake.count("\"MOT_STOP\"") == 1);
}

// Issue #3922: a refused Move dropped the target of the move it was meant to replace, so a miss of that one was not
// raised.
// Falsified by: primalucelab_focuser_driver.cpp move() not putting `replaced` back on a refusal.
TEST_CASE("PrimaLuceLab Focuser Driver - a refused superseding move leaves the earlier one judged",
          "[primalucelab][focuser][unit][missed-target]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);
    fake.set_start_delay_polls(1 << 20);  // the motor never starts
    auto driver = connected_focuser(fake, clock);
    std::string message;
    SECTION("a move under way") {
        driver->move(5000);
        fake.refuse_key("GOTO");
        fake.refuse_key("MOVE_ABS");
        require_alpaca_error([&] { driver->move(7000); }, AlpacaError::DriverException);
        CHECK(driver->get_is_moving());  // still the start hold of the first move
        clock.advance(std::chrono::milliseconds(2100));
        CHECK(driver->get_is_moving());  // its settle window
        clock.advance(std::chrono::milliseconds(1600));
        CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_is_moving(); }, &message) ==
              static_cast<int>(AlpacaError::DriverException));
        CHECK(message == "Focuser stopped at 1000, 4000 steps from the target 5000");
    }
    SECTION("the wait for the position after a Halt") {
        driver->move(5000);
        driver->halt();
        fake.refuse_key("GOTO");
        fake.refuse_key("MOVE_ABS");
        require_alpaca_error([&] { driver->move(7000); }, AlpacaError::DriverException);
        CHECK(driver->get_is_moving());
        clock.advance(std::chrono::milliseconds(600));
        CHECK_FALSE(driver->get_is_moving());
    }
    SECTION("a Halt while the refusal is on its way ends the earlier move") {
        driver->move(5000);
        fake.refuse_key("GOTO");
        fake.refuse_key("MOVE_ABS");
        auto held = std::make_shared<alpacacore::test::Latch>();
        // The first MOVE_ABS is refused and answered late, after the Halt has counted itself.
        fake.hold_reply_to("\"MOVE_ABS\"", held);
        alpacacore::test::Latch halting;
        pll::seams_for_testing(*driver).halt_before_stop.set([&] { halting.block(); });
        auto move = std::async(std::launch::async,
                               [&] { return alpacacore::test::error_code_of([&] { driver->move(7000); }); });
        const bool sent = held->wait_entered();
        auto halt = std::async(std::launch::async, [&] { driver->halt(); });
        const bool halted = halting.wait_entered();
        held->release();
        CHECK(move.get() == static_cast<int>(AlpacaError::DriverException));
        halting.release();
        halt.get();
        REQUIRE(sent);
        REQUIRE(halted);
        for (int i = 0; i < 40; ++i) {
            next_poll(clock);
            REQUIRE_NOTHROW(driver->get_is_moving());
        }
        CHECK_FALSE(driver->get_is_moving());
    }
}

// Issue #3922: a failed write read as an unanswered command, so the Move returned and IsMoving read true.
TEST_CASE("PrimaLuceLab Focuser Driver - a Move or a Halt that was never written throws, and no move starts",
          "[primalucelab][focuser][unit]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    auto driver = connected_focuser(fake, clock);
    SECTION("Move at rest") {
        const alpacacore::test::RefusedWrite refused("\"GOTO\"");
        require_alpaca_error([&] { driver->move(5000); }, AlpacaError::DriverException);
        CHECK_FALSE(driver->get_is_moving());
    }
    SECTION("Move over an earlier move") {
        fake.set_start_delay_polls(1 << 20);  // the motor never starts
        driver->move(5000);
        const alpacacore::test::RefusedWrite refused("\"GOTO\"");
        require_alpaca_error([&] { driver->move(7000); }, AlpacaError::DriverException);
        CHECK(driver->get_is_moving());  // the start hold of the first move, which is still judged:
        clock.advance(std::chrono::milliseconds(2100));
        CHECK(driver->get_is_moving());
        clock.advance(std::chrono::milliseconds(1600));
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_is_moving(); }, &message) ==
              static_cast<int>(AlpacaError::DriverException));
        CHECK(message == "Focuser stopped at 1000, 4000 steps from the target 5000");
    }
    SECTION("Halt") {
        const alpacacore::test::RefusedWrite refused("\"MOT_STOP\"");
        require_alpaca_error([&] { driver->halt(); }, AlpacaError::DriverException);
    }
    CHECK(driver->get_connected());
}

// Falsified by: primalucelab_focuser_driver.cpp seams_for_testing() casting without a check.
TEST_CASE("PrimaLuceLab Focuser Driver - the test seams refuse another vendor's focuser",
          "[primalucelab][focuser][unit]") {
    alpacacore::test::ForeignFocuser other;
    CHECK_THROWS_AS(pll::seams_for_testing(other), std::bad_cast);
}

// Issue #3922: a Connect that came while the last holder was closing the shared port met this service's own claim on it
// and was refused with "already in use".
// Falsified by: shared_link_registry.h free_locked() not looking at open_id (the Connect is refused).
TEST_CASE("PrimaLuceLab session - a Connect while the last holder closes the port waits and connects",
          "[primalucelab][focuser][unit][close-race]") {
    FakePrimaLuceLab fake;
    FakeTaskClock clock;
    auto leaving = pll::create_primalucelab_focuser(0, fake.slave_path(), clock);
    auto arriving = pll::create_primalucelab_rotator(0, fake.slave_path(), clock);
    leaving->set_connected(true);
    auto& seams = pll::primalucelab_link_registry_seams_for_testing();
    std::atomic<bool> waits{false};
    seams.waiting.set([&] { waits.store(true); });
    std::string message;
    std::future<int> code;
    seams.closing.set([&] {
        seams.closing.set({});
        code = std::async(std::launch::async, [&] {
            return alpacacore::test::error_code_of([&] { arriving->set_connected(true); }, &message);
        });
        (void)alpacacore::test::wait_until(
            [&] { return waits.load() || code.wait_for(std::chrono::seconds(0)) == std::future_status::ready; });
    });
    leaving->set_connected(false);
    REQUIRE(code.valid());
    CHECK(code.get() == 0);
    seams.waiting.set({});
    CHECK(message.empty());
    CHECK(arriving->get_connected());
    CHECK(fake.handshakes() == 2);
    arriving->set_connected(false);
}
