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

// The iOptron iFR rotator (CAA) half over FakeIoptronIfr (fake_ioptron_ifr.h). The fake models the frame the
// firmware reports, measured on an iFR 3" on 2026-11-03: Position = mechanical + offset, mirrored to
// 360 - (mechanical + offset) when reversed, and a :RY sent while reversed storing an offset that does not
// match the mirrored frame. Cases 3 and 4 come from the contract sweep entry (ifr_rotator).

#include <alpacacore/rotator_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/vendor/ioptron/ioptron_ifr_focuser_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_ifr_rotator_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <typeinfo>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_ioptron_ifr.h"
#include "fake_task_clock.h"
#include "foreign_driver_stubs.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::FakeIoptronIfr;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
namespace ifr = alpacacore::vendor::ioptron;

constexpr auto kPastTtl = std::chrono::milliseconds(150);
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

std::unique_ptr<alpacacore::RotatorDriver> connected_rotator(FakeIoptronIfr& fake, FakeTaskClock& clock) {
    auto driver = ifr::create_ifr_rotator(0, fake.slave_path(), "ifr3", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    return driver;
}

void next_poll(FakeTaskClock& clock) { clock.advance(kPastTtl); }

// Polls until the move is over (each poll past the cache); the fake's move takes a few polls.
void settle(alpacacore::RotatorDriver& d, FakeTaskClock& clock) {
    for (int i = 0; i < 20 && d.get_is_moving(); ++i) next_poll(clock);
    REQUIRE_FALSE(d.get_is_moving());
    next_poll(clock);
}

// How long a case watches for a command that must not reach the wire yet.
constexpr auto kMustNotHappen = std::chrono::milliseconds(150);

// The commands that are not status reads, in wire order.
std::vector<std::string> writes(const FakeIoptronIfr& fake) {
    auto cmds = fake.commands();
    cmds.erase(std::remove_if(cmds.begin(), cmds.end(),
                              [](const std::string& c) { return c.rfind(":R", 0) != 0 || c == ":RI#"; }),
               cmds.end());
    return cmds;
}

}  // namespace

TEST_CASE("iOptron iFR Rotator Driver - Defaults", "[ioptron][ifr][rotator][unit]") {
    auto driver = ifr::create_ifr_rotator(0, "/dev/ttyUSB0");

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Rotator);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "iOptron iFR 3\" Rotator");
    CHECK(driver->get_can_reverse() == true);
    CHECK(ifr::create_ifr_rotator(0, "/dev/ttyUSB0", "ifr2")->get_name() == "iOptron iFR 2\" Rotator");
}

TEST_CASE("iOptron iFR Rotator Driver - Device metadata", "[ioptron][ifr][rotator][unit]") {
    auto driver = ifr::create_ifr_rotator(3, "/dev/ttyUSB0");

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "iOptron iFR 3\" focuser-rotator, rotator (CAA)");
    CHECK(driver->get_driver_info() == "AlpacaCore iOptron iFR Rotator Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "IOPTRON_IFR_ROTATOR_3");
}

TEST_CASE("iOptron iFR Rotator Driver - Device specifics once connected", "[ioptron][ifr][rotator][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto driver = connected_rotator(fake, clock);

    CHECK(driver->get_step_size() == Catch::Approx(0.004));
    CHECK(driver->get_position() == Catch::Approx(35.0));
    CHECK(driver->get_mechanical_position() == Catch::Approx(35.0));
    CHECK(driver->get_reverse() == false);
    CHECK(driver->get_device_firmware() == std::optional<std::string>("260324"));

    std::vector<std::string> names;
    for (const auto& s : driver->get_device_state()) names.push_back(s.name);
    CHECK(names == std::vector<std::string>{"IsMoving", "MechanicalPosition", "Position", "TimeStamp"});
}

TEST_CASE("iOptron iFR Rotator Driver - Value range validation", "[ioptron][ifr][rotator][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto driver = connected_rotator(fake, clock);

    require_alpaca_error([&] { driver->move_absolute(kNaN); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->move_mechanical(std::numeric_limits<double>::infinity()); },
                         AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->move(kNaN); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->sync(kNaN); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_target_position(kNaN); }, AlpacaError::InvalidValue);
    CHECK(fake.count(":RM") == 0);
    CHECK(fake.count(":RY") == 0);

    // An angle outside 0..360 is wrapped, as the ConformU-validated rotators do.
    fake.set_rotator_polls(0);
    driver->move_absolute(370.0);
    CHECK(fake.count(":RM003600000#") == 1);  // 10 degrees
    settle(*driver, clock);
    CHECK(driver->get_position() == Catch::Approx(10.0));

    // InvalidValue precedes NotConnected.
    auto offline = ifr::create_ifr_rotator(0, "/dev/ttyUSB0");
    require_alpaca_error([&] { offline->move_absolute(kNaN); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { offline->move_absolute(10.0); }, AlpacaError::NotConnected);
}

TEST_CASE("iOptron iFR Rotator Driver - State machine", "[ioptron][ifr][rotator][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.set_rotator_polls(2);
    auto driver = connected_rotator(fake, clock);

    CHECK(driver->get_is_moving() == false);
    CHECK(driver->get_target_position() == 0.0);  // no move commanded yet

    driver->move_absolute(90.0);
    CHECK(driver->get_target_position() == Catch::Approx(90.0));
    CHECK(driver->get_is_moving() == true);
    next_poll(clock);
    CHECK(driver->get_is_moving() == false);
    CHECK(driver->get_position() == Catch::Approx(90.0));

    SECTION("the hold keeps IsMoving true until the motor starts") {
        fake.set_start_delay_polls(2);
        driver->move_absolute(120.0);
        CHECK(driver->get_is_moving() == true);  // still at 90: the hold answers
        CHECK(driver->get_position() == Catch::Approx(90.0));
        next_poll(clock);
        CHECK(driver->get_is_moving() == true);
        settle(*driver, clock);
        CHECK(driver->get_position() == Catch::Approx(120.0));
    }

    SECTION("Halt stops the move and ends the hold") {
        fake.set_start_delay_polls(1 << 20);
        driver->move_absolute(200.0);
        driver->halt();
        CHECK(fake.count(":RQ#") == 1);
        CHECK(driver->get_is_moving() == false);
        CHECK(driver->get_position() == Catch::Approx(90.0));
    }

    SECTION("Move is relative to the current Position and wraps") {
        driver->move(300.0);
        settle(*driver, clock);
        CHECK(driver->get_position() == Catch::Approx(30.0));
        CHECK(driver->get_target_position() == Catch::Approx(30.0));
    }
}

TEST_CASE("iOptron iFR Rotator Driver - arrival clears the hold at the angular seam and tolerance",
          "[ioptron][ifr][rotator][unit]") {
    struct Scenario {
        double target;
        double reported_position;
        bool arrived;
    };
    constexpr std::array cases{Scenario{0.0, 359.99, true}, Scenario{359.99, 0.0, true},  Scenario{0.0, 0.02, true},
                               Scenario{45.0, 44.99, true}, Scenario{20.0, 200.0, false}, Scenario{200.0, 20.0, false}};
    const auto scenario = GENERATE(0, 1, 2, 3, 4, 5);
    CAPTURE(scenario);
    const auto& sample = cases[scenario];
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto driver = connected_rotator(fake, clock);

    driver->move_absolute(sample.target);
    fake.set_rotator_mechanical(sample.reported_position);
    CHECK(driver->get_is_moving() == !sample.arrived);
    if (!sample.arrived) {
        next_poll(clock);
        fake.set_rotator_mechanical(sample.target);
        CHECK_FALSE(driver->get_is_moving());
    }

    // A later stationary sample away from the target must not resurrect the startup hold.
    next_poll(clock);
    fake.set_rotator_mechanical(5.0);
    CHECK_FALSE(driver->get_is_moving());
}

TEST_CASE("iOptron iFR Rotator Driver - a target just below 360 degrees uses the final wire step",
          "[ioptron][ifr][rotator][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto driver = connected_rotator(fake, clock);

    driver->move_absolute(std::nextafter(360.0, 0.0));
    CHECK(fake.count(":RM129599999#") == 1);
}

TEST_CASE("iOptron iFR Rotator Driver - a truncated firmware reply leaves the version unavailable",
          "[ioptron][ifr][rotator][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.override_reply(":FW1#", "ABCDEFx#");
    auto driver = connected_rotator(fake, clock);

    CHECK_FALSE(driver->get_device_firmware().has_value());
    CHECK(driver->get_mechanical_position() == Catch::Approx(35.0));
}

TEST_CASE("iOptron iFR Rotator Driver - Unsupported members", "[ioptron][ifr][rotator][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto driver = connected_rotator(fake, clock);

    // Every IRotatorV4 member is implemented; the vendor-only commands are not reachable through pass-through.
    require_alpaca_error([&] { driver->command_blind(":RT4#", true); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->command_string(":RG#", true); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->action("SetSize", "30"); }, AlpacaError::ActionNotImplemented);
    CHECK(fake.count(":RT") == 0);
}

TEST_CASE("iOptron iFR Rotator Driver - Sync is stored in the device", "[ioptron][ifr][rotator][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto driver = connected_rotator(fake, clock);

    driver->sync(100.0);
    CHECK(fake.count(":RY036000000#") == 1);
    CHECK(fake.rotator_offset() == Catch::Approx(65.0));
    next_poll(clock);
    CHECK(driver->get_position() == Catch::Approx(100.0));
    CHECK(driver->get_mechanical_position() == Catch::Approx(35.0));  // Sync moves nothing
    CHECK(driver->get_target_position() == Catch::Approx(100.0));

    // A reconnect reads the offset back from the device: nothing kept in the driver.
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(driver->get_position() == Catch::Approx(100.0));

    // MoveMechanical goes to a physical angle whatever the offset.
    fake.set_rotator_polls(0);
    driver->move_mechanical(90.0);
    settle(*driver, clock);
    CHECK(driver->get_mechanical_position() == Catch::Approx(90.0));
    CHECK(driver->get_position() == Catch::Approx(155.0));
}

TEST_CASE("iOptron iFR Rotator Driver - Reverse mirrors Position, not the mechanical angle",
          "[ioptron][ifr][rotator][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.set_rotator_polls(0);
    auto driver = connected_rotator(fake, clock);

    driver->set_reverse(true);
    CHECK(fake.count(":RR0#") == 1);
    CHECK(driver->get_reverse() == true);
    CHECK(driver->get_position() == Catch::Approx(325.0));
    CHECK(driver->get_mechanical_position() == Catch::Approx(35.0));

    SECTION("Sync while reversed lands on the requested Position") {
        // The firmware's own :RY is wrong while reversed, so the driver syncs in the normal frame.
        driver->sync(100.0);
        const auto cmds = fake.commands();
        // ... :RR1#, :RY<mirror of 100 = 260>#, :RR0#
        REQUIRE(cmds.size() >= 3);
        CHECK(cmds[cmds.size() - 3] == ":RR1#");
        CHECK(cmds[cmds.size() - 2] == ":RY093600000#");
        CHECK(cmds[cmds.size() - 1] == ":RR0#");
        next_poll(clock);
        CHECK(driver->get_reverse() == true);
        CHECK(driver->get_position() == Catch::Approx(100.0));
        CHECK(driver->get_mechanical_position() == Catch::Approx(35.0));
    }

    SECTION("MoveMechanical while reversed goes to the physical angle") {
        driver->sync(100.0);  // At 35° mechanical this establishes a nonzero offset in the reversed frame.
        driver->move_mechanical(90.0);
        settle(*driver, clock);
        CHECK(driver->get_mechanical_position() == Catch::Approx(90.0));
        CHECK(driver->get_position() == Catch::Approx(45.0));
    }

    SECTION("Reverse back restores the normal frame") {
        driver->set_reverse(false);
        CHECK(driver->get_position() == Catch::Approx(35.0));
    }
}

TEST_CASE("iOptron iFR Rotator Driver - a unit that stops answering faults, then loses the link",
          "[ioptron][ifr][rotator][link-lost]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto rotator = connected_rotator(fake, clock);
    auto focuser = ifr::create_ifr_focuser(0, fake.slave_path(), "ifr3", clock);
    focuser->set_connected(true);

    // Decision 0009 rule 1 on the rotator's own :RI# reads.
    fake.set_silent(true);
    for (int i = 0; i < 3; ++i) {
        next_poll(clock);
        require_alpaca_error([&] { (void)rotator->get_position(); }, AlpacaError::DriverException);
    }
    CHECK(rotator->get_connected());
    const auto fault = rotator->get_link_fault();
    REQUIRE_FALSE(fault.empty());
    // Every write is refused while the fault stands: none may read as done on a silent ack.
    require_alpaca_error([&] { rotator->move_absolute(90.0); }, AlpacaError::DriverException);
    require_alpaca_error([&] { rotator->set_reverse(true); }, AlpacaError::DriverException);

    // Rule 2: past the staleness bound the next refused write loses the link for both devices.
    clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    require_alpaca_error([&] { rotator->move_absolute(90.0); }, AlpacaError::NotConnected);
    CHECK_FALSE(rotator->get_connected());
    CHECK_FALSE(focuser->get_connected());
    CHECK(rotator->get_link_fault() ==
          "iOptron iFR rotator gave no good status reply for 30 s (" + fault + "); Connect again when it answers");
    CHECK(rotator->get_link_fault() == focuser->get_link_fault());

    fake.set_silent(false);
    rotator->set_connected(true);
    CHECK(rotator->get_connected());
    CHECK(rotator->get_link_fault().empty());
    CHECK(fake.handshakes() == 2);
    rotator->set_connected(false);
    focuser->set_connected(false);
}

TEST_CASE("iOptron iFR Rotator Driver - a refused Reverse or move or Sync is a DriverException and holds nothing",
          "[ioptron][ifr][rotator][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto d = connected_rotator(fake, clock);
    CHECK(d->get_target_position() == 0.0);  // no target until a move or a Sync names one
    std::string message;

    fake.override_reply(":RR", "0");
    CHECK(alpacacore::test::error_code_of([&] { d->set_reverse(true); }, &message) ==
          static_cast<int>(AlpacaError::DriverException));
    CHECK(message == "The iFR rotator refused the Reverse change");

    fake.override_reply(":RM", "0");
    CHECK(alpacacore::test::error_code_of([&] { d->move_absolute(90.0); }, &message) ==
          static_cast<int>(AlpacaError::DriverException));
    CHECK(message.rfind("The iFR rotator refused the move to 90", 0) == 0);
    CHECK_FALSE(d->get_is_moving());  // the refusal cleared the move hold

    fake.override_reply(":RY", "0");
    CHECK(alpacacore::test::error_code_of([&] { d->sync(10.0); }, &message) ==
          static_cast<int>(AlpacaError::DriverException));
    CHECK(message == "The iFR rotator refused the Sync");

    std::vector<std::string> warnings;
    {
        const alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Warn,
            [&](auto, std::string_view warning) { warnings.emplace_back(warning); });
        REQUIRE_NOTHROW(d->halt());
        CHECK(warnings.empty());
        fake.override_reply(":RQ#", "0");  // a refused stop is logged; Halt itself succeeds
        REQUIRE_NOTHROW(d->halt());
    }
    CHECK(warnings == std::vector<std::string>{"iFR rotator refused :RQ# (Halt)"});
    CHECK(fake.count(":RQ#") == 2);
    d->set_connected(false);
}

TEST_CASE("iOptron iFR Rotator Driver - a reversed Sync refused its direction change or its restore fails",
          "[ioptron][ifr][rotator][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.set_rotator_reversed(true);
    auto d = connected_rotator(fake, clock);
    std::string message;

    fake.override_reply(":RR1#", "0");  // the switch to the normal frame is refused: no :RY is sent
    CHECK(alpacacore::test::error_code_of([&] { d->sync(20.0); }, &message) ==
          static_cast<int>(AlpacaError::DriverException));
    CHECK(message == "The iFR rotator refused the direction change Sync needs");
    CHECK(fake.count(":RY") == 0);

    std::vector<std::string> errors;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Error,
                                             [&](auto, std::string_view error) { errors.emplace_back(error); });
    fake.override_reply(":RY", "0");
    CHECK(alpacacore::test::error_code_of([&] { d->sync(20.0); }, &message) ==
          static_cast<int>(AlpacaError::DriverException));
    CHECK(message == "The iFR rotator refused the Sync");
    CHECK(d->get_reverse());
    CHECK(errors.empty());
    CHECK(fake.count(":RR0#") == 1);

    // Issue #3922: the restore is refused, so every later angle would be the mirrored one. The Sync fails, and Reverse
    // reads as the unit is.
    fake.override_reply(":RR0#", "0");
    CHECK(alpacacore::test::error_code_of([&] { d->sync(20.0); }, &message) ==
          static_cast<int>(AlpacaError::DriverException));
    CHECK(message == "The iFR rotator did not go back to Reverse after the Sync; set Reverse again");
    CHECK(fake.count(":RY") == 2);
    CHECK(fake.count(":RR0#") == 2);
    CHECK_FALSE(d->get_reverse());
    CHECK(errors.empty());
    d->set_connected(false);
}

// Issue #3922. Falsified by: ioptron_ifr_rotator_driver.cpp restore_reverse() taking a missing ack for a restore that
// failed (the first section throws) or for one that worked (the second does not).
TEST_CASE("iOptron iFR Rotator Driver - an unanswered Reverse restore is judged by the unit's own direction",
          "[ioptron][ifr][rotator][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.set_rotator_reversed(true);
    auto d = connected_rotator(fake, clock);
    SECTION("only the ack was lost") {
        fake.lose_reply_to(":RR0#");
        REQUIRE_NOTHROW(d->sync(20.0));
        CHECK(d->get_reverse());
        CHECK(d->get_position() == Catch::Approx(20.0));
    }
    SECTION("the command was lost") {
        fake.override_reply(":RR0#", "");
        require_alpaca_error([&] { d->sync(20.0); }, AlpacaError::DriverException);
        CHECK_FALSE(d->get_reverse());
    }
}

// Issue #3922: a frame read while a reversed Sync has the unit in the normal direction reached the client as Reverse
// false and the mirrored Position. Mechanical 35 with an offset of 45 reads 280 in the reversed frame.
// Falsified by: ioptron_ifr_protocol_wrapper.cpp rotator_status() not mirroring the position, the offset or the
// direction while serve_reversed_ is set, or ioptron_ifr_rotator_driver.cpp sync() without its ServeReversed.
TEST_CASE("iOptron iFR Rotator Driver - the getters keep the reversed frame during a reversed Sync",
          "[ioptron][ifr][rotator][unit][frame-lock]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto d = connected_rotator(fake, clock);
    d->sync(80.0);
    d->set_reverse(true);
    REQUIRE(d->get_position() == Catch::Approx(280.0));
    bool reversed = false;
    double position = 0.0;
    double mechanical = 0.0;
    ifr::seams_for_testing(*d).sync_between_steps.set([&] {
        next_poll(clock);
        const int frames = fake.count(":RI#");
        reversed = d->get_reverse();
        position = d->get_position();
        mechanical = d->get_mechanical_position();
        CHECK(fake.count(":RI#") > frames);  // a live frame, not a cached one
    });
    d->sync(100.0);
    CHECK(reversed);
    CHECK(position == Catch::Approx(280.0));
    CHECK(mechanical == Catch::Approx(35.0));

    d->set_reverse(false);  // the unit's own frame again once the Sync has ended
    CHECK_FALSE(d->get_reverse());
    CHECK(d->get_position() == Catch::Approx(260.0));
}

// Issue #3913: a reversed Sync puts the unit in the normal frame for two exchanges, and a move sent between them turned
// to the mirrored angle.
// Falsified by: ioptron_ifr_rotator_driver.cpp sync(), or start_move() and set_reverse(), not taking initiator_mutex_
// (the command is on the wire before :RY).
TEST_CASE("iOptron iFR Rotator Driver - a move or Reverse change during a reversed Sync waits for its end",
          "[ioptron][ifr][rotator][unit][frame-lock]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.set_rotator_polls(0);
    fake.set_rotator_reversed(true);
    auto driver = connected_rotator(fake, clock);  // mechanical 35

    std::function<void()> other;
    double mechanical = 45.0;
    bool reversed = true;
    SECTION("MoveAbsolute") {
        other = [&] { driver->move_absolute(90.0); };
    }
    SECTION("Move") {
        other = [&] { driver->move(-10.0); };
    }
    SECTION("MoveMechanical") {
        other = [&] { driver->move_mechanical(45.0); };
    }
    SECTION("Reverse") {
        other = [&] { driver->set_reverse(false); };
        mechanical = 35.0;
        reversed = false;
    }
    std::future<void> done;
    bool early = false;
    ifr::seams_for_testing(*driver).sync_between_steps.set([&] {
        const auto before = writes(fake).size();
        done = std::async(std::launch::async, other);
        early = alpacacore::test::wait_until([&] { return writes(fake).size() != before; }, kMustNotHappen);
    });
    driver->sync(100.0);  // mechanical 35 reads 100 in the reversed frame, so 90 is mechanical 45
    done.get();

    CHECK_FALSE(early);
    const auto cmds = writes(fake);
    REQUIRE(cmds.size() == 4);
    CHECK(cmds[0] == ":RR1#");
    CHECK(cmds[1] == ":RY093600000#");
    CHECK(cmds[2] == ":RR0#");
    next_poll(clock);
    CHECK(fake.rotator_mechanical() == Catch::Approx(mechanical));
    CHECK(driver->get_reverse() == reversed);
}

// Falsified by: ioptron_ifr_rotator_driver.cpp start_move() taking initiator_mutex_ only after the angle is worked out
// (:RR0# goes out first and the move ends at the mirrored angle).
TEST_CASE("iOptron iFR Rotator Driver - nothing falls between the read and the send of a move",
          "[ioptron][ifr][rotator][unit][frame-lock]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.set_rotator_polls(0);
    auto driver = connected_rotator(fake, clock);  // mechanical 35
    std::future<void> done;
    bool early = false;
    ifr::seams_for_testing(*driver).move_before_send.set([&] {
        done = std::async(std::launch::async, [&] { driver->set_reverse(true); });
        early = alpacacore::test::wait_until([&] { return !writes(fake).empty(); }, kMustNotHappen);
    });
    SECTION("Move") { driver->move(10.0); }
    SECTION("MoveMechanical") { driver->move_mechanical(45.0); }
    SECTION("MoveAbsolute") { driver->move_absolute(45.0); }
    done.get();
    CHECK_FALSE(early);
    CHECK(writes(fake) == std::vector<std::string>{":RM016200000#", ":RR0#"});
    CHECK(fake.rotator_mechanical() == Catch::Approx(45.0));
}

// Falsified by: ioptron_ifr_rotator_driver.cpp halt() taking initiator_mutex_ (it returns only once the Sync, or the
// move, has ended).
TEST_CASE("iOptron iFR Rotator Driver - Halt does not wait for a Sync or a move",
          "[ioptron][ifr][rotator][unit][frame-lock]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.set_rotator_reversed(true);
    auto driver = connected_rotator(fake, clock);
    std::future<void> done;
    bool returned = false;
    const auto halt_inside = [&] {
        done = std::async(std::launch::async, [&] { driver->halt(); });
        returned = done.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    };
    SECTION("a Sync, which still ends as it should") {
        ifr::seams_for_testing(*driver).sync_between_steps.set(halt_inside);
        driver->sync(100.0);
        CHECK(writes(fake) == std::vector<std::string>{":RR1#", ":RQ#", ":RY093600000#", ":RR0#"});
        next_poll(clock);
        CHECK(driver->get_position() == Catch::Approx(100.0));
    }
    SECTION("a move, which is then not sent") {
        ifr::seams_for_testing(*driver).move_before_send.set(halt_inside);
        require_alpaca_error([&] { driver->move_absolute(90.0); }, AlpacaError::InvalidOperation);
        CHECK(writes(fake) == std::vector<std::string>{":RQ#"});
    }
    CHECK(returned);
    done.get();
}

// Falsified by: ioptron_ifr_rotator_driver.cpp start_move() dropping its motion_generation_ check, reading the
// generation after initiator_mutex_, or halt() or teardown_locked() not counting it up (:RM goes out).
TEST_CASE("iOptron iFR Rotator Driver - a Halt or a Disconnect cancels a move that was not sent yet",
          "[ioptron][ifr][rotator][unit][frame-lock]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto driver = connected_rotator(fake, clock);
    driver->set_target_position(12.0);
    auto& seams = ifr::seams_for_testing(*driver);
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
        // The other device keeps the session open, so only the driver's own check can stop the move.
        auto focuser = ifr::create_ifr_focuser(0, fake.slave_path(), "ifr3", clock);
        focuser->set_connected(true);
        seams.move_before_send.set([&] { driver->set_connected(false); });
        require_alpaca_error([&] { driver->move_absolute(90.0); }, AlpacaError::NotConnected);
    }
    SECTION("Disconnect and Connect") {
        seams.move_before_send.set([&] {
            driver->set_connected(false);
            driver->set_connected(true);
        });
        require_alpaca_error([&] { driver->move_absolute(90.0); }, AlpacaError::InvalidOperation);
    }
    CHECK(fake.count(":RM") == 0);

    seams.move_before_lock.set({});
    seams.move_before_send.set({});
    if (!driver->get_connected()) driver->set_connected(true);
    driver->move_absolute(90.0);  // the next move is not affected
    CHECK(fake.count(":RM") == 1);
}

// Falsified by: ioptron_ifr_rotator_driver.cpp start_move() clearing the hold for a move that never armed it (IsMoving
// reads false before the newer move has started).
TEST_CASE("iOptron iFR Rotator Driver - a cancelled move leaves the hold of a newer move alone",
          "[ioptron][ifr][rotator][unit][frame-lock]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.set_start_delay_polls(1 << 20);  // the unit reads stopped, so only the hold answers IsMoving
    auto driver = connected_rotator(fake, clock);
    ifr::seams_for_testing(*driver).move_before_lock.set([&] {
        if (fake.count(":RQ#") != 0) return;  // the newer move, below
        driver->halt();
        driver->move_absolute(120.0);
    });
    require_alpaca_error([&] { driver->move_absolute(90.0); }, AlpacaError::InvalidOperation);
    CHECK(writes(fake) == std::vector<std::string>{":RQ#", ":RM043200000#"});
    CHECK(driver->get_target_position() == Catch::Approx(120.0));
    CHECK(driver->get_is_moving());
}

// Falsified by: ioptron_ifr_protocol_wrapper.cpp yield_to_stops() not waiting for stops_waiting_ (the Sync takes the
// I/O lock again at once and :RY goes out ahead of the stop), or rotator_halt() or focuser_halt() sent through
// command().
TEST_CASE("iOptron iFR Rotator Driver - a Halt that waits for the wire goes ahead of the Sync's next command",
          "[ioptron][ifr][rotator][unit][frame-lock]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.set_rotator_reversed(true);
    auto rotator = connected_rotator(fake, clock);
    auto focuser = ifr::create_ifr_focuser(0, fake.slave_path(), "ifr3", clock);
    focuser->set_connected(true);
    ifr::IfrConnectionConfig config;
    config.serial_port = fake.slave_path();
    const auto link = ifr::IfrLink::acquire(config);  // the session both devices share
    CHECK_FALSE(link->stop_waiting());

    const bool of_rotator = GENERATE(true, false);
    CAPTURE(of_rotator);
    auto held = std::make_shared<alpacacore::test::Latch>();
    fake.hold_reply_to(":RR1#", held);
    auto sync = std::async(std::launch::async, [&] { rotator->sync(100.0); });
    const bool entered = held->wait_entered();
    auto halt = std::async(std::launch::async, [&] {
        if (of_rotator) {
            rotator->halt();
        } else {
            focuser->halt();
        }
    });
    const bool waiting = alpacacore::test::wait_until([&] { return link->stop_waiting(); });
    held->release();
    sync.get();
    halt.get();
    REQUIRE(entered);
    REQUIRE(waiting);
    CHECK_FALSE(link->stop_waiting());

    const auto cmds = fake.commands();
    const auto stop = std::find(cmds.begin(), cmds.end(), of_rotator ? ":RQ#" : ":FQ#");
    REQUIRE(stop != cmds.begin());
    REQUIRE(stop != cmds.end());
    CHECK(*(stop - 1) == ":RR1#");
}

// Falsified by: ioptron_ifr_rotator_driver.cpp seams_for_testing() casting without a check.
TEST_CASE("iOptron iFR Rotator Driver - the test seams refuse another vendor's rotator",
          "[ioptron][ifr][rotator][unit]") {
    alpacacore::test::ForeignRotator other;
    CHECK_THROWS_AS(ifr::seams_for_testing(other), std::bad_cast);
}

TEST_CASE("iOptron iFR reversed Sync preserves the serial failure when the cable is pulled during the write",
          "[ioptron][ifr][rotator][link-lost]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.set_rotator_reversed(true);
    auto driver = connected_rotator(fake, clock);
    fake.override_reply(":RY", "");  // Keep Sync waiting for the acknowledgement until the cable is pulled.
    auto sync = std::async(std::launch::async, [&] { driver->sync(20.0); });
    const bool waiting = alpacacore::test::wait_until([&] { return fake.count(":RY") == 1; });
    fake.unplug();
    REQUIRE(waiting);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { sync.get(); }, &message) ==
          static_cast<int>(AlpacaError::NotConnected));
    CHECK(message.find("iFR serial link lost (errno ") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("iOptron iFR Rotator Driver - the deferred factory needs a resolver and StepSize needs a connection",
          "[ioptron][ifr][rotator][unit]") {
    CHECK(alpacacore::test::error_code_of([] { (void)ifr::create_ifr_rotator_deferred(0, {}); }) ==
          static_cast<int>(AlpacaError::InvalidValue));
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto d = ifr::create_ifr_rotator_deferred(
        0, [&fake] { return ifr::IfrConnectionConfig{fake.slave_path()}; }, "ifr3", clock);
    require_alpaca_error([&] { (void)d->get_step_size(); }, AlpacaError::NotConnected);
    d->set_connected(true);
    CHECK(d->get_step_size() > 0.0);
    d->set_connected(false);
}

TEST_CASE("iOptron iFR Rotator Driver - a Reverse or move or Halt to a pulled unit is NotConnected",
          "[ioptron][ifr][rotator][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto d = connected_rotator(fake, clock);
    fake.unplug();
    SECTION("Reverse") {
        require_alpaca_error([&] { d->set_reverse(true); }, AlpacaError::NotConnected);
    }
    SECTION("MoveAbsolute") {
        require_alpaca_error([&] { d->move_absolute(90.0); }, AlpacaError::NotConnected);
        CHECK_FALSE(d->get_connected());
    }
    SECTION("Halt") {
        require_alpaca_error([&] { d->halt(); }, AlpacaError::NotConnected);
    }
    d->set_connected(false);
}

TEST_CASE("iOptron iFR Rotator Driver - TargetPosition is set while connected and a size mismatch connects",
          "[ioptron][ifr][rotator][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.set_rotator_size(40);  // a 4" unit configured as the 3": logged, not refused
    auto d = connected_rotator(fake, clock);
    CHECK(d->get_last_connect_error().empty());
    d->set_target_position(10.0);
    CHECK(d->get_target_position() == 10.0);
    d->set_connected(false);
    CHECK(alpacacore::test::error_code_of([&] { (void)d->get_target_position(); }) ==
          static_cast<int>(AlpacaError::NotConnected));
    CHECK(alpacacore::test::error_code_of([&] { d->set_target_position(15.0); }) ==
          static_cast<int>(AlpacaError::NotConnected));
    REQUIRE_NOTHROW(d->set_connected(true));
    CHECK(d->get_target_position() == 0.0);
    d->set_connected(false);
    CHECK_FALSE(ifr::create_ifr_rotator_by_index(0, 0)->get_connected());  // the scan waits for the connect
}

TEST_CASE("iOptron iFR Rotator Driver - an unreadable first frame fails the Connect and closes the session",
          "[ioptron][ifr][rotator][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto d = ifr::create_ifr_rotator(0, fake.slave_path(), "ifr3", clock);
    fake.override_reply(":RI#", "garbage#");
    CHECK(alpacacore::test::error_code_of([&] { d->set_connected(true); }) ==
          static_cast<int>(AlpacaError::DriverException));
    CHECK_FALSE(d->get_connected());
    REQUIRE_NOTHROW(d->set_connected(true));  // a fresh session opens
    CHECK(fake.handshakes() == 2);
    d->set_connected(false);
}

// Decision 0009 rule 3 (#3251): the stamp is set at the loss, a second failure while lost does not move it, and
// the next Connect clears it. Each Connect here gets a fresh fake behind the same path.
// Falsified by: ioptron_ifr_session.h:LossStamp::~LossStamp delete the session.note_if_lost() call (no stamp at the
// loss); the (void)session_.consume_link_lost_at() call in ioptron_ifr_rotator_driver.cpp set_connected() (the stamp
// survives the Connect).
TEST_CASE("iOptron iFR rotator - a lost link is stamped once on the task clock and the next Connect clears it",
          "[ioptron][ifr][rotator][link-lost]") {
    const auto one = std::chrono::seconds(1);
    FakeTaskClock clock;
    FakeIoptronIfr first;
    FakeIoptronIfr second;
    FakeIoptronIfr third;
    alpacacore::test::ReplugPort port(first);
    auto driver = ifr::create_ifr_rotator(0, port.path.string(), "ifr3", clock);
    auto focuser = ifr::create_ifr_focuser(0, port.path.string(), "ifr3", clock);
    driver->set_connected(true);
    focuser->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_position() == Catch::Approx(35.0));
    CHECK_FALSE(ifr::consume_ifr_rotator_link_lost_at_for_testing(*driver).has_value());  // a live link has no stamp

    clock.advance(one);
    const auto lost_at = clock.now();
    first.unplug();
    require_alpaca_error([&] { driver->halt(); }, AlpacaError::NotConnected);
    clock.advance(10 * one);
    require_alpaca_error([&] { driver->move_absolute(10.0); }, AlpacaError::NotConnected);  // fails again, lost
    CHECK(ifr::consume_ifr_rotator_link_lost_at_for_testing(*driver) == lost_at);
    CHECK_FALSE(focuser->get_connected());
    CHECK_FALSE(ifr::consume_ifr_focuser_link_lost_at_for_testing(*focuser).has_value());
    require_alpaca_error([&] { (void)focuser->get_step_size(); }, AlpacaError::NotConnected);
    CHECK(ifr::consume_ifr_focuser_link_lost_at_for_testing(*focuser) == clock.now());
    focuser->set_connected(false);

    port.replug(second);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    clock.advance(one);
    second.unplug();
    require_alpaca_error([&] { driver->halt(); }, AlpacaError::NotConnected);
    port.replug(third);
    driver->set_connected(true);  // the stamp of the second loss is still held: this Connect consumes it
    REQUIRE(driver->get_connected());
    CHECK_FALSE(ifr::consume_ifr_rotator_link_lost_at_for_testing(*driver).has_value());
    driver->set_connected(false);
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK_FALSE(ifr::consume_ifr_rotator_link_lost_at_for_testing(*driver).has_value());
    ifr::reset_ifr_link_registry_for_testing();
}
