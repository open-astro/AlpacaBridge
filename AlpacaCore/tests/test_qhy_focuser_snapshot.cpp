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

// QHY Q-Focuser getters served from a util::StateSnapshot (open-astro#1310,
// decision 0010). The driver runs on a FakeTaskClock, so its state poll runs
// only when a case advance()s the clock, and a getter's wire traffic is
// counted exactly on the pty fake.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/qhy/qhy_focuser_driver.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <functional>
#include <string>
#include <string_view>
#include <thread>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_qhy_qfocuser.h"
#include "fake_task_clock.h"
#include "stalled_outq_probe.h"

using alpacacore::test::FakeQhyQFocuser;
using alpacacore::test::FakeTaskClock;
using namespace std::chrono_literals;

namespace {

// Longer than the poll period (250 ms) so one advance() is one tick.
constexpr auto kTick = 300ms;
// A muted poll costs the wrapper's 3 s serial timeout, so allow several.
constexpr auto kBound = 15000ms;

int wire_reads(const FakeQhyQFocuser& fake) { return fake.count("\"cmd_id\":5}") + fake.count("\"cmd_id\":4}"); }

using alpacacore::test::require_alpaca_error;
using alpacacore::test::tick;

// The driver on a pty fake and a fake clock, not yet connected.
struct QhyRig : alpacacore::test::PolledRig<FakeQhyQFocuser, alpacacore::FocuserDriver> {
    QhyRig()
        : PolledRig({kTick, kBound}, [](FakeQhyQFocuser& fake, FakeTaskClock& clock) {
              return alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path(), {}, clock);
          }) {}
};

class QhyWriteLoss {
public:
    explicit QhyWriteLoss(alpacacore::util::TtyWriteFn write)
        : previous_(alpacacore::util::tty_write_syscall_for_testing().exchange(write)) {}
    QhyWriteLoss(const QhyWriteLoss&) = delete;
    QhyWriteLoss& operator=(const QhyWriteLoss&) = delete;
    ~QhyWriteLoss() { alpacacore::util::tty_write_syscall_for_testing().store(previous_); }

    static ssize_t fail_hold_current(int fd, const void* data, std::size_t size) {
        return write_except(fd, data, size, R"({"cmd_id":16,)");
    }

    static ssize_t fail_telemetry(int fd, const void* data, std::size_t size) {
        return write_except(fd, data, size, R"({"cmd_id":4})");
    }

    static ssize_t fail_position(int fd, const void* data, std::size_t size) {
        return write_except(fd, data, size, R"({"cmd_id":5})");
    }

private:
    static ssize_t write_except(int fd, const void* data, std::size_t size, std::string_view request) {
        if (std::string_view(static_cast<const char*>(data), size).starts_with(request)) {
            errno = EBADF;
            return -1;
        }
        return ::write(fd, data, size);
    }

    alpacacore::util::TtyWriteFn previous_;
};

}  // namespace

TEST_CASE("QHY Q-Focuser Snapshot - getters between poll ticks cause no wire exchange",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    (void)rig.connect();

    CHECK(rig.driver().get_position() == 1000);
    CHECK(rig.driver().get_is_moving() == false);
    CHECK(rig.driver().get_temperature() == Catch::Approx(23.881));

    // Longer than the old 100 ms position TTL, with the task clock unmoved:
    // the old cache refilled here, the snapshot does not.
    const int reads_before = wire_reads(rig.fake());
    std::this_thread::sleep_for(150ms);
    for (int i = 0; i < 50; ++i) {
        (void)rig.driver().get_position();
        (void)rig.driver().get_is_moving();
        (void)rig.driver().get_temperature();
    }
    CHECK(wire_reads(rig.fake()) == reads_before);

    // The next tick measures the device again and the getters follow.
    rig.fake().set_position(2500);
    CHECK(rig.driver().get_position() == 1000);  // unchanged until the tick
    rig.tick();
    CHECK(rig.driver().get_position() == 2500);
    // One position read per tick; telemetry rides along only once a second (#2031).
    CHECK(wire_reads(rig.fake()) == reads_before + 1);
}

TEST_CASE("QHY Q-Focuser Snapshot - IsMoving is true right after a Move and false right after a Halt",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    rig.fake().set_steps_per_poll(1);  // the motor takes many polls to arrive
    (void)rig.connect();
    REQUIRE(rig.driver().get_is_moving() == false);

    rig.driver().move(1000);  // already at the requested position
    CHECK_FALSE(rig.driver().get_is_moving());

    const int reads_before = wire_reads(rig.fake());
    rig.driver().move(4000);
    CHECK(rig.fake().count("\"cmd_id\":6,\"tar\":4000}") == 1);
    CHECK(rig.driver().get_is_moving() == true);  // before any poll ran
    CHECK(rig.driver().get_position() == 1000);   // the measured position until the next poll
    CHECK(wire_reads(rig.fake()) == reads_before);

    rig.tick();
    CHECK(rig.driver().get_is_moving() == true);
    CHECK(rig.driver().get_position() == 1001);

    rig.driver().halt();
    CHECK(rig.fake().count("\"cmd_id\":3}") == 1);
    CHECK(rig.driver().get_is_moving() == false);  // before the next poll

    // The motor advanced one more step between the last reading and Halt.
    rig.fake().set_position(1002);
    rig.tick();
    CHECK(rig.driver().get_position() == 1002);
    CHECK_FALSE(rig.driver().get_is_moving());
}

// #3922: after a command, the frame's position is from before it, so it does not show that the motor is at the target.
TEST_CASE("QHY Q-Focuser Snapshot - a Move back to the last polled position reads moving until the next poll",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    rig.fake().set_steps_per_poll(1);
    (void)rig.connect();
    REQUIRE(rig.driver().get_position() == 1000);
    rig.driver().move(4000);
    SECTION("after a Move") {}
    SECTION("after a Move and a Halt") {
        rig.driver().halt();
        CHECK_FALSE(rig.driver().get_is_moving());
    }
    rig.fake().set_position(1003);  // the motor has left the polled position
    rig.driver().move(1000);
    CHECK(rig.driver().get_position() == 1000);
    CHECK(rig.driver().get_is_moving());
    rig.tick();
    CHECK(rig.driver().get_position() == 1002);
    CHECK(rig.driver().get_is_moving());
    rig.fake().set_position(1000);
    rig.tick();
    CHECK_FALSE(rig.driver().get_is_moving());
    rig.driver().move(1000);  // measured at rest there since the last command
    CHECK_FALSE(rig.driver().get_is_moving());
}

// #3922: the command went out and no reply came, so the motor may run. The poll ends the state: on the arrival, or
// after the motion grace when the position does not change.
TEST_CASE("QHY Q-Focuser Snapshot - a Move whose reply is lost reads moving until the poll sees the end",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    rig.fake().set_reply(6, "");
    SECTION("the motor runs to the target") {
        rig.fake().set_steps_per_poll(500);
        (void)rig.connect();
        require_alpaca_error([&] { rig.driver().move(2000); }, alpacacore::AlpacaError::DriverException);
        CHECK(rig.fake().count("\"cmd_id\":6,\"tar\":2000}") == 1);
        CHECK(rig.driver().get_is_moving());  // before any poll ran
        CHECK(rig.driver().get_position() == 1000);
        rig.tick();
        CHECK(rig.driver().get_position() == 1500);
        CHECK(rig.driver().get_is_moving());
        rig.tick();
        CHECK(rig.driver().get_position() == 2000);
        CHECK_FALSE(rig.driver().get_is_moving());
    }
    SECTION("the motor never started") {
        rig.fake().set_steps_per_poll(0);
        (void)rig.connect();
        require_alpaca_error([&] { rig.driver().move(2000); }, alpacacore::AlpacaError::DriverException);
        CHECK(rig.driver().get_is_moving());
        for (int i = 0; i < 5; ++i) rig.tick();  // 1.5 s, the motion grace
        CHECK_FALSE(rig.driver().get_is_moving());
    }
}

// Falsified by the write-through on every error of the Move, not only on a lost reply.
TEST_CASE("QHY Q-Focuser Snapshot - a Move that was never written does not read moving",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    (void)rig.connect();
    const alpacacore::test::RefusedWrite refused("\"cmd_id\":6,");
    require_alpaca_error([&] { rig.driver().move(4000); }, alpacacore::AlpacaError::DriverException);
    CHECK(rig.fake().count("\"cmd_id\":6") == 0);
    CHECK(rig.driver().get_connected());
    CHECK_FALSE(rig.driver().get_is_moving());
    rig.tick();
    CHECK_FALSE(rig.driver().get_is_moving());
}

TEST_CASE("QHY Q-Focuser Snapshot - a stale frame is served until the link-loss bound, then Connected drops",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    (void)rig.connect();
    REQUIRE(rig.driver().get_position() == 1000);
    REQUIRE(alpacacore::util::is_serial_port_in_use(rig.fake().slave_path()));

    // The device goes quiet behind a healthy port. One poll fails (3 s on the
    // wire) and the frame is now older than the 500 ms freshness bound: it is
    // still served, and Connected is still true.
    rig.fake().set_muted(true);
    tick(rig.clock(), 1s, kBound);
    CHECK(rig.driver().get_position() == 1000);
    CHECK(rig.driver().get_connected() == true);

    // Past util::kLinkStalenessBound (30 s) with no good frame the link is
    // lost (decision 0009): Connected false, operations NotConnected, the
    // DeviceState list empty, and the poll body ends.
    rig.clock().advance(31s);
    REQUIRE(rig.clock().wait_for_woken_settled(kBound));
    CHECK(rig.driver().get_connected() == false);
    require_alpaca_error([&] { (void)rig.driver().get_position(); },
                         static_cast<int>(alpacacore::AlpacaError::NotConnected));
    require_alpaca_error([&] { (void)rig.driver().get_temperature(); },
                         static_cast<int>(alpacacore::AlpacaError::NotConnected));
    CHECK(rig.driver().get_device_state().empty());
    // The poll in flight ends with the loss; no tick is left waiting.
    const auto deadline = std::chrono::steady_clock::now() + kBound;
    while (rig.clock().waiter_count() != 0 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(10ms);
    }
    CHECK(rig.clock().waiter_count() == 0);
    CHECK(rig.driver().get_link_fault() == "no answer to the state poll");
    CHECK(alpacacore::test::wait_until(
        [&] { return !alpacacore::util::is_serial_port_in_use(rig.fake().slave_path()); }, 2s));

    // No autonomous reconnect, but Connected=true relinks and serves a fresh frame.
    rig.fake().set_muted(false);
    rig.fake().set_position(1700);
    rig.driver().set_connected(true);
    CHECK(rig.driver().get_connected() == true);
    CHECK(rig.driver().get_position() == 1700);
    CHECK(rig.driver().get_link_fault().empty());
}

TEST_CASE("QHY Q-Focuser Snapshot - three failed polls latch a fault that the next good poll clears",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    (void)rig.connect();

    rig.fake().set_muted(true);
    for (int i = 0; i < 3; ++i) {
        rig.tick();
    }
    // Faulted, not lost: Connected stays true, the cache is refused, static
    // metadata answers.
    CHECK(rig.driver().get_connected() == true);
    require_alpaca_error([&] { (void)rig.driver().get_position(); },
                         static_cast<int>(alpacacore::AlpacaError::DriverException));
    require_alpaca_error([&] { (void)rig.driver().get_is_moving(); },
                         static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(rig.driver().get_max_step() > 0);
    CHECK(rig.driver().get_link_fault().find("no valid reply to the state poll") == 0);

    // Move is refused by the latch, not by a wire timeout: the fake answers
    // again and still sees no move. Halt is never refused.
    rig.fake().set_muted(false);
    require_alpaca_error([&] { rig.driver().move(1200); }, static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(rig.fake().count("\"cmd_id\":6") == 0);
    CHECK_NOTHROW(rig.driver().halt());
    CHECK(rig.fake().count("\"cmd_id\":3}") == 1);

    rig.fake().set_position(1800);
    rig.tick();
    CHECK(rig.driver().get_position() == 1800);
}

TEST_CASE("QHY Q-Focuser Snapshot - Disconnect stops polling and clears the link fault",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    REQUIRE(rig.connect());
    rig.fake().set_muted(true);
    for (int i = 0; i < 3; ++i) {
        rig.tick();
    }
    REQUIRE(rig.driver().get_connected());
    REQUIRE_FALSE(rig.driver().get_link_fault().empty());
    REQUIRE(rig.clock().wait_for_waiters(1, kBound));

    rig.driver().set_connected(false);
    CHECK_FALSE(rig.driver().get_connected());
    CHECK(rig.clock().waiter_count() == 0);
    CHECK(rig.driver().get_link_fault().empty());
}

TEST_CASE("QHY Q-Focuser Snapshot - DeviceState TimeStamp is when the frame was measured",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    (void)rig.connect();

    rig.clock().advance(200ms);  // under the 250 ms period: no poll, the frame ages
    std::string stamp;
    for (const auto& entry : rig.driver().get_device_state()) {
        if (entry.name == "TimeStamp") stamp = std::get<std::string>(entry.value);
    }
    const auto taken = std::chrono::system_clock::now();
    REQUIRE_FALSE(stamp.empty());

    std::tm tm{};
    int ms = 0;
    REQUIRE(std::sscanf(stamp.c_str(), "%d-%d-%dT%d:%d:%d.%dZ", &tm.tm_year, &tm.tm_mon, &tm.tm_mday, &tm.tm_hour,
                        &tm.tm_min, &tm.tm_sec, &ms) == 7);
    tm.tm_year -= 1900;
    tm.tm_mon -= 1;
    const auto stamped = std::chrono::system_clock::from_time_t(timegm(&tm)) + std::chrono::milliseconds(ms);
    const auto behind = std::chrono::duration_cast<std::chrono::milliseconds>(taken - stamped);
    INFO("TimeStamp is " << behind.count() << " ms behind now");
    CHECK(behind >= 150ms);  // the 200 ms frame age; a request-time stamp is ~0
    CHECK(behind < 5000ms);
}

// Falsified by: qhy_focuser_driver.cpp:330 carry the target in a driver member that probe() resets before
// PolledState decides to publish (a frame a Move overtook is dropped, its arrival is not undone).
TEST_CASE("QHY Q-Focuser Snapshot - a frame a Move overtook does not clear the target",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    rig.fake().set_steps_per_poll(1);
    (void)rig.connect();
    rig.driver().move(4000);
    REQUIRE(rig.driver().get_is_moving() == true);

    // The tick's poll is held inside its position exchange (telemetry is not asked for while a move is
    // pending, #2031), so a client write lands while the poll is in flight.
    const int position_before = rig.fake().count("\"cmd_id\":5}");
    rig.fake().hold_next_reply_to(5, 600ms);
    rig.clock().advance(kTick);
    const auto deadline = std::chrono::steady_clock::now() + kBound;
    while (rig.fake().count("\"cmd_id\":5}") == position_before && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(5ms);
    }
    REQUIRE(rig.fake().count("\"cmd_id\":5}") == position_before + 1);

    // A client Move to the position the poll just read lands while the poll is in flight.
    std::thread mover([&] { rig.driver().move(1001); });
    std::this_thread::sleep_for(150ms);
    mover.join();
    REQUIRE(rig.clock().wait_for_woken_settled(kBound));
    REQUIRE(rig.clock().wait_for_waiters(1, kBound));

    // The motor is knocked off that target: the next poll must still see the Move's target.
    rig.fake().set_position(1500);
    rig.tick();
    CHECK(rig.driver().get_is_moving() == true);
}

// Falsified by: qhy_focuser_driver.cpp:308 move() replace served_frame() with a throw_if_faulted()-only gate
// (a Move against a frame older than the staleness bound reaches the wire).
TEST_CASE("QHY Q-Focuser Snapshot - a Move against a frame older than the staleness bound is refused",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    (void)rig.connect();
    REQUIRE(rig.driver().get_position() == 1000);

    // Park the poll inside its position exchange, so it cannot latch the loss
    // itself, and let the held frame age past util::kLinkStalenessBound (30 s).
    const int position_before = rig.fake().count("\"cmd_id\":5}");
    rig.fake().hold_next_reply_to(5, 1500ms);
    rig.clock().advance(kTick);
    const auto deadline = std::chrono::steady_clock::now() + kBound;
    while (rig.fake().count("\"cmd_id\":5}") == position_before && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(5ms);
    }
    REQUIRE(rig.fake().count("\"cmd_id\":5}") == position_before + 1);
    rig.clock().advance(31s);

    require_alpaca_error([&] { rig.driver().move(1200); }, static_cast<int>(alpacacore::AlpacaError::NotConnected));
    CHECK(rig.fake().count("\"cmd_id\":6") == 0);  // no move command was sent
    CHECK(rig.driver().get_connected() == false);  // the refused Move latched the loss
}

// Falsified by: qhy_focuser_driver.cpp: set_connected() drop the connect's first-frame check (a connect whose first
// state poll was lost succeeds with no frame).
TEST_CASE("QHY Q-Focuser Driver - a getter after a successful connect never throws DriverException",
          "[qhy][focuser][snapshot][unit]") {
    QhyRig rig;
    rig.fake().set_state_muted(true);
    // Both first polls are lost: the connect is refused, so no getter can run on a
    // session without a frame, and the refused connect leaves nothing behind.
    require_alpaca_error([&] { rig.driver().set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(rig.driver().get_connected());
    CHECK_FALSE(rig.driver().get_device_firmware().has_value());
    rig.fake().set_state_muted(false);
    // The port was released: a connect with replies back succeeds and serves a frame.
    REQUIRE_NOTHROW(rig.driver().set_connected(true));
    CHECK_NOTHROW(rig.driver().get_position());
    CHECK_NOTHROW(rig.driver().get_is_moving());
}

// #2031: the firmware answers position through a move but no telemetry for about 10 s after every move
// command. The position poll goes on, nothing latches, the last reading is served and the next move goes out.
TEST_CASE("QHY Q-Focuser Snapshot - telemetry silence after a move keeps the position poll going and latches no fault",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    REQUIRE(rig.connect());
    const double before = rig.driver().get_temperature();
    rig.fake().set_steps_per_poll(100);
    rig.fake().set_telemetry_muted(true);

    rig.driver().move(1500);  // 1000 -> 1500 in five position polls
    rig.tick(3);
    CHECK(rig.driver().get_is_moving() == true);
    CHECK(rig.driver().get_position() == 1300);
    rig.tick(3);
    CHECK(rig.driver().get_position() == 1500);
    CHECK(rig.driver().get_is_moving() == false);

    // Twelve more ticks of silence: no fault, the last reading is served, a move is not refused.
    rig.tick(12);
    CHECK(rig.driver().get_connected() == true);
    CHECK(rig.driver().get_link_fault().empty());
    CHECK(rig.driver().get_temperature() == Catch::Approx(before));
    CHECK_NOTHROW(rig.driver().move(1200));
    CHECK(rig.fake().count("\"cmd_id\":6") == 2);
    // Telemetry was asked for at the connect (the settings read and the first poll) and once after the arrival,
    // then held off; never during the move.
    CHECK(rig.fake().count("\"cmd_id\":4}") >= 3);
    CHECK(rig.fake().count("\"cmd_id\":4}") <= 4);

    // The firmware answers again: the next request, past the hold-off, refreshes the reading.
    rig.fake().set_telemetry_muted(false);
    rig.fake().set_external_temperature_milli(21500);
    rig.tick(24);
    CHECK(rig.driver().get_temperature() == Catch::Approx(21.5));
}

// A reading the firmware has not refreshed for the staleness bound is refused (decision 0010 rule 8) while
// position, which it still answers, is served and nothing is latched or lost.
TEST_CASE(
    "QHY Q-Focuser Snapshot - Temperature refuses a telemetry reading older than the staleness bound while "
    "Position still serves",
    "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    REQUIRE(rig.connect());
    rig.fake().set_telemetry_muted(true);
    rig.tick(110);  // 33 s on the task clock, past util::kLinkStalenessBound
    CHECK(rig.driver().get_connected() == true);
    CHECK(rig.driver().get_link_fault().empty());
    CHECK(rig.driver().get_position() == 1000);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)rig.driver().get_temperature(); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message == "The Q-Focuser has not answered a telemetry request for 30 s");
    // Asked again after each hold-off (about six times in 33 s), not on every tick.
    CHECK(rig.fake().count("\"cmd_id\":4}") >= 4);
    CHECK(rig.fake().count("\"cmd_id\":4}") <= 10);
}

// A move the motor never finishes (stalled, or clamped short by the firmware) leaves the target set; the
// telemetry poll must follow IsMoving, not the target, or it never asks again and Temperature goes stale.
TEST_CASE("QHY Q-Focuser Snapshot - a stalled move does not stop the telemetry poll",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    REQUIRE(rig.connect());
    rig.fake().set_steps_per_poll(0);  // the motor never moves
    rig.driver().move(4000);
    rig.tick(10);  // past kMotionGrace: the move reads as stopped
    CHECK(rig.driver().get_is_moving() == false);
    const int asked = rig.fake().count("\"cmd_id\":4}");
    rig.tick(110);  // 33 s: past util::kLinkStalenessBound
    CHECK(rig.fake().count("\"cmd_id\":4}") > asked);
    CHECK_NOTHROW(rig.driver().get_temperature());
    CHECK(rig.driver().get_link_fault().empty());
}

// A Halt ends the motion the way an arrival does: the firmware can answer telemetry again from here, so
// Temperature's bound counts from the Halt, not from the reading before the move.
TEST_CASE("QHY Q-Focuser Snapshot - a Halt after a long move restarts the telemetry bound",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    REQUIRE(rig.connect());
    rig.fake().set_telemetry_muted(true);
    rig.fake().set_steps_per_poll(1);  // 1000 -> 4000 would take 3000 polls: the move outlasts the bound
    rig.driver().move(4000);
    rig.tick(110);  // 33 s of motion, past util::kLinkStalenessBound, no telemetry asked for
    CHECK(rig.driver().get_is_moving() == true);
    CHECK_NOTHROW(rig.driver().get_temperature());  // a move in progress serves the last reading
    rig.driver().halt();
    CHECK_NOTHROW(rig.driver().get_temperature());  // the bound counts from the Halt
    rig.tick(2);
    CHECK_NOTHROW(rig.driver().get_temperature());
    CHECK(rig.driver().get_link_fault().empty());
}

TEST_CASE("QHY Q-Focuser Snapshot - arrival after a long move restarts the telemetry bound",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    REQUIRE(rig.connect());
    const double before = rig.driver().get_temperature();
    rig.fake().set_telemetry_muted(true);
    rig.fake().set_steps_per_poll(1);
    rig.driver().move(4000);
    rig.tick(110);  // The last telemetry is now older than 30 seconds.
    REQUIRE(rig.driver().get_is_moving());

    rig.fake().set_steps_per_poll(4000);
    rig.tick();
    CHECK(rig.driver().get_position() == 4000);
    CHECK_FALSE(rig.driver().get_is_moving());
    CHECK(rig.driver().get_temperature() == Catch::Approx(before));
}

// #2041: the firmware answers no telemetry for about 10 s after a move, so a reconnect inside that window used
// to wait out the 3 s serial timeout at connect and then fail. The connect now reads with the poll's short
// deadline; a miss defers the 12 V hold settings to the first reading the poll gets, and applies them once.
TEST_CASE(
    "QHY Q-Focuser Snapshot - a connect inside the post-move telemetry silence succeeds and applies the "
    "hold settings on the first reading",
    "[qhy][focuser][snapshot][unit][fake]") {
    alpacacore::vendor::qhy::QFocuserSettings settings;
    settings.hold_force = true;
    settings.hold_ihold = 6;
    settings.hold_irun = 10;
    alpacacore::test::PolledRig<FakeQhyQFocuser, alpacacore::FocuserDriver> rig(
        {kTick, kBound}, [settings](FakeQhyQFocuser& fake, FakeTaskClock& clock) {
            return alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path(), settings, clock);
        });
    rig.fake().set_telemetry_muted(true);

    const auto started = std::chrono::steady_clock::now();
    REQUIRE(rig.connect());
    const auto elapsed = std::chrono::steady_clock::now() - started;
    CHECK(rig.driver().get_connected());
    CHECK(elapsed < 2500ms);  // one 500 ms telemetry deadline, not the 3 s serial timeout
    CHECK(rig.fake().count("\"cmd_id\":7,\"rev\":0}") == 1);  // reverse and speed went out as before
    CHECK(rig.fake().count("\"cmd_id\":13") == 1);
    CHECK(rig.fake().count("\"cmd_id\":16") == 0);  // the hold settings wait for a reading
    CHECK(rig.fake().count("\"cmd_id\":12") == 0);
    CHECK(rig.driver().get_position() == 1000);
    CHECK(rig.driver().get_link_fault().empty());

    // The firmware answers again. The poll asks past the miss hold-off (5 s) and the hold settings go out once.
    rig.fake().set_telemetry_muted(false);
    rig.tick(24);  // 7.2 s on the task clock
    CHECK(rig.fake().count("\"cmd_id\":16,\"ihold\":6,\"irun\":10}") == 1);
    CHECK(rig.fake().count("\"cmd_id\":12,\"force\":1}") == 1);
    CHECK(rig.driver().get_temperature() == Catch::Approx(23.881));
    rig.tick(8);
    CHECK(rig.fake().count("\"cmd_id\":16") == 1);  // once, not on every reading
}

// #2041, the USB-powered half: a deferred reading below the 12 V threshold skips the hold settings, as a connect
// reading does, and nothing is sent later.
TEST_CASE("QHY Q-Focuser Snapshot - hold settings deferred at connect are skipped on a USB-powered reading",
          "[qhy][focuser][snapshot][unit][fake]") {
    alpacacore::vendor::qhy::QFocuserSettings settings;
    settings.hold_force = true;
    alpacacore::test::PolledRig<FakeQhyQFocuser, alpacacore::FocuserDriver> rig(
        {kTick, kBound}, [settings](FakeQhyQFocuser& fake, FakeTaskClock& clock) {
            return alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path(), settings, clock);
        });
    rig.fake().set_telemetry_muted(true);
    rig.fake().set_voltage_tenths(50);  // 5.0 V: USB-powered
    REQUIRE(rig.connect());
    rig.fake().set_telemetry_muted(false);
    rig.tick(32);
    CHECK(rig.fake().count("\"cmd_id\":4}") >= 1);
    CHECK(rig.fake().count("\"cmd_id\":16") == 0);
    CHECK(rig.fake().count("\"cmd_id\":12") == 0);
}

TEST_CASE("QHY Q-Focuser Snapshot - a lost link while applying connect settings reports NotConnected",
          "[qhy][focuser][snapshot][unit][fake]") {
    const bool lose_during_hold_write = GENERATE(false, true);
    CAPTURE(lose_during_hold_write);
    QhyRig rig;
    const QhyWriteLoss loss(lose_during_hold_write ? QhyWriteLoss::fail_hold_current : QhyWriteLoss::fail_telemetry);

    require_alpaca_error([&] { rig.driver().set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver().get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.fake().slave_path()));
}

// The poll is parked on the fake clock: only the Move has met the pulled port, and it must be enough.
TEST_CASE("QHY Q-Focuser Snapshot - a command that meets a pulled port drops Connected before the next poll",
          "[qhy][focuser][snapshot][unit][fake][link-lost]") {
    QhyRig rig;
    REQUIRE(rig.connect());
    rig.fake().sever();
    require_alpaca_error([&] { rig.driver().move(1200); }, static_cast<int>(alpacacore::AlpacaError::NotConnected));
    CHECK_FALSE(rig.driver().get_connected());
    require_alpaca_error([&] { (void)rig.driver().get_position(); },
                         static_cast<int>(alpacacore::AlpacaError::NotConnected));
}

// Decision 0009 rule 2a: a lost telemetry write is not a telemetry miss (the position poll would go on) but a
// pulled cable, and it ends the poll in that tick like a lost position exchange does.
// Falsified by: qhy_focuser_driver.cpp probe() without state_.lose_link() (the poll stays parked on the clock and,
// three ticks on, latches "no valid reply to the state poll").
TEST_CASE("QHY Q-Focuser Snapshot - telemetry link loss ends the poll in that tick and latches no fault",
          "[qhy][focuser][snapshot][unit][fake][link-lost]") {
    QhyRig rig;
    REQUIRE(rig.connect());
    std::atomic<int> faults{0};
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Error, [&](auto, std::string_view message) {
        if (message.find("Communications compromised") != std::string_view::npos) ++faults;
    });
    const QhyWriteLoss loss(QhyWriteLoss::fail_telemetry);

    rig.settle_tick(1s);  // Position answers, but the telemetry write loses the link.
    CHECK_FALSE(rig.driver().get_connected());
    CHECK(rig.poll_ended());

    for (int i = 0; i < 3; ++i) rig.settle_tick(kTick);  // one cycle each: three failed polls would latch
    CHECK(faults.load() == 0);
    CHECK(rig.driver().get_link_fault() == "no answer to the state poll");
    require_alpaca_error([&] { (void)rig.driver().get_position(); },
                         static_cast<int>(alpacacore::AlpacaError::NotConnected));
}

// #2042: on the one-behind firmware a command whose idx repeats the last reply's gets that stale reply first,
// then the kicked fresh one. Back-to-back position polls (every tick without telemetry since #2031) used to
// return the stale reply, so Position lagged one tick; the wrapper now reads on for the fresh one.
TEST_CASE("QHY Q-Focuser Snapshot - back-to-back position polls on one-behind firmware do not lag a tick",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    rig.fake().set_one_behind(true);
    REQUIRE(rig.connect());
    CHECK(rig.driver().get_position() == 1000);
    // The connect's first poll asked for position and telemetry; this tick's poll follows telemetry (distinct
    // idx), the next one follows a position poll (the repeated idx the lag came from).
    rig.tick();
    CHECK(rig.driver().get_position() == 1000);
    rig.fake().set_position(1234);
    rig.tick();
    CHECK(rig.driver().get_position() == 1234);  // the fresh reply, not last tick's
    rig.fake().set_position(1300);
    rig.tick();
    CHECK(rig.driver().get_position() == 1300);
}

// #2042, the arrival: with the fresh reply read, a move's arrival shows on the tick it happens, not one later.
TEST_CASE("QHY Q-Focuser Snapshot - an arrival on one-behind firmware shows on its own tick",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    rig.fake().set_one_behind(true);
    rig.fake().set_steps_per_poll(250);
    REQUIRE(rig.connect());
    rig.tick();
    rig.driver().move(1500);  // 1000 -> 1500 in two position polls
    CHECK(rig.driver().get_is_moving());
    rig.tick();
    CHECK(rig.driver().get_position() == 1250);
    rig.tick();
    CHECK(rig.driver().get_position() == 1500);
    CHECK(rig.driver().get_is_moving() == false);
    rig.fake().set_position(1499);
    rig.tick();
    CHECK(rig.driver().get_position() == 1499);
    CHECK_FALSE(rig.driver().get_is_moving());  // a changed reading does not revive the completed Move
}

// #2041, the write that fails: a hold write the firmware does not answer (the wrapper's 3 s timeout) no longer
// fails the connect; the settings stay pending and go out once more on the next telemetry reading, then stop.
TEST_CASE("QHY Q-Focuser Snapshot - a hold write that times out at connect is retried once on the next reading",
          "[qhy][focuser][snapshot][unit][fake]") {
    alpacacore::vendor::qhy::QFocuserSettings settings;
    settings.hold_force = true;
    settings.hold_ihold = 6;
    settings.hold_irun = 10;
    alpacacore::test::PolledRig<FakeQhyQFocuser, alpacacore::FocuserDriver> rig(
        {kTick, kBound}, [settings](FakeQhyQFocuser& fake, FakeTaskClock& clock) {
            return alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path(), settings, clock);
        });
    // The 12 V unit answers the first hold-current write 3.5 s late: past the 3 s serial timeout, so the write
    // throws DriverException inside the connect (the reply, when it comes, is stale and flushed).
    rig.fake().hold_next_reply_to(16, 3500ms);

    REQUIRE(rig.connect());
    CHECK(rig.driver().get_connected());
    CHECK(rig.driver().get_position() == 1000);
    // The next telemetry reading carries the retry: the connect's own first poll asks for one (no miss held it
    // off), so both hold writes have gone out once more by the time Connected reads true, and the force write
    // (which follows the current write that threw) exactly once.
    CHECK(rig.fake().count("\"cmd_id\":16,\"ihold\":6,\"irun\":10}") == 2);
    CHECK(rig.fake().count("\"cmd_id\":12,\"force\":1}") == 1);

    // Later readings (one per second) do not repeat them.
    rig.tick(12);  // 3.6 s on the task clock
    CHECK(rig.fake().count("\"cmd_id\":16") == 2);
    CHECK(rig.fake().count("\"cmd_id\":12") == 1);
    CHECK(rig.driver().get_link_fault().empty());
}

// #2030, pinned hardware-free by #2040: a unit that is not taking data fails the exchange inside the drain
// bound and names the replug. The poll is parked on the fake clock, so the Move is the only exchange and the
// fault latch (three failed polls) is never reached.
TEST_CASE("QHY Q-Focuser Snapshot - a unit not taking data is refused inside the drain bound, naming the replug",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    REQUIRE(rig.connect());

    alpacacore::test::StalledOutqGuard stalled;
    const auto started = std::chrono::steady_clock::now();
    std::string message;
    try {
        rig.driver().move(1500);
        FAIL("the Move went through on a unit that takes no data");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        message = ex.what();
    }
    const auto elapsed = std::chrono::steady_clock::now() - started;
    CHECK(message.find("not taking data") != std::string::npos);
    CHECK(message.find("unplug and replug") != std::string::npos);
    CHECK(elapsed >= 400ms);              // the 500 ms drain bound, not an instant refusal
    CHECK(elapsed < 2500ms);              // and not the 3 s reply timeout a transaction that went on would cost
    CHECK(rig.driver().get_connected());  // the node is still there: not a lost link
    // The pty delivered the command bytes before the (faked) queue depth was read, so the fake saw the move; on
    // hardware the deadline's TCOFLUSH discards the queued command, which no pty can show.
}

// #3244, the 6.0 rig check (2026-12-05, firmware 20231207): after every telemetry reply the firmware goes quiet for
// about half a second and then sends a corrupt duplicate idx-4 frame. ConformU's Halt, 0.4 s after Connect, queued
// behind the poll's position exchange (stuck in that window) and its telemetry exchange (which opened another one),
// then waited out the second window itself: 1.24 s against ConformU's 1 s STANDARD target. The fake models the
// window and the frame (set_duplicate_telemetry_frame) on the one-behind link.
namespace {
constexpr auto kQuietWindow = 600ms;  // the rig saw the frame 0.4-0.6 s after the telemetry reply; the longest

// The fake on the one-behind link with the quiet window, connected, the connect's own windows closed, then one
// tick whose telemetry reply opens a window. Returns the duplicate frames sent so far.
int open_quiet_window(QhyRig& rig) {
    rig.fake().set_one_behind(true);
    rig.fake().set_duplicate_telemetry_frame(kQuietWindow);
    REQUIRE(rig.connect());
    // Real time, not the task clock: the fake firmware's quiet window after the connect's telemetry reads.
    std::this_thread::sleep_for(kQuietWindow + 200ms);
    const int frames = rig.fake().duplicate_frames();
    const int telemetry = rig.fake().count("\"cmd_id\":4}");
    // A second on, the poll asks for telemetry again. On a busy host the connect's own telemetry reply can miss its
    // 500 ms deadline, and the driver then waits 5 s before the next request, so tick until it goes out.
    for (int i = 0; i < 6 && rig.fake().count("\"cmd_id\":4}") == telemetry; ++i) {
        alpacacore::test::tick(rig.clock(), 1100ms, kBound);
    }
    REQUIRE(rig.fake().count("\"cmd_id\":4}") == telemetry + 1);
    return frames;
}
}  // namespace

TEST_CASE("QHY Q-Focuser Snapshot - a Halt behind a poll exchange in the duplicate-frame window meets the 1 s target",
          "[qhy][focuser][snapshot][unit][fake]") {
    // A new rig for each try: a busy host can only make the Halt slower, and one behind both exchanges always is.
    CHECK(alpacacore::test::one_good_try([] {
        QhyRig rig;
        const int frames = open_quiet_window(rig);

        // The next tick's position exchange goes out inside the window and waits there for its reply, holding the
        // port; telemetry is due again after it. The Halt comes while the poll waits.
        rig.clock().advance(1100ms);
        std::this_thread::sleep_for(100ms);  // real time: the poll's position request reaches the busy fake firmware
        const auto halt_took = alpacacore::test::timed([&] { rig.driver().halt(); });
        const bool in_window = rig.fake().duplicate_frames() > frames;  // a busy host can send the Halt too late
        CHECK(rig.fake().count("\"cmd_id\":3}") == 1);

        // The poll asks again once the Halt is done, and nothing counts as a failed poll.
        REQUIRE(rig.clock().wait_for_woken_settled(kBound));
        REQUIRE(rig.clock().wait_for_waiters(1, kBound));
        rig.tick();
        CHECK_FALSE(rig.driver().get_is_moving());
        CHECK(rig.driver().get_position() == 1000);
        CHECK(rig.driver().get_link_fault().empty());
        // Was about 1.35 s: behind the position and telemetry exchanges, then a second window.
        return in_window && halt_took < 1s;
    }));
}

TEST_CASE("QHY Q-Focuser Snapshot - a reply held behind the corrupt duplicate telemetry frame is kicked out at once",
          "[qhy][focuser][snapshot][unit][fake]") {
    // A new rig for each try, as above.
    CHECK(alpacacore::test::one_good_try([] {
        QhyRig rig;
        const int frames = open_quiet_window(rig);

        // The poll is parked, so the Move is the only exchange. It goes out inside the window; the firmware reads it
        // after the corrupt frame and holds its reply for the next OUT. Real time: 100 ms into the window, so the
        // Move's own 200 ms fallback kicks (at 200 and 400 ms) fall inside it and none lands just after it closes,
        // where it would clock the reply out by chance.
        std::this_thread::sleep_for(100ms);
        rig.driver().move(1500);
        const auto returned = std::chrono::steady_clock::now();
        if (rig.fake().duplicate_frames() != frames + 1) return false;  // a busy host sent the Move too late
        CHECK(rig.fake().count("\"cmd_id\":6,\"tar\":1500}") == 1);
        CHECK(rig.driver().get_is_moving());
        // The wrapper skips the frame and kicks within kSkippedReplyKickMs (50 ms), not a whole 200 ms kick slice.
        return returned - rig.fake().last_duplicate_frame_at() < 180ms;
    }));
}

// #3244 review: a poll read that is waiting for a reply gives way as soon as a command waits, before its fallback
// pause and kick. A read whose slice came back empty used to kick once more first, an extra OUT while the command
// waited and up to about 60 ms more.
TEST_CASE("QHY Q-Focuser Snapshot - a poll read sends no kick once a command is waiting for the port",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    REQUIRE(rig.connect());
    rig.fake().set_state_muted(true);  // the next position request gets no reply: the poll waits for one

    const int positions = rig.fake().count("\"cmd_id\":5}");
    rig.clock().advance(kTick);
    // Real time: the poll's position request and its kick reach the fake, and the read waits in its first slice.
    const auto sent_by = std::chrono::steady_clock::now() + 2s;
    while (rig.fake().count("\"cmd_id\":5}") == positions && std::chrono::steady_clock::now() < sent_by) {
        std::this_thread::sleep_for(5ms);
    }
    REQUIRE(rig.fake().count("\"cmd_id\":5}") == positions + 1);
    std::this_thread::sleep_for(100ms);  // past kEmptyReplyPauseMs, inside the 200 ms kick slice

    const std::size_t before = rig.fake().wire().size();
    rig.fake().set_state_muted(false);
    const auto halt_took = alpacacore::test::timed([&] { rig.driver().halt(); });
    CHECK(halt_took < 1s);
    // The read that gave way left its reply held by the firmware, so the Halt reads on for its own (#2042).
    CHECK(halt_took >= 50ms);
    // The poll asks again at once, in the same tick: giving way is not a failed poll.
    CHECK(alpacacore::test::wait_until([&] { return rig.fake().count("\"cmd_id\":5}") == positions + 2; }, 2s));

    const auto wire = rig.fake().wire();
    std::size_t halt_at = wire.size();
    for (std::size_t i = before; i < wire.size(); ++i) {
        if (wire[i] == "{\"cmd_id\":3}") {
            halt_at = i;
            break;
        }
    }
    REQUIRE(halt_at < wire.size());
    for (std::size_t i = before; i < halt_at; ++i) {
        INFO("wire entry " << i << " before the Halt: " << (wire[i] == "\n" ? std::string("kick") : wire[i]));
        CHECK(wire[i] != "\n");
    }

    REQUIRE(rig.clock().wait_for_woken_settled(kBound));
    REQUIRE(rig.clock().wait_for_waiters(1, kBound));
    CHECK(rig.driver().get_link_fault().empty());
}

// Best of five: a loaded host slows some runs, never all, and the slower paths take 200 ms every time.
TEST_CASE("QHY Q-Focuser Snapshot - a Halt behind a waiting poll read does not sit out the read's slice",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    REQUIRE(rig.connect());
    auto best = std::chrono::steady_clock::duration::max();
    for (int run = 0; run < 5; ++run) {
        rig.fake().set_state_muted(true);
        const int positions = rig.fake().count("\"cmd_id\":5}");
        rig.clock().advance(kTick);
        REQUIRE(alpacacore::test::wait_until([&] { return rig.fake().count("\"cmd_id\":5}") == positions + 1; }, 2s));
        rig.fake().set_state_muted(false);
        const auto started = std::chrono::steady_clock::now();
        rig.driver().halt();
        best = std::min(best, std::chrono::steady_clock::now() - started);
        REQUIRE(rig.clock().wait_for_woken_settled(kBound));
        REQUIRE(rig.clock().wait_for_waiters(1, kBound));
    }
    CHECK(best < 150ms);
}

// Only another command's reply comes back to the Halt: the wrapper skips it, kicks again after 50 ms, then falls
// back to one kick per 200 ms slice until the 3 s timeout.
TEST_CASE("QHY Q-Focuser Snapshot - a skipped reply is kicked after once soon, then once per slice",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    REQUIRE(rig.connect());
    rig.fake().set_reply(3, "{\"idx\":7}");

    auto best = std::chrono::steady_clock::duration::max();
    for (int run = 0; run < 3; ++run) {
        const int kicks = rig.fake().kicks();
        const auto started = std::chrono::steady_clock::now();
        std::thread halt([&] { rig.driver().halt(); });
        // The kick behind the command, then the first fallback kick.
        const bool kicked = alpacacore::test::wait_until([&] { return rig.fake().kicks() >= kicks + 2; }, 2s);
        best = std::min(best, std::chrono::steady_clock::now() - started);
        rig.fake().send_raw("{\"idx\":3}");
        halt.join();
        REQUIRE(kicked);
    }
    CHECK(best < 150ms);

    const int kicks = rig.fake().kicks();
    require_alpaca_error([&] { rig.driver().halt(); }, static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(rig.fake().kicks() - kicks <= 20);  // about 16 in 3 s; one every 50 ms would be about 60
}

TEST_CASE("QHY Q-Focuser Snapshot - Temperature before the first telemetry reading is a DriverException",
          "[qhy][focuser][snapshot][unit][fake]") {
    // A connect within about 10 s of a move (#2041): the settings read and the first poll get no telemetry, and
    // the poll holds off before it asks again. Position is served; Temperature has no reading to serve.
    QhyRig rig;
    rig.fake().set_telemetry_muted(true);
    REQUIRE(rig.connect());

    CHECK(rig.driver().get_position() == 1000);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&]() { (void)rig.driver().get_temperature(); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.find("has not answered a telemetry request since the connect") != std::string::npos);

    rig.fake().set_position(1001);
    rig.tick();
    CHECK(rig.driver().get_position() == 1001);
    require_alpaca_error([&] { (void)rig.driver().get_temperature(); }, alpacacore::AlpacaError::DriverException);
}

// Falsified by: qhy_focuser_driver.cpp:83 delete the link_lost_at_.note(clock_.now()) call (no stamp at the loss);
// qhy_focuser_driver.cpp:167 delete the link_lost_at_.consume() call (the relink keeps the stamp).
TEST_CASE("QHY Q-Focuser Driver - a lost link is stamped once on the task clock and the next Connect clears it",
          "[qhy][focuser][snapshot][unit][fake][link-lost]") {
    using alpacacore::vendor::qhy::consume_link_lost_at_for_testing;
    QhyRig rig;
    (void)rig.connect();
    REQUIRE(rig.driver().get_position() == 1000);
    CHECK_FALSE(consume_link_lost_at_for_testing(rig.driver()).has_value());

    // The device goes quiet behind a healthy port; the silence standing past the bound is the loss.
    rig.fake().set_muted(true);
    tick(rig.clock(), 1s, kBound);
    CHECK(rig.driver().get_connected());
    CHECK_FALSE(consume_link_lost_at_for_testing(rig.driver()).has_value());
    rig.clock().advance(31s);
    REQUIRE(rig.clock().wait_for_woken_settled(kBound));
    REQUIRE_FALSE(rig.driver().get_connected());
    const auto lost_at = rig.clock().now();
    rig.clock().advance(5min);
    require_alpaca_error([&] { (void)rig.driver().get_position(); },
                         static_cast<int>(alpacacore::AlpacaError::NotConnected));  // a second failure while lost
    CHECK(consume_link_lost_at_for_testing(rig.driver()) == lost_at);

    // A loss that stands unconsumed is cleared by the relink's Connect.
    rig.fake().set_muted(false);
    REQUIRE(rig.connect());
    REQUIRE(rig.driver().get_connected());
    rig.fake().set_muted(true);
    tick(rig.clock(), 1s, kBound);
    rig.clock().advance(31s);
    REQUIRE(rig.clock().wait_for_woken_settled(kBound));
    REQUIRE_FALSE(rig.driver().get_connected());
    rig.fake().set_muted(false);
    REQUIRE(rig.connect());
    REQUIRE(rig.driver().get_connected());
    CHECK_FALSE(consume_link_lost_at_for_testing(rig.driver()).has_value());
}

TEST_CASE("QHY Q-Focuser Snapshot - Halt refuses before the first position poll publishes Connected",
          "[qhy][focuser][snapshot][unit][fake]") {
    QhyRig rig;
    // The serial wrapper has connected, but the driver still needs its first frame.
    rig.fake().hold_next_reply_to(5, 900ms);
    rig.driver().connect();
    REQUIRE(alpacacore::test::wait_until([&] { return rig.fake().count("\"cmd_id\":5}") == 1; }, 2s));
    REQUIRE_FALSE(rig.driver().get_connected());

    require_alpaca_error([&] { rig.driver().halt(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver().get_connecting(); }, 3s));
    CHECK(rig.driver().get_connected());
    CHECK(rig.fake().count("\"cmd_id\":3}") == 0);
}

TEST_CASE("QHY Q-Focuser Snapshot - the first failed position poll stamps a lost link",
          "[qhy][focuser][snapshot][unit][fake][link-lost]") {
    QhyRig rig;
    REQUIRE(rig.connect());
    REQUIRE(rig.driver().get_connected());
    const QhyWriteLoss loss(QhyWriteLoss::fail_position);

    rig.settle_tick(kTick);

    CHECK_FALSE(rig.driver().get_connected());
    CHECK(alpacacore::vendor::qhy::consume_link_lost_at_for_testing(rig.driver()) == rig.clock().now());
}

// Decision 0009 rule 2a, seen on the rig (#3474, ASIAIR Plus, 7.0.0-beta.2): a pulled cable logged the wrapper's
// "link lost (port released)", then the poll went on against the released port and three ticks later logged
// "Communications compromised" at ERROR, polling until the 30 s staleness bound. The loss ends the poll in the tick
// that finds it: one release, no fault, Connected false and NotConnected throughout, and Connected=true relinks.
// Falsified by: qhy_focuser_driver.cpp probe() without state_.lose_link() (the poll stays parked on the clock, the
// on-lost release has not run, and the fault latches three ticks on).
TEST_CASE("QHY Q-Focuser Snapshot - a pulled port ends the poll in that tick with one release and no fault",
          "[qhy][focuser][snapshot][unit][fake][link-lost]") {
    QhyRig rig;
    REQUIRE(rig.connect());
    std::atomic<int> faults{0};
    std::atomic<int> released{0};
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Info, [&](auto, std::string_view message) {
        if (message.find("Communications compromised") != std::string_view::npos) ++faults;
        if (message.find("(port released)") != std::string_view::npos) ++released;
    });
    {
        const QhyWriteLoss loss(QhyWriteLoss::fail_position);
        rig.settle_tick(kTick);
    }

    CHECK_FALSE(rig.driver().get_connected());
    CHECK(rig.poll_ended());
    for (int i = 0; i < 3; ++i) rig.settle_tick(kTick);  // one cycle each: three failed polls would latch
    CHECK(faults.load() == 0);
    CHECK(released.load() == 1);
    CHECK(rig.driver().get_link_fault() == "no answer to the state poll");
    CHECK(rig.driver().get_device_state().empty());
    require_alpaca_error([&] { (void)rig.driver().get_position(); },
                         static_cast<int>(alpacacore::AlpacaError::NotConnected));
    require_alpaca_error([&] { rig.driver().move(1200); }, static_cast<int>(alpacacore::AlpacaError::NotConnected));

    // No autonomous reconnect: Connected=true relinks on the same port and polls again.
    rig.fake().set_position(1500);
    REQUIRE(rig.connect());
    CHECK(rig.driver().get_connected());
    CHECK(rig.driver().get_position() == 1500);
    CHECK(rig.driver().get_link_fault().empty());
}
