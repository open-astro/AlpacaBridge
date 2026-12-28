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

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/astroasis/astroasis_focuser_driver.h>
#include <alpacacore/vendor/astroasis/astroasis_hid_transport.h>
#include <alpacacore/vendor/astroasis/astroasis_protocol_wrapper.h>
#include <alpacacore/version.h>
#ifdef ALPACACORE_ENABLE_GEMINI
#include <alpacacore/vendor/gemini/gemini_focuser_driver.h>
#endif
#include <hidapi/hidapi.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <typeinfo>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "connect_hold_gate.h"
#include "driver_rig.h"
#include "fake_astroasis_hid.h"
#include "fake_task_clock.h"
#include "locked_astroasis_hid_transport.h"

namespace {

using alpacacore::test::require_alpaca_error;
using alpacacore::test::tick;

using alpacacore::test::FakeHidState;
using alpacacore::test::FakeHidTransport;

// Longer than the poll period (100 ms) so one advance() is one tick.
constexpr auto kTick = std::chrono::milliseconds(150);
constexpr auto kBound = std::chrono::milliseconds(5000);

struct AstroasisFake {
    std::shared_ptr<FakeHidState> state = std::make_shared<FakeHidState>();
};

// The driver on a FakeHidTransport and a fake clock, not yet connected.
struct AstroasisRig : alpacacore::test::PolledRig<AstroasisFake, alpacacore::FocuserDriver> {
    AstroasisRig()
        : PolledRig({kTick, kBound}, [](AstroasisFake& fake, alpacacore::test::FakeTaskClock& clock) {
              return alpacacore::vendor::astroasis::create_astroasis_focuser(
                  0, "/dev/hidraw-fake", std::make_unique<FakeHidTransport>(fake.state), clock);
          }) {}
};

int closes(AstroasisRig& rig) {
    std::lock_guard<std::mutex> lock(rig.fake().state->mutex);
    return rig.fake().state->closes;
}

}  // namespace

// Falsified by: astroasis_focuser_driver.cpp:read_status() getter reads the device again (a poll-less cache refill).
TEST_CASE("Astroasis Focuser Driver - getters between poll ticks cause no device calls",
          "[astroasis][focuser][snapshot][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    (void)rig.connect();
    CHECK(rig.driver().get_position() == 1234);
    CHECK_FALSE(rig.driver().get_is_moving());
    const int after_connect = state->transactions();

    // A client that polls slower than the old 100 ms cache lifetime: real time
    // passes, the fake clock does not, so no tick runs.
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    for (int i = 0; i < 50; ++i) {
        (void)rig.driver().get_position();
        (void)rig.driver().get_is_moving();
        (void)rig.driver().get_temperature();
    }
    CHECK(state->transactions() == after_connect);

    // The next tick measures the device once and the getters follow.
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->position = 4321;
    }
    CHECK(rig.driver().get_position() == 1234);  // unchanged until the tick
    rig.tick();
    CHECK(rig.driver().get_position() == 4321);
    CHECK(state->transactions() == after_connect + 1);
}

// Falsified by: polled_state.h:102 start() delete the first poll_once() at connect.
TEST_CASE("Astroasis Focuser Driver - DeviceState reads the device not at all",
          "[astroasis][focuser][snapshot][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    (void)rig.connect();
    REQUIRE(rig.driver().get_connected());
    const int after_connect = state->transactions();
    CHECK(state->status_reads >= 1);  // the first frame was taken during connect

    const auto device_state = rig.driver().get_device_state();
    CHECK_FALSE(device_state.empty());
    CHECK(state->transactions() == after_connect);
}

TEST_CASE("Astroasis Focuser Driver - static members never touch the device", "[astroasis][focuser][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    (void)rig.connect();
    const int after_connect = state->transactions();

    for (int i = 0; i < 5; ++i) {
        CHECK(rig.driver().get_max_step() == 50000);
        CHECK(rig.driver().get_max_increment() == 50000);
    }
    CHECK(state->transactions() == after_connect);
}

// Falsified by: astroasis_focuser_driver.cpp:move():324 delete the state_.write() after move_to.
TEST_CASE("Astroasis Focuser Driver - Move and Halt write through to the frame",
          "[astroasis][focuser][snapshot][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    state->move_reports_moving = false;  // the device's own answer would say "not moving"
    (void)rig.connect();

    CHECK_FALSE(rig.driver().get_is_moving());
    const int reads_before = state->status_reads;
    rig.driver().move(2000);
    CHECK(rig.driver().get_is_moving());  // before any poll ran
    CHECK(state->status_reads == reads_before);
    rig.driver().halt();
    CHECK_FALSE(rig.driver().get_is_moving());
    rig.driver().move(3000);
    CHECK(rig.driver().get_is_moving());
    rig.driver().halt();
    CHECK_FALSE(rig.driver().get_is_moving());
    CHECK(state->status_reads == reads_before);

    // The poll that follows measures the device again.
    rig.tick();
    CHECK(state->status_reads == reads_before + 1);
}

// Runs `act` (a Move or Halt) with its exchange held open and a poll queued behind it, then releases both.
// The poll took its token before the write landed, so a frame it publishes would overwrite the write.
void act_during_poll(const std::shared_ptr<FakeHidState>& state, alpacacore::test::FakeTaskClock& clock,
                     std::uint8_t cmd, const std::function<void()>& act) {
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->gate_cmd = cmd;
        state->gate_entered = false;
    }
    std::thread actor(act);
    {
        std::unique_lock<std::mutex> lock(state->mutex);
        REQUIRE(state->cv.wait_for(lock, kBound, [&] { return state->gate_entered; }));
    }
    clock.advance(kTick);
    // The woken poll body blocks on the wrapper, not on the clock, so the clock
    // does not settle until the exchange is released.
    CHECK_FALSE(clock.wait_for_woken_settled(std::chrono::milliseconds(300)));
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->gate_cmd = 0;
    }
    state->cv.notify_all();
    actor.join();
    REQUIRE(clock.wait_for_woken_settled(kBound));
    REQUIRE(clock.wait_for_waiters(1, kBound));
}

// The overlapped poll sampled after the failed exchange released the wrapper, so its frame is real data
// (decision 0010, point 4) and may land before or after the catch write: 1234 or 5555 are both right.
// What must hold is that nothing invents a value and the next poll measures the device.
// Falsified by: astroasis_focuser_driver.cpp:move() catch block writes frame.position = position instead
// of an empty frame write (the position reads 2000 after the failed move).
TEST_CASE("Astroasis Focuser Driver - the next poll measures the device after a failed move",
          "[astroasis][focuser][snapshot][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    (void)rig.connect();
    REQUIRE(rig.driver().get_position() == 1234);

    state->fail_move = true;  // the device moves, the reply is lost
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->position = 5555;
    }
    act_during_poll(state, rig.clock(), 0x36, [&] {
        require_alpaca_error([&] { rig.driver().move(2000); }, alpacacore::AlpacaError::InvalidValue);
    });
    const int overlapped = rig.driver().get_position();
    CHECK((overlapped == 1234 || overlapped == 5555));  // dropped, or measured after the failed exchange
    rig.tick();
    CHECK(rig.driver().get_position() == 5555);  // the next poll measured the device
    CHECK(rig.driver().get_is_moving());
}

// Same as the move twin: the overlapped poll's frame is real data, so 1234 or 5555 are both right.
// Falsified by: astroasis_focuser_driver.cpp:halt() catch block writes frame.position = 0 instead of
// an empty frame write (the position reads 0 after the failed halt).
TEST_CASE("Astroasis Focuser Driver - the next poll measures the device after a failed halt",
          "[astroasis][focuser][snapshot][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    (void)rig.connect();
    rig.driver().move(2000);
    REQUIRE(rig.driver().get_is_moving());

    state->fail_halt = true;  // the device stops, the reply is lost
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->position = 5555;
    }
    act_during_poll(state, rig.clock(), 0x37,
                    [&] { require_alpaca_error([&] { rig.driver().halt(); }, alpacacore::AlpacaError::InvalidValue); });
    const int overlapped = rig.driver().get_position();
    CHECK((overlapped == 1234 || overlapped == 5555));  // dropped, or measured after the failed exchange
    rig.tick();
    CHECK(rig.driver().get_position() == 5555);
    CHECK_FALSE(rig.driver().get_is_moving());  // the next poll measured the stop
}

// Falsified by: polled_state.h:201 poll_once() take begin_poll() after the device read instead of
// before.
TEST_CASE("Astroasis Focuser Driver - a poll that overlaps a write drops its frame",
          "[astroasis][focuser][snapshot][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    state->move_reports_moving = false;
    (void)rig.connect();
    REQUIRE_FALSE(rig.driver().get_is_moving());

    // The Move's write lands before the queued poll reads the device, which
    // still answers "not moving".
    act_during_poll(state, rig.clock(), 0x36, [&] { rig.driver().move(2000); });

    // The poll's frame (moving=false) was dropped; the write-through stands.
    CHECK(rig.driver().get_is_moving());
    rig.tick();
    CHECK_FALSE(rig.driver().get_is_moving());  // the next poll publishes normally
}

// Falsified by: astroasis_focuser_driver.cpp:set_connected() delete protocol_.disconnect() in the MaxStep catch at
// connect.
TEST_CASE("Astroasis Focuser Driver - failed MaxStep read at connect closes the handle", "[astroasis][focuser][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    state->fail_config = true;
    require_alpaca_error([&] { rig.driver().set_connected(true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK_FALSE(rig.driver().get_connected());
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        CHECK(state->closes >= 1);
        state->fail_config = false;
    }
    rig.driver().set_connected(true);
    CHECK(rig.driver().get_connected());
    CHECK(rig.driver().get_max_step() == 50000);
}

// Falsified by: astroasis_focuser_driver.cpp:39 kFaultThreshold raised from 3 to 100 (the link never latches).
TEST_CASE("Astroasis Focuser Driver - failed polls are not served once the link latches",
          "[astroasis][focuser][snapshot][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    (void)rig.connect();
    REQUIRE(rig.driver().get_position() == 1234);

    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->dead = true;
        state->position = 9999;
    }
    // Below the threshold the last good frame is still served (decision 0010:
    // stale is never a refusal); a failed poll publishes nothing.
    for (int i = 0; i < 2; ++i) {
        rig.tick();
        CHECK(rig.driver().get_position() == 1234);
    }
    CHECK(rig.driver().get_link_fault().empty());
    // The third failed poll latches: DriverException naming the link, Connected untouched.
    rig.tick();
    try {
        (void)rig.driver().get_position();
        FAIL("expected a throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(std::string(ex.what()).find("communications compromised") != std::string::npos);
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
    }
    CHECK(rig.driver().get_connected());
    CHECK(rig.driver().get_max_step() == 50000);  // static metadata keeps answering
    CHECK_FALSE(rig.driver().get_link_fault().empty());

    // The device answers again but no poll has run: Move is refused by the
    // latch (nothing reaches the device), Halt is never refused.
    int moves_before = 0;
    int halts_before = 0;
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->dead = false;
        moves_before = state->moves;
        halts_before = state->halts;
    }
    try {
        rig.driver().move(2000);
        FAIL("expected a throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
    }
    CHECK_NOTHROW(rig.driver().halt());
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        CHECK(state->moves == moves_before);
        CHECK(state->halts == halts_before + 1);
    }
    rig.tick();
    CHECK(rig.driver().get_position() == 9999);  // recovers with no reconnect
    CHECK(rig.driver().get_link_fault().empty());
}

// Decision 0009 rule 2a (#3474): a removed hidraw node ends the poll in the tick that finds it. The on-lost callback
// releases the transport once; later advances run no poll, so no "Communications compromised" fault is latched or
// logged against the gone node, and the link fault keeps the transport text.
// Falsified by: astroasis_protocol_wrapper.cpp send_command() drop the link_lost_ latch on a failed hid write
// (Connected stays true after the failed poll).
// Falsified by: astroasis_focuser_driver.cpp probe() without state_.lose_link() in the get_status() catch (the poll
// stays parked after the loss and the transport is not released in that tick; the next poll's entry check ends it).
TEST_CASE("Astroasis Focuser Driver - a removed transport drops Connected at once, not after the staleness bound",
          "[astroasis][focuser][snapshot][unit][link-lost]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    REQUIRE(rig.connect());
    std::atomic<int> faults{0};
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Error, [&](auto, std::string_view message) {
        if (message.find("Communications compromised") != std::string_view::npos) ++faults;
    });

    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->removed = true;
    }
    // One failed poll, far short of the 3-failure fault latch and the 30 s bound.
    rig.settle_tick(kTick);
    CHECK_FALSE(rig.driver().get_connected());
    CHECK(rig.poll_ended());
    CHECK(closes(rig) == 1);
    CHECK(rig.driver().get_link_fault() == "HID transport error");
    require_alpaca_error([&] { (void)rig.driver().get_position(); }, alpacacore::AlpacaError::NotConnected);

    // Three more periods would latch the poll fault if the poll still ran (decision 0009, point 5).
    for (int i = 0; i < 3; ++i) rig.settle_tick(kTick);
    CHECK(faults.load() == 0);
    CHECK(closes(rig) == 1);
    CHECK(rig.driver().get_link_fault() == "HID transport error");

    // Connected=true over the dead link reconnects instead of taking the idempotency return; the teardown closes
    // nothing twice.
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->removed = false;
    }
    rig.driver().set_connected(true);
    CHECK(rig.driver().get_connected());
    CHECK(rig.driver().get_position() == 1234);
    CHECK(closes(rig) == 1);
}

// Falsified by: polled_state.h:206 latch_lost() (note_failure() calls it, :253) drop the
// lost_.exchange(true) latch past kLinkStalenessBound.
TEST_CASE("Astroasis Focuser Driver - a link silent past the staleness bound drops Connected",
          "[astroasis][focuser][snapshot][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    (void)rig.connect();
    REQUIRE(rig.driver().get_position() == 1234);

    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->dead = true;
    }
    rig.tick();
    CHECK(rig.driver().get_position() == 1234);  // stale, still served
    CHECK(rig.driver().get_connected());

    rig.clock().advance(std::chrono::seconds(31));
    REQUIRE(rig.clock().wait_for_woken_settled(kBound));
    CHECK_FALSE(rig.driver().get_connected());
    require_alpaca_error([&] { (void)rig.driver().get_position(); }, alpacacore::AlpacaError::NotConnected);
    try {
        (void)rig.driver().get_is_moving();
        FAIL("expected a throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::NotConnected);
    }
    CHECK(rig.driver().get_device_state().empty());
    CHECK_FALSE(rig.driver().get_link_fault().empty());
    const auto deadline = std::chrono::steady_clock::now() + kBound;
    while (rig.clock().waiter_count() != 0 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    CHECK(rig.clock().waiter_count() == 0);  // the poll ended with the loss
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        CHECK(state->closes >= 1);  // the transport was released
    }

    // No autonomous reconnect, but Connected=true relinks and serves a fresh frame.
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->dead = false;
        state->position = 777;
    }
    rig.driver().set_connected(true);
    CHECK(rig.driver().get_connected());
    CHECK(rig.driver().get_position() == 777);
    CHECK(rig.driver().get_link_fault().empty());
}

// Falsified by: astroasis_focuser_driver.cpp:308 move() replace served_frame() with a throw_if_faulted()-only gate
// (a Move against a frame older than the staleness bound reaches the wire).
TEST_CASE("Astroasis Focuser Driver - a Move against a frame older than the staleness bound is refused",
          "[astroasis][focuser][snapshot][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    (void)rig.connect();
    REQUIRE(rig.driver().get_position() == 1234);

    // Park the poll inside its status exchange, so it cannot latch the loss
    // itself, and let the held frame age past util::kLinkStalenessBound (30 s).
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->gate_cmd = 0x32;
        state->gate_entered = false;
    }
    rig.clock().advance(kTick);
    {
        std::unique_lock<std::mutex> lock(state->mutex);
        REQUIRE(state->cv.wait_for(lock, kBound, [&] { return state->gate_entered; }));
    }
    rig.clock().advance(std::chrono::seconds(31));

    // The Move runs on its own thread: with the gate removed it would reach
    // the wire and wait behind the held exchange.
    std::atomic<bool> finished{false};
    int code = 0;
    std::thread mover([&] {
        try {
            rig.driver().move(2000);
        } catch (const alpacacore::AlpacaException& ex) {
            code = ex.error_code();
        }
        finished = true;
    });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!finished && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->gate_cmd = 0;
    }
    state->cv.notify_all();
    mover.join();
    CHECK(finished.load());
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        CHECK(state->moves == 0);  // no move command was sent
    }
    CHECK_FALSE(rig.driver().get_connected());  // the refused Move latched the loss
}

// Falsified by: astroasis_focuser_driver.cpp:device_state_age() delete the override (the stamp is the request time).
TEST_CASE("Astroasis Focuser Driver - DeviceState TimeStamp is when the frame was measured",
          "[astroasis][focuser][snapshot][unit]") {
    AstroasisRig rig;
    (void)rig.connect();

    rig.clock().advance(std::chrono::milliseconds(90));  // under the 100 ms period: no poll, the frame ages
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
    CHECK(behind >= std::chrono::milliseconds(60));  // the 90 ms frame age; a request-time stamp is ~0
    CHECK(behind < std::chrono::milliseconds(5000));
}

// Falsified by: astroasis_focuser_driver.cpp:set_connected():210 delete state_.stop_and_join() on disconnect.
TEST_CASE("Astroasis Focuser Driver - disconnect stops the poll", "[astroasis][focuser][snapshot][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    (void)rig.connect();
    rig.driver().set_connected(false);
    CHECK(rig.clock().waiter_count() == 0);
    const int reads = state->status_reads;
    rig.clock().advance(kTick);
    CHECK(state->status_reads == reads);
    require_alpaca_error([&] { (void)rig.driver().get_position(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Astroasis Focuser Driver - Defaults", "[astroasis][focuser][unit]") {
    auto driver = alpacacore::vendor::astroasis::create_astroasis_focuser(0, "/dev/hidraw0");

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Focuser);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "Astroasis Oasis Focuser");
}

TEST_CASE("Astroasis Focuser Driver - Metadata", "[astroasis][focuser][unit]") {
    auto driver = alpacacore::vendor::astroasis::create_astroasis_focuser(0, "/dev/hidraw0");

    CHECK(driver->get_description() == "Astroasis Oasis Focuser Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore Astroasis Focuser Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "ASTROASIS_FOCUSER_0");
}

TEST_CASE("Astroasis Focuser Driver - Disconnected Behavior", "[astroasis][focuser][unit]") {
    auto driver = alpacacore::vendor::astroasis::create_astroasis_focuser(1, "/dev/hidraw0");

    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_absolute() == true);
    // open-astro#309: TempCompAvailable and TempComp are properties, so a
    // disconnected read refuses rather than answering. These used to assert
    // the value, which is what let the missing connection check survive.
    require_alpaca_error([&]() { (void)driver->get_temp_comp_available(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_temp_comp(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(driver->get_supported_actions().empty());

    // Platform 7 DeviceState: while disconnected the operational getters throw
    // and are omitted, and TimeStamp itself is withheld too, leaving the
    // ASCOM-required empty list.
    const auto state = driver->get_device_state();
    bool has_timestamp = false;
    for (const auto& entry : state) {
        REQUIRE(entry.name != "Connected");
        if (entry.name == "TimeStamp") {
            has_timestamp = true;
        }
    }
    REQUIRE_FALSE(has_timestamp);

    require_alpaca_error([&]() { driver->get_is_moving(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_max_step(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_max_increment(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_step_size(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_temperature(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->halt(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move(0); }, alpacacore::AlpacaError::NotConnected);

    require_alpaca_error([&]() { driver->set_temp_comp(true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->action("noop", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("Astroasis Focuser Driver - Connecting State", "[astroasis][focuser][unit]") {
    auto driver = alpacacore::vendor::astroasis::create_astroasis_focuser(0, "/dev/hidraw0");

    REQUIRE(driver->get_connecting() == false);
    REQUIRE(driver->get_connected() == false);
}

TEST_CASE("Astroasis Focuser Driver - Device Number Assignment", "[astroasis][focuser][unit]") {
    auto driver0 = alpacacore::vendor::astroasis::create_astroasis_focuser(0, "/dev/hidraw0");
    auto driver1 = alpacacore::vendor::astroasis::create_astroasis_focuser(1, "/dev/hidraw1");
    auto driver5 = alpacacore::vendor::astroasis::create_astroasis_focuser(5, "/dev/hidraw2");

    REQUIRE(driver0->get_device_number() == 0);
    REQUIRE(driver1->get_device_number() == 1);
    REQUIRE(driver5->get_device_number() == 5);
}

TEST_CASE("Astroasis Focuser Driver - Unique IDs", "[astroasis][focuser][unit]") {
    auto driver0 = alpacacore::vendor::astroasis::create_astroasis_focuser(0, "/dev/hidraw0");
    auto driver1 = alpacacore::vendor::astroasis::create_astroasis_focuser(1, "/dev/hidraw1");

    REQUIRE(driver0->get_unique_id() != driver1->get_unique_id());
    CHECK(driver0->get_unique_id() == "ASTROASIS_FOCUSER_0");
    CHECK(driver1->get_unique_id() == "ASTROASIS_FOCUSER_1");
}

namespace {

// Inner transport that reports the most calls ever inside it at once. Each call dwells long enough for a
// second thread to enter if nothing serialises them.
struct OverlapProbe {
    std::atomic<int> inside{0};
    std::atomic<int> max_inside{0};
    std::atomic<int> calls{0};
};

class OverlapProbeTransport final : public alpacacore::vendor::astroasis::AstroasisHidTransport {
public:
    explicit OverlapProbeTransport(std::shared_ptr<OverlapProbe> probe) : probe_(std::move(probe)) {}
    bool open(const std::string&) override { return dwell(), true; }
    void close() override { dwell(); }
    int write(const std::uint8_t*, std::size_t length) override { return dwell(), static_cast<int>(length); }
    int read(std::uint8_t*, std::size_t, int) override { return dwell(), 0; }

private:
    void dwell() {
        const int now = probe_->inside.fetch_add(1) + 1;
        int seen = probe_->max_inside.load();
        while (now > seen && !probe_->max_inside.compare_exchange_weak(seen, now)) {
        }
        probe_->calls.fetch_add(1);
        std::this_thread::sleep_for(std::chrono::microseconds(200));
        probe_->inside.fetch_sub(1);
    }

    std::shared_ptr<OverlapProbe> probe_;
};

}  // namespace

// Falsified by: locked_astroasis_hid_transport.h: write() and read() forward without the lock_guard.
TEST_CASE("Astroasis FakeHid Locked decorator - concurrent write and read never overlap in the inner transport",
          "[astroasis][focuser][unit]") {
    auto probe = std::make_shared<OverlapProbe>();
    alpacacore::test::LockedAstroasisHidTransport locked(std::make_unique<OverlapProbeTransport>(probe));
    constexpr int kIterations = 200;
    std::array<std::uint8_t, 8> buffer{};
    std::thread writer([&] {
        for (int i = 0; i < kIterations; ++i) locked.write(buffer.data(), buffer.size());
    });
    std::thread reader([&] {
        std::array<std::uint8_t, 8> in{};
        for (int i = 0; i < kIterations; ++i) locked.read(in.data(), in.size(), 0);
    });
    writer.join();
    reader.join();
    locked.open("/dev/hidraw-fake");
    locked.close();
    CHECK(probe->calls.load() == 2 * kIterations + 2);
    CHECK(probe->max_inside.load() == 1);
}

// Falsified by: astroasis_protocol_wrapper.cpp:136: HidapiTransport::open() returns true without a hidapi open.
TEST_CASE("Astroasis Focuser Driver - by-path factory builds the hidapi transport", "[astroasis][focuser][unit]") {
    // The sentinel is not on the hidapi stub's bus, so only the hidapi transport's open fails on it with this
    // message; a fake or mute transport would connect or fail later, in the handshake.
    auto driver = alpacacore::vendor::astroasis::create_astroasis_focuser(0, "/dev/hidraw-alpacabridge-absent");
    REQUIRE_FALSE(driver->get_connected());
    try {
        driver->set_connected(true);
        FAIL("Expected AlpacaException");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(std::string(ex.what()).find("Failed to open Astroasis focuser HID device") != std::string::npos);
    }
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: astroasis_focuser_driver.cpp: set_connected() drop the connect's first-frame check (a connect whose
// first state poll was lost succeeds with no frame).
TEST_CASE("Astroasis Focuser Driver - a getter after a successful connect never throws DriverException",
          "[astroasis][focuser][snapshot][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    state->fail_status = true;
    // Both first polls are lost: the connect is refused, so no getter can run on a
    // session without a frame, and the refused connect leaves nothing behind.
    require_alpaca_error([&] { rig.driver().set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(rig.driver().get_connected());
    CHECK(state->closes == 1);  // the refused connect released the transport
    state->fail_status = false;
    // The port was released: a connect with replies back succeeds and serves a frame.
    REQUIRE_NOTHROW(rig.driver().set_connected(true));
    CHECK_NOTHROW(rig.driver().get_position());
    CHECK_NOTHROW(rig.driver().get_is_moving());
}

// Falsified by: astroasis_protocol_wrapper.cpp:send_command() drop the link_lost_ latch on a failed hid read.
// Falsified by: astroasis_focuser_driver.cpp probe() without state_.lose_link() in the get_status() catch (the poll
// stays parked on the clock and the transport is not released).
TEST_CASE("Astroasis Focuser Driver - a failed HID read drops Connected at once while writes succeed",
          "[astroasis][focuser][snapshot][unit][link-lost]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    REQUIRE(rig.connect());
    REQUIRE(rig.driver().get_connected());

    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->read_fails = true;
    }
    rig.settle_tick(kTick);  // the read error is the loss: the poll ends in this tick
    CHECK_FALSE(rig.driver().get_connected());
    CHECK(rig.poll_ended());
    CHECK(closes(rig) == 1);
    require_alpaca_error([&] { (void)rig.driver().get_position(); }, alpacacore::AlpacaError::NotConnected);
}

// Issue #1757 slice 2a: the tier-2 contract sweep cannot hold this driver's connect open (FakeHidTransport answers
// in-process with no delay), so the sweep's "Disconnect during a connect returns at once" case runs here over the
// fake's gate instead: the connect's first status exchange (0x32) is held. Before, disconnect() joined the connect
// thread and tore down before it returned (commit 3ded11bd), so it waited for the held exchange.
// Falsified by: astroasis_focuser_driver.cpp disconnect() going back to stop_connection_thread() plus
// set_connected(false).
TEST_CASE("Astroasis Focuser Driver - a Disconnect during a connect returns at once (#1757)",
          "[astroasis][focuser][unit][issue1757]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->gate_cmd = 0x32;
        state->gate_entered = false;
    }
    rig.driver().connect();
    {
        std::unique_lock<std::mutex> lock(state->mutex);
        REQUIRE(state->cv.wait_for(lock, kBound, [&] { return state->gate_entered; }));
    }
    REQUIRE(rig.driver().get_connecting());
    // The test opens the gate once it has read Connecting, not after a fixed time: a timed opener could fire in a
    // scheduler pause before disconnect() ran, and Connecting then read false with a correct driver. A disconnect
    // that waits for the connect never lets the test get there, so the opener also fires on its own after
    // ConnectHoldGate::kCap (connect_hold_gate.h): that disconnect returns late and fails the timing check.
    std::promise<void> checked;
    std::thread opener([&state, done = checked.get_future()] {
        (void)done.wait_for(alpacacore::test::ConnectHoldGate::kCap);
        {
            std::lock_guard<std::mutex> lock(state->mutex);
            state->gate_cmd = 0;
        }
        state->cv.notify_all();
    });
    const auto t0 = std::chrono::steady_clock::now();
    rig.driver().disconnect();
    const auto call = std::chrono::steady_clock::now() - t0;
    const bool connecting_on_return = rig.driver().get_connecting();
    checked.set_value();
    opener.join();
    CHECK(call < std::chrono::milliseconds(100));
    CHECK(connecting_on_return);  // the disconnect is queued behind the held connect
    const auto deadline = std::chrono::steady_clock::now() + kBound;
    while (rig.driver().get_connecting() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    CHECK_FALSE(rig.driver().get_connecting());
    CHECK_FALSE(rig.driver().get_connected());
}

// Falsified by: fake_astroasis_hid.h:advance_travel() jumps position to travel_target at once (the mid-travel check
// fails) or never clears `moving` (the arrival checks fail).
TEST_CASE("Astroasis Focuser Driver - FakeHidTransport travel mode: a Move travels to its target over time",
          "[astroasis][focuser][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    state->travel_rate = 1000;
    REQUIRE(rig.connect());

    rig.driver().move(5000);  // 3766 steps from 1234: 3.8 s at this rate
    // real time the fake's motor travels first
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    rig.tick();
    CHECK(rig.driver().get_is_moving());
    CHECK(rig.driver().get_position() > 1234);
    CHECK(rig.driver().get_position() < 5000);

    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->travel_rate = 1000000;  // the rest of the way in a few ms
    }
    const auto deadline = std::chrono::steady_clock::now() + kBound;
    while (rig.driver().get_is_moving() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        rig.tick();
    }
    CHECK_FALSE(rig.driver().get_is_moving());
    CHECK(rig.driver().get_position() == 5000);
}

// Falsified by: fake_astroasis_hid.h case 0x37 clears `moving` without first calling advance_travel() (the halt
// leaves the position at its start).
TEST_CASE("Astroasis Focuser Driver - FakeHidTransport travel mode: a Halt stops the travelling motor where it is",
          "[astroasis][focuser][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    state->travel_rate = 1000;
    REQUIRE(rig.connect());

    rig.driver().move(5000);
    // real time the motor travels before the halt
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    rig.driver().halt();
    rig.tick();
    CHECK_FALSE(rig.driver().get_is_moving());
    const int stopped = rig.driver().get_position();
    CHECK(stopped > 1234);
    CHECK(stopped < 5000);
    // real time a running motor would travel
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    rig.tick();
    CHECK(rig.driver().get_position() == stopped);
}

// ---- #2879: the lines no case ran, through the fake's knobs and the hidapi stubs ----

namespace {

using alpacacore::test::error_code_of;
using alpacacore::test::HidapiStubBus;
using alpacacore::test::HidapiStubDevice;
using alpacacore::vendor::astroasis::AstroasisProtocolWrapper;

// One request/reply exchange straight on a FakeHidTransport: [0][cmd][len][payload] out, the reply back.
struct FakeExchange {
    int bytes = 0;
    std::array<std::uint8_t, 64> in{};
};

FakeExchange exchange(FakeHidTransport& transport, std::uint8_t cmd, std::vector<std::uint8_t> payload = {}) {
    std::array<std::uint8_t, 65> out{};
    out[1] = cmd;
    out[2] = static_cast<std::uint8_t>(payload.size());
    std::copy(payload.begin(), payload.end(), out.begin() + 3);
    transport.write(out.data(), out.size());
    FakeExchange reply;
    reply.bytes = transport.read(reply.in.data(), reply.in.size(), 100);
    return reply;
}

// A connected protocol wrapper over a FakeHidTransport on `state`.
std::unique_ptr<AstroasisProtocolWrapper> connected_wrapper(const std::shared_ptr<FakeHidState>& state) {
    auto wrapper = std::make_unique<AstroasisProtocolWrapper>(std::make_unique<FakeHidTransport>(state));
    wrapper->connect("/dev/hidraw-fake");
    return wrapper;
}

double internal_temperature_at(std::int32_t adc) {
    auto state = std::make_shared<FakeHidState>();
    state->internal_adc = adc;
    return connected_wrapper(state)->get_status().temperature_internal;
}

}  // namespace

// Falsified by: fake_astroasis_hid.h write() case 0x32 sends the fixed 2048 / 0x80000000 / 0 status bytes again
// instead of internal_adc, external_raw and external_detected.
TEST_CASE("Astroasis FakeHid knobs - status bytes, the Move target, short and mis-echoed replies, a throwing close",
          "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    FakeHidTransport transport(state);
    state->internal_adc = 0x0ABC;
    state->external_raw = 0x00000190;
    state->external_detected = 1;
    auto status = exchange(transport, 0x32);
    REQUIRE(status.bytes == 64);
    CHECK(status.in[0] == 0x32);
    CHECK(status.in[1] == 14);
    CHECK(std::vector<std::uint8_t>(status.in.begin() + 2, status.in.begin() + 11) ==
          std::vector<std::uint8_t>{0x00, 0x00, 0x0A, 0xBC, 0x00, 0x00, 0x01, 0x90, 0x01});

    (void)exchange(transport, 0x36, {0x00, 0x00, 0x13, 0x88});
    CHECK(state->move_target == 5000);
    (void)exchange(transport, 0x36, {0xFF, 0xFF, 0xFF, 0xFB});
    CHECK(state->move_target == -5);

    (void)exchange(transport, 0x3a);
    CHECK(state->config_reads == 1);  // counted, and left unanswered: the length byte is not 40
    state->reply_bytes = 2;
    CHECK(exchange(transport, 0x37).bytes == 2);
    state->reply_bytes = 0;
    state->wrong_echo = true;
    CHECK(exchange(transport, 0x37).in[0] == (0x37 ^ 0xFF));

    state->close_throws = true;
    CHECK_THROWS_AS(transport.close(), std::runtime_error);
    CHECK_NOTHROW(transport.close());  // one shot
    CHECK(state->closes == 2);
}

// Falsified by: astroasis_hidapi_stubs.cpp hid_free_enumeration() leaves the list in `enumerations` (the live count
// stays 1).
TEST_CASE("Astroasis FakeHid hidapi stub - lists the asked VID:PID, opens only a listed path, answers the protocol",
          "[astroasis][focuser][unit]") {
    auto oasis = std::make_shared<FakeHidState>();
    {
        HidapiStubBus bus(
            {{"/stub/oasis-a", oasis}, {""}, {"/stub/other", std::make_shared<FakeHidState>(), 0x1234, 0x5678}});
        REQUIRE(hid_init() == 0);
        hid_device_info* devs = hid_enumerate(0x338F, 0xA0F0);
        std::vector<std::string> paths;
        for (hid_device_info* cur = devs; cur != nullptr; cur = cur->next) {
            paths.emplace_back(cur->path != nullptr ? cur->path : "(null)");
        }
        CHECK(paths == std::vector<std::string>{"/stub/oasis-a", "(null)"});
        CHECK(alpacacore::test::hidapi_stub_live_enumerations() == 1);
        hid_free_enumeration(devs);
        CHECK(alpacacore::test::hidapi_stub_live_enumerations() == 0);

        CHECK(hid_open_path("/stub/absent") == nullptr);
        hid_device* dev = hid_open_path("/stub/oasis-a");
        REQUIRE(dev != nullptr);
        CHECK(alpacacore::test::hidapi_stub_open_handles() == 1);
        std::array<unsigned char, 65> out{};
        out[1] = 0x32;
        CHECK(hid_write(dev, out.data(), out.size()) == 65);
        std::array<unsigned char, 64> in{};
        CHECK(hid_read_timeout(dev, in.data(), in.size(), 100) == 64);
        CHECK(in[0] == 0x32);
        CHECK(in[1] == 14);
        hid_close(dev);
        CHECK(alpacacore::test::hidapi_stub_open_handles() == 0);
        CHECK(hid_write(dev, out.data(), out.size()) == -1);  // a closed handle is refused, not a crash
        CHECK(oasis->opens == 1);
        CHECK(oasis->closes == 1);
    }
    HidapiStubBus failing({{"/stub/oasis-a"}}, true);
    CHECK(hid_init() != 0);
    CHECK(hid_open_path("/stub/oasis-a") == nullptr);
}

// Falsified by: astroasis_protocol_wrapper.cpp:101-105 delete the clamp of the raw ADC count to 1..0xFFE.
TEST_CASE("Astroasis protocol wrapper - the board sensor's ADC count clamps to 1..0xFFE",
          "[astroasis][focuser][unit]") {
    const double coldest = internal_temperature_at(1);
    const double hottest = internal_temperature_at(0xFFE);
    CHECK(coldest < hottest);
    CHECK(internal_temperature_at(0) == coldest);
    CHECK(internal_temperature_at(-7) == coldest);
    CHECK(internal_temperature_at(0xFFF) == hottest);
    CHECK(internal_temperature_at(0x7FFFFFFF) == hottest);
}

// Falsified by: astroasis_protocol_wrapper.cpp:118 raw_digital_to_centidegrees() scales by 0.125 instead of 0.0625.
TEST_CASE("Astroasis protocol wrapper - a detected external probe reads in 1/16 degC, an undetected one is not valid",
          "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    auto wrapper = connected_wrapper(state);
    state->external_raw = 0x00000190;  // 400 counts
    state->external_detected = 1;
    auto status = wrapper->get_status();
    CHECK(status.temperature_external_valid);
    CHECK(status.temperature_external == 25.0);
    state->external_raw = 0x0000FFF0;  // the low 16 bits are signed: -16 counts
    status = wrapper->get_status();
    CHECK(status.temperature_external == -1.0);
    state->external_detected = 0;
    CHECK_FALSE(wrapper->get_status().temperature_external_valid);
}

// Falsified by: astroasis_protocol_wrapper.cpp:180 the already-connected check reads `if (false)` (a second
// connect opens the device again).
TEST_CASE("Astroasis protocol wrapper - a second connect is refused and keeps the open handle",
          "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    auto wrapper = connected_wrapper(state);
    require_alpaca_error([&] { wrapper->connect("/dev/hidraw-fake"); }, alpacacore::AlpacaError::DriverException);
    CHECK(wrapper->is_connected());
    CHECK(state->opens == 1);
    CHECK(state->closes == 0);
}

// Falsified by: astroasis_protocol_wrapper.cpp:314 the not-connected check reads `if (false)` (a member of a closed
// wrapper writes to the transport).
TEST_CASE("Astroasis protocol wrapper - every member of a wrapper that is not connected is NotConnected",
          "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    AstroasisProtocolWrapper wrapper(std::make_unique<FakeHidTransport>(state));
    const auto refuses_all = [&] {
        require_alpaca_error([&] { (void)wrapper.get_status(); }, alpacacore::AlpacaError::NotConnected);
        require_alpaca_error([&] { (void)wrapper.get_max_step(); }, alpacacore::AlpacaError::NotConnected);
        require_alpaca_error([&] { wrapper.move_to(0); }, alpacacore::AlpacaError::NotConnected);
        require_alpaca_error([&] { wrapper.stop_move(); }, alpacacore::AlpacaError::NotConnected);
    };
    refuses_all();  // never connected
    CHECK(state->opens == 0);

    wrapper.connect("/dev/hidraw-fake");
    wrapper.disconnect();
    const int status_reads = state->status_reads;
    const int config_reads = state->config_reads;
    refuses_all();  // connected, then closed
    CHECK(state->status_reads == status_reads);
    CHECK(state->config_reads == config_reads);
    CHECK(state->moves == 0);
    CHECK(state->halts == 0);
}

// Falsified by: astroasis_protocol_wrapper.cpp:363 delete the truncated-reply check (a 2-byte reply passes the
// handshake).
TEST_CASE("Astroasis protocol wrapper - a short reply refuses the handshake and closes the handle",
          "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    state->reply_bytes = 2;
    AstroasisProtocolWrapper wrapper(std::make_unique<FakeHidTransport>(state));
    std::string message;
    CHECK(error_code_of([&] { wrapper.connect("/dev/hidraw-fake"); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.find("truncated") != std::string::npos);
    CHECK_FALSE(wrapper.is_connected());
    CHECK(state->closes == 1);
}

// Falsified by: astroasis_protocol_wrapper.cpp:366 delete the echoed-command check.
TEST_CASE("Astroasis protocol wrapper - a reply echoing another command refuses the handshake and closes the handle",
          "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    state->wrong_echo = true;
    AstroasisProtocolWrapper wrapper(std::make_unique<FakeHidTransport>(state));
    std::string message;
    CHECK(error_code_of([&] { wrapper.connect("/dev/hidraw-fake"); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.find("command mismatch") != std::string::npos);
    CHECK_FALSE(wrapper.is_connected());
    CHECK(state->closes == 1);
}

// Falsified by: astroasis_protocol_wrapper.cpp:272 the rethrow test reads `== AlpacaError::InvalidValue` (an I/O error
// retries with the 0x3a layout).
TEST_CASE("Astroasis protocol wrapper - a config read lost to an I/O error is not retried with the newer layout",
          "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    auto wrapper = connected_wrapper(state);
    state->dead = true;  // reads time out
    require_alpaca_error([&] { (void)wrapper->get_max_step(); }, alpacacore::AlpacaError::DriverException);
    CHECK(state->config_reads == 1);
}

// Falsified by: astroasis_protocol_wrapper.cpp:133 HidapiTransport::open() skips the hid_init() check (the refusal
// becomes "Failed to open").
TEST_CASE("Astroasis Focuser Driver - a failed hidapi init refuses the connect with its own message",
          "[astroasis][focuser][unit]") {
    HidapiStubBus bus({{"/stub/oasis"}}, true);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::astroasis::create_astroasis_focuser(0, "/stub/oasis", nullptr, clock);
    std::string message;
    CHECK(error_code_of([&] { driver->set_connected(true); }, &message) == alpacacore::AlpacaError::NotConnected);
    CHECK(message.find("hidapi initialization failed") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: astroasis_protocol_wrapper.cpp:145 HidapiTransport::close() skips hid_close(device_).
TEST_CASE("Astroasis Focuser Driver - the hidapi transport connects, serves and closes a focuser on the bus",
          "[astroasis][focuser][snapshot][unit]") {
    auto oasis = std::make_shared<FakeHidState>();
    HidapiStubBus bus({{"/stub/oasis", oasis}});
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::astroasis::create_astroasis_focuser(0, "/stub/oasis", nullptr, clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    CHECK(driver->get_position() == 1234);
    CHECK(driver->get_max_step() == 50000);
    CHECK(alpacacore::test::hidapi_stub_open_handles() == 1);
    driver->set_connected(false);
    CHECK(alpacacore::test::hidapi_stub_open_handles() == 0);
    CHECK(oasis->opens == 1);
    CHECK(oasis->closes == 1);
}

// Falsified by: astroasis_protocol_wrapper.cpp:423 delete hid_free_enumeration(devs).
TEST_CASE("Astroasis enumeration - lists every Oasis with a path in bus order and frees the list",
          "[astroasis][focuser][unit]") {
    HidapiStubBus bus(
        {{"/stub/a"}, {""}, {"/stub/other", std::make_shared<FakeHidState>(), 0x1234, 0x5678}, {"/stub/b"}});
    const auto ports = alpacacore::vendor::astroasis::enumerate_astroasis_focusers();
    REQUIRE(ports.size() == 2);
    CHECK(ports[0].hid_path == "/stub/a");
    CHECK(ports[1].hid_path == "/stub/b");
    CHECK(alpacacore::test::hidapi_stub_live_enumerations() == 0);
}

// Falsified by: astroasis_protocol_wrapper.cpp:410 delete the hid_init() check in enumerate_astroasis_focusers().
TEST_CASE("Astroasis enumeration - a failed hidapi init lists nothing", "[astroasis][focuser][unit]") {
    HidapiStubBus bus({{"/stub/a"}}, true);
    CHECK(alpacacore::vendor::astroasis::enumerate_astroasis_focusers().empty());
}

// Falsified by: astroasis_focuser_driver.cpp:401 resolve_astroasis_focuser_by_index() returns ports[0] whatever the
// index.
TEST_CASE("Astroasis focuser auto-detect - picks the focuser at its index, refuses an index past the bus",
          "[astroasis][focuser][unit]") {
    HidapiStubBus bus({{"/stub/a"}, {"/stub/b"}});
    CHECK(alpacacore::vendor::astroasis::resolve_astroasis_focuser_by_index(0) == "/stub/a");
    CHECK(alpacacore::vendor::astroasis::resolve_astroasis_focuser_by_index(1) == "/stub/b");
    require_alpaca_error([] { (void)alpacacore::vendor::astroasis::resolve_astroasis_focuser_by_index(2); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([] { (void)alpacacore::vendor::astroasis::resolve_astroasis_focuser_by_index(-1); },
                         alpacacore::AlpacaError::InvalidValue);
}

// Falsified by: astroasis_catalog.cpp:47 delete the found.push_back() in the HID lister.
TEST_CASE("Astroasis catalog - the HID lister names each focuser on the bus", "[astroasis][focuser][catalog][unit]") {
    alpacacore::catalog::DeviceCatalog catalog;
    alpacacore::catalog::register_builtin_factories(catalog);
    const alpacacore::catalog::DeviceKey key{"astroasis", alpacacore::DeviceType::Focuser};
    const alpacacore::catalog::DeviceCatalog::HidLister* lister = nullptr;
    for (const auto& [k, l] : catalog.hid_listers()) {
        if (k == key) lister = &l;
    }
    REQUIRE(lister != nullptr);
    HidapiStubBus bus({{"/stub/a"}});
    const auto found = (*lister)();
    REQUIRE(found.size() == 1);
    CHECK(found[0].path == "/stub/a");
    CHECK(found[0].name == "Astroasis Oasis Focuser");
}

// Falsified by: astroasis_focuser_driver.cpp:144 delete the `throw;` after the stale-node check (the handshake error
// is swallowed and the connect fails later with NotConnected).
TEST_CASE("Astroasis Focuser Driver - a failed handshake on a present HID node fails with the device's error",
          "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    state->dead = true;
    alpacacore::test::FakeTaskClock clock;
    // /dev/null exists, so the node is not missing and the error is not a stale endpoint.
    auto driver = alpacacore::vendor::astroasis::create_astroasis_focuser(
        0, "/dev/null", std::make_unique<FakeHidTransport>(state), clock);
    std::string message;
    CHECK(error_code_of([&] { driver->set_connected(true); }, &message) == alpacacore::AlpacaError::DriverException);
    CHECK(message.find("timed out") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: astroasis_focuser_driver.cpp:230 get_temp_comp_available() returns true.
TEST_CASE("Astroasis Focuser Driver - TempCompAvailable and TempComp read false while connected",
          "[astroasis][focuser][unit]") {
    AstroasisRig rig;
    REQUIRE(rig.connect());
    CHECK_FALSE(rig.driver().get_temp_comp_available());
    CHECK_FALSE(rig.driver().get_temp_comp());
}

// Falsified by: astroasis_focuser_driver.cpp:271 delete `position = 0;` (a Move below 0 goes to the wire as is).
TEST_CASE("Astroasis Focuser Driver - a Move below 0 sends 0", "[astroasis][focuser][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    REQUIRE(rig.connect());
    rig.driver().move(-5);
    std::lock_guard<std::mutex> lock(state->mutex);
    CHECK(state->move_target == 0);
}

// Falsified by: astroasis_focuser_driver.cpp:71-75 delete the try/catch around set_connected(false) in the destructor
// (the close's throw leaves a destructor and ends the run).
TEST_CASE("Astroasis Focuser Driver - destroying a connected driver whose close throws does not throw",
          "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::astroasis::create_astroasis_focuser(
        0, "/dev/hidraw-fake", std::make_unique<FakeHidTransport>(state), clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->close_throws = true;
    }
    driver.reset();
    CHECK(state->closes == 2);  // the throwing close, then the wrapper's own close at destruction
}

// ---- #2959: the mutants a Mull run left alive ----

// Falsified by: astroasis_focuser_driver.cpp:117 `live` reads false (a second Connected=true tears down and reopens).
TEST_CASE("Astroasis Focuser Driver - Connected=true on a live link keeps the open handle",
          "[astroasis][focuser][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    REQUIRE(rig.connect());
    rig.driver().set_connected(true);
    CHECK(rig.driver().get_connected());
    std::lock_guard<std::mutex> lock(state->mutex);
    CHECK(state->opens == 1);
    CHECK(state->closes == 0);
}

// Falsified by: astroasis_focuser_driver.cpp:120 record_disconnect_if_connect_in_flight() is passed false (the
// Disconnect is only queued and the live link stays up until the connect task ends).
TEST_CASE("Astroasis Focuser Driver - a Disconnect while a connect task is queued tears a live link down at once",
          "[astroasis][focuser][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    REQUIRE(rig.connect());
    alpacacore::test::Latch held;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") held.block();
                                       });
    rig.driver().connect();
    REQUIRE(held.wait_entered());
    rig.driver().set_connected(false);
    const bool connected_on_return = rig.driver().get_connected();
    int closes_on_return = 0;
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        closes_on_return = state->closes;
    }
    held.release();
    CHECK(alpacacore::test::wait_until([&] { return !rig.driver().get_connecting(); }, kBound));
    CHECK_FALSE(connected_on_return);
    CHECK(closes_on_return == 1);
    CHECK_FALSE(rig.driver().get_connected());
    std::lock_guard<std::mutex> lock(state->mutex);
    CHECK(state->opens == 1);  // the queued connect consumed the Disconnect and stayed down
}

// Falsified by: astroasis_focuser_driver.cpp:131 the stale-link check reads false (the reconnect skips the teardown
// and the wrapper refuses a second connect on its open handle).
TEST_CASE("Astroasis Focuser Driver - a reconnect after a failed write closes the stale handle first",
          "[astroasis][focuser][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    REQUIRE(rig.connect());
    state->removed = true;
    // The failed write latches the lost link; no poll runs, so the handle stays open.
    require_alpaca_error([&] { rig.driver().halt(); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(rig.driver().get_connected());
    state->removed = false;
    REQUIRE_NOTHROW(rig.driver().set_connected(true));
    CHECK(rig.driver().get_connected());
    CHECK(rig.driver().get_position() == 1234);
    std::lock_guard<std::mutex> lock(state->mutex);
    CHECK(state->opens == 2);
    CHECK(state->closes == 1);
}

// A removed node ends the poll in the tick that finds it (decision 0009 rule 2a), so the poll fault is latched by
// timeouts first: then the node goes, and the transport text names the loss over the earlier fault.
// Falsified by: astroasis_focuser_driver.cpp:201 delete the state_.reset() in teardown_locked() (also :309 the
// connected_ check reads true; also get_link_fault() move the HID transport check after state_.fault(), the
// latched poll fault replaces the transport text).
TEST_CASE("Astroasis Focuser Driver - Disconnect clears the link fault", "[astroasis][focuser][snapshot][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    REQUIRE(rig.connect());
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->dead = true;
    }
    rig.tick(3);  // the 3-failure poll fault latch; the link stays alive
    REQUIRE(rig.driver().get_link_fault().find("no valid reply to the state poll") == 0);
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->dead = false;
        state->removed = true;
    }
    rig.settle_tick(kTick);  // the HID error ends the poll
    REQUIRE(rig.poll_ended());
    CHECK(rig.driver().get_link_fault() == "HID transport error");
    rig.driver().set_connected(false);
    CHECK(rig.driver().get_link_fault().empty());
}

// A loss a Move latched leaves the handle open until the next poll (up to one period), so Halt must refuse on the
// driver's own link check, not on the wrapper's closed handle.
// Falsified by: astroasis_focuser_driver.cpp:261 delete ensure_connected() in halt() (a closed driver answers with the
// wrapper's text), or reduce it to the connected_ check (the stop goes to a node whose loss a Move latched).
TEST_CASE("Astroasis Focuser Driver - Halt on a closed driver or a lost link is NotConnected and sends nothing",
          "[astroasis][focuser][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    CHECK(alpacacore::test::alpaca_error_message([&] { rig.driver().halt(); }, alpacacore::AlpacaError::NotConnected) ==
          "Focuser not connected");

    REQUIRE(rig.connect());
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->removed = true;
    }
    // The failed write latches the lost link; no poll has run, so the handle is still open.
    CHECK_THROWS(rig.driver().move(2000));
    REQUIRE_FALSE(rig.driver().get_connected());
    int halts_before = 0;
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->removed = false;
        halts_before = state->halts;
    }
    require_alpaca_error([&] { rig.driver().halt(); }, alpacacore::AlpacaError::NotConnected);
    std::lock_guard<std::mutex> lock(state->mutex);
    CHECK(state->halts == halts_before);
}

// A Move that has passed its connection check races a Disconnect that has cleared the driver state and not yet closed
// the device (#3922): the target sent is the one the client asked for, never 0.
TEST_CASE("Astroasis Focuser Driver - a Move racing a Disconnect is never sent to position 0",
          "[astroasis][focuser][unit][test-seams]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    REQUIRE(rig.connect());
    auto& seams = alpacacore::vendor::astroasis::seams_for_testing(rig.driver());
    alpacacore::test::Latch before_close;
    seams.teardown_before_close.set([&] { before_close.block(); });
    std::thread disconnect;
    seams.move_checked.set([&] {
        disconnect = std::thread([&] { rig.driver().set_connected(false); });
        CHECK(before_close.wait_entered());
    });
    rig.driver().move(30000);
    seams.move_checked.set({});
    before_close.release();
    disconnect.join();
    seams.teardown_before_close.set({});
    CHECK_FALSE(rig.driver().get_connected());
    std::lock_guard<std::mutex> lock(state->mutex);
    CHECK(state->moves == 1);
    CHECK(state->move_target == 30000);
}

#ifdef ALPACACORE_ENABLE_GEMINI
TEST_CASE("Astroasis Focuser Driver - the test seams refuse another vendor's driver",
          "[astroasis][focuser][unit][test-seams]") {
    auto other = alpacacore::vendor::gemini::create_gemini_focuser(0, "/dev/null");
    CHECK_THROWS_AS(alpacacore::vendor::astroasis::seams_for_testing(*other), std::bad_cast);
}
#endif

// Falsified by: astroasis_focuser_driver.cpp:273 the upper clamp assigns 42 instead of max_step.
TEST_CASE("Astroasis Focuser Driver - a Move above MaxStep sends MaxStep", "[astroasis][focuser][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    REQUIRE(rig.connect());
    rig.driver().move(60000);
    std::lock_guard<std::mutex> lock(state->mutex);
    CHECK(state->move_target == 50000);
}

// Falsified by: astroasis_focuser_driver.cpp:283 the write-through sets moving to true whatever the target.
TEST_CASE("Astroasis Focuser Driver - a Move to the current position does not read moving",
          "[astroasis][focuser][snapshot][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    state->move_reports_moving = false;
    REQUIRE(rig.connect());
    REQUIRE(rig.driver().get_position() == 1234);
    rig.driver().move(1234);
    CHECK_FALSE(rig.driver().get_is_moving());
}

// #3922: after a command, the frame's position is from before it, so it does not show that the motor is at the target.
TEST_CASE("Astroasis Focuser Driver - a Move back to the last polled position reads moving until the next poll",
          "[astroasis][focuser][snapshot][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    REQUIRE(rig.connect());
    REQUIRE(rig.driver().get_position() == 1234);
    SECTION("after a Move") { rig.driver().move(20000); }
    SECTION("after a Move and a Halt") {
        rig.driver().move(20000);
        rig.driver().halt();
        CHECK_FALSE(rig.driver().get_is_moving());
    }
    SECTION("after a Move whose reply was lost") {
        {
            std::lock_guard<std::mutex> lock(state->mutex);
            state->fail_move = true;
        }
        CHECK_THROWS_AS(rig.driver().move(20000), alpacacore::AlpacaException);
        std::lock_guard<std::mutex> lock(state->mutex);
        state->fail_move = false;
    }
    SECTION("after a Move and a Halt whose reply was lost") {
        rig.driver().move(20000);
        {
            std::lock_guard<std::mutex> lock(state->mutex);
            state->fail_halt = true;
        }
        CHECK_THROWS_AS(rig.driver().halt(), alpacacore::AlpacaException);
        std::lock_guard<std::mutex> lock(state->mutex);
        state->fail_halt = false;
    }
    rig.driver().move(1234);
    CHECK(rig.driver().get_is_moving());
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->moving = false;  // back at 1234
    }
    rig.tick();
    CHECK_FALSE(rig.driver().get_is_moving());
    rig.driver().move(1234);  // measured at rest there since the last command
    CHECK_FALSE(rig.driver().get_is_moving());
}

// Falsified by: astroasis_focuser_driver.cpp:340 the frame temperature is assigned 42 (also
// astroasis_protocol_wrapper.cpp:252 divide by 100 replaced with multiply).
TEST_CASE("Astroasis Focuser Driver - Temperature serves the board sensor, or the probe when detected",
          "[astroasis][focuser][snapshot][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    REQUIRE(rig.connect());  // ADC 2048 on the board sensor, no probe
    CHECK(std::fabs(rig.driver().get_temperature() - 25.01) < 0.001);
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->external_raw = 0x00000190;  // 400 counts of 1/16 degC
        state->external_detected = 1;
    }
    rig.tick();
    CHECK(std::fabs(rig.driver().get_temperature() - 25.0) < 0.001);
}

// Falsified by: astroasis_protocol_wrapper.cpp:91 the second byte shifts right by 16 instead of left (70000 reads
// 4464).
TEST_CASE("Astroasis Focuser Driver - a position above 65535 reads back whole", "[astroasis][focuser][unit]") {
    AstroasisRig rig;
    rig.fake().state->position = 70000;
    REQUIRE(rig.connect());
    CHECK(rig.driver().get_position() == 70000);
}

// Falsified by: astroasis_focuser_driver.cpp:392 ports.empty() reads false (an empty bus is InvalidValue "detected 0")
// (also :397 ports.size() replaced with 42 or 0).
TEST_CASE("Astroasis focuser auto-detect - an empty bus is NotConnected, an index past the bus names the count",
          "[astroasis][focuser][unit]") {
    {
        HidapiStubBus bus;
        CHECK(alpacacore::test::alpaca_error_message(
                  [] { (void)alpacacore::vendor::astroasis::resolve_astroasis_focuser_by_index(0); },
                  alpacacore::AlpacaError::NotConnected) == "No Astroasis Oasis Focuser detected on the USB bus");
    }
    HidapiStubBus bus({{"/stub/a"}, {"/stub/b"}});
    CHECK(alpacacore::test::alpaca_error_message(
              [] { (void)alpacacore::vendor::astroasis::resolve_astroasis_focuser_by_index(2); },
              alpacacore::AlpacaError::InvalidValue) == "Focuser index 2 out of range (detected 2)");
}

// Falsified by: astroasis_protocol_wrapper.cpp:86 the third byte shifts left by 8 instead of right (also :87 the top
// byte shifts left by 24).
TEST_CASE("Astroasis protocol wrapper - a Move target goes on the wire big-endian in all four bytes",
          "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    auto wrapper = connected_wrapper(state);
    wrapper->move_to(0x00123456);
    CHECK(state->move_target == 0x00123456);
    wrapper->move_to(-5);
    CHECK(state->move_target == -5);
}

// Falsified by: astroasis_protocol_wrapper.cpp:106 `0xfff - clamped` replaced with `0xfff + clamped` (also :110 `+`
// to `-`, :111 `-` to `+`, :112 `+` to `-` and `>=` to `<`, :113 `*` to `/`).
TEST_CASE("Astroasis protocol wrapper - the board sensor reads the vendor curve's absolute values",
          "[astroasis][focuser][unit]") {
    CHECK(std::fabs(internal_temperature_at(2048) - 25.01) < 0.001);
    CHECK(std::fabs(internal_temperature_at(1000) - (-2.02)) < 0.001);
}

// Falsified by: astroasis_protocol_wrapper.cpp:254 the sentinel branch sets temperature_external_valid to true.
TEST_CASE("Astroasis protocol wrapper - a sentinel external reading is not valid even when detected",
          "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    state->external_raw = 0x80000000;
    state->external_detected = 1;
    CHECK_FALSE(connected_wrapper(state)->get_status().temperature_external_valid);
}

// Falsified by: astroasis_protocol_wrapper.cpp:243 the rethrow test reads `== AlpacaError::InvalidValue` (also
// ex.error_code() replaced with 42 or 0).
TEST_CASE("Astroasis protocol wrapper - a status reply of the wrong length is retried once with the newer layout",
          "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    auto wrapper = connected_wrapper(state);
    int before = state->status_reads;
    state->fail_status = true;  // answered with a length byte of 0
    require_alpaca_error([&] { (void)wrapper->get_status(); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(state->status_reads - before == 2);
    state->fail_status = false;
    before = state->status_reads;
    state->dead = true;  // an I/O error is not a layout question
    require_alpaca_error([&] { (void)wrapper->get_status(); }, alpacacore::AlpacaError::DriverException);
    CHECK(state->status_reads - before == 1);
}

// Falsified by: astroasis_protocol_wrapper.cpp:272 ex.error_code() replaced with 42 (also with 0).
TEST_CASE("Astroasis protocol wrapper - a config reply of the wrong length is retried once with the newer layout",
          "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    auto wrapper = connected_wrapper(state);
    state->fail_config = true;
    require_alpaca_error([&] { (void)wrapper->get_max_step(); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(state->config_reads == 2);  // 0x30, then 0x3a
}

// Falsified by: astroasis_protocol_wrapper.cpp:199 the nonce is initialised to 42 (also the clock count replaced with
// 42 or 0).
TEST_CASE("Astroasis protocol wrapper - each connect sends a fresh handshake nonce", "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    auto wrapper = connected_wrapper(state);
    const std::uint32_t first = state->handshake_nonce;
    wrapper->disconnect();
    wrapper->connect("/dev/hidraw-fake");
    CHECK(state->handshake_nonce != first);
    CHECK(first != 0);
    CHECK(first != 42);
}

// Falsified by: astroasis_protocol_wrapper.cpp:327 the report ID byte is set to 1 (also :329 the length byte set to
// 42, :339 the write length replaced with 42 or 0).
TEST_CASE("Astroasis protocol wrapper - each command goes out as a full report with ID 0 and its payload length",
          "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    auto wrapper = connected_wrapper(state);
    (void)wrapper->get_status();
    REQUIRE(state->last_out.size() == 65);
    CHECK(state->last_out[0] == 0);
    CHECK(state->last_out[1] == 0x32);
    CHECK(state->last_out[2] == 0);
    wrapper->move_to(5000);
    REQUIRE(state->last_out.size() == 65);
    CHECK(state->last_out[0] == 0);
    CHECK(state->last_out[1] == 0x36);
    CHECK(state->last_out[2] == 4);
    CHECK(std::vector<std::uint8_t>(state->last_out.begin() + 3, state->last_out.begin() + 7) ==
          std::vector<std::uint8_t>{0x00, 0x00, 0x13, 0x88});
}

// Falsified by: astroasis_protocol_wrapper.cpp:337 the drain read's length replaced with 0.
TEST_CASE("Astroasis protocol wrapper - the stale-report drain reads a whole report", "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    auto wrapper = connected_wrapper(state);
    state->read_lengths.clear();
    (void)wrapper->get_status();
    CHECK(state->read_lengths == std::vector<std::size_t>{64, 64});  // the drain, then the reply
}

// Falsified by: astroasis_protocol_wrapper.cpp:340 `written < 0` replaced with `written <= 0`.
TEST_CASE("Astroasis protocol wrapper - a write that reports 0 bytes is not a lost link",
          "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    auto wrapper = connected_wrapper(state);
    state->write_returns_zero = true;
    CHECK_NOTHROW(wrapper->get_status());
    CHECK(wrapper->link_alive());
}

// Falsified by: astroasis_protocol_wrapper.cpp:363 `bytes_read < 2 + expected` replaced with `<=`.
TEST_CASE("Astroasis protocol wrapper - a reply of exactly the expected length is accepted",
          "[astroasis][focuser][unit]") {
    auto state = std::make_shared<FakeHidState>();
    auto wrapper = connected_wrapper(state);
    state->reply_bytes = 16;  // echo + length + the 14-byte status
    CHECK_NOTHROW(wrapper->get_status());
    state->reply_bytes = 15;
    require_alpaca_error([&] { (void)wrapper->get_status(); }, alpacacore::AlpacaError::DriverException);
}

// A HID error ends the poll in the tick that finds it (decision 0009 rule 2a): the probe stamps the loss and the
// on-lost callback, run in that same tick, keeps the first stamp; later advances run no poll and stamp nothing.
// Falsified by: astroasis_focuser_driver.cpp:358 delete the link_lost_at_.note(clock_.now()) in probe()'s catch
// together with the on-lost note at :65 (no stamp at the loss; each alone covers it, as both run in the tick of the
// loss);
// astroasis_focuser_driver.cpp:145 delete the link_lost_at_.consume() call (the relink keeps the stamp).
// Falsified by: astroasis_focuser_driver.cpp probe() without state_.lose_link() in the get_status() catch (the poll
// stays parked on the clock after the loss).
TEST_CASE("Astroasis Focuser Driver - a lost link is stamped once on the task clock and the next Connect clears it",
          "[astroasis][focuser][snapshot][unit][link-lost]") {
    using alpacacore::vendor::astroasis::consume_link_lost_at_for_testing;
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    (void)rig.connect();
    REQUIRE(rig.driver().get_connected());
    CHECK_FALSE(consume_link_lost_at_for_testing(rig.driver()).has_value());

    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->removed = true;
    }
    rig.settle_tick(kTick);  // the first poll that meets the removed node, and the last
    REQUIRE_FALSE(rig.driver().get_connected());
    CHECK(rig.poll_ended());
    const auto lost_at = rig.clock().now();
    rig.settle_tick(kTick);  // no poll runs while lost
    rig.settle_tick(kTick);
    CHECK(consume_link_lost_at_for_testing(rig.driver()) == lost_at);

    // A loss that stands unconsumed is cleared by the relink's Connect.
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->removed = false;
    }
    REQUIRE(rig.connect());
    REQUIRE(rig.driver().get_connected());
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->removed = true;
    }
    rig.settle_tick(kTick);
    REQUIRE_FALSE(rig.driver().get_connected());
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->removed = false;
    }
    REQUIRE(rig.connect());
    REQUIRE(rig.driver().get_connected());
    CHECK_FALSE(consume_link_lost_at_for_testing(rig.driver()).has_value());
}

// Falsified by: astroasis_focuser_driver.cpp:357 test link_alive() in the catch of probe() as always false (a poll
// that failed with the link alive stamps a loss that has not happened, the case finds the stamp at the first tick);
// astroasis_focuser_driver.cpp:65 delete the link_lost_at_.note(clock_.now()) call in the on_lost callback (the loss
// by silence is never stamped).
TEST_CASE("Astroasis Focuser Driver - a loss by silence is stamped when the bound passes, not at the first failed poll",
          "[astroasis][focuser][snapshot][unit]") {
    using alpacacore::vendor::astroasis::consume_link_lost_at_for_testing;
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    (void)rig.connect();
    REQUIRE(rig.driver().get_connected());

    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->dead = true;  // reads time out: the link stays alive, only the answers stop
    }
    rig.tick();
    REQUIRE(rig.driver().get_connected());
    CHECK_FALSE(consume_link_lost_at_for_testing(rig.driver()).has_value());  // a failed poll is not a loss yet

    rig.clock().advance(std::chrono::seconds(31));
    REQUIRE(rig.clock().wait_for_woken_settled(kBound));
    const auto lost_at = rig.clock().now();
    const auto deadline = std::chrono::steady_clock::now() + kBound;
    while (rig.clock().waiter_count() != 0 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    REQUIRE_FALSE(rig.driver().get_connected());
    CHECK(consume_link_lost_at_for_testing(rig.driver()) == lost_at);
}

// The next poll finds the wrapper's latch, writes nothing to the dead node and ends the poll (decision 0009 rule 2a);
// the on-lost callback releases the transport in that tick.
// Falsified by: astroasis_focuser_driver.cpp:348 delete the link_lost_at_.note(clock_.now()) in probe()'s entry check
// together with the on-lost note at :65 (a loss that a Move's failed write latched is never stamped: the poll that
// finds it does not run an exchange).
// Falsified by: astroasis_focuser_driver.cpp probe() without state_.lose_link() in the entry check (the poll stays
// parked on the clock and the transport is never released).
// Falsified by: astroasis_focuser_driver.cpp served_frame() without ensure_connected(); probe() without its entry check
// (a good exchange after the failed Move leaves the loss undeclared) or without the note in it (the stamp comes late).
TEST_CASE("Astroasis Focuser Driver - a loss latched by a failed Move is stamped by the next poll",
          "[astroasis][focuser][snapshot][unit][link-lost]") {
    using alpacacore::vendor::astroasis::consume_link_lost_at_for_testing;
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    (void)rig.connect();
    REQUIRE(rig.driver().get_connected());

    // Time passes after the poll's failure is logged: a stamp taken any later than the poll's first look shows.
    alpacacore::test::CaseLogSink late(alpacacore::logging::LogLevel::Debug, [&](auto, std::string_view message) {
        if (message.starts_with("State poll failed")) rig.clock().advance(std::chrono::seconds(1));
    });
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->removed = true;
    }
    CHECK_THROWS_AS(rig.driver().move(2000), alpacacore::AlpacaException);  // the write fails and latches the loss
    // The node answers again, and the latch still stands: no getter serves the frame, before any poll has seen it.
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->removed = false;
    }
    require_alpaca_error([&] { (void)rig.driver().get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(consume_link_lost_at_for_testing(rig.driver()).has_value());  // no poll has seen it yet

    const auto lost_at = rig.clock().now() + kTick;
    rig.settle_tick(kTick);
    REQUIRE_FALSE(rig.driver().get_connected());
    CHECK(rig.poll_ended());
    CHECK(closes(rig) == 1);
    CHECK(consume_link_lost_at_for_testing(rig.driver()) == lost_at);
}

// #3922: the device took the Move and its reply was lost.
TEST_CASE("Astroasis Focuser Driver - a Move whose reply is lost reads moving until the next poll",
          "[astroasis][focuser][snapshot][unit]") {
    AstroasisRig rig;
    const auto& state = rig.fake().state;
    REQUIRE(rig.connect());
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->fail_move = true;
    }
    CHECK_THROWS_AS(rig.driver().move(20000), alpacacore::AlpacaException);
    CHECK(rig.driver().get_is_moving());  // before any poll ran
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->moving = false;
    }
    rig.tick();
    CHECK_FALSE(rig.driver().get_is_moving());
}

TEST_CASE("Astroasis Focuser Driver - a Move that comes during a Halt reads moving",
          "[astroasis][focuser][unit][test-seams]") {
    AstroasisRig rig;
    REQUIRE(rig.connect());
    alpacacore::test::move_during_halt(rig.driver(),
                                       alpacacore::vendor::astroasis::seams_for_testing(rig.driver()).halt_sent, 20000);
    CHECK(rig.driver().get_is_moving());
}
