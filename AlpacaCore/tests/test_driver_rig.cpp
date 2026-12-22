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

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/alpaca_errors.h>
#include <alpacacore/alpacadriver.h>
#include <alpacacore/util/error_handling.h>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::AlpacaException;
using namespace alpacacore::test;

// Falsified by: driver_rig.h:40 `==` changed to `!=` in the code comparison (the expected code is then rejected).
TEST_CASE("driver_rig - require_alpaca_error accepts the expected code", "[driver_rig]") {
    require_alpaca_error([] { throw AlpacaException("x", AlpacaError::NotConnected); }, AlpacaError::NotConnected);
}

// A failed helper aborts its test case, so each failure mode is its own [!shouldfail] case: the case passes
// only while the helper fails.
// Falsified by: require_alpaca_error() dropping the FAIL() after fn() (a call that does not throw passes).
TEST_CASE("driver_rig - require_alpaca_error fails when nothing is thrown", "[driver_rig][!shouldfail]") {
    require_alpaca_error([] {}, AlpacaError::NotConnected);
}

// Falsified by: require_alpaca_error() not comparing error_code() with the expected code.
TEST_CASE("driver_rig - require_alpaca_error fails on the wrong code", "[driver_rig][!shouldfail]") {
    require_alpaca_error([] { throw AlpacaException("x", AlpacaError::InvalidValue); }, AlpacaError::NotConnected);
}

// Falsified by: require_alpaca_error() catching std::exception and treating it as a pass.
TEST_CASE("driver_rig - require_alpaca_error does not swallow a non-Alpaca exception", "[driver_rig][!shouldfail]") {
    require_alpaca_error([] { throw std::runtime_error("boom"); }, AlpacaError::NotConnected);
}

// Falsified by: error_code_of() returning a constant or the wrong exception field instead of error_code().
TEST_CASE("driver_rig - error_code_of returns the code of an AlpacaException", "[driver_rig]") {
    std::string message;
    CHECK(error_code_of([] { throw AlpacaException("boom", AlpacaError::NotConnected); }) == AlpacaError::NotConnected);
    CHECK(error_code_of([] { throw AlpacaException("boom", AlpacaError::InvalidValue); }, &message) ==
          AlpacaError::InvalidValue);
    CHECK(message == "boom");
}

// Falsified by: error_code_of() returning -1 instead of 0 when fn does not throw (ASCOM "no error").
TEST_CASE("driver_rig - error_code_of returns 0 when nothing is thrown", "[driver_rig]") {
    std::string message = "unchanged";
    CHECK(error_code_of([] {}) == 0);
    CHECK(error_code_of([] {}, &message) == 0);
    CHECK(message == "unchanged");
}

// Falsified by: error_code_of() gaining a catch (...) that turns a non-Alpaca exception into a code.
TEST_CASE("driver_rig - error_code_of lets a non-Alpaca exception propagate", "[driver_rig]") {
    REQUIRE_THROWS_AS(error_code_of([] { throw std::runtime_error("boom"); }), std::runtime_error);
}

// Falsified by: worker_code_of() returning 0 for a non-Alpaca exception, or dropping the Alpaca code.
TEST_CASE("driver_rig - worker_code_of maps a non-Alpaca exception to -1", "[driver_rig]") {
    // Called on the test thread only to pin its result; a real caller is a worker thread.
    CHECK(worker_code_of([] { throw std::runtime_error("boom"); }) == -1);
    CHECK(worker_code_of([] { throw AlpacaException("boom", AlpacaError::NotConnected); }) ==
          AlpacaError::NotConnected);
    CHECK(worker_code_of([] {}) == 0);
}

// Falsified by: timed() returning zero or the start time instead of the elapsed time.
TEST_CASE("driver_rig - timed returns the elapsed duration of the call", "[driver_rig]") {
    const auto spent = timed([] { std::this_thread::sleep_for(std::chrono::milliseconds(20)); });
    CHECK(spent >= std::chrono::milliseconds(20));
    CHECK(spent < std::chrono::seconds(5));
}

// Falsified by: wait_until() sleeping before its first check (an already-true predicate then costs the bound).
TEST_CASE("driver_rig - wait_until returns at once when the predicate already holds", "[driver_rig]") {
    int calls = 0;
    bool held = false;
    const auto spent = timed([&] {
        held = wait_until(
            [&] {
                ++calls;
                return true;
            },
            std::chrono::seconds(10));
    });
    CHECK(held);
    CHECK(calls == 1);
    CHECK(spent < std::chrono::seconds(1));
}

// Falsified by: wait_until() checking the predicate only once, or only at the deadline.
TEST_CASE("driver_rig - wait_until returns true once another thread makes the predicate hold", "[driver_rig]") {
    std::atomic<bool> flag{false};
    // The clock starts before the setter: started after it, the setter's 50 ms can begin first and spent reads 49.7 ms.
    const auto started = std::chrono::steady_clock::now();
    std::thread setter([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        flag = true;
    });
    const bool held = wait_until([&] { return flag.load(); }, std::chrono::seconds(10));
    const auto spent = std::chrono::steady_clock::now() - started;
    setter.join();
    CHECK(held);
    CHECK(spent >= std::chrono::milliseconds(50));
    CHECK(spent < std::chrono::seconds(5));
}

// Falsified by: wait_until() returning true at the deadline, or returning before the bound has passed.
TEST_CASE("driver_rig - wait_until returns false after the bound when the predicate never holds", "[driver_rig]") {
    bool held = true;
    const auto spent = timed([&] { held = wait_until([] { return false; }, std::chrono::milliseconds(50)); });
    CHECK_FALSE(held);
    CHECK(spent >= std::chrono::milliseconds(50));
    CHECK(spent < std::chrono::seconds(5));
}

// Falsified by: snapshotting only parked threads lets a worker between waits step the clock.
TEST_CASE("driver_rig - a previously seen thread cannot step a caller held in real time", "[driver_rig]") {
    using namespace std::chrono_literals;
    FakeTaskClock clock;
    std::promise<void> park_again;
    auto resume = park_again.get_future();
    std::promise<void> repark_finished;
    auto finished = repark_finished.get_future();
    std::thread poller([&] {
        clock.sleep_for(1ms);
        resume.wait();
        clock.sleep_for(50ms);
        repark_finished.set_value();
    });

    const bool first_wait = clock.wait_for_waiter_thread(poller.get_id(), 2s);
    clock.advance(1ms);
    const bool left_first_wait = wait_until([&] { return clock.waiter_count() == 0; }, 2s);
    bool parked_again = false;
    bool stepped = false;
    call_stepping(clock, [&] {
        park_again.set_value();
        parked_again = clock.wait_for_waiter_thread(poller.get_id(), 2s);
        if (parked_again) {
            // Give the helper a chance to step while this caller is held outside the clock.
            stepped = finished.wait_for(200ms) == std::future_status::ready;
        }
    });
    while (finished.wait_for(20ms) != std::future_status::ready) {
        clock.advance(50ms);
    }
    poller.join();

    REQUIRE(first_wait);
    REQUIRE(left_first_wait);
    REQUIRE(parked_again);
    CHECK_FALSE(stepped);
}

// Falsified by: parse_timestamp() dropping the milliseconds or reading the month as zero-based.
TEST_CASE("driver_rig - parse_timestamp reads the DeviceState TimeStamp format", "[driver_rig]") {
    const auto stamp = parse_timestamp("2026-10-10T21:46:30.626Z");
    const auto base = parse_timestamp("2026-10-10T21:46:30.000Z");
    CHECK(stamp - base == std::chrono::milliseconds(626));
    CHECK(parse_timestamp("2026-10-10T21:46:31.000Z") - base == std::chrono::seconds(1));
    CHECK(parse_timestamp("2026-11-10T21:46:30.000Z") - base == std::chrono::hours(24 * 31));
}

// [!shouldfail]: a malformed stamp aborts the test case, so the case passes only while parse_timestamp() refuses it.
// Falsified by: parse_timestamp() accepting text that is not the TimeStamp format.
TEST_CASE("driver_rig - parse_timestamp rejects a malformed stamp", "[driver_rig][!shouldfail]") {
    (void)parse_timestamp("not a timestamp");
}

// Falsified by: time_stamp_of() returning another entry's value or a non-empty string when TimeStamp is absent.
TEST_CASE("driver_rig - time_stamp_of picks the TimeStamp entry", "[driver_rig]") {
    std::vector<alpacacore::DeviceState> state;
    CHECK(time_stamp_of(state).empty());
    state.push_back({"Other", std::string("no")});
    state.push_back({"TimeStamp", std::string("2026-10-10T21:46:30.626Z")});
    CHECK(time_stamp_of(state) == "2026-10-10T21:46:30.626Z");
}

namespace {

// A poll body on the fake clock: it wakes every period and counts the laps, except while paused.
class ToyPoller {
public:
    ToyPoller(FakeTaskClock& clock, std::chrono::nanoseconds period)
        : clock_(clock), period_(period), thread_([this] {
              while (!stop_.load()) {
                  clock_.sleep_for(period_);
                  if (!paused_.load()) ++laps_;
              }
          }) {}
    // The poll body is parked on the clock: one last advance() lets it see stop_ and exit.
    ~ToyPoller() {
        stop_.store(true);
        clock_.wait_for_waiters(1, std::chrono::seconds(5));
        clock_.advance(period_);
        thread_.join();
    }
    int laps() const { return laps_.load(); }
    // A paused poller keeps waking on the clock and counts nothing; poll_now() counts one lap on the calling thread.
    void pause(bool on) { paused_.store(on); }
    void poll_now() { ++laps_; }

private:
    FakeTaskClock& clock_;
    std::chrono::nanoseconds period_;
    std::atomic<bool> stop_{false};
    std::atomic<bool> paused_{false};
    std::atomic<int> laps_{0};
    std::thread thread_;
};

// The smallest AlpacaDriver whose Connect starts a poll body that parks on the clock, as a real driver's does.
class PollingStub : public alpacacore::AlpacaDriver {
public:
    PollingStub(FakeTaskClock& clock, bool polls, std::atomic<bool>* disconnected = nullptr)
        : clock_(clock), polls_(polls), disconnected_(disconnected) {}
    void set_connected(bool connected) override {
        if (!connected && disconnected_) disconnected_->store(true);
        if (connected && polls_ && !poller_) {
            poller_ = std::make_unique<ToyPoller>(clock_, std::chrono::seconds(1));
        }
        connected_ = connected;
    }
    bool get_connected() const override { return connected_; }
    // The poll seams a PolledRig forwards to.
    void pause(bool on) {
        if (poller_) poller_->pause(on);
    }
    void poll_now() {
        if (poller_) poller_->poll_now();
    }
    int laps() const { return poller_ ? poller_->laps() : 0; }
    int get_device_number() const override { return 0; }
    std::string get_name() const override { return "stub"; }
    alpacacore::DeviceType get_device_type() const override { return alpacacore::DeviceType::Focuser; }
    std::string get_description() const override { return "stub"; }
    std::string get_driver_info() const override { return "stub"; }
    std::string get_driver_version() const override { return "0"; }
    int get_interface_version() const override { return 1; }
    std::vector<std::string> get_supported_actions() const override { return {}; }
    std::string action(std::string_view, std::string_view) override { return {}; }
    bool can_action(std::string_view) const override { return false; }
    std::string command_blind(std::string_view, bool) override { return {}; }
    bool command_bool(std::string_view, bool) override { return false; }
    std::string command_string(std::string_view, bool) override { return {}; }

protected:
    std::string fallback_unique_id() const override { return "stub"; }

private:
    FakeTaskClock& clock_;
    bool polls_;
    std::atomic<bool>* disconnected_;
    bool connected_ = false;
    std::unique_ptr<ToyPoller> poller_;
};

}  // namespace

// Falsified by: tick() dropping the wait_for_woken_settled() (laps() is read before the poller finished its lap) or
// not advancing the clock (laps() stays 0).
TEST_CASE("driver_rig - tick returns once the poller completed its lap and parked again", "[driver_rig]") {
    FakeTaskClock clock;
    ToyPoller poller(clock, std::chrono::seconds(1));
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
    for (int lap = 1; lap <= 3; ++lap) {
        tick(clock, std::chrono::seconds(1), std::chrono::seconds(5));
        CHECK(poller.laps() == lap);
        CHECK(clock.waiter_count() == 1);
    }
}

// A failed helper aborts its test case, so the failure is a [!shouldfail] case.
// Falsified by: tick() dropping the REQUIRE on wait_for_waiters() (nothing waits, the call returns).
TEST_CASE("driver_rig - tick fails at the bound when nothing waits", "[driver_rig][!shouldfail]") {
    FakeTaskClock clock;
    tick(clock, std::chrono::seconds(1), std::chrono::milliseconds(50));
}

// Falsified by: connect_and_park() not calling set_connected(true) (the poll never starts, it returns false).
TEST_CASE("driver_rig - connect_and_park connects and reports the poll parked", "[driver_rig]") {
    FakeTaskClock clock;
    PollingStub driver(clock, true);
    CHECK(connect_and_park(driver, clock, std::chrono::seconds(5)));
    CHECK(driver.get_connected());
    CHECK(clock.waiter_count() == 1);
}

// Falsified by: connect_and_park() returning true without waiting for the waiter.
TEST_CASE("driver_rig - connect_and_park returns false when the poll never parks", "[driver_rig]") {
    FakeTaskClock clock;
    PollingStub driver(clock, false);
    CHECK_FALSE(connect_and_park(driver, clock, std::chrono::milliseconds(50)));
    CHECK(driver.get_connected());
}

namespace {

struct StubFake {
    int tag = 7;
};

using StubRig = PolledRig<StubFake, PollingStub>;
constexpr RigTiming kRigTiming{std::chrono::seconds(1), std::chrono::seconds(5)};

}  // namespace

// Falsified by: PolledRig::connect() not waiting for the waiter (the CHECK on waiter_count() fails) or not calling
// set_connected(true).
TEST_CASE("driver_rig - PolledRig connect returns true and the poll is parked", "[driver_rig]") {
    StubRig rig(kRigTiming, [](StubFake&, FakeTaskClock& c) { return std::make_unique<PollingStub>(c, true); });
    CHECK_FALSE(rig.driver().get_connected());
    CHECK(rig.connect());
    CHECK(rig.driver().get_connected());
    CHECK(rig.clock().waiter_count() == 1);
}

// Falsified by: PolledRig::connect() always returning true.
TEST_CASE("driver_rig - PolledRig connect returns false when the poll never parks", "[driver_rig]") {
    StubRig rig({std::chrono::seconds(1), std::chrono::milliseconds(50)},
                [](StubFake&, FakeTaskClock& c) { return std::make_unique<PollingStub>(c, false); });
    CHECK_FALSE(rig.connect());
}

// Falsified by: PolledRig::tick(n) ticking once.
TEST_CASE("driver_rig - PolledRig tick(3) makes three laps", "[driver_rig]") {
    StubRig rig(kRigTiming, [](StubFake&, FakeTaskClock& c) { return std::make_unique<PollingStub>(c, true); });
    REQUIRE(rig.connect());
    const auto before = rig.clock().now();
    rig.tick(3);
    CHECK(rig.clock().now() - before == 3 * kRigTiming.period);
    CHECK(rig.clock().waiter_count() == 1);
}

// Falsified by: PolledRig::pause() not calling its seam (the tick counts a lap) or PolledRig::poll_now() not calling
// its seam (laps() stays 0).
TEST_CASE("driver_rig - PolledRig pause and poll_now forward to the driver's seams", "[driver_rig]") {
    StubRig rig(
        kRigTiming, [](StubFake&, FakeTaskClock& c) { return std::make_unique<PollingStub>(c, true); },
        [](PollingStub& d, bool on) { d.pause(on); }, [](PollingStub& d) { d.poll_now(); });
    REQUIRE(rig.connect());
    rig.pause(true);
    rig.tick();
    CHECK(rig.driver().laps() == 0);  // the clock moved, no cycle counted
    rig.poll_now();
    CHECK(rig.driver().laps() == 1);         // the cycle ran on the test thread
    CHECK(rig.clock().waiter_count() == 1);  // and the poller is still parked
}

// A rig built without a seam fails the case when it is called, so each is a [!shouldfail] case: the case passes only
// while the call fails.
// Falsified by: PolledRig::pause() returning without the FAIL when it has no seam (the case then passes).
TEST_CASE("driver_rig - PolledRig pause fails without a pause seam", "[driver_rig][!shouldfail]") {
    StubRig rig(kRigTiming, [](StubFake&, FakeTaskClock& c) { return std::make_unique<PollingStub>(c, false); });
    rig.pause(true);
}

// Falsified by: PolledRig::poll_now() returning without the FAIL when it has no seam (the case then passes).
TEST_CASE("driver_rig - PolledRig poll_now fails without a poll_now seam", "[driver_rig][!shouldfail]") {
    StubRig rig(kRigTiming, [](StubFake&, FakeTaskClock& c) { return std::make_unique<PollingStub>(c, false); });
    rig.poll_now();
}

// Falsified by: PolledRig::expect_error() swapping code and fn or dropping the code check.
TEST_CASE("driver_rig - PolledRig expect_error accepts the expected code", "[driver_rig]") {
    StubRig rig(kRigTiming, [](StubFake&, FakeTaskClock& c) { return std::make_unique<PollingStub>(c, false); });
    rig.expect_error(AlpacaError::NotConnected, [] { throw AlpacaException("x", AlpacaError::NotConnected); });
}

// [!shouldfail]: a wrong code aborts the test case, so the case passes only while expect_error() compares it.
// Falsified by: PolledRig::expect_error() not comparing the code.
TEST_CASE("driver_rig - PolledRig expect_error fails on the wrong code", "[driver_rig][!shouldfail]") {
    StubRig rig(kRigTiming, [](StubFake&, FakeTaskClock& c) { return std::make_unique<PollingStub>(c, false); });
    rig.expect_error(AlpacaError::NotConnected, [] { throw AlpacaException("x", AlpacaError::InvalidValue); });
}

// Falsified by: ~PolledRig() without the set_connected(false).
TEST_CASE("driver_rig - PolledRig destructor disconnects a connected driver", "[driver_rig]") {
    std::atomic<bool> disconnected{false};
    {
        StubRig rig(kRigTiming,
                    [&](StubFake&, FakeTaskClock& c) { return std::make_unique<PollingStub>(c, true, &disconnected); });
        REQUIRE(rig.connect());
        CHECK_FALSE(disconnected.load());
    }
    CHECK(disconnected.load());
}

// Falsified by: PolledRig calling the factory with a copy of the fake or clock.
TEST_CASE("driver_rig - PolledRig hands the factory its own fake and clock", "[driver_rig]") {
    StubFake* seen_fake = nullptr;
    FakeTaskClock* seen_clock = nullptr;
    StubRig rig(kRigTiming, [&](StubFake& f, FakeTaskClock& c) {
        seen_fake = &f;
        seen_clock = &c;
        return std::make_unique<PollingStub>(c, false);
    });
    CHECK(seen_fake == &rig.fake());
    CHECK(seen_clock == &rig.clock());
}

// #3045: call_stepping() moves the task clock only while the call, or a thread it started, is parked on it. A call
// busy in real time (a wire turn) must see no virtual time pass, or a verified stop's round can end before its
// first read and resend the stop.
TEST_CASE("driver_rig - call_stepping holds the clock while the call is busy in real time", "[driver_rig]") {
    FakeTaskClock clock;
    std::chrono::nanoseconds moved{-1};
    call_stepping(clock, [&] {
        const auto start = clock.now();
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        moved = clock.now() - start;
        clock.sleep_for(std::chrono::milliseconds(250));
    });
    CHECK(moved == std::chrono::nanoseconds(0));
}

// #3808: hold_in_link_loss_gap() holds only its own worker. Another thread that reaches the seam during the hold passes
// it, so the held thread is always one the helper joins. The getter waits until the other thread has passed the
// installed seam, so a hook that holds any thread would hold that one instead and stop its count.
// Falsified by: driver_rig.h hold_first_in_link_loss_gap() without its thread id check.
TEST_CASE("driver_rig - hold_in_link_loss_gap holds only its own worker (#3808)", "[driver_rig]") {
    std::atomic<bool> stop{false};
    std::atomic<int> passes{0};
    std::thread other([&] {
        while (!stop.load()) {
            alpacacore::util::link_loss_recheck_gap();
            passes.fetch_add(1);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });
    bool other_passed_during_hold = false;
    const bool held = hold_in_link_loss_gap(
        [&] {
            const int base = passes.load();
            (void)wait_until([&] { return passes.load() >= base + 3; }, std::chrono::seconds(2));
            alpacacore::util::link_loss_recheck_gap();
        },
        [&] {
            const int base = passes.load();
            other_passed_during_hold = wait_until([&] { return passes.load() >= base + 3; }, std::chrono::seconds(2));
        });
    stop.store(true);
    other.join();
    CHECK(held);
    CHECK(other_passed_during_hold);
}
