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

#include <alpacacore/util/async_operation.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <future>
#include <mutex>
#include <thread>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"

namespace {

using alpacacore::test::FakeTaskClock;
using alpacacore::test::step_until;
using alpacacore::test::StepOptions;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;

// A stand-in for a driver's status poll: one tick a second on the clock, `on_tick` at each, until stopped.
struct Poll {
    FakeTaskClock& clock;
    std::function<void()> on_tick;
    std::atomic<bool> stop{false};
    std::atomic<bool> exited{false};
    std::thread thread{[this] {
        while (!stop.load()) {
            clock.sleep_for(1s);
            if (on_tick) on_tick();
        }
        exited = true;
    }};

    ~Poll() {
        stop = true;
        (void)clock.drain_until([this] { return exited.load(); }, 1s, 5000ms);
        thread.join();
    }
};

}  // namespace

TEST_CASE("FakeTaskClock - a clock nobody has waited on is never quiet", "[util][task-clock][driver_rig]") {
    FakeTaskClock clock;
    CHECK_FALSE(clock.wait_for_quiescent(20ms));
}

TEST_CASE("FakeTaskClock - quiet means every thread that waited here is parked again",
          "[util][task-clock][driver_rig]") {
    FakeTaskClock clock;
    std::promise<void> go;
    std::thread body([&] {
        clock.sleep_for(1s);
        go.get_future().wait();  // off the clock: a device exchange in real time
        clock.sleep_for(1s);
    });
    REQUIRE(clock.wait_for_quiescent(2000ms));

    clock.advance(1s);
    CHECK_FALSE(clock.wait_for_quiescent(50ms));  // woken, and now blocked off the clock

    go.set_value();
    REQUIRE(clock.wait_for_quiescent(2000ms));
    clock.advance(1s);
    body.join();
    CHECK_FALSE(clock.wait_for_quiescent(20ms));  // an exited thread is forgotten
}

TEST_CASE("FakeTaskClock - a wait whose predicate already holds is not quiet", "[util][task-clock][driver_rig]") {
    FakeTaskClock clock;
    std::mutex mutex;
    std::condition_variable cv;
    bool ready = false;
    std::thread body([&] {
        std::unique_lock<std::mutex> lock(mutex);
        (void)clock.wait_for(lock, cv, 1s, [&] { return ready; });
    });
    CHECK(clock.wait_for_quiescent(2000ms));
    {
        std::lock_guard<std::mutex> lock(mutex);
        ready = true;  // the notify that follows has not run the thread yet
    }
    CHECK_FALSE(clock.wait_for_quiescent(50ms));
    cv.notify_all();
    body.join();
}

TEST_CASE("step_until - waits for a body the call just spawned, with a poll already parked",
          "[util][task-clock][driver_rig]") {
    FakeTaskClock clock;
    Poll poll{clock, nullptr};
    REQUIRE(clock.wait_for_quiescent(2000ms));

    std::atomic<bool> done{false};
    const auto start = clock.now();
    alpacacore::util::OperationGeneration generation;
    alpacacore::util::AsyncOperation op("test", generation, clock);
    op.start([&](alpacacore::util::OperationContext& ctx) {
        std::this_thread::sleep_for(30ms);  // a first device exchange, before the body's first wait
        (void)ctx.wait_for(500ms);
        std::this_thread::sleep_for(30ms);
        (void)ctx.wait_for(500ms);
        done = true;
    });
    REQUIRE(step_until(clock, [&] { return done.load(); }));
    op.cancel_all_and_join();
    // Each wait was stamped at the time the one before it ended: no step landed during an exchange.
    CHECK(clock.now() - start == 1000ms);
}

TEST_CASE("step_until - does not step while a thread a notify woke is off the clock",
          "[util][task-clock][driver_rig]") {
    FakeTaskClock clock;
    std::mutex mutex;
    std::condition_variable cv;
    bool frame = false;
    std::atomic<bool> done{false};
    std::thread body([&] {
        {
            std::unique_lock<std::mutex> lock(mutex);
            (void)clock.wait_for(lock, cv, std::chrono::hours(1), [&] { return frame; });
        }
        std::this_thread::sleep_for(30ms);  // the exchange the frame allowed
        clock.sleep_for(500ms);
        done = true;
    });
    REQUIRE(wait_until([&] { return clock.waiter_count() == 1; }, 2000ms));
    Poll poll{clock, [&] {
                  {
                      std::lock_guard<std::mutex> lock(mutex);
                      frame = true;
                  }
                  cv.notify_all();
              }};
    REQUIRE(wait_until([&] { return clock.waiter_count() == 2; }, 2000ms));

    const auto start = clock.now();
    REQUIRE(step_until(clock, [&] { return done.load(); }));
    body.join();
    // The poll's tick at 1 s woke the body by notify; its 500 ms wait was stamped then, not a step later.
    CHECK(clock.now() - start == 1500ms);
}

TEST_CASE("step_until - on_thread steps one body while another thread stays off the clock",
          "[util][task-clock][driver_rig]") {
    FakeTaskClock clock;
    std::promise<void> release;
    std::thread held([&] {
        clock.sleep_for(1ms);
        release.get_future().wait();  // known to the clock, and off it for the whole case
    });
    REQUIRE(clock.wait_for_quiescent(2000ms));
    clock.advance(1ms);

    std::atomic<bool> done{false};
    std::thread body([&] {
        clock.sleep_for(500ms);
        done = true;
    });
    const auto before = clock.now();
    CHECK_FALSE(step_until(clock, [&] { return done.load(); }, {.rendezvous = 100ms}));  // never quiet
    CHECK(clock.now() == before);

    CHECK(step_until(clock, [&] { return done.load(); }, {.on_thread = body.get_id()}));

    release.set_value();
    held.join();
    (void)clock.drain_until([&] { return done.load(); }, 500ms, 5000ms);  // a failed check must not hang the join
    body.join();
}

TEST_CASE("step_until - gives up without moving time when nothing waits on the clock",
          "[util][task-clock][driver_rig]") {
    FakeTaskClock clock;
    const auto before = clock.now();
    CHECK_FALSE(step_until(clock, [] { return false; }, {.rendezvous = 50ms}));
    CHECK(clock.now() == before);
}

TEST_CASE("step_until - advance moves the case's other clocks with each step", "[util][task-clock][driver_rig]") {
    FakeTaskClock clock;
    Poll poll{clock, nullptr};
    std::chrono::nanoseconds motors{0};
    const auto start = clock.now();
    REQUIRE(step_until(clock, [&] { return clock.now() - start >= 2s; },
                       {.step = 500ms, .advance = [&](std::chrono::nanoseconds step) {
                            motors += step;
                            clock.advance(step);
                        }}));
    CHECK(motors == 2s);
}

TEST_CASE("step_until - stops at its limit of virtual time", "[util][task-clock][driver_rig]") {
    FakeTaskClock clock;
    Poll poll{clock, nullptr};
    const auto start = clock.now();
    CHECK_FALSE(step_until(clock, [] { return false; }, {.limit = 3s}));
    CHECK(clock.now() - start == 3s);
}

TEST_CASE("FakeTaskClock - a spawn seam's bodyless thread does not keep the clock busy",
          "[util][task-clock][driver_rig]") {
    FakeTaskClock clock;
    Poll poll{clock, nullptr};
    REQUIRE(clock.wait_for_waiters(1, 2s));
    auto held = clock.spawn_without_body();
    clock.task_started(held.get_id());
    CHECK(clock.wait_for_quiescent(2s));
    held.join();
}

TEST_CASE("step_until - returns when a step's thread blocks off the clock right where done holds",
          "[util][task-clock][driver_rig]") {
    FakeTaskClock clock;
    std::atomic<bool> reached{false};
    alpacacore::test::Latch held;
    Poll poll{clock, [&] {
                  reached = true;
                  held.block();
              }};
    const auto start = std::chrono::steady_clock::now();
    CHECK(step_until(clock, [&] { return reached.load(); }, {.rendezvous = 10s}));
    CHECK(std::chrono::steady_clock::now() - start < 5s);  // not the rendezvous bound
    held.release();
}

TEST_CASE("async_on_clock - returns only once the call waits on the clock, however late its thread runs",
          "[util][task-clock][driver_rig]") {
    FakeTaskClock clock;
    std::mutex mutex;
    std::condition_variable cv;
    auto call = alpacacore::test::async_on_clock(clock, [&] {
        std::this_thread::sleep_for(50ms);  // real time: a loaded host that runs the thread late
        std::unique_lock<std::mutex> lock(mutex);
        return clock.wait_for(lock, cv, 1s, [] { return false; });
    });
    CHECK(clock.waiter_count() == 1);
    CHECK(step_until(clock, [&] { return call.wait_for(0s) == std::future_status::ready; }, {.limit = 2s}));
    CHECK_FALSE(call.get());
}

// #3784: the waiter's mutex is a driver's mutex, and a driver that keeps it must not hang the test.
TEST_CASE("FakeTaskClock - wait_for_quiescent ends at its bound while another thread keeps a waiter's mutex",
          "[util][task-clock][driver_rig]") {
    FakeTaskClock clock;
    std::mutex mutex;
    std::condition_variable cv;
    std::atomic<bool> stop{false};
    std::thread body([&] {
        std::unique_lock<std::mutex> lock(mutex);
        (void)clock.wait_for(lock, cv, 1s, [&] { return stop.load(); });
    });
    REQUIRE(clock.wait_for_quiescent(2000ms));

    alpacacore::test::Latch keep;
    std::promise<void> locked;
    std::thread holder([&] {
        const std::lock_guard<std::mutex> lock(mutex);
        locked.set_value();
        keep.block();
    });
    locked.get_future().wait();
    auto quiet = std::async(std::launch::async, [&] { return clock.wait_for_quiescent(50ms); });
    const bool ended = quiet.wait_for(5s) == std::future_status::ready;
    keep.release();
    holder.join();
    CHECK(ended);
    CHECK_FALSE(quiet.get());  // a mutex it could not take is not quiet

    CHECK(clock.wait_for_quiescent(2000ms));  // released: quiet again
    stop = true;
    cv.notify_all();
    body.join();
}

// #3784: stepping on would run virtual time ahead of a caller that has not reached the clock.
TEST_CASE("wait_for_caller - reports a caller that neither parks on the clock nor returns",
          "[util][task-clock][driver_rig]") {
    FakeTaskClock clock;
    alpacacore::test::Latch held;
    std::atomic<bool> returned{false};
    std::thread caller([&] {
        held.block();  // off the clock: a device exchange in real time
        clock.sleep_for(1s);
        returned = true;
    });
    CHECK_FALSE(alpacacore::test::wait_for_caller(clock, caller.get_id(), [&] { return returned.load(); }, 50ms));
    held.release();
    CHECK(alpacacore::test::wait_for_caller(clock, caller.get_id(), [&] { return returned.load(); }));
    CHECK(step_until(clock, [&] { return returned.load(); }, {.limit = 2s}));
    caller.join();
}

// [!shouldfail]: async_on_clock() aborts the test case at its bound, so the case passes only while it does.
TEST_CASE("async_on_clock - a call that never reaches the clock fails the case",
          "[util][task-clock][driver_rig][!shouldfail]") {
    FakeTaskClock clock;
    alpacacore::test::Latch held;
    auto call = alpacacore::test::async_on_clock(clock, [&] { held.block(); }, 50ms);  // fails here
    held.release();
    call.get();
}
