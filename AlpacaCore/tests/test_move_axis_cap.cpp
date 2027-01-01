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

// util::MoveAxisCap (#3304): the MoveAxis cap the telescope drivers share, on fake hooks and the fake task clock.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/move_axis_cap.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"

using alpacacore::test::FakeTaskClock;
using alpacacore::util::MoveAxisCap;
using namespace std::chrono_literals;

namespace {

// A cap over a scripted mount: counts the stops and records each outcome. The mount reports stopped unless `moving`.
struct CapRig {
    FakeTaskClock clock;
    MoveAxisCap cap{"Test", clock, "the driver stopped it"};
    std::atomic<int> stops{0};
    std::atomic<bool> moving{false};
    std::atomic<int> emergency_stops{0};
    std::mutex mutex;
    std::vector<std::pair<MoveAxisCap::Outcome, std::string>> outcomes;  // under mutex
    // The bodies whose threads have not returned, counted before each thread exists (the slots' spawn seam), so
    // run_stop() can tell a body that has not reached its wait yet from one that has returned (#3274).
    std::atomic<int> live{0};

    CapRig() {
        cap.set_spawn_for_testing([this](std::function<void()> fn) {
            ++live;
            try {
                return std::thread([this, fn = std::move(fn)] {
                    struct Returned {
                        std::atomic<int>& live;
                        ~Returned() { --live; }
                    } returned{live};
                    fn();
                });
            } catch (...) {
                --live;
                throw;
            }
        });
    }
    ~CapRig() { cap.join(); }

    MoveAxisCap::Body body() {
        return {
            .hooks =
                [this](alpacacore::util::OperationContext&) {
                    return alpacacore::util::StopVerifyHooks{
                        [this] { ++stops; },
                        [this]() -> std::optional<alpacacore::util::MotionStatusReading> {
                            return alpacacore::util::MotionStatusReading{moving.load(), clock.now()};
                        },
                        [this]() -> std::optional<alpacacore::util::PositionReading> {
                            return alpacacore::util::PositionReading{alpacacore::util::MountPosition{1.0, 10.0},
                                                                     clock.now()};
                        },
                    };
                },
            .outcome =
                [this](const alpacacore::util::OperationContext&, MoveAxisCap::Outcome outcome,
                       const std::string& text) {
                    std::lock_guard<std::mutex> lock(mutex);
                    outcomes.emplace_back(outcome, text);
                },
            .emergency_stop =
                [this] {
                    ++emergency_stops;
                    return true;
                },
        };
    }

    MoveAxisCap::Ticket move(int axis, std::chrono::nanoseconds limit = 60s) {
        const auto ticket = cap.arm(axis, limit);
        cap.start(ticket, body());
        return ticket;
    }

    void advance(std::chrono::nanoseconds by) {
        clock.advance(by);
        REQUIRE(clock.wait_for_woken_settled(2s));
    }

    // Lets a body past its limit run its verified stop to the end: 250 ms polls, 10 s in all. Call it only once
    // every body still waiting is past its limit, or it moves their deadlines closer too. Each step first waits for a
    // body to wait on the clock, or for every body to have returned, which ends the stepping (#3274: waiting 100 ms for
    // a waiter on each step left of the 40 cost about 3 s a case). No waiter alone does not end it: a body whose
    // thread starts late, after the advance that passed its limit (a renewal's, with the superseded body's stale wait
    // counted for it before), has not reached its stop yet.
    void run_stop() {
        for (int i = 0; i < 40; ++i) {
            REQUIRE(alpacacore::test::wait_until([this] { return clock.waiter_count() > 0 || live.load() == 0; }, 5s));
            if (clock.waiter_count() == 0) return;
            advance(250ms);
        }
    }

    std::size_t outcome_count() {
        std::lock_guard<std::mutex> lock(mutex);
        return outcomes.size();
    }
};

const auto refuse_thread = [](const std::function<void()>&) -> std::thread {
    throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
};

}  // namespace

TEST_CASE("MoveAxisCap - a cap stops its axis at its configured limit and keeps the outcome", "[move-axis-cap]") {
    CapRig rig;
    rig.move(0, 20s);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    rig.advance(20s - 100ms);
    CHECK(rig.stops.load() == 0);
    CHECK(rig.outcome_count() == 0);
    rig.advance(100ms);
    rig.run_stop();
    CHECK(rig.stops.load() == 1);
    REQUIRE(rig.outcome_count() == 1);
    CHECK(rig.outcomes[0].first == MoveAxisCap::Outcome::Stopped);
    CHECK(rig.outcomes[0].second == "MoveAxis on axis 0 ran 20 s, the longest allowed; the driver stopped it");
}

TEST_CASE("MoveAxisCap - a renewal supersedes the earlier cap and its body sends nothing", "[move-axis-cap]") {
    CapRig rig;
    rig.move(1);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    rig.advance(30s);
    // The renewal cancels the first body, which may still be registered, not yet run, when the renewal's body starts:
    // a count of one waiter could be the first body's, and the case stepped on before the renewal's body had a wait.
    // Under load that body then started after every advance below, and run_stop() found no waiter and returned
    // before its stop (#3274: 3 in 102 full runs of the OnStep binary on a loaded board). The next wait registered
    // after the cancel is the renewal body's.
    const auto waits = rig.clock.wait_count();
    rig.move(1);  // renews: its own 60 s from here
    REQUIRE(rig.clock.wait_for_wait_count(waits + 1, 2s));
    rig.advance(40s);                            // 70 s: past the first move's 60 s
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));  // the renewal's body waits on; the first body has returned
    CHECK(rig.stops.load() == 0);
    CHECK(rig.outcome_count() == 0);
    rig.advance(20s);  // past the renewal's 60 s
    rig.run_stop();
    CHECK(rig.stops.load() == 1);
    REQUIRE(rig.outcome_count() == 1);
    CHECK(rig.outcomes[0].second == "MoveAxis on axis 1 ran 60 s, the longest allowed; the driver stopped it");
}

TEST_CASE("MoveAxisCap - a cancel before the limit sends nothing and keeps nothing", "[move-axis-cap]") {
    CapRig rig;
    const auto ticket = rig.move(0);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    rig.advance(30s);
    SECTION("cancel") { rig.cap.cancel(0); }
    SECTION("cancel_all") { rig.cap.cancel_all(); }
    CHECK_FALSE(rig.cap.latest(ticket));
    rig.cap.start(ticket, rig.body());  // a late start of the cancelled move starts nothing
    rig.advance(60s);
    rig.run_stop();
    CHECK(rig.stops.load() == 0);
    CHECK(rig.outcome_count() == 0);
}

// #2651: two MoveAxis calls on one axis start their caps after the driver's locks are released, in either order.
TEST_CASE("MoveAxisCap - an older start that lands last leaves the newer move its own limit", "[move-axis-cap]") {
    CapRig rig;
    const auto older = rig.cap.arm(0, 60s);
    rig.clock.advance(10s);
    const auto newer = rig.cap.arm(0, 60s);
    rig.cap.start(newer, rig.body());
    rig.cap.start(older, rig.body());  // starts nothing
    CHECK_FALSE(rig.cap.latest(older));
    CHECK(rig.cap.latest(newer));
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    rig.advance(55s);  // 65 s from the older arm, 55 s from the newer
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    CHECK(rig.stops.load() == 0);
    rig.advance(6s);
    rig.run_stop();
    CHECK(rig.stops.load() == 1);
    CHECK(rig.outcome_count() == 1);
}

TEST_CASE("MoveAxisCap - a start the slot refuses stops the axis and throws", "[move-axis-cap]") {
    CapRig rig;
    rig.cap.set_spawn_for_testing(refuse_thread);
    auto body = rig.body();
    std::string expected_tail;
    bool stop_says_stopped = true;
    SECTION("the emergency stop works") { expected_tail = "; the axis was stopped"; }
    SECTION("the emergency stop fails") {
        body.emergency_stop = [&rig]() -> bool {
            ++rig.emergency_stops;
            throw alpacacore::AlpacaException("link down", alpacacore::AlpacaError::DriverException);
        };
        expected_tail = "; the emergency stop failed: link down";
    }
    SECTION("a newer command owns the axis") {
        body.emergency_stop = [&rig] {
            ++rig.emergency_stops;
            return false;
        };
        stop_says_stopped = false;
    }
    const auto ticket = rig.cap.arm(1, 60s);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { rig.cap.start(ticket, body); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(rig.emergency_stops.load() == 1);
    CHECK(message.rfind("MoveAxis on axis 1: the cap could not start (", 0) == 0);
    if (stop_says_stopped) {
        CHECK(message.size() >= expected_tail.size());
        CHECK(message.compare(message.size() - expected_tail.size(), expected_tail.size(), expected_tail) == 0);
    } else {
        CHECK(message.find("stopped") == std::string::npos);
        CHECK(message.back() == ')');
    }
}

TEST_CASE("MoveAxisCap - a cap stop that does not verify reports StopFailed with the failure text", "[move-axis-cap]") {
    CapRig rig;
    rig.moving = true;  // the mount reports motion through every stop
    rig.move(0);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    rig.advance(60s);
    rig.run_stop();
    CHECK(rig.stops.load() == 3);
    REQUIRE(rig.outcome_count() == 1);
    CHECK(rig.outcomes[0].first == MoveAxisCap::Outcome::StopFailed);
    CHECK(rig.outcomes[0].second == std::string("MoveAxis on axis 0 ran 60 s, the longest allowed; the stop failed: ") +
                                        alpacacore::util::kStopNotVerifiedText);
}

// #4029: a Disconnect asks this before it trusts one more stop of an axis that a cap could not stop.
TEST_CASE("MoveAxisCap - stop_begun is true from the start of an arm's stop until the next arm or cancel",
          "[move-axis-cap]") {
    CapRig rig;
    CHECK_FALSE(rig.cap.stop_begun(0));  // never armed
    rig.moving = true;
    rig.move(0, 20s);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    CHECK_FALSE(rig.cap.stop_begun(0));  // its limit is ahead
    rig.advance(20s);
    rig.run_stop();
    REQUIRE(rig.outcome_count() == 1);
    CHECK(rig.cap.stop_begun(0));
    CHECK_FALSE(rig.cap.stop_begun(1));
    rig.cap.join();
    CHECK(rig.cap.stop_begun(0));
    SECTION("a cancel ends it") { rig.cap.cancel(0); }
    SECTION("the next arm ends it") { static_cast<void>(rig.cap.arm(0, 20s)); }
    CHECK_FALSE(rig.cap.stop_begun(0));
}

TEST_CASE("MoveAxisCap - stop_begun is true after an early stop", "[move-axis-cap]") {
    CapRig rig;
    rig.moving = true;
    auto body = rig.body();
    body.early_stop = [](alpacacore::util::OperationContext&) { return std::optional<std::string>("too low"); };
    body.early_stop_interval = 1s;
    rig.cap.start(rig.cap.arm(1, 60s), body);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    CHECK_FALSE(rig.cap.stop_begun(1));
    rig.advance(1s);
    rig.run_stop();
    REQUIRE(rig.outcome_count() == 1);
    CHECK(rig.cap.stop_begun(1));
}

TEST_CASE("MoveAxisCap - a cap on one axis leaves the other axis's cap running", "[move-axis-cap]") {
    CapRig rig;
    rig.move(0);
    rig.move(1, 30s);
    REQUIRE(rig.clock.wait_for_waiters(2, 2s));
    rig.cap.cancel(1);
    rig.advance(60s);
    rig.run_stop();
    CHECK(rig.stops.load() == 1);
    REQUIRE(rig.outcome_count() == 1);
    CHECK(rig.outcomes[0].second.rfind("MoveAxis on axis 0 ", 0) == 0);
}

// R1 (#3304, iOptron #2770): a body may stop its move before the limit, with a text of its own.
TEST_CASE("MoveAxisCap - an early stop before the limit runs the verified stop and keeps its own text",
          "[move-axis-cap]") {
    CapRig rig;
    std::atomic<bool> crossed{false};
    std::atomic<int> checks{0};
    auto body = rig.body();
    body.early_stop = [&](alpacacore::util::OperationContext&) -> std::optional<std::string> {
        ++checks;
        if (!crossed.load()) return std::nullopt;
        return std::string("MoveAxis stopped at the floor");
    };
    body.early_stop_interval = 1s;
    const auto ticket = rig.cap.arm(0, 60s);
    rig.cap.start(ticket, body);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    rig.advance(1s);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    rig.advance(1s);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    CHECK(checks.load() == 2);
    CHECK(rig.stops.load() == 0);
    crossed = true;
    rig.advance(1s);  // 3 s: far short of the 60 s limit
    rig.run_stop();
    CHECK(rig.stops.load() == 1);
    REQUIRE(rig.outcome_count() == 1);
    CHECK(rig.outcomes[0].first == MoveAxisCap::Outcome::Stopped);
    CHECK(rig.outcomes[0].second == "MoveAxis stopped at the floor");
}

TEST_CASE("MoveAxisCap - an early stop that does not verify reports StopFailed with its own text", "[move-axis-cap]") {
    CapRig rig;
    rig.moving = true;  // the mount reports motion through every stop
    auto body = rig.body();
    body.early_stop = [](alpacacore::util::OperationContext&) -> std::optional<std::string> {
        return std::string("MoveAxis stopped at the floor");
    };
    body.early_stop_interval = 1s;
    rig.cap.start(rig.cap.arm(1, 60s), body);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    rig.advance(1s);
    rig.run_stop();
    CHECK(rig.stops.load() == 3);
    REQUIRE(rig.outcome_count() == 1);
    CHECK(rig.outcomes[0].first == MoveAxisCap::Outcome::StopFailed);
    CHECK(rig.outcomes[0].second ==
          std::string("MoveAxis stopped at the floor; the stop failed: ") + alpacacore::util::kStopNotVerifiedText);
}

// Falsified by: move_axis_cap.h run() ignoring a false run_verified_stop() after an early stop (the cancelled body
// reports Stopped over the newer command's move).
TEST_CASE("MoveAxisCap - a cancel during an early stop's check ends the body with no outcome",
          "[move-axis-cap][issue3371]") {
    CapRig rig;
    rig.moving = true;  // the check goes on until the cancel
    auto body = rig.body();
    body.early_stop = [](alpacacore::util::OperationContext&) { return std::optional<std::string>("too low"); };
    body.early_stop_interval = 1s;
    rig.cap.start(rig.cap.arm(0, 60s), body);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    rig.advance(1s);
    REQUIRE(rig.stops.load() == 1);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    rig.cap.cancel(0);
    rig.cap.join();
    CHECK(rig.stops.load() == 1);
    CHECK(rig.outcome_count() == 0);
}

TEST_CASE("MoveAxisCap - a body with no early stop waits out its window in one wait", "[move-axis-cap]") {
    CapRig rig;
    auto body = rig.body();
    body.early_stop_interval = 1s;  // an interval alone checks nothing
    rig.cap.start(rig.cap.arm(0, 60s), body);
    REQUIRE(rig.clock.wait_for_waiters(1, 2s));
    const std::uint64_t waits = rig.clock.wait_count();
    for (int i = 0; i < 5; ++i) rig.advance(1s);
    CHECK(rig.clock.wait_count() == waits);  // still the one wait, never woken
    CHECK(rig.clock.waiter_count() == 1);
    rig.advance(55s);
    rig.run_stop();
    CHECK(rig.stops.load() == 1);
    REQUIRE(rig.outcome_count() == 1);
    CHECK(rig.outcomes[0].second == "MoveAxis on axis 0 ran 60 s, the longest allowed; the driver stopped it");
}

TEST_CASE("MoveAxisCap - a default ticket is never the latest arm and starts nothing", "[move-axis-cap]") {
    CapRig rig;
    rig.cap.set_spawn_for_testing(refuse_thread);  // a start that reached the slot would throw
    const MoveAxisCap::Ticket none{};
    CHECK_FALSE(rig.cap.latest(none));
    CHECK_NOTHROW(rig.cap.start(none, rig.body()));
    CHECK(rig.emergency_stops.load() == 0);
}
