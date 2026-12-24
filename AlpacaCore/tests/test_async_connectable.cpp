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

// AsyncConnectable is the shared connection-thread base for all 26 vendor
// drivers (issue #100). These tests encode two contracts that a 2026-07
// ConformU session found were NOT actually honored by a caller:
//
// 1. get_connecting() is the only signal guaranteed to stay true for a
//    task's entire lifetime. get_connected() is NOT safe as a completion
//    signal: a driver following the documented driver-lifecycle.instructions.md pattern (clear
//    connected_ at the START of teardown, before a throwing SDK close) will
//    have get_connected() read false while get_connecting() is still true.
//    A router disconnect-completion wait that polled `get_connected() &&
//    get_connecting()` exited as soon as connected_ flipped, well before the
//    task actually finished -- letting a client's next Connect() race the
//    still-running disconnect and get silently dropped by the rule below.
// 2. A connect() racing an in-flight disconnect is QUEUED (pending_connect_)
//    and run by the task tail; a disconnect() racing an in-flight connect is
//    NEVER dropped (recorded and honored by the task tail), and always
//    outranks a queued connect.

#include <alpacacore/async_connectable.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <functional>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "connect_hold_gate.h"
#include "driver_rig.h"

namespace {

using namespace std::chrono_literals;
using alpacacore::test::ConnectHoldGate;

// Minimal driver double. Mirrors the QHY camera's real pattern: connected_
// clears at the START of a (simulated slow) disconnect, and is set only at
// the END of a (simulated slow) connect -- see qhy_camera_driver.cpp
// set_connected_impl().
class TestConnectable : public alpacacore::AsyncConnectable {
public:
    TestConnectable() : AsyncConnectable("Test") {}
    ~TestConnectable() override { shutdown_connection(); }

    // A lost link reads false while the driver still holds its session, as
    // the OnStep and Sky-Watcher drivers do (decision 0009).
    bool get_connected() const override { return connected_.load() && !link_lost_.load(); }
    bool get_connecting() const { return connection_task_active(); }

    void set_connected(bool connect) override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!connect) {
            if (record_disconnect_if_connect_in_flight(connected_.load())) {
                return;
            }
            in_disconnect_task = true;
            if (!connected_.load()) {
                return;
            }
            connected_.store(false);  // cleared FIRST, before the "slow" teardown
            link_lost_.store(false);
            alpacacore::test::connect_hold(op_delay_);  // the "slow" teardown; a case's ConnectHoldGate holds it
            if (fail_disconnect_.load()) {
                // Mirrors a throwing SDK close mid-teardown: connected_ is
                // already cleared (driver-lifecycle.instructions.md pattern) but the teardown did
                // not complete.
                throw std::runtime_error("simulated teardown failure");
            }
            ++disconnect_completions_;
            return;
        }
        // A connect on a thread that already ran a disconnect is the task
        // tail running a connect that was queued behind that disconnect.
        if (in_disconnect_task) {
            ++tail_connects_;
        }
        // A lost link reads disconnected for a connect, as in the drivers.
        if (consume_pending_disconnect(get_connected())) {
            return;
        }
        if (get_connected()) {
            return;
        }
        alpacacore::test::connect_hold(op_delay_);  // the "slow" connect work; a case's ConnectHoldGate holds it
        if (throw_non_std_.load()) {
            throw 2896;  // not a std::exception
        }
        if (fail_connect_.load()) {
            // A driver that refuses a connect and says why -- the shape every
            // real driver's guard has (issue #358).
            throw std::runtime_error("site latitude and longitude must be set before connecting");
        }
        connected_.store(true);  // set LAST, after the "slow" connect work
        link_lost_.store(lose_link_on_connect_.load());
        ++connect_completions_;
    }

    // This double is not an AlpacaDriver, so there is no virtual to forward
    // to -- it reads the protected accessor directly. A real driver uses
    // ALPACA_EXPOSE_CONNECT_ERROR().
    using alpacacore::AsyncConnectable::connect_cancel;
    using alpacacore::AsyncConnectable::connect_cancel_message;
    using alpacacore::AsyncConnectable::connecting_error;
    using alpacacore::AsyncConnectable::kConnectingErrorHold;
    using alpacacore::AsyncConnectable::last_connect_error;
    using alpacacore::AsyncConnectable::set_connecting_error_clock_for_testing;
    // This double holds mutex_ across its whole connect, so a sync set_connected(false) would wait for it; a case
    // calls the base's sync gate directly, as a real driver's set_connected(false) does under its own lock.
    using alpacacore::AsyncConnectable::record_disconnect_if_connect_in_flight;

    using alpacacore::AsyncConnectable::set_connection_spawn_for_testing;
    using alpacacore::AsyncConnectable::shutdown_connection;

    void connect() { start_connection_task(true); }
    void disconnect() { start_connection_task(false); }

    std::chrono::milliseconds op_delay_{50};
    std::atomic<bool> fail_disconnect_{false};
    std::atomic<bool> fail_connect_{false};
    std::atomic<bool> throw_non_std_{false};         ///< a connect throws an int
    std::atomic<bool> lose_link_on_connect_{false};  ///< the link is lost as the connect ends
    std::atomic<int> connect_completions_{0};
    std::atomic<int> disconnect_completions_{0};
    std::atomic<int> tail_connects_{0};  ///< connects run by a task tail after a disconnect

private:
    // Fresh per task thread: set once this thread has run a disconnect.
    static inline thread_local bool in_disconnect_task = false;
    std::mutex mutex_;
    std::atomic<bool> connected_{false};
    std::atomic<bool> link_lost_{false};
};

void wait_until_idle(TestConnectable& d, std::chrono::milliseconds budget = 2s) {
    auto deadline = std::chrono::steady_clock::now() + budget;
    while (d.get_connecting() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(1ms);
    }
}

}  // namespace

TEST_CASE("AsyncConnectable - basic connect/disconnect cycle", "[async_connectable][unit]") {
    TestConnectable d;
    REQUIRE_FALSE(d.get_connected());

    d.connect();
    wait_until_idle(d);
    REQUIRE(d.get_connected());
    REQUIRE_FALSE(d.get_connecting());

    d.disconnect();
    wait_until_idle(d);
    REQUIRE_FALSE(d.get_connected());
    REQUIRE_FALSE(d.get_connecting());
}

TEST_CASE("AsyncConnectable - get_connected() is not a valid completion signal", "[async_connectable][unit]") {
    // Regression test for the 2026-07 router bug: a caller must not treat
    // get_connected()==false as "the disconnect task is done". This proves
    // the opposite window exists -- connected_ is false while connecting is
    // still true -- so any waiter must poll get_connecting() alone.
    TestConnectable d;
    d.op_delay_ = 100ms;
    d.connect();
    wait_until_idle(d);
    REQUIRE(d.get_connected());

    ConnectHoldGate gate;
    d.disconnect();
    // Held inside the teardown: connected_ is already clear, the task is not done.
    REQUIRE(gate.wait_entered(2000ms));
    CHECK_FALSE(d.get_connected());
    CHECK(d.get_connecting());  // <-- the signal a waiter must actually trust

    gate.release();
    wait_until_idle(d);
    REQUIRE_FALSE(d.get_connecting());
    REQUIRE(d.disconnect_completions_.load() == 1);
}

TEST_CASE("AsyncConnectable - connect racing an in-flight disconnect is queued", "[async_connectable][unit]") {
    TestConnectable d;
    d.op_delay_ = 100ms;
    d.connect();
    wait_until_idle(d);
    REQUIRE(d.get_connected());

    ConnectHoldGate gate;
    d.disconnect();
    REQUIRE(gate.wait_entered(2000ms));  // disconnect is now in flight
    d.connect();                         // queued; the task tail runs it
    gate.release();

    wait_until_idle(d);
    // The caller's newest instruction wins: the queued connect runs after
    // the disconnect finishes, so the device ends up connected again.
    CHECK(d.get_connected());
    CHECK(d.connect_completions_.load() == 2);
    CHECK(d.disconnect_completions_.load() == 1);
}

TEST_CASE("AsyncConnectable - disconnect racing an in-flight connect is never dropped", "[async_connectable][unit]") {
    TestConnectable d;
    d.op_delay_ = 100ms;
    ConnectHoldGate gate;
    d.connect();
    REQUIRE(gate.wait_entered(2000ms));  // connect is now in flight, past its pending-disconnect gate
    d.disconnect();                      // must be recorded, not dropped
    gate.release();

    wait_until_idle(d);
    // The device must end up disconnected: the deferred disconnect the task
    // tail runs after a no-op-looking connect completes.
    CHECK_FALSE(d.get_connected());
}

TEST_CASE("AsyncConnectable - a disconnect queued against a connect reaches a driver whose link was lost",
          "[async_connectable][unit]") {
    // Issue #1289 item 6: the link is lost while the connect runs, so
    // Connected reads false when the task tail looks. The queued Disconnect
    // must still reach set_connected(false), or the lost session is never
    // reset.
    TestConnectable d;
    d.op_delay_ = 100ms;
    d.lose_link_on_connect_.store(true);
    ConnectHoldGate gate;
    d.connect();
    // Past its pending-disconnect gate (#2402): a Disconnect recorded before the connect thread reaches it keeps the
    // connect down, and connect_completions_ does not move.
    REQUIRE(gate.wait_entered(2000ms));
    d.disconnect();  // queued against it
    gate.release();

    wait_until_idle(d);
    CHECK(d.connect_completions_.load() == 1);
    CHECK_FALSE(d.get_connected());
    CHECK(d.disconnect_completions_.load() == 1);  // the teardown ran
}

// Issue #4020: a Connect of a lost link, then a Disconnect before the connect task ran. The Connect finds the newer
// Disconnect at its gate and stays down, and the Disconnect still reaches the driver, which holds the lost session.
TEST_CASE("AsyncConnectable - a disconnect that overtakes a connect of a lost link still runs",
          "[async_connectable][unit]") {
    TestConnectable d;
    d.op_delay_ = 0ms;
    d.lose_link_on_connect_.store(true);
    d.connect();
    wait_until_idle(d);
    REQUIRE(d.connect_completions_.load() == 1);
    REQUIRE_FALSE(d.get_connected());

    alpacacore::test::disconnect_overtakes_connect(d);
    CHECK(d.connect_completions_.load() == 1);     // the Connect stayed down
    CHECK(d.disconnect_completions_.load() == 1);  // the lost session was torn down

    // The Disconnect is spent: the next Connect runs.
    d.lose_link_on_connect_.store(false);
    d.connect();
    wait_until_idle(d);
    CHECK(d.get_connected());
}

// Issue #4020: Connected=true on a client's own thread meets the Disconnect recorded against the connect in flight. A
// Connect never cancels a queued Disconnect, so it stays down and leaves the Disconnect to the task.
TEST_CASE("AsyncConnectable - a sync connect does not take the disconnect recorded against the connect task",
          "[async_connectable][unit]") {
    alpacacore::test::Latch held;  // first: the connect task blocks on it
    TestConnectable d;
    d.op_delay_ = 0ms;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") held.block();
                                       });
    d.connect();
    REQUIRE(held.wait_entered());
    d.disconnect();
    d.set_connected(true);
    CHECK(d.connect_completions_.load() == 0);
    held.release();
    REQUIRE(alpacacore::test::wait_until([&] { return !d.get_connecting(); }));
    CHECK(d.connect_completions_.load() == 0);
    CHECK_FALSE(d.get_connected());
}

TEST_CASE("AsyncConnectable - disconnect/connect/disconnect chain lands disconnected", "[async_connectable][unit]") {
    // Issue #136: the third-alternating-request reconciliation. A disconnect
    // running, a connect queued against it, then a SECOND disconnect — the
    // newest instruction must cancel the queued connect, or the tail
    // reconnects against the caller's latest word.
    TestConnectable d;
    d.op_delay_ = 100ms;
    d.connect();
    wait_until_idle(d);
    REQUIRE(d.get_connected());

    ConnectHoldGate gate;
    d.disconnect();
    REQUIRE(gate.wait_entered(2000ms));  // disconnect in flight
    d.connect();                         // queued
    d.disconnect();                      // must cancel the queued connect
    gate.release();

    wait_until_idle(d);
    CHECK_FALSE(d.get_connected());
    CHECK(d.connect_completions_.load() == 1);  // the queued connect never ran
}

TEST_CASE("AsyncConnectable - failed disconnect drops a queued connect", "[async_connectable][unit]") {
    // Issue #136: if the teardown throws with a pending_connect_ queued, the
    // tail must NOT fire the connect right after the failed teardown — the
    // hardware state is unknown. The dropped connect is visible (Connected
    // stays false) and retryable.
    TestConnectable d;
    d.op_delay_ = 100ms;
    d.connect();
    wait_until_idle(d);
    REQUIRE(d.get_connected());

    d.fail_disconnect_.store(true);
    ConnectHoldGate gate;
    d.disconnect();
    REQUIRE(gate.wait_entered(2000ms));  // failing disconnect in flight
    d.connect();                         // queued; must be dropped
    gate.release();

    wait_until_idle(d);
    CHECK_FALSE(d.get_connecting());
    CHECK(d.connect_completions_.load() == 1);  // no reconnect after the failed teardown
}

TEST_CASE("AsyncConnectable - lifecycle stress with chained pending flags", "[async_connectable][stress-guard]") {
    // TSan-covered regression for the pending_connect_ queuing path and the
    // tail's chained-flag draining (issue #136): hammer alternating async
    // requests from several threads while readers poll. Run under the
    // sanitizers-tsan CI job; even without TSan this catches crashes, hangs,
    // and std::terminate.
    //
    // Tagged [stress-guard], NOT [stress] (issue #322). This file is
    // unconditional in TEST_SOURCES, so while this case carried [stress] the
    // vendor zero-coverage grep was VACUOUS: with every vendor target absent,
    // `alpacacore_tests "[stress]"` still matched this one case and printed
    // "All tests passed (2 assertions in 1 test case)", which the grep accepts
    // -- so sanitizers-tsan went green with zero vendor concurrency coverage,
    // the exact failure that grep exists to catch. [stress] now means "a
    // vendor driver registration"; core/harness self-tests like this one use
    // [stress-guard] and run under their own TSan invocation, so this case
    // keeps its TSan coverage without propping up the vendor threshold.
    TestConnectable d;
    d.op_delay_ = 2ms;
    std::atomic<bool> stop{false};
    std::vector<std::thread> threads;
    for (int i = 0; i < 4; ++i) {
        threads.emplace_back([&d, &stop, i]() {
            int n = i;
            while (!stop.load()) {
                ((n++ % 2) == 0) ? d.connect() : d.disconnect();
                std::this_thread::sleep_for(1ms);
            }
        });
    }
    for (int i = 0; i < 2; ++i) {
        threads.emplace_back([&d, &stop]() {
            while (!stop.load()) {
                static_cast<void>(d.get_connecting());
                static_cast<void>(d.get_connected());
                std::this_thread::sleep_for(1ms);
            }
        });
    }
    std::this_thread::sleep_for(750ms);
    stop.store(true);
    for (auto& t : threads) {
        t.join();
    }
    wait_until_idle(d);

    // Whether the hammering ever lands a connect behind a running disconnect
    // depends on timing (under TSan on arm64 it did not), so drive the chained
    // path once on purpose: queue a connect behind a slow disconnect. The
    // task's tail must run it; without pending_connect_ it is dropped.
    d.op_delay_ = 300ms;
    d.connect();
    wait_until_idle(d);
    REQUIRE(d.get_connected());
    d.tail_connects_.store(0);
    d.disconnect();
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (d.get_connected() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(1ms);  // connected_ clears as the teardown starts
    }
    d.connect();  // queued behind the in-flight disconnect
    wait_until_idle(d);
    CHECK(d.tail_connects_.load() == 1);
    CHECK(d.get_connected());

    // Converge deterministically: the final instruction is a disconnect and
    // it must win regardless of what the hammering left queued.
    d.disconnect();
    wait_until_idle(d);
    CHECK_FALSE(d.get_connected());
    CHECK_FALSE(d.get_connecting());
}

// Issue #358: the reason a connect failed is kept, not just the fact.
TEST_CASE("AsyncConnectable - a failed connect keeps the driver's reason", "[async_connectable][unit]") {
    TestConnectable d;

    // Nothing has happened yet, so there is no reason to report. The router
    // falls back to its old constant on an empty string, so "" has to mean
    // "no failure stands" and never "failed for reasons unknown".
    CHECK(d.last_connect_error().empty());

    d.fail_connect_.store(true);
    d.connect();
    wait_until_idle(d);
    CHECK(!d.get_connected());
    // Verbatim, not a category: the whole point is that the sentence telling
    // the operator what to fix reaches them instead of stopping at the log.
    CHECK(d.last_connect_error() == "site latitude and longitude must be set before connecting");

    // A later successful connect clears it. Cleared at the START of the
    // attempt, so a client polling during a retry cannot read the previous
    // failure's text and attribute it to the attempt in flight.
    d.fail_connect_.store(false);
    d.connect();
    wait_until_idle(d);
    CHECK(d.get_connected());
    CHECK(d.last_connect_error().empty());
}

TEST_CASE("AsyncConnectable - a failed disconnect does not write the connect reason", "[async_connectable][unit]") {
    TestConnectable d;

    d.connect();
    wait_until_idle(d);
    REQUIRE(d.get_connected());
    REQUIRE(d.last_connect_error().empty());

    // A teardown failure is reported on its own path and has no client waiting
    // on a reason here. Were it allowed to write this string, the next thing a
    // client read would be an unrelated teardown message presented as the
    // reason its connect failed -- worse than the constant it replaces.
    d.fail_disconnect_.store(true);
    d.disconnect();
    wait_until_idle(d);
    CHECK(!d.get_connected());
    CHECK(d.last_connect_error().empty());
}

// Issue #776: after a failed Connect(), the completion property (Connecting)
// has to report the failure until the client's next Connect or Disconnect,
// not fall back to false as if the connect had simply finished. #3619 bounds
// that to kConnectingErrorHold; the case below covers the bound.
TEST_CASE("AsyncConnectable - a failed connect stands until the next request", "[async_connectable][unit]") {
    TestConnectable d;
    CHECK(d.connecting_error().empty());

    d.fail_connect_.store(true);
    d.connect();
    wait_until_idle(d);
    REQUIRE_FALSE(d.get_connecting());
    CHECK(d.connecting_error() == "site latitude and longitude must be set before connecting");
    // Read twice: reporting it is not consuming it.
    CHECK(d.connecting_error() == "site latitude and longitude must be set before connecting");

    // A Disconnect resets it; LastConnectError (the management API's copy)
    // keeps the reason, as before.
    d.disconnect();
    wait_until_idle(d);
    CHECK(d.connecting_error().empty());
    CHECK(d.last_connect_error() == "site latitude and longitude must be set before connecting");

    // A new Connect resets it at once, before the attempt finishes.
    d.connect();
    wait_until_idle(d);
    REQUIRE(!d.connecting_error().empty());
    d.fail_connect_.store(false);
    d.op_delay_ = 200ms;
    d.connect();
    CHECK(d.connecting_error().empty());
    wait_until_idle(d);
    CHECK(d.get_connected());
    CHECK(d.connecting_error().empty());
}

// Falsified by: async_connectable.h connecting_error() not comparing the failure's age with kConnectingErrorHold.
TEST_CASE("AsyncConnectable - a failed connect is raised for a limited time only (#3619)",
          "[async_connectable][unit]") {
    // A ConformU run read Connecting before it connected and got a failure from 50 minutes before, from another
    // run, so it never connected (fork rig 2026-12-13). The failure stands long enough for the client that sent the
    // Connect to poll it, then goes; LastConnectError keeps it.
    TestConnectable d;
    auto now = std::chrono::steady_clock::now();
    std::mutex now_mutex;
    d.set_connecting_error_clock_for_testing([&] {
        std::lock_guard<std::mutex> lock(now_mutex);
        return now;
    });
    const auto advance = [&](std::chrono::steady_clock::duration by) {
        std::lock_guard<std::mutex> lock(now_mutex);
        now += by;
    };
    const std::string reason = "site latitude and longitude must be set before connecting";

    d.fail_connect_.store(true);
    d.connect();
    wait_until_idle(d);
    REQUIRE_FALSE(d.get_connecting());
    CHECK(d.connecting_error() == reason);

    advance(TestConnectable::kConnectingErrorHold - 1s);
    CHECK(d.connecting_error() == reason);  // the client that sent the Connect still sees it
    CHECK(d.connecting_error() == reason);  // on every read inside the window, not just the first

    advance(1s);
    CHECK(d.connecting_error().empty());  // a later client is not turned away by it
    CHECK(d.last_connect_error() == reason);
    CHECK_FALSE(d.get_connected());

    // A new failed Connect stands for its own full window.
    d.connect();
    wait_until_idle(d);
    CHECK(d.connecting_error() == reason);
    advance(TestConnectable::kConnectingErrorHold - 1s);
    CHECK(d.connecting_error() == reason);
}

TEST_CASE("AsyncConnectable - a connect failure superseded by a disconnect is not reported",
          "[async_connectable][unit]") {
    TestConnectable d;
    d.op_delay_ = 200ms;
    d.fail_connect_.store(true);
    ConnectHoldGate gate;
    d.connect();
    REQUIRE(gate.wait_entered(2000ms));  // inside the connect, past its pending-disconnect gate
    REQUIRE(d.get_connecting());
    // The client has moved on: its newest request is the Disconnect, which
    // succeeds, so Connecting must not then raise the older connect's error.
    d.disconnect();
    gate.release();
    wait_until_idle(d);
    CHECK_FALSE(d.get_connected());
    CHECK(d.connecting_error().empty());
    CHECK(d.last_connect_error() == "site latitude and longitude must be set before connecting");
}

// Falsified by: async_connectable.h start_connection_task() not setting connect_cancel_ when it records a Disconnect
// against the connect in flight (a wrapper's pending TCP connect waits out its timeout)
TEST_CASE("AsyncConnectable - a Disconnect during a connect sets the connect cancel flag (#2712)",
          "[async_connectable][unit][issue2712]") {
    TestConnectable d;
    ConnectHoldGate gate;
    d.connect();
    REQUIRE(gate.wait_entered(2000ms));
    CHECK_FALSE(d.connect_cancel()->load());
    CHECK(d.connect_cancel_message("Test mount").empty());
    d.disconnect();
    CHECK(d.connect_cancel()->load());
    CHECK(d.connect_cancel_message("Test mount") == "Test mount connection cancelled by Disconnect");
    gate.release();
    wait_until_idle(d);
    CHECK_FALSE(d.get_connected());
    CHECK_FALSE(d.connect_cancel()->load());  // cleared once the task ends
}

// Falsified by: async_connectable.h record_disconnect_if_connect_in_flight() not setting connect_cancel_ (a
// synchronous Connected=false during a connect leaves the pending TCP connect running)
TEST_CASE("AsyncConnectable - a synchronous disconnect during a connect sets the connect cancel flag (#2712)",
          "[async_connectable][unit][issue2712]") {
    TestConnectable d;
    ConnectHoldGate gate;
    d.connect();
    REQUIRE(gate.wait_entered(2000ms));
    CHECK(d.record_disconnect_if_connect_in_flight(false));  // recorded: nothing to tear down yet
    CHECK(d.connect_cancel()->load());
    gate.release();
    wait_until_idle(d);
    CHECK_FALSE(d.get_connected());
}

// Issue #3922: Connected=false on a client's own thread is newer than the Connect queued behind the disconnect task.
TEST_CASE("AsyncConnectable - a synchronous disconnect during a disconnect cancels the queued connect",
          "[async_connectable][unit]") {
    TestConnectable d;
    d.connect();
    wait_until_idle(d);
    REQUIRE(d.get_connected());

    ConnectHoldGate gate;
    d.disconnect();
    REQUIRE(gate.wait_entered(2000ms));                            // the disconnect task is in its teardown
    d.connect();                                                   // queued behind it
    CHECK_FALSE(d.record_disconnect_if_connect_in_flight(false));  // the caller still runs its own teardown
    gate.release();

    wait_until_idle(d);
    CHECK_FALSE(d.get_connected());
    CHECK(d.connect_completions_.load() == 1);  // the queued connect never ran
}

// Issue #3922: the disconnect task passes the same gate itself; a Connect queued before it got there is newer.
TEST_CASE("AsyncConnectable - a disconnect task keeps the connect queued before its own gate",
          "[async_connectable][unit]") {
    TestConnectable d;
    d.connect();
    wait_until_idle(d);
    REQUIRE(d.get_connected());

    alpacacore::test::Latch not_started;
    d.set_connection_spawn_for_testing([&not_started](std::function<void()> body) {
        return std::thread([&not_started, body = std::move(body)] {
            not_started.block();
            body();
        });
    });
    d.disconnect();
    CHECK(not_started.wait_entered());
    d.connect();  // queued before the disconnect task calls set_connected(false)
    not_started.release();

    wait_until_idle(d);
    CHECK(d.get_connected());
    CHECK(d.disconnect_completions_.load() == 1);
    CHECK(d.connect_completions_.load() == 2);
}

// Falsified by: async_connectable.h start_connection_task() not clearing connect_cancel_ when a connect task starts
// (the next connect would be cancelled at once by the last one's Disconnect)
TEST_CASE("AsyncConnectable - the connect cancel flag is clear on the next connect (#2712)",
          "[async_connectable][unit][issue2712]") {
    TestConnectable d;
    {
        ConnectHoldGate gate;
        d.connect();
        REQUIRE(gate.wait_entered(2000ms));
        d.disconnect();
        REQUIRE(d.connect_cancel()->load());
        gate.release();
        wait_until_idle(d);
    }
    ConnectHoldGate gate;
    d.connect();
    REQUIRE(gate.wait_entered(2000ms));
    CHECK_FALSE(d.connect_cancel()->load());
    gate.release();
    wait_until_idle(d);
    CHECK(d.get_connected());
}

// Falsified by: async_connectable.h setting connect_cancel_ for a Disconnect that runs on its own (no connect in
// flight), or for one that arrives during a disconnect
TEST_CASE("AsyncConnectable - a Disconnect with no connect in flight never sets the connect cancel flag (#2712)",
          "[async_connectable][unit][issue2712]") {
    TestConnectable d;
    d.op_delay_ = 0ms;
    d.connect();
    wait_until_idle(d);
    REQUIRE(d.get_connected());
    d.op_delay_ = 50ms;
    ConnectHoldGate gate;
    d.disconnect();
    REQUIRE(gate.wait_entered(2000ms));  // the disconnect task is in its teardown
    CHECK_FALSE(d.connect_cancel()->load());
    d.disconnect();                                                // a second Disconnect during the disconnect
    CHECK_FALSE(d.record_disconnect_if_connect_in_flight(false));  // the sync gate: no connect in flight
    CHECK_FALSE(d.connect_cancel()->load());
    gate.release();
    wait_until_idle(d);
    CHECK_FALSE(d.get_connected());
    d.set_connected(false);  // and one with nothing in flight at all
    CHECK_FALSE(d.connect_cancel()->load());
}

// open-astro#2896
TEST_CASE("AsyncConnectable - a connect once shutdown has begun spawns nothing", "[async_connectable][unit]") {
    TestConnectable d;
    d.op_delay_ = 0ms;
    d.shutdown_connection();
    d.connect();
    CHECK_FALSE(d.get_connecting());
    wait_until_idle(d);
    CHECK(d.connect_completions_.load() == 0);
}

TEST_CASE("AsyncConnectable - a thread the OS refuses rolls the task back and rethrows", "[async_connectable][unit]") {
    TestConnectable d;
    d.op_delay_ = 0ms;
    d.set_connection_spawn_for_testing(
        [](std::function<void()>) -> std::thread { throw std::system_error(EAGAIN, std::generic_category()); });
    CHECK_THROWS_AS(d.connect(), std::system_error);
    CHECK_FALSE(d.get_connecting());  // Idle again, so the next request is not dropped
    d.set_connection_spawn_for_testing(nullptr);
    d.connect();
    wait_until_idle(d);
    CHECK(d.get_connected());
}

TEST_CASE("AsyncConnectable - a connect that throws a non-std exception is reported, not fatal",
          "[async_connectable][unit]") {
    TestConnectable d;
    d.op_delay_ = 0ms;
    d.throw_non_std_.store(true);
    d.connect();
    wait_until_idle(d);
    CHECK_FALSE(d.get_connecting());
    CHECK_FALSE(d.get_connected());
    CHECK(d.last_connect_error() == "the driver threw a non-std exception");
}

TEST_CASE("AsyncConnectable - a queued connect that throws a non-std exception is reported, not fatal",
          "[async_connectable][unit]") {
    TestConnectable d;
    d.op_delay_ = 0ms;
    d.connect();
    wait_until_idle(d);
    REQUIRE(d.get_connected());

    d.op_delay_ = 50ms;
    ConnectHoldGate gate;
    d.disconnect();
    REQUIRE(gate.wait_entered(2000ms));  // the disconnect is in flight
    d.connect();                         // queued; the task tail runs it
    d.throw_non_std_.store(true);
    gate.release();
    wait_until_idle(d);
    CHECK(d.tail_connects_.load() == 1);
    CHECK_FALSE(d.get_connected());
    CHECK(d.last_connect_error() == "the driver threw a non-std exception");
}

TEST_CASE("AsyncConnectable - a queued connect preserves the driver's error message", "[async_connectable][unit]") {
    TestConnectable d;
    d.op_delay_ = 0ms;
    d.connect();
    wait_until_idle(d);
    REQUIRE(d.get_connected());

    d.op_delay_ = 50ms;
    ConnectHoldGate gate;
    d.disconnect();
    REQUIRE(gate.wait_entered(2000ms));
    d.fail_connect_.store(true);
    d.connect();
    gate.release();
    wait_until_idle(d);

    CHECK(d.tail_connects_.load() == 1);
    CHECK_FALSE(d.get_connected());
    CHECK(d.last_connect_error() == "site latitude and longitude must be set before connecting");
}
