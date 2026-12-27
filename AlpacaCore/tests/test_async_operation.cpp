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

// Tests for util::AsyncOperation, the async operation slot (issue #717,
// decision record docs/decisions/0006-async-operation-ownership.md).
//
// Every case but the storm runs on a FakeTaskClock: time moves only through
// advance(), and every rendezvous with a body in ctx.wait_for() goes through
// wait_for_waiters(n, 2s). Every blocking step on the test thread has a
// real-time bound (a future waited for 2 s, or a yield loop with a 2 s
// deadline), so a defect fails the case instead of hanging the binary.
//
// "Blocked in a fake transaction" means a body waiting on a test-owned Gate
// that ignores the slot's cancel, the shape of a serial call blocked until its
// own timeout. The Harness opens every gate before it destroys the slot.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <new>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "driver_rig.h"
#include "fake_task_clock.h"

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::AlpacaException;
using alpacacore::logging::LogLevel;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::StressCallGuard;
using alpacacore::util::AsyncOperation;
using alpacacore::util::OperationContext;
using alpacacore::util::OperationGeneration;
using alpacacore::util::StopReason;
using namespace std::chrono_literals;

// Case 9: the slot owns a mutex and threads that capture `this` (rule 11).
static_assert(!std::is_copy_constructible_v<AsyncOperation> && !std::is_move_constructible_v<AsyncOperation>,
              "AsyncOperation must be neither copyable nor movable");
static_assert(!std::is_copy_assignable_v<AsyncOperation> && !std::is_move_assignable_v<AsyncOperation>,
              "AsyncOperation must be neither copy- nor move-assignable");

namespace {

constexpr auto kBound = 2s;

using alpacacore::test::wait_until;

// A test-owned gate: a body blocked in wait() ignores the slot's cancel.
class Gate {
public:
    void wait() {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this] { return open_; });
    }
    void open() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            open_ = true;
        }
        cv_.notify_all();
    }

private:
    std::mutex mutex_;
    std::condition_variable cv_;
    bool open_ = false;
};

// What a body saw, readable from the test thread.
struct Probe {
    std::atomic<bool> entered{false};
    std::atomic<bool> exited{false};
    std::atomic<int> wait_result{-1};  // -1 until the body's wait returned
    std::atomic<StopReason> reason{StopReason::None};
    std::atomic<int> stops{0};  // "sends a stop": only when the reason is Cancelled
    std::atomic<std::uint64_t> token{0};
};

using ProbePtr = std::shared_ptr<Probe>;
using GatePtr = std::shared_ptr<Gate>;
using Body = std::function<void(OperationContext&)>;

// Records the reason and sends a stop only when it is Cancelled, as a
// driver's stop tail must (CONTEXT.md, "Cancelled vs superseded").
void finish(const ProbePtr& p, OperationContext& ctx) {
    const auto reason = ctx.stop_reason();
    p->reason = reason;
    if (reason == StopReason::Cancelled) {
        p->stops.fetch_add(1);
    }
    p->exited = true;
}

// Blocked in a fake transaction until the gate opens, then finishes.
Body gated_body(const ProbePtr& p, const GatePtr& g) {
    return [p, g](OperationContext& ctx) {
        p->token = ctx.generation();
        p->entered = true;
        g->wait();
        finish(p, ctx);
    };
}

// Runs its callback when the thread that last touched it exits. A body's
// thread exits only after the slot has published that the body returned, so
// this is the one point a test can wait for that publication; `exited` is
// set inside the body, before it.
struct ThreadExitHook {
    std::function<void()> on_exit;
    ThreadExitHook() = default;
    ThreadExitHook(const ThreadExitHook&) = delete;
    ThreadExitHook& operator=(const ThreadExitHook&) = delete;
    ~ThreadExitHook() {
        if (on_exit) {
            on_exit();
        }
    }
};

// gated_body() that also sets `thread_ended` when its thread has exited.
Body gated_body_signalling_exit(const ProbePtr& p, const GatePtr& g, std::shared_ptr<std::atomic<bool>> thread_ended) {
    return [inner = gated_body(p, g), thread_ended](OperationContext& ctx) {
        thread_local ThreadExitHook hook;
        hook.on_exit = [thread_ended] { thread_ended->store(true); };
        inner(ctx);
    };
}

// One wait of `d` on the slot's clock, then finishes.
Body waiting_body(const ProbePtr& p, std::chrono::nanoseconds d) {
    return [p, d](OperationContext& ctx) {
        p->token = ctx.generation();
        p->entered = true;
        p->wait_result = ctx.wait_for(d) ? 1 : 0;
        finish(p, ctx);
    };
}

// A stop-completion body: polls every 50 ms until stopped, then finishes.
Body polling_body(const ProbePtr& p) {
    return [p](OperationContext& ctx) {
        p->token = ctx.generation();
        p->entered = true;
        while (ctx.wait_for(50ms)) {
        }
        finish(p, ctx);
    };
}

// One fake clock, one generation and one slot on them. The destructor opens
// every gate, releases any wait on the clock, joins every helper thread and
// only then destroys the slot, so a failed case still tears down.
struct Harness {
    FakeTaskClock clock;
    OperationGeneration generation;
    std::unique_ptr<AsyncOperation> op;
    std::vector<GatePtr> gates;
    std::vector<std::thread> helpers;
    // Helpers whose function has returned; each helper counts itself last.
    std::shared_ptr<std::atomic<std::size_t>> helpers_done = std::make_shared<std::atomic<std::size_t>>(0);

    Harness() : op(std::make_unique<AsyncOperation>("test-slot", generation, clock)) {}
    Harness(const Harness&) = delete;
    Harness& operator=(const Harness&) = delete;
    ~Harness() {
        for (auto& g : gates) {
            g->open();
        }
        // A start() refused at the bound throws; nothing else waits this long.
        clock.advance(AsyncOperation::kStaleReapTimeout + 1h);
        // The helper joins are bounded: a helper still running after kBound
        // (a slot that no longer returns from start() or from its joins)
        // aborts the binary with a message instead of hanging it. A
        // destructor cannot fail a Catch2 case, and detaching a helper that
        // references this Harness would be a use-after-free.
        if (!wait_until([&] { return helpers_done->load() == helpers.size(); }, kBound)) {
            std::fprintf(stderr, "test_async_operation: %zu of %zu helper threads still running after %lld ms\n",
                         helpers.size() - helpers_done->load(), helpers.size(),
                         static_cast<long long>(std::chrono::milliseconds(kBound).count()));
            std::abort();
        }
        for (auto& t : helpers) {
            t.join();
        }
        // AsyncOperation's own destructor joins with no bound (rule 8); every
        // gate is open and every clock wait released, so it returns.
        op.reset();
    }

    GatePtr gate() {
        gates.push_back(std::make_shared<Gate>());
        return gates.back();
    }

    // Runs fn on a helper thread; the result arrives through the future.
    template <typename Fn>
    auto on_helper(Fn fn) -> std::future<decltype(fn())> {
        std::packaged_task<decltype(fn())()> task(std::move(fn));
        auto future = task.get_future();
        helpers.emplace_back([task = std::move(task), done = helpers_done]() mutable {
            task();
            done->fetch_add(1);
        });
        return future;
    }

    // start() on a helper thread; true when it returned within the bound.
    bool start_within(Body body) {
        auto f = on_helper([this, body = std::move(body)]() mutable { return op->start(std::move(body)); });
        if (f.wait_for(kBound) != std::future_status::ready) {
            return false;
        }
        f.get();
        return true;
    }
};

// Installs a capturing log sink and restores the previous one when it goes out
// of scope, also when a REQUIRE fails.
class LogCapture {
public:
    struct Record {
        LogLevel level;
        std::string component;
        std::string message;
    };

    LogCapture() : previous_(alpacacore::logging::get_log_sink()) {
        alpacacore::logging::set_log_sink([this](LogLevel level, std::string_view component, std::string_view message) {
            std::lock_guard<std::mutex> lock(mutex_);
            records_.push_back({level, std::string(component), std::string(message)});
        });
    }
    LogCapture(const LogCapture&) = delete;
    LogCapture& operator=(const LogCapture&) = delete;
    ~LogCapture() { alpacacore::logging::set_log_sink(previous_); }

    std::vector<Record> records() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return records_;
    }

private:
    alpacacore::logging::LogSink previous_;
    mutable std::mutex mutex_;
    std::vector<Record> records_;
};

ProbePtr probe() { return std::make_shared<Probe>(); }

}  // namespace

TEST_CASE("AsyncOperation - waiting for return does not cancel the body", "[util][async_operation][unit][3621]") {
    Harness h;
    auto p = probe();
    auto gate = h.gate();
    CHECK(h.op->wait_for_return(0ms));
    REQUIRE(h.start_within(gated_body(p, gate)));
    auto result = h.on_helper([&] { return h.op->wait_for_return(100ms); });
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    h.clock.advance(100ms);
    REQUIRE(result.wait_for(kBound) == std::future_status::ready);
    CHECK_FALSE(result.get());
    CHECK(h.op->running());
    gate->open();
    REQUIRE(wait_until([&] { return !h.op->running(); }, kBound));
    CHECK(h.op->wait_for_return(0ms));
    CHECK(p->reason.load() == StopReason::None);
}

// wake() ends a wait_for_wake() early, is kept for the next one while the body works, and never outranks a stop.
TEST_CASE("AsyncOperation - wake ends one wait_for_wake and no other wait", "[util][async_operation][unit][3917]") {
    Harness h;
    h.op->wake();  // no body: nothing to wake, and nothing kept for the next one
    auto waits = std::make_shared<std::atomic<int>>(0);
    auto last = std::make_shared<std::atomic<bool>>(true);
    auto gate = h.gate();
    REQUIRE(h.start_within([waits, last, gate](OperationContext& ctx) {
        *last = ctx.wait_for_wake(100ms);
        ++*waits;
        gate->wait();
        while (*last) {
            *last = ctx.wait_for_wake(100ms);
            ++*waits;
            if (!ctx.wait_for(10ms)) break;
        }
    }));
    REQUIRE(h.clock.wait_for_wait_count(1, kBound));
    CHECK(waits->load() == 0);
    h.op->wake();  // while it waits
    REQUIRE(wait_until([&] { return waits->load() == 1; }));
    CHECK(last->load());
    h.op->wake();  // while it works, twice: one wait ends at once
    h.op->wake();
    gate->open();
    REQUIRE(h.clock.wait_for_wait_count(2, kBound));  // the plain wait_for(10ms)
    CHECK(waits->load() == 2);
    h.op->wake();  // does not end the plain wait, and is kept
    CHECK(h.clock.waiter_count() == 1);
    h.clock.advance(10ms);
    REQUIRE(h.clock.wait_for_wait_count(3, kBound));
    CHECK(waits->load() == 3);
    h.clock.advance(10ms);
    REQUIRE(h.clock.wait_for_wait_count(4, kBound));  // a wait_for_wake() with no wake left
    h.clock.advance(100ms);                           // its full time
    REQUIRE(h.clock.wait_for_wait_count(5, kBound));
    CHECK(waits->load() == 4);
    CHECK(last->load());
    h.clock.advance(10ms);
    REQUIRE(h.clock.wait_for_wait_count(6, kBound));
    h.op->cancel();
    REQUIRE(wait_until([&] { return !h.op->running(); }));
    CHECK(waits->load() == 5);
    CHECK_FALSE(last->load());
}

// Case 1: the three task_wait_for bodies' contract, through the slot.
TEST_CASE("AsyncOperation - wait contract", "[util][async_operation][unit]") {
    Harness h;
    auto p = probe();

    SECTION("true after the full time passes") {
        REQUIRE(h.start_within(waiting_body(p, 100ms)));
        REQUIRE(h.clock.wait_for_waiters(1, kBound));
        h.clock.advance(99ms);
        CHECK(h.clock.waiter_count() == 1);  // not due, not woken
        h.clock.advance(1ms);
        REQUIRE(wait_until([&] { return p->exited.load(); }));
        CHECK(p->wait_result == 1);
        CHECK(p->reason.load() == StopReason::None);
    }

    SECTION("false at once, with virtual time unchanged, on a cancel mid-wait") {
        REQUIRE(h.start_within(waiting_body(p, 100ms)));
        REQUIRE(h.clock.wait_for_waiters(1, kBound));
        const auto before = h.clock.now();
        h.op->cancel();
        REQUIRE(wait_until([&] { return p->exited.load(); }));
        CHECK(p->wait_result == 0);
        CHECK(h.clock.now() == before);
        CHECK(p->reason.load() == StopReason::Cancelled);
    }

    SECTION("false when cancelled and advanced past the deadline (cancel wins)") {
        REQUIRE(h.start_within(waiting_body(p, 100ms)));
        REQUIRE(h.clock.wait_for_waiters(1, kBound));
        h.op->cancel();
        h.clock.advance(200ms);
        REQUIRE(wait_until([&] { return p->exited.load(); }));
        CHECK(p->wait_result == 0);
    }

    SECTION("false without registering a waiter when cancelled before the call") {
        auto g = h.gate();
        auto registered = std::make_shared<std::atomic<std::size_t>>(99);
        REQUIRE(h.start_within([p, g, registered, &h](OperationContext& ctx) {
            p->entered = true;
            g->wait();
            // Never advanced: a wait that registered would block forever.
            p->wait_result = ctx.wait_for(100ms) ? 1 : 0;
            *registered = h.clock.waiter_count();
            p->exited = true;
        }));
        REQUIRE(wait_until([&] { return p->entered.load(); }));
        h.op->cancel();
        g->open();
        REQUIRE(wait_until([&] { return p->exited.load(); }));
        CHECK(p->wait_result == 0);
        CHECK(registered->load() == 0);
    }
}

// Case 2: start() does not wait for the body it replaces (rule 2).
TEST_CASE("AsyncOperation - start returns while the old body is blocked", "[util][async_operation][unit]") {
    Harness h;
    auto a = probe();
    auto ga = h.gate();
    auto a_thread_ended = std::make_shared<std::atomic<bool>>(false);
    REQUIRE(h.start_within(gated_body_signalling_exit(a, ga, a_thread_ended)));
    REQUIRE(wait_until([&] { return a->entered.load(); }));

    auto b = probe();
    REQUIRE(h.start_within(waiting_body(b, 1h)));  // A's gate is still closed
    CHECK_FALSE(a->exited);
    CHECK(h.op->stale_count() == 1);

    ga->open();
    // Wait for A's thread to exit, not only for `exited`: the next start()
    // joins A only once the slot has published that A returned.
    REQUIRE(wait_until([&] { return a_thread_ended->load(); }));
    CHECK(a->exited);
    CHECK(a->reason.load() == StopReason::Superseded);
    CHECK(a->stops == 0);
    CHECK(h.op->stale_count() == 1);  // returned, not joined yet

    SECTION("the next start() joins it") {
        auto c = probe();
        REQUIRE(h.start_within(waiting_body(c, 1h)));
        CHECK(h.op->stale_count() == 1);  // A joined; B is the one stale body now
    }

    SECTION("cancel_all_and_join() joins it") {
        h.op->cancel_all_and_join();
        CHECK(h.op->stale_count() == 0);
    }
}

// Case 3: at most kMaxStaleBodies replaced bodies still running (rule 3).
TEST_CASE("AsyncOperation - stale bound", "[util][async_operation][unit]") {
    STATIC_REQUIRE(AsyncOperation::kMaxStaleBodies == 3);
    STATIC_REQUIRE(AsyncOperation::kStaleReapTimeout == 2000ms);

    Harness h;
    std::vector<ProbePtr> p;
    std::vector<GatePtr> g;
    for (int i = 0; i < 5; ++i) {
        p.push_back(probe());
        g.push_back(h.gate());
    }
    for (int i = 0; i < 4; ++i) {
        REQUIRE(h.start_within(gated_body(p[i], g[i])));
        REQUIRE(wait_until([&] { return p[i]->entered.load(); }));
    }
    CHECK(h.op->stale_count() == 3);
    const auto generation_before = h.generation.current();
    const auto failure_before = h.op->last_failure();

    // The refusal is caught on the helper thread and returned by value: an
    // exception carried through the future's exception_ptr is released on the
    // helper thread while the test thread reads it, which ThreadSanitizer
    // reports against the uninstrumented libstdc++ reference count.
    struct Outcome {
        std::uint64_t token = 0;
        int error_code = 0;
        std::string message;
    };
    auto fifth = h.on_helper([&h, body = gated_body(p[4], g[4])]() mutable {
        Outcome out;
        try {
            out.token = h.op->start(std::move(body));
        } catch (const AlpacaException& e) {
            out.error_code = e.error_code();
            out.message = e.what();
        }
        return out;
    });
    CHECK(h.clock.wait_for_waiters(1, kBound));  // the fifth start() waits on the clock
    CHECK(h.op->stale_count() == 3);
    CHECK(fifth.wait_for(0s) == std::future_status::timeout);
    CHECK_FALSE(p[4]->entered);

    SECTION("the oldest returns in time: start() joins it and continues") {
        g[0]->open();
        REQUIRE(fifth.wait_for(kBound) == std::future_status::ready);
        const auto out = fifth.get();
        CHECK(out.error_code == 0);
        CHECK(out.token == generation_before + 1);
        CHECK(p[0]->exited);
        CHECK(h.op->stale_count() == 3);
        REQUIRE(wait_until([&] { return p[4]->entered.load(); }));
    }

    SECTION("the bound expires: start() refuses and changes nothing") {
        h.clock.advance(AsyncOperation::kStaleReapTimeout);
        REQUIRE(fifth.wait_for(kBound) == std::future_status::ready);
        const auto out = fifth.get();
        CHECK(out.error_code == AlpacaError::InvalidOperation);
        CHECK(out.message == "test-slot: the previous operations are still finishing; try again");
        CHECK(h.generation.current() == generation_before);
        CHECK(h.op->stale_count() == 3);
        CHECK(h.op->running());
        CHECK(h.op->last_failure() == failure_before);  // not cleared (case 6)
        CHECK_FALSE(p[4]->entered);

        // The current body was not superseded.
        g[3]->open();
        REQUIRE(wait_until([&] { return p[3]->exited.load(); }));
        CHECK(p[3]->reason.load() == StopReason::None);
    }
}

// Pilot re-check 3 (decision 0006): a refused thread (EAGAIN) reaches the
// caller as an AlpacaException, not a std::system_error, and changes nothing.
TEST_CASE("AsyncOperation - a refused thread is an AlpacaException and changes nothing",
          "[util][async_operation][unit]") {
    Harness h;
    auto first = probe();
    auto gate = h.gate();
    REQUIRE(h.start_within(gated_body(first, gate)));
    REQUIRE(wait_until([&] { return first->entered.load(); }));
    const auto generation_before = h.generation.current();
    const auto failure_before = h.op->last_failure();

    // An allocation failure on the start path is refused the same way (#2084).
    SECTION("EAGAIN") {
        h.op->set_spawn_for_testing([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    }
    SECTION("bad_alloc") {
        h.op->set_spawn_for_testing([](std::function<void()>) -> std::thread { throw std::bad_alloc(); });
    }
    int code = 0;
    std::string message;
    try {
        h.op->start([](OperationContext&) {});
    } catch (const AlpacaException& e) {
        code = e.error_code();
        message = e.what();
    }
    CHECK(code == AlpacaError::DriverException);
    CHECK(message.find("test-slot: could not start a background thread") == 0);
    CHECK(h.generation.current() == generation_before);
    CHECK(h.op->stale_count() == 0);
    CHECK(h.op->running());
    CHECK(h.op->last_failure() == failure_before);

    // The body that was current is still current, not superseded.
    gate->open();
    REQUIRE(wait_until([&] { return first->exited.load(); }));
    CHECK(first->reason.load() == StopReason::None);
}

// Case 4: a stop body on one slot sees Superseded when a slew on another slot,
// or a direct bump(), takes the shared generation (rules 4, 5, 6).
TEST_CASE("AsyncOperation - shared generation: a stop body sees superseded", "[util][async_operation][unit]") {
    Harness h;  // h.op is the stop slot S
    AsyncOperation slew("slew-slot", h.generation, h.clock);
    auto s = probe();

    const auto token = h.op->start(polling_body(s));
    CHECK(token == h.generation.current());
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    CHECK(s->token == token);

    SECTION("W.start() bumps the generation") {
        auto w = probe();
        const auto slew_token = slew.start(waiting_body(w, 1h));
        CHECK(slew_token == token + 1);
        REQUIRE(wait_until([&] { return w->entered.load(); }));
    }

    SECTION("a direct bump()") { CHECK(h.generation.bump() == token + 1); }

    // No "S is still waiting" check here: the slot does not notify S on a
    // bump elsewhere (rule 6), but a condition variable may wake spuriously
    // (seen under ThreadSanitizer), and S then correctly sees the new
    // generation and ends early. Either way it ends Superseded.

    h.clock.advance(50ms);
    REQUIRE(wait_until([&] { return s->exited.load(); }));
    CHECK(s->reason.load() == StopReason::Superseded);
    CHECK(s->stops == 0);
}

// Case 5: Superseded takes precedence over Cancelled (rule 5).
TEST_CASE("AsyncOperation - replaced sees superseded, aborted sees cancelled", "[util][async_operation][unit]") {
    Harness h;
    auto p = probe();

    SECTION("replaced by start() on its own slot: Superseded, no stop") {
        REQUIRE(h.start_within(polling_body(p)));
        REQUIRE(h.clock.wait_for_waiters(1, kBound));
        REQUIRE(h.start_within(waiting_body(probe(), 1h)));
        REQUIRE(wait_until([&] { return p->exited.load(); }));  // woken at once
        CHECK(p->reason.load() == StopReason::Superseded);
        CHECK(p->stops == 0);
    }

    SECTION("stopped by cancel(): Cancelled, one stop") {
        REQUIRE(h.start_within(polling_body(p)));
        REQUIRE(h.clock.wait_for_waiters(1, kBound));
        h.op->cancel();
        REQUIRE(wait_until([&] { return p->exited.load(); }));
        CHECK(p->reason.load() == StopReason::Cancelled);
        CHECK(p->stops == 1);
    }

    SECTION("cancelled, then replaced before it looks: Superseded, no stop") {
        auto g = h.gate();
        REQUIRE(h.start_within(gated_body(p, g)));
        REQUIRE(wait_until([&] { return p->entered.load(); }));
        h.op->cancel();
        REQUIRE(h.start_within(waiting_body(probe(), 1h)));
        g->open();
        REQUIRE(wait_until([&] { return p->exited.load(); }));
        CHECK(p->reason.load() == StopReason::Superseded);
        CHECK(p->stops == 0);
    }

    SECTION("superseded by the shared generation, then reached by cancel_all_and_join(): Superseded, no stop") {
        AsyncOperation slew("slew-slot", h.generation, h.clock);
        auto g = h.gate();
        REQUIRE(h.start_within(gated_body(p, g)));
        REQUIRE(wait_until([&] { return p->entered.load(); }));
        slew.start(waiting_body(probe(), 1h));
        auto joined = h.on_helper([&h] { h.op->cancel_all_and_join(); });
        // cancel_all_and_join() has marked and taken the body once the slot
        // reports nothing running; it is now blocked joining the gated body.
        REQUIRE(wait_until([&] { return !h.op->running(); }));
        CHECK(joined.wait_for(0s) == std::future_status::timeout);
        g->open();
        REQUIRE(joined.wait_for(kBound) == std::future_status::ready);
        CHECK(p->exited);
        CHECK(p->reason.load() == StopReason::Superseded);
        CHECK(p->stops == 0);
    }

    SECTION("replaced on its own slot, then reached by cancel_all_and_join(): Superseded, no stop") {
        auto g = h.gate();
        REQUIRE(h.start_within(gated_body(p, g)));
        REQUIRE(wait_until([&] { return p->entered.load(); }));
        REQUIRE(h.start_within(waiting_body(probe(), 1h)));
        auto joined = h.on_helper([&h] { h.op->cancel_all_and_join(); });
        REQUIRE(wait_until([&] { return h.op->stale_count() == 0; }));
        g->open();
        REQUIRE(joined.wait_for(kBound) == std::future_status::ready);
        CHECK(p->reason.load() == StopReason::Superseded);
        CHECK(p->stops == 0);
    }
}

// Issue #4057: a body that lost its claim ends itself. The slot may hold a newer body by then, which must run on.
TEST_CASE("AsyncOperation - cancel_own ends the calling body and never the one that replaced it",
          "[util][async_operation][unit][issue4057]") {
    Harness h;
    auto older = probe();
    auto gate = h.gate();
    REQUIRE(h.start_within([older, gate, &h](OperationContext& ctx) {
        older->entered = true;
        gate->wait();
        h.op->cancel_own(ctx);
        older->wait_result = ctx.wait_for(1h) ? 1 : 0;
        older->reason = ctx.stop_reason();
        older->exited = true;
    }));
    REQUIRE(wait_until([&] { return older->entered.load(); }));

    SECTION("the current body ends at its next wait") {
        gate->open();
        REQUIRE(wait_until([&] { return older->exited.load(); }));
        CHECK(older->wait_result == 0);
        CHECK(older->reason.load() == StopReason::Cancelled);
    }

    SECTION("a replaced body leaves the newer one running") {
        auto newer = probe();
        REQUIRE(h.start_within(waiting_body(newer, 100ms)));
        REQUIRE(h.clock.wait_for_waiters(1, kBound));
        gate->open();
        REQUIRE(wait_until([&] { return older->exited.load(); }));
        CHECK(older->reason.load() == StopReason::Superseded);
        h.clock.advance(100ms);
        REQUIRE(wait_until([&] { return newer->exited.load(); }));
        CHECK(newer->wait_result == 1);  // its full time passed: nothing cancelled it
        CHECK(newer->reason.load() == StopReason::None);
    }
}

// #2586: live() is running() minus a body told to stop. A cancelled or
// superseded body still winding down is running() but not live(), so a driver
// can tell a live operation from one that only has to return.
TEST_CASE("AsyncOperation - live() is false for a stopped body that has not returned yet",
          "[util][async_operation][unit]") {
    Harness h;
    auto p = probe();
    auto g = h.gate();
    CHECK_FALSE(h.op->live());
    REQUIRE(h.start_within(gated_body(p, g)));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    CHECK(h.op->live());

    SECTION("cancelled") { h.op->cancel(); }
    SECTION("superseded by the shared generation") { h.generation.bump(); }
    CHECK(h.op->running());
    CHECK_FALSE(h.op->live());
    g->open();
    REQUIRE(wait_until([&] { return !h.op->running(); }));
    CHECK_FALSE(h.op->live());
}

// Case 6: a throw never reaches std::terminate; the current body's is kept
// (rule 9).
TEST_CASE("AsyncOperation - failure retention", "[util][async_operation][unit]") {
    Harness h;
    CHECK_FALSE(h.op->last_failure().has_value());

    SECTION("std::exception from the current body") {
        REQUIRE(h.start_within([](OperationContext&) { throw std::runtime_error("boom"); }));
        REQUIRE(wait_until([&] { return !h.op->running(); }));
        CHECK(h.op->last_failure() == std::optional<std::string>("boom"));
        h.op->cancel();
        CHECK(h.op->last_failure() == std::optional<std::string>("boom"));

        auto next = probe();
        h.op->start(waiting_body(next, 1h));
        CHECK_FALSE(h.op->last_failure().has_value());  // cleared as soon as start() returns
    }

    SECTION("a non-std::exception value") {
        REQUIRE(h.start_within([](OperationContext&) { throw 42; }));
        REQUIRE(wait_until([&] { return !h.op->running(); }));
        CHECK(h.op->last_failure() == std::optional<std::string>("unknown exception"));
    }

    SECTION("a stale body's throw is not kept") {
        auto g = h.gate();
        auto stale = probe();
        REQUIRE(h.start_within([g, stale](OperationContext&) {
            stale->entered = true;
            g->wait();
            stale->exited = true;
            throw std::runtime_error("stale");
        }));
        REQUIRE(wait_until([&] { return stale->entered.load(); }));
        REQUIRE(h.start_within([](OperationContext&) { throw std::runtime_error("current"); }));
        REQUIRE(wait_until([&] { return !h.op->running(); }));
        CHECK(h.op->last_failure() == std::optional<std::string>("current"));
        g->open();
        h.op->cancel_all_and_join();  // the stale body has returned after this
        CHECK(stale->exited);
        CHECK(h.op->last_failure() == std::optional<std::string>("current"));
    }

    SECTION("a body taken by cancel_all_and_join() does not overwrite a later start()") {
        auto g = h.gate();
        auto taken = probe();
        REQUIRE(h.start_within([g, taken](OperationContext&) {
            taken->entered = true;
            g->wait();
            taken->exited = true;
            throw std::runtime_error("taken");
        }));
        REQUIRE(wait_until([&] { return taken->entered.load(); }));
        auto joined = h.on_helper([&h] { h.op->cancel_all_and_join(); });
        // cancel_all_and_join() has taken the body once nothing is running;
        // it is now blocked joining it. A start() now is refused (#1713), so
        // the next start() can only come after the taken body has thrown.
        REQUIRE(wait_until([&] { return !h.op->running(); }));
        g->open();
        REQUIRE(joined.wait_for(kBound) == std::future_status::ready);
        CHECK(taken->exited);
        CHECK(h.op->last_failure() == std::optional<std::string>("taken"));
        auto next = probe();
        REQUIRE(h.start_within(waiting_body(next, 1h)));
        CHECK_FALSE(h.op->last_failure().has_value());  // the next start()'s outcome, not the taken body's throw
    }

    SECTION("a body taken by cancel_all_and_join() with no later start() keeps its failure") {
        auto g = h.gate();
        REQUIRE(h.start_within([g](OperationContext&) {
            g->wait();
            throw std::runtime_error("disconnect");
        }));
        auto joined = h.on_helper([&h] { h.op->cancel_all_and_join(); });
        REQUIRE(wait_until([&] { return !h.op->running(); }));
        g->open();
        REQUIRE(joined.wait_for(kBound) == std::future_status::ready);
        CHECK(h.op->last_failure() == std::optional<std::string>("disconnect"));
        h.op->clear_failure();
        CHECK_FALSE(h.op->last_failure().has_value());
    }
}

// Rule 9: a superseded body's throw is logged at WARN, once, and not kept.
TEST_CASE("AsyncOperation - a superseded body's throw is logged", "[util][async_operation][unit]") {
    LogCapture capture;  // declared first: destroyed last, after the Harness joins every thread
    Harness h;
    auto g = h.gate();
    auto stale = probe();
    REQUIRE(h.start_within([g, stale](OperationContext& ctx) {
        stale->entered = true;
        g->wait();
        stale->reason = ctx.stop_reason();
        throw std::runtime_error("late boom");
    }));
    REQUIRE(wait_until([&] { return stale->entered.load(); }));
    auto next = probe();
    REQUIRE(h.start_within(waiting_body(next, 1h)));
    g->open();
    h.op->cancel_all_and_join();  // joins the superseded body after it has logged

    CHECK(stale->reason.load() == StopReason::Superseded);
    CHECK_FALSE(h.op->last_failure().has_value());
    std::size_t warns = 0;
    for (const auto& r : capture.records()) {
        if (r.message.find("stale operation failed: ") == std::string::npos) {
            continue;
        }
        ++warns;
        CHECK(r.level == LogLevel::Warn);
        CHECK(r.component == "test-slot");
        CHECK(r.message == "stale operation failed: late boom");
    }
    CHECK(warns == 1);
}

// Case 7: the destructor and cancel_all_and_join() wake and join every body
// with no time bound (rule 8).
TEST_CASE("AsyncOperation - destructor joins every body", "[util][async_operation][unit]") {
    Harness h;
    auto s1 = probe();
    auto s2 = probe();
    auto cur = probe();
    auto g1 = h.gate();
    auto g2 = h.gate();
    REQUIRE(h.start_within(gated_body(s1, g1)));
    REQUIRE(wait_until([&] { return s1->entered.load(); }));
    REQUIRE(h.start_within(gated_body(s2, g2)));
    REQUIRE(wait_until([&] { return s2->entered.load(); }));
    REQUIRE(h.start_within(waiting_body(cur, 1h)));
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    CHECK(h.op->stale_count() == 2);

    std::future<void> done;
    SECTION("destructor") {
        done = h.on_helper([op = std::move(h.op)]() mutable { op.reset(); });
    }
    SECTION("cancel_all_and_join()") {
        done = h.on_helper([&h] { h.op->cancel_all_and_join(); });
    }

    REQUIRE(wait_until([&] { return cur->exited.load(); }));  // the current body was woken
    CHECK(cur->reason.load() == StopReason::Cancelled);
    CHECK(cur->wait_result == 0);
    CHECK(done.wait_for(100ms) == std::future_status::timeout);  // still joining the gated bodies
    CHECK_FALSE(s1->exited);
    CHECK_FALSE(s2->exited);

    g1->open();
    g2->open();
    REQUIRE(done.wait_for(kBound) == std::future_status::ready);
    CHECK(s1->exited);
    CHECK(s2->exited);
    CHECK(s1->reason.load() == StopReason::Superseded);
    CHECK(s2->reason.load() == StopReason::Superseded);

    if (h.op) {  // the cancel_all_and_join() section: the slot is empty and usable
        CHECK(h.op->stale_count() == 0);
        CHECK_FALSE(h.op->running());
        auto again = probe();
        REQUIRE(h.start_within(waiting_body(again, 10ms)));
        REQUIRE(wait_until([&] { return again->entered.load(); }));
        REQUIRE(h.clock.wait_for_waiters(1, kBound));
        h.clock.advance(10ms);
        REQUIRE(wait_until([&] { return again->exited.load(); }));
        CHECK(again->wait_result == 1);
    }
}

// Issue #1713: cancel_all_and_join() takes the bodies out under the slot mutex
// and joins them outside it. A start() in that gap is refused, so no body is
// installed behind the join, and the slot is empty when the call returns.
TEST_CASE("AsyncOperation - a start() while cancel_all_and_join() joins is refused", "[util][async_operation][unit]") {
    Harness h;
    auto first = probe();
    auto first_cancelled = std::make_shared<std::atomic<bool>>(false);
    auto gate = h.gate();
    // Sees the cancel at once (the drain sets it under the same lock as it
    // takes the body), then stays blocked in a fake transaction.
    REQUIRE(h.start_within([first, first_cancelled, gate](OperationContext& ctx) {
        first->entered = true;
        first->wait_result = ctx.wait_for(1h) ? 1 : 0;
        first_cancelled->store(true);
        gate->wait();
        finish(first, ctx);
    }));
    REQUIRE(h.clock.wait_for_waiters(1, kBound));

    auto drain = h.on_helper([&h] { h.op->cancel_all_and_join(); });
    REQUIRE(wait_until([&] { return first_cancelled->load(); }));  // taken out, now being joined
    CHECK(drain.wait_for(0s) == std::future_status::timeout);

    const auto generation_before = h.generation.current();
    auto late = probe();
    int code = 0;
    std::string message;
    try {
        h.op->start(waiting_body(late, 1h));
    } catch (const AlpacaException& e) {
        code = e.error_code();
        message = e.what();
    }
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK(message == "test-slot: the operations are being stopped; try again");
    CHECK(h.generation.current() == generation_before);
    CHECK_FALSE(h.op->running());

    gate->open();
    REQUIRE(drain.wait_for(kBound) == std::future_status::ready);
    CHECK(first->wait_result == 0);
    CHECK(first->reason.load() == StopReason::Cancelled);
    // The slot is empty once the call returns: nothing outlives the join.
    CHECK_FALSE(h.op->running());
    CHECK(h.op->stale_count() == 0);
    CHECK_FALSE(late->entered);

    // A later start() works (a driver reconnects).
    auto again = probe();
    REQUIRE(h.start_within(waiting_body(again, 10ms)));
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    h.clock.advance(10ms);
    REQUIRE(wait_until([&] { return again->exited.load(); }));
    CHECK(again->wait_result == 1);
}

// Issue #1713: a start() already waiting at the stale bound (rule 3) is woken
// by cancel_all_and_join() emptying the lists. It is refused too, not handed
// the room the drain made.
TEST_CASE("AsyncOperation - a start() waiting at the stale bound is refused by cancel_all_and_join()",
          "[util][async_operation][unit]") {
    Harness h;
    std::vector<ProbePtr> p;
    std::vector<GatePtr> g;
    for (int i = 0; i < 5; ++i) {
        p.push_back(probe());
        g.push_back(h.gate());
    }
    for (int i = 0; i < 4; ++i) {
        REQUIRE(h.start_within(gated_body(p[i], g[i])));
        REQUIRE(wait_until([&] { return p[i]->entered.load(); }));
    }
    REQUIRE(h.op->stale_count() == 3);

    // Caught on the helper thread and returned by value (see "stale bound").
    struct Outcome {
        std::uint64_t token = 0;
        int error_code = 0;
    };
    auto fifth = h.on_helper([&h, body = gated_body(p[4], g[4])]() mutable {
        Outcome out;
        try {
            out.token = h.op->start(std::move(body));
        } catch (const AlpacaException& e) {
            out.error_code = e.error_code();
        }
        return out;
    });
    REQUIRE(h.clock.wait_for_waiters(1, kBound));  // the fifth start() waits on the clock

    // The drain takes all four bodies and joins them; their gates stay closed.
    auto drain = h.on_helper([&h] { h.op->cancel_all_and_join(); });
    REQUIRE(fifth.wait_for(kBound) == std::future_status::ready);
    const auto out = fifth.get();
    CHECK(out.error_code == AlpacaError::InvalidOperation);
    CHECK(out.token == 0);
    CHECK_FALSE(h.op->running());
    CHECK(drain.wait_for(0s) == std::future_status::timeout);  // still joining

    for (int i = 0; i < 4; ++i) {
        g[i]->open();
    }
    REQUIRE(drain.wait_for(kBound) == std::future_status::ready);
    CHECK_FALSE(h.op->running());
    CHECK(h.op->stale_count() == 0);
    CHECK_FALSE(p[4]->entered);
}

TEST_CASE("AsyncOperation - a body on a tracking fake clock counts as woken until its first wait",
          "[util][async_operation][unit]") {
    using namespace std::chrono_literals;
    FakeTaskClock clock;
    clock.set_track_task_starts(true);
    OperationGeneration generation;
    AsyncOperation op("test", generation, clock);
    std::promise<void> release;
    auto released = release.get_future().share();
    // A body that is busy (real time) before its first wait, as a stop check on its first exchanges.
    op.start([released](OperationContext& ctx) {
        released.wait();
        (void)ctx.wait_for(1s);
    });
    REQUIRE_FALSE(clock.wait_for_woken_settled(50ms));
    release.set_value();
    REQUIRE(clock.wait_for_woken_settled(20s));
    REQUIRE(clock.waiter_count() == 1);
    clock.advance(1s);
    REQUIRE(clock.wait_for_woken_settled(20s));

    // A body that returns without a wait is settled once it returns.
    std::promise<void> release_quick;
    auto quick = release_quick.get_future().share();
    op.start([quick](OperationContext&) { quick.wait(); });
    REQUIRE_FALSE(clock.wait_for_woken_settled(50ms));
    release_quick.set_value();
    REQUIRE(clock.wait_for_woken_settled(20s));
    op.cancel_all_and_join();
}

// #3909: a wait that another thread ends, as the release of a state poll held off the line.
TEST_CASE("FakeTaskClock - a tracked body counts as woken when another thread ends its wait",
          "[util][async_operation][unit]") {
    using namespace std::chrono_literals;
    FakeTaskClock clock;
    clock.set_track_task_starts(true);
    OperationGeneration generation;
    AsyncOperation op("test", generation, clock);
    std::mutex mutex;
    std::condition_variable cv;
    bool held = true;
    std::promise<void> left_wait, finish;
    auto finished = finish.get_future().share();
    op.start([&, finished](OperationContext&) {
        {
            std::unique_lock<std::mutex> lock(mutex);
            (void)clock.wait_for(lock, cv, 10s, [&held] { return !held; });
        }
        left_wait.set_value();
        finished.wait();  // the exchange (real time)
    });
    const bool parked = clock.wait_for_waiters(1, 20s);
    {
        std::lock_guard<std::mutex> lock(mutex);
        held = false;
    }
    cv.notify_all();
    const bool left = left_wait.get_future().wait_for(20s) == std::future_status::ready;
    const bool settled_early = clock.wait_for_woken_settled(50ms);
    finish.set_value();
    const bool settled = clock.wait_for_woken_settled(20s);
    op.cancel_all_and_join();
    REQUIRE(parked);
    REQUIRE(left);
    CHECK_FALSE(settled_early);
    CHECK(settled);
}

// #3779: the clock settles a body only once the slot reads it as returned; before that a step could still see it run.
TEST_CASE("AsyncOperation - a tracking fake clock settles a body only after the slot has marked it returned",
          "[util][async_operation][unit]") {
    using namespace std::chrono_literals;
    FakeTaskClock clock;
    clock.set_track_task_starts(true);
    OperationGeneration generation;
    AsyncOperation op("test", generation, clock);
    std::promise<void> fail_old, logging, release_log;
    std::atomic<bool> logged_once{false};
    auto fail = fail_old.get_future().share();
    auto released = release_log.get_future().share();
    // A replaced body that throws logs it before it is marked returned: the sink holds it there.
    const auto previous_sink = alpacacore::logging::get_log_sink();
    alpacacore::logging::set_log_sink([&](alpacacore::logging::LogLevel, std::string_view, std::string_view) {
        if (!logged_once.exchange(true)) logging.set_value();
        released.wait();
    });
    op.start([fail](OperationContext&) {
        fail.wait();
        throw std::runtime_error("stale");
    });
    op.start([](OperationContext& ctx) { (void)ctx.wait_for(1s); });
    const bool parked = clock.wait_for_waiters(1, 20s);  // from here only the old body can hold the clock
    fail_old.set_value();
    const bool logged = logging.get_future().wait_for(20s) == std::future_status::ready;
    const bool settled_early = clock.wait_for_woken_settled(50ms);
    release_log.set_value();
    const bool settled = clock.wait_for_woken_settled(20s);
    op.cancel_all_and_join();
    alpacacore::logging::set_log_sink(previous_sink);
    REQUIRE(parked);
    REQUIRE(logged);
    CHECK_FALSE(settled_early);
    CHECK(settled);
}

// Case 8: check, spawn and assign under one mutex (rule 1), with every public
// member racing. On the real clock, so this is the one case that sleeps.
//
// Tagged [stress-guard], not [stress]: this file is in the unconditional
// TEST_SOURCES, and scripts/check_stress_registration.py rejects [stress]
// outside a *_concurrency_stress.cpp file (#396). The sanitizers-tsan job runs
// "[stress-guard]" under ThreadSanitizer.
TEST_CASE("AsyncOperation - double-start storm", "[async_operation][stress-guard]") {
    OperationGeneration generation;
    std::atomic<long long> starts{0};
    std::atomic<long long> entered{0};
    std::atomic<long long> exited{0};
    std::atomic<std::size_t> max_stale{0};
    StressCallGuard guard({AlpacaError::NotConnected, AlpacaError::InvalidOperation});

    {
        AsyncOperation op("storm-slot", generation);  // default_task_clock()
        std::atomic<bool> stop{false};
        std::vector<std::thread> threads;
        for (int i = 0; i < 3; ++i) {
            threads.emplace_back([&] {
                while (!stop.load()) {
                    guard([&] {
                        op.start([&](OperationContext& ctx) {
                            entered.fetch_add(1);
                            for (int n = 0; n < 3 && ctx.wait_for(1ms); ++n) {
                            }
                            exited.fetch_add(1);
                        });
                        starts.fetch_add(1);
                    });
                    std::this_thread::yield();
                }
            });
        }
        threads.emplace_back([&] {
            while (!stop.load()) {
                guard([&] { op.cancel(); });
                guard([&] { static_cast<void>(op.running()); });
                guard([&] { static_cast<void>(op.last_failure()); });
                std::this_thread::yield();
            }
        });
        threads.emplace_back([&] {
            while (!stop.load()) {
                guard([&] {
                    const auto n = op.stale_count();
                    auto seen = max_stale.load();
                    while (n > seen && !max_stale.compare_exchange_weak(seen, n)) {
                    }
                });
                std::this_thread::yield();
            }
        });
        std::this_thread::sleep_for(500ms);
        stop.store(true);
        for (auto& t : threads) {
            t.join();
        }
    }

    CHECK(starts.load() > 0);
    CHECK(entered.load() == starts.load());
    CHECK(exited.load() == entered.load());
    CHECK(max_stale.load() <= AsyncOperation::kMaxStaleBodies);
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}
