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

// PolledState (decision records 0009, 0010 and 0016) on the virtual
// FakeTaskClock with a scripted probe: no real sleeps.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/polled_state.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <system_error>
#include <thread>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::AlpacaException;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::tick;
using alpacacore::util::OperationGeneration;
using alpacacore::util::PolledState;
using namespace std::chrono_literals;

namespace {

constexpr auto kBound = 2000ms;
constexpr auto kPeriod = 100ms;

struct Frame {
    int value = 0;
};

// A scripted probe: `fail` makes the exchange throw, `next` is the frame it
// measures. `during` runs inside the exchange (a write landing mid-probe, a
// slow exchange on the virtual clock).
struct Rig {
    FakeTaskClock clock;
    OperationGeneration generation;
    std::atomic<bool> fail{false};
    std::atomic<int> next{1};
    // The probe answered and returned nothing for the module to publish; `self_publish` runs first, if set
    // (the probe taking the token and publishing the frame itself).
    std::atomic<bool> silent{false};
    std::function<void()> self_publish;
    std::atomic<int> probes{0};
    std::atomic<int> lost_calls{0};
    std::atomic<std::thread::id> lost_thread{};
    std::function<void()> during;
    std::unique_ptr<PolledState<Frame>> state;

    // With no `loss_bound` the Config keeps its default.
    explicit Rig(int threshold = 3, std::chrono::nanoseconds max_age = 2 * kPeriod,
                 std::optional<std::chrono::nanoseconds> loss_bound = std::nullopt) {
        PolledState<Frame>::Config config;
        config.period = kPeriod;
        config.fault_threshold = threshold;
        config.max_age = max_age;
        if (loss_bound) config.loss_bound = *loss_bound;
        config.log_tag = "Test";
        state = std::make_unique<PolledState<Frame>>(
            clock, generation, config,
            [this]() -> std::optional<Frame> {
                ++probes;
                if (during) during();
                if (fail.load()) throw std::runtime_error("no reply");
                if (silent.load()) {
                    if (self_publish) self_publish();
                    return std::nullopt;
                }
                return Frame{next.load()};
            },
            [this] {
                lost_thread.store(std::this_thread::get_id());
                ++lost_calls;
            });
    }
};

}  // namespace

// Falsified by: polled_state.h:start() skip the second poll_once() when nothing published.
TEST_CASE("PolledState - start probes inline, retries once, and reports whether a frame is held",
          "[polled_state][unit]") {
    Rig rig;
    rig.fail = true;
    CHECK_FALSE(rig.state->start());
    CHECK(rig.probes.load() == 2);
    CHECK(rig.clock.waiter_count() == 0);  // no frame: the slot never started
    CHECK_FALSE(rig.state->read().has_value());

    rig.fail = false;
    rig.next = 7;
    CHECK(rig.state->start());
    CHECK(rig.probes.load() == 3);  // one inline probe, no retry once a frame is held
    REQUIRE(rig.clock.wait_for_waiters(1, kBound));
    CHECK(rig.state->served().value.value == 7);
    rig.state->stop_and_join();
}

// Falsified by: polled_state.h:run() replace `ticks * period - spent` with `period` (no start-to-start cadence).
TEST_CASE("PolledState - polls start to start and skips the ticks a slow probe ran over", "[polled_state][unit]") {
    Rig rig;
    REQUIRE(rig.state->start());
    REQUIRE(rig.clock.wait_for_waiters(1, kBound));
    CHECK(rig.probes.load() == 1);

    tick(rig.clock, kPeriod, kBound);
    CHECK(rig.probes.load() == 2);  // one probe per period

    // A probe that takes 250 ms covers two further ticks; the next one is due
    // 50 ms later (3 periods from the start), with no catch-up burst.
    rig.during = [&rig] { rig.clock.advance(250ms); };
    tick(rig.clock, kPeriod, kBound);
    CHECK(rig.probes.load() == 3);
    rig.during = nullptr;
    rig.clock.advance(49ms);
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    CHECK(rig.probes.load() == 3);
    tick(rig.clock, 1ms, kBound);
    CHECK(rig.probes.load() == 4);
    rig.state->stop_and_join();
}

// Falsified by: polled_state.h:poll_once() publish with a fresh begin_poll() taken after the probe.
TEST_CASE("PolledState - a write drops the poll in flight, the next poll publishes", "[polled_state][unit]") {
    Rig rig;
    REQUIRE(rig.state->start());
    rig.state->pause_for_testing(true);
    rig.next = 5;
    rig.during = [&rig] { rig.state->write([](Frame& f) { f.value = 99; }); };
    rig.state->poll_now_for_testing();
    CHECK(rig.state->served().value.value == 99);  // the write-through stands; the sampled 5 was dropped
    rig.during = nullptr;
    rig.state->poll_now_for_testing();
    CHECK(rig.state->served().value.value == 5);
    rig.state->stop_and_join();
}

// Falsified by: polled_state.h:note_failure() latch on fault_threshold + 1 failures.
TEST_CASE("PolledState - N failed probes latch a fault, the next good probe clears it", "[polled_state][unit]") {
    Rig rig;
    REQUIRE(rig.state->start());
    rig.state->pause_for_testing(true);
    rig.next = 2;
    rig.fail = true;
    for (int i = 0; i < 2; ++i) {
        rig.state->poll_now_for_testing();
        CHECK(rig.state->served().value.value == 1);  // below the threshold the last frame is served
        CHECK(rig.state->fault().empty());
    }
    rig.state->poll_now_for_testing();
    CHECK_FALSE(rig.state->fault().empty());
    try {
        (void)rig.state->served();
        FAIL("expected a throw");
    } catch (const AlpacaException& ex) {
        CHECK(ex.error_code() == AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("communications compromised") != std::string::npos);
        CHECK(std::string(ex.what()).find("3 consecutive failures") != std::string::npos);
    }
    CHECK(rig.state->read().has_value());  // the latch refuses the cache, it does not drop it
    CHECK_FALSE(rig.state->link_lost());

    const int before = rig.probes.load();
    rig.fail = false;
    rig.state->poll_now_for_testing();  // the probe keeps running while latched
    CHECK(rig.probes.load() == before + 1);
    CHECK(rig.state->fault().empty());
    CHECK(rig.state->served().value.value == 2);
    rig.state->stop_and_join();
}

// Falsified by: polled_state.h:cycle() drop the lost_notified_ exchange (on_lost() every cycle).
TEST_CASE("PolledState - a fault stale past the bound sets lost and calls on_lost exactly once",
          "[polled_state][unit]") {
    Rig rig;
    REQUIRE(rig.state->start());
    rig.state->pause_for_testing(true);
    rig.fail = true;
    for (int i = 0; i < 3; ++i) rig.state->poll_now_for_testing();
    REQUIRE_FALSE(rig.state->fault().empty());
    CHECK_FALSE(rig.state->link_lost());

    rig.clock.advance(alpacacore::util::kLinkStalenessBound - 1ms);
    rig.state->poll_now_for_testing();
    CHECK_FALSE(rig.state->link_lost());
    CHECK(rig.lost_calls.load() == 0);

    rig.clock.advance(1ms);
    rig.state->poll_now_for_testing();
    CHECK(rig.state->link_lost());
    CHECK(rig.lost_calls.load() == 1);
    rig.state->poll_now_for_testing();
    rig.state->poll_now_for_testing();
    CHECK(rig.lost_calls.load() == 1);
    CHECK_FALSE(rig.state->fault().empty());  // kept, so a listing says why
    try {
        (void)rig.state->served();
        FAIL("expected a throw");
    } catch (const AlpacaException& ex) {
        CHECK(ex.error_code() == AlpacaError::NotConnected);
    }
    rig.state->stop_and_join();
}

// Falsified by: polled_state.h:note_failure() delete the `reading ... >= kLinkStalenessBound` clause.
TEST_CASE("PolledState - a frame older than the bound sets lost with no fault latched", "[polled_state][unit]") {
    Rig rig(1000);  // a threshold the failures never reach
    REQUIRE(rig.state->start());
    rig.state->pause_for_testing(true);
    rig.fail = true;
    rig.clock.advance(alpacacore::util::kLinkStalenessBound);
    rig.state->poll_now_for_testing();
    CHECK(rig.state->fault().empty());
    CHECK(rig.state->link_lost());
    CHECK(rig.lost_calls.load() == 1);
    rig.state->stop_and_join();
}

// Falsified by: polled_state.h:served() throw when `reading->stale`.
TEST_CASE("PolledState - served rules: stale is served, faulted and lost throw, nothing published is NotConnected",
          "[polled_state][unit]") {
    Rig rig;
    try {
        (void)rig.state->served();  // before the first frame
        FAIL("expected a throw");
    } catch (const AlpacaException& ex) {
        CHECK(ex.error_code() == AlpacaError::NotConnected);
    }
    CHECK_FALSE(rig.state->age().has_value());

    REQUIRE(rig.state->start());
    rig.state->pause_for_testing(true);
    rig.clock.advance(300ms);  // past max_age (200 ms), far from the bound
    const auto stale = rig.state->served();
    CHECK(stale.stale);
    CHECK(stale.value.value == 1);
    REQUIRE(rig.state->age().has_value());
    CHECK(*rig.state->age() == 300ms);

    // A getter that finds the frame older than the bound latches the loss; the
    // transport release stays with the poll thread.
    rig.clock.advance(alpacacore::util::kLinkStalenessBound);
    try {
        (void)rig.state->served();
        FAIL("expected a throw");
    } catch (const AlpacaException& ex) {
        CHECK(ex.error_code() == AlpacaError::NotConnected);
    }
    CHECK(rig.state->link_lost());
    CHECK(rig.lost_calls.load() == 0);
    rig.state->poll_now_for_testing();
    CHECK(rig.lost_calls.load() == 1);
    rig.state->stop_and_join();
}

// Issue #3922: the poll after a loss a getter found does not ask the device again, so an answer cannot take the fault
// text the loss is reported with.
TEST_CASE("PolledState - the poll after a loss a getter latched keeps the fault text", "[polled_state][unit]") {
    alpacacore::test::CaseLog log("Test");
    Rig rig;
    REQUIRE(rig.state->start());
    rig.state->pause_for_testing(true);
    rig.fail = true;
    for (int i = 0; i < 3; ++i) rig.state->poll_now_for_testing();
    const std::string fault = rig.state->fault();
    REQUIRE_FALSE(fault.empty());
    rig.clock.advance(alpacacore::util::kLinkStalenessBound);
    CHECK(alpacacore::test::error_code_of([&] { (void)rig.state->served(); }) == AlpacaError::NotConnected);
    REQUIRE(rig.state->link_lost());

    rig.fail = false;  // the device would answer now
    const int probes = rig.probes.load();
    rig.state->poll_now_for_testing();
    CHECK(rig.probes.load() == probes);
    CHECK(rig.lost_calls.load() == 1);
    CHECK(rig.state->fault() == fault);
    CHECK(log.count("Communications restored") == 0);
    rig.state->stop_and_join();
}

// Issue #3922: the same for a loss latched while a probe that answers is running.
TEST_CASE("PolledState - an answer that lands after the loss was latched keeps the fault text",
          "[polled_state][unit]") {
    alpacacore::test::CaseLog log("Test");
    Rig rig;
    REQUIRE(rig.state->start());
    rig.state->pause_for_testing(true);
    rig.fail = true;
    for (int i = 0; i < 3; ++i) rig.state->poll_now_for_testing();
    const std::string fault = rig.state->fault();
    REQUIRE_FALSE(fault.empty());

    rig.fail = false;
    rig.during = [&rig] { rig.state->lose_link(); };
    rig.state->poll_now_for_testing();
    CHECK(rig.lost_calls.load() == 1);
    CHECK(rig.state->fault() == fault);
    CHECK(log.count("Communications restored") == 0);
    rig.state->stop_and_join();
}

// Falsified by: polled_state.h:reset() delete `lost_notified_.store(false)`.
TEST_CASE("PolledState - reset clears the frame, the fault and the loss latch", "[polled_state][unit]") {
    Rig rig;
    REQUIRE(rig.state->start());
    rig.state->pause_for_testing(true);
    rig.fail = true;
    for (int i = 0; i < 3; ++i) rig.state->poll_now_for_testing();
    rig.clock.advance(alpacacore::util::kLinkStalenessBound);
    rig.state->poll_now_for_testing();
    REQUIRE(rig.state->link_lost());
    REQUIRE(rig.lost_calls.load() == 1);

    rig.state->stop_and_join();
    rig.state->reset();
    CHECK_FALSE(rig.state->read().has_value());
    CHECK(rig.state->fault().empty());
    CHECK_FALSE(rig.state->link_lost());

    // A second outage after a reconnect calls on_lost() again.
    rig.fail = false;
    REQUIRE(rig.state->start());
    rig.state->pause_for_testing(true);
    rig.fail = true;
    rig.clock.advance(alpacacore::util::kLinkStalenessBound);
    rig.state->poll_now_for_testing();
    CHECK(rig.lost_calls.load() == 2);
    rig.state->stop_and_join();
}

// Falsified by: polled_state.h:run() ignore paused_ (probe while paused).
TEST_CASE("PolledState - pause_for_testing holds the poll thread, poll_now_for_testing runs one cycle",
          "[polled_state][unit]") {
    Rig rig;
    REQUIRE(rig.state->start());
    REQUIRE(rig.clock.wait_for_waiters(1, kBound));
    rig.state->pause_for_testing(true);
    tick(rig.clock, kPeriod, kBound);
    CHECK(rig.probes.load() == 1);  // the tick passed, nothing was probed

    rig.next = 4;
    rig.state->poll_now_for_testing();
    CHECK(rig.probes.load() == 2);
    CHECK(rig.state->served().value.value == 4);

    rig.state->pause_for_testing(false);
    tick(rig.clock, kPeriod, kBound);
    CHECK(rig.probes.load() == 3);
    rig.state->stop_and_join();
}

// Falsified by: polled_state.h:stop_and_join() remove the cancel_all_and_join() call.
TEST_CASE("PolledState - stop_and_join returns with the poll parked on the clock and ends polling",
          "[polled_state][unit]") {
    Rig rig;
    REQUIRE(rig.state->start());
    REQUIRE(rig.clock.wait_for_waiters(1, kBound));
    rig.state->stop_and_join();
    CHECK(rig.clock.waiter_count() == 0);
    const int probes = rig.probes.load();
    rig.clock.advance(1s);
    CHECK(rig.probes.load() == probes);
}

// Falsified by: polled_state.h:note_failure() delete the frame-age clause (the poll never ends with the loss).
TEST_CASE("PolledState - on_lost runs on the poll thread and the poll ends with the loss", "[polled_state][unit]") {
    Rig rig;
    REQUIRE(rig.state->start());
    REQUIRE(rig.clock.wait_for_waiters(1, kBound));
    rig.fail = true;
    tick(rig.clock, kPeriod, kBound);
    rig.clock.advance(alpacacore::util::kLinkStalenessBound);
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    const auto deadline = std::chrono::steady_clock::now() + kBound;
    while (rig.clock.waiter_count() != 0 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(10ms);
    }
    CHECK(rig.clock.waiter_count() == 0);
    CHECK(rig.lost_calls.load() == 1);
    CHECK(rig.lost_thread.load() != std::this_thread::get_id());
    CHECK(rig.state->link_lost());
    rig.state->stop_and_join();
}

// Falsified by: polled_state.h:start() return true after the slot's start() throws.
TEST_CASE("PolledState - start reports false when the poll thread cannot start", "[polled_state][unit]") {
    Rig rig;
    rig.state->set_spawn_for_testing(
        [](std::function<void()>) -> std::thread { throw std::system_error(EAGAIN, std::generic_category()); });
    CHECK_FALSE(rig.state->start());
    CHECK(rig.clock.waiter_count() == 0);
}

// Falsified by: polled_state.h constructor delete the max_age check.
TEST_CASE("PolledState - max_age must undercut the link staleness bound", "[polled_state][unit]") {
    FakeTaskClock clock;
    OperationGeneration generation;
    PolledState<Frame>::Config config;
    config.max_age = alpacacore::util::kLinkStalenessBound;
    config.log_tag = "Test";
    CHECK_THROWS_AS(PolledState<Frame>(clock, generation, config, [] { return Frame{}; }, [] {}), AlpacaException);
}

// Falsified by: polled_state.h:poll_once() compare the frame's age with kLinkStalenessBound, not config_.loss_bound.
TEST_CASE("PolledState - a longer loss_bound admits a longer max_age and moves the loss to it",
          "[polled_state][unit]") {
    SECTION("a 60 s max_age under a 90 s bound constructs; max_age at the bound is refused") {
        CHECK_NOTHROW(Rig(3, 60s, 90s));
        CHECK_THROWS_AS(Rig(3, 90s, 90s), AlpacaException);
    }
    SECTION("a frame 40 s old is stale but not lost; past 90 s it is lost") {
        Rig rig(3, 20s, 90s);  // stale past 20 s, lost at 90 s
        REQUIRE(rig.state->start());
        rig.state->pause_for_testing(true);
        rig.silent = true;  // answers every probe, publishes nothing: the frame ages

        rig.clock.advance(40s);
        const auto reading = rig.state->served();
        CHECK(reading.stale);
        CHECK(reading.value.value == 1);
        rig.state->poll_now_for_testing();
        CHECK_FALSE(rig.state->link_lost());

        rig.clock.advance(50s - 1ms);
        rig.state->poll_now_for_testing();
        CHECK_FALSE(rig.state->link_lost());
        rig.clock.advance(1ms);
        rig.state->poll_now_for_testing();
        CHECK(rig.state->link_lost());
        CHECK(rig.lost_calls.load() == 1);
        rig.state->stop_and_join();
    }
    SECTION("a fault latched with the frame is lost at 90 s, not at 30 s") {
        Rig rig(3, 60s, 90s);
        REQUIRE(rig.state->start());
        rig.state->pause_for_testing(true);
        rig.fail = true;
        for (int i = 0; i < 3; ++i) rig.state->poll_now_for_testing();
        REQUIRE_FALSE(rig.state->fault().empty());

        rig.clock.advance(40s);
        rig.state->poll_now_for_testing();
        CHECK_FALSE(rig.state->link_lost());
        rig.clock.advance(50s);
        rig.state->poll_now_for_testing();
        CHECK(rig.state->link_lost());
        CHECK(rig.lost_calls.load() == 1);
        rig.state->stop_and_join();
    }
    SECTION("the default bound still loses the frame at util::kLinkStalenessBound") {
        Rig rig(1000);
        REQUIRE(rig.state->start());
        rig.state->pause_for_testing(true);
        rig.silent = true;
        rig.clock.advance(alpacacore::util::kLinkStalenessBound);
        rig.state->poll_now_for_testing();
        CHECK(rig.state->link_lost());
        rig.state->stop_and_join();
    }
}

// Falsified by: polled_state.h:served() latch lost_ without comparing the connection epoch.
TEST_CASE("PolledState - a stale read from before a reset does not latch the new connection", "[polled_state][unit]") {
    alpacacore::test::TaskClockWithReadHook clock;
    OperationGeneration generation;
    std::atomic<int> next{1};
    PolledState<Frame>::Config config;
    config.period = kPeriod;
    config.max_age = 2 * kPeriod;
    config.log_tag = "Test";
    PolledState<Frame> state(clock, generation, config, [&] { return Frame{next.load()}; }, [] {});

    // Connection 1 holds one frame that ages past the staleness bound.
    state.poll_now_for_testing();
    clock.inner.advance(alpacacore::util::kLinkStalenessBound + 1ms);

    // now() call 1 is inside the snapshot read (its lock is held); call 2 is the staleness check
    // after the read and before the latch. The reconnect runs there.
    int calls = 0;
    clock.on_now = [&] {
        if (++calls != 2) return;
        clock.on_now = nullptr;
        state.reset();
        next = 42;
        state.poll_now_for_testing();
    };
    try {
        (void)state.served();
    } catch (const AlpacaException&) {
        // The old connection's getter may answer either way; only the new connection is pinned.
    }
    REQUIRE(calls >= 2);
    CHECK_FALSE(state.link_lost());
    CHECK(state.served().value.value == 42);
}

// Falsified by: polled_state.h:note_failure() latch lost_ without comparing the connection epoch.
TEST_CASE("PolledState - a failed poll's verdict from before a reset does not latch the new connection",
          "[polled_state][unit]") {
    alpacacore::test::TaskClockWithReadHook clock;
    OperationGeneration generation;
    std::atomic<bool> fail{false};
    std::atomic<int> lost_calls{0};
    PolledState<Frame>::Config config;
    config.period = kPeriod;
    config.max_age = 2 * kPeriod;
    config.log_tag = "Test";
    PolledState<Frame> state(
        clock, generation, config,
        [&] {
            if (fail) throw std::runtime_error("no reply");
            return Frame{1};
        },
        [&] { ++lost_calls; });

    // Connection 1 holds one frame that ages past the staleness bound; the next poll fails.
    state.poll_now_for_testing();
    clock.inner.advance(alpacacore::util::kLinkStalenessBound + 1ms);
    fail = true;

    // From the failed probe: now() 1 and 2 are in the health update, 3 is the snapshot read,
    // 4 is the staleness check outside health_mutex_, before the latch. The reconnect runs there.
    int calls = 0;
    clock.on_now = [&] {
        if (++calls != 4) return;
        clock.on_now = nullptr;
        state.reset();
    };
    state.poll_now_for_testing();
    REQUIRE(calls >= 4);
    CHECK_FALSE(state.link_lost());
    CHECK(lost_calls.load() == 0);
}

// Falsified by: polled_state.h:lose_link() delete the latch_lost() call.
TEST_CASE("PolledState - lose_link sets lost at once and the poll ends and calls on_lost once",
          "[polled_state][unit]") {
    Rig rig;
    REQUIRE(rig.state->start());
    REQUIRE(rig.clock.wait_for_waiters(1, kBound));
    // The probe finds the transport gone: one failure, far below the threshold and the staleness bound.
    rig.during = [&rig] { rig.state->lose_link(); };
    rig.fail = true;
    rig.clock.advance(kPeriod);
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    CHECK(rig.state->link_lost());
    CHECK(rig.lost_calls.load() == 1);
    CHECK(rig.clock.waiter_count() == 0);  // the poll ended: no autonomous reconnect
    try {
        (void)rig.state->served();
        FAIL("expected a throw");
    } catch (const AlpacaException& ex) {
        CHECK(ex.error_code() == AlpacaError::NotConnected);
    }
    rig.during = nullptr;
    rig.state->stop_and_join();
    rig.state->reset();
    CHECK_FALSE(rig.state->link_lost());
}

// Falsified by: polled_state.h:link_silent() compare only measured_at against kLinkStalenessBound.
TEST_CASE("PolledState - a write landing in every poll does not latch link loss on a healthy device",
          "[polled_state][unit]") {
    Rig rig;
    REQUIRE(rig.state->start());
    rig.state->pause_for_testing(true);  // the poll thread idles; the test drives each cycle
    int writes = 0;
    rig.during = [&] { rig.state->write([&](Frame& f) { f.value = ++writes + 1000; }); };

    for (auto elapsed = 0ms; elapsed < 40s; elapsed += 500ms) {
        rig.state->poll_now_for_testing();  // the probe answers, the write lands mid-probe, the frame is dropped
        INFO("task time " << std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count() << " ms");
        REQUIRE_NOTHROW(rig.state->served());
        REQUIRE_FALSE(rig.state->link_lost());
        rig.clock.advance(500ms);
    }
    CHECK(rig.state->fault().empty());
    CHECK(rig.lost_calls.load() == 0);
    rig.state->stop_and_join();
}

// Falsified by: polled_state.h:poll_once() record the answered-probe time even when the probe throws.
TEST_CASE("PolledState - a probe failing for the full loss bound still loses the link", "[polled_state][unit]") {
    Rig rig;
    REQUIRE(rig.state->start());
    rig.state->pause_for_testing(true);
    rig.fail = true;
    for (auto elapsed = 0ms; elapsed < alpacacore::util::kLinkStalenessBound; elapsed += 500ms) {
        rig.state->poll_now_for_testing();
        CHECK_FALSE(rig.state->link_lost());
        rig.clock.advance(500ms);
    }
    rig.state->poll_now_for_testing();
    CHECK(rig.state->link_lost());
    CHECK(rig.lost_calls.load() == 1);
    try {
        (void)rig.state->served();
        FAIL("expected NotConnected");
    } catch (const AlpacaException& ex) {
        CHECK(ex.error_code() == AlpacaError::NotConnected);
    }
    rig.state->stop_and_join();
}

// Falsified by: polled_state.h:poll_once() skip the health_.on_reply() call when the probe returns nullopt.
TEST_CASE("PolledState - a self-publishing probe that returns nullopt clears a latched fault", "[polled_state][unit]") {
    Rig rig;
    REQUIRE(rig.state->start());
    rig.state->pause_for_testing(true);
    rig.fail = true;
    for (int i = 0; i < 3; ++i) rig.state->poll_now_for_testing();
    REQUIRE_FALSE(rig.state->fault().empty());

    rig.fail = false;
    rig.silent = true;
    rig.self_publish = [&rig] {
        const auto token = rig.state->begin_poll();
        CHECK(rig.state->publish(token, Frame{9}));
    };
    rig.state->poll_now_for_testing();
    CHECK(rig.state->fault().empty());
    CHECK_FALSE(rig.state->link_lost());
    CHECK(rig.state->served().value.value == 9);  // the probe's own frame, not one the module published
    rig.state->stop_and_join();
}

// Falsified by: polled_state.h:publish() return true without comparing the token (the write-epoch guard).
TEST_CASE("PolledState - publish after a write since begin_poll returns false and drops the frame",
          "[polled_state][unit]") {
    Rig rig;
    REQUIRE(rig.state->start());
    rig.state->stop_and_join();

    const auto stale = rig.state->begin_poll();
    rig.state->write([](Frame& f) { f.value = 99; });
    CHECK_FALSE(rig.state->publish(stale, Frame{5}));
    CHECK(rig.state->served().value.value == 99);

    const auto fresh = rig.state->begin_poll();
    CHECK(rig.state->publish(fresh, Frame{6}));
    CHECK(rig.state->served().value.value == 6);
}

// Falsified by: polled_state.h:poll_once() skip the frame-age loss check after a probe that returned nullopt.
TEST_CASE("PolledState - a nullopt probe with no publish ages the last frame to loss", "[polled_state][unit]") {
    Rig rig(1000);
    REQUIRE(rig.state->start());
    rig.state->pause_for_testing(true);
    rig.silent = true;  // answers every probe, publishes nothing

    rig.clock.advance(alpacacore::util::kLinkStalenessBound - 1ms);
    rig.state->poll_now_for_testing();
    CHECK_FALSE(rig.state->link_lost());
    CHECK(rig.lost_calls.load() == 0);

    rig.clock.advance(1ms);
    rig.state->poll_now_for_testing();
    CHECK(rig.state->link_lost());
    CHECK(rig.state->fault().empty());  // a good probe latched no fault: the frame's age is the verdict
    CHECK(rig.lost_calls.load() == 1);
    rig.state->stop_and_join();
}
