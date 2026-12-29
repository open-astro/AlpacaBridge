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

// The shared telescope motion guards (util/motion_guards.h, issue #2405). The decision objects are fed scripted
// readings and take no clock. The runner cases run the guard in a real util::AsyncOperation slot on a FakeTaskClock
// and step virtual time with advance(); nothing sleeps.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/command_unanswered.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/hold_window.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/motion_policy.h>
#include <alpacacore/util/park_slew.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_task_clock.h"

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::FakeTaskClock;
using namespace alpacacore::util;
using namespace std::chrono_literals;

namespace {

constexpr double kArcsecToDegrees = 1.0 / 3600.0;

MotionTime at(std::chrono::milliseconds t) { return MotionTime{} + t; }

PositionReading read_at(std::chrono::milliseconds t, double ra_hours, double dec_degrees) {
    return PositionReading{MountPosition{ra_hours, dec_degrees}, at(t)};
}

MotionStatusReading status_at(std::chrono::milliseconds t, bool moving) { return MotionStatusReading{moving, at(t)}; }

// Steps virtual time by `step` each time the slot's body is parked on the clock, until the body returns, then joins
// it. Each step waits for the woken body to park again, so no read lands on a later time than its poll.
void step_until_returned(FakeTaskClock& clock, AsyncOperation& slot,
                         std::chrono::nanoseconds step = kStopVerifyPollInterval) {
    int steps = 0;
    while (slot.running()) {
        REQUIRE(++steps <= 400);
        if (clock.wait_for_waiters(1, 100ms)) {
            clock.advance(step);
            REQUIRE(clock.wait_for_woken_settled(2s));
        }
    }
    slot.cancel_all_and_join();
}

// Runs `body` in a slot on `clock` until it returns. Returns the slot's kept failure.
std::optional<std::string> run_in_slot(FakeTaskClock& clock, const std::function<void(OperationContext&)>& body) {
    OperationGeneration generation;
    AsyncOperation slot("motion-guards-test", generation, clock);
    slot.start(body);
    step_until_returned(clock, slot);
    return slot.last_failure();
}

// A scripted mount for the stop runner: what it reports is a function of the virtual time and of the stops sent.
// Every field is set before the slot starts and read only by the slot's thread until the join.
struct ScriptedMount {
    FakeTaskClock& clock;
    std::atomic<int> stops{0};
    std::function<bool(int stops)> moving = [](int) { return false; };
    std::function<MountPosition(int stops, MotionTime now)> position = [](int, MotionTime) {
        return MountPosition{1.0, 10.0};
    };
    std::function<void(int reads)> on_read = [](int) {};
    int reads = 0;

    StopVerifyHooks hooks() {
        return StopVerifyHooks{
            [this] { ++stops; },
            [this]() -> std::optional<MotionStatusReading> {
                on_read(++reads);
                return MotionStatusReading{moving(stops), clock.now()};
            },
            [this]() -> std::optional<PositionReading> {
                return PositionReading{position(stops, clock.now()), clock.now()};
            },
        };
    }
};

}  // namespace

// ── Verified stop: the decision object ────────────────────────────────────────────────────────────────────────

TEST_CASE("StopVerifier - verified when status is stopped and two reads 500 ms apart agree within 30 arcsec",
          "[motion-guards]") {
    StopVerifier verifier(at(0ms));
    CHECK(verifier.feed(at(250ms), status_at(250ms, false), read_at(250ms, 1.0, 10.0)) == StopStep::Wait);
    CHECK(verifier.feed(at(500ms), status_at(500ms, false), read_at(500ms, 1.0, 10.0)) == StopStep::Wait);
    CHECK(verifier.feed(at(750ms), status_at(750ms, false), read_at(750ms, 1.0, 10.0 + 10 * kArcsecToDegrees)) ==
          StopStep::Verified);
}

TEST_CASE("StopVerifier - status stopped while the position still drifts more than 30 arcsec is not verified",
          "[motion-guards]") {
    // #2396 rig evidence: the HAE29C reports stopped 1-2 s before the motion ends.
    StopVerifier verifier(at(0ms));
    for (int i = 1; i <= 3; ++i) {
        const auto t = std::chrono::milliseconds(250 * i);
        CHECK(verifier.feed(at(t), status_at(t, false), read_at(t, 1.0, 10.0 + i * 20 * kArcsecToDegrees)) ==
              StopStep::Wait);
    }
}

TEST_CASE("StopVerifier - a moving status is not verified even when the position holds", "[motion-guards]") {
    StopVerifier verifier(at(0ms));
    CHECK(verifier.feed(at(250ms), status_at(250ms, true), read_at(250ms, 1.0, 10.0)) == StopStep::Wait);
    CHECK(verifier.feed(at(750ms), status_at(750ms, true), read_at(750ms, 1.0, 10.0)) == StopStep::Wait);
    CHECK(verifier.feed(at(800ms), status_at(800ms, false), read_at(800ms, 1.0, 10.0)) == StopStep::Verified);
}

TEST_CASE("StopVerifier - reads 499 ms apart do not verify, 500 ms apart do", "[motion-guards]") {
    StopVerifier verifier(at(0ms));
    CHECK(verifier.feed(at(100ms), status_at(100ms, false), read_at(100ms, 1.0, 10.0)) == StopStep::Wait);
    CHECK(verifier.feed(at(599ms), status_at(599ms, false), read_at(599ms, 1.0, 10.0)) == StopStep::Wait);
    CHECK(verifier.feed(at(600ms), status_at(600ms, false), read_at(600ms, 1.0, 10.0)) == StopStep::Verified);
}

// A driver whose mount brakes for longer than kStopVerifyBudget passes its own budget: the rounds stay 1 s, the stops
// go out at 0, 1 and 2 s, and only the failure waits for the budget; the default budget fails at 3 s as before.
// Falsified by: StopVerifier's round computed from the budget (the resend at 1 s becomes Wait), a resend after the
// kStopResendRounds-th stop (Resend at 3 s instead of Wait), or the failure at the end of the last round instead of at
// the budget (Failed at 3 s with a 10 s budget).
TEST_CASE("StopVerifier - a custom budget keeps the 1 s rounds and only moves the failure", "[motion-guards]") {
    SECTION("10 s budget") {
        StopVerifier verifier(at(0ms), 10000ms);
        CHECK(verifier.feed(at(999ms), status_at(999ms, true), read_at(999ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(1000ms), status_at(1000ms, true), read_at(1000ms, 1.0, 10.0)) == StopStep::Resend);
        verifier.stop_resent(at(1000ms));
        CHECK(verifier.feed(at(1999ms), status_at(1999ms, true), read_at(1999ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(2000ms), status_at(2000ms, true), read_at(2000ms, 1.0, 10.0)) == StopStep::Resend);
        verifier.stop_resent(at(2000ms));
        CHECK(verifier.feed(at(3000ms), status_at(3000ms, true), read_at(3000ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(5000ms), status_at(5000ms, true), read_at(5000ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(9999ms), status_at(9999ms, true), read_at(9999ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(10000ms), status_at(10000ms, true), read_at(10000ms, 1.0, 10.0)) == StopStep::Failed);
    }
    SECTION("10 s budget: the mount stops late and is verified after the last stop") {
        StopVerifier verifier(at(0ms), 10000ms);
        verifier.stop_resent(at(1000ms));
        verifier.stop_resent(at(2000ms));
        CHECK(verifier.feed(at(8000ms), status_at(8000ms, false), read_at(8000ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(8500ms), status_at(8500ms, false), read_at(8500ms, 1.0, 10.0)) == StopStep::Verified);
    }
    SECTION("10 s budget: the grace holds the failure while a stopped pair is one read short") {
        StopVerifier verifier(at(0ms), 10000ms);
        verifier.stop_resent(at(1000ms));
        verifier.stop_resent(at(2000ms));
        CHECK(verifier.feed(at(9800ms), status_at(9800ms, false), read_at(9800ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(10100ms), status_at(10100ms, false), read_at(10100ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(10300ms), status_at(10300ms, false), read_at(10300ms, 1.0, 10.0)) == StopStep::Verified);
    }
    SECTION("the default budget: resends at 1 and 2 s, failure at 3 s") {
        StopVerifier verifier(at(0ms));
        CHECK(verifier.feed(at(1000ms), status_at(1000ms, true), read_at(1000ms, 1.0, 10.0)) == StopStep::Resend);
        verifier.stop_resent(at(1000ms));
        CHECK(verifier.feed(at(2000ms), status_at(2000ms, true), read_at(2000ms, 1.0, 10.0)) == StopStep::Resend);
        verifier.stop_resent(at(2000ms));
        CHECK(verifier.feed(at(2999ms), status_at(2999ms, true), read_at(2999ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(3000ms), status_at(3000ms, true), read_at(3000ms, 1.0, 10.0)) == StopStep::Failed);
    }
}

TEST_CASE("StopVerifier - within 30 arcsec is still, beyond it is motion, on either axis", "[motion-guards]") {
    SECTION("Dec") {
        StopVerifier verifier(at(0ms));
        CHECK(verifier.feed(at(100ms), status_at(100ms, false), read_at(100ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(600ms), status_at(600ms, false), read_at(600ms, 1.0, 10.0 + 31 * kArcsecToDegrees)) ==
              StopStep::Wait);
        CHECK(verifier.feed(at(1100ms), status_at(1100ms, false), read_at(1100ms, 1.0, 10.0 + 62 * kArcsecToDegrees)) ==
              StopStep::Resend);
    }
    SECTION("RA, as wrapped hours x 15 across 0 h") {
        StopVerifier verifier(at(0ms));
        const double ra_20 = 20.0 / 15.0 / 3600.0;  // 20 arcsec of RA in hours
        CHECK(verifier.feed(at(100ms), status_at(100ms, false), read_at(100ms, 24.0 - ra_20 / 2, 10.0)) ==
              StopStep::Wait);
        CHECK(verifier.feed(at(600ms), status_at(600ms, false), read_at(600ms, ra_20 / 2, 10.0)) == StopStep::Verified);
    }
    SECTION("29.9 arcsec verifies, 30.1 does not") {
        StopVerifier verifier(at(0ms));
        CHECK(verifier.feed(at(100ms), status_at(100ms, false), read_at(100ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(600ms), status_at(600ms, false), read_at(600ms, 1.0, 10.0 + 30.1 * kArcsecToDegrees)) ==
              StopStep::Wait);
        CHECK(verifier.feed(at(1100ms), status_at(1100ms, false),
                            read_at(1100ms, 1.0, 10.0 + 60.0 * kArcsecToDegrees)) == StopStep::Verified);
    }
}

TEST_CASE("StopVerifier - exactly 30 arcsec apart is still", "[motion-guards]") {
    StopVerifier verifier(at(0ms));
    CHECK(verifier.feed(at(100ms), status_at(100ms, false), read_at(100ms, 1.0, 0.0)) == StopStep::Wait);
    CHECK(verifier.feed(at(600ms), status_at(600ms, false), read_at(600ms, 1.0, 30 * kArcsecToDegrees)) ==
          StopStep::Verified);
}

TEST_CASE("StopVerifier - a read before a resend does not pair with one after it", "[motion-guards]") {
    StopVerifier verifier(at(0ms));
    CHECK(verifier.feed(at(750ms), status_at(750ms, true), read_at(750ms, 1.0, 10.0)) == StopStep::Wait);
    CHECK(verifier.feed(at(1000ms), status_at(1000ms, true), read_at(1000ms, 1.0, 10.0)) == StopStep::Resend);
    verifier.stop_resent(at(1000ms));
    // 500 ms after the 750 ms read, but only 250 ms after the first read that follows the resend.
    CHECK(verifier.feed(at(1250ms), status_at(1250ms, false), read_at(1250ms, 1.0, 10.0)) == StopStep::Wait);
    CHECK(verifier.feed(at(1750ms), status_at(1750ms, false), read_at(1750ms, 1.0, 10.0)) == StopStep::Verified);
}

TEST_CASE("StopVerifier - failed, unknown and stale reads never verify", "[motion-guards]") {
    SECTION("a failed position read") {
        StopVerifier verifier(at(0ms));
        CHECK(verifier.feed(at(100ms), status_at(100ms, false), read_at(100ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(600ms), status_at(600ms, false), std::nullopt) == StopStep::Wait);
    }
    SECTION("an unknown status") {
        StopVerifier verifier(at(0ms));
        CHECK(verifier.feed(at(100ms), status_at(100ms, false), read_at(100ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(600ms), std::nullopt, read_at(600ms, 1.0, 10.0)) == StopStep::Wait);
    }
    SECTION("a status measured before the stop was sent") {
        StopVerifier verifier(at(1000ms));
        CHECK(verifier.feed(at(1100ms), status_at(1100ms, false), read_at(1100ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(1600ms), status_at(900ms, false), read_at(1600ms, 1.0, 10.0)) == StopStep::Wait);
    }
    SECTION("a position measured before the stop was sent") {
        StopVerifier verifier(at(1000ms));
        CHECK(verifier.feed(at(1100ms), status_at(1100ms, false), read_at(400ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(1500ms), status_at(1500ms, false), read_at(1500ms, 1.0, 10.0)) == StopStep::Wait);
    }
    SECTION("the same reading served twice") {
        StopVerifier verifier(at(0ms));
        CHECK(verifier.feed(at(100ms), status_at(100ms, false), read_at(100ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(900ms), status_at(900ms, false), read_at(100ms, 1.0, 10.0)) == StopStep::Wait);
    }
}

TEST_CASE("StopVerifier - resends each second and fails at 3 s after the third stop", "[motion-guards]") {
    StopVerifier verifier(at(0ms));
    CHECK(verifier.feed(at(999ms), status_at(999ms, true), read_at(999ms, 1.0, 10.0)) == StopStep::Wait);
    CHECK(verifier.feed(at(1000ms), status_at(1000ms, true), read_at(1000ms, 1.0, 10.0)) == StopStep::Resend);
    verifier.stop_resent(at(1000ms));
    CHECK(verifier.feed(at(2000ms), status_at(2000ms, true), read_at(2000ms, 1.0, 10.0)) == StopStep::Resend);
    verifier.stop_resent(at(2000ms));
    CHECK(verifier.stops_sent() == 3);
    CHECK(verifier.feed(at(2999ms), status_at(2999ms, true), read_at(2999ms, 1.0, 10.0)) == StopStep::Wait);
    CHECK(verifier.feed(at(3000ms), status_at(3000ms, true), read_at(3000ms, 1.0, 10.0)) == StopStep::Failed);
}

// 6.0 rig check (HAE29C over Wi-Fi, 2026-12-05): the first status read after each stop took about 600 ms, so each 1 s
// round held two still reads only 390 ms apart, and a mount standing still was reported "still reports motion".
// Falsified by: motion_guards.h StopVerifier::feed() without the kStillPairGrace branch (Resend at 1 s).
TEST_CASE("StopVerifier - a round that ends with a still pair short of 500 ms waits for the next read",
          "[motion-guards]") {
    StopVerifier verifier(at(0ms));
    CHECK(verifier.feed(at(700ms), status_at(700ms, false), read_at(700ms, 1.0, 10.0)) == StopStep::Wait);
    CHECK(verifier.feed(at(1000ms), status_at(1000ms, false), read_at(1000ms, 1.0, 10.0)) == StopStep::Wait);
    CHECK(verifier.feed(at(1250ms), status_at(1250ms, false), read_at(1250ms, 1.0, 10.0)) == StopStep::Verified);
    CHECK(verifier.stops_sent() == 1);
}

// Falsified by: motion_guards.h StopVerifier::feed() granting the grace with no kStillPairGrace bound.
TEST_CASE("StopVerifier - the grace ends kStillPairGrace after the kept read", "[motion-guards]") {
    // A cache that serves the 700 ms read again and again: it agrees with itself, and the pair never spans 500 ms.
    StopVerifier verifier(at(0ms));
    CHECK(verifier.feed(at(700ms), status_at(700ms, false), read_at(700ms, 1.0, 10.0)) == StopStep::Wait);
    CHECK(verifier.feed(at(1699ms), status_at(1699ms, false), read_at(700ms, 1.0, 10.0)) == StopStep::Wait);
    CHECK(verifier.feed(at(1700ms), status_at(1700ms, false), read_at(700ms, 1.0, 10.0)) == StopStep::Resend);
}

// Falsified by: motion_guards.h StopVerifier::feed() granting the grace without `status_stopped` or
// `still_.last_read_agreed()`.
TEST_CASE("StopVerifier - no grace when the status moves or the position moved or a read failed", "[motion-guards]") {
    SECTION("the status still reads moving") {
        StopVerifier verifier(at(0ms));
        CHECK(verifier.feed(at(700ms), status_at(700ms, true), read_at(700ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(1000ms), status_at(1000ms, true), read_at(1000ms, 1.0, 10.0)) == StopStep::Resend);
    }
    SECTION("the position moved past 30 arcsec") {
        StopVerifier verifier(at(0ms));
        CHECK(verifier.feed(at(700ms), status_at(700ms, false), read_at(700ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(1000ms), status_at(1000ms, false), read_at(1000ms, 1.0, 10.0 + 40 * kArcsecToDegrees)) ==
              StopStep::Resend);
    }
    SECTION("the position read failed") {
        StopVerifier verifier(at(0ms));
        CHECK(verifier.feed(at(700ms), status_at(700ms, false), read_at(700ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(1000ms), status_at(1000ms, false), std::nullopt) == StopStep::Resend);
    }
    SECTION("the status read failed") {
        StopVerifier verifier(at(0ms));
        CHECK(verifier.feed(at(700ms), status_at(700ms, false), read_at(700ms, 1.0, 10.0)) == StopStep::Wait);
        CHECK(verifier.feed(at(1000ms), std::nullopt, read_at(1000ms, 1.0, 10.0)) == StopStep::Resend);
    }
}

// ── Verified stop: the runner ─────────────────────────────────────────────────────────────────────────────────

TEST_CASE("run_verified_stop - moving for one round, then still: verified after two stops", "[motion-guards]") {
    FakeTaskClock clock;
    ScriptedMount mount{clock};
    mount.moving = [](int stops) { return stops < 2; };
    mount.position = [](int stops, MotionTime now) {
        // Drifts 60 arcsec per poll until the second stop, then holds: 11 deg, and 10 arcsec off it from 1.75 s.
        const double t = std::chrono::duration<double>(now.time_since_epoch()).count();
        if (stops < 2) {
            return MountPosition{1.0, 10.0 + t * 240 * kArcsecToDegrees};
        }
        return MountPosition{1.0, t >= 1.75 ? 11.0 + 10 * kArcsecToDegrees : 11.0};
    };
    std::optional<bool> verified;
    MotionTime ended{};
    const auto failure = run_in_slot(clock, [&](OperationContext& ctx) {
        verified = run_verified_stop(ctx, clock, mount.hooks());
        ended = clock.now();
    });
    CHECK_FALSE(failure.has_value());
    REQUIRE(verified.has_value());
    CHECK(*verified);
    CHECK(mount.stops == 2);
    // Second stop at 1 s; reads at 1.25 s and 1.75 s (500 ms apart) verify.
    CHECK(ended == at(1750ms));
}

TEST_CASE("run_verified_stop - a mount that never stops fails after exactly 3 stops in 3 s", "[motion-guards]") {
    FakeTaskClock clock;
    ScriptedMount mount{clock};
    mount.moving = [](int) { return true; };
    MotionTime ended{};
    const auto failure = run_in_slot(clock, [&](OperationContext& ctx) {
        try {
            run_verified_stop(ctx, clock, mount.hooks());
        } catch (...) {
            ended = clock.now();
            throw;
        }
    });
    REQUIRE(failure.has_value());
    CHECK(*failure == "AbortSlew: the mount still reports motion after 3 stops");
    CHECK(std::string(kStopNotVerifiedText) == *failure);
    CHECK(mount.stops == 3);
    CHECK(ended == at(3000ms));
}

// run_verified_stop() passes its budget to the verifier: with a 10 s budget the stops are still sent at 1 s and 2 s
// and no more, a mount that brakes for 8 s is verified (the default 3 s fails it), and one that never stops fails at
// exactly 10 s.
// Falsified by: run_verified_stop() building its StopVerifier without the budget (the first section fails at 3 s, the
// second ends at 3 s), the round taken from the budget (the stops move to 3.3 s and 6.7 s), or a resend after the third
// stop (the stop count is more than 3).
TEST_CASE("run_verified_stop - a custom budget lets a slow mount finish and bounds one that never stops",
          "[motion-guards]") {
    FakeTaskClock clock;
    ScriptedMount mount{clock};
    std::vector<MotionTime> stop_times;
    StopVerifyHooks hooks = mount.hooks();
    hooks.send_stop = [&] {
        ++mount.stops;
        stop_times.push_back(clock.now());
    };
    SECTION("moving until 8 s: verified after the three stops") {
        mount.moving = [&](int) { return clock.now() < at(8000ms); };
        mount.position = [](int, MotionTime now) {
            const double t = std::chrono::duration<double>(now.time_since_epoch()).count();
            return MountPosition{1.0, t < 8.0 ? 10.0 + t * 240 * kArcsecToDegrees : 11.0};
        };
        std::optional<bool> verified;
        const auto failure = run_in_slot(
            clock, [&](OperationContext& ctx) { verified = run_verified_stop(ctx, clock, hooks, 10000ms); });
        CHECK_FALSE(failure.has_value());
        REQUIRE(verified.has_value());
        CHECK(*verified);
        CHECK(mount.stops == 3);  // at 0, 1 and 2 s, none after
        REQUIRE(stop_times.size() == 3);
        CHECK(stop_times[1] == at(1000ms));
        CHECK(stop_times[2] == at(2000ms));
    }
    SECTION("never stops: three stops and a failure at 10 s") {
        mount.moving = [](int) { return true; };
        MotionTime ended{};
        const auto failure = run_in_slot(clock, [&](OperationContext& ctx) {
            try {
                run_verified_stop(ctx, clock, hooks, 10000ms);
            } catch (...) {
                ended = clock.now();
                throw;
            }
        });
        REQUIRE(failure.has_value());
        CHECK(*failure == kStopNotVerifiedText);
        CHECK(mount.stops == 3);
        REQUIRE(stop_times.size() == 3);
        CHECK(stop_times[1] == at(1000ms));
        CHECK(stop_times[2] == at(2000ms));
        CHECK(ended == at(10000ms));
    }
}

TEST_CASE("run_verified_stop - status stopped while the position drifts fails with the AbortSlew text",
          "[motion-guards]") {
    FakeTaskClock clock;
    ScriptedMount mount{clock};
    mount.moving = [](int) { return false; };
    mount.position = [](int, MotionTime now) {
        const double t = std::chrono::duration<double>(now.time_since_epoch()).count();
        return MountPosition{1.0, 10.0 + t * 200 * kArcsecToDegrees};  // 50 arcsec per poll
    };
    const auto failure =
        run_in_slot(clock, [&](OperationContext& ctx) { run_verified_stop(ctx, clock, mount.hooks()); });
    REQUIRE(failure.has_value());
    CHECK(*failure == kStopNotVerifiedText);
    CHECK(mount.stops == 3);
}

TEST_CASE("run_verified_stop - reads and stops that throw count as not verified", "[motion-guards]") {
    FakeTaskClock clock;
    std::atomic<int> stops{0};
    StopVerifyHooks hooks{
        [&] {
            ++stops;
            throw alpacacore::AlpacaException("link lost", AlpacaError::NotConnected);
        },
        []() -> std::optional<MotionStatusReading> { throw std::runtime_error("status read failed"); },
        []() -> std::optional<PositionReading> { throw std::runtime_error("position read failed"); },
    };
    const auto failure = run_in_slot(clock, [&](OperationContext& ctx) { run_verified_stop(ctx, clock, hooks); });
    REQUIRE(failure.has_value());
    CHECK(*failure == kStopNotVerifiedText);
    CHECK(stops == 3);
}

// A jog slower than the still tolerance reads as stopped, so the reads prove nothing while no stop went out.
TEST_CASE("run_verified_stop - a still mount is not verified while no stop went out", "[motion-guards]") {
    FakeTaskClock clock;
    ScriptedMount mount{clock};
    int failing = 0;
    StopVerifyHooks hooks = mount.hooks();
    hooks.send_stop = [&] {
        if (++mount.stops <= failing) throw std::runtime_error("send failed");
    };
    std::optional<bool> verified;
    const auto run = [&] {
        return run_in_slot(clock, [&](OperationContext& ctx) { verified = run_verified_stop(ctx, clock, hooks); });
    };
    SECTION("the resend goes out: verified by the reads after it") {
        failing = 1;
        CHECK_FALSE(run().has_value());
        CHECK(verified == true);
        CHECK(mount.stops == 2);
    }
    SECTION("no stop goes out: it fails after three") {
        failing = 3;
        CHECK(run() == std::string(kStopNotVerifiedText));
        CHECK(mount.stops == 3);
    }
    SECTION("the caller sent the first stop itself") {
        const bool went_out = GENERATE(true, false);
        bool first_call = true;
        hooks.send_stop = [&] {
            if (caller_sent_first_stop(first_call, went_out)) return;
            ++mount.stops;
        };
        CHECK_FALSE(run().has_value());
        CHECK(verified == true);
        CHECK(mount.stops == (went_out ? 0 : 1));
    }
}

TEST_CASE("run_verified_stop - a body superseded before a resend sends nothing more", "[motion-guards]") {
    FakeTaskClock clock;
    OperationGeneration generation;
    AsyncOperation slot("motion-guards-test", generation, clock);
    ScriptedMount mount{clock};
    mount.moving = [](int) { return true; };
    // The fourth poll (1 s) is the one that would resend: a newer owner takes the axes just before it.
    mount.on_read = [&generation](int reads) {
        if (reads == 4) {
            generation.bump();
        }
    };
    std::optional<bool> verified;
    slot.start([&](OperationContext& ctx) { verified = run_verified_stop(ctx, clock, mount.hooks()); });
    for (int i = 0; i < 4; ++i) {
        REQUIRE(clock.wait_for_waiters(1, 2s));
        clock.advance(kStopVerifyPollInterval);
        REQUIRE(clock.wait_for_woken_settled(2s));
    }
    step_until_returned(clock, slot);
    CHECK_FALSE(slot.last_failure().has_value());
    REQUIRE(verified.has_value());
    CHECK_FALSE(*verified);
    CHECK(mount.stops == 1);
}

// Falsified by: motion_guards.h run_verified_stop() ignoring hooks.resend_deferred (the resend goes out at 1 s), or
// counting a held resend (the stop fails after two stops).
TEST_CASE("run_verified_stop - a resend held for a waiting motion command goes out at the next poll and counts once",
          "[motion-guards]") {
    FakeTaskClock clock;
    ScriptedMount mount{clock};
    mount.moving = [](int) { return true; };
    std::vector<MotionTime> stop_times;
    StopVerifyHooks hooks = mount.hooks();
    hooks.send_stop = [&] {
        ++mount.stops;
        stop_times.push_back(clock.now());
    };
    int asked = 0;
    hooks.resend_deferred = [&asked] { return ++asked == 1; };  // a command waits only when the first resend is due
    MotionTime ended{};
    const auto failure = run_in_slot(clock, [&](OperationContext& ctx) {
        try {
            run_verified_stop(ctx, clock, hooks);
        } catch (...) {
            ended = clock.now();
            throw;
        }
    });
    REQUIRE(failure.has_value());
    CHECK(*failure == kStopNotVerifiedText);
    CHECK(mount.stops == 3);
    REQUIRE(stop_times.size() == 3);
    CHECK(stop_times[0] == at(0ms));
    CHECK(stop_times[1] == at(1250ms));  // held at 1 s, sent at the next poll
    CHECK(stop_times[2] == at(2250ms));
    CHECK(ended == at(3250ms));
}

// Falsified by: motion_guards.h run_verified_stop() sending the held resend without checking the context again: the
// command that waited took over, and a stop would land on its motion.
TEST_CASE("run_verified_stop - a resend held while a newer command takes over sends nothing more", "[motion-guards]") {
    FakeTaskClock clock;
    OperationGeneration generation;
    AsyncOperation slot("motion-guards-test", generation, clock);
    ScriptedMount mount{clock};
    mount.moving = [](int) { return true; };
    // The fifth poll (1.25 s) comes after the held resend: the waiting command has taken the axes by then.
    mount.on_read = [&generation](int reads) {
        if (reads == 5) {
            generation.bump();
        }
    };
    StopVerifyHooks hooks = mount.hooks();
    hooks.resend_deferred = [] { return true; };
    std::optional<bool> verified;
    slot.start([&](OperationContext& ctx) { verified = run_verified_stop(ctx, clock, hooks); });
    step_until_returned(clock, slot);
    CHECK_FALSE(slot.last_failure().has_value());
    REQUIRE(verified.has_value());
    CHECK_FALSE(*verified);
    CHECK(mount.stops == 1);
}

TEST_CASE("run_verified_stop - a body superseded before the first stop sends none", "[motion-guards]") {
    FakeTaskClock clock;
    OperationGeneration generation;
    AsyncOperation slot("motion-guards-test", generation, clock);
    ScriptedMount mount{clock};
    std::optional<bool> verified;
    slot.start([&](OperationContext& ctx) {
        generation.bump();  // superseded before the first send
        verified = run_verified_stop(ctx, clock, mount.hooks());
    });
    step_until_returned(clock, slot);
    REQUIRE(verified.has_value());
    CHECK_FALSE(*verified);
    CHECK(mount.stops == 0);
}

TEST_CASE("run_verified_stop - a body cancelled during its last reads returns without raising", "[motion-guards]") {
    FakeTaskClock clock;
    OperationGeneration generation;
    AsyncOperation slot("motion-guards-test", generation, clock);
    ScriptedMount mount{clock};
    mount.moving = [](int) { return true; };
    // The twelfth poll (3 s) is the one that fails the stop: an AbortSlew cancels the body while it reads.
    mount.on_read = [&slot](int reads) {
        if (reads == 12) {
            slot.cancel();
        }
    };
    std::optional<bool> verified;
    slot.start([&](OperationContext& ctx) { verified = run_verified_stop(ctx, clock, mount.hooks()); });
    step_until_returned(clock, slot);
    CHECK_FALSE(slot.last_failure().has_value());
    REQUIRE(verified.has_value());
    CHECK_FALSE(*verified);
    CHECK(mount.reads == 12);
    CHECK(mount.stops == 3);
}

// ── Slew deadline and MoveAxis cap ────────────────────────────────────────────────────────────────────────────

TEST_CASE("slew_time_budget - 2 x distance / rate + 10 s, capped at 300 s", "[motion-guards]") {
    CHECK(slew_time_budget(10.0, 2.0) == 20s);
    CHECK(slew_time_budget(0.0, 2.0) == 10s);
    CHECK(slew_time_budget(145.0, 1.0) == 300s);
    CHECK(slew_time_budget(144.5, 1.0) == 299s);
    CHECK(slew_time_budget(145.5, 1.0) == 300s);
    CHECK(slew_time_budget(180.0, 0.01) == 300s);
}

TEST_CASE("slew_time_budget - an unknown, zero, negative or non-finite rate gives the 300 s cap", "[motion-guards]") {
    CHECK(slew_time_budget(10.0, std::nullopt) == kMaxSlewDuration);
    CHECK(slew_time_budget(10.0, 0.0) == 300s);
    CHECK(slew_time_budget(10.0, -1.0) == 300s);
    CHECK(slew_time_budget(10.0, std::nan("")) == 300s);
    CHECK(slew_time_budget(10.0, std::numeric_limits<double>::infinity()) == 300s);
    CHECK(slew_time_budget(std::nan(""), 2.0) == 300s);
    CHECK(slew_time_budget(-10.0, 2.0) == 300s);
}

TEST_CASE("validate_move_axis_time_limit - 5 to 300 s, else InvalidValue", "[motion-guards]") {
    CHECK(kMaxMoveAxisDuration == 60s);
    CHECK(validate_move_axis_time_limit(5.0) == 5s);
    CHECK(validate_move_axis_time_limit(60.0) == 60s);
    CHECK(validate_move_axis_time_limit(300.0) == 300s);
    for (const double bad : {4.999, 300.001, 0.0, -60.0, std::nan(""), std::numeric_limits<double>::infinity()}) {
        CAPTURE(bad);
        alpacacore::test::require_alpaca_error([bad] { validate_move_axis_time_limit(bad); },
                                               AlpacaError::InvalidValue);
    }
}

namespace {

// A timed motion polled every 1 ms in a slot: the body runs enforce_motion_deadline() each poll. Advances virtual
// time to 1 ms before the deadline (nothing sent), then to the deadline, then steps the stop through. Returns the
// slot's kept failure.
std::optional<std::string> run_deadline(FakeTaskClock& clock, ScriptedMount& mount, std::chrono::nanoseconds budget,
                                        const std::string& expired_text) {
    HoldWindow deadline;
    deadline.arm(clock.now(), budget);
    const auto hooks = mount.hooks();
    OperationGeneration generation;
    AsyncOperation slot("motion-guards-test", generation, clock);
    slot.start([&](OperationContext& ctx) {
        while (enforce_motion_deadline(ctx, clock, deadline, hooks, expired_text)) {
            if (!ctx.wait_for(1ms)) {
                return;
            }
        }
    });
    REQUIRE(clock.wait_for_waiters(1, 2s));
    clock.advance(budget - 1ms);
    REQUIRE(clock.wait_for_woken_settled(2s));
    REQUIRE(clock.wait_for_waiters(1, 2s));
    CHECK(mount.stops == 0);
    clock.advance(1ms);
    REQUIRE(clock.wait_for_woken_settled(2s));
    CHECK(mount.stops == 1);
    step_until_returned(clock, slot);
    return slot.last_failure();
}

}  // namespace

TEST_CASE("enforce_motion_deadline - a slew past its deadline is stopped, verified and raises", "[motion-guards]") {
    FakeTaskClock clock;
    ScriptedMount mount{clock};
    const auto failure =
        run_deadline(clock, mount, slew_time_budget(10.0, 2.0), "SlewToCoordinatesAsync: the slew ran past 20 s");
    REQUIRE(failure.has_value());
    CHECK(*failure == "SlewToCoordinatesAsync: the slew ran past 20 s");
    CHECK(mount.stops == 1);
}

TEST_CASE("enforce_motion_deadline - a slew past its deadline whose stop does not verify raises the AbortSlew text",
          "[motion-guards]") {
    FakeTaskClock clock;
    ScriptedMount mount{clock};
    mount.moving = [](int) { return true; };
    const auto failure = run_deadline(clock, mount, kMaxSlewDuration, "the slew ran past 300 s");
    REQUIRE(failure.has_value());
    CHECK(*failure == kStopNotVerifiedText);
    CHECK(mount.stops == 3);
}

TEST_CASE("enforce_motion_deadline - a MoveAxis past its 60 s cap is stopped, verified and raises", "[motion-guards]") {
    FakeTaskClock clock;
    ScriptedMount mount{clock};
    const auto failure = run_deadline(clock, mount, kMaxMoveAxisDuration, "MoveAxis ran past its 60 s limit");
    REQUIRE(failure.has_value());
    CHECK(*failure == "MoveAxis ran past its 60 s limit");
    CHECK(mount.stops == 1);
}

TEST_CASE("enforce_motion_deadline - a MoveAxis past its cap whose stop does not verify raises the AbortSlew text",
          "[motion-guards]") {
    FakeTaskClock clock;
    ScriptedMount mount{clock};
    mount.moving = [](int) { return true; };
    const auto failure = run_deadline(clock, mount, validate_move_axis_time_limit(5.0), "MoveAxis ran past 5 s");
    REQUIRE(failure.has_value());
    CHECK(*failure == kStopNotVerifiedText);
    CHECK(mount.stops == 3);
}

// ── A timed motion's own slot body: run_motion_deadline ──────────────────────────────────────────────────────

// #2651: the MoveAxis cap of every mount runs in a slot of its own, one body per MoveAxis, through one shared body.
// Falsified by: a body that sends its stop before the deadline, or one that raises without the verified stop.
TEST_CASE("run_motion_deadline - waits until the deadline, then stops, verifies and raises", "[motion-guards]") {
    FakeTaskClock clock;
    ScriptedMount mount{clock};
    HoldWindow deadline;
    deadline.arm(clock.now(), kMaxMoveAxisDuration);
    const auto hooks = mount.hooks();
    OperationGeneration generation;
    AsyncOperation slot("motion-guards-test", generation, clock);
    slot.start([&](OperationContext& ctx) {
        run_motion_deadline(ctx, clock, deadline, hooks, "MoveAxis on axis 0 ran 60 s, the longest allowed");
    });
    REQUIRE(clock.wait_for_waiters(1, 2s));
    clock.advance(kMaxMoveAxisDuration - 1ms);
    REQUIRE(clock.wait_for_woken_settled(2s));
    REQUIRE(clock.wait_for_waiters(1, 2s));
    CHECK(mount.stops == 0);
    clock.advance(1ms);
    REQUIRE(clock.wait_for_woken_settled(2s));
    CHECK(mount.stops == 1);
    step_until_returned(clock, slot);
    REQUIRE(slot.last_failure().has_value());
    CHECK(*slot.last_failure() == "MoveAxis on axis 0 ran 60 s, the longest allowed");
    CHECK(mount.stops == 1);
}

// Falsified by: a body that sends its stop at the deadline after MoveAxis(axis, 0), AbortSlew or a disconnect cancelled
// it, so a stop reaches a mount that a newer command owns.
TEST_CASE("run_motion_deadline - a body cancelled before its deadline sends nothing and raises nothing",
          "[motion-guards]") {
    FakeTaskClock clock;
    ScriptedMount mount{clock};
    HoldWindow deadline;
    deadline.arm(clock.now(), kMaxMoveAxisDuration);
    const auto hooks = mount.hooks();
    OperationGeneration generation;
    AsyncOperation slot("motion-guards-test", generation, clock);
    slot.start([&](OperationContext& ctx) { run_motion_deadline(ctx, clock, deadline, hooks, "expired"); });
    REQUIRE(clock.wait_for_waiters(1, 2s));
    clock.advance(30s);
    REQUIRE(clock.wait_for_woken_settled(2s));
    slot.cancel();
    clock.advance(kMaxMoveAxisDuration);
    slot.cancel_all_and_join();
    CHECK(mount.stops == 0);
    CHECK_FALSE(slot.last_failure().has_value());
}

// Falsified by: a body that waits on the clock through a cancel (clock.sleep_for, or ctx.wait_for with its result
// ignored), so Disconnect's join blocks until the 60 s deadline and each renewal leaves a stale body asleep, until the
// slot refuses a start (decision 0006, stale bodies). The case advances no virtual time before it checks the return.
TEST_CASE("run_motion_deadline - a cancel ends the waiting body with no clock advance", "[motion-guards]") {
    FakeTaskClock clock;
    ScriptedMount mount{clock};
    HoldWindow deadline;
    deadline.arm(clock.now(), kMaxMoveAxisDuration);
    const auto hooks = mount.hooks();
    OperationGeneration generation;
    AsyncOperation slot("motion-guards-test", generation, clock);
    std::atomic<bool> returned{false};
    slot.start([&](OperationContext& ctx) {
        run_motion_deadline(ctx, clock, deadline, hooks, "expired");
        returned = true;
    });
    REQUIRE(clock.wait_for_waiters(1, 2s));
    slot.cancel();
    const bool ended = alpacacore::test::wait_until([&] { return returned.load(); }, 2s);
    clock.advance(kMaxMoveAxisDuration);  // lets a body that slept through the cancel finish, so the join cannot hang
    slot.cancel_all_and_join();
    CHECK(ended);
    CHECK(mount.stops == 0);
    CHECK_FALSE(slot.last_failure().has_value());
}

// Falsified by: a renewal (a new non-zero MoveAxis starts a new body with a new deadline) that leaves the old body's
// deadline armed, so a renewed MoveAxis is stopped 60 s after the first call instead of the last.
TEST_CASE("run_motion_deadline - a renewal supersedes the waiting body, and only the new deadline stops the mount",
          "[motion-guards]") {
    FakeTaskClock clock;
    ScriptedMount mount{clock};
    const auto hooks = mount.hooks();
    OperationGeneration generation;
    AsyncOperation slot("motion-guards-test", generation, clock);
    std::atomic<int> returned{0};
    const auto start_move = [&] {
        HoldWindow deadline;
        deadline.arm(clock.now(), kMaxMoveAxisDuration);
        slot.start([&clock, &hooks, &returned, deadline](OperationContext& ctx) {
            run_motion_deadline(ctx, clock, deadline, hooks, "renewed MoveAxis ran 60 s");
            ++returned;
        });
    };
    start_move();
    REQUIRE(clock.wait_for_waiters(1, 2s));
    clock.advance(40s);
    REQUIRE(clock.wait_for_woken_settled(2s));
    start_move();  // the renewal at 40 s
    // The superseded body wakes from the supersede, not from the clock: no virtual time passes here.
    CHECK(alpacacore::test::wait_until([&] { return returned.load() == 1; }, 2s));
    REQUIRE(clock.wait_for_waiters(1, 2s));
    clock.advance(21s);  // 61 s: the first deadline has passed
    REQUIRE(clock.wait_for_woken_settled(2s));
    REQUIRE(clock.wait_for_waiters(1, 2s));
    CHECK(mount.stops == 0);
    clock.advance(39s);  // 100 s: the renewal's deadline
    REQUIRE(clock.wait_for_woken_settled(2s));
    CHECK(mount.stops == 1);
    step_until_returned(clock, slot);
    REQUIRE(slot.last_failure().has_value());
    CHECK(*slot.last_failure() == "renewed MoveAxis ran 60 s");
}

// Falsified by: a body that sends its stop after another motion command claimed the mount by bumping the shared
// generation (decision 0006 rule 3: a slew supersedes the MoveAxis without a join).
TEST_CASE("run_motion_deadline - a body superseded through the shared generation sends nothing at its deadline",
          "[motion-guards]") {
    FakeTaskClock clock;
    ScriptedMount mount{clock};
    HoldWindow deadline;
    deadline.arm(clock.now(), kMaxMoveAxisDuration);
    const auto hooks = mount.hooks();
    OperationGeneration generation;
    AsyncOperation slot("motion-guards-test", generation, clock);
    slot.start([&](OperationContext& ctx) { run_motion_deadline(ctx, clock, deadline, hooks, "expired"); });
    REQUIRE(clock.wait_for_waiters(1, 2s));
    generation.bump();  // a slew claims the mount; a bump elsewhere does not wake the body
    clock.advance(kMaxMoveAxisDuration);
    REQUIRE(clock.wait_for_woken_settled(2s));
    slot.cancel_all_and_join();
    CHECK(mount.stops == 0);
    CHECK_FALSE(slot.last_failure().has_value());
}

// ── Landing gate ──────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("LandingGate - landed only after two reads 500 ms apart agree within 30 arcsec", "[motion-guards]") {
    LandingGate gate(MountPosition{6.0, 20.0}, at(0ms));
    CHECK(gate.feed(read_at(100ms, 6.0, 20.0)) == Landing::Settling);
    CHECK(gate.feed(read_at(599ms, 6.0, 20.0)) == Landing::Settling);
    // 100 arcsec off the target is a landing: refining it is the driver's business, a far miss starts above 600.
    CHECK(gate.feed(read_at(600ms, 6.0, 20.0 + 100 * kArcsecToDegrees)) == Landing::Settling);
    CHECK(gate.feed(read_at(1099ms, 6.0, 20.0 + 110 * kArcsecToDegrees)) == Landing::Settling);
    CHECK(gate.feed(read_at(1100ms, 6.0, 20.0 + 110 * kArcsecToDegrees)) == Landing::Landed);
}

TEST_CASE("LandingGate - a still mount more than 600 arcsec off on the sky is a far miss", "[motion-guards]") {
    const double ra_arcsec_hours = 1.0 / 15.0 / 3600.0;
    const double cos_dec_80 = 0.17364817766693;
    SECTION("Dec 600.1 arcsec off") {
        LandingGate gate(MountPosition{6.0, 20.0}, at(0ms));
        CHECK(gate.feed(read_at(0ms, 6.0, 20.0 + 600.1 * kArcsecToDegrees)) == Landing::Settling);
        CHECK(gate.feed(read_at(500ms, 6.0, 20.0 + 600.1 * kArcsecToDegrees)) == Landing::FarMiss);
    }
    SECTION("Dec 599.9 arcsec off lands") {
        LandingGate gate(MountPosition{6.0, 20.0}, at(0ms));
        CHECK(gate.feed(read_at(0ms, 6.0, 20.0 - 599.9 * kArcsecToDegrees)) == Landing::Settling);
        CHECK(gate.feed(read_at(500ms, 6.0, 20.0 - 599.9 * kArcsecToDegrees)) == Landing::Landed);
    }
    SECTION("RA 600.1 arcsec off on the sky across 0 h at Dec 80") {
        LandingGate gate(MountPosition{0.0, 80.0}, at(0ms));
        const double ra = 24.0 - 600.1 / cos_dec_80 * ra_arcsec_hours;
        CHECK(gate.feed(read_at(0ms, ra, 80.0)) == Landing::Settling);
        CHECK(gate.feed(read_at(500ms, ra, 80.0)) == Landing::FarMiss);
    }
    SECTION("RA 599.9 arcsec off on the sky at Dec 80 lands: 3455 arcsec of RA angle (#4147)") {
        LandingGate gate(MountPosition{0.0, 80.0}, at(0ms));
        const double ra = 599.9 / cos_dec_80 * ra_arcsec_hours;
        CHECK(gate.feed(read_at(0ms, ra, 80.0)) == Landing::Settling);
        CHECK(gate.feed(read_at(500ms, ra, 80.0)) == Landing::Landed);
    }
    SECTION("500 arcsec off in RA and in Dec is 707 in total") {
        LandingGate gate(MountPosition{6.0, 0.0}, at(0ms));
        const double ra = 6.0 + 500.0 * ra_arcsec_hours;
        CHECK(gate.feed(read_at(0ms, ra, 500.0 * kArcsecToDegrees)) == Landing::Settling);
        CHECK(gate.feed(read_at(500ms, ra, 500.0 * kArcsecToDegrees)) == Landing::FarMiss);
    }
}

// #4147: the still check reads the angle of the axis, not the distance on the sky. At Dec 89.9 an RA axis at 4 deg/s
// moves the pointing about 13 arcsec in 500 ms, which is inside the still tolerance.
// Falsified by: StillnessCheck::feed() comparing the reads with landing_miss_arcsec().
TEST_CASE("StillnessCheck - an RA axis that turns near the pole is never still (#4147)", "[motion-guards]") {
    const double step_hours = 2.0 / 15.0;  // 2 degrees each 500 ms
    REQUIRE(landing_miss_arcsec({step_hours, 89.9}, {0.0, 89.9}) < kStillToleranceArcsec);
    StillnessCheck still(at(0ms));
    LandingGate gate(MountPosition{0.0, 89.9}, at(0ms));
    for (int i = 0; i < 20; ++i) {
        CAPTURE(i);
        const auto reading = read_at(std::chrono::milliseconds(500 * i), step_hours * i, 89.9);
        CHECK_FALSE(still.feed(reading));
        CHECK(gate.feed(reading) == Landing::Settling);
    }
}

// Falsified by: axis_movement_arcsec() returning the NaN that std::max keeps, so `NaN > tolerance` is false and a NaN
// or infinite position reads as still and on target (#2464).
TEST_CASE("LandingGate - a non-finite position is never still and never lands", "[motion-guards]") {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    SECTION("axis_movement_arcsec is +inf") {
        CHECK(std::isinf(axis_movement_arcsec(MountPosition{nan, 20.0}, MountPosition{6.0, 20.0})));
        CHECK(std::isinf(axis_movement_arcsec(MountPosition{6.0, nan}, MountPosition{6.0, 20.0})));
        CHECK(std::isinf(axis_movement_arcsec(MountPosition{6.0, 20.0}, MountPosition{inf, 20.0})));
    }
    SECTION("landing_miss_arcsec is far past every limit") {
        CHECK(landing_miss_arcsec(MountPosition{nan, 20.0}, MountPosition{6.0, 20.0}) > kLandingFarMissArcsec);
        CHECK(landing_miss_arcsec(MountPosition{6.0, 20.0}, MountPosition{6.0, inf}) > kLandingFarMissArcsec);
    }
    SECTION("NaN Dec") {
        LandingGate gate(MountPosition{6.0, 20.0}, at(0ms));
        CHECK(gate.feed(read_at(0ms, 6.0, nan)) == Landing::Settling);
        CHECK(gate.feed(read_at(500ms, 6.0, nan)) == Landing::Settling);
        CHECK(gate.feed(read_at(1000ms, 6.0, nan)) == Landing::Settling);
    }
    SECTION("NaN RA") {
        LandingGate gate(MountPosition{6.0, 20.0}, at(0ms));
        CHECK(gate.feed(read_at(0ms, nan, 20.0)) == Landing::Settling);
        CHECK(gate.feed(read_at(500ms, nan, 20.0)) == Landing::Settling);
    }
    SECTION("a still mount on target after NaN reads still lands") {
        LandingGate gate(MountPosition{6.0, 20.0}, at(0ms));
        CHECK(gate.feed(read_at(0ms, 6.0, nan)) == Landing::Settling);
        CHECK(gate.feed(read_at(100ms, 6.0, 20.0)) == Landing::Settling);
        CHECK(gate.feed(read_at(600ms, 6.0, 20.0)) == Landing::Landed);
    }
}

TEST_CASE("LandingGate - status stopped 4.7 deg off and still moving, then settling on target, lands",
          "[motion-guards]") {
    // #2396 rig evidence (HAE29C over USB): the status read stopped while Dec was still 4.7 deg from the target, and
    // the mount arrived about 1.6 s later. The gate is fed from the status-stop on; it must never call that a miss.
    LandingGate gate(MountPosition{6.0, 20.0}, at(0ms));
    const double offsets[] = {4.7, 3.2, 1.8, 0.6, 0.05, 0.0, 0.0, 0.0};
    Landing last = Landing::Settling;
    for (int i = 0; i < 8; ++i) {
        const auto t = std::chrono::milliseconds(250 * i);
        last = gate.feed(read_at(t, 6.0, 20.0 + offsets[i]));
        CAPTURE(i);
        CHECK(last != Landing::FarMiss);
    }
    CHECK(last == Landing::Landed);
}

TEST_CASE("LandingGate - failed and stale reads keep it settling", "[motion-guards]") {
    LandingGate gate(MountPosition{6.0, 20.0}, at(1000ms));
    CHECK(gate.feed(read_at(200ms, 6.0, 20.0)) == Landing::Settling);
    CHECK(gate.feed(read_at(900ms, 6.0, 20.0)) == Landing::Settling);
    CHECK(gate.feed(std::nullopt) == Landing::Settling);
    CHECK(gate.feed(read_at(1000ms, 6.0, 20.0)) == Landing::Settling);
    CHECK(gate.feed(std::nullopt) == Landing::Settling);
    CHECK(gate.feed(read_at(1500ms, 6.0, 20.0)) == Landing::Landed);
}

// ── Sync bound ────────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("validate_max_sync_offset_degrees - 1 to 30 degrees, else InvalidValue", "[motion-guards]") {
    CHECK(kMaxSyncOffsetDegrees == 5.0);
    CHECK(validate_max_sync_offset_degrees(1.0) == 1.0);
    CHECK(validate_max_sync_offset_degrees(30.0) == 30.0);
    for (const double bad : {0.999, 30.001, 0.0, -5.0, std::nan(""), std::numeric_limits<double>::infinity()}) {
        CAPTURE(bad);
        alpacacore::test::require_alpaca_error([bad] { validate_max_sync_offset_degrees(bad); },
                                               AlpacaError::InvalidValue);
    }
}

TEST_CASE("check_sync_bound - accepts a sync exactly at each limit", "[motion-guards]") {
    // 5 deg in Dec.
    CHECK_NOTHROW(
        check_sync_bound("SyncToCoordinates", MountPosition{0.0, 0.0}, MountPosition{0.0, 5.0}, kMaxSyncOffsetDegrees));
    // 20 min of RA at Dec 60 is about 2.5 deg on the sky.
    CHECK_NOTHROW(check_sync_bound("SyncToCoordinates", MountPosition{0.0, 60.0}, MountPosition{20.0 / 60.0, 60.0},
                                   kMaxSyncOffsetDegrees));
    // 12 min the short way round 0 h.
    CHECK_NOTHROW(check_sync_bound("SyncToCoordinates", MountPosition{23.9, 60.0}, MountPosition{0.1, 60.0},
                                   kMaxSyncOffsetDegrees));
    // An offset model that lands exactly on a pole.
    CHECK_NOTHROW(check_sync_bound("SyncToCoordinates", MountPosition{0.0, 87.0}, MountPosition{0.0, 89.0},
                                   kMaxSyncOffsetDegrees, 90.0));
    CHECK_NOTHROW(check_sync_bound("SyncToCoordinates", MountPosition{0.0, -87.0}, MountPosition{0.0, -89.0},
                                   kMaxSyncOffsetDegrees, -90.0));
}

TEST_CASE("check_sync_bound - refuses a sync past any limit with InvalidValue", "[motion-guards]") {
    using alpacacore::test::alpaca_error_message;
    const auto separation = alpaca_error_message(
        [] {
            check_sync_bound("SyncToCoordinates", MountPosition{0.0, 0.0}, MountPosition{0.0, 5.01},
                             kMaxSyncOffsetDegrees);
        },
        AlpacaError::InvalidValue);
    CHECK(separation ==
          "SyncToCoordinates: the sync would move the pointing by 5.01 degrees, more than the 5.00 "
          "degree limit");
    const auto dec = alpaca_error_message(
        [] {
            check_sync_bound("SyncToCoordinates", MountPosition{0.0, 87.0}, MountPosition{0.0, 89.0},
                             kMaxSyncOffsetDegrees, -90.01);
        },
        AlpacaError::InvalidValue);
    CHECK(dec == "SyncToCoordinates: the sync would put Declination at -90.01 degrees, beyond +/-90");
    alpacacore::test::require_alpaca_error(
        [] {
            check_sync_bound("SyncToCoordinates", MountPosition{0.0, 87.0}, MountPosition{0.0, 89.0},
                             kMaxSyncOffsetDegrees, 90.01);
        },
        AlpacaError::InvalidValue);
}

TEST_CASE("check_sync_bound - only the angle on the sky counts, at every declination", "[motion-guards]") {
    // 1 h of RA at Dec 89 is about 15 arcmin on the sky: a small sync near the pole is accepted.
    CHECK_NOTHROW(check_sync_bound("SyncToCoordinates", MountPosition{0.0, 89.0}, MountPosition{1.0, 89.0},
                                   kMaxSyncOffsetDegrees));
    // At the pole RA is undefined (the CGX home at Dec +90): a target 3 deg away is accepted at any RA.
    CHECK_NOTHROW(check_sync_bound("SyncToCoordinates", MountPosition{0.0, 90.0}, MountPosition{6.0, 87.0},
                                   kMaxSyncOffsetDegrees));
    alpacacore::test::require_alpaca_error(
        [] {
            check_sync_bound("SyncToCoordinates", MountPosition{0.0, 90.0}, MountPosition{12.0, 84.9},
                             kMaxSyncOffsetDegrees);
        },
        AlpacaError::InvalidValue);
    // 21 min of RA on the equator is 5.25 deg on the sky: refused by the same angle.
    const auto equator = alpacacore::test::alpaca_error_message(
        [] {
            check_sync_bound("SyncToTarget", MountPosition{0.0, 0.0}, MountPosition{21.0 / 60.0, 0.0},
                             kMaxSyncOffsetDegrees);
        },
        AlpacaError::InvalidValue);
    CHECK(equator == "SyncToTarget: the sync would move the pointing by 5.25 degrees, more than the 5.00 degree limit");
}

TEST_CASE("check_sync_bound - the offset limit is the caller's configured value", "[motion-guards]") {
    alpacacore::test::require_alpaca_error(
        [] { check_sync_bound("SyncToCoordinates", MountPosition{1.0, 10.0}, MountPosition{1.0, 11.5}, 1.0); },
        AlpacaError::InvalidValue);
    CHECK_NOTHROW(check_sync_bound("SyncToCoordinates", MountPosition{1.0, 10.0}, MountPosition{1.0, 35.0}, 30.0));
}

TEST_CASE("check_sync_bound - a position that is not a number is refused", "[motion-guards]") {
    const double nan = std::nan("");
    alpacacore::test::require_alpaca_error(
        [nan] { check_sync_bound("SyncToCoordinates", MountPosition{nan, 10.0}, MountPosition{1.0, 10.0}, 5.0); },
        AlpacaError::InvalidValue);
    alpacacore::test::require_alpaca_error(
        [nan] { check_sync_bound("SyncToCoordinates", MountPosition{1.0, nan}, MountPosition{1.0, 10.0}, 5.0); },
        AlpacaError::InvalidValue);
    alpacacore::test::require_alpaca_error(
        [nan] { check_sync_bound("SyncToCoordinates", MountPosition{1.0, 10.0}, MountPosition{1.0, 10.0}, 5.0, nan); },
        AlpacaError::InvalidValue);
}

// ── Relink stop ───────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("RelinkMotionStop - a loss during a GoTo or MoveAxis owes one stop until it is sent", "[motion-guards]") {
    RelinkMotionStop relink;
    CHECK_FALSE(relink.stop_owed());
    relink.note_link_lost(false);
    CHECK_FALSE(relink.stop_owed());
    relink.note_link_lost(true);
    CHECK(relink.stop_owed());
    // A second loss while the stop is still owed (the first relink failed) keeps it owed.
    relink.note_link_lost(false);
    CHECK(relink.stop_owed());
    // Connect reads it as often as it asks, and a Disconnect calls nothing on it: only the sent stop clears it.
    CHECK(relink.stop_owed());
    relink.stop_sent();
    CHECK_FALSE(relink.stop_owed());
}

TEST_CASE("RelinkMotionStop - a stop that is not verified is owed without a lost link", "[motion-guards]") {
    RelinkMotionStop relink;
    relink.owe();
    CHECK(relink.stop_owed());
    relink.note_link_lost(false);
    CHECK(relink.stop_owed());
    relink.stop_sent();
    CHECK_FALSE(relink.stop_owed());
}

TEST_CASE("RelinkMotionStop - polls after the stop that show the mount at rest end it", "[motion-guards]") {
    using namespace std::chrono_literals;
    const MotionTime sent{10s};
    const MountPosition here{5.0, 20.0};
    const MountPosition there{5.0, 21.0};
    RelinkMotionStop relink;
    relink.owe(sent);
    relink.note_poll(false, here, sent - 1s);  // from before the stop
    relink.note_poll(false, here, sent);
    CHECK(relink.stop_owed());
    relink.note_poll(false, there, sent + 1s);  // it still moves
    CHECK(relink.stop_owed());
    relink.note_poll(true, there, sent + 2s);  // the mount says so
    CHECK(relink.stop_owed());
    relink.note_poll(false, there, sent + 3s);
    CHECK_FALSE(relink.stop_owed());
    relink.note_poll(false, there, sent + 4s);
    CHECK_FALSE(relink.stop_owed());
}

TEST_CASE("send_new_motion - only a motion that was refused or never went out keeps the older stop (#4029)",
          "[motion-guards]") {
    const alpacacore::AlpacaException refused("refused", alpacacore::AlpacaError::InvalidOperation);
    int ended = 0;
    const auto end_owed_stop = [&] { ++ended; };
    alpacacore::util::send_new_motion([] {}, end_owed_stop);
    CHECK(ended == 1);
    CHECK_THROWS_AS(alpacacore::util::send_new_motion([&] { throw refused; }, end_owed_stop),
                    alpacacore::AlpacaException);
    CHECK(ended == 1);
    alpacacore::test::require_alpaca_error(
        [&] {
            alpacacore::util::send_new_motion([&] { throw alpacacore::util::CommandUnanswered(refused); },
                                              end_owed_stop);
        },
        alpacacore::AlpacaError::InvalidOperation);
    CHECK(ended == 2);
}

TEST_CASE("RelinkMotionStop - no poll ends a stop that did not go out", "[motion-guards]") {
    using namespace std::chrono_literals;
    const MountPosition here{5.0, 20.0};
    RelinkMotionStop relink;
    relink.owe(MotionTime{1s});
    SECTION("a later stop failed") { relink.owe(); }
    SECTION("the link was lost during a later motion") {
        relink.stop_sent();
        relink.note_link_lost(true);
    }
    for (auto t = 2s; t < 10s; t += 1s) relink.note_poll(false, here, MotionTime{t});
    CHECK(relink.stop_owed());
}

// ── AbortSlew racing a slew-deadline expiry ───────────────────────────────────────────────────────────────────

// Tagged [stress-guard], not [stress]: this file is in the unconditional TEST_SOURCES and is not a vendor driver
// registration (scripts/check_stress_registration.py rules 2 and 3); the sanitizers-tsan job runs "[stress-guard]"
// under ThreadSanitizer. A slot body polls a slew deadline (enforce_motion_deadline) and, once it has passed, runs the
// verified stop; an AbortSlew on the test thread cancels the slot under a stand-in for the driver mutex_ and sends its
// own stop over a stand-in for the I/O lock. In the gated rounds the body's first stop blocks on a latch until the
// AbortSlew has run, so the AbortSlew provably lands while the deadline body is inside its stop; the ungated rounds
// let the two race freely. Either way the deadline body sends at most one stop (exactly one in the gated rounds; none
// when the cancel lands before it) and keeps no error: the canceller owns the mount (decision 0006 rule 6).
TEST_CASE("enforce_motion_deadline - an AbortSlew racing the deadline expiry leaves one owner of the stop",
          "[motion-guards][stress-guard]") {
    for (int round = 0; round < 100; ++round) {
        const bool gated = round % 2 == 0;
        CAPTURE(round, gated);
        FakeTaskClock clock;
        std::mutex driver;  // the driver's state mutex_
        std::mutex wire;    // the per-link I/O lock
        std::atomic<int> body_stops{0};
        std::atomic<int> abort_stops{0};
        std::atomic<int> reads{0};
        alpacacore::test::Latch in_stop;
        const auto send_on_wire = [&wire](std::atomic<int>& count) {
            const std::lock_guard<std::mutex> lock(wire);
            ++count;
        };
        const StopVerifyHooks hooks{
            [&] {
                if (gated && body_stops == 0) {
                    in_stop.block();
                }
                send_on_wire(body_stops);
            },
            [&]() -> std::optional<MotionStatusReading> {
                const std::lock_guard<std::mutex> lock(driver);
                ++reads;
                return MotionStatusReading{false, clock.now()};
            },
            [&]() -> std::optional<PositionReading> {
                const std::lock_guard<std::mutex> lock(driver);
                return PositionReading{MountPosition{1.0, 10.0}, clock.now()};
            },
        };
        HoldWindow deadline;
        deadline.arm(clock.now(), slew_time_budget(1.0, 1.0));
        OperationGeneration generation;
        AsyncOperation slot("motion-guards-stress", generation, clock);
        slot.start([&](OperationContext& ctx) {
            while (enforce_motion_deadline(ctx, clock, deadline, hooks, "the slew ran past 12 s")) {
                if (!ctx.wait_for(kStopVerifyPollInterval)) {
                    return;
                }
            }
        });
        REQUIRE(clock.wait_for_waiters(1, 2s));
        clock.advance(12s);
        if (gated) {
            REQUIRE(in_stop.wait_entered());
        }
        {
            const std::lock_guard<std::mutex> lock(driver);
            slot.cancel();
        }
        send_on_wire(abort_stops);
        in_stop.release();
        slot.cancel_all_and_join();
        CHECK_FALSE(slot.last_failure().has_value());
        CHECK(abort_stops == 1);
        CHECK(body_stops <= 1);
        // A cancelled stop reads nothing more. In the ungated rounds this also holds only because the fake clock never
        // advances during the stop's kStopVerifyPollInterval wait, so the cancel always lands before a first poll.
        CHECK(reads == 0);
        if (gated) {
            CHECK(body_stops == 1);
        }
    }
}

// ── open-astro#2896: the shared Park flow (util/park_slew.h), run directly in a slot on the fake clock ─────────────
namespace {

using alpacacore::util::ParkSlewHooks;
using alpacacore::util::run_park_slew;

// What the hooks of one park saw. `superseded_after` names the hook after which superseded() turns true.
struct ParkRecord {
    std::vector<std::string> calls;
    std::string failure;
    std::string superseded_after;
    int polls = 0;
    bool done(const std::string& call) const { return std::find(calls.begin(), calls.end(), call) != calls.end(); }
};

// Hooks for a mount that ends its GOTO at once and lands on target; a case replaces the ones it scripts.
ParkSlewHooks park_hooks(ParkRecord& r) {
    ParkSlewHooks h;
    h.still_parking = [] { return true; };
    h.superseded = [&r] { return !r.superseded_after.empty() && r.done(r.superseded_after); };
    h.abandon = [&r] { r.calls.emplace_back("abandon"); };
    h.dispatch = [&r] { r.calls.emplace_back("dispatch"); };
    h.poll_slewing = [&r] {
        ++r.polls;
        return false;
    };
    h.stop_tracking = [&r] { r.calls.emplace_back("stop_tracking"); };
    h.fail = [&r](const std::string& why) {
        r.calls.emplace_back("fail");
        r.failure = why;
    };
    h.verify_at_target = [&r] {
        r.calls.emplace_back("verify");
        return std::string();
    };
    h.complete = [&r] { r.calls.emplace_back("complete"); };
    return h;
}

// Runs one park body in a slot, the driver mutex held around it, stepping virtual time 250 ms (the poll) per wait.
void run_park(FakeTaskClock& clock, int settle_seconds, const ParkSlewHooks& hooks) {
    OperationGeneration generation;
    AsyncOperation slot("park-slew-test", generation, clock);
    std::mutex mutex;
    slot.start([&](OperationContext& ctx) {
        std::unique_lock<std::mutex> lock(mutex);
        run_park_slew(ctx, lock, clock, settle_seconds, hooks);
    });
    step_until_returned(clock, slot, 250ms);
}

}  // namespace

TEST_CASE("run_park_slew - a hook that throws fails the park and names its step", "[motion-guards][park-slew]") {
    struct Step {
        const char* hook;
        bool std_exception;
        const char* failure;
    };
    for (const Step& step : {Step{"dispatch", false, "Park slew dispatch failed with unknown exception"},
                             Step{"poll", false, "Park slew status polling failed: unknown exception"},
                             Step{"stop_tracking", false, "Park: stopping tracking failed with unknown exception"},
                             Step{"verify", true, "Park: position check failed: encoder read failed"},
                             Step{"verify", false, "Park: position check failed with unknown exception"}}) {
        CAPTURE(step.hook, step.std_exception);
        FakeTaskClock clock;
        ParkRecord r;
        ParkSlewHooks h = park_hooks(r);
        const auto thrower = [&step] {
            if (step.std_exception) throw std::runtime_error("encoder read failed");
            throw 2896;
        };
        const std::string hook = step.hook;
        if (hook == "dispatch") h.dispatch = thrower;
        if (hook == "poll")
            h.poll_slewing = [thrower]() -> bool {
                thrower();
                return false;
            };
        if (hook == "stop_tracking") h.stop_tracking = thrower;
        if (hook == "verify")
            h.verify_at_target = [thrower]() -> std::string {
                thrower();
                return {};
            };
        run_park(clock, 0, h);
        CHECK(r.failure == step.failure);
        CHECK_FALSE(r.done("complete"));
    }
}

TEST_CASE("run_park_slew - a mount that has not reported slewing is polled through the start grace, then settles",
          "[motion-guards][park-slew]") {
    FakeTaskClock clock;
    ParkRecord r;
    ParkSlewHooks h = park_hooks(r);
    const auto start = clock.now();
    auto completed_at = start;
    h.complete = [&] {
        r.calls.emplace_back("complete");
        completed_at = clock.now();
    };
    run_park(clock, 3, h);
    CHECK(r.done("complete"));
    CHECK(r.polls >= 8);                                     // 250 ms polls until the 2 s start grace ran out
    CHECK(completed_at - start >= std::chrono::seconds(5));  // the grace, then the 3 s settle
}

TEST_CASE("run_park_slew - the target is checked before the settle time, and tracking stops after it (#4015)",
          "[motion-guards][park-slew]") {
    FakeTaskClock clock;
    ParkRecord r;
    ParkSlewHooks h = park_hooks(r);
    auto checked_at = clock.now();
    auto stopped_at = checked_at;
    h.verify_at_target = [&] {
        r.calls.emplace_back("verify");
        checked_at = clock.now();
        return std::string();
    };
    h.stop_tracking = [&] {
        r.calls.emplace_back("stop_tracking");
        stopped_at = clock.now();
    };
    run_park(clock, 30, h);
    CHECK(r.calls == std::vector<std::string>{"dispatch", "verify", "stop_tracking", "complete"});
    CHECK(stopped_at - checked_at >= 30s);
}

// A mount that went silent in the settle time must not end the Park at its position, and a client that turned tracking
// on in it leaves the position.
TEST_CASE("run_park_slew - tracking that stops on arrival is stopped again after the settle time (#4015)",
          "[motion-guards][park-slew]") {
    for (const int settle_seconds : {0, 30}) {
        for (const bool silent : {false, true}) {
            CAPTURE(settle_seconds, silent);
            FakeTaskClock clock;
            ParkRecord r;
            ParkSlewHooks h = park_hooks(r);
            h.stop_tracking_on_arrival = true;
            const auto start = clock.now();
            h.stop_tracking = [&] {
                if (!r.done("stop_tracking")) CHECK(clock.now() - start < 30s);  // before the settle time
                if (silent && r.done("stop_tracking")) throw std::runtime_error("no answer");
                r.calls.emplace_back("stop_tracking");
            };
            run_park(clock, settle_seconds, h);
            std::vector<std::string> expected{"dispatch", "stop_tracking", "verify"};
            if (settle_seconds > 0 && !silent) expected.emplace_back("stop_tracking");
            expected.emplace_back(settle_seconds > 0 && silent ? "fail" : "complete");
            CHECK(r.calls == expected);
            CHECK(r.failure == (settle_seconds > 0 && silent ? "Park: stopping tracking failed: no answer" : ""));
        }
    }
}

TEST_CASE("run_park_slew - a cancel or an unpark during the settle abandons the park", "[motion-guards][park-slew]") {
    for (const bool cancel : {true, false}) {
        CAPTURE(cancel);
        FakeTaskClock clock;
        ParkRecord r;
        ParkSlewHooks h = park_hooks(r);
        std::atomic<bool> parking{true};
        h.still_parking = [&parking] { return parking.load(); };
        h.poll_slewing = [&r] { return ++r.polls == 1; };  // one slewing report, then stopped: the settle starts
        OperationGeneration generation;
        AsyncOperation slot("park-slew-test", generation, clock);
        std::mutex mutex;
        slot.start([&](OperationContext& ctx) {
            std::unique_lock<std::mutex> lock(mutex);
            run_park_slew(ctx, lock, clock, 30, h);
        });
        // Two polls, then the body parks in its 30 s settle wait.
        for (int i = 0; i < 2; ++i) {
            REQUIRE(clock.wait_for_waiters(1, 2s));
            clock.advance(250ms);
            REQUIRE(clock.wait_for_woken_settled(2s));
        }
        REQUIRE(clock.wait_for_waiters(1, 2s));
        if (cancel) {
            slot.cancel_all_and_join();
        } else {
            parking = false;
            clock.advance(30s);
            step_until_returned(clock, slot, 250ms);
        }
        CHECK(r.done("abandon"));
        CHECK_FALSE(r.done("stop_tracking"));
        CHECK_FALSE(r.done("complete"));
    }
}

TEST_CASE("run_park_slew - a newer operation after the tracking stop or the position check gets the park",
          "[motion-guards][park-slew]") {
    for (const char* after : {"stop_tracking", "verify"}) {
        CAPTURE(after);
        FakeTaskClock clock;
        ParkRecord r;
        r.superseded_after = after;
        run_park(clock, 0, park_hooks(r));
        CHECK(r.done("abandon"));
        CHECK_FALSE(r.done("fail"));
        CHECK_FALSE(r.done("complete"));
    }
}

TEST_CASE("run_park_slew - an unpark during the last status poll leaves the park abandoned",
          "[motion-guards][park-slew]") {
    FakeTaskClock clock;
    ParkRecord r;
    auto hooks = park_hooks(r);
    bool parking = true;
    hooks.still_parking = [&] { return parking; };
    hooks.poll_slewing = [&] {
        if (++r.polls == 1) return true;
        parking = false;
        return false;
    };

    run_park(clock, 0, hooks);

    CHECK(r.polls == 2);
    CHECK(r.calls == std::vector<std::string>{"dispatch", "abandon"});
}

TEST_CASE("run_park_slew - a missed target repeats once at most", "[motion-guards][park-slew]") {
    FakeTaskClock clock;
    ParkRecord r;
    auto hooks = park_hooks(r);
    hooks.repeat_on_miss = true;
    hooks.verify_at_target = [&] {
        r.calls.emplace_back("verify");
        return "park target missed";
    };

    run_park(clock, 0, hooks);

    CHECK(r.calls == std::vector<std::string>{"dispatch", "verify", "stop_tracking", "dispatch", "verify",
                                              "stop_tracking", "fail"});
    CHECK(r.failure == "park target missed");
}

TEST_CASE("run_park_slew - a repeat refusal keeps the original miss and sends no second GOTO",
          "[motion-guards][park-slew]") {
    FakeTaskClock clock;
    ParkRecord r;
    auto hooks = park_hooks(r);
    hooks.repeat_on_miss = true;
    hooks.verify_at_target = [&] {
        r.calls.emplace_back("verify");
        return "park target missed";
    };
    hooks.repeat_allowed = [&] {
        r.calls.emplace_back("repeat_allowed");
        return false;
    };

    run_park(clock, 0, hooks);

    CHECK(r.calls == std::vector<std::string>{"dispatch", "verify", "stop_tracking", "repeat_allowed", "fail"});
    CHECK(r.failure == "park target missed; the GOTO was not repeated");
}

TEST_CASE("stop_goto_and_axes - every stop is tried and a non-std failure is reported as unknown",
          "[motion-guards][park-slew]") {
    struct Protocol {
        std::vector<std::string> sent;
        void cancel_goto() { sent.emplace_back("cancel"); }
        void move_axis_fixed_rate(int axis, int) {
            sent.emplace_back("axis" + std::to_string(axis));
            if (axis == 0) throw 2896;
        }
    } protocol;
    CHECK(alpacacore::util::stop_goto_and_axes(protocol) == "unknown exception");
    CHECK(protocol.sent == std::vector<std::string>{"cancel", "axis0", "axis1"});
}

TEST_CASE("run_verified_stop - reads and stops that throw a non-std exception count as not verified",
          "[motion-guards]") {
    FakeTaskClock clock;
    std::atomic<int> stops{0};
    StopVerifyHooks hooks{
        [&] {
            ++stops;
            throw 2896;
        },
        []() -> std::optional<MotionStatusReading> { throw 2896; },
        []() -> std::optional<PositionReading> { throw 2896; },
    };
    const auto failure = run_in_slot(clock, [&](OperationContext& ctx) { run_verified_stop(ctx, clock, hooks); });
    REQUIRE(failure.has_value());
    CHECK(*failure == kStopNotVerifiedText);
    CHECK(stops == 3);
}
