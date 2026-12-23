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

// util::SlewSettle (decision 0022 rule 6, #3909). The cases pass `now` themselves.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/slew_settle.h>

#include <chrono>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"

using alpacacore::test::error_code_of;
using alpacacore::test::FakeTaskClock;
using alpacacore::util::SlewSettle;
using namespace std::chrono_literals;

TEST_CASE("SlewSettle - a landing opens the window for SlewSettleTime", "[util][slew-settle]") {
    FakeTaskClock clock;
    const auto t0 = clock.now();
    SlewSettle settle;
    CHECK(settle.seconds() == 0);
    CHECK_FALSE(settle.active(t0));
    settle.landed(t0);
    CHECK_FALSE(settle.active(t0));  // no settle time set
    settle.set(5);
    CHECK(settle.seconds() == 5);
    CHECK_FALSE(settle.active(t0));  // only a landing opens it
    settle.landed(t0);
    CHECK(settle.active(t0));
    CHECK(settle.active(t0 + 4999ms));
    CHECK_FALSE(settle.active(t0 + 5s));
}

TEST_CASE("SlewSettle - clear closes the window and keeps SlewSettleTime", "[util][slew-settle]") {
    FakeTaskClock clock;
    const auto t0 = clock.now();
    SlewSettle settle;
    settle.set(5);
    settle.landed(t0);
    settle.clear();
    CHECK_FALSE(settle.active(t0));
    CHECK(settle.seconds() == 5);
}

TEST_CASE("SlewSettle - SlewSettleTime takes 0 to 300 seconds", "[util][slew-settle]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    CHECK_NOTHROW(alpacacore::util::check_slew_settle_time(0));
    CHECK_NOTHROW(alpacacore::util::check_slew_settle_time(300));
    CHECK(error_code_of([] { alpacacore::util::check_slew_settle_time(-1); }) == AlpacaError::InvalidValue);
    CHECK(error_code_of([] { alpacacore::util::check_slew_settle_time(301); }) == AlpacaError::InvalidValue);
}

TEST_CASE("SlewSettle - the wait of a synchronous slew ends at the settle time or one step after a stop",
          "[util][slew-settle]") {
    FakeTaskClock clock;
    const auto t0 = clock.now();
    const auto sleep = [&](std::chrono::milliseconds step) { clock.advance(step); };
    alpacacore::util::wait_out_slew_settle(clock, 3s, sleep, [] { return false; });
    CHECK(clock.now() - t0 == 3s);

    const auto t1 = clock.now();
    alpacacore::util::wait_out_slew_settle(clock, 300s, sleep, [&] { return clock.now() - t1 >= 1100ms; });
    CHECK(clock.now() - t1 == 1250ms);
}
