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

// util::RateOffsetModel and util::rate_offset_position() (#2241, #2923), the rate-offset model the OnStep (10.30d and
// later, #3815) and remotealpaca telescopes share. Clock-free: the cases pass the time themselves.

#include <alpacacore/util/rate_offset_model.h>

#include <chrono>
#include <cmath>

#include "catch2_compat.h"
#include "fake_task_clock.h"

using alpacacore::test::FakeTaskClock;
using alpacacore::util::rate_offset_position;
using alpacacore::util::RateOffsetAnchor;
using alpacacore::util::RateOffsetModel;
using alpacacore::util::RateOffsetRates;
using namespace std::chrono_literals;

TEST_CASE("RateOffsetModel - the position is the anchor plus the rates times the seconds since it",
          "[util][rate-offset-model]") {
    FakeTaskClock clock;
    const auto t0 = clock.now();
    const RateOffsetAnchor anchor{6.0, 30.0, t0};
    const RateOffsetRates rates{0.001, -0.01};
    const RateOffsetAnchor later = rate_offset_position(anchor, rates, t0 + 10s);
    CHECK(std::abs(later.ra_hours - 6.01) < 1e-12);
    CHECK(std::abs(later.dec_degrees - 29.9) < 1e-12);
    CHECK(later.at == t0 + 10s);
    // No motion before the anchor.
    const RateOffsetAnchor before = rate_offset_position(anchor, rates, t0 - 5s);
    CHECK(before.ra_hours == 6.0);
    CHECK(before.dec_degrees == 30.0);
}

TEST_CASE("RateOffsetModel - RA wraps past 24 hours and Dec is clamped to +/-90 degrees", "[util][rate-offset-model]") {
    FakeTaskClock clock;
    const auto t0 = clock.now();
    const RateOffsetAnchor high = rate_offset_position({23.99, 89.95, t0}, {0.002, 0.01}, t0 + 10s);
    CHECK(std::abs(high.ra_hours - 0.01) < 1e-9);
    CHECK(high.dec_degrees == 90.0);
    const RateOffsetAnchor low = rate_offset_position({0.01, -89.95, t0}, {-0.002, -0.01}, t0 + 10s);
    CHECK(std::abs(low.ra_hours - 23.99) < 1e-9);
    CHECK(low.dec_degrees == -90.0);
}

TEST_CASE("RateOffsetModel - a re-anchor holds the position from now, the floor moves, and a drop clears the anchor",
          "[util][rate-offset-model]") {
    FakeTaskClock clock;
    const auto t0 = clock.now();
    RateOffsetModel model;
    CHECK_FALSE(model.anchor().has_value());
    CHECK_FALSE(model.position({0.001, 0.0}, t0).has_value());
    CHECK_FALSE(model.predates(t0));

    // A measurement anchors the model and leaves the floor.
    model.anchor_on({6.0, 30.0, t0});
    CHECK_FALSE(model.predates(t0));
    // Before the rates change, the driver hands the position the old rates reached: held from now.
    const RateOffsetRates old_rates{0.001, 0.0};
    const auto change = t0 + 10s;
    model.reanchor(change, model.position(old_rates, change));
    REQUIRE(model.anchor().has_value());
    CHECK(std::abs(model.anchor()->ra_hours - 6.01) < 1e-12);
    CHECK(model.anchor()->at == change);
    // The floor rule: a frame sampled before the change predates it, one sampled at or after it does not.
    CHECK(model.predates(change - 1ms));
    CHECK_FALSE(model.predates(change));
    // The new rates apply from the change on only.
    const auto moved = model.position({0.0, 0.01}, change + 10s);
    REQUIRE(moved.has_value());
    CHECK(std::abs(moved->ra_hours - 6.01) < 1e-12);
    CHECK(std::abs(moved->dec_degrees - 30.1) < 1e-12);

    // A re-anchor with nothing held clears the anchor and still moves the floor.
    model.reanchor(change + 20s, std::nullopt);
    CHECK_FALSE(model.anchor().has_value());
    CHECK(model.predates(change + 19s));

    // A drop clears the anchor and moves the floor; a stop clears the anchor only.
    model.anchor_on({6.0, 30.0, change + 21s});
    model.drop(change + 30s);
    CHECK_FALSE(model.anchor().has_value());
    CHECK(model.predates(change + 29s));
    model.anchor_on({6.0, 30.0, change + 31s});
    model.stop();
    CHECK_FALSE(model.anchor().has_value());
    CHECK(model.predates(change + 29s));

    // A reset clears both.
    model.anchor_on({6.0, 30.0, change + 32s});
    model.reset();
    CHECK_FALSE(model.anchor().has_value());
    CHECK_FALSE(model.predates(t0));
}
