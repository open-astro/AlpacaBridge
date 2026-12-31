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

// util::ObservationAge (issues #3025 and #4327). Pure value type: the cases pass both clocks' times themselves, so a
// host clock step is one argument.

#include <alpacacore/util/observation_age.h>

#include <chrono>
#include <cmath>
#include <limits>

#include "catch2_compat.h"

using alpacacore::util::ObservationAge;
using namespace std::chrono_literals;

namespace {

constexpr double kNow = 1.8e9;  // the host clock at the start of a case, seconds since the epoch

// The two clocks of a host, `t` after the start of a case.
struct Host {
    std::chrono::seconds step{0};  // how far the host clock was stepped since the start

    ObservationAge::wall wall(std::chrono::seconds t) const {
        return ObservationAge::wall{std::chrono::seconds(1'800'000'000) + step + t};
    }
    static ObservationAge::mono mono(std::chrono::seconds t) { return ObservationAge::mono{1000s + t}; }

    ObservationAge::Stamp fetch(ObservationAge& ages, double epoch_s, std::chrono::seconds t) const {
        return ages.on_fetch(epoch_s, wall(t), mono(t));
    }
    double age(const ObservationAge::Stamp& stamp, std::chrono::seconds t) const {
        return stamp.age_s(wall(t), mono(t));
    }
};

}  // namespace

// Falsified by: AlpacaCore/include/alpacacore/util/observation_age.h on_fetch(): without its usable-time check (the
// second fetch of the time past system_clock's range reads 900 s old).
TEST_CASE("ObservationAge - a reply with no usable observation time is stamped at each fetch", "[util][weather]") {
    const Host host;
    for (const double epoch : {std::nan(""), 0.0, -5.0, 5e11, std::numeric_limits<double>::infinity()}) {
        INFO("epoch=" << epoch);
        ObservationAge ages;
        CHECK(host.age(host.fetch(ages, epoch, 0s), 10s) == 10.0);
        CHECK(host.age(host.fetch(ages, epoch, 900s), 900s) == 0.0);
    }
}

// A station that updates less often than the poll, a host clock step either way and an observation time that goes
// backwards all read the observation time on the host clock.
// Falsified by: AlpacaCore/include/alpacacore/util/observation_age.h on_fetch(): returning first_seen_ also for an
// observation time that was never ahead (after the step back the age reads 1500 s, not 1471 s).
TEST_CASE("ObservationAge - an observation time behind the host clock counts on the host clock", "[util][weather]") {
    Host host;
    ObservationAge ages;
    const double epoch = kNow - 20.5;  // read as whole seconds: 21 s ago
    CHECK(host.age(host.fetch(ages, epoch, 0s), 0s) == 21.0);
    const auto unchanged = host.fetch(ages, epoch, 600s);
    CHECK(host.age(unchanged, 600s) == 621.0);
    host.step = 3600s;
    CHECK(host.age(unchanged, 700s) == 4321.0);
    CHECK(host.age(host.fetch(ages, epoch, 900s), 900s) == 4521.0);
    host.step = -50s;
    CHECK(host.age(host.fetch(ages, epoch, 1500s), 1500s) == 1471.0);
    CHECK(host.age(host.fetch(ages, kNow - 500, 1500s), 1500s) == 1950.0);
}

// The #3025 rule for a station clock a few seconds ahead: the fetch time stands in until the host clock has passed the
// observation time, which counts from then on.
// Falsified by: AlpacaCore/include/alpacacore/util/observation_age.h on_fetch(): comparing the lead with 0.0 instead
// of kClockSkewS (the second fetch reads 10 s old, not 0).
TEST_CASE("ObservationAge - an observation time a few seconds ahead is a fresh reading", "[util][weather]") {
    const Host host;
    ObservationAge ages;
    const double epoch = kNow + ObservationAge::kClockSkewS;
    CHECK(host.age(host.fetch(ages, epoch, 0s), 5s) == 5.0);
    CHECK(host.age(host.fetch(ages, epoch, 10s), 10s) == 0.0);
    CHECK(host.age(host.fetch(ages, epoch, 900s), 900s) == 840.0);
}

// #4327: a feed that stopped serves one observation time for ever. With the host clock 10 h behind, its age counts from
// the first fetch, also over a host clock step to a still earlier time, and does not fall when the host clock passes
// the observation time.
// Falsified by: AlpacaCore/include/alpacacore/util/observation_age.h on_fetch(): assigning first_seen_ at every fetch
// (the age at 900 s reads 0).
TEST_CASE("ObservationAge - fetches of an unchanged observation time far ahead do not reset the age",
          "[util][weather]") {
    Host host;
    ObservationAge ages;
    const double epoch = kNow + 36000;
    CHECK(host.age(host.fetch(ages, epoch, 0s), 0s) == 0.0);
    CHECK(host.age(host.fetch(ages, epoch, 900s), 900s) == 900.0);
    (void)host.fetch(ages, std::nan(""), 1200s);  // a reply without the time does not make the observation new
    const auto stamp = host.fetch(ages, epoch, 1800s);
    CHECK(host.age(stamp, 1900s) == 1900.0);
    host.step = -7200s;
    CHECK(host.age(stamp, 1900s) == 1900.0);
    host.step = 0s;
    CHECK(host.age(host.fetch(ages, epoch, 37000s), 37000s) == 37000.0);
}

// The boot of a board with no clock battery: the host clock steps forward to the right time. The age is then the true
// one, before and after the next fetch of the same observation.
// Falsified by: AlpacaCore/include/alpacacore/util/observation_age.h on_fetch(): stamping a time far ahead with the
// fetch time (the age before the next fetch reads 36160 s).
TEST_CASE("ObservationAge - a host clock step past the observation time gives the true age", "[util][weather]") {
    Host host;
    ObservationAge ages;
    const double epoch = kNow + 36000;
    const auto stamp = host.fetch(ages, epoch, 0s);
    host.step = 36100s;  // the observation was 100 s old at the first fetch
    CHECK(host.age(stamp, 60s) == 160.0);
    CHECK(host.age(host.fetch(ages, epoch, 60s), 60s) == 160.0);
}

// Falsified by: AlpacaCore/include/alpacacore/util/observation_age.h on_fetch(): keeping first_seen_ when the
// observation time changes (the new observation reads 900 s old).
TEST_CASE("ObservationAge - a changed observation time far ahead is a new reading", "[util][weather]") {
    const Host host;
    ObservationAge ages;
    (void)host.fetch(ages, kNow + 36000, 0s);
    CHECK(host.age(host.fetch(ages, kNow + 36900, 900s), 905s) == 5.0);
    CHECK(host.age(host.fetch(ages, kNow + 36500, 1800s), 1805s) == 5.0);  // also one that goes backwards
}

// Falsified by: AlpacaCore/include/alpacacore/util/observation_age.h on_fetch(): keeping ahead_ when the observation
// time changes (the reading behind the host clock counts on the task clock and reads 700 s after the step back).
TEST_CASE("ObservationAge - the rule for a time far ahead ends with that observation", "[util][weather]") {
    Host host;
    ObservationAge ages;
    (void)host.fetch(ages, kNow + 36000, 0s);
    (void)host.fetch(ages, kNow + 890, 900s);
    host.step = -50s;
    CHECK(host.age(host.fetch(ages, kNow + 890, 1600s), 1600s) == 660.0);
}

// Falsified by: AlpacaCore/include/alpacacore/util/observation_age.h on_fetch(): setting first_seen_ only for a time
// that is ahead (the age reads 0 at the fetch after the step back).
TEST_CASE("ObservationAge - an observation seen before the host clock stepped back stays old", "[util][weather]") {
    Host host;
    ObservationAge ages;
    (void)host.fetch(ages, kNow - 20, 0s);
    host.step = -36000s;
    CHECK(host.age(host.fetch(ages, kNow - 20, 900s), 900s) == 900.0);
}
