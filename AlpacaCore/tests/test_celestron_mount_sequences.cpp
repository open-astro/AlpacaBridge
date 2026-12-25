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

#include <alpacacore/util/motion_guards.h>
#include <alpacacore/vendor/celestron/celestron_telescope_driver.h>

#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <string>

#include "catch2_compat.h"
#include "fake_celestron_handset.h"
#include "mount_scenarios.h"
#include "mount_sequence.h"

namespace {

using namespace std::chrono_literals;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::Scenario;
using alpacacore::test::WireMount;
using alpacacore::test::WireSequence;
namespace celestron = alpacacore::vendor::celestron;

constexpr const char* kNoUnpark = "the hand controller has no park command, so an Unpark sends none";

WireMount make_mount(FakeTaskClock& clock, bool goto_stops_tracking) {
    using Fake = alpacacore::test::FakeCelestronHandset;
    auto fake =
        std::make_shared<Fake>(clock, alpacacore::test::wire_sequence_motion(Fake::conformu_motion_config(), clock));
    // A fork on a wedge, as the fake ConformU row has it: a German mount refuses
    // every GOTO across the meridian.
    fake->model_id.store(Fake::kCpcModel);
    fake->pier_side.store('0');
    fake->goto_stops_tracking.store(goto_stops_tracking);
    (void)fake->responder()("T\x03");  // a client switched tracking on
    return {.fake = fake,
            .model = fake->motion(),
            .respond = fake->responder(),
            .make_driver =
                [](int port, FakeTaskClock& task_clock) {
                    celestron::ConnectionInfo info;
                    info.type = celestron::ConnectionType::Network;
                    info.host = "127.0.0.1";
                    info.tcp_port = port;
                    info.response_timeout_ms = 800;
                    return celestron::create_celestron_telescope_with_site(
                        0, info, -33.856784, 151.215297, 42.0,
                        /*sync_time_on_connect=*/false, celestron::CelestronAlignmentSetting::Equatorial, task_clock);
                },
            .poll_reads = {"e"},
            .stops = {"M", {"P\x02\x10", 3}, {"P\x02\x11", 3}, {"P\x03\x10", 3}, {"P\x03\x11", 3}},
            .stop_reply = "#",
            .go_to = "r",
            .jog_start = "P\x03",
            .reply_timeout = 800ms,
            .traits = {.connect_unparks = true},
            .state = [fake] { return alpacacore::test::state_parked_at_pole(*fake->motion()); }};
}

std::unique_ptr<WireSequence> make_sequence(bool goto_stops_tracking) {
    return std::make_unique<WireSequence>(
        [goto_stops_tracking](FakeTaskClock& clock) { return make_mount(clock, goto_stops_tracking); });
}

// One mount driven step by step around the settle time (#4015).
class SettleMount : public WireSequence {
public:
    explicit SettleMount(bool goto_stops_tracking)
        : WireSequence([goto_stops_tracking](FakeTaskClock& clock) { return make_mount(clock, goto_stops_tracking); }) {
        connect();
    }

    using WireSequence::call;
    using WireSequence::call_async;
    using WireSequence::driver;
    using WireSequence::state;
    using WireSequence::until;

    // Lands an async GOTO `ra_offset` hours from the meridian and goes 20 s into its settle time.
    void land(int settle_seconds, double ra_offset = 0.0) {
        call([&] { driver().set_slew_settle_time(settle_seconds); });
        ra_ = std::fmod(lst_hours() + ra_offset + 24.0, 24.0);
        call([&] { driver().slew_to_coordinates_async(ra_, kDec); });
        REQUIRE(until([&] { return state().slewing; }));
        REQUIRE(until([&] { return !state().slewing; }, std::chrono::minutes(3)));
        REQUIRE_FALSE(until([&] { return !driver().get_slewing(); }, 20s));
    }

    double miss_arcsec() {
        const auto at = state();
        return alpacacore::util::axis_miss_arcsec({at.ra_hours, at.dec_degrees}, {ra_, kDec});
    }

    static constexpr double kDec = -75.0;
    double ra_ = 0.0;
};

}  // namespace

TEST_CASE(
    "Celestron NexStar - seeded commands keep the reported motion "
    "consistent with the mount",
    "[celestron][telescope][unit][celestron-sequence]") {
    alpacacore::test::run_mount_sequences({10u, 2097u, 2459u}, [] { return make_sequence(false); });
}

TEST_CASE("Celestron NexStar - shared motion scenarios", "[celestron][telescope][unit][mount-scenarios]") {
    alpacacore::test::MountScenarios::run([] { return make_sequence(false); },
                                          {.skips = {{Scenario::UnseenGoToStopIsOwed, alpacacore::test::kNoCheckAtRest},
                                                     {Scenario::ParkDuringUnpark, kNoUnpark}},
                                           .one_mount_per_bridge = true,
                                           .refuses_pulse_in_settle = true});
}

// The CGX-L firmware 7.18 leaves RA stopped after a GOTO.
TEST_CASE("Celestron NexStar - settle scenarios on a mount whose GOTO stops tracking (#4015)",
          "[celestron][telescope][unit][mount-scenarios]") {
    alpacacore::test::MountScenarios::run([] { return make_sequence(true); },
                                          {.one_mount_per_bridge = true,
                                           .refuses_pulse_in_settle = true,
                                           .only = {Scenario::SettleHoldsSlewing, Scenario::SettleEnds,
                                                    Scenario::SettleOfSyncSlewEnds, Scenario::SettleOutlastsPulse}});
}

// The driver checks the landing and starts tracking again before the settle time (#4015). 30 s: the target drifts when
// the settle time runs first. 300 s: the landing check starts after its 120 s limit.
TEST_CASE("Celestron NexStar - a slew stays on its target through SlewSettleTime (#4015)",
          "[celestron][telescope][unit]") {
    const bool goto_stops_tracking = GENERATE(true, false);
    const int settle_seconds = GENERATE(30, 300);
    const bool blocking = GENERATE(false, true);
    CAPTURE(goto_stops_tracking, settle_seconds, blocking);
    SettleMount m(goto_stops_tracking);
    if (blocking) {
        m.call([&] { m.driver().set_slew_settle_time(settle_seconds); });
        m.ra_ = m.driver().get_sidereal_time();
        auto slew = m.call_async([&] {
            return alpacacore::test::error_code_of([&] { m.driver().slew_to_coordinates(m.ra_, SettleMount::kDec); });
        });
        const auto returned = [&] { return slew.wait_for(0s) == std::future_status::ready; };
        const bool started = m.until([&] { return m.state().slewing; });
        const bool landed = m.until([&] { return !m.state().slewing; }, std::chrono::minutes(3));
        const bool waited = !m.until(returned, 20s);
        const bool tracked = m.state().tracking;
        const bool slewing = m.driver().get_slewing();
        const bool ended = m.until(returned, std::chrono::minutes(6));
        if (!ended) m.driver().set_connected(false);
        CHECK(started);
        CHECK(landed);
        CHECK(waited);
        CHECK(tracked);
        CHECK(slewing);
        CHECK(ended);
        CHECK(slew.get() == 0);
    } else {
        m.land(settle_seconds);
        CHECK(m.state().tracking);
        CHECK(m.miss_arcsec() < 30.0);
    }
    REQUIRE(m.until([&] { return !m.driver().get_slewing(); }, std::chrono::minutes(6)));
    CHECK(m.state().tracking);
    CHECK(m.miss_arcsec() < 30.0);
}

TEST_CASE("Celestron NexStar - a Disconnect in the settle time leaves the mount tracking (#4015)",
          "[celestron][telescope][unit]") {
    SettleMount m(true);
    m.land(90);
    m.call([&] { m.driver().set_connected(false); });
    CHECK(m.state().tracking);
}

// A slew in the settle time takes the mount from the first one, which has nothing left to do on it.
TEST_CASE("Celestron NexStar - a second slew in the settle time lands and settles on its own target (#4015)",
          "[celestron][telescope][unit]") {
    SettleMount m(true);
    m.land(90);
    m.land(90, -1.0);
    CHECK(m.state().tracking);
    REQUIRE(m.until([&] { return !m.driver().get_slewing(); }, 90s));
    CHECK(m.miss_arcsec() < 30.0);
}

// What a client does in the settle time is no part of the landing: the driver has learned the RA offset before it.
TEST_CASE("Celestron NexStar - the RA offset is learned before the settle time (#4015)",
          "[celestron][telescope][unit]") {
    SettleMount m(false);
    m.land(90);
    m.call([&] { m.driver().set_tracking(false); });
    static_cast<void>(m.until([] { return false; }, 1s));
    m.call([&] { m.driver().set_tracking(true); });
    REQUIRE(m.miss_arcsec() > 10.0);
    REQUIRE(m.miss_arcsec() < 30.0);  // more is an outlier, which the driver does not learn
    REQUIRE(m.until([&] { return !m.driver().get_slewing(); }, 90s));
    m.land(90);
    CHECK(m.miss_arcsec() < 2.0);
}

// Park reads the position in RA and Dec, so with tracking off it drifts from the park position.
TEST_CASE("Celestron NexStar - a Park with a long settle time reaches AtPark (#4015)",
          "[celestron][telescope][unit][park]") {
    const bool goto_stops_tracking = GENERATE(true, false);
    CAPTURE(goto_stops_tracking);
    SettleMount m(goto_stops_tracking);
    m.call([&] { m.driver().set_park(); });
    m.call([&] { m.driver().set_slew_settle_time(300); });
    m.call([&] { m.driver().slew_to_coordinates_async(m.driver().get_sidereal_time(), SettleMount::kDec); });
    REQUIRE(m.until([&] { return m.state().slewing; }));
    m.call([&] { m.driver().park(); });
    REQUIRE_FALSE(m.until([&] { return m.driver().get_at_park(); }, std::chrono::minutes(4)));
    REQUIRE(m.until([&] { return m.driver().get_at_park(); }, std::chrono::minutes(3)));
    CHECK_FALSE(m.driver().get_slewing());
}
