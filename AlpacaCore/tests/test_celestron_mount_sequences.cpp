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

#include <alpacacore/vendor/celestron/celestron_telescope_driver.h>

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
constexpr const char* kDropsOwedStop =
    "its Disconnect drops a stop that is not verified, so the GOTO runs on: the Bisque defect of #4012, open here";

WireMount make_mount(FakeTaskClock& clock) {
    using Fake = alpacacore::test::FakeCelestronHandset;
    auto fake =
        std::make_shared<Fake>(clock, alpacacore::test::wire_sequence_motion(Fake::conformu_motion_config(), clock));
    // A fork on a wedge, as the fake ConformU row has it: a German mount refuses
    // every GOTO across the meridian.
    fake->model_id.store(Fake::kCpcModel);
    fake->pier_side.store('0');
    fake->goto_stops_tracking.store(false);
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

}  // namespace

TEST_CASE(
    "Celestron NexStar - seeded commands keep the reported motion "
    "consistent with the mount",
    "[celestron][telescope][unit][celestron-sequence]") {
    alpacacore::test::run_mount_sequences({10u, 2097u, 2459u},
                                          [] { return std::make_unique<WireSequence>(make_mount); });
}

TEST_CASE("Celestron NexStar - shared motion scenarios", "[celestron][telescope][unit][mount-scenarios]") {
    alpacacore::test::MountScenarios::run(
        [] { return std::make_unique<WireSequence>(make_mount); },
        {.skips = {{Scenario::ParkDuringUnpark, kNoUnpark}, {Scenario::FailedAbortOutlivesDisconnect, kDropsOwedStop}},
         .one_mount_per_bridge = true,
         .refuses_pulse_in_settle = true});
}
