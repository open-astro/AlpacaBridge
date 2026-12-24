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

#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>

#include <cmath>
#include <memory>
#include <string>

#include "catch2_compat.h"
#include "fake_synscan_handset.h"
#include "mount_scenarios.h"
#include "mount_sequence.h"

namespace {

using namespace std::chrono_literals;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::Scenario;
using alpacacore::test::WireMount;
using alpacacore::test::WireSequence;
namespace synscan = alpacacore::vendor::synscan;

constexpr const char* kBlind = "the driver sends axis rates blind: not every handset answers them";
constexpr const char* kNoUnpark = "the handset protocol has no park command, so an Unpark sends none";
constexpr const char* kDropsOwedStop =
    "its Disconnect drops a stop that is not verified, so the GOTO runs on: the Bisque defect of #4012, open here";

// The handset has no pulse command: a pulse is a slow move of one axis that the
// driver ends itself.
alpacacore::test::MountSequence::State mount_state(const alpacacore::test::FakeMountMotionModel& model) {
    auto state = alpacacore::test::state_parked_at_pole(model);
    for (int axis : {0, 1}) {
        if (state.axis_moving[axis] && std::abs(state.axis_rate[axis]) < 0.05) {
            state.axis_moving[axis] = false;
            state.pulse_active = true;
        }
    }
    return state;
}

WireMount make_mount(FakeTaskClock& clock) {
    using Fake = alpacacore::test::FakeSynScanHandset;
    auto fake =
        std::make_shared<Fake>(clock, alpacacore::test::wire_sequence_motion(Fake::conformu_motion_config(), clock));
    (void)fake->responder()("T\x02");  // a client switched tracking on
    return {.fake = fake,
            .model = fake->motion(),
            .respond = fake->responder(),
            .make_driver =
                [](int port, FakeTaskClock& task_clock) {
                    synscan::ConnectionInfo info;
                    info.type = synscan::ConnectionType::Network;
                    info.host = "127.0.0.1";
                    info.tcp_port = port;
                    info.response_timeout_ms = 800;
                    return synscan::create_synscan_telescope_with_site(
                        0, info, synscan::SynScanVersion::V4, -33.856784, 151.215297, 42.0,
                        /*sync_time_on_connect=*/false, synscan::SynScanAlignmentSetting::Auto, task_clock);
                },
            .poll_reads = {"e", "L"},
            // A tracking mode ends an RA move too, so a mount that misses its
            // stops misses that one as well.
            .stops = {"M", "T", {"P\x02\x10", 3}, {"P\x02\x11", 3}, {"P\x03\x10", 3}, {"P\x03\x11", 3}},
            .stop_reply = "#",
            .go_to = "r",
            .reply_timeout = 800ms,
            .traits = {.connect_unparks = true},
            .state = [fake] { return mount_state(*fake->motion()); }};
}

}  // namespace

TEST_CASE(
    "SynScan - seeded commands keep the reported motion consistent with "
    "the mount",
    "[synscan][telescope][unit][synscan-sequence]") {
    alpacacore::test::run_mount_sequences({104u, 2097u, 2459u},
                                          [] { return std::make_unique<WireSequence>(make_mount); });
}

TEST_CASE("SynScan - shared motion scenarios", "[synscan][telescope][unit][mount-scenarios]") {
    alpacacore::test::MountScenarios::run([] { return std::make_unique<WireSequence>(make_mount); },
                                          {.skips =
                                               {
                                                   {Scenario::FailedStopKeepsCap, kBlind},
                                                   {Scenario::LostCapStopRaises, kBlind},
                                                   {Scenario::FailedAbortOutlivesDisconnect, kDropsOwedStop},
                                                   {Scenario::LostJogReply, kBlind},
                                                   {Scenario::JogOverHome, "the handset protocol has no FindHome"},
                                                   {Scenario::TrackingEndsHome, "the handset protocol has no FindHome"},
                                                   {Scenario::ParkDuringUnpark, kNoUnpark},
                                               },
                                           .relink_stop_fails_connect = true,
                                           .one_mount_per_bridge = true,
                                           .refuses_pulse_in_settle = true});
}
