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

#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>

#include <memory>

#include "catch2_compat.h"
#include "fake_ioptron_mount.h"
#include "mount_scenarios.h"
#include "mount_sequence.h"

namespace {

using namespace std::chrono_literals;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::Scenario;
using alpacacore::test::WireMount;
using alpacacore::test::WireSequence;
namespace ioptron = alpacacore::vendor::ioptron;

constexpr const char* kBlind = "the driver sends axis moves and stops blind, so it misses no reply";
constexpr const char* kDropsOwedStop =
    "its Disconnect drops a stop that is not verified, so the GOTO runs on: the Bisque defect of #4012, open here";

WireMount make_mount(FakeTaskClock& clock) {
    auto fake = std::make_shared<alpacacore::test::FakeIoptronMount>(
        "0012",
        alpacacore::test::wire_sequence_motion(alpacacore::test::FakeIoptronMount::conformu_motion_config(), clock));
    return {.fake = fake,
            .model = fake->motion(),
            .respond = alpacacore::test::FakeMountServer::hash_terminated(
                [fake](const std::string& command) { return fake->respond_to(command); }),
            .make_driver =
                [](int port, FakeTaskClock& task_clock) {
                    ioptron::ConnectionInfo info;
                    info.type = ioptron::ConnectionType::Network;
                    info.host = "127.0.0.1";
                    info.tcp_port = port;
                    info.response_timeout_ms = 800;
                    return ioptron::create_ioptron_telescope(0, info, task_clock);
                },
            .poll_reads = {":GEP#"},
            .stops = {":Q#", ":q"},
            .stop_reply = "1",
            .go_to = ":MS",
            .unpark = ":MP0#",
            .reply_timeout = 800ms,
            .traits = {.jog_rate = 256 * 15.0 / 3600}};
}

}  // namespace

TEST_CASE("iOptron - seeded commands keep the reported motion consistent with the mount",
          "[ioptron][telescope][unit][ioptron-sequence]") {
    alpacacore::test::run_mount_sequences({3547u, 2097u, 2459u},
                                          [] { return std::make_unique<WireSequence>(make_mount); });
}

TEST_CASE("iOptron - shared motion scenarios", "[ioptron][telescope][unit][mount-scenarios]") {
    alpacacore::test::MountScenarios::run([] { return std::make_unique<WireSequence>(make_mount); },
                                          {.skips =
                                               {
                                                   {Scenario::FailedStopKeepsCap, kBlind},
                                                   {Scenario::FailedAbortKeepsCap, kBlind},
                                                   {Scenario::LostCapStopRaises, kBlind},
                                                   {Scenario::FailedAbortOutlivesDisconnect, kDropsOwedStop},
                                                   {Scenario::LostJogReply, kBlind},
                                               },
                                           .one_mount_per_bridge = true});
}
