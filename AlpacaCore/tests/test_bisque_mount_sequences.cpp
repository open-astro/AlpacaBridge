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

#include <alpacacore/vendor/bisque/bisque_telescope_driver.h>

#include <memory>

#include "catch2_compat.h"
#include "fake_bisque_mount.h"
#include "mount_scenarios.h"
#include "mount_sequence.h"

namespace {

using namespace std::chrono_literals;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::WireMount;
using alpacacore::test::WireSequence;
namespace bisque = alpacacore::vendor::bisque;

WireMount make_mount(FakeTaskClock& clock) {
    auto fake = std::make_shared<alpacacore::test::FakeBisqueMount>(
        alpacacore::test::wire_sequence_motion(alpacacore::test::FakeBisqueMount::conformu_motion_config(), clock));
    return {.fake = fake,
            .model = fake->motion(),
            .respond = fake->responder(),
            .make_driver =
                [](int port, FakeTaskClock& task_clock) {
                    bisque::ConnectionInfo info;
                    info.host = "127.0.0.1";
                    info.tcp_port = port;
                    info.response_timeout_ms = 800;
                    return bisque::create_bisque_telescope(0, info, task_clock);
                },
            .poll_reads = {"GetRaDec"},
            .stops = {"Abort()", "DoCommand(10,"},
            .stop_reply = "|No error. Error = 0.OK#",
            .go_to = "SlewToRaDec",
            .jog_start = "DoCommand(9,",
            .unpark = "Tele.Unpark()",
            .reply_timeout = 800ms,
            .traits = {.jog_rate = 256 * 15.0411 / 3600}};
}

}  // namespace

TEST_CASE("Bisque - seeded commands keep the reported motion consistent with the mount",
          "[bisque][telescope][unit][bisque-sequence]") {
    alpacacore::test::run_mount_sequences({10u, 2097u, 2459u, 68065951u},
                                          [] { return std::make_unique<WireSequence>(make_mount); });
}

TEST_CASE("Bisque - shared motion scenarios", "[bisque][telescope][unit][mount-scenarios]") {
    alpacacore::test::MountScenarios::run(
        [] { return std::make_unique<WireSequence>(make_mount); },
        {.skips = {{alpacacore::test::Scenario::UnseenGoToStopIsOwed, alpacacore::test::kNoCheckAtRest},
                   {alpacacore::test::Scenario::SetParkAfterReconnect,
                    "Slewing covers only a slew of this session (#3921)"},
                   {alpacacore::test::Scenario::EarlierSlewAbortOutlivesDisconnect,
                    "Slewing covers only a slew of this session (#3921)"}},
         .one_mount_per_bridge = true,
         // The sequence fake replies to DirectGuide immediately while the model runs on the task clock.
         .guide_reply_precedes_pulse_end = true});
}
