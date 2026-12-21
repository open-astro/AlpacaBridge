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

#include <alpacacore/vendor/onstep/onstep_telescope_driver.h>

#include <memory>

#include "catch2_compat.h"
#include "fake_onstep_mount.h"
#include "mount_scenarios.h"
#include "mount_sequence.h"

namespace {

using namespace std::chrono_literals;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::WireMount;
using alpacacore::test::WireSequence;
namespace onstep = alpacacore::vendor::onstep;

WireMount make_mount(FakeTaskClock& clock) {
    auto fake = std::make_shared<alpacacore::test::FakeOnStepMount>(
        alpacacore::test::wire_sequence_motion(alpacacore::test::FakeOnStepMount::conformu_motion_config(), clock));
    return {.fake = fake,
            .model = &fake->motion(),
            // One command at a time, so a fault or a missed stop hits only its own.
            .respond = alpacacore::test::FakeMountServer::hash_terminated(fake->responder()),
            .make_driver =
                [](int port, FakeTaskClock& task_clock) {
                    onstep::ConnectionInfo info;
                    info.type = onstep::ConnectionType::Network;
                    info.host = "127.0.0.1";
                    info.tcp_port = port;
                    info.response_timeout_ms = 800;
                    return onstep::create_onstep_telescope(0, info, task_clock);
                },
            .poll_reads = {":GRa#"},
            .stops = {":Q"},
            .stop_reply = "",
            .reply_timeout = 800ms,
            .state = [fake] { return fake->state(); }};
}

}  // namespace

TEST_CASE("OnStep - seeded commands keep the reported motion consistent with the mount",
          "[onstep][telescope][unit][onstep-sequence]") {
    alpacacore::test::run_mount_sequences({10u, 2097u, 2459u},
                                          [] { return std::make_unique<WireSequence>(make_mount); });
}

TEST_CASE("OnStep - shared motion scenarios", "[onstep][telescope][unit][mount-scenarios]") {
    alpacacore::test::MountScenarios::run([] { return std::make_unique<WireSequence>(make_mount); }, {});
}
