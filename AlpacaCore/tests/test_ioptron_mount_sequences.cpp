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

#include <algorithm>
#include <memory>
#include <string>
#include <string_view>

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

void run_shared_scenarios(std::size_t half) {
    alpacacore::test::MountScenarios::run([] { return std::make_unique<WireSequence>(make_mount); },
                                          {.skips =
                                               {
                                                   {Scenario::FailedStopKeepsCap, kBlind},
                                                   {Scenario::FailedAbortKeepsCap, kBlind},
                                                   {Scenario::LostCapStopRaises, kBlind},
                                                   {Scenario::LostJogReply, kBlind},
                                               },
                                           .one_mount_per_bridge = true,
                                           .part = half,
                                           .parts = 2});
}

}  // namespace

TEST_CASE("iOptron - seeded commands keep the reported motion consistent with the mount",
          "[ioptron][telescope][unit][ioptron-sequence]") {
    alpacacore::test::run_mount_sequences({3547u, 2097u, 2459u, 2362670959u},
                                          [] { return std::make_unique<WireSequence>(make_mount); });
}

// Two cases: under the nightly sanitizers the whole set takes about the 900 s that run_all_tests.sh allows one case.
TEST_CASE("iOptron - shared motion scenarios", "[ioptron][telescope][unit][mount-scenarios]") {
    run_shared_scenarios(0);
}

TEST_CASE("iOptron - shared motion scenarios, second half", "[ioptron][telescope][unit][mount-scenarios]") {
    run_shared_scenarios(1);
}

// #4029, #4032: the Disconnect ends the Tracking restore of the AbortSlew, and the stop that the next Connect sends for
// it brings none back: Tracking reads what the mount reports.
TEST_CASE("iOptron - the stop owed after a lost AbortSlew sends no Tracking command", "[ioptron][telescope][unit]") {
    struct OpenSequence : WireSequence {
        using WireSequence::call;
        using WireSequence::connect;
        using WireSequence::driver;
        using WireSequence::go_to;
        using WireSequence::lose_stops;
        using WireSequence::state;
        using WireSequence::take_commands;
        using WireSequence::until;
        using WireSequence::WireSequence;
    } m(make_mount);
    m.connect();
    m.go_to(m.state());
    m.lose_stops(true);
    m.call([&] { m.driver().abort_slew(); });  // :Q# has no answer, so the driver does not see the loss
    m.call([&] { m.driver().set_connected(false); });
    const bool lost_again = GENERATE(false, true);  // the check then finds the mount moving and sends :Q# again
    CAPTURE(lost_again);
    m.lose_stops(lost_again);
    (void)m.take_commands();
    m.driver().set_connected(true);  // on a clock that stands, so the check of the stop cannot start yet
    m.lose_stops(false);
    REQUIRE(m.until([&] { return !m.state().slewing && !m.driver().get_slewing(); }));
    const auto sent = m.take_commands();
    const auto count = [&](std::string_view text) {
        return std::count_if(sent.begin(), sent.end(),
                             [&](const std::string& command) { return command.find(text) != std::string::npos; });
    };
    CHECK(count(":Q#") == (lost_again ? 2 : 1));
    CHECK(count(":ST") == 0);
    CHECK(m.driver().get_tracking() == m.state().tracking);
}
