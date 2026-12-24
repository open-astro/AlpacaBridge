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

#include <cmath>
#include <memory>
#include <string>

#include "catch2_compat.h"
#include "fake_onstep_mount.h"
#include "mount_scenarios.h"
#include "mount_sequence.h"

namespace {

using namespace std::chrono_literals;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::Scenario;
using alpacacore::test::WireMount;
using alpacacore::test::WireSequence;
namespace onstep = alpacacore::vendor::onstep;

constexpr const char* kBlind = "the firmware answers no axis move and no stop, so no reply can be lost";
constexpr const char* kDropsOwedStop =
    "its Disconnect drops a stop that is not verified, so the GOTO runs on: the Bisque defect of #4012, open here";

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
            .go_to = ":MS",
            .unpark = ":hR#",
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
    using alpacacore::test::Scenario;
    constexpr const char* kNoGuideInGoTo =
        "OnStep takes no guide move while a GOTO runs, so the MoveAxis moves nothing and interrupts nothing";
    alpacacore::test::MountScenarios::run([] { return std::make_unique<WireSequence>(make_mount); },
                                          {.skips = {
                                               {Scenario::JogEndsGoTo, kNoGuideInGoTo},
                                               {Scenario::CappedJogEndsGoTo, kNoGuideInGoTo},
                                               {Scenario::FailedStopKeepsCap, kBlind},
                                               {Scenario::FailedAbortKeepsCap, kBlind},
                                               {Scenario::LostCapStopRaises, kBlind},
                                               {Scenario::FailedAbortOutlivesDisconnect, kDropsOwedStop},
                                               {Scenario::LostJogReply, kBlind},
                                               {Scenario::JogOverHome, "OnStepX starts no axis move while a home runs"},
                                           }});
}

// No shared scenario reads a refusal's :GE# code: this one does, on the fake that replaces the code with every command.
TEST_CASE("OnStep - SetPark of a parked mount throws with the mount's reason", "[onstep][telescope][unit]") {
    struct OpenSequence : WireSequence {
        using WireSequence::call;
        using WireSequence::driver;
        using WireSequence::WireSequence;
    } m(make_mount);
    m.run(0, "Park");
    std::string message;
    const int code = alpacacore::test::error_code_of([&] { m.call([&] { m.driver().set_park(); }); }, &message);
    CHECK(code == alpacacore::AlpacaError::InvalidOperation);
    CHECK(message.find("already parked") != std::string::npos);  // :GE# 09
}

// ConformU's protocol check slews to an Alt/Az for more than 40 s with Tracking off. The firmware holds the target's
// hour angle then, so the mount stands on the Alt/Az it was sent to and its RA has moved with the sky. The driver
// judges that landing in hour angle: it is no miss, and a GOTO that really stops short still is one.
TEST_CASE("OnStep - a long Alt/Az slew with Tracking off lands on its Alt/Az", "[onstep][telescope][unit]") {
    struct AltAzSequence : WireSequence {
        using WireSequence::call;
        using WireSequence::driver;
        using WireSequence::state;
        using WireSequence::stop_by_itself;
        using WireSequence::until;
        using WireSequence::WireSequence;
        // Connects untracked and starts a slew of about 60 degrees of hour angle, at 1 degree per second.
        void start() {
            connect();
            call([this] { driver().set_tracking(false); });
            call([this] { driver().slew_to_alt_az_async(30.0, 90.0); });
            REQUIRE(until([this] { return state().slewing; }));
        }
    } m(make_mount);
    m.start();

    SECTION("it lands") {
        REQUIRE(m.until([&] { return !m.driver().get_slewing(); }, 120s));  // Slewing raises a far miss
        CHECK_FALSE(m.state().slewing);
        CHECK_FALSE(m.driver().get_tracking());
        CHECK(std::abs(m.driver().get_altitude() - 30.0) < 0.02);
        CHECK(std::abs(m.driver().get_azimuth() - 90.0) < 0.02);
    }
    SECTION("one that stops short is still a far miss") {
        REQUIRE(m.until([&] { return m.driver().get_slewing() && std::abs(m.state().hour_angle_hours) > 1.0; }, 60s));
        m.stop_by_itself();
        std::string message;
        REQUIRE(m.until(
            [&] { return alpacacore::test::error_code_of([&] { (void)m.driver().get_slewing(); }, &message) != 0; },
            10s));
        CHECK(message.find("arcsec from its target") != std::string::npos);
    }
}
