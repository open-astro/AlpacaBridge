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

#include <alpacacore/vendor/rainbowastro/rainbowastro_telescope_driver.h>

#include <cmath>
#include <memory>
#include <string>
#include <tuple>
#include <utility>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_rainbowastro_mount.h"
#include "mount_scenarios.h"
#include "mount_sequence.h"

namespace {

using namespace std::chrono_literals;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::Scenario;
using alpacacore::test::WireMount;
using alpacacore::test::WireSequence;
namespace rainbow = alpacacore::vendor::rainbowastro;

constexpr const char* kBlind = "the mount answers no axis move and no stop, so no reply can be lost";
constexpr const char* kBlindUnpark = "the mount answers no :CtA#, so Unpark waits for no reply";
constexpr const char* kNoJogInGoTo = "the driver refuses a MoveAxis while a GOTO, Park or FindHome runs";

// The mount has no pulse command: a pulse is a move at the guide rate that the driver ends itself. It has no park
// command either: parked is at rest on the pole, the park position below, with tracking off.
alpacacore::test::MountSequence::State mount_state(alpacacore::test::FakeRainbowAstroMount& mount) {
    auto state = alpacacore::test::state_parked_at_pole(mount.motion());
    // The model's Dec axis goes on past the pole, and a pulse there puts it at -90.002: compare what the mount reports.
    std::tie(state.ra_hours, state.dec_degrees) = mount.sky_position();
    state.parked = state.parked && std::abs(state.dec_degrees) > 89.9;
    for (int axis : {0, 1}) {
        if (state.axis_moving[axis] && std::abs(state.axis_rate[axis]) < 0.05) {
            state.axis_moving[axis] = false;
            state.pulse_active = true;
        }
    }
    return state;
}

WireMount make_mount(FakeTaskClock& clock) {
    using Fake = alpacacore::test::FakeRainbowAstroMount;
    clock.set_track_notified_waits(true);  // the poll gives its turn at the link to a client command
    auto fake = std::make_shared<Fake>(alpacacore::test::wire_sequence_motion(Fake::conformu_motion_config(), clock));
    // The fake writes a late ack to its own server, not to the sequence's link.
    fake->set_ack_latency(0ms);
    // The Max preset is the model's slew speed (240x, 1 degree/s): the driver times a GOTO with it.
    fake->set_preset(3, 240.0);
    alpacacore::test::FakeMountServer::Responder respond = alpacacore::test::FakeMountServer::hash_terminated(
        [fake](const std::string& command) { return fake->respond(command); });
    return {.fake = fake,
            .model = &fake->motion(),
            .respond = std::move(respond),
            .make_driver =
                [](int port, FakeTaskClock& task_clock) {
                    rainbow::ConnectionInfo info;
                    info.type = rainbow::ConnectionType::Network;
                    info.host = "127.0.0.1";
                    info.tcp_port = port;
                    info.response_timeout_ms = 800;
                    rainbow::TelescopeOptions options;
                    options.park_altitude_degrees = 33.856784;  // the pole at the fake's site
                    options.park_azimuth_degrees = 180.0;
                    return rainbow::create_rainbowastro_telescope(0, info, options, task_clock);
                },
            .poll_reads = {":GR#"},
            .stops = {":Q"},
            .stop_reply = "",
            .go_to = ":MS",
            .reply_timeout = 800ms,
            .traits = {.connect_unparks = true},
            .state = [fake] { return mount_state(*fake); }};
}

class RainbowSequence : public WireSequence {
public:
    RainbowSequence() : WireSequence(make_mount) {}

    // A MoveAxis reaches its time limit, and the mount ignores that stop and the one of MoveAxis 0. `check_ends`: the
    // check of the first stop has given up. The Connect after a Disconnect stops the axis, and Slewing never reads
    // false before that.
    void ignore_two_stops(int axis, bool check_ends) {
        connect();
        driver().set_move_axis_time_limit(5s);
        jog(axis);
        miss_stops(true);
        (void)until([] { return false; }, 6s);  // the limit
        if (check_ends) REQUIRE(until([&] { return error_code_of([&] { (void)driver().get_slewing(); }) != 0; }));
        call([&] { driver().move_axis(axis, 0.0); });
        call([&] { driver().set_connected(false); });
        miss_stops(false);
        REQUIRE(state().axis_moving[axis]);
        call([&] { driver().set_connected(true); });
        REQUIRE(until([&] {
            const bool moves = moving(state());
            const bool slewing = driver().get_slewing();
            if (moves) REQUIRE(slewing);
            return !moves && !slewing;
        }));
    }

protected:
    // The driver ends the pulse itself on the clock, and the start has no reply: the clock stands still until the mount
    // has it, or a late start arrives together with its stop.
    void pulse_guide(int direction) override {
        driver().pulse_guide(direction, 500);
        REQUIRE(alpacacore::test::wait_until([this] { return state().pulse_active; }));
    }

    // The tracking command has no reply: the driver returns before the mount has it.
    void unpark() override {
        WireSequence::unpark();
        REQUIRE(alpacacore::test::wait_until([this] { return state().tracking; }));
    }
};

}  // namespace

TEST_CASE("Rainbow Astro - seeded commands keep the reported motion consistent with the mount",
          "[rainbowastro][telescope][unit][rainbowastro-sequence]") {
    alpacacore::test::run_mount_sequences({3904u, 2097u, 2459u, 3237236156u},
                                          [] { return std::make_unique<RainbowSequence>(); });
}

// Not a shared scenario yet: other mounts fail it (#4396).
// Falsified by: rainbowastro_telescope_driver.cpp move_axis_stop_locked() without owe_second_limit_stop_locked().
TEST_CASE("Rainbow Astro - the next Connect stops an axis that ignored two stops (#4396)",
          "[rainbowastro][telescope][unit][rainbowastro-sequence]") {
    const int axis = GENERATE(0, 1);
    const bool check_ends = GENERATE(false, true);
    CAPTURE(axis, check_ends);
    RainbowSequence().ignore_two_stops(axis, check_ends);
}

TEST_CASE("Rainbow Astro - shared motion scenarios", "[rainbowastro][telescope][unit][mount-scenarios]") {
    alpacacore::test::MountScenarios::run([] { return std::make_unique<RainbowSequence>(); },
                                          {.skips =
                                               {
                                                   {Scenario::UnseenGoToStopIsOwed, alpacacore::test::kNoCheckAtRest},
                                                   {Scenario::JogEndsGoTo, kNoJogInGoTo},
                                                   {Scenario::CappedJogEndsGoTo, kNoJogInGoTo},
                                                   {Scenario::JogOverHome, kNoJogInGoTo},
                                                   {Scenario::FailedStopKeepsCap, kBlind},
                                                   {Scenario::FailedAbortKeepsCap, kBlind},
                                                   {Scenario::LostCapStopRaises, kBlind},
                                                   {Scenario::LostJogReply, kBlind},
                                                   {Scenario::ParkDuringUnpark, kBlindUnpark},
                                               },
                                           .relink_stop_fails_connect = true});
}
