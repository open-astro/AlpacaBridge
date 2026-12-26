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

#include <alpacacore/util/link_health.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/vendor/skywatcher/skywatcher_telescope_driver.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "fake_skywatcher_mount.h"
#include "mount_scenarios.h"
#include "mount_sequence.h"

namespace {

using namespace std::chrono_literals;
using alpacacore::test::FakeSkyWatcherMount;
using alpacacore::test::Scenario;
namespace sw = alpacacore::vendor::skywatcher;

constexpr double kLatitude = -33.856784;  // made-up site (Sydney Opera House),
                                          // never a real observing site
constexpr double kLongitude = 151.215297;

// The board keeps its own axes, so the mount's state is read from them: the
// motion model the other fakes share has no part here.
class SkyWatcherSequence : public alpacacore::test::SteppedSequence {
public:
    SkyWatcherSequence() {
        REQUIRE(board_.ok());
        traits_.connect_unparks = true;
        sw::ConnectionInfo info;
        info.type = sw::ConnectionType::Network;
        info.host = "127.0.0.1";
        info.udp_port = board_.port();
        info.response_timeout_ms = static_cast<int>(kReplyTimeout.count());
        driver_ = sw::create_skywatcher_telescope(0, info, kLatitude, kLongitude, 42.0, {}, {}, clock_);
    }

protected:
    static constexpr auto kReplyTimeout = 100ms;

    alpacacore::TelescopeDriver& driver() override { return *driver_; }

    double lst_hours() override {
        return alpacacore::util::local_sidereal_hours(std::chrono::system_clock::now(), kLongitude);
    }

    State state() override {
        State s;
        bool running = false;
        for (int axis : {0, 1}) {
            const int channel = axis + 1;
            if (!board_.axis_running(channel)) continue;
            running = true;
            if (board_.axis_in_goto(channel)) {
                s.slewing = true;
                continue;
            }
            const double rate =
                static_cast<double>(board_.kTimerFreq) / board_.step_period(channel) * 360 / board_.kCpr;
            if (rate > 0.1) {
                s.axis_moving[axis] = true;
            } else if (axis == 0 && std::abs(rate / FakeSkyWatcherMount::kSiderealDegPerSec - 1) < 0.01) {
                s.tracking = true;
            } else {
                s.pulse_active = true;  // at the guide rate, or sidereal less it
            }
        }
        const double dec_axis = board_.physical_degrees(2);
        s.dec_degrees = std::abs(dec_axis) - 90;  // south of the equator the pole is the axis's zero
        s.parked = !running && std::abs(board_.physical_degrees(1)) < 0.01 && std::abs(dec_axis) < 0.01;
        return s;
    }

    // The driver stops with the instant stop, and confirms a stop with ramped
    // ones.
    void miss_stops(bool on) override {
        const int count = on ? std::numeric_limits<int>::max() : 0;
        for (int channel : {1, 2}) {
            board_.ignore_instant_stops(channel, count);
            board_.ignore_ramped_stops(channel, count);
        }
    }

    void lose_stops(bool on) override { board_.lose_frames(on ? "KL" : ""); }
    void lose_go_tos(bool on) override { board_.lose_frames(on ? "S" : ""); }
    void hold_wire() override {
        poll();
        auto held = std::make_shared<std::atomic<bool>>(false);
        board_.edit_next_reply([held](const std::string& reply) -> std::vector<std::string> {
            held->store(true);
            std::this_thread::sleep_for(kReplyTimeout / 2);
            return {reply};
        });
        clock_.advance(2s);
        REQUIRE(alpacacore::test::wait_until([&] { return held->load(); }, kBound));
    }
    void lose_status_reads(bool on) override { board_.lose_frames(on ? "fj" : ""); }
    void stop_by_itself() override {
        for (int channel : {1, 2}) board_.set_axis_running(channel, false, /*speed_mode=*/false);
    }

    // A GOTO takes seconds here and lands by itself before the driver has given
    // up on its stop.
    bool checks_stop(const State& s) const override { return !s.slewing && SteppedSequence::checks_stop(s); }

    // This driver refuses a GOTO with Tracking off (#1274). Every path that leaves it off (a stop that failed, #3749)
    // is turned on here on purpose: the sequence checks motion, and test_skywatcher_async.cpp checks the Tracking rule.
    void go_to(const State& before) override {
        if (!driver_->get_tracking()) call([this] { driver_->set_tracking(true); });
        SteppedSequence::go_to(before);
    }

    // The board has no parked state, so an Unpark sends it nothing but the stops of a Park under way.
    std::function<bool()> hold_unpark_reply() override {
        unpark();
        go_to(state());
        REQUIRE(until([this] { return reads_idle() && !slewing(state()); }, std::chrono::minutes(1)));
        start_park();
        const int stops = board_.frames_seen('L');
        const auto unpark_sent = [this, stops] { return board_.frames_seen('L') > stops; };
        auto held = std::make_shared<std::atomic<bool>>(false);
        board_.set_reply_hook([unpark_sent, held] {
            if (unpark_sent() && !held->exchange(true)) std::this_thread::sleep_for(kReplyTimeout / 2);
        });
        return unpark_sent;
    }

    // UDP has no connection to drop: the board falls silent until the driver
    // calls the link lost.
    void lose_link() override {
        board_.set_silent(true);
        REQUIRE(until([this] { return !driver_->get_link_fault().empty(); }));
        clock_.advance(alpacacore::util::kLinkStalenessBound);
        REQUIRE(until([this] { return !driver_->get_connected(); }));
        board_.set_silent(false);
    }

    void go_silent(bool on) override { board_.set_silent(on); }
    std::unique_ptr<alpacacore::TelescopeDriver> release_driver() override { return std::move(driver_); }

    void spoil_reply(Fault fault) override {
        auto sent = std::make_shared<std::atomic<bool>>(false);
        board_.edit_next_reply([fault, sent](const std::string& reply) -> std::vector<std::string> {
            if (fault == Fault::Late) std::this_thread::sleep_for(kReplyTimeout + 50ms);
            sent->store(true);
            if (fault == Fault::Lost) return {};
            if (fault == Fault::Cut) return {reply.substr(0, reply.size() / 2)};
            if (fault == Fault::Repeated) return {reply, reply};
            return {reply};
        });
        REQUIRE(until([&] { return sent->load(); }));
    }

private:
    FakeSkyWatcherMount board_{alpacacore::test::FakeMountProfile::wave_100i(), clock_};
    std::unique_ptr<alpacacore::TelescopeDriver> driver_;  // last: destroyed before the board it talks to
};

}  // namespace

TEST_CASE(
    "Sky-Watcher - seeded commands keep the reported motion consistent "
    "with the mount",
    "[skywatcher][telescope][unit][skywatcher-sequence]") {
    alpacacore::test::run_mount_sequences({121u, 2097u, 2459u, 68065950u},
                                          [] { return std::make_unique<SkyWatcherSequence>(); });
}

TEST_CASE("Sky-Watcher - shared motion scenarios", "[skywatcher][telescope][unit][mount-scenarios]") {
    alpacacore::test::MountScenarios::run(
        [] { return std::make_unique<SkyWatcherSequence>(); },
        {.skips =
             {
                 {Scenario::RelinkStopsGoToTrackingOff,
                  "the board lands its GOTO before the driver finds the link lost"},
                 {Scenario::JogOverHome,
                  "a MoveAxis fails the AutoHome it interrupts, and Slewing raises that (#3903)"},
                 {Scenario::LostJogReply,
                  "the driver sends a frame with no reply again, so one lost reply fails no start"},
                 {Scenario::DisconnectKeepsGoTo, "the driver runs a GOTO itself, and its Disconnect stops both axes"},
                 {Scenario::FailedParkAbortOutlivesDisconnect,
                  "the park ends by itself before the driver has given up on its stops"},
                 {Scenario::EarlierSlewAbortOutlivesDisconnect, "its Disconnect stops both axes, so no GOTO runs on"},
                 {Scenario::IgnoredStopOutlivesDisconnect,
                  "a Disconnect stops both axes and takes the board's answers for the stop"},
                 {Scenario::NewMotionEndsOwedStop, "its Disconnect stops both axes, so no GOTO runs on"},
                 {Scenario::UnansweredGoToEndsOwedStop, "its Disconnect stops both axes, so no GOTO runs on"},
                 {Scenario::RepeatedMotionEndsOwedStop, "its Disconnect stops both axes, so no Park runs on"},
                 {Scenario::ObeyedStopOwesNothing, "it has no other client: the driver runs the GOTO itself"},
                 {Scenario::UnseenGoToStopIsOwed, "it has no other client: the driver runs the GOTO itself"},
                 {Scenario::IdleStopOwesNothing, "it has no other client: the driver runs the GOTO itself"},
                 {Scenario::VerifiedStopOwesNothing,
                  "the driver runs a GOTO itself, so no other client's runs on the board"},
                 {Scenario::SetParkAfterReconnect, "its Disconnect stops both axes, so no GOTO runs on"},
                 {Scenario::SilentMountDisconnect, "its verified stop of both axes takes longer on a silent board"},
             },
         .refuses_pulse_in_settle = true});
}
