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

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "connect_hold_gate.h"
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

using Fake = alpacacore::test::FakeCelestronHandset;

WireMount make_mount(FakeTaskClock& clock, bool goto_stops_tracking,
                     celestron::CelestronAlignmentSetting alignment = celestron::CelestronAlignmentSetting::Equatorial,
                     std::shared_ptr<Fake>* handset = nullptr) {
    auto fake =
        std::make_shared<Fake>(clock, alpacacore::test::wire_sequence_motion(Fake::conformu_motion_config(), clock));
    // A fork on a wedge, as the fake ConformU row has it: a German mount refuses
    // every GOTO across the meridian.
    fake->model_id.store(Fake::kCpcModel);
    fake->pier_side.store('0');
    fake->goto_stops_tracking.store(goto_stops_tracking);
    const bool alt_az = alignment == celestron::CelestronAlignmentSetting::Auto;  // the CPC is a fork
    (void)fake->responder()(alt_az ? "T\x01" : "T\x03");                          // a client switched tracking on
    if (handset != nullptr) *handset = fake;
    return {.fake = fake,
            .model = fake->motion(),
            .respond = fake->responder(),
            .make_driver =
                [alignment](int port, FakeTaskClock& task_clock) {
                    celestron::ConnectionInfo info;
                    info.type = celestron::ConnectionType::Network;
                    info.host = "127.0.0.1";
                    info.tcp_port = port;
                    info.response_timeout_ms = 800;
                    return celestron::create_celestron_telescope_with_site(0, info, -33.856784, 151.215297, 42.0,
                                                                           /*sync_time_on_connect=*/false, alignment,
                                                                           task_clock);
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
        : SettleMount([goto_stops_tracking](FakeTaskClock& clock) { return make_mount(clock, goto_stops_tracking); }) {}
    explicit SettleMount(const std::function<WireMount(FakeTaskClock&)>& make) : WireSequence(make) { connect(); }

    using WireSequence::call;
    using WireSequence::call_async;
    using WireSequence::driver;
    using WireSequence::jog;
    using WireSequence::lose_stops;
    using WireSequence::lst_hours;
    using WireSequence::miss_stops;
    using WireSequence::moving;
    using WireSequence::poll;
    using WireSequence::start_park;
    using WireSequence::state;
    using WireSequence::stop_by_itself;
    using WireSequence::take_commands;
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
        return alpacacore::util::axis_movement_arcsec({at.ra_hours, at.dec_degrees}, {ra_, kDec});
    }

    static constexpr double kDec = -75.0;
    double ra_ = 0.0;
};

}  // namespace

TEST_CASE(
    "Celestron NexStar - seeded commands keep the reported motion "
    "consistent with the mount",
    "[celestron][telescope][unit][celestron-sequence]") {
    const bool goto_stops_tracking = GENERATE(true, false);
    CAPTURE(goto_stops_tracking);
    alpacacore::test::run_mount_sequences({10u, 2097u, 2459u}, [=] { return make_sequence(goto_stops_tracking); });
}

// The CGX-L firmware 7.18 leaves RA stopped after a GOTO (`goto_stops_tracking`).
TEST_CASE("Celestron NexStar - shared motion scenarios", "[celestron][telescope][unit][mount-scenarios]") {
    const bool goto_stops_tracking = GENERATE(true, false);
    CAPTURE(goto_stops_tracking);
    alpacacore::test::MountScenarios::run([=] { return make_sequence(goto_stops_tracking); },
                                          {.skips = {{Scenario::UnseenGoToStopIsOwed, alpacacore::test::kNoCheckAtRest},
                                                     {Scenario::ParkDuringUnpark, kNoUnpark}},
                                           .one_mount_per_bridge = true});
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

namespace {

// A mount whose GOTO stops tracking, on its way in a GOTO or Park (#4068).
class StoppedTrackingMount : public SettleMount {
public:
    using Alignment = celestron::CelestronAlignmentSetting;

    explicit StoppedTrackingMount(Alignment alignment = Alignment::Equatorial)
        : StoppedTrackingMount(alignment, std::make_shared<std::shared_ptr<Fake>>(),
                               std::make_shared<std::function<void(int)>>(),
                               std::make_shared<std::function<void()>>()) {}

    using SettleMount::drop_link;

    Fake& handset() { return *fake_; }

    // Runs with the mode on the mount's end of the link when it gets a tracking write, before it answers. Set before
    // the driver sends one.
    std::function<void(int)>& before_tracking_write() { return *before_tracking_write_; }

    // Runs on the mount's end of the link when it gets a pier-side read, before it answers. Set it
    // before the mount moves.
    std::function<void()>& before_pier_reply() { return *before_pier_reply_; }

    void start_goto(double ra_offset = 0.0) {
        call([&] { driver().slew_to_coordinates_async(std::fmod(lst_hours() + ra_offset, 24.0), kDec); });
        REQUIRE(until([&] { return state().slewing; }));
    }

    // Both axes jog out of a GOTO, so no axis is left to it.
    void jog_both_axes() {
        start_goto();
        jog(0);
        jog(1);
        REQUIRE_FALSE(state().tracking);
    }

    void stop_jog(int axis) {
        call([&] { driver().move_axis(axis, 0.0); });
    }

    // Tracking starts again, and at no time on a mount that still moves.
    void require_tracks_again() {
        REQUIRE_FALSE(state().tracking);
        const auto tracks_at_rest = [&] {
            const auto now = state();
            REQUIRE_FALSE((now.tracking && moving(now)));
            return now.tracking;
        };
        REQUIRE(until(tracks_at_rest, std::chrono::minutes(1)));
        CHECK(driver().get_tracking());
    }

    // Moves the clock past the pulse, also while a driver thread does not settle.
    void end_pulse() { clock_.advance(30s); }

    void require_idle() {
        REQUIRE(until([&] { return !driver().get_slewing(); }));
    }

    // Whether a tracking write was the last of the tracking and stop commands since the last call. The status poll can
    // send a pass-through read (P) at any time, so only the rate commands of a stop count.
    bool tracking_sent_last() {
        bool last = false;
        for (const auto& command : take_commands()) {
            const bool sets_rate = command[0] == 'P' && command.size() > 3 &&
                                   std::string_view("\x24\x25\x06\x07").find(command[3]) != std::string_view::npos;
            if (command[0] == 'M' || sets_rate) last = false;
            if (command[0] == 'T') last = true;
        }
        return last;
    }

private:
    using Hook = std::shared_ptr<std::function<void(int)>>;
    using PierHook = std::shared_ptr<std::function<void()>>;

    StoppedTrackingMount(Alignment alignment, const std::shared_ptr<std::shared_ptr<Fake>>& handset,
                         const Hook& before_tracking_write, const PierHook& before_pier_reply)
        : SettleMount([&](FakeTaskClock& clock) {
              auto mount = make_mount(clock, true, alignment, handset.get());
              mount.respond = [respond = mount.respond, before_tracking_write,
                               before_pier_reply](const std::string& command) {
                  if (command.size() == 2 && command[0] == 'T' && *before_tracking_write) {
                      (*before_tracking_write)(command[1]);
                  }
                  if (command == "p" && *before_pier_reply) (*before_pier_reply)();
                  return respond(command);
              };
              return mount;
          }),
          fake_(*handset),
          before_tracking_write_(before_tracking_write),
          before_pier_reply_(before_pier_reply) {}

    std::shared_ptr<Fake> fake_;
    Hook before_tracking_write_;
    PierHook before_pier_reply_;
};

}  // namespace

TEST_CASE("Celestron NexStar - tracking starts again once a stopped GOTO or Park is at rest (#4068)",
          "[celestron][telescope][unit]") {
    enum class Stop : std::uint8_t { AbortGoTo, MoveAxisZero, AbortPark, UnparkPark };
    const auto stop = GENERATE(Stop::AbortGoTo, Stop::MoveAxisZero, Stop::AbortPark, Stop::UnparkPark);
    const bool first_stop_missed = GENERATE(false, true);  // the stop check sends it again
    CAPTURE(static_cast<int>(stop), first_stop_missed);
    StoppedTrackingMount m;
    if (stop == Stop::AbortGoTo || stop == Stop::MoveAxisZero) {
        m.start_goto();
    } else {
        m.start_park();
    }
    m.miss_stops(first_stop_missed);
    m.call([&] {
        if (stop == Stop::MoveAxisZero) {
            m.driver().move_axis(1, 0.0);
        } else if (stop == Stop::UnparkPark) {
            m.driver().unpark();
        } else {
            m.driver().abort_slew();
        }
    });
    CHECK(m.moving(m.state()) == first_stop_missed);
    m.miss_stops(false);
    m.require_tracks_again();
    m.require_idle();
}

TEST_CASE("Celestron NexStar - a client's Tracking write during a stopped GOTO wins (#4068)",
          "[celestron][telescope][unit]") {
    const bool tracking = GENERATE(false, true);
    const bool during_stop_check = GENERATE(false, true);
    CAPTURE(tracking, during_stop_check);
    StoppedTrackingMount m;
    m.start_goto();
    const auto write = [&] { m.call([&] { m.driver().set_tracking(tracking); }); };
    if (!during_stop_check) write();
    m.call([&] { m.driver().abort_slew(); });
    REQUIRE(m.driver().get_slewing());
    if (during_stop_check) write();
    m.require_idle();
    m.poll();
    CHECK(m.driver().get_tracking() == tracking);
    CHECK(m.state().tracking == tracking);
}

TEST_CASE("Celestron NexStar - an Alt-Az mount tracks in its own mode after an AbortSlew (#4068)",
          "[celestron][telescope][unit]") {
    StoppedTrackingMount m(StoppedTrackingMount::Alignment::Auto);
    REQUIRE(m.driver().get_alignment_mode() == alpacacore::AlignmentMode::AltAz);
    m.start_goto();
    (void)m.take_commands();
    m.call([&] { m.driver().abort_slew(); });
    m.require_tracks_again();
    const auto commands = m.take_commands();
    CHECK(std::count(commands.begin(), commands.end(), "T\x01") == 1);
}

TEST_CASE("Celestron NexStar - a failed slew or Park leaves the mount tracking (#4068)",
          "[celestron][telescope][unit]") {
    // A slew that stops far from its target or passes its time limit, and a Park whose status reads fail.
    enum class Failure : std::uint8_t { FarMiss, TimeLimit, BlockingFarMiss, BlockingTimeLimit, ParkReads };
    const auto failure = GENERATE(Failure::FarMiss, Failure::TimeLimit, Failure::BlockingFarMiss,
                                  Failure::BlockingTimeLimit, Failure::ParkReads);
    CAPTURE(static_cast<int>(failure));
    constexpr double kFar = 10.0;  // hours: 150 degrees at 1 degree/s, and a slew may take 120 s
    StoppedTrackingMount m;
    std::future<int> blocking;
    if (failure == Failure::ParkReads) {
        m.start_park();
    } else if (failure == Failure::FarMiss || failure == Failure::TimeLimit) {
        m.start_goto(kFar);
    } else {
        blocking = m.call_async([&] {
            return alpacacore::test::error_code_of(
                [&] { m.driver().slew_to_coordinates(std::fmod(m.lst_hours() + kFar, 24.0), SettleMount::kDec); });
        });
        REQUIRE(m.until([&] { return m.state().slewing; }));
    }
    m.poll();
    if (failure == Failure::FarMiss || failure == Failure::BlockingFarMiss) m.stop_by_itself();
    if (failure == Failure::ParkReads) m.handset().malformed_slew_status.store(1);
    const auto failed = [&] {
        return alpacacore::test::error_code_of([&] { (void)m.driver().get_slewing(); }) ==
               alpacacore::AlpacaError::DriverException;
    };
    REQUIRE(m.until(failed, std::chrono::minutes(3)));
    m.handset().malformed_slew_status.store(0);
    REQUIRE(m.until([&] { return m.state().tracking; }));
    CHECK_FALSE(m.moving(m.state()));
    CHECK(failed());
    if (blocking.valid()) CHECK(blocking.get() != 0);
}

// The status reads fail after the driver's own stop, so its check never sees the mount at rest.
TEST_CASE("Celestron NexStar - a stop check that fails keeps the first failure (#4068)",
          "[celestron][telescope][unit]") {
    enum class First : std::uint8_t { Reads, FarMiss, MoveAxisLimit, Abort, AbortStoppedPark, AbortJog };
    const auto first = GENERATE(First::Reads, First::FarMiss, First::MoveAxisLimit, First::Abort,
                                First::AbortStoppedPark, First::AbortJog);
    const bool client_turns_off = GENERATE(false, true);
    CAPTURE(static_cast<int>(first), client_turns_off);
    StoppedTrackingMount m;
    std::string message;
    const auto failed = [&] {
        return alpacacore::test::error_code_of([&] { (void)m.driver().get_slewing(); }, &message) ==
               alpacacore::AlpacaError::DriverException;
    };
    std::string reason;
    if (first == First::MoveAxisLimit) {
        m.driver().set_move_axis_time_limit(5s);
        m.jog_both_axes();
        m.stop_jog(1);
        reason = "ran 5 s, the longest allowed; the driver stopped it";
    } else if (first == First::AbortJog) {  // no GOTO, so the mount tracks on
        m.jog(0);
    } else if (first == First::AbortStoppedPark) {  // Park has sent its own tracking stop
        std::atomic<bool> aborted{false};
        celestron::nexstar_seams_for_testing(m.driver()).slew_body.set([&](celestron::SlewBodyStep step) {
            celestron::SlewBodyHook hook;
            if (step == celestron::SlewBodyStep::ParkTrackingStopped) {
                hook = [&](const auto&) {
                    m.driver().abort_slew();
                    aborted.store(true);
                };
            }
            return hook;
        });
        m.start_park();
        REQUIRE(m.until([&] { return aborted.load(); }, std::chrono::minutes(3)));
        celestron::nexstar_seams_for_testing(m.driver()).slew_body.set(nullptr);
    } else {
        m.start_goto(10.0);  // hours: 150 degrees at 1 degree/s
        m.poll();
        if (first == First::Reads) {
            m.handset().malformed_slew_status.store(1);
            reason = "Slew completion polling failed";
        } else if (first != First::Abort) {
            m.stop_by_itself();
            reason = "from the target";
        }
    }
    if (client_turns_off) m.call([&] { m.driver().set_tracking(false); });
    if (first == First::Abort || first == First::AbortJog) {
        m.call([&] { m.driver().abort_slew(); });
    } else if (first != First::AbortStoppedPark) {
        REQUIRE(m.until(failed, std::chrono::minutes(3)));
    }
    m.handset().malformed_slew_status.store(1);
    const auto check_failed = [&] {
        return failed() && message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos;
    };
    // The polls cannot read the status either, so Slewing raises the link fault until they can (#4146).
    REQUIRE(m.until([&] { return failed() && message.find("communications compromised") != std::string::npos; },
                    std::chrono::minutes(1)));
    static_cast<void>(m.until([] { return false; }, 8s));  // past the three rounds of the check
    m.handset().malformed_slew_status.store(0);
    REQUIRE(m.until(check_failed, 10s));
    CAPTURE(message);
    CHECK(message.find(reason) != std::string::npos);
    CHECK((message.find("the check of the stop failed (") != std::string::npos) == !reason.empty());
    CHECK(message.ends_with("; tracking may be off") == (!client_turns_off && first != First::AbortJog));
    CHECK(m.state().tracking == (!client_turns_off && first == First::AbortJog));
}

TEST_CASE("Celestron NexStar - a MoveAxis that took over a GOTO leaves the mount tracking (#4068)",
          "[celestron][telescope][unit]") {
    const bool capped = GENERATE(false, true);
    const bool both_axes = GENERATE(false, true);
    CAPTURE(capped, both_axes);
    StoppedTrackingMount m;
    if (capped) m.driver().set_move_axis_time_limit(5s);
    if (both_axes) {
        m.jog_both_axes();
    } else {
        m.start_goto();
        m.jog(0);
    }
    if (!capped) {
        m.stop_jog(0);
        if (both_axes) {
            m.poll();
            m.poll();
            CHECK(m.state().axis_moving[1]);  // the stop of one axis leaves the other jog alone
            CHECK_FALSE(m.state().tracking);
            m.stop_jog(1);
        }
    }
    m.require_tracks_again();
}

// The result of the time limit is stored after the slew has claimed the mount, and before its body stops the jog.
TEST_CASE("Celestron NexStar - a slew that takes the last jog at its time limit is not stopped (#4068)",
          "[celestron][telescope][unit]") {
    alpacacore::test::Latch limit_stored;
    std::atomic<int> slew_code{-1};
    StoppedTrackingMount m;
    m.driver().set_move_axis_time_limit(5s);
    m.jog_both_axes();
    m.stop_jog(1);
    const alpacacore::test::CaseLogSink log(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel, std::string_view text) {
            if (text.find("the longest allowed; the driver stopped it") != std::string_view::npos) {
                limit_stored.release();
            }
        });
    auto& seams = celestron::nexstar_seams_for_testing(m.driver());
    seams.slew_spawn.set([&](std::function<void()> body) {
        return std::thread([&limit_stored, body = std::move(body)] {
            limit_stored.block();
            body();
        });
    });
    seams.failure_stop.set([&](celestron::FailureStopStep step) {
        if (step != celestron::FailureStopStep::AxisCapPublish) return;
        slew_code.store(alpacacore::test::error_code_of(
            [&] { m.driver().slew_to_coordinates_async(std::fmod(m.lst_hours() + 2.0, 24.0), SettleMount::kDec); }));
    });
    REQUIRE(m.until([&] { return slew_code.load() != -1; }));
    REQUIRE(slew_code.load() == 0);
    REQUIRE(m.until([&] { return m.state().slewing; }));
    (void)m.take_commands();
    REQUIRE(m.until([&] { return !m.driver().get_slewing(); }, std::chrono::minutes(3)));
    const auto commands = m.take_commands();
    CHECK(std::count(commands.begin(), commands.end(), "M") == 0);
    CHECK(m.state().tracking);
}

TEST_CASE("Celestron NexStar - a stop in the settle time is followed by the tracking command (#4068)",
          "[celestron][telescope][unit]") {
    const bool park = GENERATE(false, true);
    CAPTURE(park);
    StoppedTrackingMount m;
    m.land(90);
    if (park) {
        m.start_park();
        REQUIRE(m.until([&] { return !m.state().slewing; }, std::chrono::minutes(3)));
        m.poll();
        REQUIRE_FALSE(m.driver().get_at_park());
    }
    (void)m.take_commands();
    m.call([&] { m.driver().abort_slew(); });
    m.require_idle();
    CHECK(m.state().tracking);
    CHECK(m.tracking_sent_last());
}

// Park stops tracking after the settle time, just before AtPark.
TEST_CASE("Celestron NexStar - an AbortSlew of a Park that has stopped tracking starts it again (#4068)",
          "[celestron][telescope][unit][park]") {
    enum class After : std::uint8_t { Abort, ClientTurnsOff, ClientOffThenAbort, Unpark };
    const auto after = GENERATE(After::Abort, After::ClientTurnsOff, After::ClientOffThenAbort, After::Unpark);
    CAPTURE(static_cast<int>(after));
    StoppedTrackingMount m;
    std::atomic<bool> stopped{false};
    celestron::nexstar_seams_for_testing(m.driver()).slew_body.set([&](celestron::SlewBodyStep step) {
        celestron::SlewBodyHook hook;
        if (step == celestron::SlewBodyStep::ParkTrackingStopped) {
            hook = [&](const auto&) {
                if (after == After::ClientOffThenAbort) m.driver().set_tracking(false);
                if (after == After::Unpark) {
                    m.driver().unpark();
                } else {
                    m.driver().abort_slew();
                }
                if (after == After::ClientTurnsOff) m.driver().set_tracking(false);
                stopped.store(true);
            };
        }
        return hook;
    });
    m.start_park();
    REQUIRE(m.until([&] { return stopped.load(); }, std::chrono::minutes(3)));
    m.require_idle();
    m.poll();
    CHECK_FALSE(m.driver().get_at_park());
    CHECK(m.state().tracking == (after == After::Abort));
    CHECK(m.driver().get_tracking() == (after == After::Abort));
}

// AbortSlew claims the mount while the reply to Park's tracking stop, or to the stop check's tracking command, is on
// its way. Its own check then sends the tracking command after its stops.
TEST_CASE("Celestron NexStar - an AbortSlew during the driver's own tracking write leaves tracking on (#4068)",
          "[celestron][telescope][unit][park]") {
    const bool park = GENERATE(false, true);
    CAPTURE(park);
    std::atomic<bool> queued{false};
    std::atomic<bool> answered{false};
    std::future<int> aborting;
    StoppedTrackingMount m;
    celestron::nexstar_seams_for_testing(m.driver()).send_queued.set([&] { queued.store(true); });
    m.before_tracking_write() = [&](int mode) {
        if (answered.load() || (mode == 0) != park) return;
        queued.store(false);
        aborting = std::async(std::launch::async,
                              [&] { return alpacacore::test::error_code_of([&] { m.driver().abort_slew(); }); });
        // The stops of AbortSlew wait for the tracking write, so it has claimed the mount.
        static_cast<void>(alpacacore::test::wait_until([&] { return queued.load(); }, 700ms));
        answered.store(true);
    };
    if (park) {
        m.start_park();
    } else {
        m.start_goto();
        m.call([&] { m.driver().abort_slew(); });
    }
    REQUIRE(m.until([&] { return answered.load(); }, std::chrono::minutes(3)));
    REQUIRE(queued.load());
    CHECK(aborting.get() == 0);
    m.require_idle();
    m.poll();
    CHECK(m.tracking_sent_last());
    CHECK_FALSE(m.driver().get_at_park());
    CHECK(m.state().tracking);
    CHECK(m.driver().get_tracking());
}

// The mode that Park ended is given back once, and to no motion after a later Park or a client that turned it off.
TEST_CASE("Celestron NexStar - an aborted Park gives its tracking mode back once (#4068)",
          "[celestron][telescope][unit][park]") {
    enum class Then : std::uint8_t {
        ParkAndAbort,
        ParkAndHome,
        KeypadOffAndHome,
        KeypadOffAndPark,
        ReconnectAndHome,
        HomeAndHome,
    };
    const auto then = GENERATE(Then::ParkAndAbort, Then::ParkAndHome, Then::KeypadOffAndHome, Then::KeypadOffAndPark,
                               Then::ReconnectAndHome, Then::HomeAndHome);
    CAPTURE(static_cast<int>(then));
    StoppedTrackingMount m;
    std::atomic<int> aborts{then == Then::ParkAndAbort ? 2 : 1};
    celestron::nexstar_seams_for_testing(m.driver()).slew_body.set([&](celestron::SlewBodyStep step) {
        celestron::SlewBodyHook hook;
        if (step == celestron::SlewBodyStep::ParkTrackingStopped && aborts.load() > 0) {
            hook = [&](const auto&) {
                m.driver().abort_slew();
                aborts.fetch_sub(1);
            };
        }
        return hook;
    });
    const int left = aborts.load() - 1;
    m.start_park();
    REQUIRE(m.until([&] { return aborts.load() == left; }, std::chrono::minutes(3)));
    if (then == Then::KeypadOffAndHome || then == Then::KeypadOffAndPark) {
        m.require_idle();
        REQUIRE(m.state().tracking);
        (void)m.handset().responder()(std::string("T\0", 2));
        m.poll();
        m.poll();
    } else if (then == Then::ReconnectAndHome) {
        REQUIRE_FALSE(m.state().tracking);  // the check of the abort has not given it back
        m.call([&] { m.driver().set_connected(false); });
        m.call([&] { m.driver().set_connected(true); });
    } else if (then == Then::HomeAndHome) {
        REQUIRE_FALSE(m.state().tracking);  // as above
        m.call([&] { m.driver().find_home(); });
        REQUIRE(m.until([&] { return m.driver().get_at_home(); }));
    } else {
        REQUIRE_FALSE(m.state().tracking);  // as above
        m.call([&] { m.driver().park(); });
        REQUIRE(m.until([&] { return then == Then::ParkAndAbort ? aborts.load() == 0 : m.driver().get_at_park(); },
                        std::chrono::minutes(4)));
    }
    if (then == Then::KeypadOffAndPark) {
        m.start_park();
        m.call([&] { m.driver().abort_slew(); });
    } else if (then != Then::ParkAndAbort) {
        m.call([&] { m.driver().unpark(); });
        REQUIRE_FALSE(m.driver().get_tracking());
        m.call([&] { m.driver().find_home(); });
        m.call([&] { m.driver().abort_slew(); });
    }
    m.require_idle();
    m.poll();
    // The stop owed over the Disconnect (#4029) still owes the mode, and so does an aborted Park.
    CHECK(m.state().tracking == (then == Then::ParkAndAbort || then == Then::ReconnectAndHome));
}

TEST_CASE("Celestron NexStar - a PulseGuide does not end the stop check that owes tracking (#4068)",
          "[celestron][telescope][unit][pulseguide]") {
    StoppedTrackingMount m;
    m.jog_both_axes();
    m.stop_jog(0);
    m.stop_jog(1);
    CHECK(alpacacore::test::error_code_of([&] { m.driver().pulse_guide(0, 500); }) ==
          alpacacore::AlpacaError::InvalidOperation);
    m.require_tracks_again();
    m.require_idle();
    CHECK_NOTHROW(m.call([&] { m.driver().pulse_guide(0, 500); }));
}

// The last jog reaches its time limit while the pulse reads the pier side. The mount answers that read only when the
// stop check that owes tracking has started.
TEST_CASE("Celestron NexStar - a PulseGuide is refused when the stop check starts during its pier read (#4068)",
          "[celestron][telescope][unit][pulseguide]") {
    alpacacore::test::Latch check_started;
    std::atomic<bool> pulse_sent{false};
    StoppedTrackingMount m;
    std::future<int> pulse;
    m.driver().set_move_axis_time_limit(5s);
    m.before_pier_reply() = [&] {
        if (pulse_sent.load()) check_started.block();  // the status poll reads the pier side too
    };
    m.jog_both_axes();
    m.stop_jog(1);
    celestron::nexstar_seams_for_testing(m.driver()).failure_stop.set([&](celestron::FailureStopStep step) {
        if (step == celestron::FailureStopStep::AxisCapPublish) {
            pulse_sent.store(true);
            pulse = std::async(std::launch::async, [&] {
                return alpacacore::test::worker_code_of([&] { m.driver().pulse_guide(0, 500); });
            });
            static_cast<void>(check_started.wait_entered());
        } else if (step == celestron::FailureStopStep::BeforeCheck) {
            check_started.release();
        }
    });
    REQUIRE(m.until([&] { return pulse_sent.load(); }));
    CHECK(check_started.wait_entered());
    CHECK(pulse.get() == alpacacore::AlpacaError::InvalidOperation);
    check_started.release();  // when no check started, or each later pier read waits too
    CHECK_FALSE(m.driver().get_is_pulse_guiding());
    m.require_tracks_again();
}

TEST_CASE("Celestron NexStar - a lost stop does not end the stop check that owes tracking (#4068)",
          "[celestron][telescope][unit]") {
    const bool abort = GENERATE(false, true);
    CAPTURE(abort);
    StoppedTrackingMount m;
    m.jog_both_axes();
    m.stop_jog(0);
    m.stop_jog(1);
    REQUIRE_FALSE(m.driver().get_slewing());  // the check runs for the tracking only
    m.lose_stops(true);
    CHECK_THROWS_AS(m.call([&] { abort ? m.driver().abort_slew() : m.driver().move_axis(0, 0.0); }),
                    alpacacore::AlpacaException);
    m.lose_stops(false);
    REQUIRE(m.until([&] { return m.state().tracking; }, std::chrono::minutes(1)));
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)m.driver().get_slewing(); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.find("stop failed") != std::string::npos);
    m.stop_jog(0);
    CHECK_FALSE(m.driver().get_slewing());
}

// The clock stands still, so the check ends only when the stop wakes it.
TEST_CASE("Celestron NexStar - an answered MoveAxis stop ends an older stop check at once (#4068)",
          "[celestron][telescope][unit]") {
    std::atomic<bool> ended{false};
    StoppedTrackingMount m;
    celestron::nexstar_seams_for_testing(m.driver()).stop_verify_spawn.set([&](std::function<void()> body) {
        return std::thread([&ended, body = std::move(body)] {
            body();
            ended.store(true);
        });
    });
    m.jog(0);
    m.driver().abort_slew();
    REQUIRE_FALSE(ended.load());
    m.driver().move_axis(0, 0.0);
    CHECK(alpacacore::test::wait_until([&] { return ended.load(); }));
    CHECK_FALSE(m.driver().get_slewing());
}

TEST_CASE("Celestron NexStar - a stop check that owes no tracking or has ended refuses no PulseGuide (#4068)",
          "[celestron][telescope][unit][pulseguide]") {
    const bool newer_jog = GENERATE(false, true);
    CAPTURE(newer_jog);
    StoppedTrackingMount m;
    if (newer_jog) {  // it takes the mount from the check that owes tracking
        m.jog_both_axes();
        m.stop_jog(0);
        m.stop_jog(1);
        m.jog(1);
    } else {
        m.jog(1);
        m.call([&] { m.driver().abort_slew(); });
        REQUIRE(m.driver().get_slewing());
    }
    CHECK_NOTHROW(m.call([&] { m.driver().pulse_guide(2, 500); }));
}

// #3306 accepts a pulse beside a jog, once no GOTO drives its axis.
TEST_CASE("Celestron NexStar - the end of the last jog leaves a PulseGuide on the other axis alone (#4068)",
          "[celestron][telescope][unit][pulseguide]") {
    const bool capped = GENERATE(false, true);
    CAPTURE(capped);
    StoppedTrackingMount m;
    if (capped) m.driver().set_move_axis_time_limit(5s);
    m.jog_both_axes();
    m.stop_jog(1);
    m.call([&] { m.driver().pulse_guide(0, 20000); });
    (void)m.take_commands();
    if (!capped) m.stop_jog(0);
    REQUIRE(m.until([&] { return !m.state().axis_moving[0]; }));
    m.poll();
    m.poll();
    REQUIRE(m.driver().get_is_pulse_guiding());
    const auto commands = m.take_commands();
    CHECK(std::none_of(commands.begin(), commands.end(), [](const auto& command) {
        return command[0] == 'M' || command.starts_with("P\x02\x11") || command.starts_with("P\x03\x11\x06");
    }));
    const auto tracks_after_the_pulse = [&] {
        const bool pulses = m.driver().get_is_pulse_guiding();
        const bool tracks = m.state().tracking;
        REQUIRE_FALSE((pulses && tracks));
        return tracks;
    };
    REQUIRE(m.until(tracks_after_the_pulse, std::chrono::minutes(1)));
}

// The clock stands still, so only the Disconnect can end the check's wait for the pulse.
TEST_CASE("Celestron NexStar - a Disconnect ends a stop check that waits for a PulseGuide (#4068)",
          "[celestron][telescope][unit][pulseguide]") {
    StoppedTrackingMount m;
    m.jog_both_axes();
    m.stop_jog(1);
    m.driver().pulse_guide(0, 20000);
    m.driver().move_axis(0, 0.0);
    REQUIRE(m.driver().get_is_pulse_guiding());
    auto disconnect = std::async(
        std::launch::async, [&] { return alpacacore::test::worker_code_of([&] { m.driver().set_connected(false); }); });
    const auto returned = [&] { return disconnect.wait_for(0s) == std::future_status::ready; };
    CHECK(alpacacore::test::wait_until(returned));
    m.end_pulse();  // frees a Disconnect that did not return
    CHECK(disconnect.get() == 0);
    CHECK_FALSE(m.driver().get_connected());
}

TEST_CASE("Celestron NexStar - a stop check that cannot start says that tracking may be off (#4068)",
          "[celestron][telescope][unit]") {
    const bool after_goto = GENERATE(true, false);  // a jog alone owes no tracking
    CAPTURE(after_goto);
    StoppedTrackingMount m;
    if (after_goto) {
        m.jog_both_axes();
        m.stop_jog(0);
    } else {
        m.jog(1);
    }
    std::atomic<bool> refuse{true};
    celestron::nexstar_seams_for_testing(m.driver()).stop_verify_spawn.set([&](std::function<void()> body) {
        if (refuse.load()) throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        return std::thread(std::move(body));
    });
    if (after_goto) {
        m.stop_jog(1);
    } else {
        m.call([&] { m.driver().abort_slew(); });
    }
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)m.driver().get_slewing(); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CAPTURE(message);
    CHECK(message.find("the stop check did not start") != std::string::npos);
    CHECK(message.ends_with("; tracking may be off") == after_goto);
    CHECK(m.state().tracking == !after_goto);
    refuse.store(false);
    m.call([&] { m.driver().abort_slew(); });  // the next stop starts its check
    REQUIRE(m.until([&] { return m.state().tracking; }));
    m.require_idle();
}

TEST_CASE("Celestron NexStar - a failed AbortSlew is sent again at once beside a PulseGuide (#4068)",
          "[celestron][telescope][unit][pulseguide]") {
    StoppedTrackingMount m;
    m.call([&] { m.driver().pulse_guide(0, 20000); });
    m.jog(0);
    m.lose_stops(true);
    CHECK_THROWS_AS(m.call([&] { m.driver().abort_slew(); }), alpacacore::AlpacaException);
    m.lose_stops(false);
    REQUIRE(m.state().axis_moving[0]);
    CHECK(m.until([&] { return !m.state().axis_moving[0]; }, 5s));
}

TEST_CASE("Celestron NexStar - a refused slew start does not lose the tracking owed (#4068)",
          "[celestron][telescope][unit]") {
    StoppedTrackingMount m;
    m.jog_both_axes();
    m.stop_jog(0);
    m.stop_jog(1);
    celestron::nexstar_seams_for_testing(m.driver()).slew_spawn.set([](const std::function<void()>&) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK_THROWS_AS(m.call([&] { m.driver().slew_to_coordinates_async(m.lst_hours(), SettleMount::kDec); }),
                    alpacacore::AlpacaException);
    m.require_tracks_again();
}

TEST_CASE("Celestron NexStar - Slewing raises a tracking command that failed after a stop (#4068)",
          "[celestron][telescope][unit]") {
    const bool only_reply_lost = GENERATE(false, true);  // the mount has obeyed the command
    const bool slew_failed = GENERATE(false, true);
    CAPTURE(only_reply_lost, slew_failed);
    StoppedTrackingMount m;
    m.start_goto(10.0);  // hours: 150 degrees at 1 degree/s
    m.poll();
    (only_reply_lost ? m.handset().lose_next_tracking_reply : m.handset().reject_next_tracking_write).store(true);
    if (slew_failed) {
        m.stop_by_itself();
    } else {
        m.call([&] { m.driver().abort_slew(); });
    }
    std::string message;
    REQUIRE(m.until([&] {
        return alpacacore::test::error_code_of([&] { (void)m.driver().get_slewing(); }, &message) ==
                   alpacacore::AlpacaError::DriverException &&
               message.find("the tracking command failed") != std::string::npos;
    }));
    CAPTURE(message);
    CHECK(message.ends_with("; tracking may be off"));
    CHECK((message.find("from the target") != std::string::npos) == slew_failed);
    CHECK(m.state().tracking == only_reply_lost);
    m.call([&] { m.driver().abort_slew(); });  // the next stop tries again
    REQUIRE(m.until([&] { return m.state().tracking; }));
    m.require_idle();
}

TEST_CASE("Celestron NexStar - the stop of a Connect after a lost link leaves the mount tracking (#4068)",
          "[celestron][telescope][unit]") {
    const bool stopped = GENERATE(false, true);  // the stop check ran for the tracking only
    CAPTURE(stopped);
    StoppedTrackingMount m;
    if (stopped) {
        m.jog_both_axes();
        m.stop_jog(0);
        m.stop_jog(1);
        REQUIRE_FALSE(m.driver().get_slewing());
    } else {
        m.start_goto();
    }
    m.drop_link();
    m.call([&] { m.driver().set_connected(true); });
    m.require_tracks_again();
}

TEST_CASE("Celestron NexStar - the stop owed over a Disconnect leaves the mount tracking (#4029)",
          "[celestron][telescope][unit]") {
    StoppedTrackingMount m;
    m.start_goto();
    m.call([&] { m.driver().abort_slew(); });
    m.call([&] { m.driver().set_connected(false); });
    REQUIRE_FALSE(m.state().tracking);  // the Disconnect ended the check
    m.call([&] { m.driver().set_connected(true); });
    m.require_tracks_again();
}

// A slew, Park, FindHome or session that ended owes no tracking: the next stop sends no tracking command.
TEST_CASE("Celestron NexStar - a finished motion owes no tracking to a later stop (#4068)",
          "[celestron][telescope][unit]") {
    enum class Motion : std::uint8_t { Async, Blocking, Park, FindHome, Disconnected };
    const auto motion = GENERATE(Motion::Async, Motion::Blocking, Motion::Park, Motion::FindHome, Motion::Disconnected);
    CAPTURE(static_cast<int>(motion));
    StoppedTrackingMount m;
    if (motion == Motion::Async) {
        m.start_goto();
        REQUIRE(m.until([&] { return !m.driver().get_slewing(); }, std::chrono::minutes(3)));
    } else if (motion == Motion::Blocking) {
        m.call([&] { m.driver().slew_to_coordinates(m.lst_hours(), SettleMount::kDec); });
    } else if (motion == Motion::Park) {
        m.start_park();
        REQUIRE(m.until([&] { return m.driver().get_at_park(); }, std::chrono::minutes(4)));
        m.call([&] { m.driver().unpark(); });
        m.call([&] { m.driver().set_tracking(true); });
    } else if (motion == Motion::Disconnected) {
        m.start_goto();
        m.call([&] { m.driver().set_connected(false); });
        REQUIRE(m.until([&] { return !m.state().slewing; }, std::chrono::minutes(3)));
    } else {
        m.call([&] { m.driver().find_home(); });
        REQUIRE(m.until([&] { return m.driver().get_at_home(); }));
    }
    if (motion != Motion::Disconnected) m.poll();
    (void)m.take_commands();
    if (motion == Motion::Disconnected) m.call([&] { m.driver().set_connected(true); });
    m.require_idle();
    m.jog(0);
    m.call([&] { m.driver().abort_slew(); });
    REQUIRE(m.driver().get_slewing());  // the stop check runs
    m.require_idle();
    m.poll();
    const auto commands = m.take_commands();
    CHECK(std::none_of(commands.begin(), commands.end(), [](const auto& command) { return command[0] == 'T'; }));
}

// The status poll reads the home search as done while the GOTO runs, or after the slew or Park has claimed the mount
// and before its GOTO goes out. Neither reading ends the GOTO.
TEST_CASE("Celestron NexStar - a GOTO that replaces a FindHome is not taken for the home (#4068)",
          "[celestron][telescope][unit][park]") {
    enum class By : std::uint8_t { Async, Blocking, Park };
    const auto by = GENERATE(By::Async, By::Blocking, By::Park);
    const bool before_goto = GENERATE(false, true);
    CAPTURE(static_cast<int>(by), before_goto);
    std::atomic<bool> claimed{false};
    std::future<int> blocking;
    StoppedTrackingMount m;
    m.handset().hold_home.store(true);
    m.call([&] { m.driver().find_home(); });
    REQUIRE(m.driver().get_slewing());
    const auto on_claim = [&] {
        if (before_goto) {
            m.handset().hold_home.store(false);
            (void)celestron::poll_status_now_for_testing(m.driver());
        }
        claimed.store(true);
    };
    auto& seams = celestron::nexstar_seams_for_testing(m.driver());
    if (by == By::Blocking) {
        seams.slew_dispatch.set([&]() -> std::function<void()> { return on_claim; });
        blocking = m.call_async([&] {
            return alpacacore::test::error_code_of(
                [&] { m.driver().slew_to_coordinates(m.lst_hours(), SettleMount::kDec); });
        });
        REQUIRE(m.until([&] { return m.state().slewing; }));
    } else {
        seams.slew_spawn.set([&](std::function<void()> body) {
            return std::thread([&on_claim, body = std::move(body)] {
                on_claim();
                body();
            });
        });
        by == By::Park ? m.start_park() : m.start_goto();
    }
    REQUIRE(claimed.load());
    m.handset().hold_home.store(false);
    m.poll();
    m.poll();
    REQUIRE(m.state().slewing);
    CHECK(m.driver().get_slewing());
    CHECK_FALSE(m.driver().get_at_home());
    m.call([&] { m.driver().abort_slew(); });
    m.require_tracks_again();
    m.require_idle();
    CHECK_FALSE(m.driver().get_at_home());
    if (blocking.valid()) CHECK(blocking.get() == alpacacore::AlpacaError::InvalidOperation);
}

TEST_CASE("Celestron NexStar - a refused slew or Park start leaves a FindHome running (#4068)",
          "[celestron][telescope][unit][park]") {
    const bool park = GENERATE(false, true);
    CAPTURE(park);
    StoppedTrackingMount m;
    m.handset().hold_home.store(true);
    m.call([&] { m.driver().find_home(); });
    celestron::nexstar_seams_for_testing(m.driver()).slew_spawn.set([](const std::function<void()>&) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    (void)m.take_commands();
    CHECK_THROWS_AS(m.call([&] {
        park ? m.driver().park() : m.driver().slew_to_coordinates_async(m.lst_hours(), SettleMount::kDec);
    }),
                    alpacacore::AlpacaException);
    CHECK_FALSE(m.until([&] { return !m.driver().get_slewing(); }, 5s));
    const auto commands = m.take_commands();  // neither a stop nor a tracking command
    CHECK(std::none_of(commands.begin(), commands.end(),
                       [](const auto& command) { return command[0] == 'M' || command[0] == 'T'; }));
    m.handset().hold_home.store(false);
    CHECK(m.until([&] { return m.driver().get_at_home(); }, 5s));
    CHECK_FALSE(m.driver().get_slewing());
}
