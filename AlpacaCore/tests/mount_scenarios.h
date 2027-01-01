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

#pragma once

// The fixed motion scenarios every mount with a sequence test runs (#3555). Each one is a mount ordering or timing
// bug that was fixed on one driver and could sit in a sibling. A scenario drives the mount's own MountSequence, so it
// gets the same fake, link faults and per-step checks as the seeded sequences. A mount that cannot run one names it
// in its skip list with the reason, and the case prints it.

#include <alpacacore/device_registry.h>
#include <alpacacore/util/motion_guards.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "mount_sequence.h"

namespace alpacacore::test {

enum class Scenario {
    PulseDuringGoTo,
    PulseAfterGoTo,
    ParkEndsJog,
    RelinkStopsGoTo,
    RelinkStopsGoToTrackingOff,
    DisconnectKeepsOwedStop,
    IgnoredRelinkStopRaises,
    AbortKeepsTracking,
    AbortWhileParked,
    AbortDuringPark,
    LateReplyKeepsJog,
    JogEndsGoTo,
    CappedJogEndsGoTo,
    FailedGoToEndsJog,
    SyncKeepsCap,
    SetParkKeepsCap,
    SetParkWhileMoving,
    SetParkAfterReconnect,
    UnparkKeepsCap,
    StopWithoutStatus,
    FailedStopKeepsCap,
    FailedAbortKeepsCap,
    FailedAbortStopsGoTo,
    FailedAbortOutlivesDisconnect,
    FailedParkAbortOutlivesDisconnect,
    EarlierSlewAbortOutlivesDisconnect,
    IgnoredStopOutlivesDisconnect,
    SecondIgnoredStopOutlivesDisconnect,
    NewMotionEndsOwedStop,
    UnansweredGoToEndsOwedStop,
    RepeatedMotionEndsOwedStop,
    VerifiedStopOwesNothing,
    ObeyedStopOwesNothing,
    IdleStopOwesNothing,
    UnseenGoToStopIsOwed,
    LostRenewalKeepsCap,
    LostCapStopRaises,
    BothCapStopsFail,
    JogOverHome,
    TrackingEndsHome,
    LostJogReply,
    TrackingDuringJog,
    TrackingAtDisconnect,
    TrackingAtCapStop,
    StopOneOfTwoJogs,
    DisconnectStopsJog,
    DisconnectAfterPark,
    DisconnectAfterGoTo,
    SilentReplacedJog,
    RemovalStopsJog,
    ShutdownStopsJog,
    UnsentStopIsOwed,
    SilentMountDisconnect,
    DisconnectKeepsGoTo,
    SecondEntryLeavesFirst,
    LostEntryLeavesOther,
    LostEntryKeepsOwedStop,
    AbortHoldsSlewing,
    StoppedParkRaises,
    ParkDuringUnpark,
    SettleHoldsSlewing,
    SettleEnds,
    SettleOfSyncSlewEnds,
    SettleOutlastsPulse,
    PulseNeedsTracking,
    AxisRatesAreMoveAxisRates,
    BlockingSlewEndsWithSession,
    JogDuringPulse,
    RefusedSlewKeepsJog,
    PulseDuringJog,
};

/// Why a driver that sends the AbortSlew of a mount at rest without a stop check skips UnseenGoToStopIsOwed.
inline constexpr const char* kNoCheckAtRest = "it does not check the stop of a mount that it reads as at rest";

/// A scenario a mount does not run, and why.
struct ScenarioSkip {
    Scenario scenario;
    const char* reason;
};

/// What a mount declares to the scenarios: those it skips, and its answer where a scenario allows two.
struct ScenarioTable {
    std::vector<ScenarioSkip> skips{};
    /// A Connect whose stop never verifies fails, where other mounts connect and Slewing raises the failed stop
    /// (#3348). SynScan's Connect checks the stop before it returns.
    bool relink_stop_fails_connect = false;
    /// The bridge drives one mount of this vendor at a time: a second entry's Connect is refused (#3906).
    bool one_mount_per_bridge = false;
    /// A synchronous guide can finish at the driver before the model's pulse ends.
    bool guide_reply_precedes_pulse_end = false;
    /// The stop of a jog may write both motors, so neither can guide while a jog runs.
    bool jog_blocks_both_guide_axes = false;
    /// When not empty, the only scenarios that run: for a second model of a mount that already runs them all.
    std::vector<Scenario> only{};
    /// Runs every `parts`th scenario from number `part`. A mount whose full set comes near run_all_tests.sh's per-test
    /// limit under the nightly sanitizers splits it over several cases, one per part.
    std::size_t part = 0;
    std::size_t parts = 1;
};

class MountScenarios {
public:
    using Make = std::function<std::unique_ptr<MountSequence>()>;

    /// Runs every scenario on a new mount from `make`, each in its own section, except those `table` skips.
    static void run(const Make& make, const ScenarioTable& table) {
        REQUIRE(table.part < table.parts);
        const auto& skips = table.skips;
        std::size_t number = 0;
        for (const auto& [scenario, name, body] : all(make)) {
            if (number++ % table.parts != table.part) continue;
            if (!table.only.empty() && std::count(table.only.begin(), table.only.end(), scenario) == 0) continue;
            DYNAMIC_SECTION(name) {
                const auto skip = std::find_if(skips.begin(), skips.end(),
                                               [&](const ScenarioSkip& s) { return s.scenario == scenario; });
                if (skip != skips.end()) {
                    WARN("Skipped: " << name << ": " << skip->reason);
                } else {
                    body(*make(), table);
                }
            }
        }
    }

    // The common cases refuse invalid arguments. Drivers with stricter motion policies replay these
    // sequences with their own well-formed requests and refusal codes.
    static void refused_jog_keeps_pulse(MountSequence& m, const ScenarioTable& table,
                                        const std::function<void(int)>& refuse) {
        m.connect();
        m.call([&] { m.driver().set_tracking(true); });
        m.pulse_guide(0);  // North, on Dec
        for (int axis : {0, 1}) {
            CAPTURE(axis);
            refuse(axis);
            if (!table.guide_reply_precedes_pulse_end) REQUIRE(m.driver().get_is_pulse_guiding());
            const auto after = m.state();
            REQUIRE(after.pulse_active);
            REQUIRE_FALSE(after.axis_moving[axis]);
        }
        REQUIRE(m.until([&] { return !m.state().pulse_active && !m.driver().get_is_pulse_guiding(); }));
        m.jog(0);
        m.abort(false);
    }

    static void refused_slew_keeps_jogs(MountSequence& m, const std::function<void()>& refuse) {
        m.connect();
        m.call([&] { m.driver().set_tracking(true); });
        m.jog(0);
        m.jog(1);
        const bool tracking = m.state().tracking;
        refuse();
        REQUIRE(m.state().axis_moving[0]);
        REQUIRE(m.state().axis_moving[1]);
        REQUIRE(m.state().tracking == tracking);
        REQUIRE(m.driver().get_slewing());
        m.abort(false);
    }

private:
    /// until() for a call on a thread of its own, which the clock does not know before its first wait: real time bounds
    /// it, so a thread that starts late does not use up the mount's time.
    static bool until_real(MountSequence& m, const std::function<bool()>& done) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
        while (!m.until(done, std::chrono::seconds(1))) {
            if (std::chrono::steady_clock::now() > deadline) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return true;
    }

    // Steps the clock until a blocking slew has returned, so a failed check does not hang in its future's destructor.
    // One that never returns aborts the run, as join_or_abort() does.
    struct EndSlew {
        MountSequence& m;
        const std::function<bool()>& returned;
        ~EndSlew() {
            bool ended = false;
            try {
                ended = m.until(returned, std::chrono::minutes(3));
            } catch (...) {  // NOLINT(bugprone-empty-catch): a failed step leaves `ended` false
            }
            if (!ended) {
                FAIL_CHECK("a blocking slew did not return; aborting instead of hanging in its future's destructor");
                std::abort();
            }
        }
    };

    struct Entry {
        Scenario scenario;
        const char* name;
        std::function<void(MountSequence&, const ScenarioTable&)> body;
    };

    static bool stopped(MountSequence& m) { return !MountSequence::moving(m.state()) && !m.driver().get_slewing(); }

    /// Starts a GOTO and takes `axis` from it with a MoveAxis, which then runs through the next polls.
    static void jog_out_of_goto(MountSequence& m, int axis) {
        // Some mounts end an interrupted GOTO with Tracking off (iOptron), and then refuse the next one.
        if (!m.driver().get_tracking()) m.call([&] { m.driver().set_tracking(true); });
        m.go_to(m.state());
        m.jog(axis);
        m.poll();
        REQUIRE(m.state().axis_moving[axis]);
    }

    /// The interrupted GOTO ends, stopped with the jog or at its target (a firmware may run it on under a jog), and the
    /// driver sends no other. 20 s: past the 8 s Slewing hold and any landing check.
    static void no_further_goto(MountSequence& m) {
        REQUIRE(m.until([&] { return !m.state().slewing; }, std::chrono::minutes(3)));
        REQUIRE_FALSE(m.until([&] { return m.state().slewing; }, std::chrono::seconds(20)));
    }

    // #3905: whether the driver tells a client that the mount may move. False only for a plain Slewing false.
    static bool reports_motion(MountSequence& m) {
        bool slewing = false;
        return error_code_of([&] { slewing = m.driver().get_slewing(); }) != 0 || slewing;
    }

    // A jog nobody stops ends within its cap (60 s) and the stop check behind it. Until then Slewing never reads false.
    static void require_capped(MountSequence& m) {
        if (MountSequence::moving(m.state())) REQUIRE(reports_motion(m));
        REQUIRE(m.until([&] { return !MountSequence::moving(m.state()); }, std::chrono::seconds(90)));
    }

    // `fn` may be refused; what counts is that the jog it met is still bounded, or ended for the driver too.
    static void require_keeps_jog_bounded(MountSequence& m, const std::function<void()>& fn) {
        m.run(0, "MoveAxis axis=0");
        std::string refusal;
        const int code = error_code_of([&] { m.call(fn); }, &refusal);
        INFO("The command answered " << code << " " << refusal);
        m.poll();
        if (!MountSequence::moving(m.state())) {
            REQUIRE(m.until([&] { return !m.driver().get_slewing(); }));
        }
        require_capped(m);
    }

    // The stop `fn` sends never reaches the mount, nor does one the driver sends again within 10 s: only the cap is
    // left.
    static void require_failed_stop_keeps_cap(MountSequence& m, const std::function<void()>& fn) {
        m.run(0, "MoveAxis axis=0");
        m.lose_stops(true);
        // 0 from a driver that sends its stops blind (SynScan's AbortSlew, #4196): Slewing reports the motion instead.
        const int code = error_code_of([&] { m.call(fn); });
        INFO("The stop answered " << code);
        REQUIRE((code != 0 || reports_motion(m)));
        REQUIRE_FALSE(m.until([&] { return !m.state().axis_moving[0]; }, std::chrono::seconds(10)));
        m.lose_stops(false);
        REQUIRE(reports_motion(m));
        require_capped(m);
    }

    /// The mount comes to rest with nothing but what is already on its way: no clock step, no Connect.
    static bool comes_to_rest(MountSequence& m) {
        return wait_until([&] { return !MountSequence::moving(m.state()); }, MountSequence::kBound);
    }

    /// A MoveAxis runs while the server lets go of the device: its last reference is the registry's.
    static void drop_device_while_jogging(MountSequence& m, bool shutdown) {
        m.connect();
        m.jog(0);
        auto& registry = management::DeviceRegistry::instance();
        REQUIRE(registry.register_device(m.release_driver()));
        m.call([&] {
            if (shutdown) {
                registry.clear();
            } else {
                registry.unregister_device(DeviceType::Telescope, 0);
            }
        });
        REQUIRE(comes_to_rest(m));
    }

    /// #4014: `replace` takes the place of a MoveAxis on `axis` while a poll holds the wire, and a Disconnect follows.
    /// The GOTO never reaches the mount, so only a stop ends the jog, whichever of the two sends it.
    static void require_disconnect_stops_replaced_jog(MountSequence& m, int axis,
                                                      const std::function<void(TelescopeDriver&)>& replace) {
        CAPTURE(axis);
        m.connect();
        m.jog(axis);
        m.lose_go_tos(true);
        m.hold_wire();
        std::string refusal;  // a driver that sends the GOTO in the call itself refuses it
        const int code = error_code_of([&] { m.call([&] { replace(m.driver()); }); }, &refusal);
        INFO("The command answered " << code << " " << refusal);
        m.call([&] { m.driver().set_connected(false); });
        REQUIRE_FALSE(m.driver().get_connected());
        // A mount with a park command of its own runs it on, as it does a GOTO.
        REQUIRE(wait_until([&] { return !m.state().axis_moving[axis]; }, MountSequence::kBound));
    }

    /// #4014: the mount falls silent during a MoveAxis, and `replace` sends its first commands, stops included, for
    /// nothing. The jog still runs after the Disconnect, so the next Connect stops it.
    static void require_silent_replaced_jog_stop(MountSequence& m,
                                                 const std::function<void(TelescopeDriver&)>& replace) {
        m.connect();
        m.jog(1);  // Dec: a tracking command ends an RA move on some mounts
        m.go_silent(true);
        REQUIRE(m.until([&] { return !m.driver().get_link_fault().empty(); }));
        (void)m.take_commands();
        (void)error_code_of([&] { m.call([&] { replace(m.driver()); }); });  // a driver that asks the mount refuses it
        (void)wait_until([&] { return m.take_commands().size() > 1; }, std::chrono::seconds(1));
        m.call([&] { m.driver().set_connected(false); });
        REQUIRE(MountSequence::moving(m.state()));
        m.go_silent(false);
        m.connect();
        REQUIRE(m.until([&] { return stopped(m); }));
        m.call([&] { m.driver().set_connected(false); });  // the next mount may need the bridge's one link
    }

    /// #3907: the mount takes none of AbortSlew's stops. Slewing never reads false before the driver gives up on them.
    static void require_abort_reports_motion(MountSequence& m) {
        m.miss_stops(true);
        m.call([&] { m.driver().abort_slew(); });
        REQUIRE(m.until([&] {
            const bool moves = MountSequence::moving(m.state());
            const int code = error_code_of([&] {
                const bool reported = m.driver().get_slewing();
                if (moves) REQUIRE(reported);
            });
            return code != 0 || !MountSequence::moving(m.state());
        }));
        m.miss_stops(false);
        m.call([&] { m.driver().abort_slew(); });
        REQUIRE(m.until([&] { return stopped(m); }));
    }

    /// How a client or the driver ends a MoveAxis. The limit is the 5 s the scenario sets.
    static void end_jog(MountSequence& m, const std::string& stop, int axis) {
        if (stop == "AbortSlew") m.call([&] { m.driver().abort_slew(); });
        if (stop == "MoveAxis 0") m.call([&] { m.driver().move_axis(axis, 0.0); });
        if (stop == "time limit") (void)m.until([] { return false; }, std::chrono::seconds(6));
        if (stop == "Disconnect") m.call([&] { m.driver().set_connected(false); });
    }

    /// #4029: the next Connect stops the mount, and Slewing never reads false before that.
    /// No connect(): it can switch tracking on, which ends a jog of RA on some mounts.
    static void require_connect_stops(MountSequence& m) {
        m.call([&] { m.driver().set_connected(true); });
        REQUIRE(m.until([&] {
            const bool moves = MountSequence::moving(m.state());
            const bool slewing = m.driver().get_slewing();
            if (moves) REQUIRE(slewing);
            return !moves && !slewing;
        }));
    }

    /// #4029: the AbortSlew of the motion under way is lost, and a Disconnect follows before the driver sends another.
    static void require_owed_stop_after_lost_abort(MountSequence& m) {
        m.lose_stops(true);
        (void)error_code_of([&] { m.call([&] { m.driver().abort_slew(); }); });
        (void)error_code_of([&] { m.call([&] { m.driver().set_connected(false); }); });
        m.lose_stops(false);
        REQUIRE(MountSequence::slewing(m.state()));
        require_connect_stops(m);
    }

    /// #4029: a slew is under way at the mount, and the next Connect lets it run on. Slewing raises no failed stop.
    static void require_connect_leaves_slew(MountSequence& m) {
        REQUIRE(m.state().slewing);
        m.connect();
        REQUIRE(m.state().slewing);
        REQUIRE(m.until(
            [&] {
                (void)m.driver().get_slewing();
                return !m.state().slewing;
            },
            std::chrono::minutes(4)));
    }

    /// A GOTO with SlewSettleTime `settle` has ended at the mount, and the driver waits out the settle time.
    static void land_go_to(MountSequence& m, std::chrono::seconds settle) {
        if (!m.driver().get_tracking()) m.call([&] { m.driver().set_tracking(true); });
        m.call([&] { m.driver().set_slew_settle_time(static_cast<int>(settle.count())); });
        m.go_to(m.state());
        REQUIRE(m.until([&] { return !m.state().slewing; }, std::chrono::minutes(3)));
        // Longer than a driver's landing check and landing refinement, which hold Slewing with no settle time too.
        REQUIRE_FALSE(m.until([&] { return !m.driver().get_slewing(); }, std::chrono::seconds(60)));
        REQUIRE_FALSE(MountSequence::moving(m.state()));
    }

    /// A Connect of `m` while another entry's mount is connected, with the answer the vendor gives.
    static void connect_beside_another(MountSequence& m, const ScenarioTable& table) {
        std::string refusal;
        const int code = error_code_of([&] { m.call([&] { m.driver().set_connected(true); }); }, &refusal);
        INFO("Connect answered " << code << " " << refusal);
        REQUIRE((code != 0) == table.one_mount_per_bridge);
        REQUIRE(m.driver().get_connected() != table.one_mount_per_bridge);
    }

    /// Every client command that reaches a mount, to an entry that may refuse it.
    static void send_every_stop(MountSequence& m) {
        (void)error_code_of([&] { m.call([&] { m.driver().abort_slew(); }); });
        (void)error_code_of([&] { m.call([&] { m.driver().move_axis(0, 0.0); }); });
        (void)error_code_of([&] { m.call([&] { m.driver().move_axis(1, m.jog_rate()); }); });
        (void)error_code_of([&] { m.call([&] { m.driver().set_tracking(false); }); });
    }

    static std::vector<Entry> all(const Make& make) {
        return {
            {Scenario::PulseDuringGoTo, "PulseGuide during a GOTO is refused (#2504, #2459, #4113)",
             [](MountSequence& m, const ScenarioTable&) {
                 // The steps one by one: a GOTO that landed within the poll would make the pulse one at rest.
                 m.connect();
                 m.go_to(m.state());
                 m.poll();
                 REQUIRE(MountSequence::slewing(m.state()));
                 for (int duration : {500, 0}) {
                     CAPTURE(duration);
                     const auto code = error_code_of([&] { m.driver().pulse_guide(0, duration); });
                     REQUIRE(code == AlpacaError::InvalidOperation);
                 }
                 m.abort(false);
             }},
            {Scenario::PulseAfterGoTo, "A PulseGuide after a GOTO reports the position the GOTO reached (#3921)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 for (int direction : {2, 0}) {  // Dec is held during the RA pulse, and moves during its own
                     CAPTURE(direction);
                     (void)m.driver().get_declination();  // what the client read before the slew
                     m.go_to(m.state());
                     REQUIRE(m.until([&] { return stopped(m); }, std::chrono::minutes(1)));
                     m.poll();  // no position read between the landing and the pulse
                     m.pulse_guide(direction);
                     REQUIRE(std::abs(m.driver().get_declination() - m.state().dec_degrees) < 0.1);
                     REQUIRE(m.until([&] { return stopped(m) && !m.driver().get_is_pulse_guiding(); }));
                 }
             }},
            {Scenario::ParkEndsJog, "Park ends a MoveAxis, and a PulseGuide after Unpark is accepted (#3700)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.run(0, "MoveAxis axis=1\nPark\nUnpark\nPulseGuide direction=0");
             }},
            {Scenario::RelinkStopsGoTo, "A Connect after a link lost during a GOTO stops the mount (#3709)",
             [](MountSequence& m, const ScenarioTable&) { m.run(0, "GoTo fault=drop"); }},
            {Scenario::RelinkStopsGoToTrackingOff,
             "A Connect after a link lost during a GOTO stops the mount after Tracking=false too (#3921)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 m.go_to(m.state());
                 m.call([&] { m.driver().set_tracking(false); });
                 const double target = m.driver().get_target_declination();
                 m.drop_link();
                 INFO("Dec at the loss " << m.state().dec_degrees << ", target " << target);
                 REQUIRE(MountSequence::slewing(m.state()));
                 m.connect();
                 REQUIRE(m.until([&] { return stopped(m); }));
                 REQUIRE(std::abs(m.state().dec_degrees - target) > 0.5);  // stopped on the way, not landed
             }},
            {Scenario::DisconnectKeepsOwedStop,
             "A Disconnect over a lost link keeps the stop the next Connect owes (#3738, #3739)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.run(0, "MoveAxis axis=0");
                 m.drop_link();
                 m.call([&] { m.driver().set_connected(false); });
                 m.connect();
                 REQUIRE(m.until([&] { return stopped(m); }));
             }},
            {Scenario::IgnoredRelinkStopRaises,
             "A Connect whose stop the mount ignores raises the failed stop (#3293, #3348)",
             [](MountSequence& m, const ScenarioTable& table) {
                 m.run(0, "MoveAxis axis=0");
                 m.drop_link();
                 struct MissedStops {
                     MountSequence& m;
                     ~MissedStops() { m.miss_stops(false); }
                 } missed{m};
                 m.miss_stops(true);
                 std::string refusal;
                 const int code = error_code_of([&] { m.call([&] { m.driver().set_connected(true); }); }, &refusal);
                 INFO("Connect answered " << code << " " << refusal);
                 if (table.relink_stop_fails_connect) {
                     REQUIRE(code != 0);
                     REQUIRE_FALSE(m.driver().get_connected());
                 } else {
                     REQUIRE(code == 0);
                     std::string message;
                     REQUIRE(m.until([&] {
                         return error_code_of([&] { (void)m.driver().get_slewing(); }, &message) ==
                                AlpacaError::DriverException;
                     }));
                     REQUIRE(message.find(util::kStopNotVerifiedText) != std::string::npos);
                 }
                 REQUIRE(MountSequence::moving(m.state()));
             }},
            {Scenario::AbortKeepsTracking, "AbortSlew of a GOTO leaves Tracking on (#3749, #2000)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.run(0, "GoTo\nAbortSlew");
                 REQUIRE(m.driver().get_tracking());
                 REQUIRE(m.state().tracking);
             }},
            {Scenario::AbortWhileParked, "AbortSlew while parked is refused (#2806)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.run(0, "Park");
                 require_alpaca_error([&] { m.call([&] { m.driver().abort_slew(); }); },
                                      AlpacaError::InvalidWhileParked);
                 REQUIRE(m.driver().get_at_park());
                 REQUIRE(m.state().parked);
             }},
            {Scenario::AbortDuringPark, "AbortSlew during Park leaves the mount at rest and unparked (#2604)",
             [](MountSequence& m, const ScenarioTable&) {
                 // Away from the park position first: a fake can read parked from where its axes are.
                 m.run(0, "GoTo");
                 REQUIRE(m.until([&] { return stopped(m); }, std::chrono::minutes(1)));
                 m.start_park();
                 REQUIRE(MountSequence::slewing(m.state()));
                 m.abort(false);
                 REQUIRE(stopped(m));
                 REQUIRE_FALSE(m.driver().get_at_park());
                 REQUIRE_FALSE(m.state().parked);
             }},
            {Scenario::LateReplyKeepsJog, "A poll reply that comes in late does not end a MoveAxis (#3811)",
             [](MountSequence& m, const ScenarioTable&) {
                 // The nightly run's shrunk steps. The refused pulses carry the faults and let the jog run on: the late
                 // reply must hit the poll that shares its tick with OnStep's 7 s MoveAxis re-send, whose status read
                 // goes out at once after the poll's timeout and takes the late reply.
                 m.run(0,
                       "MoveAxis axis=1\nPulseGuide direction=1 fault=cut\nPulseGuide direction=1\n"
                       "PulseGuide direction=0\nPulseGuide direction=1 fault=late");
             }},
            {Scenario::JogEndsGoTo, "A GOTO a MoveAxis interrupted sends no further GOTO after the jog's stop (#3903)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 for (int axis : {0, 1}) {
                     CAPTURE(axis);
                     jog_out_of_goto(m, axis);
                     m.call([&] { m.driver().move_axis(axis, 0.0); });
                     REQUIRE(m.until([&] { return !m.state().axis_moving[axis]; }));
                     no_further_goto(m);
                     REQUIRE(m.until([&] { return stopped(m); }));
                 }
             }},
            {Scenario::CappedJogEndsGoTo,
             "A GOTO a MoveAxis interrupted sends no further GOTO after the jog's time limit (#3903)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 m.driver().set_move_axis_time_limit(std::chrono::seconds(5));
                 jog_out_of_goto(m, 0);
                 // Slewing raises why the driver ended the jog, so only the mount's own state is read.
                 REQUIRE(m.until([&] { return !m.state().axis_moving[0]; }));
                 no_further_goto(m);
             }},
            {Scenario::FailedGoToEndsJog, "A slew over a MoveAxis leaves no axis running when its GOTO is lost (#3905)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.run(0, "MoveAxis axis=0");
                 m.lose_go_tos(true);
                 (void)error_code_of([&] {
                     m.call([&] { m.driver().slew_to_coordinates_async(m.driver().get_right_ascension(), -75); });
                 });
                 REQUIRE(m.until([&] { return !MountSequence::moving(m.state()); }));
                 m.lose_go_tos(false);
             }},
            {Scenario::SyncKeepsCap, "A Sync during a MoveAxis leaves the axis bounded (#3905)",
             [](MountSequence& m, const ScenarioTable&) {
                 require_keeps_jog_bounded(m, [&] {
                     auto& mount = m.driver();
                     mount.sync_to_coordinates(mount.get_right_ascension(), mount.get_declination());
                 });
             }},
            {Scenario::SetParkKeepsCap, "A SetPark during a MoveAxis leaves the axis bounded (#3905)",
             [](MountSequence& m, const ScenarioTable&) {
                 require_keeps_jog_bounded(m, [&] { m.driver().set_park(); });
             }},
            {Scenario::SetParkWhileMoving, "SetPark during a MoveAxis or a GOTO is refused (#3921)",
             [](MountSequence& m, const ScenarioTable&) {
                 const auto set_park_code = [&] {
                     return error_code_of([&] { m.call([&] { m.driver().set_park(); }); });
                 };
                 m.connect();
                 for (int axis : {0, 1}) {
                     CAPTURE(axis);
                     m.jog(axis);
                     REQUIRE(set_park_code() == AlpacaError::InvalidOperation);
                     REQUIRE(m.state().axis_moving[axis]);
                     m.call([&] { m.driver().move_axis(axis, 0.0); });
                     REQUIRE(m.until([&] { return stopped(m); }));
                 }
                 m.go_to(m.state());
                 REQUIRE(set_park_code() == AlpacaError::InvalidOperation);
                 REQUIRE(MountSequence::slewing(m.state()));
                 // A stop that went out is not a stopped mount: this one moves on, and Slewing says so.
                 m.miss_stops(true);
                 m.call([&] { m.driver().abort_slew(); });
                 REQUIRE(m.driver().get_slewing());
                 REQUIRE(set_park_code() == AlpacaError::InvalidOperation);
                 m.abort(false);
                 REQUIRE(m.until([&] { return stopped(m); }));
                 REQUIRE(set_park_code() == 0);
                 // The settle time is part of the slew: Slewing reads true, and the slew is not complete.
                 land_go_to(m, std::chrono::seconds(90));
                 REQUIRE(set_park_code() == AlpacaError::InvalidOperation);
                 m.call([&] { m.driver().abort_slew(); });
                 REQUIRE(m.until([&] { return stopped(m); }));
                 REQUIRE(set_park_code() == 0);
             }},
            {Scenario::SetParkAfterReconnect, "SetPark is refused while a GOTO from before a Connect runs on (#3921)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 m.go_to(m.state());
                 m.call([&] { m.driver().set_connected(false); });
                 m.connect();
                 REQUIRE(m.until([&] { return m.driver().get_slewing(); }));
                 REQUIRE(m.state().slewing);
                 REQUIRE(error_code_of([&] { m.call([&] { m.driver().set_park(); }); }) ==
                         AlpacaError::InvalidOperation);
             }},
            {Scenario::UnparkKeepsCap, "An Unpark during a MoveAxis leaves the axis bounded (#3905)",
             [](MountSequence& m, const ScenarioTable&) {
                 require_keeps_jog_bounded(m, [&] { m.driver().unpark(); });
             }},
            {Scenario::StopWithoutStatus, "MoveAxis at rate 0 stops the axis when no status read is answered (#3905)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.run(0, "MoveAxis axis=0");
                 m.lose_status_reads(true);
                 // Three failed polls: the last status is too old to serve, and the driver has latched the fault.
                 for (int n = 0; n < 3; ++n) m.poll();
                 REQUIRE_FALSE(m.driver().get_link_fault().empty());
                 std::string refusal;
                 const int code = error_code_of([&] { m.call([&] { m.driver().move_axis(0, 0.0); }); }, &refusal);
                 INFO("The stop answered " << code << " " << refusal);
                 REQUIRE(wait_until([&] { return !MountSequence::moving(m.state()); }, MountSequence::kBound));
                 m.lose_status_reads(false);
             }},
            {Scenario::FailedStopKeepsCap, "A MoveAxis at rate 0 that fails keeps Slewing and the cap (#3905)",
             [](MountSequence& m, const ScenarioTable&) {
                 require_failed_stop_keeps_cap(m, [&] { m.driver().move_axis(0, 0.0); });
             }},
            {Scenario::FailedAbortKeepsCap, "An AbortSlew of a MoveAxis that fails keeps Slewing and the cap (#3905)",
             [](MountSequence& m, const ScenarioTable&) {
                 require_failed_stop_keeps_cap(m, [&] { m.driver().abort_slew(); });
             }},
            {Scenario::FailedAbortStopsGoTo, "A GOTO whose AbortSlew was lost is stopped by the driver itself (#3921)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 m.go_to(m.state());
                 const double target = m.driver().get_target_declination();
                 m.lose_stops(true);
                 // 0 from a driver that sends its stops blind: only its stop check can find out.
                 const int code = error_code_of([&] { m.call([&] { m.driver().abort_slew(); }); });
                 INFO("AbortSlew answered " << code);
                 m.lose_stops(false);
                 REQUIRE(MountSequence::slewing(m.state()));
                 REQUIRE(reports_motion(m));
                 REQUIRE(m.until([&] { return !MountSequence::moving(m.state()); }, std::chrono::minutes(1)));
                 const double dec = m.state().dec_degrees;
                 INFO("The mount came to rest at Dec " << dec);
                 REQUIRE(std::abs(dec - target) > 1);  // short of the target: stopped, not landed
             }},
            {Scenario::FailedAbortOutlivesDisconnect,
             "A GOTO whose AbortSlew was lost is stopped by the next Connect after a Disconnect (#4012, #4029)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 m.go_to(m.state());
                 const double target = m.driver().get_target_declination();
                 require_owed_stop_after_lost_abort(m);
                 INFO("The mount came to rest at Dec " << m.state().dec_degrees);
                 REQUIRE(std::abs(m.state().dec_degrees - target) > 1);  // stopped on the way, not landed
             }},
            {Scenario::FailedParkAbortOutlivesDisconnect,
             "A Park whose AbortSlew was lost is stopped by the next Connect after a Disconnect (#4029)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 m.start_park();
                 require_owed_stop_after_lost_abort(m);
                 REQUIRE_FALSE(m.state().parked);
                 REQUIRE_FALSE(m.driver().get_at_park());
             }},
            {Scenario::EarlierSlewAbortOutlivesDisconnect,
             "A lost AbortSlew of a GOTO from an earlier session is sent by the next Connect (#4029)",
             [make](MountSequence&, const ScenarioTable&) {
                 struct Case {
                     bool answered;  // the mount ignores the stop, or does not get it
                     bool wait;      // the Disconnect comes 2 s after the AbortSlew
                 };
                 for (const Case c : {Case{false, false}, Case{true, false}, Case{false, true}, Case{true, true}}) {
                     CAPTURE(c.answered, c.wait);
                     const auto m = make();
                     m->connect();
                     m->go_to(m->state());
                     const double target = m->driver().get_target_declination();
                     m->call([&] { m->driver().set_connected(false); });
                     m->connect();
                     REQUIRE(m->until([&] { return m->driver().get_slewing(); }));
                     REQUIRE(m->state().slewing);
                     c.answered ? m->miss_stops(true) : m->lose_stops(true);
                     (void)error_code_of([&] { m->call([&] { m->driver().abort_slew(); }); });
                     if (c.wait) m->poll();
                     (void)error_code_of([&] { m->call([&] { m->driver().set_connected(false); }); });
                     c.answered ? m->miss_stops(false) : m->lose_stops(false);
                     REQUIRE(m->state().slewing);
                     require_connect_stops(*m);
                     REQUIRE(std::abs(m->state().dec_degrees - target) > 1);  // stopped on the way, not landed
                 }
             }},
            {Scenario::IgnoredStopOutlivesDisconnect,
             "A MoveAxis whose stop the mount ignored is stopped by the next Connect after a Disconnect (#4029)",
             [make](MountSequence&, const ScenarioTable&) {
                 // No MoveAxis 0: most drivers take its answer for the stop and check nothing.
                 for (const std::string& stop : std::vector<std::string>{"AbortSlew", "time limit"}) {
                     for (int axis : {0, 1}) {
                         for (bool check_ends : {false, true}) {
                             CAPTURE(stop, axis, check_ends);
                             const auto m = make();
                             m->connect();
                             m->driver().set_move_axis_time_limit(std::chrono::seconds(5));
                             m->jog(axis);
                             m->miss_stops(true);
                             end_jog(*m, stop, axis);
                             if (check_ends) {
                                 REQUIRE(m->until(
                                     [&] { return error_code_of([&] { (void)m->driver().get_slewing(); }) != 0; }));
                             }
                             (void)error_code_of([&] { m->call([&] { m->driver().set_connected(false); }); });
                             m->miss_stops(false);
                             REQUIRE(m->state().axis_moving[axis]);
                             require_connect_stops(*m);
                         }
                     }
                 }
             }},
            {Scenario::SecondIgnoredStopOutlivesDisconnect,
             "A MoveAxis whose limit stop and MoveAxis 0 the mount ignored is stopped by the next Connect (#4396)",
             [make](MountSequence&, const ScenarioTable&) {
                 for (int axis : {0, 1}) {
                     for (bool check_ends : {false, true}) {
                         CAPTURE(axis, check_ends);
                         const auto m = make();
                         m->connect();
                         m->driver().set_move_axis_time_limit(std::chrono::seconds(5));
                         m->jog(axis);
                         m->miss_stops(true);
                         end_jog(*m, "time limit", axis);
                         if (check_ends) {
                             REQUIRE(m->until(
                                 [&] { return error_code_of([&] { (void)m->driver().get_slewing(); }) != 0; }));
                         }
                         (void)error_code_of([&] { end_jog(*m, "MoveAxis 0", axis); });
                         (void)error_code_of([&] { m->call([&] { m->driver().set_connected(false); }); });
                         m->miss_stops(false);
                         REQUIRE(m->state().axis_moving[axis]);
                         require_connect_stops(*m);
                     }
                 }
             }},
            {Scenario::NewMotionEndsOwedStop,
             "A GOTO, Park or FindHome accepted after a lost AbortSlew gets no stop from the next Connect (#4029)",
             [make](MountSequence&, const ScenarioTable&) {
                 struct Case {
                     std::string motion;
                     bool jog;  // the AbortSlew was for a MoveAxis, and its check has failed
                 };
                 for (const Case& c : std::vector<Case>{{"GOTO", false},
                                                        {"Park", false},
                                                        {"FindHome", false},
                                                        {"GOTO", true},
                                                        {"Park", true},
                                                        {"FindHome", true}}) {
                     const std::string& motion = c.motion;
                     CAPTURE(motion, c.jog);
                     const auto m = make();
                     m->connect();
                     if (motion == "FindHome" && !m->driver().get_can_find_home()) continue;
                     if (c.jog) {
                         m->jog(1);
                         m->miss_stops(true);
                         end_jog(*m, "AbortSlew", 1);
                         REQUIRE(
                             m->until([&] { return error_code_of([&] { (void)m->driver().get_slewing(); }) != 0; }));
                         m->miss_stops(false);
                     } else {
                         m->go_to(m->state());
                         m->lose_stops(true);
                         (void)error_code_of([&] { m->call([&] { m->driver().abort_slew(); }); });
                         m->lose_stops(false);
                     }
                     if (!m->driver().get_tracking()) m->call([&] { m->driver().set_tracking(true); });
                     if (motion == "GOTO") {
                         if (error_code_of([&] { m->go_to(m->state()); }) != 0) {
                             // The mount takes no GOTO during a motion (OnStep). Let that one end by itself first.
                             m->miss_stops(true);
                             if (c.jog) m->stop_by_itself();
                             REQUIRE(
                                 m->until([&] { return !MountSequence::moving(m->state()); }, std::chrono::minutes(1)));
                             m->miss_stops(false);
                             m->go_to(m->state());
                         }
                         m->poll();  // the GOTO can wait for the restore of the AbortSlew before it (SynScan, #4196)
                     } else if (motion == "Park") {
                         m->start_park();
                         m->poll();  // a driver can stop the GOTO first
                         m->poll();
                     } else {
                         m->call([&] { m->driver().find_home(); });
                         if (c.jog && !m->until([&] { return m->state().slewing; })) continue;  // the fake stays still
                     }
                     m->call([&] { m->driver().set_connected(false); });
                     require_connect_leaves_slew(*m);
                 }
             }},
            {Scenario::UnansweredGoToEndsOwedStop,
             "A GOTO whose reply the Disconnect did not wait for gets no stop from the next Connect (#4029)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 m.go_to(m.state());
                 m.call([&] { m.driver().abort_slew(); });
                 if (!m.driver().get_tracking()) m.call([&] { m.driver().set_tracking(true); });
                 const auto sent = m.hold_go_to_reply();
                 auto slew = std::async(std::launch::async, [&] {
                     return error_code_of([&] { m.driver().slew_to_coordinates_async(m.state().ra_hours, -75.0); });
                 });
                 const bool on_its_way = wait_until(sent, MountSequence::kBound);  // no REQUIRE: the slew still runs
                 m.call([&] { m.driver().set_connected(false); });
                 (void)slew.get();
                 REQUIRE(on_its_way);
                 REQUIRE(wait_until([&] { return m.state().slewing; }, MountSequence::kBound));
                 require_connect_leaves_slew(m);
             }},
            {Scenario::RepeatedMotionEndsOwedStop,
             "A Park or FindHome asked for again after a lost AbortSlew gets no stop from the next Connect (#4029)",
             [make](MountSequence&, const ScenarioTable&) {
                 struct Case {
                     bool home;
                     bool answered;  // the mount ignores the stop, or does not get it
                     bool landed;    // the mount is there already when the client asks again
                 };
                 for (bool home : {false, true}) {
                     for (const Case c : {Case{home, false, false}, Case{home, true, false}, Case{home, false, true},
                                          Case{home, true, true}}) {
                         CAPTURE(c.home, c.answered, c.landed);
                         const auto m = make();
                         m->connect();
                         if (home && !m->driver().get_can_find_home()) continue;
                         const auto send = [&] {
                             m->call([&] { home ? m->driver().find_home() : m->driver().park(); });
                         };
                         send();
                         if (!m->until([&] { return m->state().slewing; })) {
                             REQUIRE(home);  // a fake whose home search does not move it
                             continue;
                         }
                         c.answered ? m->miss_stops(true) : m->lose_stops(true);
                         (void)error_code_of([&] { m->call([&] { m->driver().abort_slew(); }); });
                         if (c.landed) {
                             REQUIRE(m->until([&] { return !m->state().slewing; }, std::chrono::minutes(4)));
                             if (!c.answered) m->poll();  // the driver has read it: AtPark or AtHome is true
                         }
                         c.answered ? m->miss_stops(false) : m->lose_stops(false);
                         REQUIRE(m->state().slewing != c.landed);
                         send();
                         if (c.landed) {  // at once where that sent nothing, so no more polls show the mount at rest
                             REQUIRE(
                                 m->until([&] { return home ? m->driver().get_at_home() : m->driver().get_at_park(); },
                                          std::chrono::minutes(1)));
                         } else {
                             m->poll();  // it can wait for the restore of the AbortSlew before it (SynScan, #4196)
                             REQUIRE(m->until([&] { return m->state().slewing; }));
                         }
                         m->call([&] { m->driver().set_connected(false); });
                         if (c.landed) m->other_client_slews();
                         require_connect_leaves_slew(*m);
                     }
                 }
             }},
            {Scenario::VerifiedStopOwesNothing,
             "A Connect after a verified stop or the stop of a Disconnect sends no stop (#4029)",
             [make](MountSequence&, const ScenarioTable&) {
                 for (int axis : {0, 1}) {
                     for (const std::string& stop :
                          std::vector<std::string>{"AbortSlew of a GOTO", "AbortSlew", "MoveAxis 0", "time limit",
                                                   "second AbortSlew", "Disconnect", "time limit of the other axis"}) {
                         CAPTURE(stop, axis);
                         const auto m = make();
                         m->connect();
                         m->driver().set_move_axis_time_limit(std::chrono::seconds(5));
                         if (stop == "AbortSlew of a GOTO") {
                             m->go_to(m->state());
                             m->abort(false);
                         } else {
                             if (stop == "time limit of the other axis") {
                                 m->jog(1 - axis);
                                 m->driver().set_move_axis_time_limit(std::chrono::seconds(300));
                                 (void)m->until([] { return false; }, std::chrono::seconds(1));
                             }
                             m->jog(axis);
                             if (stop == "time limit of the other axis") {
                                 (void)m->until([] { return false; }, std::chrono::seconds(8));  // the check has ended
                                 REQUIRE_FALSE(m->state().axis_moving[1 - axis]);  // TheSkyX stops the other axis too
                                 end_jog(*m, "Disconnect", axis);
                             } else if (stop == "second AbortSlew") {  // no check has verified the first one
                                 m->miss_stops(true);
                                 end_jog(*m, "AbortSlew", axis);
                                 REQUIRE(m->until(
                                     [&] { return error_code_of([&] { (void)m->driver().get_slewing(); }) != 0; }));
                                 m->miss_stops(false);
                                 end_jog(*m, "AbortSlew", axis);
                             } else {
                                 end_jog(*m, stop, axis);
                             }
                             // Slewing raises why the driver ended a jog at its limit, once the stop is verified.
                             REQUIRE(m->until([&] {
                                 bool slewing = true;
                                 const int code = error_code_of([&] { slewing = m->driver().get_slewing(); });
                                 return !MountSequence::moving(m->state()) && (code != 0 || !slewing);
                             }));
                         }
                         // The check of the stop ends. After an AbortSlew, that is before two polls show rest.
                         const bool aborted = stop.find("AbortSlew") != std::string::npos;
                         (void)m->until([] { return false; }, std::chrono::seconds(aborted ? 1 : 3));
                         m->call([&] { m->driver().set_connected(false); });
                         m->other_client_slews();
                         require_connect_leaves_slew(*m);
                     }
                 }
             }},
            {Scenario::ObeyedStopOwesNothing,
             "A stop that the mount obeyed owes nothing when another command ended its check (#4029)",
             [make](MountSequence&, const ScenarioTable&) {
                 for (const std::string& next :
                      std::vector<std::string>{"MoveAxis 0", "MoveAxis 1", "MoveAxis 1 after a resent stop",
                                               "lost GOTO", "lost GOTO after a resent stop", "Tracking"}) {
                     CAPTURE(next);
                     const auto m = make();
                     m->connect();
                     m->go_to(m->state());
                     const bool resent = next.ends_with("resent stop");  // the check sends it, the call could not
                     if (resent) m->lose_stops(true);
                     const int code = error_code_of([&] { m->call([&] { m->driver().abort_slew(); }); });
                     if (resent) {
                         m->lose_stops(false);
                         REQUIRE(m->until([&] { return !MountSequence::moving(m->state()); }));
                     } else {
                         REQUIRE(code == 0);
                     }
                     if (next.starts_with("MoveAxis")) {
                         const int axis = next.starts_with("MoveAxis 0") ? 0 : 1;
                         m->jog(axis);
                         end_jog(*m, "MoveAxis 0", axis);
                     } else if (next.starts_with("lost GOTO")) {
                         m->lose_go_tos(true);
                         if (!m->driver().get_tracking()) m->call([&] { m->driver().set_tracking(true); });
                         const int refused = error_code_of([&] {
                             m->call([&] { m->driver().slew_to_coordinates_async(m->state().ra_hours, -75.0); });
                         });
                         // Slewing raises it: once the reply timeout has passed, which is real time, or where no reply
                         // is due, once the mount has not started in time.
                         const auto raised = [&] {
                             return error_code_of([&] { (void)m->driver().get_slewing(); }) != 0;
                         };
                         if (refused == 0 && !wait_until(raised, std::chrono::seconds(5))) REQUIRE(m->until(raised));
                         m->lose_go_tos(false);
                     } else {
                         m->call([&] { m->driver().set_tracking(false); });
                         m->call([&] { m->driver().set_tracking(true); });
                     }
                     (void)m->until([] { return false; }, std::chrono::seconds(15));
                     REQUIRE_FALSE(MountSequence::moving(m->state()));
                     m->call([&] { m->driver().set_connected(false); });
                     m->other_client_slews();
                     require_connect_leaves_slew(*m);
                 }
             }},
            {Scenario::IdleStopOwesNothing, "An AbortSlew of a mount at rest owes nothing to the next Connect (#4029)",
             [make](MountSequence&, const ScenarioTable&) {
                 for (const std::string& before : std::vector<std::string>{"nothing", "AbortSlew", "landed GOTO"}) {
                     CAPTURE(before);
                     const auto m = make();
                     m->connect();
                     m->poll();
                     m->poll();
                     if (before == "AbortSlew") m->call([&] { m->driver().abort_slew(); });
                     if (before == "landed GOTO") {
                         m->go_to(m->state());
                         REQUIRE(m->until([&] { return !m->state().slewing && !m->driver().get_slewing(); },
                                          std::chrono::minutes(4)));
                     }
                     m->call([&] { m->driver().abort_slew(); });
                     m->call([&] { m->driver().set_connected(false); });  // before the check of the stop has ended
                     m->other_client_slews();
                     require_connect_leaves_slew(*m);
                 }
                 // The stop check may send the stop again before the Disconnect: the stop of the AbortSlew was lost, or
                 // the check gets no status.
                 struct Case {
                     bool lost_stop;
                     int steps;
                 };
                 for (const Case c : {Case{true, 0}, Case{true, 4}, Case{true, 5}, Case{false, 5}}) {
                     CAPTURE(c.lost_stop, c.steps);
                     const auto m = make();
                     m->connect();
                     m->poll();
                     m->poll();
                     if (c.lost_stop) m->lose_stops(true);
                     (void)error_code_of([&] { m->call([&] { m->driver().abort_slew(); }); });
                     if (c.lost_stop && c.steps > 0) m->lose_stops(false);
                     if (!c.lost_stop) m->lose_status_reads(true);
                     int step = 0;
                     (void)m->until([&] { return step++ == c.steps; });
                     m->call([&] { m->driver().set_connected(false); });
                     c.lost_stop ? m->lose_stops(false) : m->lose_status_reads(false);
                     m->other_client_slews();
                     require_connect_leaves_slew(*m);
                 }
             }},
            {Scenario::UnseenGoToStopIsOwed,
             "An AbortSlew whose check reads a GOTO that the driver had not seen is owed to the next Connect (#4029)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 m.poll();
                 m.poll();
                 m.miss_stops(true);
                 const double target = m.state().dec_degrees < -60 ? -50 : -75;  // of the slew below
                 m.other_client_slews();  // no poll reads it before the AbortSlew
                 m.call([&] { m.driver().abort_slew(); });
                 int step = 0;
                 (void)m.until([&] { return step++ == 5; });  // the check sends the stop again
                 m.call([&] { m.driver().set_connected(false); });
                 m.miss_stops(false);
                 REQUIRE(m.state().slewing);
                 require_connect_stops(m);
                 REQUIRE(std::abs(m.state().dec_degrees - target) > 1);  // stopped on the way, not landed
             }},
            {Scenario::LostRenewalKeepsCap, "A second MoveAxis whose stop is lost leaves the axis bounded (#3921)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.run(0, "MoveAxis axis=0");
                 m.lose_stops(true);
                 // Refused where the driver stops the axis first; a mount that changes the rate in flight takes it.
                 (void)error_code_of([&] { m.call([&] { m.driver().move_axis(0, m.jog_rate() / 2); }); });
                 m.lose_stops(false);
                 require_capped(m);
             }},
            {Scenario::LostCapStopRaises,
             "A slow MoveAxis whose cap stops are all lost is not reported as stopped (#3905)",
             [](MountSequence& m, const ScenarioTable&) {
                 // Slower than the still tolerance (30 arcsec in 500 ms), so two position reads agree while it moves.
                 m.connect();
                 const auto [low, high] = m.driver().get_axis_rate_ranges(0).at(0);
                 const double slow = std::clamp(0.005, low, high);  // a mount can offer fixed rates only (#3909)
                 REQUIRE(slow < 60.0 / 3600.0);
                 m.call([&] { m.driver().move_axis(0, slow); });
                 REQUIRE(MountSequence::moving(m.state()));  // Sky-Watcher's sequence reads a jog this slow as a pulse
                 m.lose_stops(true);
                 std::string kept;
                 REQUIRE(m.until([&] { return error_code_of([&] { (void)m.driver().get_slewing(); }, &kept) != 0; },
                                 std::chrono::seconds(90)));
                 CHECK(MountSequence::moving(m.state()));
                 CHECK(kept.find(util::kStopNotVerifiedText) != std::string::npos);
             }},
            {Scenario::BothCapStopsFail, "Slewing reports both unverified MoveAxis stops in failure order (#4194)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 // Stagger the deadlines so the first verification ends before the other cap sends its stop.
                 m.driver().set_move_axis_time_limit(std::chrono::seconds(10));
                 m.jog(1);
                 m.driver().set_move_axis_time_limit(std::chrono::seconds(20));
                 m.jog(0);
                 m.miss_stops(true);
                 std::string message;
                 const auto failed = [&] {
                     return error_code_of([&] { (void)m.driver().get_slewing(); }, &message) ==
                                AlpacaError::DriverException &&
                            message.find(util::kStopNotVerifiedText) != std::string::npos;
                 };
                 REQUIRE(m.until(failed));
                 const auto first = message;
                 const std::string failure =
                     " s, the longest allowed; the stop failed: " + std::string(util::kStopNotVerifiedText);
                 REQUIRE(first == "MoveAxis on axis 1 ran 10" + failure);
                 REQUIRE(m.until([&] { return failed() && message != first; }));
                 CHECK(message == first + "; MoveAxis on axis 0 ran 20" + failure);
                 m.miss_stops(false);
             }},
            {Scenario::JogOverHome, "Slewing reads false after a MoveAxis over FindHome was stopped (#3905)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 m.call([&] { m.driver().find_home(); });
                 m.jog(0);
                 // The home on the other axis ends by itself, where the mount goes on with it.
                 REQUIRE(m.until([&] { return !m.state().slewing; }, std::chrono::minutes(3)));
                 m.poll();
                 m.call([&] { m.driver().move_axis(0, 0.0); });
                 REQUIRE(m.until([&] { return stopped(m); }));
             }},
            {Scenario::TrackingEndsHome, "AtHome reads false once Tracking is turned on after FindHome (#3921)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 m.call([&] { m.driver().find_home(); });
                 REQUIRE(m.until([&] { return m.driver().get_at_home() && !m.driver().get_slewing(); },
                                 std::chrono::minutes(5)));
                 m.call([&] { m.driver().set_tracking(true); });
                 m.poll();
                 REQUIRE_FALSE(m.driver().get_at_home());
             }},
            {Scenario::LostJogReply, "A MoveAxis start with a lost reply leaves the axis bounded (#3905)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 m.lose_jog_reply();
                 REQUIRE(error_code_of([&] { m.call([&] { m.driver().move_axis(0, m.jog_rate()); }); }) != 0);
                 require_capped(m);
             }},
            {Scenario::TrackingDuringJog, "The last Tracking write during a MoveAxis wins (#4215)",
             [make](MountSequence&, const ScenarioTable&) {
                 enum class Jog { Single, Both, Unchanged, Timed };
                 for (bool tracking : {false, true}) {
                     for (auto jog : {Jog::Single, Jog::Both, Jog::Unchanged, Jog::Timed}) {
                         CAPTURE(tracking, jog);
                         const auto m = make();
                         m->connect();
                         const bool initial = jog == Jog::Unchanged ? tracking : !tracking;
                         m->call([&] { m->driver().set_tracking(initial); });
                         REQUIRE(m->until([&] { return m->state().tracking == initial; }));
                         if (jog == Jog::Timed) m->driver().set_move_axis_time_limit(std::chrono::seconds(5));
                         m->jog(0);
                         if (jog == Jog::Both) m->jog(1);
                         m->call([&] { m->driver().set_tracking(tracking); });
                         end_jog(*m, jog == Jog::Timed ? "time limit" : "MoveAxis 0", 0);
                         if (jog == Jog::Both) end_jog(*m, "MoveAxis 0", 1);
                         // An asynchronous stop can restore tracking only after the encoders settle (#4316).
                         // A time limit instead leaves Slewing raising the cap error.
                         if (jog != Jog::Timed) REQUIRE(m->reads_idle());
                         REQUIRE(comes_to_rest(*m));
                         CHECK(m->state().tracking == tracking);
                     }
                 }
             }},
            {Scenario::TrackingAtDisconnect, "Disconnect keeps the Tracking write during a MoveAxis (#4215)",
             [](MountSequence& m, const ScenarioTable&) {
                 for (bool tracking : {false, true}) {
                     CAPTURE(tracking);
                     m.connect();
                     m.call([&] { m.driver().set_tracking(!tracking); });
                     m.jog(0);
                     m.call([&] { m.driver().set_tracking(tracking); });
                     end_jog(m, "Disconnect", 0);
                     REQUIRE(comes_to_rest(m));
                     CHECK(m.state().tracking == tracking);
                 }
             }},
            {Scenario::TrackingAtCapStop, "A Tracking write while the MoveAxis stop is verified wins (#4215)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 m.call([&] { m.driver().set_tracking(true); });
                 m.driver().set_move_axis_time_limit(std::chrono::seconds(5));
                 m.jog(0);
                 REQUIRE(m.until([&] { return !m.state().axis_moving[0]; }));
                 m.call([&] { m.driver().set_tracking(false); });
                 // Let the stop verifier take its second position sample before reading the served mode.
                 (void)m.until([] { return false; }, std::chrono::seconds(1));
                 CHECK_FALSE(m.driver().get_tracking());
                 CHECK_FALSE(m.state().tracking);
             }},
            {Scenario::StopOneOfTwoJogs,
             "MoveAxis at rate 0 while both axes jog leaves Slewing as the mount moves (#3905)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 m.jog(0);
                 m.jog(1);
                 m.call([&] { m.driver().move_axis(0, 0.0); });
                 m.poll();
                 REQUIRE_FALSE(m.state().axis_moving[0]);
                 REQUIRE(m.until([&] { return m.driver().get_slewing() == MountSequence::slewing(m.state()); }));
                 m.call([&] { m.driver().move_axis(1, 0.0); });
                 REQUIRE(m.until([&] { return stopped(m); }));
             }},
            {Scenario::DisconnectStopsJog, "A Disconnect during a MoveAxis stops the axis (#3904)",
             [](MountSequence& m, const ScenarioTable&) {
                 for (int axis : {0, 1}) {
                     m.connect();
                     m.jog(axis);
                     m.call([&] { m.driver().set_connected(false); });
                     REQUIRE_FALSE(m.driver().get_connected());
                     REQUIRE(comes_to_rest(m));
                 }
             }},
            {Scenario::DisconnectAfterPark, "A Disconnect right after a Park over a MoveAxis stops the axis (#4014)",
             [make](MountSequence& m, const ScenarioTable&) {
                 const auto park = [](TelescopeDriver& d) { d.park(); };
                 require_disconnect_stops_replaced_jog(m, 0, park);
                 require_disconnect_stops_replaced_jog(*make(), 1, park);
             }},
            {Scenario::DisconnectAfterGoTo,
             "A Disconnect right after a SlewToCoordinatesAsync over a MoveAxis stops the axis (#4014)",
             [make](MountSequence& m, const ScenarioTable&) {
                 const auto go_to = [](TelescopeDriver& d) {
                     d.slew_to_coordinates_async(d.get_right_ascension(), -75);
                 };
                 require_disconnect_stops_replaced_jog(m, 0, go_to);
                 require_disconnect_stops_replaced_jog(*make(), 1, go_to);
             }},
            {Scenario::SilentReplacedJog,
             "A Disconnect while a Park or a slew over a MoveAxis waits for a silent mount owes the stop (#4014)",
             [make](MountSequence& m, const ScenarioTable&) {
                 require_silent_replaced_jog_stop(m, [](TelescopeDriver& d) { d.park(); });
                 require_silent_replaced_jog_stop(
                     *make(), [](TelescopeDriver& d) { d.slew_to_coordinates_async(d.get_right_ascension(), -75); });
             }},
            {Scenario::RemovalStopsJog, "Removing the device during a MoveAxis stops the axis (#3904)",
             [](MountSequence& m, const ScenarioTable&) { drop_device_while_jogging(m, false); }},
            {Scenario::ShutdownStopsJog, "A service shutdown during a MoveAxis stops the axis (#3904)",
             [](MountSequence& m, const ScenarioTable&) { drop_device_while_jogging(m, true); }},
            {Scenario::UnsentStopIsOwed,
             "A Disconnect that cannot send the MoveAxis stop leaves it to the next Connect (#3904)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 m.jog(0);
                 m.lose_link();
                 m.call([&] { m.driver().set_connected(false); });
                 REQUIRE(MountSequence::moving(m.state()));
                 m.connect();
                 REQUIRE(m.until([&] { return stopped(m); }));
             }},
            {Scenario::SilentMountDisconnect,
             "A Disconnect during a MoveAxis of a silent mount is bounded and owes the stop (#3904)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 m.jog(0);
                 m.go_silent(true);
                 REQUIRE(m.until([&] { return !m.driver().get_link_fault().empty(); }));
                 // Real time, as the reply timeouts are (decision 0005 rule 6).
                 const auto start = std::chrono::steady_clock::now();
                 m.call([&] { m.driver().set_connected(false); });
                 CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(2));
                 REQUIRE(MountSequence::moving(m.state()));
                 m.go_silent(false);
                 m.connect();
                 REQUIRE(m.until([&] { return stopped(m); }));
             }},
            {Scenario::DisconnectKeepsGoTo, "A GOTO runs on to its target after a Disconnect (#3904)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 m.go_to(m.state());  // from Dec -55 to -75
                 m.call([&] { m.driver().set_connected(false); });
                 REQUIRE(m.state().slewing);
                 REQUIRE(m.until([&] { return !m.state().slewing; }, std::chrono::minutes(1)));
                 REQUIRE(std::abs(m.state().dec_degrees + 75) < 0.1);
             }},
            // Two entries, each with its own mount and its own clock: a mount's poll runs only while its clock steps,
            // so a command that mount gets in between came from the other entry.
            {Scenario::SecondEntryLeavesFirst, "A second entry's Connect and commands leave the first mount's (#3906)",
             [make](MountSequence& m, const ScenarioTable& table) {
                 m.connect();
                 m.jog(0);
                 m.poll();
                 const auto other = make();
                 (void)m.take_commands();
                 for (int n = 0; n < 2; ++n) {  // a client tries again
                     connect_beside_another(*other, table);
                     send_every_stop(*other);
                     other->call([&] { other->driver().set_connected(false); });
                 }
                 REQUIRE(m.take_commands() == std::vector<std::string>{});
                 REQUIRE(m.driver().get_connected());
                 REQUIRE(m.state().axis_moving[0]);
                 REQUIRE(m.driver().get_slewing());
                 m.abort(false);
                 if (!m.driver().get_tracking()) m.call([&] { m.driver().set_tracking(true); });
                 m.go_to(m.state());
                 m.abort(false);
             }},
            {Scenario::LostEntryLeavesOther,
             "An entry that lost its link leaves the mount another entry connected since (#3906)",
             [make](MountSequence& m, const ScenarioTable& table) {
                 const auto lost = make();
                 lost->connect();
                 lost->jog(0);
                 lost->drop_link();
                 m.connect();
                 m.jog(0);
                 m.poll();
                 (void)m.take_commands();
                 const auto untouched = [&] {
                     REQUIRE(m.take_commands() == std::vector<std::string>{});
                     REQUIRE(m.driver().get_connected());
                     REQUIRE(m.state().axis_moving[0]);
                 };
                 REQUIRE_FALSE(lost->driver().get_connected());
                 send_every_stop(*lost);
                 untouched();
                 connect_beside_another(*lost, table);
                 untouched();
                 lost->call([&] { lost->driver().set_connected(false); });
                 untouched();
                 lost->call([&] { lost->release_driver().reset(); });
                 untouched();
                 REQUIRE(m.driver().get_slewing());
                 m.abort(false);
             }},
            {Scenario::LostEntryKeepsOwedStop,
             "A stop owed to a lost entry waits for its own mount while another entry is connected (#3906)",
             [make](MountSequence& m, const ScenarioTable& table) {
                 m.connect();
                 m.jog(0);
                 m.drop_link();
                 {
                     const auto other = make();
                     other->connect();
                     other->jog(0);
                     other->poll();
                     (void)other->take_commands();
                     m.call([&] { m.driver().set_connected(false); });
                     connect_beside_another(m, table);
                     REQUIRE(other->take_commands() == std::vector<std::string>{});
                     REQUIRE(other->state().axis_moving[0]);
                     if (table.one_mount_per_bridge) REQUIRE(m.state().axis_moving[0]);
                     other->abort(false);
                     other->call([&] { other->driver().set_connected(false); });
                 }
                 if (table.one_mount_per_bridge) m.connect();
                 REQUIRE(m.until([&] { return stopped(m); }));
             }},
            {Scenario::AbortHoldsSlewing, "Slewing reads true after AbortSlew until the stop is confirmed (#3907)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 m.go_to(m.state());
                 require_abort_reports_motion(m);
                 m.jog(0);
                 require_abort_reports_motion(m);
             }},
            {Scenario::StoppedParkRaises, "A Park the mount ends short of the park position is raised (#3907)",
             [](MountSequence& m, const ScenarioTable&) {
                 // Away from the park position first: a fake can read parked from where its axes are.
                 m.run(0, "GoTo");
                 REQUIRE(m.until([&] { return stopped(m); }, std::chrono::minutes(1)));
                 // Sync immediately before Park (#4224). Use the current position so the direct-drive
                 // fake still recognizes its physical park position. The handset test uses an offset.
                 const bool sync_first = GENERATE(false, true);
                 CAPTURE(sync_first);
                 if (sync_first && m.driver().get_can_sync()) {
                     auto& driver = m.driver();
                     m.call(
                         [&] { driver.sync_to_coordinates(driver.get_right_ascension(), driver.get_declination()); });
                 }
                 m.start_park();
                 m.poll();
                 REQUIRE(MountSequence::slewing(m.state()));
                 m.stop_by_itself();
                 REQUIRE(m.until(
                     [&] {
                         bool slewing = false;
                         const int code = error_code_of([&] { slewing = m.driver().get_slewing(); });
                         REQUIRE((code != 0 || slewing));
                         return code != 0;
                     },
                     std::chrono::minutes(20)));  // a mount asked only for parked or not gets the whole Park budget
                 bool parked = false;
                 (void)error_code_of([&] { parked = m.driver().get_at_park(); });
                 REQUIRE_FALSE(parked);
                 m.park();
                 REQUIRE(m.until([&] { return stopped(m); }));
                 REQUIRE(m.driver().get_at_park());
             }},
            {Scenario::ParkDuringUnpark, "A Park sent while Unpark waits for its reply parks the mount (#3907)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.run(0, "Park");
                 const auto unpark_sent = m.hold_unpark_reply();
                 auto unpark = std::async(std::launch::async, [&] { m.driver().unpark(); });
                 REQUIRE(wait_until(unpark_sent, MountSequence::kBound));
                 m.call([&] { m.driver().park(); });
                 REQUIRE_NOTHROW(unpark.get());
                 REQUIRE(m.until([&] { return m.driver().get_at_park() && stopped(m); }, std::chrono::minutes(3)));
                 REQUIRE(m.state().parked);
             }},
            {Scenario::SettleHoldsSlewing, "Slewing stays true for SlewSettleTime after a GOTO lands (#3909)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 land_go_to(m, std::chrono::seconds(90));
                 REQUIRE(m.until([&] { return stopped(m); }, std::chrono::seconds(90)));
             }},
            {Scenario::SettleEnds, "AbortSlew, a MoveAxis and a reconnect end the settle time (#3909)",
             [](MountSequence& m, const ScenarioTable&) {
                 constexpr std::chrono::seconds kSettle{300};
                 m.connect();
                 land_go_to(m, kSettle);
                 m.call([&] { m.driver().abort_slew(); });
                 REQUIRE(m.until([&] { return stopped(m); }));
                 land_go_to(m, kSettle);
                 m.jog(1);
                 m.call([&] { m.driver().move_axis(1, 0.0); });
                 REQUIRE(m.until([&] { return stopped(m); }));
                 land_go_to(m, kSettle);
                 m.call([&] { m.driver().set_connected(false); });
                 m.connect();
                 REQUIRE(m.until([&] { return stopped(m); }));
             }},
            {Scenario::SettleOfSyncSlewEnds, "AbortSlew ends the settle time of a SlewToCoordinates (#3909)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 land_go_to(m, std::chrono::seconds(90));
                 REQUIRE(m.until([&] { return stopped(m); }, std::chrono::seconds(90)));
                 const double ra = m.driver().get_right_ascension();
                 const double dec = m.state().dec_degrees < -60 ? -50 : -75;
                 m.call([&] { m.driver().set_slew_settle_time(300); });
                 auto slew = std::async(std::launch::async, [&] {
                     return error_code_of([&] { m.driver().slew_to_coordinates(ra, dec); });
                 });
                 const auto returned = [&] {
                     return slew.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
                 };
                 // A failed check leaves the call waiting on the clock: let it land and wait out its settle time.
                 struct Finish {
                     MountSequence& m;
                     const std::function<bool()> returned;
                     ~Finish() {
                         if (!returned()) CHECK(until_real(m, returned));
                     }
                 } finish{m, returned};
                 REQUIRE(until_real(m, [&] { return m.state().slewing; }));
                 REQUIRE(m.until([&] { return !m.state().slewing; }, std::chrono::minutes(3)));
                 REQUIRE_FALSE(m.until(returned, std::chrono::seconds(60)));
                 REQUIRE(m.driver().get_slewing());
                 m.call([&] { m.driver().abort_slew(); });
                 REQUIRE(m.until([&] { return stopped(m); }));
                 // The call returns too, long before the 240 s of settle time that are left. It runs on a thread of its
                 // own, so each step also gives it real time.
                 bool ended = returned();
                 for (int second = 0; second < 60 && !ended; ++second) {
                     ended = m.until(returned, std::chrono::seconds(1)) ||
                             wait_until(returned, std::chrono::milliseconds(100));
                 }
                 REQUIRE(ended);
             }},
            {Scenario::SettleOutlastsPulse,
             "A PulseGuide does not end the settle time, and is refused in it (#3909, #4113)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 constexpr std::chrono::seconds kSettle{90};
                 land_go_to(m, kSettle);  // returns with up to 30 s of the settle time left
                 for (int duration : {500, 0}) {
                     for (int direction : {0, 1, 2, 3}) {
                         CAPTURE(duration, direction);
                         require_alpaca_error([&] { m.call([&] { m.driver().pulse_guide(direction, duration); }); },
                                              AlpacaError::InvalidOperation);
                         REQUIRE_FALSE(MountSequence::moving(m.state()));
                         REQUIRE_FALSE(m.driver().get_is_pulse_guiding());
                         REQUIRE(m.driver().get_slewing());
                     }
                 }
                 REQUIRE_FALSE(m.until([&] { return !m.driver().get_slewing(); }, std::chrono::seconds(10)));
                 REQUIRE(m.until([&] { return stopped(m); }, kSettle));
                 m.pulse_guide(2);
                 REQUIRE(m.until([&] { return stopped(m) && !m.driver().get_is_pulse_guiding(); }));
             }},
            {Scenario::PulseNeedsTracking, "PulseGuide with Tracking off is refused (#3909)",
             [](MountSequence& m, const ScenarioTable&) {
                 const auto pulse_ends = [&] {
                     return m.until([&] { return !m.state().pulse_active && !m.driver().get_is_pulse_guiding(); });
                 };
                 m.connect();
                 if (m.driver().get_tracking()) m.call([&] { m.driver().set_tracking(false); });
                 for (int polls = 0; polls < 2; ++polls) {
                     for (int direction : {0, 1, 2, 3}) {
                         CAPTURE(polls, direction);
                         require_alpaca_error([&] { m.driver().pulse_guide(direction, 500); },
                                              AlpacaError::InvalidOperation);
                     }
                     REQUIRE_FALSE(MountSequence::moving(m.state()));
                     m.poll();
                 }
                 // Tracking the driver has just been told, or that a motion has just left on, is on.
                 m.call([&] { m.driver().set_tracking(true); });
                 m.pulse_guide(2);
                 REQUIRE(pulse_ends());
                 m.go_to(m.state());
                 REQUIRE(m.until([&] { return stopped(m); }, std::chrono::minutes(3)));
                 m.pulse_guide(0);
                 REQUIRE(pulse_ends());
                 for (int axis : {0, 1}) {
                     CAPTURE(axis);
                     m.jog(axis);
                     m.poll();
                     m.call([&] { m.driver().move_axis(axis, 0.0); });
                     REQUIRE(m.until([&] { return stopped(m); }));
                     m.pulse_guide(axis == 0 ? 3 : 1);
                     REQUIRE(pulse_ends());
                 }
             }},
            {Scenario::AxisRatesAreMoveAxisRates, "MoveAxis takes the AxisRates rates and no other (#3909)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 for (int axis : {0, 1}) {
                     const auto rates = m.driver().get_axis_rate_ranges(axis);
                     REQUIRE_FALSE(rates.empty());
                     double below = 0.0;  // the top of the range before
                     for (const auto& [low, high] : rates) {
                         CAPTURE(axis, low, high);
                         REQUIRE(low >= below);
                         if (low - below > 1e-3) {
                             for (double sign : {1.0, -1.0}) {
                                 require_alpaca_error([&] { m.driver().move_axis(axis, sign * (low + below) / 2.0); },
                                                      AlpacaError::InvalidValue);
                             }
                         }
                         // The CGX stopped at +4 deg/s but resumed motion after the -4 deg/s stop (#4316).
                         for (double rate : {high, -high}) {
                             CAPTURE(rate);
                             m.call([&] { m.driver().move_axis(axis, rate); });
                             m.call([&] { m.driver().move_axis(axis, 0.0); });
                             REQUIRE(m.until([&] { return stopped(m); }));
                         }
                         below = high;
                     }
                     require_alpaca_error([&] { m.driver().move_axis(axis, below * 1.5); }, AlpacaError::InvalidValue);
                     REQUIRE_FALSE(MountSequence::moving(m.state()));
                 }
             }},
            // call() for both, not reconnect(): a step of the clock while disconnected would end the slew by itself.
            {Scenario::BlockingSlewEndsWithSession,
             "A blocking slew does not report success after a Disconnect and Connect (#3921)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.connect();
                 const double ra = m.driver().get_right_ascension();
                 // Parked on the clock first: a call() below steps it only for a caller that waits later.
                 const auto slew = m.call_async([&] {
                                        return worker_code_of([&] { m.driver().slew_to_coordinates(ra, -75); });
                                    }).share();  // still valid after get()
                 const std::function<bool()> returned = [&] {
                     return slew.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
                 };
                 const EndSlew end_slew{m, returned};
                 REQUIRE(wait_until([&] { return m.state().slewing; }, MountSequence::kBound));
                 m.call([&] { m.driver().set_connected(false); });
                 m.call([&] { m.driver().set_connected(true); });
                 REQUIRE(m.until(returned, std::chrono::minutes(3)));
                 REQUIRE(slew.get() != 0);
             }},
            {Scenario::JogDuringPulse, "A refused MoveAxis leaves a guide pulse running (#4316)",
             [](MountSequence& m, const ScenarioTable& table) {
                 refused_jog_keeps_pulse(m, table, [&](int axis) {
                     const auto rates = m.driver().get_axis_rate_ranges(axis);
                     REQUIRE_FALSE(rates.empty());
                     require_alpaca_error([&] { m.driver().move_axis(axis, rates.back().second * 1.5); },
                                          AlpacaError::InvalidValue);
                 });
             }},
            {Scenario::RefusedSlewKeepsJog, "A refused slew keeps both axes jogging (#4316)",
             [](MountSequence& m, const ScenarioTable&) {
                 refused_slew_keeps_jogs(m, [&] {
                     require_alpaca_error([&] { m.driver().slew_to_coordinates_async(1.0, -91.0); },
                                          AlpacaError::InvalidValue);
                 });
             }},
            {Scenario::PulseDuringJog, "A refused PulseGuide leaves a running RA jog alone (#4316)",
             [](MountSequence& m, const ScenarioTable& table) {
                 m.connect();
                 m.call([&] { m.driver().set_tracking(true); });
                 m.jog(0);
                 for (int direction : {2, 0}) {
                     if (direction == 0 && !table.jog_blocks_both_guide_axes) continue;
                     CAPTURE(direction);
                     require_alpaca_error([&] { m.driver().pulse_guide(direction, 2000); },
                                          AlpacaError::InvalidOperation);
                     REQUIRE_FALSE(m.driver().get_is_pulse_guiding());
                     const auto after = m.state();
                     REQUIRE_FALSE(after.pulse_active);
                     REQUIRE(after.axis_moving[0]);
                 }
                 m.abort(false);
             }},
        };
    }
};

}  // namespace alpacacore::test
