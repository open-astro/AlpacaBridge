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

#include <alpacacore/util/motion_guards.h>

#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "mount_sequence.h"

namespace alpacacore::test {

enum class Scenario {
    PulseDuringGoTo,
    ParkEndsJog,
    RelinkStopsGoTo,
    DisconnectKeepsOwedStop,
    IgnoredRelinkStopRaises,
    AbortKeepsTracking,
    AbortWhileParked,
    AbortDuringPark,
    LateReplyKeepsJog,
};

/// A scenario a mount does not run, and why.
struct ScenarioSkip {
    Scenario scenario;
    const char* reason;
};

/// What a mount declares to the scenarios: those it skips, and its answer where a scenario allows two.
struct ScenarioTable {
    std::vector<ScenarioSkip> skips;
    /// A Connect whose stop never verifies fails, where other mounts connect and Slewing raises the failed stop
    /// (#3348). SynScan's Connect checks the stop before it returns.
    bool relink_stop_fails_connect = false;
};

class MountScenarios {
public:
    using Make = std::function<std::unique_ptr<MountSequence>()>;

    /// Runs every scenario on a new mount from `make`, each in its own section, except those `table` skips.
    static void run(const Make& make, const ScenarioTable& table) {
        const auto& skips = table.skips;
        for (const auto& [scenario, name, body] : all()) {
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

private:
    struct Entry {
        Scenario scenario;
        const char* name;
        std::function<void(MountSequence&, const ScenarioTable&)> body;
    };

    static bool stopped(MountSequence& m) { return !MountSequence::moving(m.state()) && !m.driver().get_slewing(); }

    static std::vector<Entry> all() {
        return {
            {Scenario::PulseDuringGoTo, "PulseGuide during a GOTO is refused (#2504, #2459)",
             [](MountSequence& m, const ScenarioTable&) {
                 // The steps one by one: a GOTO that landed within the poll would make the pulse one at rest.
                 m.connect();
                 m.go_to(m.state());
                 m.poll();
                 REQUIRE(MountSequence::slewing(m.state()));
                 const auto code = error_code_of([&] { m.driver().pulse_guide(0, 500); });
                 REQUIRE(code == AlpacaError::InvalidOperation);
                 m.abort(false);
             }},
            {Scenario::ParkEndsJog, "Park ends a MoveAxis, and a PulseGuide after Unpark is accepted (#3700)",
             [](MountSequence& m, const ScenarioTable&) {
                 m.run(0, "MoveAxis axis=1\nPark\nUnpark\nPulseGuide direction=0");
             }},
            {Scenario::RelinkStopsGoTo, "A Connect after a link lost during a GOTO stops the mount (#3709)",
             [](MountSequence& m, const ScenarioTable&) { m.run(0, "GoTo fault=drop"); }},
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
        };
    }
};

}  // namespace alpacacore::test
